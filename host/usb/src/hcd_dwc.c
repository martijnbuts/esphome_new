/*
 * SPDX-FileCopyrightText: 2015-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <string.h>
#include <sys/queue.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_private/critical_section.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include <inttypes.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "esp_memory_utils.h"

#include "hal/usb_dwc_hal.h"
#include "hcd.h"
#include "usb_private.h"
#include "usb/usb_types_ch9.h"

#include "esp_cache.h"
#include "esp_private/esp_cache_private.h"

#include "esp_idf_version.h"
// For USB PHY Compatibility in IDF 5.x
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
#include "soc/usb_dwc_periph.h"
#else
#include "soc/usb_periph.h"
#endif

// ----------------------------------------------------- Macros --------------------------------------------------------

#define ALIGN_UP(num, align)    ((align) == 0 ? (num) : (((num) + ((align) - 1)) & ~((align) - 1)))

// --------------------- Constants -------------------------

#define INIT_DELAY_MS                           30  // A delay of at least 25ms to enter Host mode. Make it 30ms to be safe
#define DEBOUNCE_DELAY_MS                       CONFIG_USB_HOST_DEBOUNCE_DELAY_MS
#define RESET_HOLD_MS                           CONFIG_USB_HOST_RESET_HOLD_MS
#define RESET_RECOVERY_MS                       CONFIG_USB_HOST_RESET_RECOVERY_MS
#define RESUME_HOLD_MS                          CONFIG_USB_HOST_RESUME_HOLD_MS
#define RESUME_RECOVERY_MS                      CONFIG_USB_HOST_RESUME_RECOVERY_MS
#define SUSPEND_ENTRY_MS                        CONFIG_USB_HOST_SUSPEND_ENTRY_MS

#define CTRL_EP_MAX_MPS_LS                      8   // Largest Maximum Packet Size for Low Speed control endpoints
#define CTRL_EP_MAX_MPS_HSFS                    64  // Largest Maximum Packet Size for High & Full Speed control endpoints

// ----------------------- Configs -------------------------

#ifdef CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM      // In esp32p4 and esp32s31, the USB-DWC internal DMA can access external RAM
#define XFER_DESC_LIST_CAPS                     (MALLOC_CAP_DMA | MALLOC_CAP_CACHE_ALIGNED | MALLOC_CAP_SPIRAM)
#else
#define XFER_DESC_LIST_CAPS                     (MALLOC_CAP_DMA | MALLOC_CAP_CACHE_ALIGNED | MALLOC_CAP_INTERNAL)
#endif

#define FRAME_LIST_LEN                          USB_HAL_FRAME_LIST_LEN_32
#define NUM_BUFFERS                             2

#define XFER_LIST_LEN_CTRL                      3   // One descriptor for each stage
#define XFER_LIST_LEN_BULK                      2   // One descriptor for transfer, one to support an extra zero length packet
// Periodic transfer descriptor lists: Same length as the frame list makes it easier to schedule. Must be power of 2
// FS: Must be 2-64. HS: Must be 8-256. See USB-OTG databook Table 5-47
#define XFER_LIST_LEN_INTR                      FRAME_LIST_LEN
#define XFER_LIST_LEN_ISOC                      64  // Implement longer ISOC transfer list to give us enough space for additional timing margin
#define XFER_LIST_ISOC_MARGIN                   3   // The 1st ISOC transfer is scheduled 3 (micro)frames later so we have enough timing margin

// ------------------------ Internal --------------------------

/**
 * @brief Values for the HCD to use in the URBs hcd_var field
 *
 * The URB object has a hcd_var member for host stack's internal use. The following values will be set in
 * hcd_var in order to keep track of state of an URB within the HCD.
 */
#define URB_HCD_STATE_IDLE                      0   // The URB is not enqueued in an HCD pipe
#define URB_HCD_STATE_PENDING                   1   // The URB is enqueued and pending execution
#define URB_HCD_STATE_INFLIGHT                  2   // The URB is currently in flight
#define URB_HCD_STATE_DONE                      3   // The URB has completed execution or is retired, and is waiting to be dequeued

// -------------------- Convenience ------------------------

const char *HCD_DWC_TAG = "HCD DWC";

DEFINE_CRIT_SECTION_LOCK_STATIC(hcd_lock);
#define HCD_ENTER_CRITICAL_ISR()       esp_os_enter_critical_isr(&hcd_lock)
#define HCD_EXIT_CRITICAL_ISR()        esp_os_exit_critical_isr(&hcd_lock)
#define HCD_ENTER_CRITICAL()           esp_os_enter_critical(&hcd_lock)
#define HCD_EXIT_CRITICAL()            esp_os_exit_critical(&hcd_lock)

#define HCD_CHECK(cond, ret_val) ({                                         \
            if (!(cond)) {                                                  \
                return (ret_val);                                           \
            }                                                               \
})
#define HCD_CHECK_FROM_CRIT(cond, ret_val) ({                               \
            if (!(cond)) {                                                  \
                HCD_EXIT_CRITICAL();                                        \
                return ret_val;                                             \
            }                                                               \
})

// ----------------------- Cache sync ----------------------

/**
 * @brief Cache sync macros
 *
 * Cache sync is required when DMA capable memory can reside in cached memory:
 * either internal RAM is cached (SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE, e.g. esp32p4),
 * or DMA capable memory is allocated in PSRAM (CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM).
 * For SOCs where all DMA capable memory is in non-cacheable memory this is no-operation
 *
 * esp32p4:     Both the internal and external RAM is cached, thus we must awlays compile the CACHED_MEMORY_SYNC
 *              regardless the CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM is enabled or not, to cache sync both RAM types
 * esp32s31:    Only the external RAM is cached, thus we must compile the CACHED_MEMORY_SYNC only when the
 *              CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM is enabled to cache-sync only the external RAM.
 * other SOCs:  Either the DMA Capable memory reside in non-cached memory
 *              Or the DWC2 internal DMA can't access the external RAM
 *              Both, the CACHED_MEMORY_SYNC and CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM are coplied out
 */
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE || CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM
#define CACHED_MEMORY_SYNC                          1
#else
#define CACHED_MEMORY_SYNC                          0
#endif // SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE || CONFIG_USB_HOST_DWC_DMA_CAP_MEMORY_IN_PSRAM

#if CACHED_MEMORY_SYNC
#define CACHE_SYNC_FRAME_LIST(frame_list)           cache_sync_frame_list(frame_list)
#define CACHE_SYNC_XFER_DESCRIPTOR_LIST_M2C(buffer) cache_sync_xfer_descriptor_list(buffer, true)
#define CACHE_SYNC_XFER_DESCRIPTOR_LIST_C2M(buffer) cache_sync_xfer_descriptor_list(buffer, false)
#define CACHE_SYNC_DATA_BUFFER_M2C(pipe, urb)       cache_sync_data_buffer(pipe, urb, true)
#define CACHE_SYNC_DATA_BUFFER_C2M(pipe, urb)       cache_sync_data_buffer(pipe, urb, false)
#else // CACHED_MEMORY_SYNC
#define CACHE_SYNC_FRAME_LIST(frame_list)
#define CACHE_SYNC_XFER_DESCRIPTOR_LIST_M2C(buffer)
#define CACHE_SYNC_XFER_DESCRIPTOR_LIST_C2M(buffer)
#define CACHE_SYNC_DATA_BUFFER_M2C(pipe, urb)
#define CACHE_SYNC_DATA_BUFFER_C2M(pipe, urb)
#endif // CACHED_MEMORY_SYNC

#if CONFIG_USB_HOST_DWC_SPLIT_TRANSACTIONS
#define HCD_BUFFER_DMA                              1
#define HCD_TT_CLEARS_MAX                           4   // Clear_TT_Buffer requests a port holds for its hub driver
#else
#define HCD_BUFFER_DMA                              0
#endif

/*
 * In Buffer DMA mode the controller never reads the transfer descriptor list: the CPU reads each QTD, programs the
 * channel with its buffer and writes the status back. The list then needs no cache sync, which costs tens of
 * microseconds per call in the interrupt (512 bytes for an isochronous list, several times per completed transfer).
 * The data buffers are still synced.
 */
#if HCD_BUFFER_DMA
#define BD_LIST_SYNC(pipe)  (!(pipe)->port->bdma)
#else
#define BD_LIST_SYNC(pipe)  (true)
#endif

// ------------------------------------------------------ Types --------------------------------------------------------

typedef struct pipe_obj pipe_t;
typedef struct port_obj port_t;

/**
 * @brief Object representing a single buffer of a pipe's multi buffer implementation
 */
typedef struct {
    void *xfer_desc_list;
    int xfer_desc_list_len_bytes;           // Only for cache msync
    urb_t *urb;
    union {
        struct {
            uint32_t data_stg_in: 1;        // Data stage of the control transfer is IN
            uint32_t data_stg_skip: 1;      // Control transfer has no data stage
            uint32_t cur_stg: 2;            // Index of the current stage (e.g., 0 is setup stage, 2 is status stage)
            uint32_t reserved28: 28;
        } ctrl;                             // Control transfer related
        struct {
            uint32_t zero_len_packet: 1;    // Added a zero length packet, so transfer consists of 2 QTDs
            uint32_t reserved31: 31;
        } bulk;                             // Bulk transfer related
        struct {
            uint32_t num_qtds: 8;           // Number of transfer descriptors filled (excluding zero length packet)
            uint32_t zero_len_packet: 1;    // Added a zero length packet, so true number descriptors is num_qtds + 1
            uint32_t reserved23: 23;
        } intr;                             // Interrupt transfer related
        struct {
            uint32_t num_qtds: 8;           // Number of transfer descriptors filled (including NULL descriptors)
            uint32_t interval: 8;           // Interval (in number of SOF i.e., ms)
            uint32_t start_idx: 8;          // Index of the first transfer descriptor in the list
            uint32_t next_start_idx: 8;     // Index for the first descriptor of the next buffer
        } isoc;
        uint32_t val;
    } flags;
    union {
        struct {
            uint32_t executing: 1;          // The buffer is currently executing
            uint32_t was_canceled: 1;      // Buffer was done due to a cancellation (i.e., a halt request)
            uint32_t reserved6: 6;
            uint32_t stop_idx: 8;           // The descriptor index when the channel was halted
            hcd_pipe_event_t pipe_event: 8; // The pipe event when the buffer was done
            uint32_t reserved8: 8;
        };
        uint32_t val;
    } status_flags;                         // Status flags for the buffer
} dma_buffer_block_t;

#if HCD_BUFFER_DMA
typedef enum {
    BD_STATE_IDLE,      // Not executing a buffer
    BD_STATE_RUN,       // The channel is enabled
    BD_STATE_WAIT,      // Waiting for a (micro)frame to start the channel in
} bd_state_t;

/**
 * @brief Buffer DMA mode: where a pipe's channel is in executing its QTD list
 */
typedef struct {
    void *list;                     // QTD list being executed
    dma_buffer_block_t *buffer;     // Buffer the list belongs to
    int len;                        // Length of the list
    int idx;                        // Current QTD
    int stop_idx;                   // QTD index reported when the buffer is done
    int hoc_idx;                    // Isochronous: the last QTD of the buffer
    int interval;                   // Isochronous: QTD spacing
    uint32_t done;                  // Bytes of the current QTD moved so far
    uint32_t run_len;               // Bytes the channel was started with
    uint32_t run_pkts;              // Packets the channel was started with
    uint8_t errors;                 // Consecutive transaction errors
    uint8_t nyets;                  // Complete splits answered NYET
    uint8_t quick_naks;             // Split NAKs still retried in the next microframe rather than the next frame
    uint16_t at;                    // Isochronous split: the microframe the next run waits for (with at_set)
    uint16_t uf;                    // Isochronous split: the microframe the current run was started for
    bd_state_t state;
    uint8_t csplit: 1;              // The next run is a complete split
    uint8_t ping: 1;                // The next OUT run starts with PING
    uint8_t halt_req: 1;            // A halt was requested
    uint8_t at_set: 1;              // Isochronous split: the next run waits for microframe "at"
    uint16_t dbg_ss;                // TEST ONLY: microframe the start split completed in
    uint16_t dbg_last;              // TEST ONLY: microframe of the last split result
    uint8_t dbg_maxgap;             // TEST ONLY: largest gap between results in this transaction
    uint8_t dbg_n;                  // TEST ONLY: results recorded in dbg_offs
    uint8_t dbg_offs[16];           // TEST ONLY: microframe offset of each result after the start split
} bdma_t;
#endif // HCD_BUFFER_DMA

/**
 * @brief Object representing a pipe in the HCD layer
 */
struct pipe_obj {
    // URB queuing related
    TAILQ_HEAD(tailhead_urb_pending, urb_s) pending_urb_tailq;
    TAILQ_HEAD(tailhead_urb_done, urb_s) done_urb_tailq;
    int num_urb_pending;
    int num_urb_done;
    // Multi-buffer control
    dma_buffer_block_t *buffers[NUM_BUFFERS];  // Double buffering scheme
    union {
        struct {
            uint32_t buffer_num_to_fill: 2; // Number of buffers that can be filled
            uint32_t buffer_num_to_exec: 2; // Number of buffers that are filled and need to be executed
            uint32_t buffer_num_to_parse: 2;// Number of buffers completed execution and waiting to be parsed
            uint32_t reserved2: 2;
            uint32_t wr_idx: 1;             // Index of the next buffer to fill. Bit width must allow NUM_BUFFERS to wrap automatically
            uint32_t rd_idx: 1;             // Index of the current buffer in-flight. Bit width must allow NUM_BUFFERS to wrap automatically
            uint32_t fr_idx: 1;             // Index of the next buffer to parse. Bit width must allow NUM_BUFFERS to wrap automatically
            uint32_t buffer_is_executing: 1;// One of the buffers is in flight
            uint32_t reserved20: 20;
        };
        uint32_t val;
    } multi_buffer_control;
    // HAL related
    usb_dwc_hal_chan_t *chan_obj;
    usb_dwc_hal_ep_char_t ep_char;
    // Split transactions: the transaction translator a full- or low-speed device behind a high-speed hub is reached
    // through. tt_hub_addr is 0 for a device the root port talks to at its own speed.
    uint8_t tt_hub_addr;
    uint8_t tt_port_num;
    bool tt_ls;                             // Low-speed device behind the translator
    uint32_t tt_ns;                         // Periodic pipe behind a translator: its full- or low-speed bus time a frame
    uint8_t tt_ss;                          // Periodic pipe behind a translator: the microframe of its start split
#if HCD_BUFFER_DMA
    bdma_t bdma;                            // Buffer DMA mode execution state
    uint8_t *split_in_buf;                  // Isochronous IN split: where each complete split's part lands
    size_t split_in_buf_len;
#endif
    // Port related
    port_t *port;                           // The port to which this pipe is routed through
    TAILQ_ENTRY(pipe_obj) tailq_entry;      // TailQ entry for port's list of pipes
    // Pipe status/state/events related
    hcd_pipe_state_t state;
    hcd_pipe_event_t last_event;
    volatile TaskHandle_t task_waiting_pipe_notif;  // Task handle used for internal pipe events. Set by waiter, cleared by notifier
    union {
        struct {
            uint32_t waiting_halt: 1;
            uint32_t pipe_cmd_processing: 1;
            uint32_t has_urb: 1;            // Indicates there is at least one URB either pending (deferred), in-flight, or done
            uint32_t reserved29: 29;
        };
        uint32_t val;
    } cs_flags;
    // Pipe callback and context
    hcd_pipe_callback_t callback;
    void *callback_arg;
    void *context;
};

/**
 * @brief Object representing a port in the HCD layer
 */
struct port_obj {
    usb_dwc_hal_context_t *hal;
    void *frame_list;
    // Pipes routed through this port
    TAILQ_HEAD(tailhead_pipes_idle, pipe_obj) pipes_idle_tailq;
    TAILQ_HEAD(tailhead_pipes_queued, pipe_obj) pipes_active_tailq;
    int num_pipes_idle;
    int num_pipes_queued;
    // Port status, state, and events
    hcd_port_state_t state;
    usb_speed_t speed;
    hcd_port_event_t last_event;
    volatile TaskHandle_t task_waiting_port_notif;  // Task handle used for internal port events. Set by waiter, cleared by notifier
    union {
        struct {
            uint32_t event_pending: 1;              // The port has an event that needs to be handled
            uint32_t event_processing: 1;           // The port is current processing (handling) an event
            uint32_t cmd_processing: 1;             // Used to indicate command handling is ongoing
            uint32_t disable_requested: 1;
            uint32_t conn_dev_ena: 1;               // Used to indicate the port is connected to a device that has been reset
            uint32_t periodic_scheduling_enabled: 1;
            uint32_t reserved26: 26;
        };
        uint32_t val;
    } flags;
    int periph_idx;                                 // Peripheral index of this port. Used for initialization check
    // FIFO related
    usb_dwc_hal_fifo_config_t fifo_config;          // FIFO config to be applied at HAL level
    // Port callback and context
    hcd_port_callback_t callback;
    void *callback_arg;
    SemaphoreHandle_t port_mux;
    void *context;
    intr_handle_t isr_hdl;       // Interrupt handle for this root port (USB-OTG peripheral)
#if HCD_BUFFER_DMA
    bool bdma;                   // The port runs in Buffer DMA mode (split transactions)
    uint32_t bdma_wait_mask;     // Channels waiting for a (micro)frame to start in
    // Clear_TT_Buffer requests owed to translators whose bulk or control split failed (see hcd_port_get_tt_clear())
    hcd_tt_clear_t tt_clears[HCD_TT_CLEARS_MAX];
    uint8_t tt_clears_num;
    bool tt_clears_notify;       // The port's callback is still to be told
#endif
};

// With s_port_inited[] we can check if a port has been initialized -> to provide singleton handle for each root port
// Each peripheral is a root port
static bool s_port_inited[HCD_NUM_PORTS] = {0};
static port_t *s_dbg_port = NULL;  // TEST ONLY
static volatile uint32_t s_dbg_cnt[8];  // TEST ONLY: periodic split events
// TEST ONLY: interrupt handler timing in CPU cycles, since the last hcd_bdma_debug_counters() call
static volatile uint32_t s_isr_n, s_isr_max, s_sof_n, s_sof_max, s_sof_gap_max, s_sof_last;
static volatile uint64_t s_isr_cyc, s_sof_cyc;
// TEST ONLY: channel handling per transfer type (0 ctrl, 1 isoc, 2 bulk, 3 intr) and pipe callbacks
static volatile uint32_t s_chan_n[4], s_chan_max[4], s_cb_max, s_chan_loop_max;
// TEST ONLY: isochronous channel interrupt by part: 0 decode, 1 done, 2 exec, 3 parse, 4 fill; count of completions
static volatile uint32_t s_iso_max[5], s_iso_cplt;
// TEST ONLY: longest critical section in hcd_urb_enqueue (task context), which holds the interrupt off
static volatile uint32_t s_enq_crit_max;
static volatile int s_isr_core = -1;
#define ISO_T(i, t) do { const uint32_t _d = esp_cpu_get_cycle_count() - (t); if (_d > s_iso_max[i]) s_iso_max[i] = _d; } while (0)
static volatile uint32_t s_dbg_ny[16];
static volatile uint8_t s_fail_log[8][17]; static volatile uint32_t s_fail_log_n;  // TEST ONLY
static volatile uint32_t s_ok_log_n; static volatile uint8_t s_ok_log[4][17];  // TEST ONLY
static volatile uint32_t s_ss_uf[8], s_fail_ss[8], s_ok_gap[8], s_fail_gap[8], s_ok_span[16], s_fail_span[16];  // TEST ONLY  // TEST ONLY: NYETs before a periodic IN split completed

// ------------------------------------------------- Forward Declare ---------------------------------------------------

// --------------------- Cache sync ------------------------

#if CACHED_MEMORY_SYNC
/**
 * @brief Check if the Frame List resides in cacheable memory and thus requires cache sync
 *
 * The Frame List is always allocated in internal RAM. On SOCs where internal memory is accessed
 * via L1 cache (e.g. esp32p4) it is cacheable. On other SOCs (e.g. esp32s31) internal RAM is not
 * cached, so no sync is needed.
 */
static inline bool frame_list_sync_needed(const void *frame_list)
{
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
    (void)frame_list;
    return true;
#else
    return esp_ptr_external_ram(frame_list);
#endif // SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE
}

/**
 * @brief Sync Frame List from cache to memory
 */
static inline void cache_sync_frame_list(void *frame_list)
{
    if (!frame_list_sync_needed(frame_list)) {
        return;
    }
    esp_err_t ret = esp_cache_msync(frame_list, FRAME_LIST_LEN * sizeof(uint32_t), 0);
    assert(ret == ESP_OK);
    (void)ret;
}

/**
 * @brief Sync Transfer Descriptor List
 *
 * @note The descriptor list is always in cacheable memory when this function is compiled in:
 *       either internal RAM is cached (SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE), or it is allocated in PSRAM
 *
 * @param[in] buffer       Buffer that holds the Transfer Descriptor List
 * @param[in] mem_to_cache Direction of cache sync
 */
static inline void cache_sync_xfer_descriptor_list(dma_buffer_block_t *buffer, bool mem_to_cache)
{
    esp_err_t ret = esp_cache_msync(buffer->xfer_desc_list, buffer->xfer_desc_list_len_bytes, mem_to_cache ? ESP_CACHE_MSYNC_FLAG_DIR_M2C : 0);
    assert(ret == ESP_OK);
    (void)ret;
}

/**
 * @brief Sync Transfer data buffer
 *
 * This function must be called before a URB is enqueued or dequeued.
 * Based on transfer direction (IN/OUT), this function will msync the data buffer associated with this URB.
 *
 * The operation depends on the transfer direction and on whether the buffer is about to be processed
 * (enqueue) or was just processed (dequeue):
 * - Enqueue (all directions): writeback (C2M). For OUT/CTRL this pushes the data the host is about to
 *   send. For IN it cleans any dirty lines left by prior CPU writes (e.g. a memset of the buffer): on a
 *   write-back cache that the DMA does not snoop, a dirty line evicted after the DMA has written its
 *   memory would be written back over the received data, corrupting it. Cleaning at enqueue removes that
 *   hazard. This is only observable for transfers larger than the D-cache, where a full buffer write
 *   cannot stay resident until the dequeue-time invalidate.
 * - Dequeue (IN/CTRL): invalidate (M2C) so the CPU reads the DMA-received data rather than stale cached
 *   copies.
 *
 * @note Here we also accept UNALIGNED data, for cases where the class drivers force overwrite the allocated data slots
 * @note The data buffer is always in cacheable memory when this function is compiled in:
 *       either internal RAM is cached (SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE), or it is allocated in PSRAM
 *
 * @param[in] pipe Pipe belonging to this data buffer
 * @param[in] urb  URB belonging to this data buffer
 * @param[in] done Whether data buffer was just processed or is about to be processed
 */
static inline void cache_sync_data_buffer(pipe_t *pipe, urb_t *urb, bool done)
{
    const bool is_in = pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK;
    const bool is_ctrl = (pipe->ep_char.type == USB_DWC_XFER_TYPE_CTRL);
    // Writeback at enqueue for every direction (!done); invalidate at dequeue for IN/CTRL (is_in || is_ctrl)
    if (!done || is_in || is_ctrl) {
        // Enqueue: writeback (C2M). Dequeue: invalidate (M2C). UNALIGNED permits non-cache-line-aligned buffers.
        uint32_t flags = (done) ? ESP_CACHE_MSYNC_FLAG_DIR_M2C
                         : (ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
        esp_err_t ret = esp_cache_msync(urb->transfer.data_buffer, urb->transfer.data_buffer_size, flags);
        assert(ret == ESP_OK);
        (void)ret;
    }
}
#endif // CACHED_MEMORY_SYNC

// ------------------- Buffer Control ----------------------

/**
 * @brief Check if an inactive buffer can be filled with a pending URB
 *
 * @param pipe Pipe object
 * @return true There are one or more pending URBs, and the inactive buffer is yet to be filled
 * @return false Otherwise
 */
static inline bool _buffer_can_fill(pipe_t *pipe)
{
    // We can only fill if there are pending URBs and at least one unfilled buffer
    if (pipe->num_urb_pending > 0 && pipe->multi_buffer_control.buffer_num_to_fill > 0) {
        return true;
    } else {
        return false;
    }
}

/**
 * @brief Fill an empty buffer with
 *
 * This function will:
 * - Remove an URB from the pending tailq
 * - Fill that URB into the inactive buffer
 *
 * @note _buffer_can_fill() must return true before calling this function
 *
 * @param pipe Pipe object
 */
static void _buffer_fill(pipe_t *pipe);

/**
 * @brief Check if there are more filled buffers than can be executed
 *
 * @param pipe Pipe object
 * @return true There are more filled buffers to be executed
 * @return false No more buffers to execute
 */
static inline bool _buffer_can_exec(pipe_t *pipe)
{
    // We can only execute if there is not already a buffer executing and if there are filled buffers awaiting execution
    if (!pipe->multi_buffer_control.buffer_is_executing && pipe->multi_buffer_control.buffer_num_to_exec > 0) {
        return true;
    } else {
        return false;
    }
}

/**
 * @brief Execute the next filled buffer
 *
 * - Must have called _buffer_can_exec() before calling this function
 * - Will start the execution of the buffer
 *
 * @param pipe Pipe object
 */
static void _buffer_exec(pipe_t *pipe);

/**
 * @brief Check if a buffer as completed execution
 *
 * This should only be called after receiving a USB_DWC_HAL_CHAN_EVENT_CPLT event to check if a buffer is actually
 * done.
 *
 * @param pipe Pipe object
 * @return true Buffer complete
 * @return false Buffer not complete
 */
static inline bool _buffer_check_done(pipe_t *pipe)
{
    // Only control transfers need to be continued
    if (pipe->ep_char.type != USB_DWC_XFER_TYPE_CTRL) {
        return true;
    }
    // The HW can't handle two transactions with preamble in one frame.
    // TODO: IDF-12986
    if (pipe->ep_char.ls_via_fs_hub) {
        esp_rom_delay_us(1000);
    }
    dma_buffer_block_t *buffer_inflight = pipe->buffers[pipe->multi_buffer_control.rd_idx];
    return (buffer_inflight->flags.ctrl.cur_stg == 2);
}

/**
 * @brief Continue execution of a buffer
 *
 * This should only be called after checking if a buffer has completed execution using _buffer_check_done()
 *
 * @param pipe Pipe object
 */
static void _buffer_exec_cont(pipe_t *pipe);

/**
 * @brief Marks the last executed buffer as complete
 *
 * This should be called on a pipe that has confirmed that a buffer is completed via _buffer_check_done()
 *
 * @param pipe Pipe object
 * @param stop_idx Descriptor index when the buffer stopped execution
 * @param pipe_event Pipe event that caused the buffer to be complete. Use HCD_PIPE_EVENT_NONE for halt request of disconnections
 * @param canceled Whether the buffer was done due to a canceled (i.e., halt request). Must set pipe_event to HCD_PIPE_EVENT_NONE
 */
static inline void _buffer_done(pipe_t *pipe, int stop_idx, hcd_pipe_event_t pipe_event, bool canceled)
{
    // Store the stop_idx and pipe_event for later parsing
    dma_buffer_block_t *buffer_done = pipe->buffers[pipe->multi_buffer_control.rd_idx];
    buffer_done->status_flags.executing = 0;
    buffer_done->status_flags.was_canceled = canceled;
    buffer_done->status_flags.stop_idx = stop_idx;
    buffer_done->status_flags.pipe_event = pipe_event;
    pipe->multi_buffer_control.rd_idx++;
    pipe->multi_buffer_control.buffer_num_to_exec--;
    pipe->multi_buffer_control.buffer_num_to_parse++;
    pipe->multi_buffer_control.buffer_is_executing = 0;
}

/**
 * @brief Checks if a pipe has one or more completed buffers to parse
 *
 * @param pipe Pipe object
 * @return true There are one or more buffers to parse
 * @return false There are no more buffers to parse
 */
static inline bool _buffer_can_parse(pipe_t *pipe)
{
    if (pipe->multi_buffer_control.buffer_num_to_parse > 0) {
        return true;
    } else {
        return false;
    }
}

/**
 * @brief Parse a completed buffer
 *
 * This function will:
 * - Parse the results of an URB from a completed buffer
 * - Put the URB into the done tailq
 *
 * @note This function should only be called on the completion of a buffer
 *
 * @param pipe Pipe object
 * @param stop_idx (For INTR pipes only) The index of the descriptor that follows the last descriptor of the URB. Set to 0 otherwise
 */
static void _buffer_parse(pipe_t *pipe);

/**
 * @brief Marks all buffers pending execution as completed, then parses those buffers
 *
 * @note This should only be called on pipes do not have any currently executing buffers.
 *
 * @param pipe Pipe object
 * @param canceled Whether this flush is due to cancellation
 * @return true One or more buffers were flushed
 * @return false There were no buffers that needed to be flushed
 */
static bool _buffer_flush_all(pipe_t *pipe, bool canceled);

// ------------------------ Pipe ---------------------------

/**
 * @brief Decode a HAL channel error to the corresponding pipe event
 *
 * @param chan_error The HAL channel error
 * @return hcd_pipe_event_t The corresponding pipe error event
 */
static inline hcd_pipe_event_t pipe_decode_error_event(usb_dwc_hal_chan_error_t chan_error);

/**
 * @brief Halt a pipe
 *
 * - Attempts to halt a pipe. Pipe must be active in order to be halted
 * - If the underlying channel has an ongoing transfer, a halt will be requested, then the function will block until the
 *   channel indicates it is halted
 * - If the channel is no on-going transfer, the pipe will simply be marked has halted (thus preventing any further URBs
 *   from being enqueued)
 *
 * @note This function can block
 * @param pipe Pipe object
 * @return
 *    - ESP_OK: Pipe halted (or was already halted)
 */
static esp_err_t _pipe_cmd_halt(pipe_t *pipe);

/**
 * @brief Flush a pipe
 *
 * - Flushing a pipe causes all of its pending URBs to be become done, thus allowing them to be dequeued
 * - The pipe must be halted in order to be flushed
 * - The pipe callback will be run if one or more URBs become done
 *
 * @param pipe Pipe object
 * @return
 *    - ESP_OK: Pipe flushed, pending URBs became done
 *    - ESP_ERR_INVALID_STATE: Pipe is not halted
 */
static esp_err_t _pipe_cmd_flush(pipe_t *pipe);

/**
 * @brief Clear a pipe from its halt
 *
 * - Pipe must be halted in order to be cleared
 * - Clearing a pipe makes it active again
 * - If there are any enqueued URBs, they will executed
 *
 * @param pipe Pipe object
 * @return
 *    - ESP_OK: Pipe cleared and active again
 *    - ESP_ERR_INVALID_STATE: Pipe is not halted, or no enabled device on its port
 */
static esp_err_t _pipe_cmd_clear(pipe_t *pipe);

/**
 * @brief Resync a pipe's data toggle to DATA0
 *
 * - Pipe must be halted, so the underlying channel is disabled and HCTSIZ.Pid can be reprogrammed
 * - Only bulk and interrupt pipes rely on the core-maintained data toggle; control pipes set their
 *   stage PIDs explicitly and isochronous pipes have no data toggle, so both are unaffected
 * - Must only be used when the device endpoint's data toggle was reinitialized to DATA0, i.e. as part
 *   of endpoint halt recovery via CLEAR_FEATURE(ENDPOINT_HALT) (USB 2.0 section 9.4.5)
 *
 * @param pipe Pipe object
 * @return
 *    - ESP_OK: Pipe's data toggle resynced to DATA0
 *    - ESP_ERR_INVALID_STATE: Pipe is not halted
 */
static esp_err_t _pipe_cmd_reset_data_toggle(pipe_t *pipe);

// ------------------------ Port ---------------------------

/**
 * @brief Checks if all pipes are in the halted state
 *
 * @param port Port object
 * @return true All pipes are halted
 * @return false Not all pipes are halted
 */
static bool _port_check_all_pipes_halted(port_t *port);

/**
 * @brief Debounce port after a connection or disconnection event
 *
 * This function should be called after a port connection or disconnect event. This function will execute a debounce
 * delay then check the actual connection/disconnections state.
 *
 * @note This function can block
 * @param port Port object
 * @return true A device is connected
 * @return false No device connected
 */
static bool _port_debounce(port_t *port);

/**
 * @brief Reset all idle pipes
 *
 * This function reapplying initial endpoint characteristics for the underlying HAL channels and synchronizes the cache
 * for the frame list when available.
 *
 * @param port Port object
 */
static void _port_reset_all_pipes(port_t *port);

/**
 * @brief Convert user-provided FIFO configuration to HAL format
 *
 * This function validates and converts a user-defined FIFO configuration into the format expected by the HAL.
 * It ensures that both RX FIFO and Non-Periodic TX FIFO sizes are non-zero.
 *
 * @param[in]  src Pointer to user-defined FIFO settings (HCD format)
 * @param[out] dst Pointer to HAL-compatible FIFO configuration structure
 *
 * @return
 *      - ESP_OK: Conversion successful and values copied
 *      - ESP_ERR_INVALID_SIZE: Either RX FIFO or Non-Periodic TX FIFO is zero
 */
static esp_err_t convert_fifo_config_to_hal_config(const hcd_fifo_settings_t *src, usb_dwc_hal_fifo_config_t *dst);

/**
 * @brief Power ON the port
 *
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Root port is not in a correct state to be powered on
 *    - ESP_OK: Root port powered on
 */
static esp_err_t _port_cmd_power_on(port_t *port);

/**
 * @brief Power OFF the port
 *
 * - If a device is currently connected, this function will cause a disconnect event
 *
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Root port is not in a correct state to be powered off
 *    - ESP_ERR_NOT_ALLOWED: HCLK could not be un-gated
 *    - ESP_OK: Root port powered off
 */
static esp_err_t _port_cmd_power_off(port_t *port);

/**
 * @brief Reset the port
 *
 * - This function issues a reset signal using the timings specified by the USB2.0 spec
 *
 * @note This function can block
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Root port is not in a correct state to be reset
 *    - ESP_ERR_NOT_ALLOWED: HCLK could not be un-gated
 *    - ESP_ERR_INVALID_RESPONSE: Root port state unexpectedly changed during the reset sequence
 *    - ESP_ERR_INVALID_SIZE: Invalid FIFO config
 *    - ESP_OK: Root port reset successful
 */
static esp_err_t _port_cmd_reset(port_t *port);

/**
 * @brief Suspend the port
 *
 * - Port must be enabled in order to to be suspended
 * - All pipes must be halted for the port to be suspended
 * - Suspending the port would effectively:
 *   - perform a suspend sequence: Driving a J-state
 *   - stop Keep Alive/SOF from being sent to the USB Bus and the connected devices
 *   - gate the peripheral's internal clock
 *
 * - This sequence equals to a sequence from the DesignWare Cores USB 2.0 Programming Guide version 4.00a
 *   14.2.2 Clock Gating
 *
 * @note This function can block
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Port is not in a correct state to be suspended, or pipe(s) routed through this port is not halted
 *    - ESP_ERR_INVALID_RESPONSE: Port state unexpectedly changed (for example: device was disconnected)
 *    - ESP_ERR_NOT_FINISHED: Port did not finish the suspending sequence and is not in the suspended state
 *    - ESP_ERR_NOT_ALLOWED: HCLK could not be gated
 *    - ESP_OK: Root port suspended
 */
static esp_err_t _port_cmd_bus_suspend(port_t *port);

#ifdef AUTO_PM_LIGHT_SLEEP
/**
 * @brief Suspend the port from the enter light sleep callback
 *
 * This suspend function is faster, but less safe than the original suspend function
 * It only check the port state and sets the suspend bit on the DWC and assumes the bus has suspended safely
 * Otherwise the port would enter a recovery state upon resuming from the light sleep
 * The peripheral's clock will be gated externally in a light sleep
 *
 * - Port must be enabled in order to to be suspended
 * - All pipes must be halted for the port to be suspended
 * - Suspending the port from enter light sleep callback would effectively:
 *   - perform a suspend sequence: Driving a J-state
 *   - stop Keep Alive/SOF from being sent to the USB Bus and the connected devices
 *
 * @note This function in non-blocking
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Port is not in a correct state to be suspended, or pipe(s) routed through this port is not halted
 *    - ESP_OK: Root port suspended
 */
static esp_err_t _port_cmd_bus_suspend_light_sleep(port_t *port);
#endif // AUTO_PM_LIGHT_SLEEP

/**
 * @brief Resume the port
 *
 * - Port must be suspended in order to be resumed
 * - Resuming the root port would effectively:
 *   - un-gate the peripheral's internal clock
 *   - perform a resume sequence: Toggling K-state for around 20ms
 *   - start sending Keep Alive/SOF to the connected device
 *
 * - This sequence equals to a sequence from the DesignWare Cores USB 2.0 Programming Guide version 4.00a
 *   14.2.2 Clock Gating
 *   Sequence Exiting Suspend State Through Host Initiated Resume
 *            Exiting Suspend State Through Device Initiated Remote Wakeup
 *
 * @note This function can block
 * @note this sequence is used for both resume scenarios: the host initiated and the device initiated (remote wakeup) resume
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Port is not in a correct state to be resumed
 *    - ESP_ERR_NOT_ALLOWED: HCLK could not be un-gated
 *    - ESP_ERR_INVALID_RESPONSE: Port state unexpectedly changed (for example: device was disconnected)
 *    - ESP_OK: Root port resumed
 */
static esp_err_t _port_cmd_bus_resume(port_t *port);

/**
 * @brief Disable the port
 *
 * - All pipes must be halted for the port to be disabled
 * - The port must be enabled or suspended in order to be disabled
 *
 * @note This function can block
 * @param[in] port Pointer to the port object
 * @return
 *    - ESP_ERR_INVALID_STATE: Port is not in a correct state to be disabled, or pipe(s) routed through this port is not halted
 *    - ESP_ERR_NOT_ALLOWED: HCLK could not be un-gated
 *    - ESP_ERR_INVALID_RESPONSE: Port state unexpectedly changed (for example: device was disconnected)
 *    - ESP_OK: Root port disabled
 */
static esp_err_t _port_cmd_disable(port_t *port);

// ----------------------- Events --------------------------

/**
 * @brief Wait for an internal event from a port
 *
 * @note For each port, there can only be one thread/task waiting for an internal port event
 * @note This function is blocking (will exit and re-enter the critical section to do so)
 *
 * @param port Port object
 */
static void _internal_port_event_wait(port_t *port);

/**
 * @brief Notify (from an ISR context) the thread/task waiting for the internal port event
 *
 * @param port Port object
 * @return true A yield is required
 * @return false Whether a yield is required or not
 */
static bool _internal_port_event_notify_from_isr(port_t *port);

/**
 * @brief Wait for an internal event from a particular pipe
 *
 * @note For each pipe, there can only be one thread/task waiting for an internal port event
 * @note This function is blocking (will exit and re-enter the critical section to do so)
 *
 * @param pipe Pipe object
 */
static void _internal_pipe_event_wait(pipe_t *pipe);

/**
 * @brief Notify (from an ISR context) the thread/task waiting for an internal pipe event
 *
 * @param pipe Pipe object
 * @param from_isr Whether this is called from an ISR or not
 * @return true A yield is required
 * @return false Whether a yield is required or not. Always false when from_isr is also false
 */
static bool _internal_pipe_event_notify(pipe_t *pipe, bool from_isr);

// ----------------------------------------------- Interrupt Handling --------------------------------------------------

// ------------------- Internal Event ----------------------

static void _internal_port_event_wait(port_t *port)
{
    // There must NOT be another thread/task already waiting for an internal event
    assert(port->task_waiting_port_notif == NULL);
    port->task_waiting_port_notif = xTaskGetCurrentTaskHandle();
    /* We need to loop as task notifications can come from anywhere. If we this
    was a port event notification, task_waiting_port_notif will have been cleared
    by the notifier. */
    while (port->task_waiting_port_notif != NULL) {
        HCD_EXIT_CRITICAL();
        // Wait to be notified from ISR
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        HCD_ENTER_CRITICAL();
    }
}

static bool _internal_port_event_notify_from_isr(port_t *port)
{
    // There must be a thread/task waiting for an internal event
    assert(port->task_waiting_port_notif != NULL);
    TaskHandle_t task_to_unblock = port->task_waiting_port_notif;
    // Clear task_waiting_port_notif to indicate to the waiter that the unblock was indeed an port event notification
    port->task_waiting_port_notif = NULL;
    // Unblock the thread/task waiting for the notification
    BaseType_t xTaskWoken = pdFALSE;
    // Note: We don't exit the critical section to be atomic. vTaskNotifyGiveFromISR() doesn't block anyways
    vTaskNotifyGiveFromISR(task_to_unblock, &xTaskWoken);
    return (xTaskWoken == pdTRUE);
}

static void _internal_pipe_event_wait(pipe_t *pipe)
{
    // There must NOT be another thread/task already waiting for an internal event
    assert(pipe->task_waiting_pipe_notif == NULL);
    pipe->task_waiting_pipe_notif = xTaskGetCurrentTaskHandle();
    /* We need to loop as task notifications can come from anywhere. If we this
    was a pipe event notification, task_waiting_pipe_notif will have been cleared
    by the notifier. */
    while (pipe->task_waiting_pipe_notif != NULL) {
        // Wait to be unblocked by notified
        HCD_EXIT_CRITICAL();
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        HCD_ENTER_CRITICAL();
    }
}

static bool _internal_pipe_event_notify(pipe_t *pipe, bool from_isr)
{
    // There must be a thread/task waiting for an internal event
    assert(pipe->task_waiting_pipe_notif != NULL);
    TaskHandle_t task_to_unblock = pipe->task_waiting_pipe_notif;
    // Clear task_waiting_pipe_notif to indicate to the waiter that the unblock was indeed an pipe event notification
    pipe->task_waiting_pipe_notif = NULL;
    bool ret;
    if (from_isr) {
        BaseType_t xTaskWoken = pdFALSE;
        // Note: We don't exit the critical section to be atomic. vTaskNotifyGiveFromISR() doesn't block anyways
        // Unblock the thread/task waiting for the pipe notification
        vTaskNotifyGiveFromISR(task_to_unblock, &xTaskWoken);
        ret = (xTaskWoken == pdTRUE);
    } else {
        HCD_EXIT_CRITICAL();
        xTaskNotifyGive(task_to_unblock);
        HCD_ENTER_CRITICAL();
        ret = false;
    }
    return ret;
}

// ----------------- HAL <-> USB helpers --------------------

static usb_speed_t get_usb_port_speed(usb_dwc_speed_t priv)
{
    switch (priv) {
    case USB_DWC_SPEED_LOW: return USB_SPEED_LOW;
    case USB_DWC_SPEED_FULL: return USB_SPEED_FULL;
    case USB_DWC_SPEED_HIGH: return USB_SPEED_HIGH;
    default: abort();
    }
}

// ------------------------------------------ Buffer DMA (split transactions) ------------------------------------------

#if HCD_BUFFER_DMA
/*
The DWC_OTG executes split transactions only in Buffer DMA mode: in Scatter/Gather mode a channel programmed for splits
completes its start split and then never finishes the transaction. With CONFIG_USB_HOST_DWC_SPLIT_TRANSACTIONS, a
high-speed host port runs in Buffer DMA mode, and this engine executes the same QTD lists the rest of the HCD fills and
parses: it programs one channel run per QTD (per packet for split transactions), writes each QTD's status back as the
Scatter/Gather DMA would, and reports the same channel events. Periodic channels are started from the SOF interrupt
according to the HAL's frame list, since Buffer DMA mode has no periodic scheduler.
*/

#define BD_HCCHAR_EPDIR         (1U << 15)
#define BD_HCCHAR_EC_SHIFT      20
#define BD_HCCHAR_EC_MASK       (3U << 20)
#define BD_HCCHAR_ODDFRM        (1U << 29)
#define BD_HCCHAR_CHDIS         (1U << 30)
#define BD_HCCHAR_CHENA         (1U << 31)
#define BD_HCSPLT_COMPSPLT      (1U << 16)
#define BD_HCSPLT_XACTPOS_SHIFT 14
#define BD_HCSPLT_XACTPOS_MASK  (3U << 14)
#define BD_XACTPOS_MID          0U  // Split payload positions (HCSPLT.XactPos)
#define BD_XACTPOS_END          1U
#define BD_XACTPOS_BEGIN        2U
#define BD_XACTPOS_ALL          3U
#define BD_PID_MDATA            3U
#define BD_HCTSIZ_XFERSIZE_MASK 0x7FFFFU
#define BD_HCTSIZ_PKTCNT_SHIFT  19
#define BD_HCTSIZ_PKTCNT_MASK   0x3FFU
#define BD_HCTSIZ_PID_SHIFT     29
#define BD_HCTSIZ_PID_MASK      (3U << 29)
#define BD_HCTSIZ_DOPNG         (1U << 31)
#define BD_PID_DATA0            0U
#define BD_PID_DATA2            1U
#define BD_PID_DATA1            2U
#define BD_PID_SETUP            3U

#define BD_QTD_SIZE_MASK        0x1FFFFU
#define BD_QTD_SETUP            (1U << 24)
#define BD_QTD_IOC              (1U << 25)  // Set on the QTD that halts the channel (USB_DWC_HAL_XFER_DESC_FLAG_HOC)
#define BD_QTD_STATUS_SHIFT     28
#define BD_QTD_STATUS_MASK      (3U << 28)
#define BD_QTD_ACTIVE           (1U << 31)

#define BD_MAX_ERRORS           3   // Consecutive transaction errors before a transfer fails
#define BD_MAX_CSPLIT_NYETS     6   // Periodic complete splits answered NYET before the (micro)frame is given up
#define BD_QUICK_NAKS           8   // Bulk and control split NAKs retried a microframe later, after data moved
#define BD_TT_UFRAME_BYTES      188 // The most a translator takes of an OUT payload in one microframe
#define BD_ISOC_CSPLIT_FIRST    2   // Microframes from an isochronous IN start split to its first complete split
#define BD_ISOC_CSPLIT_LAST     7   // The last microframe of the frame an isochronous IN complete split may run in

static inline bool bd_is_periodic(const pipe_t *pipe)
{
    return pipe->ep_char.type == USB_DWC_XFER_TYPE_INTR || pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS;
}

static inline bool bd_is_in(const pipe_t *pipe)
{
    return pipe->chan_obj->regs->hcchar_reg.val & BD_HCCHAR_EPDIR;
}

static inline uint32_t bd_frnum(const port_t *port)
{
    return usb_dwc_hal_port_get_cur_frame_num(port->hal) & 0x3FFF;
}

static inline usb_dwc_ll_dma_qtd_t *bd_qtd(pipe_t *pipe)
{
    return &((usb_dwc_ll_dma_qtd_t *)pipe->bdma.list)[pipe->bdma.idx];
}

static inline void bd_qtd_writeback(pipe_t *pipe, usb_dwc_ll_dma_qtd_t *qtd, uint32_t rem_len, uint32_t status)
{
    uint32_t val = qtd->buffer_status_val;
    val &= ~(BD_QTD_SIZE_MASK | BD_QTD_STATUS_MASK | BD_QTD_ACTIVE);
    val |= (rem_len & BD_QTD_SIZE_MASK) | (status << BD_QTD_STATUS_SHIFT);
    qtd->buffer_status_val = val;
    // No cache sync: in Buffer DMA mode only the CPU reads and writes the list (see BD_LIST_SYNC)
}

static inline void bd_wait(pipe_t *pipe)
{
    port_t *port = pipe->port;
    pipe->bdma.state = BD_STATE_WAIT;
    if (port->bdma_wait_mask == 0) {
        usb_dwc_ll_gintsts_clear_intrs(port->hal->dev, USB_DWC_LL_INTR_CORE_SOF);
        usb_dwc_ll_gintmsk_en_intrs(port->hal->dev, USB_DWC_LL_INTR_CORE_SOF);
    }
    port->bdma_wait_mask |= 1U << pipe->chan_obj->flags.chan_idx;
}

static inline void bd_unwait(pipe_t *pipe)
{
    port_t *port = pipe->port;
    uint32_t bit = 1U << pipe->chan_obj->flags.chan_idx;
    if (port->bdma_wait_mask & bit) {
        port->bdma_wait_mask &= ~bit;
        if (port->bdma_wait_mask == 0) {
            usb_dwc_ll_gintmsk_dis_intrs(port->hal->dev, USB_DWC_LL_INTR_CORE_SOF);
        }
    }
}

/**
 * @brief Start the channel on what is left of the current QTD
 *
 * @param odd For a periodic channel, start it in the next odd (rather than even) (micro)frame
 */
static void bd_arm(pipe_t *pipe, bool odd)
{
    bdma_t *bd = &pipe->bdma;
    volatile usb_dwc_host_chan_regs_t *regs = pipe->chan_obj->regs;
    usb_dwc_ll_dma_qtd_t *qtd = bd_qtd(pipe);
    const uint32_t mps = pipe->ep_char.mps;
    const bool is_in = bd_is_in(pipe);
    const bool split = pipe->tt_hub_addr != 0;
    const uint32_t size = qtd->buffer_status_val & BD_QTD_SIZE_MASK;
    const uint32_t rem = size - bd->done;
    uint32_t len;
    uint32_t pkts;
    uint32_t xactpos = BD_XACTPOS_ALL;
    if (split && pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
        pkts = 1;
        if (is_in) {
            // A start split carries no data, and each complete split returns what has arrived so far
            len = (rem < mps) ? rem : mps;
        } else {
            // The translator takes at most 188 bytes of an OUT payload a microframe, so a bigger one goes as a
            // start split in each of several consecutive microframes: BEGIN, MID..., END
            len = (rem > BD_TT_UFRAME_BYTES) ? BD_TT_UFRAME_BYTES : rem;
            if (bd->done == 0) {
                xactpos = (rem > BD_TT_UFRAME_BYTES) ? BD_XACTPOS_BEGIN : BD_XACTPOS_ALL;
            } else {
                xactpos = (rem > BD_TT_UFRAME_BYTES) ? BD_XACTPOS_MID : BD_XACTPOS_END;
            }
        }
    } else if (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
        // One (micro)frame's worth: up to three packets on a high-bandwidth high-speed endpoint
        len = rem;
        pkts = (len == 0) ? 1 : (len + mps - 1) / mps;
    } else if (split || pipe->ep_char.type == USB_DWC_XFER_TYPE_INTR) {
        // A split moves one packet, and an interrupt QTD is one packet in its own (micro)frame
        len = (rem < mps) ? rem : mps;
        pkts = 1;
    } else {
        len = rem;
        pkts = (len == 0) ? 1 : (len + mps - 1) / mps;
        if (pkts > BD_HCTSIZ_PKTCNT_MASK) {
            pkts = BD_HCTSIZ_PKTCNT_MASK;
            len = pkts * mps;
        }
    }
    bd->run_len = len;
    bd->run_pkts = pkts;

    uint32_t pid = regs->hctsiz_reg.val & BD_HCTSIZ_PID_MASK;   // The data toggle the last run left
    if (qtd->buffer_status_val & BD_QTD_SETUP) {
        pid = BD_PID_SETUP << BD_HCTSIZ_PID_SHIFT;
    } else if (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
        uint32_t iso_pid = (is_in && pkts == 3) ? BD_PID_DATA2 : (is_in && pkts == 2) ? BD_PID_DATA1 : BD_PID_DATA0;
        pid = iso_pid << BD_HCTSIZ_PID_SHIFT;
    }
    uint32_t hctsiz = (len & BD_HCTSIZ_XFERSIZE_MASK) | ((pkts & BD_HCTSIZ_PKTCNT_MASK) << BD_HCTSIZ_PKTCNT_SHIFT) | pid;
    if (bd->ping && !is_in && !split) {
        hctsiz |= BD_HCTSIZ_DOPNG;
    }
    regs->hctsiz_reg.val = hctsiz;
    if (pipe->split_in_buf != NULL) {
        // The parts of a packet come in sizes of the translator's choosing, so one may start at an address the DMA
        // can't write to: each lands at the start of a buffer of its own, and is copied on from there
        regs->hcdma_reg.val = (uint32_t)pipe->split_in_buf;
    } else {
        regs->hcdma_reg.val = (uint32_t)(qtd->buffer + bd->done);
    }
    if (split) {
        uint32_t hcsplt = regs->hcsplt_reg.val & ~(BD_HCSPLT_COMPSPLT | BD_HCSPLT_XACTPOS_MASK);
        hcsplt |= xactpos << BD_HCSPLT_XACTPOS_SHIFT;
        if (bd->csplit) {
            hcsplt |= BD_HCSPLT_COMPSPLT;
        }
        regs->hcsplt_reg.val = hcsplt;
    }
    uint32_t ec = (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) ? pkts : 1;
    uint32_t hcchar = regs->hcchar_reg.val & ~(BD_HCCHAR_CHDIS | BD_HCCHAR_CHENA | BD_HCCHAR_ODDFRM | BD_HCCHAR_EC_MASK);
    hcchar |= ec << BD_HCCHAR_EC_SHIFT;
    if (bd_is_periodic(pipe) && odd) {
        hcchar |= BD_HCCHAR_ODDFRM;
    }
    regs->hcchar_reg.val = hcchar | BD_HCCHAR_CHENA;
    bd_unwait(pipe);
    bd->at_set = 0;
    bd->state = BD_STATE_RUN;
}

/**
 * @brief Isochronous split: wait for a given microframe to run in
 */
static inline void bd_wait_for(pipe_t *pipe, uint32_t uframe)
{
    pipe->bdma.at = uframe & 0x3FFF;
    pipe->bdma.at_set = 1;
    bd_wait(pipe);
}

/**
 * @brief Isochronous split: start the channel for a microframe, which is the next one or the current one
 */
static inline void bd_arm_uf(pipe_t *pipe, uint32_t uframe)
{
    pipe->bdma.uf = uframe & 0x3FFF;
    bd_arm(pipe, uframe & 1);
}

/**
 * @brief Isochronous split: run the next part of the packet in a given microframe
 *
 * The translator expects each part in its own microframe, so the microframe is counted from the one the last run was
 * started for, not from when its interrupt is handled: that can come in the microframe after, behind high-speed
 * traffic. A run due in the current microframe is still started for it, which the channel makes if there is time
 * left (and reports a frame overrun if not).
 *
 * @return false if that microframe has gone by
 */
static bool bd_isoc_split_run(pipe_t *pipe, uint32_t uframe)
{
    uframe &= 0x3FFF;
    const uint32_t ahead = (uframe - bd_frnum(pipe->port)) & 0x3FFF;
    if (ahead >= 8) {
        return false;
    }
    if (ahead >= 2) {
        bd_wait_for(pipe, uframe);
    } else {
        bd_arm_uf(pipe, uframe);
    }
    return true;
}

/**
 * @brief Start a periodic channel for the next (micro)frame
 */
static inline void bd_arm_next(pipe_t *pipe)
{
    bd_arm(pipe, (bd_frnum(pipe->port) + 1) & 1);
}

/**
 * @brief Start the channel again on the current QTD: at once, or for a periodic channel or a throttled retry, from the
 * SOF interrupt
 */
static inline void bd_retry(pipe_t *pipe, bool now)
{
    if (now) {
        if (bd_is_periodic(pipe)) {
            bd_arm_next(pipe);
        } else {
            bd_arm(pipe, false);
        }
    } else {
        bd_wait(pipe);
    }
}

static usb_dwc_hal_chan_event_t bd_end(pipe_t *pipe, usb_dwc_hal_chan_event_t event, int stop_idx)
{
    bdma_t *bd = &pipe->bdma;
    bd_unwait(pipe);
    bd->state = BD_STATE_IDLE;
    bd->halt_req = 0;
    bd->stop_idx = stop_idx;
    pipe->chan_obj->flags.active = 0;
    return event;
}

/**
 * @brief A bulk or control split ended in transaction errors: the translator may still hold the transaction in its
 * buffer, where it would wait for a complete split that never comes. Owe the translator a Clear_TT_Buffer request
 * (USB 2.0, 11.24.2.3), which the hub driver sends on the translator's hub's control pipe.
 */
static void bd_owe_tt_clear(pipe_t *pipe)
{
    port_t *port = pipe->port;
    const usb_dwc_hal_ep_char_t *ep = &pipe->ep_char;
    const bool is_in = (ep->type == USB_DWC_XFER_TYPE_CTRL) ? false : (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK);
    const uint16_t ep_type = (ep->type == USB_DWC_XFER_TYPE_CTRL) ? 0 : 2;
    const uint16_t value = (ep->bEndpointAddress & 0x0F) | ((ep->dev_addr & 0x7F) << 4) | (ep_type << 11)
                           | (is_in ? (1U << 15) : 0);
    for (int i = 0; i < port->tt_clears_num; i++) {
        if (port->tt_clears[i].hub_addr == pipe->tt_hub_addr && port->tt_clears[i].value == value) {
            return;     // Already owed
        }
    }
    if (port->tt_clears_num >= HCD_TT_CLEARS_MAX) {
        return;         // The hub driver is behind; the oldest requests will clear what they can
    }
    port->tt_clears[port->tt_clears_num++] = (hcd_tt_clear_t) {
        .hub_addr = pipe->tt_hub_addr,
        .tt_port = pipe->tt_port_num,
        .value = value,
    };
    port->tt_clears_notify = true;
}

static inline usb_dwc_hal_chan_event_t bd_error(pipe_t *pipe, usb_dwc_hal_chan_error_t error)
{
    if (error == USB_DWC_HAL_CHAN_ERROR_XCS_XACT && pipe->tt_hub_addr != 0 && !bd_is_periodic(pipe)) {
        bd_owe_tt_clear(pipe);
    }
    pipe->chan_obj->error = error;
    return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_ERROR, pipe->bdma.idx);
}

/**
 * @brief Stop at a halt request. A bulk QTD that has already moved bytes completes short instead, so the bytes reach
 * the transfer rather than being dropped with it.
 */
static usb_dwc_hal_chan_event_t bd_halt_point(pipe_t *pipe)
{
    bdma_t *bd = &pipe->bdma;
    bd->halt_req = 0;
    if (bd->done > 0 && pipe->ep_char.type == USB_DWC_XFER_TYPE_BULK) {
        usb_dwc_ll_dma_qtd_t *qtd = bd_qtd(pipe);
        uint32_t size = qtd->buffer_status_val & BD_QTD_SIZE_MASK;
        bd_qtd_writeback(pipe, qtd, size - bd->done, USB_DWC_LL_QTD_STATUS_SUCCESS);
        bd->done = 0;
        return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_CPLT, (bd->idx + 1) % bd->len);
    }
    return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_HALT_REQ, bd->idx);
}

/**
 * @brief Go on with the transfer, or stop if a halt was requested. A split whose start split the translator took is
 * finished first: the translator has already answered the device, so its result exists only in the translator.
 */
static usb_dwc_hal_chan_event_t bd_go_on(pipe_t *pipe, bool now)
{
    if (pipe->bdma.halt_req && !(pipe->tt_hub_addr != 0 && pipe->bdma.csplit)) {
        return bd_halt_point(pipe);
    }
    bd_retry(pipe, now);
    return USB_DWC_HAL_CHAN_EVENT_NONE;
}

/**
 * @brief The current QTD has moved all it will move: write its status back, then go on to the next QTD or complete
 */
static usb_dwc_hal_chan_event_t bd_qtd_done(pipe_t *pipe, bool short_in)
{
    bdma_t *bd = &pipe->bdma;
    usb_dwc_ll_dma_qtd_t *qtd = bd_qtd(pipe);
    uint32_t size = qtd->buffer_status_val & BD_QTD_SIZE_MASK;
    bool halt = (qtd->buffer_status_val & BD_QTD_IOC) || short_in;
    bd_qtd_writeback(pipe, qtd, size - bd->done, USB_DWC_LL_QTD_STATUS_SUCCESS);
    if (bd->halt_req && pipe->ep_char.type != USB_DWC_XFER_TYPE_BULK) {
        // Only a bulk transfer can end early with what it has; anything else is canceled
        bd->done = 0;
        return bd_halt_point(pipe);
    }
    bd->done = 0;
    bd->ping = 0;
    int next = bd->idx + 1;
    if (halt || next >= bd->len) {
        // As in Scatter/Gather mode, the reported QTD index is the one after the QTD that halted the channel
        return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_CPLT, next % bd->len);
    }
    bd->idx = next;
    return bd_go_on(pipe, !bd_is_periodic(pipe));  // An interrupt QTD waits for its own (micro)frame
}

/**
 * @brief Isochronous: the QTD for this (micro)frame is done, or was missed. Go on to the next scheduled one.
 */
static usb_dwc_hal_chan_event_t bd_isoc_next(pipe_t *pipe)
{
    bdma_t *bd = &pipe->bdma;
    if (bd->idx == bd->hoc_idx) {
        return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_CPLT, bd->idx);
    }
    bd->idx = (bd->idx + bd->interval) % bd->len;
    bd->done = 0;
    bd->csplit = 0;
    bd->nyets = 0;
    bd->at_set = 0;
    bd_wait(pipe);
    return USB_DWC_HAL_CHAN_EVENT_NONE;
}

/**
 * @brief Isochronous split: the run for the current QTD has ended. Go on with the packet in a later microframe of
 * this frame, or write its QTD back and go on to the next one.
 *
 * An OUT packet goes to the translator in start splits of up to 188 bytes, one per consecutive microframe, with no
 * handshake. An IN packet is asked for with one start split; the translator runs the full-speed transaction in the
 * microframe after, and complete splits from two microframes after the start split collect it: NYET while nothing
 * has arrived yet, MDATA with each part while more is to come, DATA0 with the last part.
 */
static usb_dwc_hal_chan_event_t bd_isoc_split(pipe_t *pipe, uint32_t hcint, uint32_t moved)
{
    bdma_t *bd = &pipe->bdma;
    volatile usb_dwc_host_chan_regs_t *regs = pipe->chan_obj->regs;
    usb_dwc_ll_dma_qtd_t *qtd = bd_qtd(pipe);
    const uint32_t size = qtd->buffer_status_val & BD_QTD_SIZE_MASK;
    bool ok = false;
    if (hcint & (USB_DWC_LL_INTR_CHAN_XACTERR | USB_DWC_LL_INTR_CHAN_BBLEER | USB_DWC_LL_INTR_CHAN_FRMOVRUN
                 | USB_DWC_LL_INTR_CHAN_DATATGLERR | USB_DWC_LL_INTR_CHAN_STALL | USB_DWC_LL_INTR_CHAN_AHBERR)) {
        ok = false;
    } else if (!bd_is_in(pipe)) {
        if (hcint & (USB_DWC_LL_INTR_CHAN_XFERCOMPL | USB_DWC_LL_INTR_CHAN_ACK)) {
            bd->done += bd->run_len;
            if (bd->done < size) {
                // The next part of the payload, in the very next microframe
                if (bd_isoc_split_run(pipe, bd->uf + 1)) {
                    return USB_DWC_HAL_CHAN_EVENT_NONE;
                }
            } else {
                ok = true;
            }
        }
    } else if (!bd->csplit) {
        if (hcint & (USB_DWC_LL_INTR_CHAN_ACK | USB_DWC_LL_INTR_CHAN_XFERCOMPL)) {
            bd->csplit = 1;
            bd->nyets = 0;
            if (bd_isoc_split_run(pipe, bd->uf + BD_ISOC_CSPLIT_FIRST)) {
                return USB_DWC_HAL_CHAN_EVENT_NONE;
            }
        }
    } else if (hcint & USB_DWC_LL_INTR_CHAN_XFERCOMPL) {
        if (moved > size - bd->done) {
            moved = size - bd->done;
        }
        if (moved > 0) {
#if CACHED_MEMORY_SYNC
            esp_cache_msync(pipe->split_in_buf, pipe->split_in_buf_len, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
#endif
            memcpy(qtd->buffer + bd->done, pipe->split_in_buf, moved);
#if CACHED_MEMORY_SYNC
            esp_cache_msync(qtd->buffer + bd->done, moved, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
#endif
        }
        bd->done += moved;
        uint32_t pid = (regs->hctsiz_reg.val & BD_HCTSIZ_PID_MASK) >> BD_HCTSIZ_PID_SHIFT;
        if (pid == BD_PID_MDATA && moved > 0 && bd->done < size && (bd->uf & 7) < BD_ISOC_CSPLIT_LAST) {
            // More of the packet is on its way
            if (bd_isoc_split_run(pipe, bd->uf + 1)) {
                return USB_DWC_HAL_CHAN_EVENT_NONE;
            }
        } else {
            ok = true;
        }
    } else if ((hcint & USB_DWC_LL_INTR_CHAN_NYET) && (bd->uf & 7) < BD_ISOC_CSPLIT_LAST) {
        bd->nyets++;
        // Nothing yet: ask again in the next microframe
        if (bd_isoc_split_run(pipe, bd->uf + 1)) {
            return USB_DWC_HAL_CHAN_EVENT_NONE;
        }
    }
    // A missed or failed packet is reported in its QTD, not retried
    bd_qtd_writeback(pipe, qtd, ok ? size - bd->done : size, ok ? USB_DWC_LL_QTD_STATUS_SUCCESS : USB_DWC_LL_QTD_STATUS_PKTERR);
    return bd_isoc_next(pipe);
}

/**
 * @brief Isochronous: start the channel if the next (micro)frame is the current QTD's, skipping any QTD whose
 * (micro)frame has already gone by
 *
 * @return USB_DWC_HAL_CHAN_EVENT_CPLT if the last QTD was skipped, else USB_DWC_HAL_CHAN_EVENT_NONE
 */
static usb_dwc_hal_chan_event_t bd_isoc_slot(pipe_t *pipe, uint32_t next_slot)
{
    next_slot &= XFER_LIST_LEN_ISOC - 1;
    bdma_t *bd = &pipe->bdma;
    for (int guard = 0; guard < XFER_LIST_LEN_ISOC; guard++) {
        uint32_t ahead = ((uint32_t)bd->idx - next_slot) & (XFER_LIST_LEN_ISOC - 1);
        if (ahead == 0) {
            if (bd_qtd(pipe)->buffer_status_val & BD_QTD_ACTIVE) {
                bd_arm(pipe, next_slot & 1);
                return USB_DWC_HAL_CHAN_EVENT_NONE;
            }
        } else if (ahead < XFER_LIST_LEN_ISOC / 2) {
            return USB_DWC_HAL_CHAN_EVENT_NONE;    // Its (micro)frame is still to come
        }
        // Missed: the QTD stays active, which the HCD parses as not executed
        if (bd->idx == bd->hoc_idx) {
            return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_CPLT, bd->idx);
        }
        bd->idx = (bd->idx + bd->interval) % bd->len;
    }
    return USB_DWC_HAL_CHAN_EVENT_NONE;
}

static void bd_activate(pipe_t *pipe, void *xfer_desc_list, int desc_list_len, int start_idx)
{
    bdma_t *bd = &pipe->bdma;
    usb_dwc_hal_chan_t *chan_obj = pipe->chan_obj;
    assert(!chan_obj->flags.active);
    bd->list = xfer_desc_list;
    bd->buffer = pipe->buffers[pipe->multi_buffer_control.rd_idx];
    bd->len = desc_list_len;
    bd->idx = start_idx;
    bd->done = 0;
    bd->errors = 0;
    bd->nyets = 0;
    bd->quick_naks = BD_QUICK_NAKS;
    bd->csplit = 0;
    bd->ping = 0;
    bd->halt_req = 0;
    bd->at_set = 0;
    chan_obj->flags.active = 1;
    usb_dwc_ll_hctsiz_set_dopng(chan_obj->regs, false);
    switch (pipe->ep_char.type) {
    case USB_DWC_XFER_TYPE_ISOCHRONOUS: {
        int interval = pipe->ep_char.periodic.interval;
        bd->interval = (interval > XFER_LIST_LEN_ISOC) ? XFER_LIST_LEN_ISOC : (interval < 1 ? 1 : interval);
        // The last filled QTD, found by walking the schedule from the first
        int idx = start_idx;
        bd->hoc_idx = start_idx;
        for (int i = 0; i < XFER_LIST_LEN_ISOC; i++) {
            usb_dwc_ll_dma_qtd_t *qtd = &((usb_dwc_ll_dma_qtd_t *)xfer_desc_list)[idx];
            if (!(qtd->buffer_status_val & BD_QTD_ACTIVE)) {
                break;
            }
            bd->hoc_idx = idx;
            if (qtd->buffer_status_val & BD_QTD_IOC) {
                break;
            }
            idx = (idx + bd->interval) % XFER_LIST_LEN_ISOC;
        }
        // A buffer that follows on from the last one starts in the very next (micro)frame: waiting for the SOF
        // interrupt would miss it
        if (pipe->tt_hub_addr == 0
                && (((uint32_t)start_idx - bd_frnum(pipe->port) - 1) & (XFER_LIST_LEN_ISOC - 1)) == 0) {
            bd_arm_next(pipe);
        } else {
            bd_wait(pipe);
        }
        break;
    }
    case USB_DWC_XFER_TYPE_INTR:
        bd_wait(pipe);
        break;
    default:
        bd_arm(pipe, false);
        break;
    }
}

static bool bd_request_halt(pipe_t *pipe)
{
    bdma_t *bd = &pipe->bdma;
    usb_dwc_hal_chan_t *chan_obj = pipe->chan_obj;
    if (!chan_obj->flags.active) {
        return true;
    }
    if (bd->state == BD_STATE_RUN) {
        // The channel halted interrupt reports the halt
        bd->halt_req = 1;
        if (pipe->tt_hub_addr != 0 && bd->csplit) {
            return false;   // A complete split: let it collect the translator's result
        }
        usb_dwc_ll_hcchar_disable_chan(chan_obj->regs);
        return false;
    }
    // Waiting for its (micro)frame: nothing is on the bus. The next SOF interrupt reports the halt.
    bd->halt_req = 1;
    return false;
}

/**
 * @brief The pipe is being marked halted without a halt request (its port is gone): forget its schedule
 */
static void bd_mark_halted(pipe_t *pipe)
{
    if (pipe->bdma.state != BD_STATE_IDLE || pipe->chan_obj->flags.active) {
        bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_NONE, pipe->bdma.idx);
    }
}

/**
 * @brief A channel interrupt in Buffer DMA mode: only the channel halted interrupt is unmasked, and HCINT says why
 */
static usb_dwc_hal_chan_event_t bd_decode_intr(pipe_t *pipe)
{
    bdma_t *bd = &pipe->bdma;
    volatile usb_dwc_host_chan_regs_t *regs = pipe->chan_obj->regs;
    uint32_t hcint = usb_dwc_ll_hcint_read_and_clear_intrs(regs);
    if (!(hcint & USB_DWC_LL_INTR_CHAN_CHHLTD) || bd->state != BD_STATE_RUN) {
        return USB_DWC_HAL_CHAN_EVENT_NONE;
    }
    bd->state = BD_STATE_IDLE;
    if (bd->halt_req && (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS
                         || (hcint & (USB_DWC_LL_INTR_CHAN_STALL | USB_DWC_LL_INTR_CHAN_BBLEER | USB_DWC_LL_INTR_CHAN_AHBERR)))) {
        bd->halt_req = 0;
        return bd_end(pipe, USB_DWC_HAL_CHAN_EVENT_HALT_REQ, bd->idx);
    }
    const bool is_in = bd_is_in(pipe);
    const bool periodic = bd_is_periodic(pipe);
    const bool split = pipe->tt_hub_addr != 0;
    const uint32_t mps = pipe->ep_char.mps;
    const uint32_t hctsiz = regs->hctsiz_reg.val;
    const uint32_t left_bytes = hctsiz & BD_HCTSIZ_XFERSIZE_MASK;
    const uint32_t left_pkts = (hctsiz >> BD_HCTSIZ_PKTCNT_SHIFT) & BD_HCTSIZ_PKTCNT_MASK;
    uint32_t moved;
    if (is_in) {
        moved = bd->run_len - left_bytes;
    } else {
        moved = (bd->run_pkts - left_pkts) * mps;
        if (moved > bd->run_len) {
            moved = bd->run_len;
        }
    }

    if (hcint & USB_DWC_LL_INTR_CHAN_STALL) {
        return bd_error(pipe, USB_DWC_HAL_CHAN_ERROR_STALL);
    }
    if (hcint & USB_DWC_LL_INTR_CHAN_BBLEER) {
        return bd_error(pipe, USB_DWC_HAL_CHAN_ERROR_PKT_BBL);
    }
    if (hcint & USB_DWC_LL_INTR_CHAN_AHBERR) {
        return bd_error(pipe, USB_DWC_HAL_CHAN_ERROR_XCS_XACT);
    }

    if (split && pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
        return bd_isoc_split(pipe, hcint, moved);
    }
    if (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
        // One try per (micro)frame: a failed packet is reported in its QTD, not retried
        usb_dwc_ll_dma_qtd_t *qtd = bd_qtd(pipe);
        bool ok = hcint & USB_DWC_LL_INTR_CHAN_XFERCOMPL;
        uint32_t size = qtd->buffer_status_val & BD_QTD_SIZE_MASK;
        bd_qtd_writeback(pipe, qtd, ok ? size - moved : size, ok ? USB_DWC_LL_QTD_STATUS_SUCCESS : USB_DWC_LL_QTD_STATUS_PKTERR);
        usb_dwc_hal_chan_event_t event = bd_isoc_next(pipe);
        if (event == USB_DWC_HAL_CHAN_EVENT_NONE && !split) {
            event = bd_isoc_slot(pipe, (bd_frnum(pipe->port) + 1) & 0x3FFF);
        }
        return event;
    }

    if (hcint & (USB_DWC_LL_INTR_CHAN_XACTERR | USB_DWC_LL_INTR_CHAN_DATATGLERR | USB_DWC_LL_INTR_CHAN_FRMOVRUN)) {
        if (split && periodic) {   // TEST ONLY
            if (hcint & USB_DWC_LL_INTR_CHAN_XACTERR) s_dbg_cnt[bd->csplit ? 1 : 0]++;
            if (hcint & USB_DWC_LL_INTR_CHAN_DATATGLERR) s_dbg_cnt[2]++;
            if (hcint & USB_DWC_LL_INTR_CHAN_FRMOVRUN) s_dbg_cnt[bd->csplit ? 4 : 3]++;
        }
        if ((hcint & USB_DWC_LL_INTR_CHAN_XACTERR) && ++bd->errors >= BD_MAX_ERRORS) {
            return bd_error(pipe, USB_DWC_HAL_CHAN_ERROR_XCS_XACT);
        }
        if (!split) {
            bd->done += moved;
        }
        if (split && bd->csplit && !periodic && (hcint & USB_DWC_LL_INTR_CHAN_XACTERR)) {
            // A bulk or control translator keeps its result until a complete split collects it: ask again
            return bd_go_on(pipe, true);
        }
        // Otherwise a split starts the packet over with a start split
        bd->csplit = 0;
        bd->nyets = 0;
        return bd_go_on(pipe, !periodic);
    }

    if (split) {
        const uint32_t dbg_now = bd_frnum(pipe->port);  // TEST ONLY
        if (periodic && bd->csplit) {
            if (bd->dbg_n < 16) bd->dbg_offs[bd->dbg_n++] = (dbg_now - bd->dbg_ss) & 0xFF;
            uint32_t gap = (dbg_now - bd->dbg_last) & 0x3FFF;
            if (gap > bd->dbg_maxgap) bd->dbg_maxgap = gap > 255 ? 255 : gap;
            bd->dbg_last = dbg_now;
        }
        if (!bd->csplit) {
            if (hcint & USB_DWC_LL_INTR_CHAN_ACK) {
                if (periodic) {  // TEST ONLY
                    bd->dbg_ss = dbg_now;
                    bd->dbg_last = dbg_now;
                    bd->dbg_maxgap = 0;
                    bd->dbg_n = 0;
                    s_ss_uf[dbg_now & 7]++;
                }
                // The translator took the start split: ask for the result
                bd->csplit = 1;
                bd->errors = 0;
                if (pipe->ep_char.type == USB_DWC_XFER_TYPE_INTR) {
                    // The full-speed transaction runs in Y+1, so the result can be collected from Y+2 on. Started
                    // from the SOF interrupt for that microframe rather than from this interrupt: a complete split
                    // that slips a microframe finds the result already dropped by the translator.
                    bd->at = (bd->uf + 2) & 0x3FFF;
                    bd->at_set = 1;
                    return bd_go_on(pipe, false);
                }
                return bd_go_on(pipe, true);
            }
            // NAK (or NYET): the translator's buffer is busy. Try again in the next frame (bd_sof() says when).
            return bd_go_on(pipe, false);
        }
        if (hcint & USB_DWC_LL_INTR_CHAN_NYET) {
            // Not yet: the full-speed transaction is still on its way
            if (bd->nyets < UINT8_MAX) {
                bd->nyets++;
            }
            if (periodic && bd->nyets > BD_MAX_CSPLIT_NYETS) {
                s_dbg_cnt[5]++;  // TEST ONLY
                s_fail_gap[bd->dbg_maxgap < 7 ? bd->dbg_maxgap : 7]++;
                s_fail_ss[bd->dbg_ss & 7]++;
                if (s_fail_log_n < 8) {
                    s_fail_log[s_fail_log_n][0] = bd->dbg_n;
                    for (int k = 0; k < 16; k++) s_fail_log[s_fail_log_n][k + 1] = bd->dbg_offs[k];
                    s_fail_log_n++;
                }
                { uint32_t span = (dbg_now - bd->dbg_ss) & 0x3FFF; s_fail_span[span < 15 ? span : 15]++; }
                bd->csplit = 0;
                bd->nyets = 0;
                return bd_go_on(pipe, false);
            }
            if (pipe->ep_char.type == USB_DWC_XFER_TYPE_INTR) {
                bd->at = (bd->uf + 1) & 0x3FFF;
                bd->at_set = 1;
                return bd_go_on(pipe, false);
            }
            // Ask again in the next microframe (a periodic channel is started for it now; a bulk or control one
            // waits for its start of frame interrupt). Asking at once would only be answered NYET again.
            return bd_go_on(pipe, periodic);
        }
        if ((hcint & USB_DWC_LL_INTR_CHAN_NAK) && !(hcint & USB_DWC_LL_INTR_CHAN_XFERCOMPL)) {
            // The device NAKed: start over in the next frame (bd_sof() says when), or the next interval for a
            // periodic endpoint. A bulk or control complete split answered NYET first waited for a start of
            // microframe, so the try that just ended began a microframe ago: while quick retries are left, the start
            // split goes again now. Waiting for another microframe would make each retry cost two.
            const bool waited = bd->nyets > 0;
            bd->csplit = 0;
            bd->nyets = 0;
            if (!periodic && waited && bd->quick_naks) {
                bd->quick_naks--;
                return bd_go_on(pipe, true);
            }
            return bd_go_on(pipe, false);
        }
        if (hcint & (USB_DWC_LL_INTR_CHAN_XFERCOMPL | USB_DWC_LL_INTR_CHAN_ACK)) {
            if (periodic && is_in) {  // TEST ONLY: periodic IN split completions
                s_dbg_cnt[6]++;
                s_dbg_ny[bd->nyets < 15 ? bd->nyets : 15]++;
                s_ok_gap[bd->dbg_maxgap < 7 ? bd->dbg_maxgap : 7]++;
                if (s_ok_log_n < 4) {
                    s_ok_log[s_ok_log_n][0] = bd->dbg_n;
                    for (int k = 0; k < 16; k++) s_ok_log[s_ok_log_n][k + 1] = bd->dbg_offs[k];
                    s_ok_log_n++;
                }
                { uint32_t span = (dbg_now - bd->dbg_ss) & 0x3FFF; s_ok_span[span < 15 ? span : 15]++; }
            }
            bd->csplit = 0;
            bd->nyets = 0;
            bd->errors = 0;
            bd->quick_naks = BD_QUICK_NAKS;
            bd->done += is_in ? moved : bd->run_len;
            bool short_in = is_in && moved < mps;
            uint32_t size = bd_qtd(pipe)->buffer_status_val & BD_QTD_SIZE_MASK;
            if (!short_in && bd->done < size) {
                return bd_go_on(pipe, !periodic);  // Next packet of this QTD
            }
            return bd_qtd_done(pipe, short_in);
        }
        if (periodic) s_dbg_cnt[7]++;  // TEST ONLY
        bd->csplit = 0;
        return bd_go_on(pipe, false);
    }

    if (hcint & USB_DWC_LL_INTR_CHAN_XFERCOMPL) {
        bd->errors = 0;
        bd->done += moved;
        bool short_in = is_in && moved < bd->run_len;
        uint32_t size = bd_qtd(pipe)->buffer_status_val & BD_QTD_SIZE_MASK;
        if (!short_in && bd->done < size) {
            return bd_go_on(pipe, !periodic);  // More than one run's worth of packets
        }
        return bd_qtd_done(pipe, short_in);
    }
    // Halted part way: NAK on a periodic IN (no data this interval), NYET on a high-speed OUT (go on with PING), or
    // a halt request
    bd->done += moved;
    if ((hcint & USB_DWC_LL_INTR_CHAN_NYET) && !is_in) {
        bd->ping = 1;
    }
    return bd_go_on(pipe, !periodic);
}
#endif // HCD_BUFFER_DMA

// ------------------ Channel operations -------------------

static inline void _chan_activate(pipe_t *pipe, void *xfer_desc_list, int desc_list_len, int start_idx)
{
#if HCD_BUFFER_DMA
    if (pipe->port->bdma) {
        bd_activate(pipe, xfer_desc_list, desc_list_len, start_idx);
        return;
    }
#endif
    usb_dwc_hal_chan_activate(pipe->chan_obj, xfer_desc_list, desc_list_len, start_idx);
}

static inline bool _chan_request_halt(pipe_t *pipe)
{
#if HCD_BUFFER_DMA
    if (pipe->port->bdma) {
        return bd_request_halt(pipe);
    }
#endif
    return usb_dwc_hal_chan_request_halt(pipe->chan_obj);
}

static inline void _chan_mark_halted(pipe_t *pipe)
{
#if HCD_BUFFER_DMA
    if (pipe->port->bdma) {
        bd_mark_halted(pipe);
    }
#endif
    usb_dwc_hal_chan_mark_halted(pipe->chan_obj);
}

static inline int _chan_get_qtd_idx(pipe_t *pipe)
{
#if HCD_BUFFER_DMA
    if (pipe->port->bdma) {
        return pipe->bdma.stop_idx;
    }
#endif
    return usb_dwc_hal_chan_get_qtd_idx(pipe->chan_obj);
}

// ----------------- Interrupt Handlers --------------------

/**
 * @brief Handle a HAL port interrupt and obtain the corresponding port event
 *
 * @param[in] port Port object
 * @param[in] hal_port_event The HAL port event
 * @param[out] yield Set to true if a yield is required as a result of handling the interrupt
 * @return hcd_port_event_t  Returns a port event, or HCD_PORT_EVENT_NONE if no port event occurred
 */
static hcd_port_event_t _intr_hdlr_hprt(port_t *port, usb_dwc_hal_port_event_t hal_port_event, bool *yield)
{
    hcd_port_event_t port_event = HCD_PORT_EVENT_NONE;
    switch (hal_port_event) {
    case USB_DWC_HAL_PORT_EVENT_CONN: {
        // Don't update state immediately, we still need to debounce.
        port_event = HCD_PORT_EVENT_CONNECTION;
        break;
    }
    case USB_DWC_HAL_PORT_EVENT_DISCONN: {
        port->state = HCD_PORT_STATE_RECOVERY;
        port_event = HCD_PORT_EVENT_DISCONNECTION;
        port->flags.conn_dev_ena = 0;
        break;
    }
    case USB_DWC_HAL_PORT_EVENT_ENABLED: {
#if HCD_BUFFER_DMA
        if (port->bdma) {
            // Buffer DMA mode: leave Scatter/Gather DMA off. Periodic channels are started from the SOF interrupt.
            usb_dwc_ll_hcfg_dis_perio_sched(port->hal->dev);
        } else
#endif
        {
            usb_dwc_hal_port_enable(port->hal);  // Initialize remaining host port registers
        }
        port->speed = get_usb_port_speed(usb_dwc_hal_port_get_conn_speed(port->hal));
        port->state = HCD_PORT_STATE_ENABLED;
        port->flags.conn_dev_ena = 1;
        // This was triggered by a command, so no event needs to be propagated.
        break;
    }
    case USB_DWC_HAL_PORT_EVENT_DISABLED: {
        port->flags.conn_dev_ena = 0;
        // Disabled could be due to a disable request or reset request, or due to a port error
        if (port->state != HCD_PORT_STATE_RESETTING) {  // Ignore the disable event if it's due to a reset request
            if (port->flags.disable_requested) {
                // Disabled by request (i.e. by port command). Generate an internal event
                port->state = HCD_PORT_STATE_DISABLED;
                port->flags.disable_requested = 0;
                *yield |= _internal_port_event_notify_from_isr(port);
            } else {
                // Disabled due to a port error
                port->state = HCD_PORT_STATE_RECOVERY;
                port_event = HCD_PORT_EVENT_ERROR;
            }
        }
        break;
    }
    case USB_DWC_HAL_PORT_EVENT_OVRCUR:
    case USB_DWC_HAL_PORT_EVENT_OVRCUR_CLR: {  // Could occur if a quick overcurrent then clear happens
        if (port->state != HCD_PORT_STATE_NOT_POWERED) {
            // We need to power OFF the port to protect it
            usb_dwc_hal_port_toggle_power(port->hal, false);
            port->state = HCD_PORT_STATE_RECOVERY;
            port_event = HCD_PORT_EVENT_OVERCURRENT;
        }
        port->flags.conn_dev_ena = 0;
        break;
    }
    case USB_DWC_HAL_PORT_EVENT_REMOTE_WAKEUP: {
        ESP_EARLY_LOGD(HCD_DWC_TAG, "Remote wakeup generated from device");
        // Port must have been previously suspended to start processing remote wakeup signaling
        if (port->state == HCD_PORT_STATE_SUSPENDED) {
            port_event = HCD_PORT_EVENT_REMOTE_WAKEUP;
        }
        break;
    }
    default: {
        abort();
        break;
    }
    }
    return port_event;
}

/**
 * @brief Handles a HAL channel interrupt
 *
 * This function should be called on a HAL channel when it has an interrupt. Most HAL channel events will correspond to
 * to a pipe event, but not always. This function will store the pipe event and return a pipe object pointer if a pipe
 * event occurred, or return NULL otherwise.
 *
 * @param[in] chan_obj Pointer to HAL channel object with interrupt
 * @param[out] yield Set to true if a yield is required as a result of handling the interrupt
 * @return hcd_pipe_event_t The pipe event
 */
static hcd_pipe_event_t _chan_event_hdlr(pipe_t *pipe, usb_dwc_hal_chan_t *chan_obj, usb_dwc_hal_chan_event_t chan_event, bool *yield)
{
    hcd_pipe_event_t event = HCD_PIPE_EVENT_NONE;

    switch (chan_event) {
    case USB_DWC_HAL_CHAN_EVENT_CPLT: {
        if (!_buffer_check_done(pipe)) {
            _buffer_exec_cont(pipe);
            break;
        }
        pipe->last_event = HCD_PIPE_EVENT_URB_DONE;
        event = pipe->last_event;
        const bool iso_t = pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS;  // TEST ONLY
        if (iso_t) {
            s_iso_cplt++;
        }
        uint32_t seg_t = esp_cpu_get_cycle_count();
        // Mark the buffer as done
        int stop_idx = _chan_get_qtd_idx(pipe);
        _buffer_done(pipe, stop_idx, pipe->last_event, false);
        if (iso_t) {
            ISO_T(1, seg_t);
        }
        seg_t = esp_cpu_get_cycle_count();
#if HCD_BUFFER_DMA
        // In Buffer DMA mode a transfer that completes while a halt is pending also completes the halt (it moved
        // bytes, which a canceled transfer would drop)
        const bool halting = pipe->port->bdma && pipe->cs_flags.waiting_halt && pipe->task_waiting_pipe_notif != NULL;
#else
        const bool halting = false;
#endif
        // First check if there is another buffer we can execute. But we only want to execute if there's still a valid device
        if (!halting && _buffer_can_exec(pipe) && pipe->port->flags.conn_dev_ena) {
            // If the next buffer is filled and ready to execute, execute it
            _buffer_exec(pipe);
        }
        if (iso_t) {
            ISO_T(2, seg_t);
        }
        seg_t = esp_cpu_get_cycle_count();
        // Handle the previously done buffer
        _buffer_parse(pipe);
        if (iso_t) {
            ISO_T(3, seg_t);
        }
        seg_t = esp_cpu_get_cycle_count();
        // Check to see if we can fill another buffer. But we only want to fill if there is still a valid device
        if (_buffer_can_fill(pipe) && pipe->port->flags.conn_dev_ena) {
            // Now that we've parsed a buffer, see if another URB can be filled in its place
            _buffer_fill(pipe);
        }
        if (iso_t) {
            ISO_T(4, seg_t);
        }
        if (halting) {
            pipe->state = HCD_PIPE_STATE_HALTED;
            *yield |= _internal_pipe_event_notify(pipe, true);
        }
        break;
    }
    case USB_DWC_HAL_CHAN_EVENT_ERROR: {
        if (!pipe->multi_buffer_control.buffer_is_executing) {
            // The channel reported an error with no buffer executing on it. Seen on an ESP32-P4 when a
            // device is unplugged while its pipes are being halted and flushed: the flush has already
            // retired every buffer, so there is no transfer to fail. Marking a buffer done here would
            // underflow buffer_num_to_exec and parse an empty slot (the urb != NULL assertion in
            // _buffer_parse()), so drop the event instead.
            ESP_DRAM_LOGD(HCD_DWC_TAG, "Channel error with no buffer executing, ignored");
            break;
        }
        // Get and store the pipe error event
        usb_dwc_hal_chan_error_t chan_error = usb_dwc_hal_chan_get_error(chan_obj);
        pipe->last_event = pipe_decode_error_event(chan_error);
        event = pipe->last_event;
        pipe->state = HCD_PIPE_STATE_HALTED;
        // Mark the buffer as done with an error
        int stop_idx = _chan_get_qtd_idx(pipe);
        _buffer_done(pipe, stop_idx, pipe->last_event, false);
        // Parse the buffer
        _buffer_parse(pipe);
        break;
    }
    case USB_DWC_HAL_CHAN_EVENT_HALT_REQ: {
        assert(pipe->cs_flags.waiting_halt);
        // We've halted a transfer, so we need to trigger the pipe callback
        pipe->last_event = HCD_PIPE_EVENT_URB_DONE;
        event = pipe->last_event;
        // Halt request event is triggered when packet is successful completed. But just treat all halted transfers as errors
        pipe->state = HCD_PIPE_STATE_HALTED;
        int stop_idx = _chan_get_qtd_idx(pipe);
        _buffer_done(pipe, stop_idx, HCD_PIPE_EVENT_NONE, true);
        // Parse the buffer
        _buffer_parse(pipe);
        // Notify the task waiting for the pipe halt
        *yield |= _internal_pipe_event_notify(pipe, true);
        break;
    }
    case USB_DWC_HAL_CHAN_EVENT_NONE: {
        break;  // Nothing to do
    }
    default:
        abort();
        break;
    }
    return event;
}

static hcd_pipe_event_t _intr_hdlr_chan(pipe_t *pipe, usb_dwc_hal_chan_t *chan_obj, bool *yield)
{
    usb_dwc_hal_chan_event_t chan_event;
#if HCD_BUFFER_DMA
    if (pipe->port->bdma) {
        const uint32_t dec_t = esp_cpu_get_cycle_count();  // TEST ONLY
        chan_event = bd_decode_intr(pipe);
        if (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
            ISO_T(0, dec_t);
        }
    } else
#endif
    {
        chan_event = usb_dwc_hal_chan_decode_intr(chan_obj);
    }
    return _chan_event_hdlr(pipe, chan_obj, chan_event, yield);
}

#if HCD_BUFFER_DMA
/**
 * @brief Start of (micro)frame in Buffer DMA mode: start the channels waiting for this (micro)frame
 */
static void bd_sof(port_t *port, bool *yield)
{
    usb_dwc_hal_context_t *hal = port->hal;
    const uint32_t next = (bd_frnum(port) + 1) & 0x3FFF;
    const bool hs = port->speed == USB_SPEED_HIGH;
    const bool frame_start = !hs || (next & 7) == 0;
    const uint32_t frame = hs ? (next >> 3) : next;
    const uint32_t sched = frame_start ? ((uint32_t *)port->frame_list)[frame % FRAME_LIST_LEN] : 0;
    uint32_t mask = port->bdma_wait_mask;
    while (mask) {
        int chan_idx = __builtin_ctz(mask);
        mask &= mask - 1;
        uint32_t bit = 1U << chan_idx;
        usb_dwc_hal_chan_t *chan_obj = hal->channels.hdls[chan_idx];
        pipe_t *pipe = (chan_obj != NULL) ? (pipe_t *)usb_dwc_hal_chan_get_context(chan_obj) : NULL;
        if (!(port->bdma_wait_mask & bit)) {
            continue;   // Started or ended while a callback ran
        }
        if (pipe == NULL || pipe->bdma.state != BD_STATE_WAIT || !chan_obj->flags.active) {
            port->bdma_wait_mask &= ~bit;
            continue;
        }
        usb_dwc_hal_chan_event_t chan_event = USB_DWC_HAL_CHAN_EVENT_NONE;
        if (pipe->bdma.halt_req && !(pipe->tt_hub_addr != 0 && pipe->bdma.csplit
                                     && pipe->ep_char.type != USB_DWC_XFER_TYPE_ISOCHRONOUS)) {
            // (A bulk or control complete split waiting for its microframe collects its result first)
            chan_event = bd_halt_point(pipe);
        } else if (!port->flags.conn_dev_ena) {
            continue;
        } else {
            switch (pipe->ep_char.type) {
            case USB_DWC_XFER_TYPE_ISOCHRONOUS:
                if (pipe->tt_hub_addr == 0) {
                    chan_event = bd_isoc_slot(pipe, next);
                } else if (pipe->bdma.at_set) {
                    // A complete split waiting for its microframe. One whose frame went by is given up.
                    uint32_t ahead = ((uint32_t)pipe->bdma.at - next) & 0x3FFF;
                    if (ahead == 0) {
                        bd_arm_uf(pipe, next);
                    } else if (ahead > 8) {
                        bd_qtd_writeback(pipe, bd_qtd(pipe), bd_qtd(pipe)->buffer_status_val & BD_QTD_SIZE_MASK,
                                         USB_DWC_LL_QTD_STATUS_PKTERR);
                        chan_event = bd_isoc_next(pipe);
                    }
                } else if ((next & 7) == pipe->tt_ss
                           && (((uint32_t *)port->frame_list)[frame % FRAME_LIST_LEN] & bit)) {
                    bd_arm_uf(pipe, next);   // The start split, in the microframe the pipe was given
                }
                break;
            case USB_DWC_XFER_TYPE_INTR:
                if (pipe->bdma.at_set) {
                    // A complete split waiting for its microframe
                    uint32_t ahead = ((uint32_t)pipe->bdma.at - next) & 0x3FFF;
                    if (ahead == 0) {
                        pipe->bdma.at_set = 0;
                        pipe->bdma.uf = next;
                        bd_arm(pipe, next & 1);
                    } else if (ahead > 8) {
                        // Its microframe went by: the translator has dropped the result. Start over.
                        s_dbg_cnt[7]++;  // TEST ONLY: missed complete split microframes
                        pipe->bdma.at_set = 0;
                        pipe->bdma.csplit = 0;
                        pipe->bdma.nyets = 0;
                    }
                } else if (sched & bit) {
                    pipe->bdma.uf = next;
                    bd_arm(pipe, next & 1);
                }
                break;
            default:
                // Retries of control and bulk transactions: one per (micro)frame. A split one waits for the next
                // frame, unless it is a complete split answered NYET, or data moved a few retries ago: a device that
                // NAKs between packets, as one whose firmware arms its endpoint a packet at a time does, is then
                // asked again a microframe later rather than a millisecond, and an idle endpoint still costs a
                // retry per frame.
                if (frame_start || pipe->tt_hub_addr == 0 || pipe->bdma.csplit) {
                    bd_arm(pipe, false);
                } else if (pipe->bdma.quick_naks) {
                    pipe->bdma.quick_naks--;
                    bd_arm(pipe, false);
                }
                break;
            }
        }
        if (chan_event != USB_DWC_HAL_CHAN_EVENT_NONE) {
            hcd_pipe_event_t event = _chan_event_hdlr(pipe, chan_obj, chan_event, yield);
            if (event != HCD_PIPE_EVENT_NONE && pipe->callback != NULL) {
                HCD_EXIT_CRITICAL_ISR();
                *yield |= pipe->callback((hcd_pipe_handle_t)pipe, event, pipe->callback_arg, true);
                HCD_ENTER_CRITICAL_ISR();
            }
        }
    }
    if (port->bdma_wait_mask == 0) {
        usb_dwc_ll_gintmsk_dis_intrs(hal->dev, USB_DWC_LL_INTR_CORE_SOF);
    }
}
#endif // HCD_BUFFER_DMA

/**
 * @brief Main interrupt handler
 *
 * - Handle all HPRT (Host Port) related interrupts first as they may change the
 *   state of the driver (e.g., a disconnect event)
 * - If any channels (pipes) have pending interrupts, handle them one by one
 * - The HCD has not blocking functions, so the user's ISR callback is run to
 *   allow the users to send whatever OS primitives they need.
 *
 * @param arg Interrupt handler argument
 */
static void intr_hdlr_main(void *arg)
{
    const uint32_t isr_start = esp_cpu_get_cycle_count();  // TEST ONLY
    s_isr_core = esp_cpu_get_core_id();
    port_t *port = (port_t *) arg;
    bool yield = false;

    HCD_ENTER_CRITICAL_ISR();
#if HCD_BUFFER_DMA
    bool sof = false;
    if (port->bdma) {
        // The HAL clears every core interrupt it reads, the SOF interrupt included, so look first
        sof = port->hal->dev->gintsts_reg.val & port->hal->dev->gintmsk_reg.val & USB_DWC_LL_INTR_CORE_SOF;
    }
#endif
    usb_dwc_hal_port_event_t hal_port_evt = usb_dwc_hal_decode_intr(port->hal);
#if HCD_BUFFER_DMA
    // Start the channels due in the next microframe before the channel events, which can take longer than a
    // microframe when several channels are pending
    if (sof) {
        const uint32_t sof_start = esp_cpu_get_cycle_count();  // TEST ONLY
        bd_sof(port, &yield);
        const uint32_t sof_end = esp_cpu_get_cycle_count();
        const uint32_t sof_d = sof_end - sof_start;
        s_sof_n++;
        s_sof_cyc += sof_d;
        if (sof_d > s_sof_max) s_sof_max = sof_d;
        if (s_sof_last != 0) {
            const uint32_t gap = sof_start - s_sof_last;
            if (gap > s_sof_gap_max) s_sof_gap_max = gap;
        }
        s_sof_last = sof_start;
    }
#endif
    if (hal_port_evt == USB_DWC_HAL_PORT_EVENT_CHAN) {
        // Channel event. Cycle through each pending channel
        usb_dwc_hal_chan_t *chan_obj = usb_dwc_hal_get_chan_pending_intr(port->hal);
        const uint32_t loop_start = esp_cpu_get_cycle_count();  // TEST ONLY
        while (chan_obj != NULL) {
            pipe_t *pipe = (pipe_t *)usb_dwc_hal_chan_get_context(chan_obj);
            const uint32_t ch_start = esp_cpu_get_cycle_count();  // TEST ONLY
            hcd_pipe_event_t event = _intr_hdlr_chan(pipe, chan_obj, &yield);
            {   // TEST ONLY
                const uint32_t d = esp_cpu_get_cycle_count() - ch_start;
                const unsigned t = pipe->ep_char.type & 3;
                s_chan_n[t]++;
                if (d > s_chan_max[t]) s_chan_max[t] = d;
            }
            // Run callback if a pipe event has occurred and the pipe also has a callback
            if (event != HCD_PIPE_EVENT_NONE && pipe->callback != NULL) {
                HCD_EXIT_CRITICAL_ISR();
                const uint32_t cb_start = esp_cpu_get_cycle_count();  // TEST ONLY
                yield |= pipe->callback((hcd_pipe_handle_t)pipe, event, pipe->callback_arg, true);
                const uint32_t cb_d = esp_cpu_get_cycle_count() - cb_start;
                if (cb_d > s_cb_max) s_cb_max = cb_d;
                HCD_ENTER_CRITICAL_ISR();
            }
            // Check for more channels with pending interrupts. Returns NULL if there are no more
            chan_obj = usb_dwc_hal_get_chan_pending_intr(port->hal);
        }
        {   // TEST ONLY
            const uint32_t d = esp_cpu_get_cycle_count() - loop_start;
            if (d > s_chan_loop_max) s_chan_loop_max = d;
        }
    } else if (hal_port_evt != USB_DWC_HAL_PORT_EVENT_NONE) {  // Port event
        hcd_port_event_t port_event = _intr_hdlr_hprt(port, hal_port_evt, &yield);
        if (port_event != HCD_PORT_EVENT_NONE) {
            port->last_event = port_event;
            port->flags.event_pending = 1;
            if (port->callback != NULL) {
                HCD_EXIT_CRITICAL_ISR();
                yield |= port->callback((hcd_port_handle_t)port, port_event, port->callback_arg, true);
                HCD_ENTER_CRITICAL_ISR();
            }
        }
    }
#if HCD_BUFFER_DMA
    if (port->tt_clears_notify) {
        // Tell the hub driver it has Clear_TT_Buffer requests to send. No port event is pending, so it finds none.
        port->tt_clears_notify = false;
        if (port->callback != NULL) {
            HCD_EXIT_CRITICAL_ISR();
            yield |= port->callback((hcd_port_handle_t)port, HCD_PORT_EVENT_NONE, port->callback_arg, true);
            HCD_ENTER_CRITICAL_ISR();
        }
    }
#endif
    HCD_EXIT_CRITICAL_ISR();

    {   // TEST ONLY
        const uint32_t isr_d = esp_cpu_get_cycle_count() - isr_start;
        s_isr_n++;
        s_isr_cyc += isr_d;
        if (isr_d > s_isr_max) s_isr_max = isr_d;
    }
    if (yield) {
        portYIELD_FROM_ISR();
    }
}

// ----------------------- FIFO Config -------------------------

/**
 * @brief Calculate default FIFO configuration based on bias preference
 *
 * This function calculates the FIFO configuration (RX, non-periodic TX, and periodic TX)
 * according to the selected bias mode from Kconfig:
 *
 * - CONFIG_USB_HOST_HW_BUFFER_BIAS_IN: Prioritize RX FIFO space, useful for IN-heavy traffic.
 * - CONFIG_USB_HOST_HW_BUFFER_BIAS_PERIODIC_OUT: Prioritize periodic TX FIFO, suitable for periodic OUT transfers.
 * - USB_HOST_HW_BUFFER_BIAS_BALANCED: Balanced configuration between RX and both TX FIFOs.
 *
 * @param[inout] port Pointer to the port object whose fifo_config will be filled
 * @param[in] hal Pointer to an initialized HAL context providing hardware FIFO limits
 */
static void  _calculate_fifo_from_bias(port_t *port, const usb_dwc_hal_context_t *hal)
{
    const int otg_dfifo_depth = hal->constant_config.hsphy_type ? 1024 : 256;
    const uint16_t fifo_size_lines = hal->constant_config.fifo_size;

#if CONFIG_USB_HOST_HW_BUFFER_BIAS_IN
    // Prioritize RX FIFO (best for IN-heavy workloads)
    port->fifo_config.nptx_fifo_lines = otg_dfifo_depth / 16;
    port->fifo_config.ptx_fifo_lines = otg_dfifo_depth / 8;
    port->fifo_config.rx_fifo_lines = fifo_size_lines - port->fifo_config.ptx_fifo_lines - port->fifo_config.nptx_fifo_lines;

#elif CONFIG_USB_HOST_HW_BUFFER_BIAS_PERIODIC_OUT
    // Prioritize periodic TX FIFO (useful for high throughput periodic endpoints)

    // RX FIFO must fit (MPS/4) + 3 status quadlets (packet status + transfer complete + channel halted, GRXSTSP).
    // Even though the DWC2 Programming Guide ch. 2.1.2.1 specifies only +2, testing showed that 2 lines are not enough.
    // With D/8 + 2 (130 lines), a device with a 512-byte interrupt-IN EP was accepted but its IN transfers never completed.
    // No per-channel lines needed in Scatter-Gather DMA mode.
#ifndef USB_DWC_HAL_RX_FIFO_STATUS_LINES
    const int rx_fifo_status_lines = 3;
#else
    const int rx_fifo_status_lines = USB_DWC_HAL_RX_FIFO_STATUS_LINES;
#endif
    port->fifo_config.rx_fifo_lines = otg_dfifo_depth / 8 + rx_fifo_status_lines;
    port->fifo_config.nptx_fifo_lines = otg_dfifo_depth / 16;
    port->fifo_config.ptx_fifo_lines = fifo_size_lines - port->fifo_config.nptx_fifo_lines - port->fifo_config.rx_fifo_lines;

#else // USB_HOST_HW_BUFFER_BIAS_BALANCED
    // Balanced configuration (default)
    port->fifo_config.nptx_fifo_lines = otg_dfifo_depth / 4;
    port->fifo_config.ptx_fifo_lines = otg_dfifo_depth / 8;
    port->fifo_config.rx_fifo_lines = fifo_size_lines - port->fifo_config.ptx_fifo_lines - port->fifo_config.nptx_fifo_lines;
#endif
}

// --------------------------------------------- Host Controller Driver ------------------------------------------------

static port_t *port_obj_alloc(void)
{
    port_t *port = calloc(1, sizeof(port_t));
    usb_dwc_hal_context_t *hal = calloc(1, sizeof(*hal));
    void *frame_list = heap_caps_aligned_calloc(USB_DWC_FRAME_LIST_MEM_ALIGN, FRAME_LIST_LEN, sizeof(uint32_t), MALLOC_CAP_DMA | MALLOC_CAP_CACHE_ALIGNED | MALLOC_CAP_INTERNAL);
    SemaphoreHandle_t port_mux = xSemaphoreCreateMutex();
    if (port == NULL || hal == NULL || frame_list == NULL || port_mux == NULL) {
        free(port);
        free(hal);
        free(frame_list);
        if (port_mux != NULL) {
            vSemaphoreDelete(port_mux);
        }
        return NULL;
    }
    port->hal = hal;
    port->frame_list = frame_list;
    port->port_mux = port_mux;
    return port;
}

static void port_obj_free(port_t *port)
{
    if (port == NULL) {
        return;
    }
    vSemaphoreDelete(port->port_mux);
    free(port->frame_list);
    free(port->hal);
    free(port);
}

// ------------------------------------------------------ Port ---------------------------------------------------------

// ----------------------- Helpers -------------------------

static bool _port_check_all_pipes_halted(port_t *port)
{
    bool all_halted = true;
    pipe_t *pipe;
    TAILQ_FOREACH(pipe, &port->pipes_active_tailq, tailq_entry) {
        if (pipe->state != HCD_PIPE_STATE_HALTED) {
            all_halted = false;
            break;
        }
    }
    TAILQ_FOREACH(pipe, &port->pipes_idle_tailq, tailq_entry) {
        if (pipe->state != HCD_PIPE_STATE_HALTED) {
            all_halted = false;
            break;
        }
    }
    return all_halted;
}

static bool _port_debounce(port_t *port)
{
    if (port->state == HCD_PORT_STATE_NOT_POWERED) {
        // Disconnect event due to power off, no need to debounce or update port state.
        return false;
    }
    HCD_EXIT_CRITICAL();
    vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_DELAY_MS));
    HCD_ENTER_CRITICAL();
    // Check the post-debounce state of the bus (i.e., whether it's actually connected/disconnected)
    bool is_connected = usb_dwc_hal_port_check_if_connected(port->hal);
    if (is_connected) {
        port->state = HCD_PORT_STATE_DISABLED;
    } else {
        port->state = HCD_PORT_STATE_DISCONNECTED;
    }
    // Disable debounce lock
    usb_dwc_hal_disable_debounce_lock(port->hal);
    return is_connected;
}

/**
 * @brief Program a pipe's channel: its endpoint characteristics, and its split control
 *
 * A pipe to a full- or low-speed device behind a high-speed hub sends every transaction as a start split and a
 * complete split to that hub's transaction translator, named by the hub's address and port in HCSPLT. The register
 * is written for every pipe, so a channel that served a split pipe before doesn't keep splitting.
 */
static void pipe_chan_set_ep_char(port_t *port, pipe_t *pipe)
{
    usb_dwc_hal_chan_set_ep_char(port->hal, pipe->chan_obj, &pipe->ep_char);
    volatile usb_dwc_host_chan_regs_t *regs = pipe->chan_obj->regs;
    usb_dwc_hcsplt_reg_t hcsplt = {.val = 0};
    if (pipe->tt_hub_addr) {
        hcsplt.spltena = 1;
        hcsplt.hubaddr = pipe->tt_hub_addr;
        hcsplt.prtaddr = pipe->tt_port_num;
        hcsplt.xactpos = 3; // All of the payload in one start split
        if (pipe->tt_ls) {
            regs->hcchar_reg.lspddev = 1;
        }
    }
    regs->hcsplt_reg.val = hcsplt.val;
#if HCD_BUFFER_DMA
    if (port->bdma) {
        // Buffer DMA mode: every reason the channel stops is read from HCINT once it has halted
        usb_dwc_ll_hcintmsk_set_intr_mask(regs, USB_DWC_LL_INTR_CHAN_CHHLTD);
    }
#endif
}

static void _port_reset_all_pipes(port_t *port)
{
    pipe_t *pipe;
    TAILQ_FOREACH(pipe, &port->pipes_idle_tailq, tailq_entry) {
        pipe_chan_set_ep_char(port, pipe);
    }
    CACHE_SYNC_FRAME_LIST(port->frame_list);
}

static esp_err_t convert_fifo_config_to_hal_config(const hcd_fifo_settings_t *src, usb_dwc_hal_fifo_config_t *dst)
{
    // Check at least RX and NPTX are non-zero
    if (src->rx_fifo_lines == 0 || src->nptx_fifo_lines == 0) {
        ESP_LOGE(HCD_DWC_TAG, "RX and Non-Periodic TX FIFO must be > 0");
        return ESP_ERR_INVALID_SIZE;
    }
    // Assign valid values
    dst->rx_fifo_lines   = src->rx_fifo_lines;
    dst->nptx_fifo_lines = src->nptx_fifo_lines;
    dst->ptx_fifo_lines  = src->ptx_fifo_lines; // OK even if zero

    return ESP_OK;
}

/**
 * @brief Check if the FIFO config is marked to use bias-based default values.
 *
 * If all FIFO line sizes are zero, the configuration is considered uninitialized,
 * and default values will be calculated based on bias settings.
 */
static inline bool _is_fifo_config_by_bias(const usb_dwc_hal_fifo_config_t *cfg)
{
    return (cfg->rx_fifo_lines == 0 &&
            cfg->nptx_fifo_lines == 0 &&
            cfg->ptx_fifo_lines == 0);
}

/**
 * @brief Gate internal clock
 *
 * @param[in] port Pointer to the port object
 * @param[in] enable enable/disable internal clock gating
 * @return True internal clk successfully gated/un-gated
 * @return False internal clk could not be gated/un-gated
 */
static inline bool _internal_clk_gate(port_t *port, bool enable)
{
    // Stop PHY Clock and gate HCLK
    usb_dwc_hal_pwr_clk_internal_clock_gate(port->hal, enable);

    // Wait 10 PHY clock cycles, PHY Clock is 30MHz when using 16bit interface, 60MHz when 8bit interface
    // which makes 33.3 nS. Busy wait for 1uS just to be sure
    esp_rom_delay_us(1);

    const bool phy_clk_stopped = usb_dwc_hal_pwr_clk_check_phy_clk_stopped(port->hal);
    const bool hclk_gated = usb_dwc_hal_pwr_clk_check_hclk_gated(port->hal);

    // enable == phy_clk_stopped == hclk_gated
    // When gating the clock, all 3 variables must be 1. When un-gating, all 3 must be 0.
    if ((enable == phy_clk_stopped) && (enable == hclk_gated)) {
        return true;
    }
    return false;
}

// ---------------------- Commands -------------------------

static esp_err_t _port_cmd_power_on(port_t *port)
{
    esp_err_t ret;
    // Port can only be powered on if it's currently unpowered
    if (port->state == HCD_PORT_STATE_NOT_POWERED) {
        port->state = HCD_PORT_STATE_DISCONNECTED;
        usb_dwc_hal_port_init(port->hal);
        usb_dwc_hal_port_toggle_power(port->hal, true);
        ret = ESP_OK;
    } else {
        ret = ESP_ERR_INVALID_STATE;
    }
    return ret;
}

static esp_err_t _port_cmd_power_off(port_t *port)
{
    esp_err_t ret;
    // Port can only be unpowered if already powered
    if (port->state == HCD_PORT_STATE_NOT_POWERED) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }

    // Powering-off from suspended state
    if (port->state == HCD_PORT_STATE_SUSPENDED) {
        // un-gate internal clock, to be able to toggle power on the port
        if (!_internal_clk_gate(port, false)) {
            ret = ESP_ERR_NOT_ALLOWED;
            goto exit;
        }
    }

    port->state = HCD_PORT_STATE_NOT_POWERED;
    usb_dwc_hal_port_deinit(port->hal);
    usb_dwc_hal_port_toggle_power(port->hal, false);
    // If a device is currently connected, this should trigger a disconnect event
    ret = ESP_OK;

exit:
    return ret;
}

static esp_err_t _port_cmd_reset(port_t *port)
{
    esp_err_t ret;

    // Port can only be reset when it is in the enabled or disabled (in the case of a new connection) states, or
    // in suspended state, to exit suspended state through host initiated reset
    if (port->state != HCD_PORT_STATE_ENABLED &&
            port->state != HCD_PORT_STATE_DISABLED &&
            port->state != HCD_PORT_STATE_SUSPENDED) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }
    // Port can only be reset if all pipes are idle
    if (port->num_pipes_queued > 0) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }
    // If resetting from suspended state, we must un-gate the internal clock
    if (port->state == HCD_PORT_STATE_SUSPENDED) {
        // un-gate internal clock, to be able to toggle reset the port
        if (!_internal_clk_gate(port, false)) {
            ret = ESP_ERR_NOT_ALLOWED;
            goto exit;
        }
    }
    /*
    Proceed to resetting the bus
    - Update the port's state variable
    - Hold the bus in the reset state for RESET_HOLD_MS.
    - Return the bus to the idle state for RESET_RECOVERY_MS
    */
    port->state = HCD_PORT_STATE_RESETTING;

    // Place the bus into the reset state. If the port was previously enabled, a disabled event will occur after this
    usb_dwc_hal_port_toggle_reset(port->hal, true);
    HCD_EXIT_CRITICAL();
    vTaskDelay(pdMS_TO_TICKS(RESET_HOLD_MS));
    HCD_ENTER_CRITICAL();
    if (port->state != HCD_PORT_STATE_RESETTING) {
        // The port state has unexpectedly changed
        ret = ESP_ERR_INVALID_RESPONSE;
        goto bailout;
    }

    // Return the bus to the idle state. Port enabled event should occur
    usb_dwc_hal_port_toggle_reset(port->hal, false);
    HCD_EXIT_CRITICAL();
    vTaskDelay(pdMS_TO_TICKS(RESET_RECOVERY_MS));
    HCD_ENTER_CRITICAL();
    if (port->state != HCD_PORT_STATE_ENABLED || !port->flags.conn_dev_ena) {
        // The port state has unexpectedly changed
        ret = ESP_ERR_INVALID_RESPONSE;
        goto bailout;
    }

    // Reinitialize port registers
    if (!usb_dwc_hal_fifo_config_is_valid(port->hal, &port->fifo_config)) {
        HCD_EXIT_CRITICAL();
        ret = ESP_ERR_INVALID_SIZE;
        ESP_LOGE(HCD_DWC_TAG, "Invalid FIFO config");
        HCD_ENTER_CRITICAL();
        goto bailout;
    }
    usb_dwc_hal_set_fifo_config(port->hal, &port->fifo_config);// Apply FIFO settings

    usb_dwc_hal_port_set_frame_list(port->hal, port->frame_list, FRAME_LIST_LEN);   // Set periodic frame list
#if HCD_BUFFER_DMA
    if (!port->bdma)    // In Buffer DMA mode the driver schedules periodic channels itself
#endif
    {
        usb_dwc_hal_port_periodic_enable(port->hal);    // Enable periodic scheduling
    }

    ret = ESP_OK;
bailout:
    _port_reset_all_pipes(port);
exit:
    return ret;
}

static esp_err_t _port_cmd_bus_suspend(port_t *port)
{
    esp_err_t ret;
    // Port must have been previously enabled, and all pipes must already be halted
    if (!(port->state == HCD_PORT_STATE_ENABLED && _port_check_all_pipes_halted(port))) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }

    usb_dwc_hal_port_suspend(port->hal);
    port->state = HCD_PORT_STATE_SUSPENDING;

    HCD_EXIT_CRITICAL();
    vTaskDelay(pdMS_TO_TICKS(SUSPEND_ENTRY_MS));
    HCD_ENTER_CRITICAL();

    if (port->state != HCD_PORT_STATE_SUSPENDING) {
        // Port state unexpectedly changed
        ret = ESP_ERR_INVALID_RESPONSE;
        goto exit;
    }

    // Here we are calling ll directly instead of hal, to allow the suspend/resume feature to be used as a managed usb
    // component in all active IDF releases (Currently IDF 5.4.x, IDF 5.5.x and IDF 6.0) and all it's minor releases
    // because the hal function usb_dwc_hal_port_check_if_suspended(port->hal) starts to be supported in IDF 5.5.2, (and IDF 5.4.2)
    // TODO: use usb_dwc_hal_hprt_get_port_suspend() instead of usb_dwc_ll_hprt_get_port_suspend() when IDF 5.5 is EOL

    // Sanity check, the root port should have entered the suspended state after the SUSPEND_ENTRY_MS delay
    if (!usb_dwc_ll_hprt_get_port_suspend(port->hal->dev)) {
        ret = ESP_ERR_NOT_FINISHED;
        goto exit;
    }

    // Gate the internal clock
    if (! _internal_clk_gate(port, true)) {
        ret = ESP_ERR_NOT_ALLOWED;
        goto exit;
    }

    port->state = HCD_PORT_STATE_SUSPENDED;
    ret = ESP_OK;

exit:
    return ret;
}

#ifdef AUTO_PM_LIGHT_SLEEP
static esp_err_t _port_cmd_bus_suspend_light_sleep(port_t *port)
{
    if (!(port->state == HCD_PORT_STATE_ENABLED && _port_check_all_pipes_halted(port))) {
        return ESP_ERR_INVALID_STATE;
    }
    usb_dwc_hal_port_suspend(port->hal);
    port->state = HCD_PORT_STATE_SUSPENDED;
    return ESP_OK;
}
#endif // AUTO_PM_LIGHT_SLEEP

static esp_err_t _port_cmd_bus_resume(port_t *port)
{
    esp_err_t ret;
    // Port can only be resumed if it was previously suspended
    if (port->state != HCD_PORT_STATE_SUSPENDED) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }

    // Un-gate the internal clock first, to be able to resume the root port
    if (!_internal_clk_gate(port, false)) {
        ret = ESP_ERR_NOT_ALLOWED;
        goto exit;
    }

    // Put and hold the bus in the K state.
    usb_dwc_hal_port_toggle_resume(port->hal, true);
    port->state = HCD_PORT_STATE_RESUMING;
    HCD_EXIT_CRITICAL();
    vTaskDelay(pdMS_TO_TICKS(RESUME_HOLD_MS));
    HCD_ENTER_CRITICAL();
    // Return and hold the bus to the J state (as port of the LS EOP)
    usb_dwc_hal_port_toggle_resume(port->hal, false);
    if (port->state != HCD_PORT_STATE_RESUMING || !port->flags.conn_dev_ena) {
        // Port state unexpectedly changed
        ret = ESP_ERR_INVALID_RESPONSE;
        goto exit;
    }
    HCD_EXIT_CRITICAL();
    vTaskDelay(pdMS_TO_TICKS(RESUME_RECOVERY_MS));
    HCD_ENTER_CRITICAL();
    if (port->state != HCD_PORT_STATE_RESUMING || !port->flags.conn_dev_ena) {
        // Port state unexpectedly changed
        ret = ESP_ERR_INVALID_RESPONSE;
        goto exit;
    }
    port->state = HCD_PORT_STATE_ENABLED;

    ret = ESP_OK;
exit:
    return ret;
}

static esp_err_t _port_cmd_disable(port_t *port)
{
    esp_err_t ret;
    if (port->state != HCD_PORT_STATE_ENABLED && port->state != HCD_PORT_STATE_SUSPENDED) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }
    // All pipes must be halted before disabling the port
    if (!_port_check_all_pipes_halted(port)) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }

    // If disabling from suspended state, un-gate the internal clock to be able the disable the root port
    if (port->state == HCD_PORT_STATE_SUSPENDED) {
        if (!_internal_clk_gate(port, false)) {
            ret = ESP_ERR_NOT_ALLOWED;
            goto exit;
        }
    }

    // All pipes are guaranteed to be halted or freed at this point. Proceed to disable the port
    port->flags.disable_requested = 1;
    usb_dwc_hal_port_disable(port->hal);
    _internal_port_event_wait(port);
    if (port->state != HCD_PORT_STATE_DISABLED) {
        // Port state unexpectedly changed
        ret = ESP_ERR_INVALID_RESPONSE;
        goto exit;
    }
    ret = ESP_OK;
exit:
    return ret;
}

// ----------------------- Public --------------------------

esp_err_t hcd_port_init(int port_number, const hcd_port_config_t *port_config, hcd_port_handle_t *port_hdl)
{
    HCD_CHECK(port_number >= 0 && port_config != NULL && port_hdl != NULL, ESP_ERR_INVALID_ARG);
    HCD_CHECK(port_number < HCD_NUM_PORTS, ESP_ERR_NOT_FOUND);

    HCD_ENTER_CRITICAL();
    HCD_CHECK_FROM_CRIT(!s_port_inited[port_number], ESP_ERR_INVALID_STATE);
    s_port_inited[port_number] = true; // Reserve the port slot to avoid concurrent init
    HCD_EXIT_CRITICAL();

    esp_err_t err_ret = ESP_OK;
    bool hal_inited = false;
    bool isr_allocated = false;
    port_t *port_obj = port_obj_alloc();
    if (port_obj == NULL) {
        err_ret = ESP_ERR_NO_MEM;
        goto clean_up;
    }

    port_obj->periph_idx = port_number;
    TAILQ_INIT(&port_obj->pipes_idle_tailq);
    TAILQ_INIT(&port_obj->pipes_active_tailq);
    port_obj->state = HCD_PORT_STATE_NOT_POWERED;
    port_obj->last_event = HCD_PORT_EVENT_NONE;
    port_obj->callback = port_config->callback;
    port_obj->callback_arg = port_config->callback_arg;
    port_obj->context = port_config->context;

    // Apply custom FIFO config if provided
    if (port_config->fifo_config != NULL) {
        err_ret = convert_fifo_config_to_hal_config(port_config->fifo_config, &port_obj->fifo_config);
        if (err_ret != ESP_OK) {
            goto clean_up;
        }
    }

    // Allocate interrupt (disabled by default; enabled after init completes)
    const int irq_index = usb_dwc_info.controllers[port_number].irq;
    err_ret = esp_intr_alloc(irq_index,
                             port_config->intr_flags | ESP_INTR_FLAG_INTRDISABLED,
                             intr_hdlr_main,
                             (void *)port_obj,
                             &port_obj->isr_hdl);
    if (err_ret != ESP_OK) {
        ESP_LOGE(HCD_DWC_TAG, "Interrupt alloc error: %s", esp_err_to_name(err_ret));
        goto clean_up;
    }
    isr_allocated = true;

    // USB-HAL's size is dependent on its configuration, namely on number of channels in the configuration
    // We must first initialize the HAL, to get the number of channels and then allocate memory for the channels
#ifdef USB_DWC_HAL_INIT_HAS_CONFIG
    const usb_dwc_hal_config_t hal_config = {
        .flags = port_config->fsls_only ? USB_DWC_HAL_CONFIG_FLAG_FSLS_ONLY : 0,
    };
    usb_dwc_hal_init_with_config(port_obj->hal, port_number, &hal_config);
#else
    if (port_config->fsls_only) {
        ESP_LOGE(HCD_DWC_TAG, "FS/LS-only host requires ESP-IDF with USB DWC HAL configuration support");
        err_ret = ESP_ERR_NOT_SUPPORTED;
        goto clean_up;
    }
    usb_dwc_hal_init(port_obj->hal, port_number);
#endif
    hal_inited = true;
#if HCD_BUFFER_DMA
    // Split transactions need Buffer DMA mode, which only a high-speed host port needs
    port_obj->bdma = port_obj->hal->constant_config.hsphy_type != 0 && !port_config->fsls_only;
    port_obj->bdma_wait_mask = 0;
    port_obj->tt_clears_num = 0;
    port_obj->tt_clears_notify = false;
#endif
    port_obj->hal->channels.hdls = calloc(port_obj->hal->constant_config.chan_num_total, sizeof(usb_dwc_hal_chan_t *));
    if (port_obj->hal->channels.hdls == NULL) {
        err_ret = ESP_ERR_NO_MEM;
        goto clean_up;
    }

    // Clear the frame list. We will set the frame list register and enable periodic scheduling after a successful reset
    memset(port_obj->frame_list, 0, FRAME_LIST_LEN * sizeof(uint32_t));
    // If FIFO config is zeroed -> calculate from bias
    if (_is_fifo_config_by_bias(&port_obj->fifo_config)) {
        // Calculate default FIFO sizes based on Kconfig bias settings
        _calculate_fifo_from_bias(port_obj, port_obj->hal);
    }

    esp_intr_enable(port_obj->isr_hdl);
    s_dbg_port = port_obj;  // TEST ONLY
    *port_hdl = (hcd_port_handle_t)port_obj;
    ESP_LOGD(HCD_DWC_TAG, "FIFO config lines: RX=%" PRIu32 ", PTX=%" PRIu32 ", NPTX=%" PRIu32,
             port_obj->fifo_config.rx_fifo_lines,
             port_obj->fifo_config.ptx_fifo_lines,
             port_obj->fifo_config.nptx_fifo_lines);
    vTaskDelay(pdMS_TO_TICKS(INIT_DELAY_MS));    // Need a short delay before host mode takes effect
    return ESP_OK;

clean_up:
    if (port_obj != NULL) {
        if (hal_inited && port_obj->hal != NULL && port_obj->hal->channels.hdls != NULL) {
            free(port_obj->hal->channels.hdls);
            port_obj->hal->channels.hdls = NULL;
        }
        if (hal_inited) {
            usb_dwc_hal_deinit(port_obj->hal);
        }
        if (isr_allocated) {
            esp_intr_free(port_obj->isr_hdl);
        }
        port_obj_free(port_obj);
    }
    HCD_ENTER_CRITICAL();
    s_port_inited[port_number] = false;
    HCD_EXIT_CRITICAL();
    return err_ret;
}

esp_err_t hcd_port_deinit(hcd_port_handle_t port_hdl)
{
    port_t *port = (port_t *)port_hdl;
    HCD_CHECK(port != NULL, ESP_ERR_INVALID_ARG);

    HCD_ENTER_CRITICAL();
    HCD_CHECK_FROM_CRIT(s_port_inited[port->periph_idx]
                        && port->num_pipes_idle == 0 && port->num_pipes_queued == 0
                        && (port->state == HCD_PORT_STATE_NOT_POWERED || port->state == HCD_PORT_STATE_RECOVERY)
                        && port->task_waiting_port_notif == NULL,
                        ESP_ERR_INVALID_STATE);
    s_port_inited[port->periph_idx] = false;
    esp_intr_disable(port->isr_hdl);
    HCD_EXIT_CRITICAL();

    esp_intr_free(port->isr_hdl);
    free(port->hal->channels.hdls);
    usb_dwc_hal_deinit(port->hal);
    port_obj_free(port);
    return ESP_OK;
}

esp_err_t hcd_port_command(hcd_port_handle_t port_hdl, hcd_port_cmd_t command)
{
    esp_err_t ret = ESP_ERR_INVALID_STATE;
    port_t *port = (port_t *)port_hdl;
    xSemaphoreTake(port->port_mux, portMAX_DELAY);
    HCD_ENTER_CRITICAL();
    if (s_port_inited[port->periph_idx] && !port->flags.event_pending) { // Port events need to be handled first before issuing a command
        port->flags.cmd_processing = 1;
        switch (command) {
        case HCD_PORT_CMD_POWER_ON: {
            ret = _port_cmd_power_on(port);
            break;
        }
        case HCD_PORT_CMD_POWER_OFF: {
            ret = _port_cmd_power_off(port);
            break;
        }
        case HCD_PORT_CMD_RESET: {
            ret = _port_cmd_reset(port);
            break;
        }
        case HCD_PORT_CMD_SUSPEND: {
            ret = _port_cmd_bus_suspend(port);
            break;
        }
        case HCD_PORT_CMD_RESUME: {
            ret = _port_cmd_bus_resume(port);
            break;
        }
        case HCD_PORT_CMD_DISABLE: {
            ret = _port_cmd_disable(port);
            break;
        }
#ifdef AUTO_PM_LIGHT_SLEEP
        case HCD_PORT_CMD_SUSPEND_LIGHT_SLEEP: {
            ret = _port_cmd_bus_suspend_light_sleep(port);
            break;
        }
#endif // AUTO_PM_LIGHT_SLEEP
        }
        port->flags.cmd_processing = 0;
    }
    HCD_EXIT_CRITICAL();
    xSemaphoreGive(port->port_mux);
    return ret;
}

hcd_port_state_t hcd_port_get_state(hcd_port_handle_t port_hdl)
{
    port_t *port = (port_t *)port_hdl;
    hcd_port_state_t ret;
    HCD_ENTER_CRITICAL();
    ret = port->state;
    HCD_EXIT_CRITICAL();
    return ret;
}

esp_err_t hcd_port_get_speed(hcd_port_handle_t port_hdl, usb_speed_t *speed)
{
    port_t *port = (port_t *)port_hdl;
    HCD_CHECK(speed != NULL, ESP_ERR_INVALID_ARG);
    HCD_ENTER_CRITICAL();
    // Device speed is only valid if there is device connected to the port that has been reset
    HCD_CHECK_FROM_CRIT(port->flags.conn_dev_ena, ESP_ERR_INVALID_STATE);
    *speed = get_usb_port_speed(usb_dwc_hal_port_get_conn_speed(port->hal));
    HCD_EXIT_CRITICAL();
    return ESP_OK;
}

bool hcd_port_get_tt_clear(hcd_port_handle_t port_hdl, hcd_tt_clear_t *tt_clear)
{
    bool ret = false;
#if HCD_BUFFER_DMA
    port_t *port = (port_t *)port_hdl;
    HCD_ENTER_CRITICAL();
    if (port->tt_clears_num > 0) {
        *tt_clear = port->tt_clears[0];
        port->tt_clears_num--;
        memmove(&port->tt_clears[0], &port->tt_clears[1], port->tt_clears_num * sizeof(hcd_tt_clear_t));
        ret = true;
    }
    HCD_EXIT_CRITICAL();
#else
    (void)port_hdl;
    (void)tt_clear;
#endif
    return ret;
}

hcd_port_event_t hcd_port_handle_event(hcd_port_handle_t port_hdl)
{
    port_t *port = (port_t *)port_hdl;
    hcd_port_event_t ret = HCD_PORT_EVENT_NONE;
    xSemaphoreTake(port->port_mux, portMAX_DELAY);
    HCD_ENTER_CRITICAL();
    if (s_port_inited[port->periph_idx] && port->flags.event_pending) {
        port->flags.event_pending = 0;
        port->flags.event_processing = 1;
        ret = port->last_event;
        switch (ret) {
        case HCD_PORT_EVENT_CONNECTION: {
            if (_port_debounce(port)) {
                ret = HCD_PORT_EVENT_CONNECTION;
            }
            break;
        }
        case HCD_PORT_EVENT_DISCONNECTION:
        case HCD_PORT_EVENT_ERROR:
        case HCD_PORT_EVENT_OVERCURRENT: {
            break;
        }
        default: {
            break;
        }
        }
        port->flags.event_processing = 0;
    } else {
        ret = HCD_PORT_EVENT_NONE;
    }
    HCD_EXIT_CRITICAL();
    xSemaphoreGive(port->port_mux);
    return ret;
}

esp_err_t hcd_port_recover(hcd_port_handle_t port_hdl)
{
    port_t *port = (port_t *)port_hdl;
    HCD_ENTER_CRITICAL();
    HCD_CHECK_FROM_CRIT(s_port_inited[port->periph_idx] && port->state == HCD_PORT_STATE_RECOVERY
                        && port->num_pipes_idle == 0 && port->num_pipes_queued == 0
                        && port->flags.val == 0 && port->task_waiting_port_notif == NULL,
                        ESP_ERR_INVALID_STATE);

    // In case, we are recovering from a state which has gated internal clock, ungate it to be able to reconnect a device
    // Soft reset does not clear the GateHclk bit
    _internal_clk_gate(port, false);
    // We are about to do a soft reset on the peripheral. Disable the peripheral throughout
    esp_intr_disable(port->isr_hdl);
    usb_dwc_hal_core_soft_reset(port->hal);
    port->state = HCD_PORT_STATE_NOT_POWERED;
    port->last_event = HCD_PORT_EVENT_NONE;
    port->flags.val = 0;

    // Clear the frame list. We set the frame list register and enable periodic scheduling after a successful reset
    memset(port->frame_list, 0, FRAME_LIST_LEN * sizeof(uint32_t));
    esp_intr_enable(port->isr_hdl);
    HCD_EXIT_CRITICAL();
    return ESP_OK;
}

void *hcd_port_get_context(hcd_port_handle_t port_hdl)
{
    port_t *port = (port_t *)port_hdl;
    void *ret;
    HCD_ENTER_CRITICAL();
    ret = port->context;
    HCD_EXIT_CRITICAL();
    return ret;
}

esp_err_t hcd_port_check_all_pipes_idle(hcd_port_handle_t port_hdl)
{
    port_t *port = (port_t *)port_hdl;

    HCD_ENTER_CRITICAL();
    HCD_CHECK_FROM_CRIT(s_port_inited[port->periph_idx], ESP_ERR_INVALID_STATE);
    HCD_CHECK_FROM_CRIT(port->num_pipes_queued == 0, ESP_ERR_NOT_FINISHED);
    HCD_EXIT_CRITICAL();

    return ESP_OK;
}
// --------------------------------------------------- HCD Pipes -------------------------------------------------------

// ----------------------- Private -------------------------

static inline hcd_pipe_event_t pipe_decode_error_event(usb_dwc_hal_chan_error_t chan_error)
{
    hcd_pipe_event_t event = HCD_PIPE_EVENT_NONE;
    switch (chan_error) {
    case USB_DWC_HAL_CHAN_ERROR_XCS_XACT:
        event = HCD_PIPE_EVENT_ERROR_XFER;
        break;
    case USB_DWC_HAL_CHAN_ERROR_BNA:
        event = HCD_PIPE_EVENT_ERROR_URB_NOT_AVAIL;
        break;
    case USB_DWC_HAL_CHAN_ERROR_PKT_BBL:
        event = HCD_PIPE_EVENT_ERROR_OVERFLOW;
        break;
    case USB_DWC_HAL_CHAN_ERROR_STALL:
        event = HCD_PIPE_EVENT_ERROR_STALL;
        break;
    }
    return event;
}

static dma_buffer_block_t *buffer_block_alloc(usb_transfer_type_t type)
{
    int desc_list_len;
    switch (type) {
    case USB_TRANSFER_TYPE_CTRL:
        desc_list_len = XFER_LIST_LEN_CTRL;
        break;
    case USB_TRANSFER_TYPE_ISOCHRONOUS:
        desc_list_len = XFER_LIST_LEN_ISOC;
        break;
    case USB_TRANSFER_TYPE_BULK:
        desc_list_len = XFER_LIST_LEN_BULK;
        break;
    default:    // USB_TRANSFER_TYPE_INTR:
        desc_list_len = XFER_LIST_LEN_INTR;
        break;
    }

    // DMA buffer block: Software structure for managing the transfer buffer
    dma_buffer_block_t *buffer = calloc(1, sizeof(dma_buffer_block_t));
    if (buffer == NULL) {
        return NULL;
    }

    // Transfer descriptor list: Must be 512 aligned and DMA capable (USB-DWC requirement) and its size must be cache aligned
    void *xfer_desc_list = heap_caps_aligned_calloc(USB_DWC_QTD_LIST_MEM_ALIGN, desc_list_len * sizeof(usb_dwc_ll_dma_qtd_t), 1, XFER_DESC_LIST_CAPS);

    if ((xfer_desc_list == NULL) || ((uintptr_t)xfer_desc_list & (USB_DWC_QTD_LIST_MEM_ALIGN - 1))) {
        free(buffer);
        heap_caps_free(xfer_desc_list);
        return NULL;
    }
    buffer->xfer_desc_list = xfer_desc_list;

    // Note for developers: We do not use heap_caps_get_allocated_size() because it is broken with HEAP_POISONING=COMPREHENSIVE
    size_t cache_align = 0;
    esp_cache_get_alignment(XFER_DESC_LIST_CAPS, &cache_align);
    buffer->xfer_desc_list_len_bytes = ALIGN_UP(desc_list_len * sizeof(usb_dwc_ll_dma_qtd_t), cache_align);
    return buffer;
}

static void buffer_block_free(dma_buffer_block_t *buffer)
{
    if (buffer == NULL) {
        return;
    }
    heap_caps_free(buffer->xfer_desc_list);
    free(buffer);
}

static bool pipe_args_usb_compliance_verification(const hcd_pipe_config_t *pipe_config, usb_speed_t port_speed, usb_transfer_type_t type)
{
    // Check if pipe can be supported
    if (port_speed == USB_SPEED_LOW && pipe_config->dev_speed == USB_SPEED_FULL) {
        ESP_LOGE(HCD_DWC_TAG, "Low speed port does not support full speed pipe");
        return false;
    }

    if (pipe_config->dev_speed == USB_SPEED_LOW && (type == USB_TRANSFER_TYPE_BULK || type == USB_TRANSFER_TYPE_ISOCHRONOUS)) {
        ESP_LOGE(HCD_DWC_TAG, "Low speed does not support Bulk or Isochronous pipes");
        return false;
    }

    return true;
}

static bool pipe_alloc_hcd_support_verification(usb_dwc_hal_context_t *hal, const usb_ep_desc_t *ep_desc)
{
    assert(hal != NULL);
    assert(ep_desc != NULL);

    usb_hal_fifo_mps_limits_t mps_limits = {0};
    usb_dwc_hal_get_mps_limits(hal, &mps_limits);
    const usb_transfer_type_t type = USB_EP_DESC_GET_XFERTYPE(ep_desc);

    // Check the pipe's interval is not zero
    if ((type == USB_TRANSFER_TYPE_INTR || type == USB_TRANSFER_TYPE_ISOCHRONOUS) &&
            (ep_desc->bInterval == 0)) {
        ESP_LOGE(HCD_DWC_TAG, "bInterval value (%d) invalid for pipe type INTR/ISOC",
                 ep_desc->bInterval);
        return false;
    }

    // Check if pipe MPS exceeds HCD MPS limits (due to DWC FIFO sizing)
    int limit;
    if (USB_EP_DESC_GET_EP_DIR(ep_desc)) { // IN
        limit = mps_limits.in_mps;
    } else {    // OUT
        if (type == USB_TRANSFER_TYPE_CTRL || type == USB_TRANSFER_TYPE_BULK) {
            limit = mps_limits.non_periodic_out_mps;
        } else {
            limit = mps_limits.periodic_out_mps;
        }
    }

    if (USB_EP_DESC_GET_MPS(ep_desc) > limit) {
        ESP_LOGE(HCD_DWC_TAG, "EP MPS (%d) exceeds supported limit (%d)",
                 USB_EP_DESC_GET_MPS(ep_desc),
                 limit);
        return false;
    }

    return true;
}

static void pipe_set_ep_char(const hcd_pipe_config_t *pipe_config, usb_transfer_type_t type, bool is_default_pipe, int pipe_idx, usb_speed_t port_speed, usb_dwc_hal_ep_char_t *ep_char)
{
    // Initialize EP characteristics
    usb_dwc_xfer_type_t hal_xfer_type;
    switch (type) {
    case USB_TRANSFER_TYPE_CTRL:
        hal_xfer_type = USB_DWC_XFER_TYPE_CTRL;
        break;
    case USB_TRANSFER_TYPE_ISOCHRONOUS:
        hal_xfer_type = USB_DWC_XFER_TYPE_ISOCHRONOUS;
        break;
    case USB_TRANSFER_TYPE_BULK:
        hal_xfer_type = USB_DWC_XFER_TYPE_BULK;
        break;
    default:    // USB_TRANSFER_TYPE_INTR
        hal_xfer_type = USB_DWC_XFER_TYPE_INTR;
        break;
    }
    ep_char->type = hal_xfer_type;
    if (is_default_pipe) {
        ep_char->bEndpointAddress = 0;
        // Set the default pipe's MPS to the worst case MPS for the device's speed
        ep_char->mps = (pipe_config->dev_speed == USB_SPEED_LOW) ? CTRL_EP_MAX_MPS_LS : CTRL_EP_MAX_MPS_HSFS;
    } else {
        ep_char->bEndpointAddress = pipe_config->ep_desc->bEndpointAddress;
        ep_char->mps = USB_EP_DESC_GET_MPS(pipe_config->ep_desc);
    }
    ep_char->dev_addr = pipe_config->dev_addr;
    ep_char->ls_via_fs_hub = 0;
    if (pipe_idx > 0) {
        // TODO: remove warning after IDF-12986
        if (port_speed == USB_SPEED_FULL && pipe_config->dev_speed == USB_SPEED_LOW) {
            ESP_LOGW(HCD_DWC_TAG, "Low-speed, extra delay will be applied in ISR");
            ep_char->ls_via_fs_hub = 1;
        }
    }
    // Calculate the pipe's interval in terms of USB frames
    // @see USB-OTG programming guide chapter 6.5 for more information
    if (type == USB_TRANSFER_TYPE_INTR || type == USB_TRANSFER_TYPE_ISOCHRONOUS) {
        // Convert bInterval field to real value
        // @see USB 2.0 specs, Table 9-13
        unsigned int interval_value;
        if (type == USB_TRANSFER_TYPE_INTR && pipe_config->dev_speed != USB_SPEED_HIGH) {
            interval_value = pipe_config->ep_desc->bInterval;
        } else {
            interval_value = (1 << (pipe_config->ep_desc->bInterval - 1));
        }
        ep_char->periodic.interval = interval_value;
        // We are the Nth pipe to be allocated. Use N as a phase offset
        unsigned int xfer_list_len = (type == USB_TRANSFER_TYPE_INTR) ? XFER_LIST_LEN_INTR : XFER_LIST_LEN_ISOC;
        ep_char->periodic.offset = (pipe_idx % xfer_list_len) % interval_value;
        ep_char->periodic.is_hs = (pipe_config->dev_speed == USB_SPEED_HIGH);
    } else {
        ep_char->periodic.interval = 0;
        ep_char->periodic.offset = 0;
    }
}

// ---------------------- Commands -------------------------

static esp_err_t _pipe_cmd_halt(pipe_t *pipe)
{
    esp_err_t ret;

    // If pipe is already halted, just return.
    if (pipe->state == HCD_PIPE_STATE_HALTED) {
        ret = ESP_OK;
        goto exit;
    }
    // If the pipe's port is invalid, we just mark the pipe as halted without needing to halt the underlying channel
    if (pipe->port->flags.conn_dev_ena // Skip halting the underlying channel if the port is invalid
            && !_chan_request_halt(pipe)) {   // Check if the channel is already halted
        // Channel is not halted, we need to request and wait for a haltWe need to wait for channel to be halted.
        pipe->cs_flags.waiting_halt = 1;
        _internal_pipe_event_wait(pipe);
        pipe->cs_flags.waiting_halt = 0;
        // State should have been updated in the ISR
        assert(pipe->state == HCD_PIPE_STATE_HALTED);
    } else {
        // We are already halted, just need to update the state
        _chan_mark_halted(pipe);
        pipe->state = HCD_PIPE_STATE_HALTED;
    }
    ret = ESP_OK;
exit:
    return ret;
}

static esp_err_t _pipe_cmd_flush(pipe_t *pipe)
{
    esp_err_t ret;
    // The pipe must be halted in order to be flushed
    if (pipe->state != HCD_PIPE_STATE_HALTED) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }
    // If the port is still valid, we are canceling transfers. Otherwise, we are flushing due to a port error
    bool canceled = pipe->port->flags.conn_dev_ena;
    bool call_pipe_cb;
    // Flush any filled buffers
    call_pipe_cb = _buffer_flush_all(pipe, canceled);
    // Move all URBs from the pending tailq to the done tailq
    if (pipe->num_urb_pending > 0) {
        // Process all remaining pending URBs
        urb_t *urb;
        TAILQ_FOREACH(urb, &pipe->pending_urb_tailq, tailq_entry) {
            // Update the URB's current state
            urb->hcd_var = URB_HCD_STATE_DONE;
            // URBs were never executed, Update the actual_num_bytes and status
            urb->transfer.actual_num_bytes = 0;
            urb->transfer.status = (canceled) ? USB_TRANSFER_STATUS_CANCELED : USB_TRANSFER_STATUS_NO_DEVICE;
            if (pipe->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS) {
                // Update the URB's isoc packet descriptors as well
                for (int pkt_idx = 0; pkt_idx < urb->transfer.num_isoc_packets; pkt_idx++) {
                    urb->transfer.isoc_packet_desc[pkt_idx].actual_num_bytes = 0;
                    urb->transfer.isoc_packet_desc[pkt_idx].status = (canceled) ? USB_TRANSFER_STATUS_CANCELED : USB_TRANSFER_STATUS_NO_DEVICE;
                }
            }
        }
        // Concatenated pending tailq to the done tailq
        TAILQ_CONCAT(&pipe->done_urb_tailq, &pipe->pending_urb_tailq, tailq_entry);
        pipe->num_urb_done += pipe->num_urb_pending;
        pipe->num_urb_pending = 0;
        call_pipe_cb = true;
    }
    if (call_pipe_cb) {
        // One or more URBs can be dequeued as a result of the flush. We need to call the callback
        HCD_EXIT_CRITICAL();
        pipe->callback((hcd_pipe_handle_t)pipe, HCD_PIPE_EVENT_URB_DONE, pipe->callback_arg, false);
        HCD_ENTER_CRITICAL();
    }
    ret = ESP_OK;
exit:
    return ret;
}

static esp_err_t _pipe_cmd_clear(pipe_t *pipe)
{
    esp_err_t ret;
    // Pipe must be in the halted state in order to be made active, and there must be an enabled device on the port
    if (pipe->state != HCD_PIPE_STATE_HALTED || !pipe->port->flags.conn_dev_ena) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }
    // Update the pipe's state
    pipe->state = HCD_PIPE_STATE_ACTIVE;
    if (pipe->num_urb_pending > 0) {
        // Fill as many buffers as possible
        while (_buffer_can_fill(pipe)) {
            _buffer_fill(pipe);
        }
    }
    // Execute any filled buffers
    if (_buffer_can_exec(pipe)) {
        _buffer_exec(pipe);
    }

    ret = ESP_OK;
exit:
    return ret;
}

static esp_err_t _pipe_cmd_reset_data_toggle(pipe_t *pipe)
{
    esp_err_t ret;
    // Pipe must be in the halted state, so the underlying channel is disabled and HCTSIZ.Pid can be reprogrammed
    if (pipe->state != HCD_PIPE_STATE_HALTED) {
        ret = ESP_ERR_INVALID_STATE;
        goto exit;
    }
    // Bulk/interrupt pipes rely on the core-maintained HCTSIZ.Pid. Resync it to DATA0 only when the device
    // endpoint's data toggle was reinitialized to DATA0 as well, i.e. via CLEAR_FEATURE(ENDPOINT_HALT) (USB 2.0 section 9.4.5).
    // Control pipes set their stage PIDs explicitly and isochronous pipes have no data toggle
    if (pipe->ep_char.type == USB_DWC_XFER_TYPE_BULK || pipe->ep_char.type == USB_DWC_XFER_TYPE_INTR) {
        usb_dwc_hal_chan_set_pid(pipe->chan_obj, 0);    // 0 = DATA0
    }
    ret = ESP_OK;
exit:
    return ret;
}

// ----------------------- Public --------------------------

// The share of a full-speed frame a translator may give periodic transfers: 90% (USB 2.0, 5.6.4 and 11.18)
#define TT_PERIODIC_NS_PER_FRAME    900000
#define TT_UFRAME_BYTES             188     // Full-speed bytes a translator is budgeted in one microframe

/**
 * @brief The full- or low-speed bus time of one transaction of a periodic endpoint behind a translator, in ns
 *
 * USB 2.0, 5.11.3, with bit stuffing at its worst (7 bits for every 6).
 */
static uint32_t tt_periodic_ns(usb_transfer_type_t type, bool ls, bool is_in, uint32_t mps)
{
    const uint64_t bits_x1000 = 3167 + (56000ULL * mps) / 6;
    if (ls) {
        return (is_in ? 64060 : 64107) + 2 * 667 + (uint32_t)(bits_x1000 * 676670 / 1000000);
    }
    uint32_t base = (type == USB_TRANSFER_TYPE_ISOCHRONOUS) ? (is_in ? 7268 : 6265) : 9107;
    return base + (uint32_t)(bits_x1000 * 83540 / 1000000);
}

/**
 * @brief Add a periodic split pipe's full-speed bytes to the microframes they run in: the microframes after its
 * start split, 188 bytes to each
 */
static void tt_uframe_load(uint32_t ss, uint32_t bytes, uint32_t used[8])
{
    for (uint32_t f = ss + 1; bytes > 0 && f < 8; f++) {
        uint32_t part = (bytes > TT_UFRAME_BYTES) ? TT_UFRAME_BYTES : bytes;
        used[f] += part;
        bytes -= part;
    }
}

/**
 * @brief The microframe for a periodic split pipe's start split, so that what the translator runs on the full-speed
 * bus for it doesn't overlap what it runs for the others, and an IN's complete splits all fall in the frame
 *
 * @return The microframe, or -1 if there is none
 */
static int tt_uframe_place(const uint32_t used[8], uint32_t bytes, bool is_in)
{
    const uint32_t n = (bytes + TT_UFRAME_BYTES - 1) / TT_UFRAME_BYTES;
    const uint32_t last = is_in ? 6 : 7;    // An IN's last complete split comes the microframe after its data
    for (uint32_t ss = 0; ss + (n ? n : 1) <= last; ss++) {
        uint32_t trial[8];
        memcpy(trial, used, sizeof(trial));
        tt_uframe_load(ss, bytes, trial);
        bool fits = true;
        for (int f = 0; f < 8; f++) {
            fits &= trial[f] <= TT_UFRAME_BYTES;
        }
        if (fits) {
            return (int)ss;
        }
    }
    return -1;
}

esp_err_t hcd_pipe_alloc(hcd_port_handle_t port_hdl, const hcd_pipe_config_t *pipe_config, hcd_pipe_handle_t *pipe_hdl)
{
    HCD_CHECK(port_hdl != NULL && pipe_config != NULL && pipe_hdl != NULL, ESP_ERR_INVALID_ARG);
    port_t *port = (port_t *)port_hdl;
    HCD_ENTER_CRITICAL();
    // Can only allocate a pipe if the target port is initialized and connected to an enabled device
    HCD_CHECK_FROM_CRIT(s_port_inited[port->periph_idx] && port->flags.conn_dev_ena, ESP_ERR_INVALID_STATE);
    usb_speed_t port_speed = port->speed;
    int pipe_idx = port->num_pipes_idle + port->num_pipes_queued;
    HCD_EXIT_CRITICAL();

    usb_transfer_type_t type;
    bool is_default;
    if (pipe_config->ep_desc == NULL) {
        // Default CTRL pipe allocation
        type = USB_TRANSFER_TYPE_CTRL;
        is_default = true;
    } else {
        type = USB_EP_DESC_GET_XFERTYPE(pipe_config->ep_desc);
        is_default = false;
    }

    esp_err_t ret;
    // Check if pipe configuration can be supported
    if (!pipe_args_usb_compliance_verification(pipe_config, port_speed, type)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    // Default pipes have a NULL ep_desc thus should skip the HCD support verification
    if (!is_default && !pipe_alloc_hcd_support_verification(port->hal, pipe_config->ep_desc)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    // Allocate the pipe resources
    pipe_t *pipe = calloc(1, sizeof(pipe_t));
    usb_dwc_hal_chan_t *chan_obj = calloc(1, sizeof(usb_dwc_hal_chan_t));
    dma_buffer_block_t *buffers[NUM_BUFFERS] = {0};
    if (pipe == NULL || chan_obj == NULL) {
        ret = ESP_ERR_NO_MEM;
        goto err;
    }
    for (int i = 0; i < NUM_BUFFERS; i++) {
        buffers[i] = buffer_block_alloc(type);
        if (buffers[i] == NULL) {
            ret = ESP_ERR_NO_MEM;
            goto err;
        }
    }

    // Initialize pipe object
    TAILQ_INIT(&pipe->pending_urb_tailq);
    TAILQ_INIT(&pipe->done_urb_tailq);
    for (int i = 0; i < NUM_BUFFERS; i++) {
        pipe->buffers[i] = buffers[i];
    }
    pipe->multi_buffer_control.buffer_num_to_fill = NUM_BUFFERS;
    pipe->port = port;
    pipe->chan_obj = chan_obj;
    usb_dwc_hal_ep_char_t ep_char;
    pipe_set_ep_char(pipe_config, type, is_default, pipe_idx, port_speed, &ep_char);
    memcpy(&pipe->ep_char, &ep_char, sizeof(usb_dwc_hal_ep_char_t));
    pipe->state = HCD_PIPE_STATE_ACTIVE;
    pipe->tt_hub_addr = (port_speed == USB_SPEED_HIGH) ? pipe_config->tt_hub_addr : 0;
    pipe->tt_port_num = pipe->tt_hub_addr ? pipe_config->tt_port_num : 0;
    pipe->tt_ls = pipe->tt_hub_addr && pipe_config->dev_speed == USB_SPEED_LOW;
    const bool tt_periodic = pipe->tt_hub_addr && (type == USB_TRANSFER_TYPE_INTR || type == USB_TRANSFER_TYPE_ISOCHRONOUS);
    const bool tt_iso_out = pipe->tt_hub_addr && type == USB_TRANSFER_TYPE_ISOCHRONOUS
                            && !(pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK);
    if (tt_periodic) {
        pipe->tt_ns = tt_periodic_ns(type, pipe->tt_ls, pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK,
                                     pipe->ep_char.mps);
    }
#if HCD_BUFFER_DMA
    if (port->bdma && pipe->tt_hub_addr && type == USB_TRANSFER_TYPE_ISOCHRONOUS
            && (pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK)) {
        size_t align = 0;
        esp_cache_get_alignment(XFER_DESC_LIST_CAPS, &align);
        if (align < 4) {
            align = 4;
        }
        pipe->split_in_buf_len = ALIGN_UP(pipe->ep_char.mps, align);
        pipe->split_in_buf = heap_caps_aligned_calloc(align, 1, pipe->split_in_buf_len, XFER_DESC_LIST_CAPS);
        if (pipe->split_in_buf == NULL) {
            ret = ESP_ERR_NO_MEM;
            goto err;
        }
    }
#endif
    pipe->callback = pipe_config->callback;
    pipe->callback_arg = pipe_config->callback_arg;
    pipe->context = pipe_config->context;

    // Allocate channel
    HCD_ENTER_CRITICAL();
    if (!s_port_inited[port->periph_idx] || !port->flags.conn_dev_ena) {
        HCD_EXIT_CRITICAL();
        ret = ESP_ERR_INVALID_STATE;
        goto err;
    }
    if (tt_periodic) {
        // A translator runs every periodic transaction of the devices behind it in each full-speed frame, so what
        // they take together has to fit in one. (The budget counts each endpoint in every frame, whatever its
        // interval.) Each isochronous pipe also gets microframes of its own for what the translator runs for it,
        // 188 bytes to a microframe, and the translator serves one isochronous OUT endpoint.
        uint32_t used = 0;
        uint32_t uframes[8] = {0};
        bool iso_out = false;
        pipe_t *other;
        TAILQ_FOREACH(other, &port->pipes_idle_tailq, tailq_entry) {
            if (other->tt_hub_addr == pipe->tt_hub_addr) {
                if (other->tt_ns) {
                    tt_uframe_load(other->tt_ss, other->ep_char.mps, uframes);
                }
                used += other->tt_ns;
                iso_out |= other->tt_ns && other->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS
                           && !(other->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK);
            }
        }
        TAILQ_FOREACH(other, &port->pipes_active_tailq, tailq_entry) {
            if (other->tt_hub_addr == pipe->tt_hub_addr) {
                if (other->tt_ns) {
                    tt_uframe_load(other->tt_ss, other->ep_char.mps, uframes);
                }
                used += other->tt_ns;
                iso_out |= other->tt_ns && other->ep_char.type == USB_DWC_XFER_TYPE_ISOCHRONOUS
                           && !(other->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK);
            }
        }
        if (used + pipe->tt_ns > TT_PERIODIC_NS_PER_FRAME || (tt_iso_out && iso_out)) {
            HCD_EXIT_CRITICAL();
            if (tt_iso_out && iso_out) {
                ESP_LOGE(HCD_DWC_TAG, "EP 0x%02x: the transaction translator of hub %d already serves an isochronous OUT endpoint",
                         pipe->ep_char.bEndpointAddress, pipe->tt_hub_addr);
            } else {
                ESP_LOGE(HCD_DWC_TAG, "EP 0x%02x needs %"PRIu32" us of each full-speed frame; the transaction translator of hub %d has %"PRIu32" us left",
                         pipe->ep_char.bEndpointAddress, pipe->tt_ns / 1000, pipe->tt_hub_addr,
                         (used < TT_PERIODIC_NS_PER_FRAME) ? (TT_PERIODIC_NS_PER_FRAME - used) / 1000 : 0);
            }
            ret = ESP_ERR_NOT_SUPPORTED;
            goto err;
        }
        if (type == USB_TRANSFER_TYPE_ISOCHRONOUS) {
            const bool is_in = pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK;
            int ss = tt_uframe_place(uframes, pipe->ep_char.mps, is_in);
            if (ss < 0) {
                HCD_EXIT_CRITICAL();
                ESP_LOGE(HCD_DWC_TAG, "EP 0x%02x: no microframes of hub %d's transaction translator are free for its %d-byte packets",
                         pipe->ep_char.bEndpointAddress, pipe->tt_hub_addr, pipe->ep_char.mps);
                ret = ESP_ERR_NOT_SUPPORTED;
                goto err;
            }
            pipe->tt_ss = (uint8_t)ss;
        }
        // (An interrupt pipe's start split goes in the first microframe)
    }
    bool chan_allocated = usb_dwc_hal_chan_alloc(port->hal, pipe->chan_obj, (void *) pipe);
    if (!chan_allocated) {
        HCD_EXIT_CRITICAL();
        // The only reason why alloc channel could return false is no more free channels
        ESP_LOGE(HCD_DWC_TAG, "No more HCD channels available");
        ret = ESP_ERR_NOT_SUPPORTED;
        goto err;
    }
    pipe_chan_set_ep_char(port, pipe);
    CACHE_SYNC_FRAME_LIST(port->frame_list);
    // Add the pipe to the list of idle pipes in the port object
    TAILQ_INSERT_TAIL(&port->pipes_idle_tailq, pipe, tailq_entry);
    port->num_pipes_idle++;
    HCD_EXIT_CRITICAL();

    *pipe_hdl = (hcd_pipe_handle_t)pipe;
    return ESP_OK;

err:
    for (int i = 0; i < NUM_BUFFERS; i++) {
        buffer_block_free(buffers[i]);
    }
    free(chan_obj);
    if (pipe != NULL) {
#if HCD_BUFFER_DMA
        heap_caps_free(pipe->split_in_buf);
#endif
        free(pipe);
    }
    return ret;
}

int hcd_pipe_get_mps(hcd_pipe_handle_t pipe_hdl)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    int mps;
    HCD_ENTER_CRITICAL();
    mps = pipe->ep_char.mps;
    HCD_EXIT_CRITICAL();
    return mps;
}

int hcd_pipe_get_xfer_size_limit(hcd_pipe_handle_t pipe_hdl)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    int limit;
    // the HAL returns the per-transfer byte limit floored to a whole number of maximum-sized packets
#ifndef USB_DWC_LL_QTD_NON_ISO_MAX_XFER_SIZE
    // for the IDF versions, where the usb_dwc_hal_get_xfer_size_limit() API does not yet exist
    const int usb_dwc_qtd_non_iso_max_xfer_size = ((1U << 17) - 1);
    limit = usb_dwc_qtd_non_iso_max_xfer_size;
    limit -= (limit % pipe->ep_char.mps);
#else
    HCD_ENTER_CRITICAL();
    limit = (int)usb_dwc_hal_get_xfer_size_limit(pipe->port->hal, pipe->ep_char.mps);
    HCD_EXIT_CRITICAL();
#endif
    return limit;
}

esp_err_t hcd_pipe_free(hcd_pipe_handle_t pipe_hdl)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    HCD_ENTER_CRITICAL();
    // Check that all URBs have been removed and pipe has no pending events
    HCD_CHECK_FROM_CRIT(!pipe->multi_buffer_control.buffer_is_executing
                        && !pipe->cs_flags.has_urb,
                        ESP_ERR_INVALID_STATE);
    // Remove pipe from the list of idle pipes (it must be in the idle list because it should have no queued URBs)
    TAILQ_REMOVE(&pipe->port->pipes_idle_tailq, pipe, tailq_entry);
    pipe->port->num_pipes_idle--;
#if HCD_BUFFER_DMA
    if (pipe->port->bdma) {
        bd_unwait(pipe);
    }
#endif
    usb_dwc_hal_chan_free(pipe->port->hal, pipe->chan_obj);
    HCD_EXIT_CRITICAL();

    // Free pipe resources
    for (int i = 0; i < NUM_BUFFERS; i++) {
        buffer_block_free(pipe->buffers[i]);
    }
    free(pipe->chan_obj);
#if HCD_BUFFER_DMA
    heap_caps_free(pipe->split_in_buf);
#endif
    free(pipe);
    return ESP_OK;
}

esp_err_t hcd_pipe_update_mps(hcd_pipe_handle_t pipe_hdl, int mps)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    HCD_ENTER_CRITICAL();
    // Check if pipe is in the correct state to be updated
    HCD_CHECK_FROM_CRIT(!pipe->cs_flags.pipe_cmd_processing &&
                        !pipe->cs_flags.has_urb,
                        ESP_ERR_INVALID_STATE);
    pipe->ep_char.mps = mps;
    // Update the underlying channel's registers
    pipe_chan_set_ep_char(pipe->port, pipe);
    HCD_EXIT_CRITICAL();
    return ESP_OK;
}

esp_err_t hcd_pipe_update_dev_addr(hcd_pipe_handle_t pipe_hdl, uint8_t dev_addr)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    HCD_ENTER_CRITICAL();
    // Check if pipe is in the correct state to be updated
    HCD_CHECK_FROM_CRIT(!pipe->cs_flags.pipe_cmd_processing &&
                        !pipe->cs_flags.has_urb,
                        ESP_ERR_INVALID_STATE);
    pipe->ep_char.dev_addr = dev_addr;
    // Update the underlying channel's registers
    pipe_chan_set_ep_char(pipe->port, pipe);
    HCD_EXIT_CRITICAL();
    return ESP_OK;
}

void *hcd_pipe_get_context(hcd_pipe_handle_t pipe_hdl)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    void *ret;
    HCD_ENTER_CRITICAL();
    ret = pipe->context;
    HCD_EXIT_CRITICAL();
    return ret;
}

hcd_pipe_state_t hcd_pipe_get_state(hcd_pipe_handle_t pipe_hdl)
{
    hcd_pipe_state_t ret;
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    HCD_ENTER_CRITICAL();
    ret = pipe->state;
    HCD_EXIT_CRITICAL();
    return ret;
}

unsigned int hcd_pipe_get_num_urbs(hcd_pipe_handle_t pipe_hdl)
{
    unsigned int ret;
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    HCD_ENTER_CRITICAL();
    ret = pipe->num_urb_pending + pipe->num_urb_done;
    HCD_EXIT_CRITICAL();
    return ret;
}

esp_err_t hcd_pipe_command(hcd_pipe_handle_t pipe_hdl, hcd_pipe_cmd_t command)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    esp_err_t ret = ESP_OK;

    HCD_ENTER_CRITICAL();
    pipe->cs_flags.pipe_cmd_processing = 1;
    switch (command) {
    case HCD_PIPE_CMD_HALT: {
        ret = _pipe_cmd_halt(pipe);
        break;
    }
    case HCD_PIPE_CMD_FLUSH: {
        ret = _pipe_cmd_flush(pipe);
        break;
    }
    case HCD_PIPE_CMD_CLEAR: {
        ret = _pipe_cmd_clear(pipe);
        break;
    }
    case HCD_PIPE_CMD_RESET_DATA_TOGGLE: {
        ret = _pipe_cmd_reset_data_toggle(pipe);
        break;
    }
    }
    pipe->cs_flags.pipe_cmd_processing = 0;
    HCD_EXIT_CRITICAL();
    return ret;
}

hcd_pipe_event_t hcd_pipe_get_event(hcd_pipe_handle_t pipe_hdl)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    hcd_pipe_event_t ret;
    HCD_ENTER_CRITICAL();
    ret = pipe->last_event;
    pipe->last_event = HCD_PIPE_EVENT_NONE;
    HCD_EXIT_CRITICAL();
    return ret;
}

// ------------------------------------------------- Buffer Control ----------------------------------------------------

static inline void _buffer_fill_ctrl(dma_buffer_block_t *buffer, usb_transfer_t *transfer)
{
    // Get information about the control transfer by analyzing the setup packet (the first 8 bytes of the URB's data)
    usb_setup_packet_t *setup_pkt = (usb_setup_packet_t *)transfer->data_buffer;
    bool data_stg_in = (setup_pkt->bmRequestType & USB_BM_REQUEST_TYPE_DIR_IN);
    bool data_stg_skip = (setup_pkt->wLength == 0);
    // Fill setup stage
    usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 0, transfer->data_buffer, sizeof(usb_setup_packet_t),
                               USB_DWC_HAL_XFER_DESC_FLAG_SETUP | USB_DWC_HAL_XFER_DESC_FLAG_HOC);
    // Fill data stage
    if (data_stg_skip) {
        // Not data stage. Fill with an empty descriptor
        usb_dwc_hal_xfer_desc_clear(buffer->xfer_desc_list, 1);
    } else {
        // Fill data stage. Note that we still fill with transfer->num_bytes instead of setup_pkt->wLength as it's possible to require more bytes than wLength
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 1, transfer->data_buffer + sizeof(usb_setup_packet_t), transfer->num_bytes - sizeof(usb_setup_packet_t),
                                   ((data_stg_in) ? USB_DWC_HAL_XFER_DESC_FLAG_IN : 0) | USB_DWC_HAL_XFER_DESC_FLAG_HOC);
    }
    // Fill status stage (i.e., a zero length packet). If data stage is skipped, the status stage is always IN.
    usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 2, NULL, 0,
                               ((data_stg_in && !data_stg_skip) ? 0 : USB_DWC_HAL_XFER_DESC_FLAG_IN) | USB_DWC_HAL_XFER_DESC_FLAG_HOC);
    // Update buffer flags
    buffer->flags.ctrl.data_stg_in = data_stg_in;
    buffer->flags.ctrl.data_stg_skip = data_stg_skip;
    buffer->flags.ctrl.cur_stg = 0;
}

static inline void _buffer_fill_bulk(dma_buffer_block_t *buffer, usb_transfer_t *transfer, bool is_in, int mps)
{
    // Only add a zero length packet if OUT, flag is set, and transfer length is multiple of EP's MPS
    // Minor optimization: Do the mod operation last
    bool zero_len_packet = !is_in && (transfer->flags & USB_TRANSFER_FLAG_ZERO_PACK) && (transfer->num_bytes % mps == 0);
    if (is_in) {
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 0, transfer->data_buffer, transfer->num_bytes,
                                   USB_DWC_HAL_XFER_DESC_FLAG_IN | USB_DWC_HAL_XFER_DESC_FLAG_HOC);
    } else { // OUT
        if (zero_len_packet) {
            // Adding a zero length packet, so two descriptors are used.
            usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 0, transfer->data_buffer, transfer->num_bytes, 0);
            usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 1, NULL, 0, USB_DWC_HAL_XFER_DESC_FLAG_HOC);
        } else {
            // Zero length packet not required. One descriptor is enough
            usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, 0, transfer->data_buffer, transfer->num_bytes, USB_DWC_HAL_XFER_DESC_FLAG_HOC);
        }
    }
    // Update buffer flags
    buffer->flags.bulk.zero_len_packet = zero_len_packet;
}

static inline void _buffer_fill_intr(dma_buffer_block_t *buffer, usb_transfer_t *transfer, bool is_in, int mps)
{
    int num_qtds;
    int mod_mps = transfer->num_bytes % mps;
    // Only add a zero length packet if OUT, flag is set, and transfer length is multiple of EP's MPS
    bool zero_len_packet = !is_in && (transfer->flags & USB_TRANSFER_FLAG_ZERO_PACK) && (mod_mps == 0);
    if (is_in) {
        assert(mod_mps == 0);  // IN transfers MUST be integer multiple of MPS
        num_qtds = transfer->num_bytes / mps;   // Can just floor divide as it's already multiple of MPS
    } else {
        num_qtds = transfer->num_bytes / mps;   // Floor division to get the number of MPS sized packets
        if (mod_mps > 0) {
            num_qtds++; // Add a short packet for the remainder
        }
    }
    assert(((zero_len_packet) ? num_qtds + 1 : num_qtds) <= XFER_LIST_LEN_INTR); // Check that the number of QTDs doesn't exceed the QTD list's length

    uint32_t xfer_desc_flags = (is_in) ? USB_DWC_HAL_XFER_DESC_FLAG_IN : 0;
    int bytes_filled = 0;
    // Fill all but last QTD
    for (int i = 0; i < num_qtds - 1; i++) {
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, i, &transfer->data_buffer[bytes_filled], mps, xfer_desc_flags);
        bytes_filled += mps;
    }
    // Fill last QTD and zero length packet
    if (zero_len_packet) {
        // Fill in last data packet without HOC flag
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, num_qtds - 1, &transfer->data_buffer[bytes_filled], transfer->num_bytes - bytes_filled,
                                   xfer_desc_flags);
        // HOC flag goes to zero length packet instead
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, num_qtds, NULL, 0, USB_DWC_HAL_XFER_DESC_FLAG_HOC);
    } else {
        // Zero length packet not required. Fill in last QTD with HOC flag
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, num_qtds - 1, &transfer->data_buffer[bytes_filled], transfer->num_bytes - bytes_filled,
                                   xfer_desc_flags | USB_DWC_HAL_XFER_DESC_FLAG_HOC);
    }

    // Update buffer members and flags
    buffer->flags.intr.num_qtds = num_qtds;
    buffer->flags.intr.zero_len_packet = zero_len_packet;
}

static inline void IRAM_ATTR _buffer_fill_isoc(dma_buffer_block_t *buffer, usb_transfer_t *transfer, bool is_in, int mps, int interval, int start_idx)
{
    assert(interval > 0);
    assert(__builtin_popcount(interval) == 1); // Isochronous interval must be power of 2 according to USB2.0 specification
    int total_num_desc = transfer->num_isoc_packets * interval;
    assert(total_num_desc <= XFER_LIST_LEN_ISOC - XFER_LIST_ISOC_MARGIN); // Some space in the qTD list is reserved for timing margin
    int desc_idx = start_idx;
    int bytes_filled = 0;
    // Zeroize the whole QTD, so we can focus only on the active descriptors
    memset(buffer->xfer_desc_list, 0, XFER_LIST_LEN_ISOC * sizeof(usb_dwc_ll_dma_qtd_t));
    for (int pkt_idx = 0; pkt_idx < transfer->num_isoc_packets; pkt_idx++) {
        int xfer_len = transfer->isoc_packet_desc[pkt_idx].num_bytes;
        uint32_t flags = (is_in) ? USB_DWC_HAL_XFER_DESC_FLAG_IN : 0;
        if (pkt_idx == transfer->num_isoc_packets - 1) {
            // Last packet, set the the HOC flag
            flags |= USB_DWC_HAL_XFER_DESC_FLAG_HOC;
        }
        usb_dwc_hal_xfer_desc_fill(buffer->xfer_desc_list, desc_idx, &transfer->data_buffer[bytes_filled], xfer_len, flags);
        bytes_filled += xfer_len;
        desc_idx += interval;
        desc_idx %= XFER_LIST_LEN_ISOC;
    }
    // Update buffer members and flags
    buffer->flags.isoc.num_qtds = total_num_desc;
    buffer->flags.isoc.interval = interval;
    buffer->flags.isoc.start_idx = start_idx;
    buffer->flags.isoc.next_start_idx = desc_idx;
}

static void IRAM_ATTR _buffer_fill(pipe_t *pipe)
{
    // Get an URB from the pending tailq
    urb_t *urb = TAILQ_FIRST(&pipe->pending_urb_tailq);
    assert(pipe->num_urb_pending > 0 && urb != NULL);
    TAILQ_REMOVE(&pipe->pending_urb_tailq, urb, tailq_entry);
    pipe->num_urb_pending--;

    // Select the inactive buffer
    assert(pipe->multi_buffer_control.buffer_num_to_exec <= NUM_BUFFERS);
    dma_buffer_block_t *buffer_to_fill = pipe->buffers[pipe->multi_buffer_control.wr_idx];
    buffer_to_fill->status_flags.val = 0;   // Clear the buffer's status flags
    assert(buffer_to_fill->urb == NULL);
    bool is_in = pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK;
    int mps = pipe->ep_char.mps;
    usb_transfer_t *transfer = &urb->transfer;
    switch (pipe->ep_char.type) {
    case USB_DWC_XFER_TYPE_CTRL: {
        _buffer_fill_ctrl(buffer_to_fill, transfer);
        break;
    }
    case USB_DWC_XFER_TYPE_ISOCHRONOUS: {
        uint16_t start_idx;
        // Interval in frames (FS) or microframes (HS). But it does not matter here, as each QTD represents one transaction in a frame or microframe
        unsigned int interval = pipe->ep_char.periodic.interval;
        if (interval > XFER_LIST_LEN_ISOC) {
            // Each QTD in the list corresponds to one frame/microframe. Interval > Descriptor_list does not make sense here.
            interval = XFER_LIST_LEN_ISOC;
        }
        if (pipe->multi_buffer_control.buffer_num_to_exec == 0) {
            // There are no more previously filled buffers to execute. We need to calculate a new start index based on HFNUM and the pipe's schedule
            uint16_t cur_frame_num = usb_dwc_hal_port_get_cur_frame_num(pipe->port->hal);
            start_idx = cur_frame_num + 1;      // This is the next frame that the periodic scheduler will fetch
            start_idx += XFER_LIST_ISOC_MARGIN; // Start scheduling with a little delay. This will get us enough timing margin so no transfer is skipped

            // Only every (interval + offset) transfer belongs to this channel
            // Following calculation effectively rounds up to nearest (interval + offset)
            if (interval > 1) {
                uint32_t interval_offset = (start_idx - pipe->ep_char.periodic.offset) % interval; // Can be <0, interval)
                if (interval_offset > 0) {
                    start_idx += interval - interval_offset;
                }
            }
            start_idx %= XFER_LIST_LEN_ISOC;
        } else {
            // Start index is based on previously filled buffer
            uint32_t prev_buffer_idx = (pipe->multi_buffer_control.wr_idx - 1) & (NUM_BUFFERS - 1);
            dma_buffer_block_t *prev_filled_buffer = pipe->buffers[prev_buffer_idx];
            start_idx = prev_filled_buffer->flags.isoc.next_start_idx;
        }
        _buffer_fill_isoc(buffer_to_fill, transfer, is_in, mps, (int)interval, start_idx);
        break;
    }
    case USB_DWC_XFER_TYPE_BULK: {
        _buffer_fill_bulk(buffer_to_fill, transfer, is_in, mps);
        break;
    }
    case USB_DWC_XFER_TYPE_INTR: {
        _buffer_fill_intr(buffer_to_fill, transfer, is_in, mps);
        break;
    }
    default: {
        abort();
        break;
    }
    }
    // Sync transfer descriptor list to memory
    if (BD_LIST_SYNC(pipe)) {
        CACHE_SYNC_XFER_DESCRIPTOR_LIST_C2M(buffer_to_fill);
    }
    buffer_to_fill->urb = urb;
    urb->hcd_var = URB_HCD_STATE_INFLIGHT;
    // Update multi buffer flags
    pipe->multi_buffer_control.wr_idx++;
    pipe->multi_buffer_control.buffer_num_to_fill--;
    pipe->multi_buffer_control.buffer_num_to_exec++;
}

static void IRAM_ATTR _buffer_exec(pipe_t *pipe)
{
    assert(pipe->multi_buffer_control.rd_idx != pipe->multi_buffer_control.wr_idx || pipe->multi_buffer_control.buffer_num_to_exec > 0);
    dma_buffer_block_t *buffer_to_exec = pipe->buffers[pipe->multi_buffer_control.rd_idx];
    assert(buffer_to_exec->urb != NULL);

    uint32_t start_idx;
    int desc_list_len;
    switch (pipe->ep_char.type) {
    case USB_DWC_XFER_TYPE_CTRL: {
        start_idx = 0;
        desc_list_len = XFER_LIST_LEN_CTRL;
        // Set the channel's direction to OUT and PID to 0 respectively for the the setup stage
        usb_dwc_hal_chan_set_dir(pipe->chan_obj, false);   // Setup stage is always OUT
        usb_dwc_hal_chan_set_pid(pipe->chan_obj, 0);   // Setup stage always has a PID of DATA0
        break;
    }
    case USB_DWC_XFER_TYPE_ISOCHRONOUS: {
        start_idx = buffer_to_exec->flags.isoc.start_idx;
        desc_list_len = XFER_LIST_LEN_ISOC;
        break;
    }
    case USB_DWC_XFER_TYPE_BULK: {
        start_idx = 0;
        desc_list_len = (buffer_to_exec->flags.bulk.zero_len_packet) ? XFER_LIST_LEN_BULK : 1;
        break;
    }
    case USB_DWC_XFER_TYPE_INTR: {
        start_idx = 0;
        desc_list_len = (buffer_to_exec->flags.intr.zero_len_packet) ? buffer_to_exec->flags.intr.num_qtds + 1 : buffer_to_exec->flags.intr.num_qtds;
        break;
    }
    default: {
        start_idx = 0;
        desc_list_len = 0;
        abort();
        break;
    }
    }
    // Update buffer and multi buffer flags
    buffer_to_exec->status_flags.executing = 1;
    pipe->multi_buffer_control.buffer_is_executing = 1;
    _chan_activate(pipe, buffer_to_exec->xfer_desc_list, desc_list_len, start_idx);
}

static void _buffer_exec_cont(pipe_t *pipe)
{
    // This should only ever be called on control transfers
    assert(pipe->ep_char.type == USB_DWC_XFER_TYPE_CTRL);
    dma_buffer_block_t *buffer_inflight = pipe->buffers[pipe->multi_buffer_control.rd_idx];
    bool next_dir_is_in;
    int next_pid;
    assert(buffer_inflight->flags.ctrl.cur_stg != 2);
    if (buffer_inflight->flags.ctrl.cur_stg == 0) { // Just finished control stage
        if (buffer_inflight->flags.ctrl.data_stg_skip) {
            // Skipping data stage. Go straight to status stage
            next_dir_is_in = true;     // With no data stage, status stage must be IN
            next_pid = 1;       // Status stage always has a PID of DATA1
            buffer_inflight->flags.ctrl.cur_stg = 2;    // Skip over the null descriptor representing the skipped data stage
        } else {
            // Go to data stage
            next_dir_is_in = buffer_inflight->flags.ctrl.data_stg_in;
            next_pid = 1;   // Data stage always starts with a PID of DATA1
            buffer_inflight->flags.ctrl.cur_stg = 1;
        }
    } else {        // cur_stg == 1. // Just finished data stage. Go to status stage
        next_dir_is_in = !buffer_inflight->flags.ctrl.data_stg_in;  // Status stage is always the opposite direction of data stage
        next_pid = 1;   // Status stage always has a PID of DATA1
        buffer_inflight->flags.ctrl.cur_stg = 2;
    }
    // Continue the control transfer
    usb_dwc_hal_chan_set_dir(pipe->chan_obj, next_dir_is_in);
    usb_dwc_hal_chan_set_pid(pipe->chan_obj, next_pid);
    _chan_activate(pipe, buffer_inflight->xfer_desc_list, XFER_LIST_LEN_CTRL, buffer_inflight->flags.ctrl.cur_stg);
}

static inline void _buffer_parse_ctrl(dma_buffer_block_t *buffer)
{
    usb_transfer_t *transfer = &buffer->urb->transfer;
    // Update URB's actual number of bytes
    if (buffer->flags.ctrl.data_stg_skip)     {
        // There was no data stage. Just set the actual length to the size of the setup packet
        transfer->actual_num_bytes = sizeof(usb_setup_packet_t);
    } else {
        // Parse the data stage for the remaining length
        int rem_len;
        int desc_status;
        usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, 1, &rem_len, &desc_status);
        assert(desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
        assert(rem_len <= (transfer->num_bytes - sizeof(usb_setup_packet_t)));
        transfer->actual_num_bytes = transfer->num_bytes - rem_len;
    }
    // Update URB status
    transfer->status = USB_TRANSFER_STATUS_COMPLETED;
    // Clear the descriptor list
    memset(buffer->xfer_desc_list, 0, XFER_LIST_LEN_CTRL * sizeof(usb_dwc_ll_dma_qtd_t));
}

static inline void _buffer_parse_bulk(dma_buffer_block_t *buffer)
{
    usb_transfer_t *transfer = &buffer->urb->transfer;
    // Update URB's actual number of bytes
    int rem_len;
    int desc_status;
    usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, 0, &rem_len, &desc_status);
    assert(desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
    assert(rem_len <= transfer->num_bytes);
    transfer->actual_num_bytes = transfer->num_bytes - rem_len;
    // Update URB's status
    transfer->status = USB_TRANSFER_STATUS_COMPLETED;
    // Clear the descriptor list
    memset(buffer->xfer_desc_list, 0, XFER_LIST_LEN_BULK * sizeof(usb_dwc_ll_dma_qtd_t));
}

static inline void _buffer_parse_intr(dma_buffer_block_t *buffer, bool is_in, int mps)
{
    usb_transfer_t *transfer = &buffer->urb->transfer;
    int intr_stop_idx = buffer->status_flags.stop_idx;
    if (is_in) {
        if (intr_stop_idx > 0) { // This is an early stop (short packet)
            assert(intr_stop_idx <= buffer->flags.intr.num_qtds);
            int rem_len;
            int desc_status;
            for (int i = 0; i < intr_stop_idx - 1; i++) {    // Check all packets before the short
                usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, i, &rem_len, &desc_status);
                assert(rem_len == 0 && desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
            }
            // Check the short packet
            usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, intr_stop_idx - 1, &rem_len, &desc_status);
            assert(rem_len > 0 && desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
            // Update actual bytes
            transfer->actual_num_bytes = (mps * (intr_stop_idx - 1)) + (mps - rem_len);
        } else {
            // Check that all but the last packet transmitted MPS
            for (int i = 0; i < buffer->flags.intr.num_qtds - 1; i++) {
                int rem_len;
                int desc_status;
                usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, i, &rem_len, &desc_status);
                assert(rem_len == 0 && desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
            }
            // Check the last packet
            int last_packet_rem_len;
            int last_packet_desc_status;
            usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, buffer->flags.intr.num_qtds - 1, &last_packet_rem_len, &last_packet_desc_status);
            assert(last_packet_desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
            // All packets except last MUST be MPS. So just deduct the remaining length of the last packet to get actual number of bytes
            transfer->actual_num_bytes = transfer->num_bytes - last_packet_rem_len;
        }
    } else {
        // OUT INTR transfers can only complete successfully if all packets have been transmitted. Double check
        for (int i = 0 ; i < buffer->flags.intr.num_qtds; i++) {
            int rem_len;
            int desc_status;
            usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, i, &rem_len, &desc_status);
            assert(rem_len == 0 && desc_status == USB_DWC_HAL_XFER_DESC_STS_SUCCESS);
        }
        transfer->actual_num_bytes = transfer->num_bytes;
    }
    // Update URB's status
    transfer->status = USB_TRANSFER_STATUS_COMPLETED;
    // Clear the descriptor list
    memset(buffer->xfer_desc_list, 0, XFER_LIST_LEN_INTR * sizeof(usb_dwc_ll_dma_qtd_t));
}

static inline void _buffer_parse_isoc(dma_buffer_block_t *buffer, bool is_in)
{
    usb_transfer_t *transfer = &buffer->urb->transfer;
    int desc_idx = buffer->flags.isoc.start_idx;    // Descriptor index tracks which descriptor in the QTD list
    int total_actual_num_bytes = 0;
    for (int pkt_idx = 0; pkt_idx < transfer->num_isoc_packets; pkt_idx++) {
        // Clear the filled descriptor
        int rem_len;
        int desc_status;
        usb_dwc_hal_xfer_desc_parse(buffer->xfer_desc_list, desc_idx, &rem_len, &desc_status);
        usb_dwc_hal_xfer_desc_clear(buffer->xfer_desc_list, desc_idx);
        switch (desc_status) {
        case USB_DWC_HAL_XFER_DESC_STS_SUCCESS:
            transfer->isoc_packet_desc[pkt_idx].status = USB_TRANSFER_STATUS_COMPLETED;
            break;
        case USB_DWC_HAL_XFER_DESC_STS_NOT_EXECUTED:
            transfer->isoc_packet_desc[pkt_idx].status = USB_TRANSFER_STATUS_SKIPPED;
            break;
        case USB_DWC_HAL_XFER_DESC_STS_PKTERR:
            transfer->isoc_packet_desc[pkt_idx].status = USB_TRANSFER_STATUS_ERROR;
            break;
        case USB_DWC_HAL_XFER_DESC_STS_BUFFER_ERR:
            transfer->isoc_packet_desc[pkt_idx].status = USB_TRANSFER_STATUS_ERROR;
            break;
        default:
            assert(false);
            break;
        }

        assert(rem_len <= transfer->isoc_packet_desc[pkt_idx].num_bytes);    // Check for DMA errata
        // Update ISO packet actual length and status
        transfer->isoc_packet_desc[pkt_idx].actual_num_bytes = transfer->isoc_packet_desc[pkt_idx].num_bytes - rem_len;
        total_actual_num_bytes += transfer->isoc_packet_desc[pkt_idx].actual_num_bytes;
        // A descriptor is also allocated for unscheduled frames. We need to skip over them
        desc_idx += buffer->flags.isoc.interval;
        desc_idx %= XFER_LIST_LEN_ISOC;
    }
    // Write back the actual_num_bytes and statue of entire transfer
    assert(total_actual_num_bytes <= transfer->num_bytes);
    transfer->actual_num_bytes = total_actual_num_bytes;
    transfer->status = USB_TRANSFER_STATUS_COMPLETED;
}

static inline void _buffer_parse_error(dma_buffer_block_t *buffer)
{
    // The URB had an error in one of its packet, or a port error), so we the entire URB an error.
    usb_transfer_t *transfer = &buffer->urb->transfer;
    transfer->actual_num_bytes = 0;
    // Update the overall status of URB. Status will depend on the pipe_event
    switch (buffer->status_flags.pipe_event) {
    case HCD_PIPE_EVENT_NONE:
        transfer->status = (buffer->status_flags.was_canceled) ? USB_TRANSFER_STATUS_CANCELED : USB_TRANSFER_STATUS_NO_DEVICE;
        break;
    case HCD_PIPE_EVENT_ERROR_XFER:
        transfer->status = USB_TRANSFER_STATUS_ERROR;
        break;
    case HCD_PIPE_EVENT_ERROR_OVERFLOW:
        transfer->status = USB_TRANSFER_STATUS_OVERFLOW;
        break;
    case HCD_PIPE_EVENT_ERROR_STALL:
        transfer->status = USB_TRANSFER_STATUS_STALL;
        break;
    default:
        // HCD_PIPE_EVENT_URB_DONE and HCD_PIPE_EVENT_ERROR_URB_NOT_AVAIL should not occur here
        abort();
        break;
    }
}

static void _buffer_parse(pipe_t *pipe)
{
    assert(pipe->multi_buffer_control.buffer_num_to_parse > 0);
    dma_buffer_block_t *buffer_to_parse = pipe->buffers[pipe->multi_buffer_control.fr_idx];
    assert(buffer_to_parse->urb != NULL);
    bool is_in = pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK;
    int mps = pipe->ep_char.mps;

    // Sync transfer descriptor list to cache
    if (BD_LIST_SYNC(pipe)) {
        CACHE_SYNC_XFER_DESCRIPTOR_LIST_M2C(buffer_to_parse);
    }

    // Parsing the buffer will update the buffer's corresponding URB
    if (buffer_to_parse->status_flags.pipe_event == HCD_PIPE_EVENT_URB_DONE) {
        // URB was successful
        switch (pipe->ep_char.type) {
        case USB_DWC_XFER_TYPE_CTRL: {
            _buffer_parse_ctrl(buffer_to_parse);
            break;
        }
        case USB_DWC_XFER_TYPE_ISOCHRONOUS: {
            _buffer_parse_isoc(buffer_to_parse, is_in);
            break;
        }
        case USB_DWC_XFER_TYPE_BULK: {
            _buffer_parse_bulk(buffer_to_parse);
            break;
        }
        case USB_DWC_XFER_TYPE_INTR: {
            _buffer_parse_intr(buffer_to_parse, is_in, mps);
            break;
        }
        default: {
            abort();
            break;
        }
        }
    } else {
        // URB failed
        _buffer_parse_error(buffer_to_parse);
    }
    urb_t *urb = buffer_to_parse->urb;
    urb->hcd_var = URB_HCD_STATE_DONE;
    buffer_to_parse->urb = NULL;
    buffer_to_parse->flags.val = 0; // Clear flags
    // Move the URB to the done tailq
    TAILQ_INSERT_TAIL(&pipe->done_urb_tailq, urb, tailq_entry);
    pipe->num_urb_done++;
    // Update multi buffer flags
    pipe->multi_buffer_control.fr_idx++;
    pipe->multi_buffer_control.buffer_num_to_parse--;
    pipe->multi_buffer_control.buffer_num_to_fill++;
}

static bool _buffer_flush_all(pipe_t *pipe, bool canceled)
{
    int cur_num_to_mark_done = pipe->multi_buffer_control.buffer_num_to_exec;
    for (int i = 0; i < cur_num_to_mark_done; i++) {
        // Mark any filled buffers as done
        _buffer_done(pipe, 0, HCD_PIPE_EVENT_NONE, canceled);
    }
    int cur_num_to_parse = pipe->multi_buffer_control.buffer_num_to_parse;
    for (int i = 0; i < cur_num_to_parse; i++) {
        _buffer_parse(pipe);
    }
    // At this point, there should be no more filled buffers. Only URBs in the pending or done tailq
    return (cur_num_to_parse > 0);
}

// ---------------------------------------------- HCD Transfer Descriptors ---------------------------------------------

// ----------------------- Private -------------------------

/**
 * @brief Check if both, the HCD Port and HCD Pipe are in correct state to either submit the URB or to defer it
 *
 * @note this function must be called from critical section
 * @param pipe pipe_object
 * @param submit_urb indicate whether the URB shall be deferred or submitted
 *
 * @return
 *    - true: Port and pipe are in a valid state (either active or suspended/resuming)
 *    - false: HCD Port and Pipe are not in correct state
 */
static inline bool _check_port_pipe_state(pipe_t *pipe, bool *submit_urb)
{
    // Port and pipe are active: URBs can be submitted right away
    const bool urb_active = (pipe->port->state == HCD_PORT_STATE_ENABLED &&     // The pipe's port must be in enabled state
                             pipe->state == HCD_PIPE_STATE_ACTIVE &&            // The pipe must be in active state
                             !pipe->cs_flags.pipe_cmd_processing);              // The pipe cannot currently be processing a pipe command

    // Port and pipe are suspended or resuming: URBs should be deferred
    const bool urb_deferred = ((pipe->port->state == HCD_PORT_STATE_SUSPENDED ||  // The pipe's port must be in suspended
                                pipe->port->state == HCD_PORT_STATE_RESUMING) &&  // or resuming state
                               pipe->state == HCD_PIPE_STATE_HALTED);             // The pipe must be in halted state

    // Logical XOR: exactly one of urb_active or urb_deferred must be true
    if (urb_active != urb_deferred) {
        // URB shall be either submitted right away, or deferred
        *submit_urb = urb_active;
        return true;
    } else {
        // URB can't be neither submitted, nor deferred
        return false;
    }
}

/**
 * @brief Check that a URB's transfer size fits the pipe's maximum transfer size
 *
 * The maximum transfer size depends on the transfer type:
 * - Control/bulk: bounded by the per-transfer byte limit (in Scatter/Gather DMA, the 17-bit non-isochronous qTD
 *   "Total bytes to transfer" field), see hcd_pipe_get_xfer_size_limit(). Otherwise the transfer size would silently
 *   truncate upon the qTD XferSize field. For control transfers only the data stage is bounded, the 8-byte setup
 *   packet is excluded.
 * - Interrupt: one qTD per packet (plus one extra qTD for the optional zero-length packet), bounded by the
 *   interrupt descriptor list length.
 * - Isochronous: one qTD per packet, spaced by the pipe's interval in the isochronous descriptor list
 *   (XFER_LIST_ISOC_MARGIN slots are reserved for scheduling timing margin, see _buffer_fill_isoc()).
 *
 * Periodic transfers must be rejected here (and not only at descriptor list fill time) because the descriptor list
 * is filled synchronously on enqueue, where an overflow could otherwise only assert.
 *
 * @param pipe Pipe the URB is enqueued to
 * @param urb URB to check
 * @return true if the transfer size fits, false otherwise
 */
static bool check_xfer_size(pipe_t *pipe, urb_t *urb)
{
    bool fits = true;
    switch (pipe->ep_char.type) {
    case USB_DWC_XFER_TYPE_CTRL:
        // For control transfers only the data stage is bounded by the limit, so exclude the setup packet.
        if (urb->transfer.num_bytes - (int)sizeof(usb_setup_packet_t) > hcd_pipe_get_xfer_size_limit((hcd_pipe_handle_t)pipe)) {
            fits = false;
        }
        break;
    case USB_DWC_XFER_TYPE_BULK:
        if (urb->transfer.num_bytes > hcd_pipe_get_xfer_size_limit((hcd_pipe_handle_t)pipe)) {
            fits = false;
        }
        break;
    case USB_DWC_XFER_TYPE_INTR: {
        const int mps = pipe->ep_char.mps;
        int num_qtds = (urb->transfer.num_bytes + mps - 1) / mps;   // One qTD per (short) packet
        const bool is_in = pipe->ep_char.bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK;
        if (!is_in && (urb->transfer.flags & USB_TRANSFER_FLAG_ZERO_PACK) && (urb->transfer.num_bytes % mps) == 0) {
            num_qtds++;     // Extra qTD for the terminating zero-length packet
        }
        if (num_qtds > XFER_LIST_LEN_INTR) {
            fits = false;
        }
        break;
    }
    case USB_DWC_XFER_TYPE_ISOCHRONOUS:
        // In case the pipe's interval is too long and there are too many ISOC packets, they might not fit into the
        // transfer descriptor list
        if (urb->transfer.num_isoc_packets * pipe->ep_char.periodic.interval > XFER_LIST_LEN_ISOC - XFER_LIST_ISOC_MARGIN) {
            fits = false;
        }
        break;
    default:
        fits = false;
        break;
    }
    return fits;
}

// ----------------------- Public --------------------------

esp_err_t hcd_urb_enqueue(hcd_pipe_handle_t pipe_hdl, urb_t *urb)
{
    // Check that URB has not already been enqueued
    HCD_CHECK(urb->hcd_ptr == NULL && urb->hcd_var == URB_HCD_STATE_IDLE, ESP_ERR_INVALID_STATE);
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    // Check that the transfer size fits the pipe's maximum transfer size
    HCD_CHECK(check_xfer_size(pipe, urb), ESP_ERR_INVALID_SIZE);

    // Sync user's data from cache to memory. For OUT and CTRL transfers
    CACHE_SYNC_DATA_BUFFER_C2M(pipe, urb);

    HCD_ENTER_CRITICAL();
    const uint32_t crit_t = esp_cpu_get_cycle_count();  // TEST ONLY
    bool submit_urb;
    // Check that pipe and port are in the correct state to receive URBs
    HCD_CHECK_FROM_CRIT(_check_port_pipe_state(pipe, &submit_urb), ESP_ERR_INVALID_STATE);
    // Use the URB's reserved_ptr to store the pipe's
    urb->hcd_ptr = (void *)pipe;
    // Add the URB to the pipe's pending tailq
    urb->hcd_var = URB_HCD_STATE_PENDING;
    TAILQ_INSERT_TAIL(&pipe->pending_urb_tailq, urb, tailq_entry);
    pipe->num_urb_pending++;
    // use the URB's reserved_flags to store the URB's current state

    if (submit_urb) {
        // URB will not be deferred, can be submitted right now
        if (_buffer_can_fill(pipe)) {
            _buffer_fill(pipe);
        }
        if (_buffer_can_exec(pipe)) {
            _buffer_exec(pipe);
        }
    }

    if (!pipe->cs_flags.has_urb) {
        // This is the first URB to be enqueued into the pipe. Move the pipe to the list of active pipes
        // We also mark a pipe to be active, if its URB is deferred
        TAILQ_REMOVE(&pipe->port->pipes_idle_tailq, pipe, tailq_entry);
        TAILQ_INSERT_TAIL(&pipe->port->pipes_active_tailq, pipe, tailq_entry);
        pipe->port->num_pipes_idle--;
        pipe->port->num_pipes_queued++;
        pipe->cs_flags.has_urb = 1;
    }
    {   // TEST ONLY
        const uint32_t d = esp_cpu_get_cycle_count() - crit_t;
        if (d > s_enq_crit_max) s_enq_crit_max = d;
    }
    HCD_EXIT_CRITICAL();
    return ESP_OK;
}

urb_t *hcd_urb_dequeue(hcd_pipe_handle_t pipe_hdl)
{
    pipe_t *pipe = (pipe_t *)pipe_hdl;
    urb_t *urb;

    HCD_ENTER_CRITICAL();
    if (pipe->num_urb_done > 0) {
        urb = TAILQ_FIRST(&pipe->done_urb_tailq);
        TAILQ_REMOVE(&pipe->done_urb_tailq, urb, tailq_entry);
        pipe->num_urb_done--;
        // Check the URB's reserved fields then reset them
        assert(urb->hcd_ptr == (void *)pipe && urb->hcd_var == URB_HCD_STATE_DONE);  // The URB's reserved field should have been set to this pipe
        urb->hcd_ptr = NULL;
        urb->hcd_var = URB_HCD_STATE_IDLE;
        if (pipe->cs_flags.has_urb
                && pipe->num_urb_pending == 0 && pipe->num_urb_done == 0
                && pipe->multi_buffer_control.buffer_num_to_exec == 0 && pipe->multi_buffer_control.buffer_num_to_parse == 0) {
            // This pipe has no more enqueued URBs. Move the pipe to the list of idle pipes
            TAILQ_REMOVE(&pipe->port->pipes_active_tailq, pipe, tailq_entry);
            TAILQ_INSERT_TAIL(&pipe->port->pipes_idle_tailq, pipe, tailq_entry);
            pipe->port->num_pipes_idle++;
            pipe->port->num_pipes_queued--;
            pipe->cs_flags.has_urb = 0;
        }
        // Sync user's data in memory to cache. For IN and CTRL transfers
        CACHE_SYNC_DATA_BUFFER_M2C(pipe, urb);
    } else {
        // No more URBs to dequeue from this pipe
        urb = NULL;
    }
    HCD_EXIT_CRITICAL();
    return urb;
}

esp_err_t hcd_urb_abort(urb_t *urb)
{
    HCD_ENTER_CRITICAL();
    // Check that the URB was enqueued to begin with
    HCD_CHECK_FROM_CRIT(urb->hcd_ptr != NULL && urb->hcd_var != URB_HCD_STATE_IDLE, ESP_ERR_INVALID_STATE);
    if (urb->hcd_var == URB_HCD_STATE_PENDING) {
        // URB has not been executed so it can be aborted
        pipe_t *pipe = (pipe_t *)urb->hcd_ptr;
        // Remove it form the pending queue
        TAILQ_REMOVE(&pipe->pending_urb_tailq, urb, tailq_entry);
        pipe->num_urb_pending--;
        // Add it to the done queue
        TAILQ_INSERT_TAIL(&pipe->done_urb_tailq, urb, tailq_entry);
        pipe->num_urb_done++;
        // Update the URB's current state, status, and actual length
        urb->hcd_var = URB_HCD_STATE_DONE;
        if (urb->transfer.num_isoc_packets == 0) {
            urb->transfer.actual_num_bytes = 0;
            urb->transfer.status = USB_TRANSFER_STATUS_CANCELED;
        } else {
            // If this is an ISOC URB, update the ISO packet descriptors instead
            for (int i = 0; i < urb->transfer.num_isoc_packets; i++) {
                urb->transfer.isoc_packet_desc[i].actual_num_bytes = 0;
                urb->transfer.isoc_packet_desc[i].status = USB_TRANSFER_STATUS_CANCELED;
            }
        }
    }   // Otherwise, the URB is in-flight or already done thus cannot be aborted
    HCD_EXIT_CRITICAL();
    return ESP_OK;
}

// TEST ONLY: one line with the periodic split counters, cheap enough to log during an OTA upload
void hcd_bdma_debug_counters(void)
{
    static int64_t last_us;
    const int64_t now_us = (int64_t)xTaskGetTickCount() * portTICK_PERIOD_MS * 1000;
    const uint32_t mhz = esp_rom_get_cpu_ticks_per_us();
    // Snapshot and reset the timing counters; a race with the interrupt only skews one sample
    const uint32_t isr_n = s_isr_n, isr_max = s_isr_max, sof_n = s_sof_n, sof_max = s_sof_max, gap_max = s_sof_gap_max;
    const uint64_t isr_cyc = s_isr_cyc, sof_cyc = s_sof_cyc;
    s_isr_n = 0; s_isr_max = 0; s_sof_n = 0; s_sof_max = 0; s_sof_gap_max = 0; s_isr_cyc = 0; s_sof_cyc = 0;
    const int64_t wall_us = last_us ? now_us - last_us : 0;
    last_us = now_us;
    const uint32_t load_permille = wall_us > 0 ? (uint32_t)(isr_cyc / mhz * 1000 / (uint64_t)wall_us) : 0;
    ESP_LOGE("HCDCNT", "in_cplt %"PRIu32" other %"PRIu32" nyet_giveup %"PRIu32" | isr n %"PRIu32" max %"PRIu32" us load %"PRIu32".%"PRIu32" %% | sof n %"PRIu32" avg %"PRIu32" max %"PRIu32" us gap max %"PRIu32" us",
             s_dbg_cnt[6], s_dbg_cnt[7], s_dbg_cnt[5], isr_n, isr_max / mhz, load_permille / 10, load_permille % 10,
             sof_n, sof_n ? (uint32_t)(sof_cyc / sof_n / mhz) : 0, sof_max / mhz, gap_max / mhz);
    ESP_LOGE("HCDCNT", "chan n/max us: ctrl %"PRIu32"/%"PRIu32" isoc %"PRIu32"/%"PRIu32" bulk %"PRIu32"/%"PRIu32" intr %"PRIu32"/%"PRIu32" | loop max %"PRIu32" | callback max %"PRIu32,
             s_chan_n[0], s_chan_max[0] / mhz, s_chan_n[1], s_chan_max[1] / mhz, s_chan_n[2], s_chan_max[2] / mhz,
             s_chan_n[3], s_chan_max[3] / mhz, s_chan_loop_max / mhz, s_cb_max / mhz);
    for (int i = 0; i < 4; i++) {
        s_chan_n[i] = 0;
        s_chan_max[i] = 0;
    }
    s_chan_loop_max = 0;
    s_cb_max = 0;
    ESP_LOGE("HCDCNT", "isoc max us: decode %"PRIu32" done %"PRIu32" exec %"PRIu32" parse %"PRIu32" fill %"PRIu32" | completions %"PRIu32,
             s_iso_max[0] / mhz, s_iso_max[1] / mhz, s_iso_max[2] / mhz, s_iso_max[3] / mhz, s_iso_max[4] / mhz, s_iso_cplt);
    ESP_LOGE("HCDCNT", "enqueue critical section max %"PRIu32" us, interrupt on core %d", s_enq_crit_max / mhz, s_isr_core);
    s_enq_crit_max = 0;
    for (int i = 0; i < 5; i++) {
        s_iso_max[i] = 0;
    }
    s_iso_cplt = 0;
}

// TEST ONLY: print the Buffer DMA state of every pipe
void hcd_bdma_debug_dump(void)
{
    port_t *port = s_dbg_port;
    if (port == NULL) {
        return;
    }
    HCD_ENTER_CRITICAL();
    uint32_t wait = port->bdma_wait_mask;
    uint32_t msk = port->hal->dev->gintmsk_reg.val;
    uint32_t fr = bd_frnum(port);
    uint32_t sof_on = (msk & USB_DWC_LL_INTR_CORE_SOF) ? 1 : 0;
    uint32_t ena = port->flags.conn_dev_ena;
    int ntt = port->tt_clears_num;
    HCD_EXIT_CRITICAL();
    ESP_LOGE("HCDDBG", "psplit: ss_xact %"PRIu32" cs_xact %"PRIu32" tgl %"PRIu32" ss_frmovr %"PRIu32" cs_frmovr %"PRIu32" nyet_giveup %"PRIu32" in_cplt %"PRIu32" other %"PRIu32,
             s_dbg_cnt[0], s_dbg_cnt[1], s_dbg_cnt[2], s_dbg_cnt[3], s_dbg_cnt[4], s_dbg_cnt[5], s_dbg_cnt[6], s_dbg_cnt[7]);
    ESP_LOGE("HCDDBG", "nyets before data 0-15: %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32,
             s_dbg_ny[0], s_dbg_ny[1], s_dbg_ny[2], s_dbg_ny[3], s_dbg_ny[4], s_dbg_ny[5], s_dbg_ny[6], s_dbg_ny[7],
             s_dbg_ny[8], s_dbg_ny[9], s_dbg_ny[10], s_dbg_ny[11], s_dbg_ny[12], s_dbg_ny[13], s_dbg_ny[14], s_dbg_ny[15]);
#define H8(a) a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]
#define F8 "%"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32" %"PRIu32
    ESP_LOGE("HCDDBG", "ss uframe all  " F8, H8(s_ss_uf));
    ESP_LOGE("HCDDBG", "ss uframe fail " F8, H8(s_fail_ss));
    ESP_LOGE("HCDDBG", "max gap ok     " F8, H8(s_ok_gap));
    ESP_LOGE("HCDDBG", "max gap fail   " F8, H8(s_fail_gap));
    ESP_LOGE("HCDDBG", "span ok 0-7    " F8 " | 8-15 " F8, H8(s_ok_span), H8((s_ok_span + 8)));
    ESP_LOGE("HCDDBG", "span fail 0-7  " F8 " | 8-15 " F8, H8(s_fail_span), H8((s_fail_span + 8)));
#define L16(a) a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15], a[16]
    for (uint32_t k = 0; k < s_fail_log_n && k < 8; k++) {
        ESP_LOGE("HCDDBG", "fail %"PRIu32" n=%u offs %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u", k, s_fail_log[k][0], L16(s_fail_log[k]));
    }
    for (uint32_t k = 0; k < s_ok_log_n && k < 4; k++) {
        ESP_LOGE("HCDDBG", "ok %"PRIu32" n=%u offs %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u", k, s_ok_log[k][0], L16(s_ok_log[k]));
    }
    ESP_LOGE("HCDDBG", "wait 0x%04"PRIx32" sof %"PRIu32" ena %"PRIu32" frnum %"PRIu32" ttclears %d bdma %d", wait, sof_on, ena, fr, ntt, port->bdma);
    pipe_t *pipe;
    for (int l = 0; l < 2; l++) {
        pipe_t *first = (l == 0) ? TAILQ_FIRST(&port->pipes_active_tailq) : TAILQ_FIRST(&port->pipes_idle_tailq);
        for (pipe = first; pipe != NULL; pipe = TAILQ_NEXT(pipe, tailq_entry)) {
            uint32_t inlist = 0;
            for (int i = 0; i < FRAME_LIST_LEN; i++) {
                if (((uint32_t *)port->frame_list)[i] & (1U << pipe->chan_obj->flags.chan_idx)) {
                    inlist++;
                }
            }
            ESP_LOGE("HCDDBG", "%s ch %d type %d dev %d ep 0x%02X tt %d/%d bd.state %d cs %d ny %d halt %d act %d st %d frl %"PRIu32" hcchar 0x%08"PRIx32,
                     l == 0 ? "A" : "I", pipe->chan_obj->flags.chan_idx, pipe->ep_char.type, pipe->ep_char.dev_addr,
                     pipe->ep_char.bEndpointAddress, pipe->tt_hub_addr, pipe->tt_port_num, pipe->bdma.state,
                     pipe->bdma.csplit, pipe->bdma.nyets, pipe->bdma.halt_req, pipe->chan_obj->flags.active, pipe->state,
                     inlist, pipe->chan_obj->regs->hcchar_reg.val);
        }
    }
}
