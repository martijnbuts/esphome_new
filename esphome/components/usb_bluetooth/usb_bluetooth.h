#pragma once

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3) || \
    defined(USE_ESP32_VARIANT_ESP32S31) || defined(USE_ESP32_VARIANT_ESP32H4)

#include "esphome/components/usb_host/usb_host.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

#include <atomic>
#include <cstdint>
#include <span>
#include <vector>

#ifdef USE_USB_BLUETOOTH_A2DP
#include "a2dp_logic.h"
#endif
#if defined(USE_USB_BLUETOOTH_A2DP) && defined(USE_TEXT_SENSOR)
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_SIGNAL
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_BUTTONS
#include "esphome/components/event/event.h"
#endif
#ifdef USE_USB_BLUETOOTH_BLUEDROID
struct esp_bluedroid_hci_driver_callbacks;
#include "hci_trace.h"
#endif
#ifdef USE_USB_BLUETOOTH_MICROPHONE
#include "usb/usb_types_stack.h"
#endif

extern "C" void hcd_bdma_debug_dump(void);
extern "C" void hcd_bdma_debug_counters(void);  // TEST ONLY

namespace esphome::usb_bluetooth {

#ifdef USE_USB_BLUETOOTH_SPEAKER
class USBBluetoothSpeaker;
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_SELECT
class USBBluetoothSpeakerSelect;
#endif
#ifdef USE_USB_BLUETOOTH_MICROPHONE
/// Receives the voice (SCO) audio of the dongle.
class VoiceSink {
 public:
  /// USB task: 16-bit mono PCM at 8 kHz
  virtual void on_voice(uint8_t *data, size_t length) = 0;
};
#endif

/// A USB Bluetooth dongle (Bluetooth Core Specification, USB transport) as a usb_host client.
///
/// HCI commands are class requests on endpoint 0, events arrive on the interrupt IN endpoint of
/// the controller interface (class E0, subclass 01, protocol 01) and ACL data on its bulk pair.
/// On connect the controller is reset, a Realtek controller still on its ROM gets the configured
/// firmware, and its version, address and name are read and logged.
class USBBluetooth final : public usb_host::USBClient {
 public:
  using usb_host::USBClient::USBClient;

  /// One Realtek patch: the bytes downloaded into a controller with this lmp_subver and ROM version.
  struct RealtekImage {
    const uint8_t *data;
    size_t length;
    uint16_t lmp_subver;
    uint8_t rom_version;
  };

  void setup() override;
  void loop() override;
  void dump_config() override;

  /// Storage for the Realtek patches, sized by code generation.
  void set_realtek_firmware_storage(std::span<RealtekImage> storage) { this->realtek_images_.init(storage); }
  /// A Realtek patch for one ROM version of the chip with this lmp_subver, prepared by realtek.py.
  void add_realtek_firmware(uint16_t lmp_subver, uint8_t rom_version, const uint8_t *data, size_t length) {
    this->realtek_images_.push_back({data, length, lmp_subver, rom_version});
  }

#ifdef USE_USB_BLUETOOTH_BLUEDROID
  /// This dongle is the controller of Bluedroid (esp32_ble)
  void set_bluedroid();
  // Bluedroid's host-only transport (esp_bluedroid_hci.h); its tasks call these
  void hci_send(const uint8_t *h4, uint16_t len);
  bool hci_send_available() const;
  void hci_attach(const ::esp_bluedroid_hci_driver_callbacks *callbacks);
#endif
#ifdef USE_USB_BLUETOOTH_A2DP
  /// Stream to an A2DP sink (speaker); the speaker is set with set_a2dp_speaker() or chosen at run time.
  void enable_a2dp();
  /// The A2DP sink (speaker) to connect to and stream to, as a 48-bit address.
  void set_a2dp_speaker(uint64_t address);
  /// Main loop: connect to this speaker from now on; a connection to another one is closed.
  void set_a2dp_peer(const uint8_t *address);
  /// The speaker to connect to; all zero while none is chosen.
  const uint8_t *a2dp_peer() const { return this->a2dp_peer_; }
  /// Main loop: search 13 s for audio devices. The list of the previous search is cleared.
  void scan_speakers();
  /// Whether a search for speakers is running.
  bool scanning() const { return this->scanning_.load(std::memory_order_acquire); }
  /// Copy the address and name (empty until it is read) of the connected speaker; false while none is connected.
  bool connected_speaker(uint8_t *address, char *name, size_t size);
  /// Copy the devices found by the last search into out, MAX_FOUND_SPEAKERS entries; returns how many.
  uint8_t found_speakers(FoundSpeaker *out);
#ifdef USE_USB_BLUETOOTH_SPEAKER_SELECT
  /// The select that lists the found speakers; told from the main loop when the list changes.
  void set_speaker_select(USBBluetoothSpeakerSelect *select) { this->speaker_select_ = select; }
#endif
  /// The speaker volume, 0..1: sent to the speaker over AVRCP (absolute volume), or applied to the samples.
  void set_volume(float level);
  /// Silence the audio to the speaker.
  void set_mute(bool mute) { this->a2dp_mute_.store(mute, std::memory_order_release); }
  /// Whether the A2DP connection to the speaker is up.
  bool a2dp_connected() const { return this->a2dp_state_.load(std::memory_order_acquire) >= A2DP_CONNECTED; }
#ifdef USE_USB_BLUETOOTH_SPEAKER
  /// The speaker component whose audio is streamed.
  void set_a2dp_source(USBBluetoothSpeaker *source) { this->a2dp_source_ = source; }
#endif
  // Bluedroid's BTC task (AVRCP)
  void avrc_connected_(bool connected);
  void avrc_absolute_volume_(bool supported);
  // A2DP source task: PCM frames for the speaker
  void a2dp_fill_(int16_t *frames, size_t count);
  // Bluedroid's BTC task
  void a2dp_connection_(int state, const uint8_t *address);
  void a2dp_deinit_done_event_() {
    this->a2dp_deinit_done_.store(true, std::memory_order_release);
    this->enable_loop_soon_any_context();
  }
  void a2dp_media_ack_(int cmd, int status);
  void speaker_name_(const uint8_t *address, const char *name);
  void found_speaker_(const uint8_t *address, uint32_t cod, const char *name, int8_t rssi);
  void scan_state_(bool running);
  bool request_next_name_();
  void remote_name_(const uint8_t *address, const char *name);
#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(connected_speaker)
  SUB_TEXT_SENSOR(speaker_status)
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_SIGNAL
  SUB_SENSOR(speaker_signal)
  // Bluedroid's BTC task: the answer to a signal request
  void speaker_signal_(int8_t rssi);
#endif
#ifdef USE_USB_BLUETOOTH_PAUSE_BLE_SCAN
  /// When the BLE scan pauses for Classic Bluetooth.
  void set_ble_scan_pause(BleScanPause pause) { this->ble_scan_pause_ = pause; }
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_BUTTONS
  /// The event entity for the buttons on the speaker.
  void set_speaker_buttons_event(event::Event *event) { this->speaker_buttons_event_ = event; }
  // Bluedroid's BTC task (AVRCP target)
  void speaker_button_(uint8_t key_code);
#endif
  /// Called with the level (0 to 1) when the volume is changed on the speaker itself.
  template<typename F> void add_on_speaker_volume_callback(F &&callback) {
    this->speaker_volume_callback_.add(std::forward<F>(callback));
  }
  // Bluedroid's BTC task (AVRCP volume notification)
  void speaker_volume_(uint8_t volume);
#endif

  /// Whether a controller is connected and answered the start-up commands.
  bool is_ready() const { return this->step_ == ProbeStep::PROBE_STEP_READY; }
#ifdef USE_USB_BLUETOOTH_MICROPHONE
  /// Main loop: whether Classic Bluetooth is set up, so other profiles can start
  bool classic_ready() const { return this->a2dp_up_; }
  /// Main loop: open the voice endpoints for a synchronous (SCO) link and pass its audio to sink
  bool start_voice(uint16_t handle, VoiceSink *sink);
  /// Main loop: close the voice endpoints
  void stop_voice();
  /// Send the received voice back to the headset instead of silence
  void set_voice_loopback(bool loopback) { this->voice_loopback_.store(loopback, std::memory_order_relaxed); }
#endif
  /// The controller's public address, most significant byte first; all zero until it is ready.
  const uint8_t *address() const { return this->address_; }

 protected:
  enum class ProbeStep : uint8_t {
    PROBE_STEP_IDLE,
    PROBE_STEP_RESET,
    PROBE_STEP_READ_VERSION,
    PROBE_STEP_RTL_READ_ROM_VERSION,
    PROBE_STEP_RTL_DOWNLOAD,
    PROBE_STEP_READ_VERSION_PATCHED,
    PROBE_STEP_READ_ADDRESS,
    PROBE_STEP_READ_NAME,
    PROBE_STEP_READY,
    PROBE_STEP_FAILED,
  };

  // An event is code, parameter length and up to 255 parameter bytes.
  static constexpr size_t EVENT_MAX = 2 + 255;
  // An ACL packet is handle, length and up to 1021 bytes (the largest BR/EDR packet, 3-DH5)
  static constexpr size_t ACL_MAX = 4 + 1021;

  void on_connected() override;
  void on_disconnected() override;
  bool reports_connection_itself() const override { return true; }

  enum class FindResult : uint8_t { FIND_RESULT_FOUND, FIND_RESULT_NONE, FIND_RESULT_ERROR };
  FindResult find_interface_();
  void decline_();
  // Main loop: open the next device that is plugged in and not yet looked at, after one was closed
  // without being claimed.
  void try_next_device_();
  // USB task (main loop for the first read). False when no transfer slot was free.
  bool read_event_(uint32_t generation);
#ifdef USE_USB_BLUETOOTH_BLUEDROID
  bool read_acl_(uint32_t generation);
  // USB task: a packet for Bluedroid, its H4 type in byte 0
  void to_host_(uint8_t *h4, size_t len);
  // USB task: a command or ACL transfer to the dongle finished
  void send_done_();
  // Bluedroid's HCI task: answer a command while there is no dongle
  void answer_without_controller_(uint16_t opcode);
  void answer_disconnect_(uint16_t handle);
  void track_link_(const uint8_t *event, size_t len);
  void close_links_();
#endif
  // Main loop.
  void send_command_(uint16_t opcode, const uint8_t *params, size_t len);
  void submit_command_();
  void handle_command_complete_(const uint8_t *ret, size_t len);
  void next_fragment_();
  void finish_probe_(bool ok);
#ifdef USE_USB_BLUETOOTH_MICROPHONE
  static constexpr size_t VOICE_TRANSFERS = 3;  // per direction
  static constexpr size_t VOICE_FRAMES = 9;     // USB frames (1 ms) per transfer
  static constexpr size_t VOICE_PACKET = 48;    // 3 ms of 16-bit mono PCM at 8 kHz
  static constexpr size_t VOICE_FIFO = 16 * VOICE_PACKET;
  static void voice_in_done(usb_transfer_t *transfer);
  static void voice_out_done(usb_transfer_t *transfer);
  void voice_parse_(const uint8_t *data, size_t length);
  void voice_fill_(usb_transfer_t *transfer);
  usb_transfer_t *voice_in_[VOICE_TRANSFERS]{};
  usb_transfer_t *voice_out_[VOICE_TRANSFERS]{};
  VoiceSink *voice_sink_{nullptr};
  std::atomic<bool> voice_active_{false};
  std::atomic<uint8_t> voice_in_flight_{0};
  std::atomic<bool> voice_loopback_{false};
  std::atomic<uint32_t> voice_packets_{0};
  std::atomic<uint32_t> voice_errors_{0};
  uint16_t voice_handle_{0};
  uint16_t voice_mps_{0};
  uint8_t voice_in_ep_{0};
  uint8_t voice_out_ep_{0};
  bool voice_claimed_{false};
  // USB task: one HCI SCO packet being put together, and one being sent
  uint8_t voice_rx_[3 + 255]{};
  size_t voice_rx_len_{0};
  uint8_t voice_tx_[3 + VOICE_PACKET]{};
  size_t voice_tx_pos_{sizeof(voice_tx_)};
  uint8_t voice_fifo_[VOICE_FIFO]{};
  size_t voice_fifo_head_{0};
  size_t voice_fifo_len_{0};
#endif

  StaticFixedVector<RealtekImage> realtek_images_;
  // The HCI command being sent, reserved in setup() so sending allocates nothing
  std::vector<uint8_t> command_{};
  // Device addresses (0..127) already looked at and not to be opened again while they stay plugged in
  uint32_t declined_[4]{};
  const RealtekImage *download_{nullptr};

  // Bumped on connect and disconnect, so completions of an earlier device are dropped.
  std::atomic<uint32_t> generation_{0};
  // The USB task stores the Command Complete of the pending command here and sets the flag;
  // the main loop handles it and clears the flag.
  std::atomic<bool> complete_ready_{false};
  // Set by the USB task when the event or ACL read stopped and could not be queued again.
  std::atomic<bool> events_stopped_{false};
  // Set while the control transfer of a probe command is in flight; cleared by its completion on the USB task
  std::atomic<bool> command_busy_{false};
  // A probe command waits in command_ for the previous one's control transfer to complete (main loop only)
  bool command_queued_{false};
  uint8_t complete_[EVENT_MAX]{};
  size_t complete_len_{0};
  // Event reassembly, USB task only. Byte 0 is kept free for the H4 packet type.
  uint8_t event_h4_[1 + EVENT_MAX]{};
  uint8_t *const event_{event_h4_ + 1};
  size_t event_len_{0};
#ifdef USE_USB_BLUETOOTH_BLUEDROID
  // ACL reassembly, USB task only; byte 0 holds the H4 packet type
  uint8_t acl_h4_[1 + ACL_MAX]{};
  size_t acl_len_{0};
  const ::esp_bluedroid_hci_driver_callbacks *host_{nullptr};
  // The command Bluedroid is sending, reserved once so a command allocates nothing
  std::vector<uint8_t> hci_command_{};
  // Bluedroid owns the HCI traffic: events go to it rather than to the probe
  std::atomic<bool> host_attached_{false};
  // A send was refused for want of transfer slots; Bluedroid is told once one is free
  mutable std::atomic<bool> send_blocked_{false};
  // Bluedroid was running on this dongle when it went away: bring esp32_ble back once it is ready again
  bool restart_host_{false};
  // A new dongle waits with its probe until Bluedroid of the last one is down
  bool probe_waiting_{false};
  // Open Classic and LE link handles, NO_LINK when free
  static constexpr uint16_t NO_LINK = 0xFFFF;
  uint16_t links_[8]{NO_LINK, NO_LINK, NO_LINK, NO_LINK, NO_LINK, NO_LINK, NO_LINK, NO_LINK};
#endif
#ifdef USE_USB_BLUETOOTH_A2DP
  // Main loop, every second: set up Classic Bluetooth when esp32_ble becomes active, then keep the speaker connected
  void a2dp_poll_();
  void a2dp_poll_step_();
  bool a2dp_setup_();
  void take_host_down_();
  void count_a2dp_failure_();
#ifdef USE_USB_BLUETOOTH_PAUSE_BLE_SCAN
  void pause_ble_scan_(bool pause);
  BleScanPause ble_scan_pause_{BleScanPause::BLE_SCAN_PAUSE_CONNECTING};
  bool ble_scan_paused_{false};
#endif
#ifdef USE_TEXT_SENSOR
  // The SpeakerStatus last published; none yet at boot
  uint8_t speaker_status_{0xFF};
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_SIGNAL
  void update_speaker_signal_(bool connected);
  static constexpr int16_t SIGNAL_NONE = INT16_MIN;
  // The last signal the controller reported, SIGNAL_NONE once handed on
  std::atomic<int16_t> reported_signal_{SIGNAL_NONE};
  uint8_t signal_polls_{0};
#endif
  // Failed connection attempts in a row, written by Bluedroid's BTC task and the main loop
  std::atomic<uint8_t> a2dp_failures_{0};
  // Classic Bluetooth set up for the current run of Bluedroid; cleared when Bluetooth stops
  bool a2dp_up_{false};
  uint8_t a2dp_stale_wait_{0};     // polls spent waiting for a stale A2DP session to deinitialise
  bool host_down_pending_{false};  // Bluedroid waits to be taken down until A2DP has deinitialised
  std::atomic<bool> a2dp_deinit_done_{false};
#ifdef USE_USB_BLUETOOTH_SPEAKER_BUTTONS
  bool avrc_filter_pending_{false};
#endif
  std::atomic<A2dpState> a2dp_state_{A2DP_IDLE};
  uint8_t a2dp_peer_[6]{};
  uint32_t a2dp_last_try_{0};
  // When audio was last wanted, so the stream is suspended a while after it stops
  uint32_t a2dp_last_wanted_{0};
  // The volume asked for, and the gain on the samples for a speaker without absolute volume
  float volume_{1.0f};
  float a2dp_gain_{1.0f};
  std::atomic<bool> avrc_abs_volume_{false};
  std::atomic<bool> a2dp_mute_{false};
#ifdef USE_TEXT_SENSOR
  void publish_connected_speaker_();
#endif
  // The connected speaker, written by Bluedroid's BTC task and handed on from the main loop
  Mutex speaker_lock_;
  char speaker_name_buf_[64]{};
  uint8_t speaker_address_[6]{};
  // Starts set, so the sensor gets a state at boot
  std::atomic<bool> speaker_changed_{true};
#ifdef USE_USB_BLUETOOTH_SPEAKER
  USBBluetoothSpeaker *a2dp_source_{nullptr};
#endif
#ifdef USE_USB_BLUETOOTH_SPEAKER_SELECT
  USBBluetoothSpeakerSelect *speaker_select_{nullptr};
#endif
  // Devices found by the last search, written by Bluedroid's BTC task and read from the main loop
  Mutex found_lock_;
  FoundSpeaker found_[MAX_FOUND_SPEAKERS]{};
  uint8_t found_count_{0};
  std::atomic<bool> found_changed_{false};
  std::atomic<bool> scanning_{false};
  // Main loop: hand on what the speaker reported from Bluedroid's BTC task
  bool process_speaker_reports_();
  LazyCallbackManager<void(float)> speaker_volume_callback_;
  // The last volume the speaker reported, 0..127; -1 when handed on
  std::atomic<int16_t> reported_volume_{-1};
#ifdef USE_USB_BLUETOOTH_SPEAKER_BUTTONS
  event::Event *speaker_buttons_event_{nullptr};
  // One bit per SpeakerButton pressed since the main loop last looked
  std::atomic<uint8_t> buttons_pressed_{0};
#endif
  // Name request after a search; only used on Bluedroid's BTC task
  uint8_t name_pending_address_[6]{};
  bool name_pending_{false};
#endif

  uint32_t fragment_{0};
  uint32_t fragment_count_{0};
  std::atomic<uint16_t> pending_opcode_{0};
  uint16_t evt_mps_{0};
  uint16_t acl_in_mps_{0};
  uint16_t acl_out_mps_{0};
  uint16_t manufacturer_{0};
  uint16_t lmp_subver_{0};
  // The lmp_subver reported before the firmware download, to check that the download took
  uint16_t rom_lmp_subver_{0};
  uint16_t hci_revision_{0};
  uint8_t address_[6]{};
  uint8_t hci_version_{0};
  uint8_t intf_{0xFF};
  uint8_t evt_ep_{0};
  uint8_t acl_in_ep_{0};
  uint8_t acl_out_ep_{0};
  ProbeStep step_{ProbeStep::PROBE_STEP_IDLE};
};

#ifdef USE_USB_BLUETOOTH_BLUEDROID
/// For esp32_ble: hand Bluedroid the dongle's transport; false when there is no dongle to hand over.
bool attach_bluedroid();
/// For esp32_ble: take the transport back once Bluedroid is down.
void detach_bluedroid();
/// For esp32_ble: whether the dongle is plugged in and set up, so Bluedroid can start on it.
bool bluedroid_controller_ready();
#endif

}  // namespace esphome::usb_bluetooth

#endif
