/*
 * SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>
#include "sdkconfig.h"
#include "esp_err.h"
#include "hcd.h"
#include "usbh.h"
#include "usb/usb_types_stack.h"
#include "usb/usb_types_ch9.h"
#include "usb/usb_types_ch11.h"
#include "ext_port.h"

#ifdef __cplusplus
extern "C" {
#endif

// ----------------------------- Handles ---------------------------------------

typedef struct ext_hub_s *ext_hub_handle_t;

// ---------------------------- Callbacks --------------------------------------

/**
 * @brief Callback used to indicate that the External Hub Driver requires process callback
 * For Hub Driver only
 */
typedef bool (*ext_hub_cb_t)(bool in_isr, void *user_arg);

/**
 * @brief External Hub Driver configuration
 */
typedef struct {
    ext_hub_cb_t proc_req_cb;                       /**< External Hub process callback */
    void *proc_req_cb_arg;                          /**< External Hub process callback argument */
    const ext_port_driver_api_t *port_driver;       /**< External Port Driver */
} ext_hub_config_t;

// ------------------------------ Driver ---------------------------------------

/**
 * @brief Install External Hub Driver
 *
 * Entry:
 * - should be called within Hub Driver
 *
 * @param[in] config External Hub driver configuration
 *
 * @return
 *    - ESP_OK: External Hub driver successfully installed
 *    - ESP_ERR_NO_MEM: Insufficient memory
 *    - ESP_ERR_INVALID_STATE: External Hub driver already installed
 */
esp_err_t ext_hub_install(const ext_hub_config_t *config);

/**
 * @brief Uninstall External Hub Driver
 *
 * Entry:
 * - should be called within Hub Driver
 *
 * @return
 *    - ESP_OK: External Hub driver successfully uninstalled
 *    - ESP_ERR_INVALID_STATE: External Hub driver is not installed, or the driver has unhandled devices
 */
esp_err_t ext_hub_uninstall(void);

/**
 * @brief External Hub Driver get client pointer
 *
 * Entry:
 * - should be called within Hub Driver
 *
 * @return
 *    - Unique pointer to identify the External Hub as a USB Host client
 */
void *ext_hub_get_client(void);

// -------------------------- External Hub API ---------------------------------

/**
 * @brief Get the External Hub device USB speed
 *
 * @note Device should be in list of devices
 *
 * @param[in]  ext_hub_hdl   External Hub device handle
 * @param[out] speed         USB speed
 * @return
 *    - ESP_ERR_NOT_ALLOWED if the External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG if the handle or speed is NULL
 *    - ESP_ERR_NOT_FOUND if the device is not found
 *    - ESP_OK if the speed was obtained
 */
esp_err_t ext_hub_get_speed(ext_hub_handle_t ext_hub_hdl, usb_speed_t *speed);

/**
 * @brief Get the root port handle of an External Hub device
 *
 * @param[in] ext_hub_hdl External Hub device handle
 *
 * @return Root port handle on success, NULL on error
 */
hcd_port_handle_t ext_hub_get_root_port(ext_hub_handle_t ext_hub_hdl);

/**
 * @brief Send a Clear_TT_Buffer request to a high-speed hub's transaction translator
 *
 * Clears the translator's buffer that a failed bulk or control split transaction may have left busy (USB 2.0,
 * 11.24.2.3). The request is sent on the hub's control pipe on its own transfer, after any sent before it; a control
 * endpoint's buffer is cleared for both directions.
 *
 * @note Called from the USB Host Library's task, like the rest of the External Hub Driver's processing
 *
 * @param[in] hub_addr Address of the hub
 * @param[in] value wValue: the endpoint's number (bits 3..0), device address (10..4), type (12..11) and direction (15)
 *
 * @return
 *    - ESP_ERR_NOT_FOUND if no configured hub has that address
 *    - ESP_ERR_NO_MEM if the transfer could not be allocated
 *    - ESP_OK if the request was queued
 */
esp_err_t ext_hub_clear_tt_buffer(uint8_t hub_addr, uint16_t value);

/**
 * @brief Get the transaction translator that serves a device on one of an External Hub's ports
 *
 * A full- or low-speed device on a high-speed hub is reached through that hub's transaction translator. A device on
 * a full-speed hub that is itself behind a high-speed hub shares the translator that serves the full-speed hub.
 *
 * @param[in] ext_hub_hdl External Hub device handle
 * @param[in] port_num Port number (1-based)
 * @param[in] port_speed Speed of the device on that port
 * @param[out] tt_hub_addr Address of the high-speed hub whose transaction translator serves the device, 0 if none
 * @param[out] tt_port_num That hub's port, 0 if none
 *
 * @return
 *    - ESP_ERR_INVALID_ARG if a pointer is NULL
 *    - ESP_ERR_NOT_FOUND if the hub is not found
 *    - ESP_OK if the translator was obtained
 */
esp_err_t ext_hub_get_port_tt(ext_hub_handle_t ext_hub_hdl, uint8_t port_num, usb_speed_t port_speed, uint8_t *tt_hub_addr, uint8_t *tt_port_num);

/**
 * @brief Add new device
 *
 * After attaching new device:
 *  - configure it's parameters (requesting hub descriptor)
 *
 * @param[in] dev_addr      Device bus address
 *
 * @return
 *    - ESP_OK: New device added successfully
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 */
esp_err_t ext_hub_new_dev(uint8_t dev_addr);

/**
 * @brief Device gone
 *
 * After device were detached:
 *  - prepare the device to be freed
 *
 * @param[in] dev_addr       Device bus address
 *
 * @return
 *    - ESP_OK: Device freed successfully
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_NOT_FOUND: Device address not found
 */
esp_err_t ext_hub_dev_gone(uint8_t dev_addr);

/**
 * @brief Marks all devices to be freed
 *
 * Entry:
 * - should be called within Hub Driver when USB Host library need to be uninstalled
 *
 */
void ext_hub_mark_all_free(void);

/**
 * @brief The External Hub or Ports statuses change completed
 *
 * Enables Interrupt IN endpoint to get information about Hub or Ports statuses change
 *
 * @param[in] ext_hub_hdl     External Hub device handle
 *
 * @return
 *    - ESP_OK: External Hub or Ports statuses change completed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_INVALID_STATE: External hub must be in configured state
 */
esp_err_t ext_hub_status_handle_complete(ext_hub_handle_t ext_hub_hdl);

/**
 * @brief External Hub driver's process function
 *
 * External Hub driver process function that must be called repeatedly to process the driver's actions and events.
 * If blocking, the caller can block on the notification callback of source USB_PROC_REQ_SOURCE_HUB
 * to run this function.
 *
 * @return
 *    - ESP_OK: All events handled
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 */
esp_err_t ext_hub_process(void);

// -------------------- External Hub - Port related ----------------------------

/**
 * @brief Indicate to the External Hub driver that a device's port can be recycled
 *
 * The device connected to the port has been freed. The Hub driver can now
 * recycle the port.
 *
 * @param[in] ext_hub_hdl   External Hub handle
 * @param[in] port_num      Port number
 *
 * @return
 *    - ESP_OK: The port can be recycled
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_INVALID_SIZE: External Hub port number out of the hub's range
 *    - ESP_ERR_NOT_SUPPORTED: External Port Driver has not been installed
 *    - ESP_ERR_INVALID_STATE: External Hub wasn't configured or suspended
 */
esp_err_t ext_hub_port_recycle(ext_hub_handle_t ext_hub_hdl, uint8_t port_num);

/**
 * @brief Indicate to the External Hub driver that a device's port need a reset
 *
 * @param[in] ext_hub_hdl   External Hub handle
 * @param[in] port_num      Port number
 *
 * @return
 *    - ESP_OK: The port can be reset
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_INVALID_SIZE: External Hub port number out of the hub's range
 *    - ESP_ERR_NOT_SUPPORTED: External Port Driver has not been installed
 */
esp_err_t ext_hub_port_reset(ext_hub_handle_t ext_hub_hdl, uint8_t port_num);

/**
 * @brief Indicate to the External Hub driver that a device's port has a device and device has been enumerated
 *
 * @param[in] ext_hub_hdl   External Hub handle
 * @param[in] port_num      Port number
 *
 * @return
 *    - ESP_OK: Device on the External hub's port has been enumerated
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_INVALID_SIZE: External Hub port number out of the hub's range
 *    - ESP_ERR_NOT_SUPPORTED: External Port Driver has not been installed
 */
esp_err_t ext_hub_port_active(ext_hub_handle_t ext_hub_hdl, uint8_t port_num);

/**
 * @brief Indicate to the External Hub driver that a device's port should be disabled
 *
 * @param[in] ext_hub_hdl   External Hub handle
 * @param[in] port_num      Port number
 *
 * @return
 *    - ESP_OK: Device on the External hub's port can be disabled
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_INVALID_SIZE: External Hub port number out of the hub's range
 *    - ESP_ERR_NOT_SUPPORTED: External Port Driver has not been installed
 *    - ESP_ERR_INVALID_STATE: External Hub wasn't configured or suspended
 */
esp_err_t ext_hub_port_disable(ext_hub_handle_t ext_hub_hdl, uint8_t port_num);

/**
 * @brief Returns device speed of the device, attached to the port
 *
 * @param[in] ext_hub_hdl   External Hub handle
 * @param[in] port_num      Port number
 * @param[out] speed        Devices' speed
 *
 * @return
 *    - ESP_OK: The device's speed obtained successfully
 *    - ESP_ERR_NOT_ALLOWED: External Hub driver is not installed
 *    - ESP_ERR_INVALID_ARG: Invalid argument
 *    - ESP_ERR_INVALID_SIZE: External Hub port number out of the hub's range
 *    - ESP_ERR_NOT_SUPPORTED: External Port Driver has not been installed
 *    - ESP_ERR_INVALID_STATE: External Hub wasn't configured or suspended
 */
esp_err_t ext_hub_port_get_speed(ext_hub_handle_t ext_hub_hdl, uint8_t port_num, usb_speed_t *speed);

// --------------------------- USB Chapter 11 ----------------------------------

/**
 * @brief USB Hub Request
 *
 * @note This function designed to be called from the External Port driver
 *
 * @param[in] port_hdl      External Port handle
 * @param[in] data          Request data
 * @param[in] user_arg      User argument
 *
 * @return
 *    - ESP_ERR_NOT_ALLOWED if External Hub Driver is not installed
 *    - ESP_ERR_INVALID_ARG if invalid argument
 *    - ESP_ERR_INVALID_SIZE if port number is out of the hub's range
 *    - ESP_ERR_INVALID_STATE if the hub device wasn't configured
 *    - ESP_ERR_NOT_SUPPORTED if the request is not supported
 *    - ESP_OK if control transfer was successfully submitted
 */
esp_err_t ext_hub_request(ext_port_hdl_t port_hdl, ext_port_parent_request_data_t *data, void *user_arg);

#ifdef __cplusplus
}
#endif
