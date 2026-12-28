// Should not be needed, but it's required to pass CI clang-tidy checks
#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3) || \
    defined(USE_ESP32_VARIANT_ESP32S31) || defined(USE_ESP32_VARIANT_ESP32H4)
#include "usb_host.h"
#include <cinttypes>
#include "esphome/core/log.h"
#ifdef USE_USB_HOST_FULL_SPEED_ONLY
#include "hal/usb_dwc_ll.h"
#include "soc/usb_utmi_struct.h"

// espressif/usb's usb_host_config_t.fsls_only needs USB DWC HAL support that ESP-IDF 6.1.1 lacks (it arrives in
// 6.1.2; switch to it then). HCFG.FSLSSupp only sticks once the core is in host mode, and every core reset (install,
// port recovery) clears it, so it is set as the HCD powers the port on (-Wl,--wrap), before any port reset.
// NOLINTBEGIN(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp,readability-identifier-naming)
extern "C" {
// hcd.h is private to the USB host component: the handle is a pointer, HCD_PORT_CMD_POWER_ON the first command
static constexpr int HCD_PORT_CMD_POWER_ON = 0;
esp_err_t __real_hcd_port_command(void *port_hdl, int command);

esp_err_t __wrap_hcd_port_command(void *port_hdl, int command) {
  // Root port 0 is the high-speed USB-DWC, also with dual_port; its power on also runs for port 1
  if (command == HCD_PORT_CMD_POWER_ON)
    usb_dwc_ll_hcfg_set_fsls_supp_only(USB_DWC_LL_GET_HW(0));
  return __real_hcd_port_command(port_hdl, command);
}
}  // extern "C"
// NOLINTEND(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp,readability-identifier-naming)
#endif
#ifdef USE_USB_HOST_JTAG_PORT
#include "hal/usb_wrap_ll.h"
#include "driver/gpio.h"
#endif
#ifdef USE_USB_HOST_DUAL_PORT
#include "soc/usb_dwc_struct.h"
#endif

#include "esp_intr_alloc.h"

namespace esphome::usb_host {

void USBHost::setup() {
  usb_host_config_t config{};
  // TEST ONLY: split transactions are timed by the interrupt handler; run it above the level-1 interrupts
  config.intr_flags = ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM;  // TEST: keeps running while flash is written
#ifdef USE_USB_HOST_FIFO_CONFIG
  // Sized in Python from component requests
  config.fifo_settings_custom.rx_fifo_lines = USB_HOST_FIFO_RX_LINES;
  config.fifo_settings_custom.nptx_fifo_lines = USB_HOST_FIFO_NPTX_LINES;
  config.fifo_settings_custom.ptx_fifo_lines = USB_HOST_FIFO_PTX_LINES;
#endif
#ifdef USE_USB_HOST_JTAG_PORT
  // Swap the two full-speed PHYs: the full-speed controller takes GPIO24/25, and the USB JTAG unit moves to GPIO26/27
  usb_wrap_ll_phy_select(&USB_WRAP, 0);
  config.peripheral_map = BIT1;
#endif
#ifdef USE_USB_HOST_DUAL_PORT
  // Both controllers: root port 0 is the high-speed one, root port 1 the full-speed one
  config.peripheral_map = BIT0 | BIT1;
#endif

  if (usb_host_install(&config) != ESP_OK) {
#ifdef USE_USB_HOST_JTAG_PORT
    // Give the connector back to the USB JTAG unit, so the error can be logged and the board flashed through it
    usb_wrap_ll_phy_select(&USB_WRAP, 1);
#endif
    this->status_set_error(LOG_STR("usb_host_install failed"));
    this->mark_failed();
    return;
  }
#ifdef USE_USB_HOST_FULL_SPEED_ONLY
  // Lets the high-speed PHY send the preamble that a full-speed hub needs to pass a packet on to a low-speed device.
  // ESP-IDF leaves it off, so such a device fails its first transfer (espressif/esp-usb#689).
  USB_UTMI.fc_06.pre_hphy_lsie = 1;
#endif
#ifdef USE_USB_HOST_JTAG_PORT
  // ESP-IDF raises the pad drive only on GPIO26/27, the full-speed PHY's own pads; after the swap the controller
  // drives GPIO24/25 (approach from p1ngb4ck/esphome-usb-host ee4828b)
  gpio_set_drive_capability(GPIO_NUM_24, GPIO_DRIVE_CAP_3);
  gpio_set_drive_capability(GPIO_NUM_25, GPIO_DRIVE_CAP_3);
#endif
#ifdef USE_USB_HOST_LIB_TASK
  xTaskCreate(USBHost::lib_task_fn, "usb_lib", USB_TASK_STACK_SIZE, this, USB_TASK_PRIORITY, &this->lib_task_handle_);
  if (this->lib_task_handle_ == nullptr) {
    this->mark_failed(LOG_STR("USB library task not created"));
    return;
  }
  this->disable_loop();
#endif
}

#ifdef USE_USB_HOST_JTAG_PORT
void USBHost::on_powerdown() {
  // The PHY selection outlasts a restart and a system reset, so the next firmware would start with swapped pins
  usb_wrap_ll_phy_select(&USB_WRAP, 1);
}
#endif

#ifdef USE_USB_HOST_LIB_TASK
// The library's processing (URB completions, hubs, enumeration) runs in usb_host_lib_handle_events(). With a
// caller that blocks the main loop until a USB device answers (Bluedroid starting on a USB dongle), it cannot
// wait for the main loop, so it gets a task of its own, as in the ESP-IDF USB host examples.
void USBHost::lib_task_fn(void *arg) {
  auto *host = static_cast<USBHost *>(arg);
  while (true) {
    uint32_t event_flags;
    usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
  }
}
#endif

#if defined(USE_USB_HOST_FULL_SPEED_ONLY) || defined(USE_USB_HOST_DUAL_PORT)
void USBHost::dump_config() {
  ESP_LOGCONFIG(TAG, "USB Host:");
#ifdef USE_USB_HOST_FULL_SPEED_ONLY
  ESP_LOGCONFIG(TAG, "  Full speed only: YES");
#endif
#ifdef USE_USB_HOST_DUAL_PORT
  // TEST ONLY: hardware configuration of both controllers as the registers report it, and the FIFO split in use
  usb_dwc_dev_t *const hws[2] = {&USB_DWC_HS, &USB_DWC_FS};
  for (int i = 0; i < 2; i++) {
    usb_dwc_dev_t *hw = hws[i];
    ESP_LOGCONFIG(
        TAG,
        "  Port %d: snpsid 0x%08" PRIX32 " hwcfg1-4 0x%08" PRIX32 " 0x%08" PRIX32 " 0x%08" PRIX32 " 0x%08" PRIX32 "\n"
        "    channels %u, hs phy %u, fs phy %u, arch %u, dfifo %u words, nptxq %u, ptxq %u\n"
        "    rx %u, nptx %u at %u, ptx %u at %u, dma %u",
        i, hw->gsnpsid_reg.val, hw->ghwcfg1_reg.val, hw->ghwcfg2_reg.val, hw->ghwcfg3_reg.val, hw->ghwcfg4_reg.val,
        (unsigned) hw->ghwcfg2_reg.numhstchnl + 1, (unsigned) hw->ghwcfg2_reg.hsphytype,
        (unsigned) hw->ghwcfg2_reg.fsphytype, (unsigned) hw->ghwcfg2_reg.otgarch, (unsigned) hw->ghwcfg3_reg.dfifodepth,
        (unsigned) hw->ghwcfg2_reg.nptxqdepth, (unsigned) hw->ghwcfg2_reg.ptxqdepth, (unsigned) hw->grxfsiz_reg.rxfdep,
        (unsigned) hw->gnptxfsiz_reg.nptxfdep, (unsigned) hw->gnptxfsiz_reg.nptxfstaddr,
        (unsigned) hw->hptxfsiz_reg.ptxfsize, (unsigned) hw->hptxfsiz_reg.ptxfstaddr, (unsigned) hw->gahbcfg_reg.dmaen);
  }
#endif
}
#endif

void USBHost::loop() {
  int err;
  uint32_t event_flags;
  err = usb_host_lib_handle_events(0, &event_flags);
  if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
    ESP_LOGD(TAG, "lib_handle_events failed failed: %s", esp_err_to_name(err));
  }
  if (event_flags != 0) {
    ESP_LOGD(TAG, "Event flags %" PRIu32 "X", event_flags);
  }
}

}  // namespace esphome::usb_host

#endif  // USE_ESP32_VARIANT_ESP32P4 || USE_ESP32_VARIANT_ESP32S2 || USE_ESP32_VARIANT_ESP32S3 ||
        // USE_ESP32_VARIANT_ESP32S31 || USE_ESP32_VARIANT_ESP32H4
