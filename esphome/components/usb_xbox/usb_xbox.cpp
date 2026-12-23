#include "usb_xbox.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3) || \
    defined(USE_ESP32_VARIANT_ESP32S31) || defined(USE_ESP32_VARIANT_ESP32H4)

#include <algorithm>
#include <cstring>
#include <vector>

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "usb/usb_helpers.h"

namespace esphome::usb_xbox {

ESPHOME_LOG_TAG(TAG, "usb_xbox");

static constexpr UBaseType_t REPORT_QUEUE_SIZE = 16;
static constexpr uint32_t RESTART_READ_ID = 0;
static constexpr uint32_t FIRST_RESTART_READ_MS = 10;
static constexpr uint32_t RESTART_READ_MS = 500;

// Interface class, subclass and protocol of the controls
static constexpr uint8_t CLASS_VENDOR = 0xFF;
static constexpr uint8_t SUBCLASS_XBOX_360 = 0x5D;
static constexpr uint8_t PROTOCOL_XBOX_360 = 0x01;
static constexpr uint8_t SUBCLASS_XBOX_ONE = 0x47;
static constexpr uint8_t PROTOCOL_XBOX_ONE = 0xD0;

// GIP, the protocol of the Xbox One and later
static constexpr uint8_t GIP_ACKNOWLEDGE = 0x01;
static constexpr uint8_t GIP_POWER = 0x05;
static constexpr uint8_t GIP_AUTHENTICATE = 0x06;
static constexpr uint8_t GIP_VIRTUAL_KEY = 0x07;
static constexpr uint8_t GIP_LED = 0x0A;
static constexpr uint8_t GIP_OPTION_ACKNOWLEDGE = 0x10;
static constexpr uint8_t GIP_OPTION_INTERNAL = 0x20;

static const LogString *type_name(ControllerType type) {
  switch (type) {
    case ControllerType::CONTROLLER_TYPE_XBOX_360:
      return LOG_STR("Xbox 360");
    case ControllerType::CONTROLLER_TYPE_XBOX_ONE:
      return LOG_STR("Xbox One or Series");
    default:
      return LOG_STR("none");
  }
}

void USBXbox::setup() {
  this->reports_ = xQueueCreate(REPORT_QUEUE_SIZE, sizeof(Report));
  if (this->reports_ == nullptr) {
    this->mark_failed(LOG_STR("Failed to create the report queue"));
    return;
  }
  USBClient::setup();
}

void USBXbox::dump_config() {
  USBClient::dump_config();
  ESP_LOGCONFIG(TAG, "  Xbox controller: %s", LOG_STR_ARG(type_name(this->type_)));
}

void USBXbox::loop() {
  const bool had_usb_event = this->process_usb_events_();
  Report report;
  while (xQueueReceive(this->reports_, &report, 0) == pdTRUE)
    this->handle_report_(report);
  this->update_axes_(this->controller_state_.axes);
  if (this->read_failed_.exchange(false)) {
    // Also seen while the controller is being unplugged; the disconnect cancels this
    this->set_timeout(RESTART_READ_ID, this->failed_reads_ == 0 ? FIRST_RESTART_READ_MS : RESTART_READ_MS,
                      [this]() { this->restart_read_(); });
  }
  if (this->halt_cleared_.exchange(false))
    this->resume_read_(true);
  if (!had_usb_event)
    this->disable_loop();
}

bool USBXbox::find_interface_() {
  const usb_config_desc_t *config;
  if (usb_host_get_active_config_descriptor(this->device_handle_, &config) != ESP_OK)
    return false;
  int offset = 0;
  const auto *descriptor = reinterpret_cast<const usb_standard_desc_t *>(config);
  while ((descriptor = usb_parse_next_descriptor_of_type(descriptor, config->wTotalLength,
                                                         USB_B_DESCRIPTOR_TYPE_INTERFACE, &offset)) != nullptr) {
    const auto *interface = reinterpret_cast<const usb_intf_desc_t *>(descriptor);
    if (interface->bInterfaceClass != CLASS_VENDOR || interface->bAlternateSetting != 0)
      continue;
    ControllerType type;
    if (interface->bInterfaceSubClass == SUBCLASS_XBOX_360 && interface->bInterfaceProtocol == PROTOCOL_XBOX_360) {
      type = ControllerType::CONTROLLER_TYPE_XBOX_360;
    } else if (interface->bInterfaceSubClass == SUBCLASS_XBOX_ONE &&
               interface->bInterfaceProtocol == PROTOCOL_XBOX_ONE) {
      type = ControllerType::CONTROLLER_TYPE_XBOX_ONE;
    } else {
      continue;
    }
    this->in_endpoint_ = 0;
    this->out_endpoint_ = 0;
    for (int i = 0; i < interface->bNumEndpoints; i++) {
      int endpoint_offset = offset;
      const auto *endpoint =
          usb_parse_endpoint_descriptor_by_index(interface, i, config->wTotalLength, &endpoint_offset);
      if (endpoint == nullptr || USB_EP_DESC_GET_XFERTYPE(endpoint) != USB_TRANSFER_TYPE_INTR)
        continue;
      if (USB_EP_DESC_GET_EP_DIR(endpoint) != 0) {
        this->in_endpoint_ = endpoint->bEndpointAddress;
        this->in_packet_size_ = std::min<size_t>(USB_EP_DESC_GET_MPS(endpoint), REPORT_SIZE);
      } else {
        this->out_endpoint_ = endpoint->bEndpointAddress;
      }
    }
    if (this->in_endpoint_ == 0 || this->out_endpoint_ == 0)
      continue;
    this->interface_number_ = interface->bInterfaceNumber;
    this->type_ = type;
    return true;
  }
  return false;
}

void USBXbox::on_connected() {
  if (!this->find_interface_()) {
    ESP_LOGD(TAG, "Not an Xbox controller");
    this->disconnect();
    return;
  }
  esp_err_t err = usb_host_interface_claim(this->handle_, this->device_handle_, this->interface_number_, 0);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Claiming the interface failed: %s", esp_err_to_name(err));
    this->type_ = ControllerType::CONTROLLER_TYPE_NONE;
    this->disconnect();
    return;
  }
  ESP_LOGI(TAG, "%s controller connected", LOG_STR_ARG(type_name(this->type_)));
  this->read_failed_.store(false);
  this->halt_cleared_.store(false);
  this->failed_reads_ = 0;
  this->reading_.store(true);
  this->read_();
  this->start_controller_();
}

void USBXbox::on_disconnected() {
  this->cancel_timeout(RESTART_READ_ID);
  this->reading_.store(false);
  if (this->type_ != ControllerType::CONTROLLER_TYPE_NONE) {
    for (uint8_t endpoint : {this->in_endpoint_, this->out_endpoint_}) {
      usb_host_endpoint_halt(this->device_handle_, endpoint);
      usb_host_endpoint_flush(this->device_handle_, endpoint);
    }
    usb_host_interface_release(this->handle_, this->device_handle_, this->interface_number_);
    ESP_LOGI(TAG, "%s controller disconnected", LOG_STR_ARG(type_name(this->type_)));
    this->type_ = ControllerType::CONTROLLER_TYPE_NONE;
    xQueueReset(this->reports_);
    // Nothing is pressed any more
    this->update_buttons_(0);
    this->controller_state_ = {};
    this->update_axes_(this->controller_state_.axes);
  }
  USBClient::on_disconnected();
}

void USBXbox::start_controller_() {
  if (this->type_ == ControllerType::CONTROLLER_TYPE_XBOX_360) {
    // Some controllers of other makers finish starting up only after this request; the answer has no use
    const auto done = [](const usb_host::TransferStatus &status) {
      ESP_LOGD(TAG, "Start request: status %u, %u bytes", status.error_code, static_cast<unsigned>(status.data_len));
    };
    this->control_transfer(
        USB_BM_REQUEST_TYPE_DIR_IN | USB_BM_REQUEST_TYPE_TYPE_VENDOR | USB_BM_REQUEST_TYPE_RECIP_INTERFACE, 0x01,
        0x0100, 0, done, std::vector<uint8_t>(20));
    // Light the first quarter of the ring; it blinks until it is set
    this->send_({0x01, 0x03, 0x06});
    return;
  }
  // The controller sends no reports before these
  this->sequence_ = 0;
  this->send_gip_({GIP_POWER, GIP_OPTION_INTERNAL, 0, 0x01, 0x00});
  this->send_gip_({GIP_LED, GIP_OPTION_INTERNAL, 0, 0x03, 0x00, 0x01, 0x14});
  this->send_gip_({GIP_AUTHENTICATE, GIP_OPTION_INTERNAL, 0, 0x02, 0x01, 0x00});
}

bool USBXbox::send_(std::initializer_list<uint8_t> packet) {
  const auto done = [](const usb_host::TransferStatus &status) {
    if (!status.success) {
      ESP_LOGW(TAG, "Sending to the controller failed, status %u", status.error_code);
    }
  };
  return this->transfer_out(this->out_endpoint_, done, packet.begin(), packet.size());
}

void USBXbox::send_gip_(std::initializer_list<uint8_t> packet) {
  std::array<uint8_t, 8> data{};
  std::copy(packet.begin(), packet.end(), data.begin());
  data[2] = this->sequence_++;
  const auto done = [](const usb_host::TransferStatus &status) {
    if (!status.success) {
      ESP_LOGW(TAG, "Starting the controller failed, status %u", status.error_code);
    }
  };
  this->transfer_out(this->out_endpoint_, done, data.data(), packet.size());
}

// Main loop and USB task
void USBXbox::read_() {
  const auto done = [this](const usb_host::TransferStatus &status) {
    if (!this->reading_.load())
      return;
    if (!status.success) {
      this->read_status_.store(status.error_code);
      this->read_failed_.store(true);
      this->enable_loop_soon_any_context();
      return;
    }
    Report report;
    report.length = std::min<size_t>(status.data_len, REPORT_SIZE);
    std::memcpy(report.data.data(), status.data, report.length);
    // Without room the oldest report goes, since the last one says what is pressed now
    if (xQueueSend(this->reports_, &report, 0) != pdTRUE) {
      Report oldest;
      xQueueReceive(this->reports_, &oldest, 0);
      xQueueSend(this->reports_, &report, 0);
    }
    this->enable_loop_soon_any_context();
    this->read_();
  };
  if (!this->transfer_in(this->in_endpoint_, done, this->in_packet_size_)) {
    this->read_failed_.store(true);
    this->enable_loop_soon_any_context();
  }
}

// Tries more each time: only this side after one bad packet, then the endpoint of the controller, then the host channel
void USBXbox::restart_read_() {
  if (!this->reading_.load())
    return;
  const uint8_t attempt = this->failed_reads_;
  if (attempt < UINT8_MAX)
    this->failed_reads_++;
  if (this->read_error_log_.allow(App.get_loop_component_start_time())) {
    ESP_LOGW(TAG, "Reading failed with status %u, trying again", this->read_status_.load());
  }
  for (uint8_t endpoint : {this->in_endpoint_, this->out_endpoint_}) {
    usb_host_endpoint_halt(this->device_handle_, endpoint);
    usb_host_endpoint_flush(this->device_handle_, endpoint);
  }
  if (attempt == 0) {
    this->resume_read_(false);
    return;
  }
  const auto done = [this](const usb_host::TransferStatus &status) {
    if (status.success) {
      this->halt_cleared_.store(true);
    } else {
      ESP_LOGD(TAG, "Clearing the endpoint failed, status %u", status.error_code);
      this->read_failed_.store(true);
    }
    this->enable_loop_soon_any_context();
  };
  if (!this->control_transfer(USB_BM_REQUEST_TYPE_RECIP_ENDPOINT, USB_B_REQUEST_CLEAR_FEATURE, ENDPOINT_HALT,
                              this->in_endpoint_, done)) {
    this->read_failed_.store(true);
    this->enable_loop_soon_any_context();
  }
}

void USBXbox::resume_read_(bool reset_toggle) {
  if (!this->reading_.load())
    return;
  if (reset_toggle && this->failed_reads_ % 2 == 1) {
    // Also takes a new host channel
    esp_err_t err = usb_host_interface_release(this->handle_, this->device_handle_, this->interface_number_);
    if (err == ESP_OK)
      err = usb_host_interface_claim(this->handle_, this->device_handle_, this->interface_number_, 0);
    ESP_LOGD(TAG, "Interface claimed again: %s", esp_err_to_name(err));
  } else {
    for (uint8_t endpoint : {this->in_endpoint_, this->out_endpoint_}) {
      if (reset_toggle && endpoint == this->in_endpoint_)
        usb_host_endpoint_reset_data_toggle(this->device_handle_, endpoint);
      usb_host_endpoint_clear(this->device_handle_, endpoint);
    }
  }
  ESP_LOGD(TAG, "Reading again, attempt %u", this->failed_reads_);
  this->read_();
}

void USBXbox::handle_report_(const Report &report) {
  if (this->failed_reads_ != 0) {
    ESP_LOGI(TAG, "Reading works again after attempt %u", this->failed_reads_);
    this->failed_reads_ = 0;
  }
  const uint8_t *data = report.data.data();
  ControllerState state = this->controller_state_;
  if (this->type_ == ControllerType::CONTROLLER_TYPE_XBOX_360) {
    if (!parse_xbox_360(data, report.length, state)) {
      char hex[format_hex_pretty_size(REPORT_SIZE)];
      ESP_LOGV(TAG, "Other report: %s", format_hex_pretty_to(hex, data, report.length));
      return;
    }
  } else {
    // The controller repeats the report of the Xbox button until it is acknowledged
    if (report.length >= 4 && data[0] == GIP_VIRTUAL_KEY && data[1] == (GIP_OPTION_ACKNOWLEDGE | GIP_OPTION_INTERNAL)) {
      this->send_({GIP_ACKNOWLEDGE, GIP_OPTION_INTERNAL, data[2], 0x09, 0x00, GIP_VIRTUAL_KEY, GIP_OPTION_INTERNAL,
                   0x02, 0x00, 0x00, 0x00, 0x00, 0x00});
    }
    if (!parse_xbox_one(data, report.length, state)) {
      char hex[format_hex_pretty_size(REPORT_SIZE)];
      ESP_LOGV(TAG, "Other report: %s", format_hex_pretty_to(hex, data, report.length));
      return;
    }
  }
  this->controller_state_.axes = state.axes;
  this->update_buttons_(state.buttons);
}

void USBXbox::update_buttons_(uint16_t buttons) {
  const uint16_t changed = this->controller_state_.buttons ^ buttons;
  this->controller_state_.buttons = buttons;
  for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
    if ((changed & (1U << i)) == 0)
      continue;
    [[maybe_unused]] const auto button = static_cast<Button>(i);
    if ((buttons & (1U << i)) != 0) {
      ESP_LOGV(TAG, "Button %u pressed", i);
#ifdef USB_XBOX_ON_BUTTON_PRESS_COUNT
      this->button_press_.trigger(button);
#endif
    } else {
      ESP_LOGV(TAG, "Button %u released", i);
#ifdef USB_XBOX_ON_BUTTON_RELEASE_COUNT
      this->button_release_.trigger(button);
#endif
    }
  }
}

void USBXbox::update_axes_(const std::array<int16_t, AXIS_COUNT> &axes) {
#ifdef USB_XBOX_ON_AXIS_COUNT
  for (uint8_t i = 0; i < AXIS_COUNT; i++) {
    if (axes[i] == this->reported_axes_[i])
      continue;
    this->reported_axes_[i] = axes[i];
    this->axis_.trigger(static_cast<Axis>(i), axes[i]);
  }
#endif
}

}  // namespace esphome::usb_xbox

#endif
