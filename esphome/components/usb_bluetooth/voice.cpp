#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3) || \
    defined(USE_ESP32_VARIANT_ESP32S31) || defined(USE_ESP32_VARIANT_ESP32H4)

#include "usb_bluetooth.h"

#ifdef USE_USB_BLUETOOTH_MICROPHONE

#include "esphome/core/log.h"
#include "usb/usb_helpers.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>

// The voice audio of a USB Bluetooth controller (Bluetooth Core Specification, vol 4 part B): HCI synchronous data
// packets, cut into isochronous packets on the second interface. The alternate setting chooses the bandwidth;
// setting 2 carries one voice channel with 16-bit samples at 8 kHz in 17 bytes per frame.

namespace esphome::usb_bluetooth {

ESPHOME_LOG_TAG(TAG, "usb_bluetooth.voice");

static constexpr uint8_t VOICE_ALTERNATE = 2;

bool USBBluetooth::start_voice(uint16_t handle, VoiceSink *sink) {
  if (this->intf_ == 0xFF || this->voice_claimed_)
    return false;
  const usb_config_desc_t *cfg;
  if (usb_host_get_active_config_descriptor(this->device_handle_, &cfg) != ESP_OK)
    return false;
  const uint8_t voice_intf = this->intf_ + 1;
  int offset = 0;
  const usb_intf_desc_t *intf = usb_parse_interface_descriptor(cfg, voice_intf, VOICE_ALTERNATE, &offset);
  if (intf == nullptr) {
    ESP_LOGE(TAG, "The dongle has no voice interface");
    return false;
  }
  this->voice_in_ep_ = this->voice_out_ep_ = 0;
  for (int i = 0; i < intf->bNumEndpoints; i++) {
    int ep_offset = offset;
    const usb_ep_desc_t *ep = usb_parse_endpoint_descriptor_by_index(intf, i, cfg->wTotalLength, &ep_offset);
    if (ep == nullptr || USB_EP_DESC_GET_XFERTYPE(ep) != USB_BM_ATTRIBUTES_XFER_ISOC)
      continue;
    this->voice_mps_ = USB_EP_DESC_GET_MPS(ep);
    (USB_EP_DESC_GET_EP_DIR(ep) ? this->voice_in_ep_ : this->voice_out_ep_) = ep->bEndpointAddress;
  }
  if (this->voice_in_ep_ == 0 || this->voice_out_ep_ == 0 || this->voice_mps_ == 0) {
    ESP_LOGE(TAG, "The voice interface lacks endpoints");
    return false;
  }
  esp_err_t err = usb_host_interface_claim(this->handle_, this->device_handle_, voice_intf, VOICE_ALTERNATE);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Claiming the voice interface failed: %s", esp_err_to_name(err));
    return false;
  }
  this->voice_claimed_ = true;
  // Claiming does not select the alternate setting on the device: SET_INTERFACE
  this->control_transfer(usb_host::USB_DIR_OUT | usb_host::USB_RECIP_INTERFACE, 0x0B, VOICE_ALTERNATE, voice_intf,
                         [](const usb_host::TransferStatus &status) {
                           if (!status.success) {
                             ESP_LOGE(TAG, "Selecting the voice setting failed (status %u)", status.error_code);
                           }
                         });
  this->voice_handle_ = handle;
  this->voice_sink_ = sink;
  this->voice_rx_len_ = 0;
  this->voice_tx_pos_ = sizeof(this->voice_tx_);
  this->voice_fifo_head_ = this->voice_fifo_len_ = 0;
  this->voice_packets_.store(0);
  this->voice_errors_.store(0);
  this->voice_active_.store(true, std::memory_order_release);
  const size_t size = VOICE_FRAMES * this->voice_mps_;
  for (size_t i = 0; i < VOICE_TRANSFERS; i++) {
    for (const bool in : {true, false}) {
      usb_transfer_t *&slot = in ? this->voice_in_[i] : this->voice_out_[i];
      err = usb_host_transfer_alloc(size, VOICE_FRAMES, &slot);
      if (err != ESP_OK) {
        ESP_LOGE(TAG, "No memory for the voice transfers: %s", esp_err_to_name(err));
        this->stop_voice();
        return false;
      }
      slot->device_handle = this->device_handle_;
      slot->bEndpointAddress = in ? this->voice_in_ep_ : this->voice_out_ep_;
      slot->callback = in ? voice_in_done : voice_out_done;
      slot->context = this;
      if (in) {
        slot->num_bytes = size;
        for (size_t p = 0; p < VOICE_FRAMES; p++)
          slot->isoc_packet_desc[p].num_bytes = this->voice_mps_;
      } else {
        this->voice_fill_(slot);
      }
    }
  }
  for (size_t i = 0; i < VOICE_TRANSFERS; i++) {
    for (usb_transfer_t *transfer : {this->voice_in_[i], this->voice_out_[i]}) {
      this->voice_in_flight_.fetch_add(1);
      err = usb_host_transfer_submit(transfer);
      if (err != ESP_OK) {
        this->voice_in_flight_.fetch_sub(1);
        ESP_LOGE(TAG, "Voice transfer not started: %s", esp_err_to_name(err));
        this->stop_voice();
        return false;
      }
    }
  }
  ESP_LOGI(TAG, "Voice started: link 0x%03X, %u bytes per frame", handle, this->voice_mps_);
  return true;
}

void USBBluetooth::stop_voice() {
  if (!this->voice_claimed_)
    return;
  this->voice_active_.store(false, std::memory_order_release);
  for (const uint8_t ep : {this->voice_in_ep_, this->voice_out_ep_}) {
    usb_host_endpoint_halt(this->device_handle_, ep);
    usb_host_endpoint_flush(this->device_handle_, ep);
  }
  // The transfers come back on the USB task
  for (int i = 0; i < 50 && this->voice_in_flight_.load(std::memory_order_acquire) != 0; i++)
    vTaskDelay(pdMS_TO_TICKS(1));
  if (this->voice_in_flight_.load() != 0) {
    ESP_LOGE(TAG, "Voice transfers did not finish");
    return;
  }
  const uint8_t voice_intf = this->intf_ + 1;
  const esp_err_t err = usb_host_interface_release(this->handle_, this->device_handle_, voice_intf);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Releasing the voice interface failed: %s", esp_err_to_name(err));
  }
  this->voice_claimed_ = false;
  for (size_t i = 0; i < VOICE_TRANSFERS; i++) {
    for (usb_transfer_t **transfer : {&this->voice_in_[i], &this->voice_out_[i]}) {
      if (*transfer != nullptr)
        usb_host_transfer_free(*transfer);
      *transfer = nullptr;
    }
  }
  if (this->is_ready()) {
    // Setting 0 has no bandwidth: the controller stops sending voice
    this->control_transfer(usb_host::USB_DIR_OUT | usb_host::USB_RECIP_INTERFACE, 0x0B, 0, voice_intf,
                           [](const usb_host::TransferStatus &) {});
  }
  ESP_LOGI(TAG, "Voice stopped: %" PRIu32 " packets received, %" PRIu32 " USB errors", this->voice_packets_.load(),
           this->voice_errors_.load());
}

// USB task
void USBBluetooth::voice_in_done(usb_transfer_t *transfer) {
  auto *self = static_cast<USBBluetooth *>(transfer->context);
  if (self->voice_active_.load(std::memory_order_acquire) && transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
    const uint8_t *data = transfer->data_buffer;
    for (int i = 0; i < transfer->num_isoc_packets; i++) {
      const usb_isoc_packet_desc_t &packet = transfer->isoc_packet_desc[i];
      if (packet.status == USB_TRANSFER_STATUS_COMPLETED) {
        self->voice_parse_(data, packet.actual_num_bytes);
      } else {
        self->voice_errors_.fetch_add(1, std::memory_order_relaxed);
        self->voice_rx_len_ = 0;
      }
      data += packet.num_bytes;
    }
    if (usb_host_transfer_submit(transfer) == ESP_OK)
      return;
  }
  self->voice_in_flight_.fetch_sub(1, std::memory_order_acq_rel);
}

// USB task
void USBBluetooth::voice_out_done(usb_transfer_t *transfer) {
  auto *self = static_cast<USBBluetooth *>(transfer->context);
  if (self->voice_active_.load(std::memory_order_acquire) && transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
    self->voice_fill_(transfer);
    if (usb_host_transfer_submit(transfer) == ESP_OK)
      return;
  }
  self->voice_in_flight_.fetch_sub(1, std::memory_order_acq_rel);
}

// USB task. A packet is the link handle (2 bytes), the length and the samples; it starts at the start of a USB packet.
void USBBluetooth::voice_parse_(const uint8_t *data, size_t length) {
  if (length == 0)
    return;
  if (this->voice_rx_len_ == 0 && (length < 3 || (encode_uint16(data[1], data[0]) & 0x0FFF) != this->voice_handle_)) {
    this->voice_errors_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  const size_t take = std::min(length, sizeof(this->voice_rx_) - this->voice_rx_len_);
  memcpy(this->voice_rx_ + this->voice_rx_len_, data, take);
  this->voice_rx_len_ += take;
  const size_t total = 3u + this->voice_rx_[2];
  if (this->voice_rx_len_ < total)
    return;
  this->voice_rx_len_ = 0;
  this->voice_packets_.fetch_add(1, std::memory_order_relaxed);
  uint8_t *samples = this->voice_rx_ + 3;
  if (this->voice_loopback_.load(std::memory_order_relaxed)) {
    for (size_t i = 0; i < total - 3 && this->voice_fifo_len_ < VOICE_FIFO; i++) {
      this->voice_fifo_[(this->voice_fifo_head_ + this->voice_fifo_len_) % VOICE_FIFO] = samples[i];
      this->voice_fifo_len_++;
    }
  }
  if (this->voice_sink_ != nullptr)
    this->voice_sink_->on_voice(samples, total - 3);
}

// USB task (main loop for the first transfers): the next voice packets, silence unless the voice is sent back
void USBBluetooth::voice_fill_(usb_transfer_t *transfer) {
  size_t pos = 0;
  for (size_t p = 0; p < VOICE_FRAMES; p++) {
    if (this->voice_tx_pos_ >= sizeof(this->voice_tx_)) {
      this->voice_tx_[0] = static_cast<uint8_t>(this->voice_handle_);
      this->voice_tx_[1] = static_cast<uint8_t>(this->voice_handle_ >> 8);
      this->voice_tx_[2] = VOICE_PACKET;
      const bool filled = this->voice_fifo_len_ >= VOICE_PACKET;
      for (size_t i = 0; i < VOICE_PACKET; i++)
        this->voice_tx_[3 + i] = filled ? this->voice_fifo_[(this->voice_fifo_head_ + i) % VOICE_FIFO] : 0;
      if (filled) {
        this->voice_fifo_head_ = (this->voice_fifo_head_ + VOICE_PACKET) % VOICE_FIFO;
        this->voice_fifo_len_ -= VOICE_PACKET;
      }
      this->voice_tx_pos_ = 0;
    }
    const size_t chunk = std::min<size_t>(this->voice_mps_, sizeof(this->voice_tx_) - this->voice_tx_pos_);
    memcpy(transfer->data_buffer + pos, this->voice_tx_ + this->voice_tx_pos_, chunk);
    this->voice_tx_pos_ += chunk;
    transfer->isoc_packet_desc[p].num_bytes = chunk;
    pos += chunk;
  }
  transfer->num_bytes = pos;
}

}  // namespace esphome::usb_bluetooth

#endif  // USE_USB_BLUETOOTH_MICROPHONE
#endif
