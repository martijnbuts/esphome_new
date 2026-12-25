#include "usb_bluetooth_microphone.h"

#ifdef USE_USB_BLUETOOTH_MICROPHONE

#include "esphome/core/log.h"

#include "esp_gap_bt_api.h"
#include "esp_hf_ag_api.h"

#include <cinttypes>
#include <cstdlib>
#include <cstring>

namespace esphome::usb_bluetooth {

ESPHOME_LOG_TAG(TAG, "usb_bluetooth.microphone");

static constexpr uint32_t RETRY_MS = 10000;

static USBBluetoothMicrophone *g_microphone = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

// Bluedroid's BTC task. A headset asks an audio gateway about calls; there never is one.
static void hf_event(esp_hf_cb_event_t event, esp_hf_cb_param_t *param) {
  switch (event) {
    case ESP_HF_CONNECTION_STATE_EVT:
      g_microphone->hf_connection(param->conn_stat.state, param->conn_stat.peer_feat);
      break;
    case ESP_HF_AUDIO_STATE_EVT:
      g_microphone->hf_audio(param->audio_stat.state, param->audio_stat.sync_conn_handle);
      break;
    case ESP_HF_CIND_RESPONSE_EVT:
      esp_hf_ag_cind_response(param->cind_rep.remote_addr, ESP_HF_CALL_STATUS_NO_CALLS, ESP_HF_CALL_SETUP_STATUS_IDLE,
                              ESP_HF_NETWORK_STATE_AVAILABLE, 5, ESP_HF_ROAMING_STATUS_INACTIVE, 5,
                              ESP_HF_CALL_HELD_STATUS_NONE);
      break;
    case ESP_HF_COPS_RESPONSE_EVT: {
      char name[] = "ESPHome";
      esp_hf_ag_cops_response(param->cops_rep.remote_addr, name);
      break;
    }
    case ESP_HF_CLCC_RESPONSE_EVT:
      // Index 0 ends the list of calls: there are none
      esp_hf_ag_clcc_response(param->clcc_rep.remote_addr, 0, ESP_HF_CURRENT_CALL_DIRECTION_OUTGOING,
                              ESP_HF_CURRENT_CALL_STATUS_ACTIVE, ESP_HF_CURRENT_CALL_MODE_VOICE,
                              ESP_HF_CURRENT_CALL_MPTY_TYPE_SINGLE, nullptr, ESP_HF_CALL_ADDR_TYPE_UNKNOWN);
      break;
    case ESP_HF_UNAT_RESPONSE_EVT:
      ESP_LOGD(TAG, "Unknown AT command: %s", param->unat_rep.unat);
      esp_hf_ag_unknown_at_send(param->unat_rep.remote_addr, nullptr);
      break;
    case ESP_HF_VOLUME_CONTROL_EVT:
      ESP_LOGD(TAG, "Volume target %d: %d", param->volume_control.type, param->volume_control.volume);
      break;
    case ESP_HF_PROF_STATE_EVT:
      ESP_LOGD(TAG, "Hands-free profile state %d", param->prof_stat.state);
      break;
    default:
      // Includes the call button of the headset (answer, hang up, redial, voice recognition)
      ESP_LOGI(TAG, "Hands-free event %d", event);
      break;
  }
}

// Bluedroid's BTC task. The voice comes straight from the dongle, not through Bluedroid.
static void hf_audio_data(esp_hf_sync_conn_hdl_t, esp_hf_audio_buff_t *buffer, bool) {
  esp_hf_ag_audio_buff_free(buffer);
}

void USBBluetoothMicrophone::setup() { g_microphone = this; }

void USBBluetoothMicrophone::dump_config() {
  ESP_LOGCONFIG(TAG, "USB Bluetooth Microphone: 8 kHz, 16 bit, hands-free (CVSD)");
}

void USBBluetoothMicrophone::hf_connection(uint8_t state, uint32_t features) {
  ESP_LOGI(TAG, "Hands-free connection state %u, features 0x%" PRIX32, state, features);
  if (state == ESP_HF_CONNECTION_STATE_SLC_CONNECTED) {
    this->link_.store(Link::LINK_UP, std::memory_order_release);
  } else if (state == ESP_HF_CONNECTION_STATE_DISCONNECTED) {
    this->handle_.store(NO_HANDLE, std::memory_order_release);
    this->link_.store(Link::LINK_DOWN, std::memory_order_release);
  }
}

void USBBluetoothMicrophone::hf_audio(uint8_t state, uint16_t handle) {
  ESP_LOGI(TAG, "Voice link state %u, handle 0x%03X", state, handle);
  if (state == ESP_HF_AUDIO_STATE_CONNECTED) {
    this->handle_.store(handle & 0x0FFF, std::memory_order_release);
    this->link_.store(Link::LINK_AUDIO, std::memory_order_release);
  } else if (state == ESP_HF_AUDIO_STATE_DISCONNECTED) {
    this->handle_.store(NO_HANDLE, std::memory_order_release);
    if (this->link_.load(std::memory_order_acquire) >= Link::LINK_UP)
      this->link_.store(Link::LINK_UP, std::memory_order_release);
  }
}

void USBBluetoothMicrophone::update() {
  if (!this->parent_->classic_ready()) {
    this->profile_up_ = false;
    this->voice_open_ = false;
    this->link_.store(Link::LINK_DOWN, std::memory_order_release);
    this->state_ = microphone::STATE_STOPPED;
    return;
  }
  if (!this->profile_up_) {
    esp_hf_ag_register_callback(hf_event);
    esp_err_t err = esp_hf_ag_init();
    if (err == ESP_OK)
      err = esp_hf_ag_register_audio_data_callback(hf_audio_data);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Hands-free profile not started: %s", esp_err_to_name(err));
    }
    this->profile_up_ = true;
    return;
  }
  const uint32_t now = millis();
  const Link link = this->link_.load(std::memory_order_acquire);
  const bool audio = link == Link::LINK_AUDIO;
  if (this->voice_open_ && !audio) {
    this->parent_->stop_voice();
    this->voice_open_ = false;
    this->state_ = microphone::STATE_STOPPED;
  }
  if (!this->wanted_) {
    if (audio && this->voice_open_) {
      this->state_ = microphone::STATE_STOPPING;
      this->parent_->stop_voice();
      this->voice_open_ = false;
      esp_hf_ag_audio_disconnect(this->peer_);
    } else if (link <= Link::LINK_UP) {
      this->state_ = microphone::STATE_STOPPED;
    }
    return;
  }
  switch (link) {
    case Link::LINK_DOWN:
      if (this->last_try_ != 0 && now - this->last_try_ < RETRY_MS)
        break;
      this->last_try_ = now | 1;
      this->state_ = microphone::STATE_STARTING;
      memcpy(this->peer_, this->parent_->a2dp_peer(), sizeof(this->peer_));
      ESP_LOGI(TAG, "Connecting hands-free");
      this->link_.store(Link::LINK_CONNECTING, std::memory_order_release);
      if (esp_hf_ag_slc_connect(this->peer_) != ESP_OK)
        this->link_.store(Link::LINK_DOWN, std::memory_order_release);
      break;
    case Link::LINK_CONNECTING:
    case Link::LINK_AUDIO_CONNECTING:
      if (now - this->last_try_ > RETRY_MS) {
        ESP_LOGW(TAG, "No answer; does this device have a hands-free microphone?");
        this->last_try_ = now | 1;
        this->link_.store(link == Link::LINK_CONNECTING ? Link::LINK_DOWN : Link::LINK_UP, std::memory_order_release);
      }
      break;
    case Link::LINK_UP:
      this->last_try_ = now | 1;
      this->link_.store(Link::LINK_AUDIO_CONNECTING, std::memory_order_release);
      if (esp_hf_ag_audio_connect(this->peer_) != ESP_OK) {
        ESP_LOGW(TAG, "The voice link was refused");
      }
      break;
    case Link::LINK_AUDIO:
      if (!this->voice_open_) {
        this->voice_open_ = this->parent_->start_voice(this->handle_.load(std::memory_order_acquire), this);
        if (this->voice_open_) {
          this->state_ = microphone::STATE_RUNNING;
        } else {
          this->wanted_ = false;
          esp_hf_ag_audio_disconnect(this->peer_);
        }
      }
      break;
  }
}

// USB task
void USBBluetoothMicrophone::on_voice(uint8_t *data, size_t length) {
  uint16_t peak = this->peak_.load(std::memory_order_relaxed);
  for (size_t i = 0; i + 1 < length; i += 2) {
    const int value = abs(static_cast<int>(static_cast<int16_t>(encode_uint16(data[i + 1], data[i]))));
    if (value > peak)
      peak = static_cast<uint16_t>(value > INT16_MAX ? INT16_MAX : value);
  }
  this->peak_.store(peak, std::memory_order_relaxed);
  this->publish_audio_({data, length & ~size_t(1)}, this->audio_stream_info_);
}

}  // namespace esphome::usb_bluetooth

#endif
