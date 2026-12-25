#pragma once

#include "esphome/core/defines.h"

#ifdef USE_USB_BLUETOOTH_MICROPHONE

#include "esphome/components/microphone/microphone.h"
#include "esphome/components/usb_bluetooth/usb_bluetooth.h"
#include "esphome/core/component.h"

#include <atomic>

namespace esphome::usb_bluetooth {

/// The microphone of the chosen Bluetooth speaker or headset, over the Hands-Free Profile (this side is the audio
/// gateway, like a phone). start() opens the hands-free connection and then the voice link.
class USBBluetoothMicrophone final : public microphone::Microphone,
                                     public PollingComponent,
                                     public Parented<USBBluetooth>,
                                     public VoiceSink {
 public:
  USBBluetoothMicrophone() : PollingComponent(100) { this->audio_stream_info_ = audio::AudioStreamInfo(16, 1, 8000); }

  void setup() override;
  void update() override;
  void dump_config() override;
  void start() override { this->wanted_ = true; }
  void stop() override { this->wanted_ = false; }

  void on_voice(uint8_t *data, size_t length) override;

  // Bluedroid's BTC task
  void hf_connection(uint8_t state, uint32_t features);
  void hf_audio(uint8_t state, uint16_t handle);

  /// The loudest sample since the last call, 0..32767
  uint16_t take_peak() { return this->peak_.exchange(0, std::memory_order_relaxed); }

 protected:
  enum class Link : uint8_t { LINK_DOWN, LINK_CONNECTING, LINK_UP, LINK_AUDIO_CONNECTING, LINK_AUDIO };
  static constexpr uint16_t NO_HANDLE = 0xFFFF;

  std::atomic<Link> link_{Link::LINK_DOWN};
  std::atomic<uint16_t> handle_{NO_HANDLE};
  std::atomic<uint16_t> peak_{0};
  uint32_t last_try_{0};
  uint8_t peer_[6]{};
  bool wanted_{false};
  bool profile_up_{false};
  bool voice_open_{false};
};

}  // namespace esphome::usb_bluetooth

#endif
