#pragma once
#include "esphome/core/component.h"
#include "esphome/components/speaker/speaker.h"
#include "esphome/components/microphone/microphone.h"

namespace esphome::uac_sim {
class UacSim : public Component {
 public:
  void setup() override;
  void loop() override;
  float get_setup_priority() const override { return setup_priority::LATE; }
  void set_speaker(speaker::Speaker *s) { this->speaker_ = s; }
  void set_microphone(microphone::Microphone *m) { this->mic_ = m; }
  void run(int first = 0) { this->first_case_ = first; this->case_ = first; this->rep_ = 0; this->pass_ = 0; this->phase_ = 1; }

 protected:
  void begin_();
  void finish_(bool ok);
  speaker::Speaker *speaker_;
  microphone::Microphone *mic_;
  int phase_{0};
  int case_{0};
  int first_case_{0};
  int rep_{0};
  int pass_{0};
  uint32_t t0_{0};
  uint32_t good_since_{0};
  int step_{0};
  int max_closes_{0};
};
}  // namespace esphome::uac_sim
