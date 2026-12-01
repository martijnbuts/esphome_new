// TEMPORARY hardware test harness for usb_bluetooth. Not part of any pull request.
#pragma once

#include "esphome/components/usb_bluetooth/usb_bluetooth.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"

#include <usb/usb_host.h>

#include <cstdint>

namespace esphome::ubtest {

enum Phase : uint8_t { PHASE_BOOT, PHASE_REPLUG, PHASE_QUICK, PHASE_DOWNLOAD, PHASE_DONE };

struct PhaseResult {
  uint16_t cycles;
  uint16_t ready;
  uint16_t timeout;
  uint16_t removal_missed;
  uint32_t min_ms;
  uint32_t max_ms;
};

struct Message {
  uint16_t count;
  uint8_t level;
  uint8_t phase;
  char text[112];
};

static constexpr size_t MESSAGES = 14;

struct State {
  uint32_t run;
  uint8_t phase;
  uint8_t aborted;
  uint16_t step;
  uint16_t boots;
  uint16_t bad_resets;
  uint8_t last_bad_reason;
  PhaseResult result[4];
  // Downloads seen after power on, of those the ones cut off before "Firmware loaded"
  uint16_t downloads_seen;
  uint16_t downloads_cut;
  uint16_t downloads_missing;
  uint16_t ev_ready;
  uint16_t ev_removed;
  uint16_t ev_download;
  uint16_t ev_loaded;
  uint16_t ev_skipped;
  uint16_t ev_release_fail;
  uint16_t ev_close_fail;
  uint16_t ev_warn;
  uint16_t ev_error;
  uint32_t heap_first;
  uint32_t heap_last;
  uint32_t heap_min;
  Message messages[MESSAGES];
  char failure[160];
  uint16_t ev_workaround;
};

class UBTest final : public Component {
 public:
  void set_bluetooth(usb_bluetooth::USBBluetooth *bluetooth) { this->bluetooth_ = bluetooth; }
  void set_run(uint32_t run) { this->run_ = run; }
  void set_counts(uint16_t restarts, uint16_t replugs, uint16_t quick, uint16_t download) {
    this->count_[PHASE_BOOT] = restarts;
    this->count_[PHASE_REPLUG] = replugs;
    this->count_[PHASE_QUICK] = quick;
    this->count_[PHASE_DOWNLOAD] = download;
  }
  void setup() override;
  void loop() override;
  // Before usb_host, so that every message about the dongle is counted
  float get_setup_priority() const override { return setup_priority::BUS + 1.0f; }

 protected:
  enum class Step : uint8_t {
    STEP_BOOT_WAIT,
    STEP_RESTART,
    STEP_SETTLE,
    STEP_OFF,
    STEP_QUICK_ON,
    STEP_QUICK_OFF,
    STEP_WAIT_DOWNLOAD,
    STEP_DOWNLOADING,
    STEP_CUT_OFF,
    STEP_WAIT_READY,
    STEP_DONE,
  };

  void on_log_(uint8_t level, const char *tag, const char *message);
  void remember_(uint8_t level, const char *text);
  void save_();
  void go_(Step step, uint32_t delay_ms = 0);
  // Starts the next power cycle, moving past phases that have none left
  void next_cycle_();
  void power_(bool on);
  void record_ready_(bool ready, uint32_t ms);
  void list_devices_();
  void summary_();

  usb_bluetooth::USBBluetooth *bluetooth_{nullptr};
  ESPPreferenceObject pref_;
  State state_{};
  usb_host_client_handle_t client_{nullptr};
  uint32_t run_{0};
  uint32_t since_{0};
  uint32_t delay_{0};
  uint32_t last_summary_{0};
  uint16_t count_[4]{};
  uint16_t ready_before_{0};
  uint16_t removed_before_{0};
  uint16_t download_before_{0};
  uint16_t loaded_before_{0};
  uint8_t summaries_{0};
  Step step_{Step::STEP_SETTLE};
};

}  // namespace esphome::ubtest
