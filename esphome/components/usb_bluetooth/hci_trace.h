#pragma once

// TEST ONLY: records HCI traffic of Classic links in RAM and logs it afterwards, so logging does not change timing.

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>

#include "esp_timer.h"

namespace esphome::usb_bluetooth {

class HciTrace {
 public:
  static constexpr size_t ENTRIES = 192;
  static constexpr size_t BYTES = 32;
  // Switches used by the test configuration
  std::atomic<bool> enabled{true};
  std::atomic<bool> accept_as_central{false};

  /// h4: packet with its H4 type byte; to_host: from the dongle to Bluedroid. Any task.
  void add(const uint8_t *h4, size_t len, bool to_host) {
    if (!this->enabled.load(std::memory_order_relaxed) || len < 4)
      return;
    if (h4[0] == 0x01) {
      const uint16_t opcode = h4[1] | (h4[2] << 8);
      const uint8_t ogf = opcode >> 10;
      if (opcode == 0x0405 || opcode == 0x0409)
        this->arm_();
      if (ogf == 0x08 || ogf == 0x03 || ogf == 0x04)
        return;  // LE, baseband and informational commands
    } else if (h4[0] == 0x04) {
      const uint8_t code = h4[1];
      if (code == 0x04)
        this->arm_();
      if (code == 0x03 && len >= 6 && h4[3] == 0)
        this->handle_.store((h4[4] | (h4[5] << 8)) & 0x0FFF, std::memory_order_relaxed);
      if (code == 0x3E || code == 0x13 || code == 0x0E || code == 0x02 || code == 0x22 || code == 0x2F)
        return;  // LE, completed packets, command complete, inquiry results
      if (code == 0x0F && h4[3] == 0)
        return;  // Command Status: started
      this->store_(h4, len, to_host);
      if (code == 0x05 && len >= 6 &&
          ((h4[4] | (h4[5] << 8)) & 0x0FFF) == this->handle_.load(std::memory_order_relaxed)) {
        this->handle_.store(0xFFFF, std::memory_order_relaxed);
        this->finish_();
      }
      return;
    } else if (h4[0] == 0x02) {
      if (((h4[1] | (h4[2] << 8)) & 0x0FFF) != this->handle_.load(std::memory_order_relaxed))
        return;
    } else {
      return;
    }
    this->store_(h4, len, to_host);
  }

  /// Main loop, every 100 ms: log a finished record, a few lines at a time.
  void poll() {
    if (this->state_.load(std::memory_order_acquire) == RECORDING &&
        millis() - this->armed_at_.load(std::memory_order_relaxed) > 4000)
      this->finish_();
    if (this->state_.load(std::memory_order_acquire) != DUMPING)
      return;
    const size_t count = std::min<size_t>(this->next_.load(std::memory_order_acquire), ENTRIES);
    if (this->dumped_ == 0) {
      ESP_LOGI("hcitrace", "---- %u packets, accept as central: %s", static_cast<unsigned>(count),
               YESNO(this->accept_as_central.load(std::memory_order_relaxed)));
    }
    for (int i = 0; i < 12 && this->dumped_ < count; i++, this->dumped_++) {
      const Entry &e = this->entries_[this->dumped_];
      char hex[BYTES * 2 + 1];
      size_t n = std::min<size_t>(e.length, BYTES);
      for (size_t b = 0; b < n; b++) {
        static constexpr char DIGITS[] = "0123456789ABCDEF";
        hex[b * 2] = DIGITS[e.data[b] >> 4];
        hex[b * 2 + 1] = DIGITS[e.data[b] & 0x0F];
      }
      hex[n * 2] = '\0';
      const int32_t us = static_cast<int32_t>(e.time_us - this->entries_[0].time_us);
      ESP_LOGI("hcitrace", "%5d.%03d %c %3u %s", static_cast<int>(us / 1000), static_cast<int>(us % 1000),
               e.to_host ? '<' : '>', e.length, hex);
    }
    if (this->dumped_ >= count) {
      ESP_LOGI("hcitrace", "---- end");
      this->dumped_ = 0;
      this->state_.store(IDLE, std::memory_order_release);
    }
  }

 protected:
  enum State : uint8_t { IDLE, RECORDING, DUMPING };
  struct Entry {
    int64_t time_us;
    uint16_t length;
    bool to_host;
    uint8_t data[BYTES];
  };

  void arm_() {
    uint8_t expected = IDLE;
    if (this->state_.load(std::memory_order_acquire) != IDLE)
      return;
    this->next_.store(0, std::memory_order_release);
    this->armed_at_.store(millis(), std::memory_order_relaxed);
    this->state_.compare_exchange_strong(expected, RECORDING, std::memory_order_acq_rel);
  }
  void finish_() {
    uint8_t expected = RECORDING;
    this->state_.compare_exchange_strong(expected, DUMPING, std::memory_order_acq_rel);
  }
  void store_(const uint8_t *h4, size_t len, bool to_host) {
    if (this->state_.load(std::memory_order_acquire) != RECORDING)
      return;
    const size_t i = this->next_.fetch_add(1, std::memory_order_acq_rel);
    if (i >= ENTRIES)
      return;
    Entry &e = this->entries_[i];
    e.time_us = esp_timer_get_time();
    e.length = static_cast<uint16_t>(len);
    e.to_host = to_host;
    memcpy(e.data, h4, std::min(len, BYTES));
  }

  std::atomic<uint8_t> state_{IDLE};
  std::atomic<size_t> next_{0};
  std::atomic<uint32_t> armed_at_{0};
  std::atomic<uint16_t> handle_{0xFFFF};
  size_t dumped_{0};
  Entry entries_[ENTRIES]{};
};

extern HciTrace g_hci_trace;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

}  // namespace esphome::usb_bluetooth
