// TEMPORARY hardware test harness for usb_bluetooth. Not part of any pull request.
#include "ubtest.h"

#include "esphome/components/logger/logger.h"
#include "esphome/components/usb_host/usb_host.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <esp_attr.h>
#include <esp_memory_utils.h>
#include <esp_system.h>

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// The crash record only holds addresses, so keep the text of a failed assert() across the reset
static constexpr uint32_t ASSERT_MAGIC = 0x55424153;
struct AssertRecord {
  uint32_t magic;
  int line;
  char file[32];
  char func[32];
  char expr[96];
  uint32_t frames[16];
};
static __NOINIT_ATTR AssertRecord assert_record;

// Call chain of a failed check, from the frame pointers (CONFIG_ESP_SYSTEM_USE_FRAME_POINTER).
// Stored as return address - 2, so that the address resolves to the line of the call.
static void __attribute__((noinline)) store_frames(AssertRecord &a) {
  memset(a.frames, 0, sizeof(a.frames));
  auto fp = reinterpret_cast<uintptr_t>(__builtin_frame_address(0));
  for (auto &frame : a.frames) {
    if ((fp & 3) != 0 || !esp_ptr_in_dram(reinterpret_cast<const void *>(fp - 8)))
      break;
    const auto *slot = reinterpret_cast<const uintptr_t *>(fp);
    const uintptr_t ra = slot[-1];
    const uintptr_t previous = slot[-2];
    if (!esp_ptr_executable(reinterpret_cast<const void *>(ra)))
      break;
    frame = ra - 2;
    if (previous <= fp)
      break;
    fp = previous;
  }
}

extern "C" {
void __real___assert_func(const char *file, int line, const char *func, const char *expr);
void __wrap___assert_func(const char *file, int line, const char *func, const char *expr) {
  AssertRecord &a = assert_record;
  const char *slash = file == nullptr ? nullptr : strrchr(file, '/');
  a.line = line;
  snprintf(a.file, sizeof(a.file), "%s", slash != nullptr ? slash + 1 : (file != nullptr ? file : "?"));
  snprintf(a.func, sizeof(a.func), "%s", func != nullptr ? func : "?");
  snprintf(a.expr, sizeof(a.expr), "%s", expr != nullptr ? expr : "?");
  store_frames(a);
  a.magic = ASSERT_MAGIC;
  __real___assert_func(file, line, func, expr);
  abort();
}

// ESP_ERROR_CHECK() does not go through assert()
void __real__esp_error_check_failed(int rc, const char *file, int line, const char *func, const char *expr);
void __wrap__esp_error_check_failed(int rc, const char *file, int line, const char *func, const char *expr) {
  AssertRecord &a = assert_record;
  const char *slash = file == nullptr ? nullptr : strrchr(file, '/');
  a.line = line;
  snprintf(a.file, sizeof(a.file), "%s", slash != nullptr ? slash + 1 : (file != nullptr ? file : "?"));
  snprintf(a.func, sizeof(a.func), "%s", func != nullptr ? func : "?");
  snprintf(a.expr, sizeof(a.expr), "rc 0x%x %s", rc, expr != nullptr ? expr : "?");
  store_frames(a);
  a.magic = ASSERT_MAGIC;
  __real__esp_error_check_failed(rc, file, line, func, expr);
  abort();
}
}

namespace esphome::ubtest {

ESPHOME_LOG_TAG(TAG, "ubtest");

static const char *const PHASE_NAMES[] = {"restart", "replug", "quick replug", "download cut"};
static constexpr uint32_t READY_TIMEOUT = 30000;
// How long after power on a download has to start
static constexpr uint32_t DOWNLOAD_TIMEOUT = 15000;
static constexpr uint32_t CUT_AFTER[] = {0, 40, 100, 200, 350};

void UBTest::setup() {
  this->pref_ = global_preferences->make_preference<State>(fnv1_hash("ubtest-v1"), true);
  const bool loaded = this->pref_.load(&this->state_) && this->state_.run == this->run_;
  if (!loaded) {
    memset(&this->state_, 0, sizeof(this->state_));
    this->state_.run = this->run_;
  }
  this->state_.boots++;
  const esp_reset_reason_t reason = esp_reset_reason();
  if (loaded && reason != ESP_RST_SW && reason != ESP_RST_POWERON) {
    this->state_.bad_resets++;
    this->state_.last_bad_reason = static_cast<uint8_t>(reason);
    char text[sizeof(Message::text)];
    snprintf(text, sizeof(text), "BAD RESET reason %d in phase %u, cycle %u", static_cast<int>(reason),
             this->state_.phase, this->state_.step);
    this->remember_(1, text);
    // Stop at the first one, so that its crash record is still there for the log client
    if (this->state_.bad_resets >= 1) {
      this->state_.aborted = 1;
      this->state_.phase = PHASE_DONE;
    }
  }
  if (assert_record.magic == ASSERT_MAGIC) {
    AssertRecord &a = assert_record;
    a.magic = 0;
    a.file[sizeof(a.file) - 1] = a.func[sizeof(a.func) - 1] = a.expr[sizeof(a.expr) - 1] = '\0';
    // In its own field, the message list can be full by now
    snprintf(this->state_.failure, sizeof(this->state_.failure), "%.20s:%d %.24s: %.90s", a.file, a.line, a.func,
             a.expr);
    memcpy(this->state_.frames, a.frames, sizeof(this->state_.frames));
  }
  this->save_();
  logger::global_logger->add_log_callback(
      this, [](void *self, uint8_t level, const char *tag, const char *message, size_t) {
        static_cast<UBTest *>(self)->on_log_(level, tag, message);
      });
  this->since_ = millis();
  if (this->state_.phase == PHASE_BOOT) {
    this->step_ = Step::STEP_BOOT_WAIT;
  } else if (this->state_.phase == PHASE_DONE) {
    this->step_ = Step::STEP_DONE;
  } else {
    // A restart in the middle of the power cycles: carry on with the next one
    this->go_(Step::STEP_SETTLE, 15000);
  }
}

void UBTest::on_log_(uint8_t level, const char *tag, const char *message) {
  if (strcmp(tag, "ubtest") == 0)
    return;
  State &s = this->state_;
  if (strncmp(tag, "usb_bluetooth", 13) == 0) {
    if (strstr(message, "Controller ready") != nullptr)
      s.ev_ready++;
    if (strstr(message, "Bluetooth controller removed") != nullptr)
      s.ev_removed++;
    if (strstr(message, "downloading") != nullptr)
      s.ev_download++;
    if (strstr(message, "Firmware loaded") != nullptr)
      s.ev_loaded++;
    if (strstr(message, "not downloaded") != nullptr)
      s.ev_skipped++;
  }
  if (strstr(message, "Releasing interface") != nullptr)
    s.ev_release_fail++;
  if (strstr(message, "Device close failed") != nullptr)
    s.ev_close_fail++;
  if (level > ESPHOME_LOG_LEVEL_WARN)
    return;
  if (level == ESPHOME_LOG_LEVEL_WARN) {
    s.ev_warn++;
  } else {
    s.ev_error++;
  }
  // "tag: text", without the colour codes and the "[L][tag:line]: " header
  const char *body = strstr(message, "]: ");
  body = body == nullptr ? message : body + 3;
  char text[sizeof(Message::text)];
  snprintf(text, sizeof(text), "%s: %.*s", tag, static_cast<int>(strcspn(body, "\033\r\n")), body);
  this->remember_(level, text);
}

void UBTest::remember_(uint8_t level, const char *text) {
  for (auto &m : this->state_.messages) {
    if (m.count == 0) {
      m.count = 1;
      m.level = level;
      m.phase = this->state_.phase;
      snprintf(m.text, sizeof(m.text), "%s", text);
      return;
    }
    if (strncmp(m.text, text, sizeof(m.text)) == 0) {
      m.count++;
      return;
    }
  }
}

void UBTest::save_() {
  this->pref_.save(&this->state_);
  global_preferences->sync();
}

void UBTest::go_(Step step, uint32_t delay_ms) {
  this->step_ = step;
  this->since_ = millis();
  this->delay_ = delay_ms;
}

void UBTest::power_(bool on) {
  const esp_err_t err = usb_host_lib_set_root_port_power(on);
  ESP_LOGI(TAG, "USB root port power %s: %s", on ? "on" : "off", esp_err_to_name(err));
}

void UBTest::record_ready_(bool ready, uint32_t ms) {
  if (this->state_.phase >= PHASE_DONE)
    return;
  PhaseResult &r = this->state_.result[this->state_.phase];
  r.cycles++;
  if (ready) {
    r.ready++;
    r.min_ms = r.ready == 1 ? ms : std::min(r.min_ms, ms);
    r.max_ms = std::max(r.max_ms, ms);
    const uint32_t heap = esp_get_free_heap_size();
    if (this->state_.heap_first == 0)
      this->state_.heap_first = this->state_.heap_min = heap;
    this->state_.heap_last = heap;
    this->state_.heap_min = std::min(this->state_.heap_min, heap);
    ESP_LOGI(TAG, "%s %u/%u: ready after %" PRIu32 " ms, free heap %" PRIu32, PHASE_NAMES[this->state_.phase],
             r.cycles, this->count_[this->state_.phase], ms, heap);
  } else {
    r.timeout++;
    ESP_LOGW(TAG, "%s %u/%u: NOT ready after %" PRIu32 " ms", PHASE_NAMES[this->state_.phase], r.cycles,
             this->count_[this->state_.phase], ms);
  }
}

void UBTest::next_cycle_() {
  State &s = this->state_;
  while (s.phase < PHASE_DONE && s.step >= this->count_[s.phase]) {
    s.phase++;
    s.step = 0;
  }
  if (s.phase == PHASE_DONE) {
    this->save_();
    this->go_(Step::STEP_DONE);
    return;
  }
  // Counted before it runs, so that a crash cannot repeat it for ever
  s.step++;
  this->save_();
  this->removed_before_ = s.ev_removed;
  ESP_LOGI(TAG, "Starting %s %u/%u", PHASE_NAMES[s.phase], s.step, this->count_[s.phase]);
  this->power_(false);
  this->go_(Step::STEP_OFF, s.phase == PHASE_QUICK ? 300 : 3000);
}

void UBTest::loop() {
  if (this->client_ == nullptr) {
    usb_host_client_config_t config = {};
    config.is_synchronous = false;
    config.max_num_event_msg = 32;
    config.async.client_event_callback = [](const usb_host_client_event_msg_t *, void *) {};
    if (usb_host_client_register(&config, &this->client_) != ESP_OK) {
      this->client_ = nullptr;
      return;
    }
  }
  usb_host_client_handle_events(this->client_, 0);

  State &s = this->state_;
  const uint32_t now = millis();
  const uint32_t elapsed = now - this->since_;
  const bool ready = this->bluetooth_->is_controller_ready();

  switch (this->step_) {
    case Step::STEP_BOOT_WAIT:
      if (!ready && elapsed < READY_TIMEOUT)
        return;
      s.step++;
      this->record_ready_(ready, millis());
      this->save_();
      // Other devices on the hub may still be enumerating, and a log client may want to connect
      this->go_(Step::STEP_RESTART, 12000);
      return;

    case Step::STEP_RESTART:
      if (elapsed < this->delay_)
        return;
      this->list_devices_();
      if (s.step < this->count_[PHASE_BOOT]) {
        this->save_();
        ESP_LOGI(TAG, "Restarting (%u/%u done)", s.step, this->count_[PHASE_BOOT]);
        App.safe_reboot();
        return;
      }
      this->next_cycle_();
      return;

    case Step::STEP_SETTLE:
      if (elapsed >= this->delay_)
        this->next_cycle_();
      return;

    case Step::STEP_OFF:
      if (elapsed < this->delay_)
        return;
      if (s.phase == PHASE_QUICK) {
        this->power_(true);
        this->go_(Step::STEP_QUICK_ON, 700);
        return;
      }
      if (s.phase == PHASE_REPLUG && (s.ev_removed == this->removed_before_ || ready)) {
        s.result[PHASE_REPLUG].removal_missed++;
        ESP_LOGW(TAG, "Removal not seen while the power was off");
      }
      this->ready_before_ = s.ev_ready;
      this->download_before_ = s.ev_download;
      this->loaded_before_ = s.ev_loaded;
      this->power_(true);
      this->go_(s.phase == PHASE_DOWNLOAD ? Step::STEP_WAIT_DOWNLOAD : Step::STEP_WAIT_READY);
      return;

    case Step::STEP_QUICK_ON:
      if (elapsed < this->delay_)
        return;
      this->power_(false);
      this->go_(Step::STEP_QUICK_OFF, 300);
      return;

    case Step::STEP_QUICK_OFF:
      if (elapsed < this->delay_)
        return;
      this->ready_before_ = s.ev_ready;
      this->power_(true);
      this->go_(Step::STEP_WAIT_READY);
      return;

    case Step::STEP_WAIT_DOWNLOAD: {
      if (s.ev_download != this->download_before_) {
        s.downloads_seen++;
        this->go_(Step::STEP_DOWNLOADING, CUT_AFTER[(s.step - 1) % (sizeof(CUT_AFTER) / sizeof(CUT_AFTER[0]))]);
        return;
      }
      const bool back = ready && s.ev_ready != this->ready_before_;
      if (!back && elapsed < DOWNLOAD_TIMEOUT)
        return;
      s.downloads_missing++;
      this->record_ready_(back, elapsed);
      ESP_LOGW(TAG, "No download after power on: the dongle kept its firmware or did not come back");
      // Two cycles without any download show that the root port does not unpower the dongle
      if (s.downloads_seen == 0 && s.downloads_missing >= 2)
        s.step = this->count_[PHASE_DOWNLOAD];
      this->save_();
      this->go_(Step::STEP_SETTLE, 3000);
      return;
    }

    case Step::STEP_DOWNLOADING:
      if (elapsed < this->delay_)
        return;
      if (s.ev_loaded == this->loaded_before_) {
        s.downloads_cut++;
        ESP_LOGI(TAG, "Cutting the power %" PRIu32 " ms into the download", elapsed);
      } else {
        ESP_LOGI(TAG, "The download had finished before the cut at %" PRIu32 " ms", elapsed);
      }
      // So that the counters after a crash show whether this cut was reached
      this->save_();
      this->power_(false);
      this->go_(Step::STEP_CUT_OFF, 2000);
      return;

    case Step::STEP_CUT_OFF:
      if (elapsed < this->delay_)
        return;
      this->ready_before_ = s.ev_ready;
      this->power_(true);
      this->go_(Step::STEP_WAIT_READY);
      return;

    case Step::STEP_WAIT_READY: {
      const bool back = ready && s.ev_ready != this->ready_before_;
      if (!back && elapsed < READY_TIMEOUT)
        return;
      this->record_ready_(back, elapsed);
      this->save_();
      this->go_(Step::STEP_SETTLE, 4000);
      return;
    }

    case Step::STEP_DONE:
      if (this->last_summary_ != 0 && now - this->last_summary_ < 20000)
        return;
      this->last_summary_ = now;
      this->summary_();
      if (this->summaries_++ % 3 == 0) {
        this->list_devices_();
        this->bluetooth_->dump_config();
      }
      return;
  }
}

void UBTest::summary_() {
  const State &s = this->state_;
  ESP_LOGI(TAG, "SUM run %" PRIu32 " DONE%s: boots %u, bad resets %u (last reason %u)", s.run,
           s.aborted ? " ABORTED" : "", s.boots, s.bad_resets, s.last_bad_reason);
  for (uint8_t i = 0; i < PHASE_DONE; i++) {
    const PhaseResult &r = s.result[i];
    ESP_LOGI(TAG, "SUM %s: %u of %u, ready %u, timeout %u, removal missed %u, ready after %" PRIu32 "..%" PRIu32 " ms",
             PHASE_NAMES[i], r.cycles, this->count_[i], r.ready, r.timeout, r.removal_missed, r.min_ms, r.max_ms);
  }
  ESP_LOGI(TAG, "SUM downloads after power on: seen %u, cut off %u, cycles without %u", s.downloads_seen,
           s.downloads_cut, s.downloads_missing);
  ESP_LOGI(TAG, "SUM events: ready %u, removed %u, download %u, loaded %u, skipped %u", s.ev_ready, s.ev_removed,
           s.ev_download, s.ev_loaded, s.ev_skipped);
  ESP_LOGI(TAG, "SUM release failed %u, close failed %u, warnings %u, errors %u", s.ev_release_fail,
           s.ev_close_fail, s.ev_warn, s.ev_error);
  ESP_LOGI(TAG, "SUM free heap at ready: first %" PRIu32 ", last %" PRIu32 ", lowest %" PRIu32, s.heap_first,
           s.heap_last, s.heap_min);
  if (s.failure[0] != '\0')
    ESP_LOGI(TAG, "SUM failed check: %s", s.failure);
  for (size_t i = 0; i < sizeof(s.frames) / sizeof(s.frames[0]); i++) {
    if (s.frames[i] != 0)
      ESP_LOGI(TAG, "SUM BT%u: 0x%08" PRIX32, static_cast<unsigned>(i), s.frames[i]);
  }
  for (const auto &m : s.messages) {
    if (m.count != 0)
      ESP_LOGI(TAG, "MSG x%u level %u phase %u: %s", m.count, m.level, m.phase, m.text);
  }
}

void UBTest::list_devices_() {
  uint8_t addresses[32];
  int count = 0;
  if (this->client_ == nullptr || usb_host_device_addr_list_fill(sizeof(addresses), addresses, &count) != ESP_OK)
    return;
  ESP_LOGI(TAG, "USB %d devices", count);
  for (int i = 0; i < count; i++) {
    usb_device_handle_t dev;
    if (usb_host_device_open(this->client_, addresses[i], &dev) != ESP_OK) {
      ESP_LOGI(TAG, "USB address %u: open failed", addresses[i]);
      continue;
    }
    const usb_device_desc_t *desc;
    const usb_config_desc_t *cfg;
    usb_device_info_t info;
    if (usb_host_get_device_descriptor(dev, &desc) == ESP_OK && usb_host_device_info(dev, &info) == ESP_OK &&
        usb_host_get_active_config_descriptor(dev, &cfg) == ESP_OK) {
      char manufacturer[128];
      char product[128];
      usb_host::copy_descriptor_string(info.str_desc_manufacturer, manufacturer);
      usb_host::copy_descriptor_string(info.str_desc_product, product);
      char classes[96] = "";
      size_t used = 0;
      const auto *raw = reinterpret_cast<const uint8_t *>(cfg);
      for (size_t at = 0; at + 9 <= cfg->wTotalLength && raw[at] != 0; at += raw[at]) {
        // Interface descriptor, alternate setting 0: class/subclass/protocol
        if (raw[at + 1] == 4 && raw[at + 3] == 0 && used < sizeof(classes) - 10) {
          used += snprintf(classes + used, sizeof(classes) - used, " %02X/%02X/%02X", raw[at + 5], raw[at + 6],
                           raw[at + 7]);
        }
      }
      ESP_LOGI(TAG, "USB address %u: %04X:%04X, speed %d, manufacturer '%s', product '%s', interfaces%s", addresses[i],
               desc->idVendor, desc->idProduct, static_cast<int>(info.speed), manufacturer, product, classes);
    }
    usb_host_device_close(this->client_, dev);
  }
}

}  // namespace esphome::ubtest
