#include "uac_sim.h"
#include <mutex>
#include <vector>
#include "esphome/core/helpers.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "usb/uac_host.h"

namespace esphome::uac_sim {
static const char *const TAG = "uac_sim";

struct Dev {
  bool present;
  bool right;
  bool rx;
  uint8_t addr;
  int fail_open;
  int fail_close;
};
struct Handle {
  int dev{-1};
  // The connected device this handle was opened for; the slot in devs[] can be reused by a later one.
  Dev info{};
  bool started{false};
  uac_host_device_event_cb_t cb;
  void *arg;
};
static constexpr int N = 6;
static Dev devs[N];
static Handle handles[8];
static std::mutex mtx;
static uac_host_driver_event_cb_t drv_cb;
static void *drv_arg;
static uint8_t next_addr = 1;
static int opens, closes, close_errors, open_errors, bad_calls;

static Handle *find(uac_host_device_handle_t h) {
  auto *p = reinterpret_cast<Handle *>(h);
  if (p < handles || p >= handles + 8 || p->dev < 0) {
    bad_calls++;
    return nullptr;
  }
  return p;
}
static void connect(int i, bool right, bool rx, int fail_open, int fail_close) {
  uint8_t addr;
  {
    std::lock_guard<std::mutex> l(mtx);
    addr = next_addr++;
    if (next_addr > 120)
      next_addr = 1;
    devs[i] = {true, right, rx, addr, fail_open, fail_close};
  }
  drv_cb(addr, 1, rx ? UAC_HOST_DRIVER_EVENT_RX_CONNECTED : UAC_HOST_DRIVER_EVENT_TX_CONNECTED, drv_arg);
}
static void disconnect(int i) {
  Handle *lost = nullptr;
  uac_host_device_event_cb_t cb = nullptr;
  void *arg = nullptr;
  {
    std::lock_guard<std::mutex> l(mtx);
    if (!devs[i].present)
      return;
    devs[i].present = false;
    for (auto &h : handles) {
      if (h.dev == i && h.info.addr == devs[i].addr) {
        lost = &h;
        cb = h.cb;
        arg = h.arg;
      }
    }
  }
  if (lost != nullptr)
    cb(reinterpret_cast<uac_host_device_handle_t>(lost), UAC_HOST_DRIVER_EVENT_DISCONNECTED, arg);
}
static int open_count(bool right_only) {
  std::lock_guard<std::mutex> l(mtx);
  int n = 0;
  for (auto &h : handles)
    n += h.dev >= 0 && (!right_only || (h.info.right && devs[h.dev].present && devs[h.dev].addr == h.info.addr));
  return n;
}

struct CaseDev {
  bool right;
  int fail_open;
  int fail_close;
  uint32_t at;
  uint32_t gone;  // 0 stays
};
struct Case {
  const char *name;
  std::vector<CaseDev> devs;
  bool expect_right;
  int expect_leak;
};
static const std::vector<Case> CASES = {
    {"other, then right", {{false, 0, 0, 0, 0}, {true, 0, 0, 0, 0}}, true, 0},
    {"close of other fails 1x, right waits", {{false, 0, 1, 0, 0}, {true, 0, 0, 0, 0}}, true, 0},
    {"close of other fails 4x, right waits", {{false, 0, 4, 0, 0}, {true, 0, 0, 0, 0}}, true, 0},
    {"close of other always fails, right waits", {{false, 0, 1000, 0, 0}, {true, 0, 0, 0, 0}}, true, 1},
    {"close of other fails 1x, no right", {{false, 0, 1, 0, 0}}, false, 0},
    {"close of other fails 2x, right connects meanwhile", {{false, 0, 2, 0, 0}, {true, 0, 0, 300, 0}}, true, 0},
    {"close of other fails 2x, it is unplugged meanwhile", {{false, 0, 2, 0, 300}, {true, 0, 0, 0, 0}}, true, 0},
    {"right open fails 1x, other open fails 1x", {{true, 1, 0, 0, 0}, {false, 1, 0, 0, 0}}, true, 0},
    {"other open fails 1x, right open fails 1x", {{false, 1, 0, 0, 0}, {true, 1, 0, 0, 0}}, true, 0},
    {"right and two others fail open 1x", {{true, 1, 0, 0, 0}, {false, 1, 0, 0, 0}, {false, 1, 0, 0, 0}}, true, 0},
    {"right open fails 1x, close of other fails 1x", {{true, 1, 0, 0, 0}, {false, 0, 1, 0, 0}}, true, 0},
    {"right open fails 1x, other connects before retry, close fails 2x",
     {{true, 1, 0, 0, 0}, {false, 0, 2, 200, 0}}, true, 0},
    {"right alone, open fails 1x", {{true, 1, 0, 0, 0}}, true, 0},
};
static constexpr int REPS = 5;
static constexpr int SOAK = 40;

void UacSim::setup() { ESP_LOGI(TAG, "ready"); }

void UacSim::begin_() {
  {
    std::lock_guard<std::mutex> l(mtx);
    for (auto &h : handles)
      h.dev = -1;
    for (auto &d : devs)
      d.present = false;
    opens = closes = close_errors = open_errors = bad_calls = 0;
  }
  this->t0_ = millis();
  this->good_since_ = 0;
  this->step_ = 0;
}

void UacSim::finish_(bool ok) {
  this->pass_ += ok;
  if (!ok)
    ESP_LOGW(TAG, "  failed: opens %d (%d errors) closes %d (%d errors) open now %d", opens, open_errors, closes,
             close_errors, open_count(false));
}

void UacSim::loop() {
  const int total = CASES.size() * 2;
  if (this->case_ < this->first_case_)
    this->case_ = this->first_case_;
  if (this->phase_ == 0)
    return;
  const uint32_t now = millis();
  if (this->case_ < total) {
    const Case &c = CASES[this->case_ / 2];
    const bool rx = this->case_ & 1;
    if (this->phase_ == 1) {
      this->begin_();
      if (rx && this->rep_ == 0)
        this->mic_->start();
      this->phase_ = 2;
      return;
    }
    const uint32_t t = now - this->t0_;
    if (this->phase_ == 2) {
      for (size_t i = 0; i < c.devs.size(); i++) {
        if (!(this->step_ & (1 << i)) && t >= c.devs[i].at) {
          this->step_ |= 1 << i;
          connect(i, c.devs[i].right, rx, c.devs[i].fail_open, c.devs[i].fail_close);
        }
        if (c.devs[i].gone && !(this->step_ & (256 << i)) && t >= c.devs[i].gone) {
          this->step_ |= 256 << i;
          disconnect(i);
        }
      }
      const bool good = t > 700 && open_count(false) == c.expect_right + c.expect_leak &&
                        open_count(true) == c.expect_right && opens > 0;
      if (!good)
        this->good_since_ = 0;
      else if (this->good_since_ == 0)
        this->good_since_ = now;
      if ((good && now - this->good_since_ > 1200) || t > 9000) {
        this->finish_(good && bad_calls == 0);
        for (int i = 0; i < N; i++)
          disconnect(i);
        this->phase_ = 3;
        this->t0_ = now;
      }
      return;
    }
    // Everything is unplugged; the rest must be closed.
    if ((t > 300 && open_count(false) <= c.expect_leak) || t > 4000) {
      if (open_count(false) > c.expect_leak)
        ESP_LOGW(TAG, "  not closed after unplug: %d", open_count(false));
      if (++this->rep_ == REPS) {
        ESP_LOGI(TAG, "RESULT %s | %s | %d/%d", rx ? "mic" : "speaker", c.name, this->pass_, REPS);
        this->rep_ = this->pass_ = 0;
        if (rx)
          this->mic_->stop();
        this->case_++;
      }
      this->phase_ = 1;
    }
    return;
  }
  // Random soak on the speaker, then the microphone.
  const bool rx = this->case_ == total + 1;
  if (this->phase_ == 1) {
    this->begin_();
    if (rx && this->rep_ == 0)
      this->mic_->start();
    this->phase_ = 2;
    return;
  }
  const uint32_t t = now - this->t0_;
  if (this->phase_ == 2) {
    if (t < 60)
      return;
    this->t0_ = now - random_uint32() % 50;
    const int i = random_uint32() % N;
    if (devs[i].present) {
      disconnect(i);
    } else {
      connect(i, random_uint32() % 3 == 0, rx, random_uint32() % 3 == 0, random_uint32() % 4);
    }
    if (++this->step_ == 25) {
      for (int k = 0; k < N; k++)
        disconnect(k);
      this->phase_ = 3;
      this->t0_ = now;
    }
    return;
  }
  if (this->phase_ == 3) {
    if (t < 4000 && open_count(false) != 0)
      return;
    if (t < 1500)
      return;
    this->good_since_ = open_count(false);
    connect(0, true, rx, 0, 0);
    this->phase_ = 4;
    this->t0_ = now;
    return;
  }
  if (this->phase_ != 4 || t < 1200)
    return;
  const bool ok = this->good_since_ == 0 && open_count(false) == 1 && open_count(true) == 1 && bad_calls == 0;
  this->finish_(ok);
  disconnect(0);
  this->max_closes_ += close_errors;
  this->phase_ = 5;
  if (++this->rep_ == SOAK) {
    ESP_LOGI(TAG, "RESULT %s | random soak | %d/%d (%d failed closes)", rx ? "mic" : "speaker", this->pass_, SOAK,
             this->max_closes_);
    this->rep_ = this->pass_ = this->max_closes_ = 0;
    if (rx)
      this->mic_->stop();
    if (++this->case_ == total + 2) {
      ESP_LOGI(TAG, "RESULT done, free heap %u", (unsigned) esp_get_free_heap_size());
      this->phase_ = 0;
      return;
    }
  }
  this->set_timeout(700, [this]() { this->phase_ = 1; });
}
}  // namespace esphome::uac_sim

using namespace esphome::uac_sim;
extern "C" {
esp_err_t __wrap_uac_host_install(const uac_host_driver_config_t *c) {
  drv_cb = c->callback;
  drv_arg = c->callback_arg;
  return ESP_OK;
}
esp_err_t __wrap_uac_host_uninstall() { return ESP_OK; }
esp_err_t __wrap_uac_host_device_open(const uac_host_device_config_t *c, uac_host_device_handle_t *out) {
  vTaskDelay(pdMS_TO_TICKS(40));
  std::lock_guard<std::mutex> l(mtx);
  opens++;
  for (int i = 0; i < N; i++) {
    if (!devs[i].present || devs[i].addr != c->addr)
      continue;
    if (devs[i].fail_open > 0) {
      devs[i].fail_open--;
      open_errors++;
      return ESP_ERR_NO_MEM;
    }
    for (auto &h : handles) {
      if (h.dev == i && h.info.addr == c->addr) {
        // The interface is still held by an earlier open.
        open_errors++;
        return ESP_ERR_INVALID_STATE;
      }
    }
    for (auto &h : handles) {
      if (h.dev < 0) {
        h = {i, devs[i], false, c->callback, c->callback_arg};
        *out = reinterpret_cast<uac_host_device_handle_t>(&h);
        return ESP_OK;
      }
    }
  }
  open_errors++;
  return ESP_ERR_NOT_FOUND;
}
esp_err_t __wrap_uac_host_device_close(uac_host_device_handle_t h) {
  vTaskDelay(pdMS_TO_TICKS(5));
  std::lock_guard<std::mutex> l(mtx);
  auto *p = find(h);
  if (p == nullptr)
    return ESP_ERR_INVALID_ARG;
  closes++;
  if (p->info.fail_close > 0) {
    p->info.fail_close--;
    close_errors++;
    return ESP_ERR_TIMEOUT;
  }
  p->dev = -1;
  return ESP_OK;
}
esp_err_t __wrap_uac_host_get_device_info(uac_host_device_handle_t h, uac_host_dev_info_t *info) {
  std::lock_guard<std::mutex> l(mtx);
  auto *p = find(h);
  if (p == nullptr)
    return ESP_ERR_INVALID_ARG;
  const Dev &d = p->info;
  *info = {};
  info->type = d.rx ? UAC_STREAM_RX : UAC_STREAM_TX;
  info->iface_num = 1;
  info->iface_alt_num = 1;
  info->addr = d.addr;
  info->VID = d.right ? 0x1111 : 0x3333;
  info->PID = d.right ? 0x2222 : 0x4444;
  return ESP_OK;
}
esp_err_t __wrap_uac_host_get_device_alt_param(uac_host_device_handle_t h, uint8_t, uac_host_dev_alt_param_t *a) {
  *a = {};
  a->format = 1;
  a->channels = 2;
  a->subframe_size = 2;
  a->bit_resolution = 16;
  a->sample_freq_type = 1;
  a->sample_freq[0] = 48000;
  return ESP_OK;
}
esp_err_t __wrap_uac_host_device_start(uac_host_device_handle_t h, const uac_host_stream_config_t *) {
  std::lock_guard<std::mutex> l(mtx);
  auto *p = find(h);
  if (p == nullptr)
    return ESP_ERR_INVALID_STATE;
  p->started = true;
  return ESP_OK;
}
esp_err_t __wrap_uac_host_device_stop(uac_host_device_handle_t) { return ESP_OK; }
esp_err_t __wrap_uac_host_device_suspend(uac_host_device_handle_t) { return ESP_OK; }
esp_err_t __wrap_uac_host_device_resume(uac_host_device_handle_t) { return ESP_OK; }
esp_err_t __wrap_uac_host_device_read(uac_host_device_handle_t, uint8_t *d, uint32_t n, uint32_t *got, uint32_t) {
  vTaskDelay(pdMS_TO_TICKS(10));
  *got = n < 1920 ? n : 1920;
  memset(d, 0, *got);
  return ESP_OK;
}
esp_err_t __wrap_uac_host_device_write(uac_host_device_handle_t, uint8_t *, uint32_t, uint32_t) { return ESP_OK; }
esp_err_t __wrap_uac_host_device_set_mute(uac_host_device_handle_t, bool) { return ESP_OK; }
esp_err_t __wrap_uac_host_device_set_volume(uac_host_device_handle_t, uint8_t) { return ESP_OK; }
}
