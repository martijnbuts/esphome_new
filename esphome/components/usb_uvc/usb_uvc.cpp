#include "usb_uvc.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3) || \
    defined(USE_ESP32_VARIANT_ESP32S31) || defined(USE_ESP32_VARIANT_ESP32H4)

#include <algorithm>
#include <cinttypes>
#include <cstring>

#include <esp_heap_caps.h>
#include <memory>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

extern "C" {
extern uint16_t uvc_dbg_log[400][4];
extern volatile int uvc_dbg_count;
extern uint8_t uvc_dbg_header[64];
extern volatile int uvc_dbg_header_len;
}

namespace esphome::usb_uvc {

ESPHOME_LOG_TAG(TAG, "usb_uvc");

static constexpr uint32_t DRIVER_TASK_STACK_SIZE = 4096;
static constexpr unsigned DRIVER_TASK_PRIORITY = 5;
static constexpr uint32_t WORKER_TASK_STACK_SIZE = 6144;
static constexpr UBaseType_t WORKER_TASK_PRIORITY = 4;
// The device is connected already, so the driver need not wait for it
static constexpr int STREAM_OPEN_TIMEOUT_MS = 0;
static constexpr uint32_t OPEN_RETRY_MS = 2000;
static constexpr uint8_t MAX_OPEN_ATTEMPTS = 3;
static constexpr int NUMBER_OF_URBS = 3;
static constexpr size_t MAX_LOGGED_FORMATS = 24;
// A webcam for face recognition is two cameras in one device: color and infrared, in any order
static constexpr uint8_t MAX_CAMERAS_PER_DEVICE = 4;
static constexpr uint32_t STATS_INTERVAL_MS = 10000;

static const LogString *format_name(enum uvc_host_stream_format format) {
  switch (format) {
    case UVC_VS_FORMAT_MJPEG:
      return LOG_STR("MJPEG");
    case UVC_VS_FORMAT_YUY2:
      return LOG_STR("YUY2");
    case UVC_VS_FORMAT_H264:
      return LOG_STR("H264");
    case UVC_VS_FORMAT_H265:
      return LOG_STR("H265");
    case UVC_VS_FORMAT_GREY:
      return LOG_STR("GREY");
    case UVC_VS_FORMAT_NV12:
      return LOG_STR("NV12");
    default:
      return LOG_STR("other");
  }
}

void UVCCamera::setup() {
  this->reusable_image_ = std::make_shared<UVCImage>();
  this->frame_queue_ = xQueueCreate(1, sizeof(uvc_host_frame_t *));
  if (this->frame_queue_ == nullptr) {
    this->mark_failed(LOG_STR("Failed to create the frame queue"));
    return;
  }
  // Opening and closing a stream are control transfers that take up to seconds, so they run off the main loop
  if (!this->worker_.create(&UVCCamera::worker_task, "usb_uvc", WORKER_TASK_STACK_SIZE, this, WORKER_TASK_PRIORITY,
                            false)) {
    this->mark_failed(LOG_STR("Failed to create the worker task"));
    return;
  }
  uvc_host_driver_config_t config{};
  config.driver_task_stack_size = DRIVER_TASK_STACK_SIZE;
  config.driver_task_priority = DRIVER_TASK_PRIORITY;
  config.xCoreID = 0;
  config.create_background_task = true;
  config.event_cb = &UVCCamera::driver_event_cb;
  config.user_ctx = this;
  esp_err_t err = uvc_host_install(&config);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "uvc_host_install failed: %s", esp_err_to_name(err));
    this->mark_failed(LOG_STR("Failed to install the UVC driver"));
    return;
  }
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  this->set_interval(STATS_INTERVAL_MS, [this]() { this->log_stats_(); });
#endif
}

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
void UVCCamera::log_stats_() {
  const uint32_t frames = this->frames_published_ - this->stats_frames_;
  ESP_LOGV(TAG,
           "Last %" PRIu32 " s: %" PRIu32 " frames, average %" PRIu32 " bytes; since boot %" PRIu32
           " transfer errors, %" PRIu32 " overflows, %" PRIu32 " underflows",
           STATS_INTERVAL_MS / 1000, frames, frames != 0 ? (this->bytes_published_ - this->stats_bytes_) / frames : 0,
           this->transfer_errors_.load(), this->overflows_.load(), this->underflows_.load());
  this->stats_frames_ = this->frames_published_;
  this->stats_bytes_ = this->bytes_published_;
}
#endif

void UVCCamera::dump_config() {
  ESP_LOGCONFIG(TAG,
                "USB camera '%s':\n"
                "  Device: %04X:%04X (0000 is any)\n"
                "  Format: MJPEG %ux%u at %u fps\n"
                "  Frame buffers: %u",
                LOG_STR_ARG(this->get_log_name()), this->vid_, this->pid_, this->width_, this->height_,
                this->framerate_, this->frame_buffers_);
}

// Driver task: only record the camera; the worker opens the stream
void UVCCamera::driver_event_cb(const uvc_host_driver_event_data_t *event, void *ctx) {
  auto *self = static_cast<UVCCamera *>(ctx);
  // One event for each camera in the device; the worker goes through them itself
  if (event->type != UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED || event->device_connected.uvc_stream_index != 0)
    return;
  self->connected_address_.store(event->device_connected.dev_addr);
  xTaskNotifyGive(self->worker_.get_handle());
}

void UVCCamera::stream_event_cb(const uvc_host_stream_event_data_t *event, void *ctx) {
  auto *self = static_cast<UVCCamera *>(ctx);
  switch (event->type) {
    case UVC_HOST_TRANSFER_ERROR:
      self->transfer_errors_++;
      break;
    case UVC_HOST_DEVICE_DISCONNECTED:
      self->disconnected_.store(true);
      App.wake_loop_threadsafe();
      break;
    case UVC_HOST_FRAME_BUFFER_OVERFLOW:
      self->overflows_++;
      break;
    case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
      self->underflows_++;
      break;
    default:
      break;
  }
}

// Driver task: keep a frame only when the main loop asked for one; the others go straight back to the driver
bool UVCCamera::frame_cb(const uvc_host_frame_t *frame, void *ctx) {
  auto *self = static_cast<UVCCamera *>(ctx);
  if (!self->frame_wanted_.load() || frame->data_len == 0)
    return true;
  auto *held = const_cast<uvc_host_frame_t *>(frame);
  if (xQueueSend(self->frame_queue_, &held, 0) != pdTRUE)
    return true;
  self->frame_wanted_.store(false);
  App.wake_loop_threadsafe();
  return false;
}

void UVCCamera::worker_task(void *param) {
  auto *self = static_cast<UVCCamera *>(param);
  uint8_t retry_address = 0;
  uint8_t attempts = 0;
  while (true) {
    ulTaskNotifyTake(pdTRUE, retry_address != 0 ? pdMS_TO_TICKS(OPEN_RETRY_MS) : portMAX_DELAY);
    if (self->state_.load() == StreamState::STREAM_STATE_CLOSING) {
      self->close_stream_();
      self->state_.store(StreamState::STREAM_STATE_IDLE);
    }
    if (self->state_.load() == StreamState::STREAM_STATE_STREAMING && self->face_auth_pending_.exchange(false))
      self->apply_face_auth_();
    if (self->state_.load() == StreamState::STREAM_STATE_IDLE) {
      uint8_t address = self->connected_address_.exchange(0);
      if (address != 0) {
        attempts = 0;
      } else {
        address = retry_address;
      }
      retry_address = 0;
      if (address != 0 && self->open_stream_(address) && ++attempts < MAX_OPEN_ATTEMPTS)
        retry_address = address;
    }
  }
}

bool UVCCamera::log_formats_(uint8_t address, uint8_t index) {
  auto list = std::make_unique<uvc_host_frame_info_t[]>(MAX_LOGGED_FORMATS);
  size_t size = MAX_LOGGED_FORMATS;
  if (uvc_host_get_frame_list(address, index, reinterpret_cast<uvc_host_frame_info_t(*)[]>(list.get()), &size) !=
      ESP_OK)
    return false;
  ESP_LOGD(TAG, "Camera %u at address %u, formats:", index, address);
  for (size_t i = 0; i < size; i++) {
    const auto &f = list[i];
    ESP_LOGD(TAG, "  %s %ux%u, default %.1f fps", LOG_STR_ARG(format_name(f.format)), f.h_res, f.v_res,
             f.default_interval != 0 ? 10000000.0f / static_cast<float>(f.default_interval) : 0.0f);
  }
  return true;
}

// TEST ONLY: the worker sends it; the main loop services the USB library and cannot wait for a control transfer
void UVCCamera::set_face_auth(uint8_t flags) {
  this->face_auth_ = flags;
  this->face_auth_pending_.store(true);
  xTaskNotifyGive(this->worker_.get_handle());
}

void UVCCamera::apply_face_auth_() {
  uint8_t data[9] = {1, 3, this->face_auth_};
  esp_err_t err = uvc_host_stream_unit_ctrl(this->stream_, 4, 6, UVC_HOST_REQ_SET_CUR, data, sizeof(data));
  uint8_t cur[9]{};
  uvc_host_stream_unit_ctrl(this->stream_, 4, 6, UVC_HOST_REQ_GET_CUR, cur, sizeof(cur));
  ESP_LOGI("ir", "Face authentication mode 0x%02X: %s, now 0x%02X", this->face_auth_, esp_err_to_name(err), cur[2]);
}

// TEST ONLY
void UVCCamera::read_descriptor_(uint8_t address) {
  usb_host_client_handle_t client = nullptr;
  usb_host_client_config_t config{};
  config.max_num_event_msg = 5;
  config.async.client_event_callback = [](const usb_host_client_event_msg_t *, void *) {};
  if (usb_host_client_register(&config, &client) != ESP_OK)
    return;
  usb_device_handle_t dev = nullptr;
  if (usb_host_device_open(client, address, &dev) == ESP_OK) {
    const usb_config_desc_t *desc = nullptr;
    if (usb_host_get_active_config_descriptor(dev, &desc) == ESP_OK && desc != nullptr) {
      if (this->descriptor_ == nullptr)
        this->descriptor_ = static_cast<uint8_t *>(heap_caps_malloc(4096, MALLOC_CAP_SPIRAM));
      this->descriptor_len_ = std::min<size_t>(desc->wTotalLength, 4096);
      memcpy(this->descriptor_, desc, this->descriptor_len_);
    }
    usb_host_device_close(client, dev);
  }
  usb_host_client_handle_events(client, 0);
  usb_host_client_deregister(client);
}

void UVCCamera::add_report_(const char *name, const uint8_t *data, size_t len) {
  int n = snprintf(this->report_ + this->report_len_, sizeof(this->report_) - this->report_len_, "%s:", name);
  this->report_len_ = std::min(sizeof(this->report_) - 1, this->report_len_ + n);
  for (size_t i = 0; i < len && this->report_len_ + 4 < sizeof(this->report_); i++)
    this->report_len_ += snprintf(this->report_ + this->report_len_, 4, " %02X", data[i]);
  if (this->report_len_ + 2 < sizeof(this->report_)) {
    this->report_[this->report_len_++] = '\n';
    this->report_[this->report_len_] = 0;
  }
}

void UVCCamera::probe_extension_unit_(uvc_host_stream_hdl_t stream) {
  // MS_CAMERA_CONTROL_XU {0F3F95DC-2632-4C4E-92C9-A04782F43BC8}
  static constexpr uint8_t MS_XU[16] = {0xDC, 0x95, 0x3F, 0x0F, 0x32, 0x26, 0x4E, 0x4C,
                                        0x92, 0xC9, 0xA0, 0x47, 0x82, 0xF4, 0x3B, 0xC8};
  uint8_t unit = 0;
  esp_err_t err = uvc_host_stream_find_extension_unit(stream, MS_XU, &unit);
  this->add_report_(esp_err_to_name(err), &unit, 1);
  if (err != ESP_OK)
    return;
  static constexpr struct {
    uint8_t request;
    const char *name;
  } REQUESTS[] = {{0x86, "info"}, {0x82, "min"}, {0x83, "max"}, {0x87, "def"}, {0x81, "cur"}};
  for (uint8_t selector : {uint8_t(0x06), uint8_t(0x0A)}) {
    uint8_t data[64]{};
    err = uvc_host_stream_unit_ctrl(stream, unit, selector, static_cast<uvc_host_req_code_t>(0x85), data, 2);
    this->add_report_(selector == 6 ? "faceauth len" : "irtorch len", data, 2);
    if (err != ESP_OK)
      continue;
    const uint16_t len = std::min<uint16_t>(encode_uint16(data[1], data[0]), sizeof(data));
    for (const auto &req : REQUESTS) {
      memset(data, 0, sizeof(data));
      const uint16_t want = req.request == 0x86 ? 1 : len;
      err =
          uvc_host_stream_unit_ctrl(stream, unit, selector, static_cast<uvc_host_req_code_t>(req.request), data, want);
      this->add_report_(err == ESP_OK ? req.name : "failed", data, want);
    }
    if (selector == 6 && this->face_auth_ != 0) {
      memset(data, 0, sizeof(data));
      if (uvc_host_stream_unit_ctrl(stream, unit, selector, static_cast<uvc_host_req_code_t>(0x83), data, len) ==
          ESP_OK) {
        // The entries of GET_MAX, each with the one mode asked for
        for (size_t i = 0; i < data[0] && 1 + 8 * i + 8 <= len; i++)
          data[2 + 8 * i] = this->face_auth_;
        err = uvc_host_stream_unit_ctrl(stream, unit, selector, static_cast<uvc_host_req_code_t>(0x01), data, len);
        this->add_report_(err == ESP_OK ? "set" : esp_err_to_name(err), data, len);
        uvc_host_stream_unit_ctrl(stream, unit, selector, static_cast<uvc_host_req_code_t>(0x81), data, len);
        this->add_report_("cur after set", data, len);
      }
    }
  }
}

void UVCCamera::start_packet_log() {
  uvc_dbg_header_len = 0;
  uvc_dbg_count = 0;
}

void UVCCamera::dump_packets() {
  char line[200];
  size_t pos = 0;
  for (int i = 0; i < uvc_dbg_header_len; i++)
    pos += snprintf(line + pos, sizeof(line) - pos, "%02X ", uvc_dbg_header[i]);
  ESP_LOGI("pkt", "header of %d: %s", uvc_dbg_header_len, pos != 0 ? line : "-");
  for (int i = 0; i < uvc_dbg_count; i += 8) {
    pos = 0;
    for (int j = i; j < i + 8 && j < uvc_dbg_count; j++)
      pos += snprintf(line + pos, sizeof(line) - pos, "+%u|%u/%04X/%u ", uvc_dbg_log[j][3], uvc_dbg_log[j][0],
                      uvc_dbg_log[j][1], uvc_dbg_log[j][2]);
    ESP_LOGI("pkt", "%s", line);
  }
}

void UVCCamera::dump_report() {
  char hex[32 * 3 + 1];
  for (size_t i = 0; i < this->descriptor_len_; i += 32) {
    const size_t n = std::min<size_t>(32, this->descriptor_len_ - i);
    for (size_t j = 0; j < n; j++)
      snprintf(hex + 3 * j, 4, "%02X ", this->descriptor_[i + j]);
    ESP_LOGI("desc", "%04X %s", (unsigned) i, hex);
  }
  char *line = this->report_;
  while (line != nullptr && *line != 0) {
    char *end = strchr(line, '\n');
    ESP_LOGI("xu", "%.*s", end != nullptr ? (int) (end - line) : 200, line);
    line = end != nullptr ? end + 1 : nullptr;
  }
}

// Worker task
bool UVCCamera::open_stream_(uint8_t address) {
  this->state_.store(StreamState::STREAM_STATE_OPENING);
  this->disconnected_.store(false);
  uvc_host_stream_config_t config{};
  config.event_cb = &UVCCamera::stream_event_cb;
  config.frame_cb = &UVCCamera::frame_cb;
  config.user_ctx = this;
  config.usb.dev_addr = address;
  config.usb.vid = this->vid_;
  config.usb.pid = this->pid_;
  config.vs_format.h_res = this->width_;
  config.vs_format.v_res = this->height_;
  config.vs_format.fps = this->framerate_;
  config.vs_format.format = UVC_VS_FORMAT_MJPEG;
  config.advanced.number_of_frame_buffers = this->frame_buffers_;
  // 0 takes the frame size the camera reports for the format
  config.advanced.frame_size = 0;
  config.advanced.frame_heap_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  config.advanced.number_of_urbs = NUMBER_OF_URBS;
  config.advanced.urb_size = 0;

  this->read_descriptor_(address);
  this->report_len_ = 0;
  uvc_host_stream_hdl_t stream = nullptr;
  esp_err_t err = ESP_ERR_NOT_FOUND;
  uint8_t index = 0;
  for (; index < MAX_CAMERAS_PER_DEVICE; index++) {
    if (!this->log_formats_(address, index))
      break;
    if (this->camera_index_ >= 0 && index != this->camera_index_)
      continue;
    config.usb.uvc_stream_index = index;
    err = uvc_host_stream_open(&config, STREAM_OPEN_TIMEOUT_MS, &stream);
    if (err == ESP_ERR_NOT_FOUND && this->camera_index_ >= 0) {
      // TEST ONLY: take a format the camera has, MJPEG when it has that
      auto list = std::make_unique<uvc_host_frame_info_t[]>(MAX_LOGGED_FORMATS);
      size_t size = MAX_LOGGED_FORMATS;
      if (uvc_host_get_frame_list(address, index, reinterpret_cast<uvc_host_frame_info_t(*)[]>(list.get()), &size) ==
              ESP_OK &&
          size != 0) {
        size_t pick = 0;
        for (size_t i = 0; i < size; i++) {
          if (list[i].format == UVC_VS_FORMAT_MJPEG) {
            pick = i;
            break;
          }
        }
        config.vs_format.h_res = list[pick].h_res;
        config.vs_format.v_res = list[pick].v_res;
        config.vs_format.fps = 0;
        config.vs_format.format = list[pick].format;
        this->add_report_("fallback format", reinterpret_cast<uint8_t *>(&config.vs_format), sizeof(config.vs_format));
        err = uvc_host_stream_open(&config, STREAM_OPEN_TIMEOUT_MS, &stream);
      }
    }
    if (err != ESP_ERR_NOT_FOUND)
      break;
  }
  if (err != ESP_OK) {
    this->open_error_.store(err);
    this->state_.store(StreamState::STREAM_STATE_IDLE);
    this->enable_loop_soon_any_context();
    // The camera is gone, is not the configured one, or does not have the format
    return err != ESP_ERR_NOT_FOUND;
  }
  this->probe_extension_unit_(stream);
  err = uvc_host_stream_start(stream);
  if (err != ESP_OK) {
    uvc_host_stream_close(stream);
    this->open_error_.store(err);
    this->state_.store(StreamState::STREAM_STATE_IDLE);
    this->enable_loop_soon_any_context();
    return true;
  }
  this->stream_ = stream;
  this->state_.store(StreamState::STREAM_STATE_STREAMING);
  ESP_LOGI(TAG, "Streaming MJPEG %ux%u at %u fps from camera %u at address %u", this->width_, this->height_,
           this->framerate_, index, address);
  this->enable_loop_soon_any_context();
  return false;
}

// Worker task; the main loop holds no frame
void UVCCamera::close_stream_() {
  const esp_err_t err = uvc_host_stream_close(this->stream_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Closing the stream failed: %s", esp_err_to_name(err));
  }
  this->stream_ = nullptr;
  ESP_LOGI(TAG, "Camera disconnected; %" PRIu32 " frames sent, %" PRIu32 " transfer errors", this->frames_published_,
           this->transfer_errors_.load());
}

bool UVCCamera::encode_grey_(const uvc_host_frame_t *frame) {
  const uint32_t width = frame->vs_format.h_res, height = frame->vs_format.v_res;
  uint32_t sum = 0;
  uint8_t top = 0;
  size_t count = 0;
  for (size_t i = 0; i < frame->data_len; i += 97) {
    sum += frame->data[i];
    top = std::max(top, frame->data[i]);
    count++;
  }
  // Only a change of the light, or once a second at 30 fps
  static uint32_t last_average = 0;
  static uint32_t frame_count = 0;
  const uint32_t average = count != 0 ? sum / count : 0;
  if (average == last_average && ++frame_count % 30 != 0)
    return this->encode_grey_jpeg_(frame);
  last_average = average;
  ESP_LOGI("ir", "Frame %zu of %" PRIu32 " bytes, brightness average %" PRIu32 ", highest %u", frame->data_len,
           width * height, count != 0 ? sum / count : 0, top);
  return this->encode_grey_jpeg_(frame);
}

bool UVCCamera::encode_grey_jpeg_(const uvc_host_frame_t *frame) {
  const uint32_t width = frame->vs_format.h_res, height = frame->vs_format.v_res;
  // With the face authentication mode on, the camera sends slightly less than a full frame: fill the rest
  if (frame->data_len < width * height * 9 / 10)
    return false;
  if (frame->data_len < width * height && frame->data_buffer_len >= width * height)
    memset(frame->data + frame->data_len, 128, width * height - frame->data_len);
  if (this->encoder_ == nullptr) {
    jpeg_encode_engine_cfg_t engine{};
    engine.timeout_ms = 1000;
    if (jpeg_new_encoder_engine(&engine, &this->encoder_) != ESP_OK)
      return false;
    jpeg_encode_memory_alloc_cfg_t mem{};
    mem.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER;
    this->jpeg_ = static_cast<uint8_t *>(jpeg_alloc_encoder_mem(width * height, &mem, &this->jpeg_size_));
  }
  jpeg_encode_cfg_t config{};
  config.width = width;
  config.height = height;
  config.src_type = JPEG_ENCODE_IN_FORMAT_GRAY;
  config.sub_sample = JPEG_DOWN_SAMPLING_GRAY;
  config.image_quality = 85;
  uint32_t encoded = 0;
  const esp_err_t err = jpeg_encoder_process(this->encoder_, &config, frame->data, width * height, this->jpeg_,
                                             this->jpeg_size_, &encoded);
  if (err != ESP_OK) {
    ESP_LOGE("ir", "Encoding failed: %s", esp_err_to_name(err));
    return false;
  }
  this->reusable_image_->set_data(this->jpeg_, encoded);
  return true;
}

void UVCCamera::release_image_() {
  uvc_host_frame_return(this->stream_, this->current_image_->get_frame());
  this->current_image_.reset();
}

void UVCCamera::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  const StreamState state = this->state_.load();
  if (state != StreamState::STREAM_STATE_STREAMING) {
    // Logged here: the list of formats can fill the buffer for logs of other tasks, and the error would be dropped
    const esp_err_t err = this->open_error_.exchange(ESP_OK);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Opening MJPEG %ux%u at %u fps failed: %s", this->width_, this->height_, this->framerate_,
               esp_err_to_name(err));
      this->status_set_warning();
    }
    // The worker enables the loop again after opening a stream
    this->disable_loop();
    return;
  }

  // Hand the frame back once every reader has released it
  if (this->current_image_ && this->current_image_.use_count() == 2)
    this->release_image_();

  if (this->disconnected_.load()) {
    if (this->current_image_)
      return;
    // The driver does not close a stream that has a frame out
    this->frame_wanted_.store(false);
    uvc_host_frame_t *frame;
    if (xQueueReceive(this->frame_queue_, &frame, 0) == pdTRUE)
      uvc_host_frame_return(this->stream_, frame);
    this->state_.store(StreamState::STREAM_STATE_CLOSING);
    xTaskNotifyGive(this->worker_.get_handle());
    return;
  }

  if (!this->current_image_) {
    uvc_host_frame_t *frame;
    if (xQueueReceive(this->frame_queue_, &frame, 0) == pdTRUE) {
      this->reusable_image_->set_frame(frame, this->pending_requesters_);
      if (frame->vs_format.format == UVC_VS_FORMAT_GREY && !this->encode_grey_(frame)) {
        uvc_host_frame_return(this->stream_, frame);
        return;
      }
      this->current_image_ = this->reusable_image_;
      this->pending_requesters_ = 0;
      this->frames_published_++;
      this->bytes_published_ += frame->data_len;
      this->status_clear_warning();
      ESP_LOGV(TAG, "Frame of %zu bytes for requesters 0x%02X", frame->data_len,
               this->current_image_->get_requesters());
      for (uint8_t i = 0; i < this->listener_count_; i++)
        this->listeners_[i]->on_camera_image(this->current_image_);
      return;
    }
  }

  if (!this->has_requested_image_() && this->idle_update_interval_ != 0 &&
      now - this->last_idle_request_ >= this->idle_update_interval_) {
    this->last_idle_request_ = now;
    this->request_image(camera::IDLE);
  }

  if (this->current_image_ || this->frame_wanted_.load() || uxQueueMessagesWaiting(this->frame_queue_) != 0 ||
      !this->has_requested_image_())
    return;
  if (now - this->last_request_ < 1000U / this->framerate_)
    return;
  this->pending_requesters_ = this->single_requesters_.exchange(0) | this->stream_requesters_.load();
  this->last_request_ = now;
  this->frame_wanted_.store(true);
}

void UVCCamera::request_image(camera::CameraRequester requester) {
  this->single_requesters_ |= (1U << requester);
  App.wake_loop_threadsafe();
}

void UVCCamera::start_stream(camera::CameraRequester requester) {
  this->defer([this]() {
    for (uint8_t i = 0; i < this->listener_count_; i++)
      this->listeners_[i]->on_stream_start();
  });
  this->stream_requesters_ |= (1U << requester);
  App.wake_loop_threadsafe();
}

void UVCCamera::stop_stream(camera::CameraRequester requester) {
  this->defer([this]() {
    for (uint8_t i = 0; i < this->listener_count_; i++)
      this->listeners_[i]->on_stream_stop();
  });
  this->stream_requesters_ &= ~(1U << requester);
}

void UVCImageReader::set_image(std::shared_ptr<camera::CameraImage> image) {
  this->image_ = std::move(image);
  this->offset_ = 0;
}

size_t UVCImageReader::available() const {
  if (!this->image_)
    return 0;
  return this->image_->get_data_length() - this->offset_;
}

uint8_t *UVCImageReader::peek_data_buffer() { return this->image_->get_data_buffer() + this->offset_; }

void UVCImageReader::consume_data(size_t consumed) { this->offset_ += consumed; }

void UVCImageReader::return_image() { this->image_.reset(); }

}  // namespace esphome::usb_uvc

#endif
