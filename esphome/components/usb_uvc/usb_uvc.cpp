#include "usb_uvc.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3)

#include <cinttypes>

#include <esp_heap_caps.h>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

namespace esphome::usb_uvc {

ESPHOME_LOG_TAG(TAG, "usb_uvc");

static constexpr size_t DRIVER_TASK_STACK_SIZE = 4096;
static constexpr unsigned DRIVER_TASK_PRIORITY = 5;
static constexpr int STREAM_OPEN_TIMEOUT_MS = 2000;
static constexpr int NUMBER_OF_URBS = 3;
static constexpr size_t MAX_LOGGED_FORMATS = 24;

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
    this->mark_failed(LOG_STR("Failed to create frame queue"));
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
  }
}

void UVCCamera::dump_config() {
  ESP_LOGCONFIG(TAG,
                "USB camera '%s':\n"
                "  Device: %04X:%04X (0000 is any)\n"
                "  Format: MJPEG %ux%u at %u fps\n"
                "  Frame buffers: %u",
                LOG_STR_ARG(this->get_log_name()), this->vid_, this->pid_, this->width_, this->height_,
                this->framerate_, this->frame_buffers_);
  if (this->stream_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Streaming from address %u", this->stream_address_);
  }
}

// Driver task: only record the camera, the stream is opened on the main loop
void UVCCamera::driver_event_cb(const uvc_host_driver_event_data_t *event, void *ctx) {
  auto *self = static_cast<UVCCamera *>(ctx);
  if (event->type != UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED)
    return;
  self->connected_formats_.store(event->device_connected.frame_info_num);
  self->connected_address_.store(event->device_connected.dev_addr);
  App.wake_loop_threadsafe();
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

// Driver task: keep a frame only when the main loop asked for one; the others go straight back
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

void UVCCamera::log_formats_(uint8_t address, size_t count) {
  if (count > MAX_LOGGED_FORMATS)
    count = MAX_LOGGED_FORMATS;
  auto *list = static_cast<uvc_host_frame_info_t *>(calloc(count, sizeof(uvc_host_frame_info_t)));
  if (list == nullptr)
    return;
  size_t size = count;
  if (uvc_host_get_frame_list(address, 0, reinterpret_cast<uvc_host_frame_info_t(*)[]>(list), &size) == ESP_OK) {
    for (size_t i = 0; i < size; i++) {
      const auto &f = list[i];
      ESP_LOGI(TAG, "  %s %ux%u, default %.1f fps", LOG_STR_ARG(format_name(f.format)), f.h_res, f.v_res,
               f.default_interval != 0 ? 10000000.0f / static_cast<float>(f.default_interval) : 0.0f);
    }
  }
  free(list);
}

void UVCCamera::open_stream_(uint8_t address) {
  ESP_LOGI(TAG, "UVC camera at address %u, formats:", address);
  this->log_formats_(address, this->connected_formats_.load());

  uvc_host_stream_config_t config{};
  config.event_cb = &UVCCamera::stream_event_cb;
  config.frame_cb = &UVCCamera::frame_cb;
  config.user_ctx = this;
  config.usb.dev_addr = address;
  config.usb.vid = this->vid_;
  config.usb.pid = this->pid_;
  config.usb.uvc_stream_index = 0;
  config.vs_format.h_res = this->width_;
  config.vs_format.v_res = this->height_;
  config.vs_format.fps = this->framerate_;
  config.vs_format.format = UVC_VS_FORMAT_MJPEG;
  config.advanced.number_of_frame_buffers = this->frame_buffers_;
  config.advanced.frame_size = 0;
  config.advanced.frame_heap_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  config.advanced.number_of_urbs = NUMBER_OF_URBS;
  config.advanced.urb_size = 0;

  esp_err_t err = uvc_host_stream_open(&config, STREAM_OPEN_TIMEOUT_MS, &this->stream_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Opening MJPEG %ux%u at %u fps failed: %s", this->width_, this->height_, this->framerate_,
             esp_err_to_name(err));
    this->stream_ = nullptr;
    this->status_set_warning();
    return;
  }
  err = uvc_host_stream_start(this->stream_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Starting the stream failed: %s", esp_err_to_name(err));
    uvc_host_stream_close(this->stream_);
    this->stream_ = nullptr;
    this->status_set_warning();
    return;
  }
  this->stream_address_ = address;
  this->status_clear_warning();
  ESP_LOGI(TAG, "Streaming MJPEG %ux%u at %u fps", this->width_, this->height_, this->framerate_);
}

void UVCCamera::close_stream_() {
  // A frame still waiting in the queue is freed by the driver together with the stream
  uvc_host_frame_t *frame;
  while (xQueueReceive(this->frame_queue_, &frame, 0) == pdTRUE) {
  }
  this->frame_wanted_.store(false);
  if (this->stream_ != nullptr) {
    uvc_host_stream_close(this->stream_);
    this->stream_ = nullptr;
  }
  ESP_LOGI(TAG, "Camera at address %u disconnected (%" PRIu32 " frames sent)", this->stream_address_,
           this->frames_published_);
  this->stream_address_ = 0;
}

void UVCCamera::loop() {
  const uint32_t now = App.get_loop_component_start_time();

  // Hand the frame back once every reader has released it
  if (this->current_image_ && this->current_image_.use_count() == 2) {
    if (this->stream_ != nullptr)
      uvc_host_frame_return(this->stream_, this->current_image_->get_frame());
    this->current_image_.reset();
  }

  if (this->disconnected_.load() && !this->current_image_) {
    this->disconnected_.store(false);
    this->close_stream_();
  }

  if (this->stream_ == nullptr && !this->current_image_) {
    const uint8_t address = this->connected_address_.exchange(0);
    if (address != 0)
      this->open_stream_(address);
  }

  if (this->stream_ == nullptr)
    return;

  if (!this->current_image_) {
    uvc_host_frame_t *frame;
    if (xQueueReceive(this->frame_queue_, &frame, 0) == pdTRUE) {
      this->reusable_image_->set_frame(frame, this->pending_requesters_);
      this->current_image_ = this->reusable_image_;
      this->pending_requesters_ = 0;
      this->frames_published_++;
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
