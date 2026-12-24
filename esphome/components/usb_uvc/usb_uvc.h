#pragma once

#include "esphome/core/defines.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3) || \
    defined(USE_ESP32_VARIANT_ESP32S31) || defined(USE_ESP32_VARIANT_ESP32H4)

#include <atomic>
#include <memory>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "esphome/components/camera/camera.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/static_task.h"

#include "driver/jpeg_encode.h"
#include "usb/uvc_host.h"

namespace esphome::usb_uvc {

/// An MJPEG frame held from the driver; the camera hands it back once every reader has released it.
class UVCImage final : public camera::CameraImage {
 public:
  void set_frame(uvc_host_frame_t *frame, uint8_t requesters) {
    this->frame_ = frame;
    this->requesters_ = requesters;
    this->data_ = frame->data;
    this->len_ = frame->data_len;
  }
  void set_data(uint8_t *data, size_t len) {
    this->data_ = data;
    this->len_ = len;
  }
  uvc_host_frame_t *get_frame() const { return this->frame_; }
  uint8_t get_requesters() const { return this->requesters_; }

  uint8_t *get_data_buffer() override { return this->data_; }
  size_t get_data_length() override { return this->len_; }
  bool was_requested_by(camera::CameraRequester requester) const override {
    return (this->requesters_ & (1U << requester)) != 0;
  }

 protected:
  uvc_host_frame_t *frame_{nullptr};
  uint8_t *data_{nullptr};
  size_t len_{0};
  uint8_t requesters_{0};
};

class UVCImageReader final : public camera::CameraImageReader {
 public:
  void set_image(std::shared_ptr<camera::CameraImage> image) override;
  size_t available() const override;
  uint8_t *peek_data_buffer() override;
  void consume_data(size_t consumed) override;
  void return_image() override;

 protected:
  std::shared_ptr<camera::CameraImage> image_;
  size_t offset_{0};
};

/// What the worker task is doing with the stream. Only the worker moves it away from STREAMING, CLOSING and OPENING;
/// the main loop moves it from STREAMING to CLOSING.
enum class StreamState : uint8_t {
  STREAM_STATE_IDLE,
  STREAM_STATE_OPENING,
  STREAM_STATE_STREAMING,
  STREAM_STATE_CLOSING,
};

/// A USB webcam (UVC) streaming MJPEG, as a camera entity.
class UVCCamera final : public camera::Camera {
 public:
  UVCCamera(uint16_t vid, uint16_t pid, uint16_t width, uint16_t height, uint8_t framerate, uint8_t frame_buffers,
            uint32_t idle_update_interval)
      : idle_update_interval_(idle_update_interval),
        vid_(vid),
        pid_(pid),
        width_(width),
        height_(height),
        framerate_(framerate),
        frame_buffers_(frame_buffers) {}

  void set_camera_index(uint8_t index) { this->camera_index_ = index; }
  /// TEST ONLY: log the configuration descriptor and the Microsoft extension unit controls read at the last open
  void dump_report();
  void start_packet_log();
  void dump_packets();
  /// TEST ONLY: face authentication mode for the next open: 0 leaves it alone
  void set_face_auth(uint8_t flags);

  void setup() override;
  void loop() override;
  void dump_config() override;
  // After usb_host has installed the USB Host Library
  float get_setup_priority() const override { return setup_priority::BUS - 1.0f; }

  void add_listener(camera::CameraListener *listener) override {
    uint16_t capacity;
    this->listeners_ = static_cast<camera::CameraListener **>(
        callback_manager_grow(this->listeners_, this->listener_count_, capacity, sizeof(camera::CameraListener *)));
    this->listeners_[this->listener_count_++] = listener;
  }
  camera::CameraImageReader *create_image_reader() override { return new UVCImageReader(); }  // NOLINT
  void request_image(camera::CameraRequester requester) override;
  void start_stream(camera::CameraRequester requester) override;
  void stop_stream(camera::CameraRequester requester) override;

 protected:
  static void driver_event_cb(const uvc_host_driver_event_data_t *event, void *ctx);
  static void stream_event_cb(const uvc_host_stream_event_data_t *event, void *ctx);
  static bool frame_cb(const uvc_host_frame_t *frame, void *ctx);
  static void worker_task(void *param);

  /// Returns true when opening failed and is worth another attempt.
  bool open_stream_(uint8_t address);
  void close_stream_();
  /// Returns false when the device has no camera with this index.
  bool log_formats_(uint8_t address, uint8_t index);
  void release_image_();
  /// TEST ONLY: grayscale frame to JPEG; false drops the frame
  bool encode_grey_(const uvc_host_frame_t *frame);
  bool encode_grey_jpeg_(const uvc_host_frame_t *frame);
  jpeg_encoder_handle_t encoder_{nullptr};
  uint8_t *jpeg_{nullptr};
  size_t jpeg_size_{0};
  void read_descriptor_(uint8_t address);
  void probe_extension_unit_(uvc_host_stream_hdl_t stream);
  void add_report_(const char *name, const uint8_t *data, size_t len);
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  void log_stats_();
  uint32_t stats_frames_{0};
  uint32_t stats_bytes_{0};
#endif
  bool has_requested_image_() const { return this->single_requesters_ != 0 || this->stream_requesters_ != 0; }

  StaticTask worker_;
  std::shared_ptr<UVCImage> reusable_image_;
  std::shared_ptr<UVCImage> current_image_;
  camera::CameraListener **listeners_{nullptr};
  QueueHandle_t frame_queue_{nullptr};
  uvc_host_stream_hdl_t stream_{nullptr};
  uint32_t idle_update_interval_;
  uint32_t last_request_{0};
  uint32_t last_idle_request_{0};
  uint32_t frames_published_{0};
  uint32_t bytes_published_{0};
  std::atomic<uint32_t> transfer_errors_{0};
  std::atomic<uint32_t> overflows_{0};
  std::atomic<uint32_t> underflows_{0};
  /// Why the last attempt to open the stream failed, for the main loop to log
  std::atomic<esp_err_t> open_error_{ESP_OK};
  uint16_t vid_;
  uint16_t pid_;
  uint16_t width_;
  uint16_t height_;
  uint8_t framerate_;
  uint8_t frame_buffers_;
  int8_t camera_index_{-1};
  uint8_t face_auth_{0};
  std::atomic<bool> face_auth_pending_{false};
  void apply_face_auth_();
  uint8_t *descriptor_{nullptr};
  size_t descriptor_len_{0};
  char report_[2048]{};
  size_t report_len_{0};
  uint8_t listener_count_{0};
  uint8_t pending_requesters_{0};
  /// The address of a camera that arrived and is not opened yet, 0 when none is waiting
  std::atomic<uint8_t> connected_address_{0};
  std::atomic<StreamState> state_{StreamState::STREAM_STATE_IDLE};
  std::atomic<uint8_t> single_requesters_{0};
  std::atomic<uint8_t> stream_requesters_{0};
  /// Set by the main loop to ask for one frame, cleared by the frame callback when it keeps one
  std::atomic<bool> frame_wanted_{false};
  std::atomic<bool> disconnected_{false};
};

}  // namespace esphome::usb_uvc

#endif
