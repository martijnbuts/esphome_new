#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

// Reports of Xbox controllers. The formats follow the xpad driver of Linux; adapted from the usb_hid component of
// p1ngb4ck (https://github.com/p1ngb4ck/esphome).
namespace esphome::usb_xbox {

enum class Button : uint8_t {
  BUTTON_A,
  BUTTON_B,
  BUTTON_X,
  BUTTON_Y,
  BUTTON_LEFT_BUMPER,
  BUTTON_RIGHT_BUMPER,
  /// Back on the Xbox 360
  BUTTON_VIEW,
  /// Start on the Xbox 360
  BUTTON_MENU,
  BUTTON_LEFT_STICK,
  BUTTON_RIGHT_STICK,
  BUTTON_XBOX,
  BUTTON_UP,
  BUTTON_DOWN,
  BUTTON_LEFT,
  BUTTON_RIGHT,
};
static constexpr size_t BUTTON_COUNT = 15;

/// Sticks are -32768 to 32767, right and down positive; triggers are 0 to 1023.
enum class Axis : uint8_t {
  AXIS_LEFT_X,
  AXIS_LEFT_Y,
  AXIS_RIGHT_X,
  AXIS_RIGHT_Y,
  AXIS_LEFT_TRIGGER,
  AXIS_RIGHT_TRIGGER,
};
static constexpr size_t AXIS_COUNT = 6;

struct ControllerState {
  std::array<int16_t, AXIS_COUNT> axes{};
  /// One bit for each Button
  uint16_t buttons{0};
};

/// Both return false for a report that does not hold the state of the controls.
bool parse_xbox_360(const uint8_t *data, size_t length, ControllerState &state);
/// The Xbox button has a report of its own, so its bit in `state` is kept.
bool parse_xbox_one(const uint8_t *data, size_t length, ControllerState &state);

}  // namespace esphome::usb_xbox
