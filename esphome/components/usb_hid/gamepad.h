#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "esphome/core/helpers.h"

namespace esphome::usb_hid {

static constexpr size_t MAX_GAMEPAD_FIELDS = 24;
static constexpr uint8_t MAX_GAMEPAD_BUTTONS = 32;
/// Some devices have two gamepads on one plug, each with a report ID of its own
static constexpr size_t MAX_GAMEPADS_PER_INTERFACE = 2;

enum GamepadDirection : uint8_t {
  GAMEPAD_UP = 1 << 0,
  GAMEPAD_DOWN = 1 << 1,
  GAMEPAD_LEFT = 1 << 2,
  GAMEPAD_RIGHT = 1 << 3,
};

/// What a gamepad sends. HID numbers the buttons, but does not tell where they are.
struct GamepadState {
  uint32_t buttons{0};    ///< Button 1 is bit 0
  uint8_t directions{0};  ///< The direction pad, see GamepadDirection
  int8_t x{0};            ///< Left stick, from -127 (left) to 127 (right)
  int8_t y{0};            ///< From -127 (up) to 127 (down)
  int8_t right_x{0};
  int8_t right_y{0};
  bool connected{false};
  uint16_t vid{0};
  uint16_t pid{0};

  bool operator==(const GamepadState &) const = default;
};

enum class GamepadInput : uint8_t {
  GAMEPAD_INPUT_X,
  GAMEPAD_INPUT_Y,
  GAMEPAD_INPUT_Z,
  GAMEPAD_INPUT_RX,
  GAMEPAD_INPUT_RY,
  GAMEPAD_INPUT_RZ,
  GAMEPAD_INPUT_HAT,
  GAMEPAD_INPUT_DIRECTION,
  GAMEPAD_INPUT_BUTTONS,
};

/// A place in a report
struct GamepadField {
  int32_t min;
  int32_t max;
  uint16_t bit_offset;  ///< Without the report ID
  GamepadInput input;
  uint8_t bit_size;
  uint8_t report_id;  ///< 0 when the device does not use report IDs
  uint8_t first;      ///< The first button, from 0, or the direction
  uint8_t count;      ///< The number of buttons
};

using GamepadFields = StaticVector<GamepadField, MAX_GAMEPAD_FIELDS>;

/** Find the inputs of a joystick or gamepad in a report descriptor.
 *
 * @param index 1 for the second gamepad of a device with two of them
 * @return false when there is no such gamepad, or the descriptor is damaged.
 */
bool parse_gamepad_fields(std::span<const uint8_t> descriptor, GamepadFields &fields, size_t index = 0);

/// Read a report. Returns false, without a change of the state, for a report with another report ID or one that is too
/// short.
bool read_gamepad_report(const GamepadFields &fields, std::span<const uint8_t> report, GamepadState &state);

}  // namespace esphome::usb_hid
