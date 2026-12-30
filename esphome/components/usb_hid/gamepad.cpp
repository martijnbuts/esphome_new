#include "gamepad.h"

#include <algorithm>

namespace esphome::usb_hid {

static constexpr uint16_t USAGE_PAGE_DESKTOP = 0x01;
static constexpr uint16_t USAGE_PAGE_BUTTON = 0x09;
static constexpr uint32_t USAGE_JOYSTICK = (USAGE_PAGE_DESKTOP << 16) | 0x04;
static constexpr uint32_t USAGE_GAMEPAD = (USAGE_PAGE_DESKTOP << 16) | 0x05;
static constexpr uint16_t USAGE_X = 0x30;
static constexpr uint16_t USAGE_RZ = 0x35;
static constexpr uint16_t USAGE_HAT = 0x39;
static constexpr uint16_t USAGE_DPAD_UP = 0x90;
static constexpr uint16_t USAGE_DPAD_LEFT = 0x93;
static constexpr uint8_t LONG_ITEM = 0xFE;
static constexpr size_t MAX_USAGES = 32;
static constexpr size_t MAX_REPORT_IDS = 16;
static constexpr uint32_t MAX_REPORT_BITS = 8 * 1024;
static constexpr uint32_t MAX_AXIS_BITS = 16;

// Items of a report descriptor, without the two bits for their size
enum GamepadItem : uint8_t {
  GAMEPAD_ITEM_USAGE_PAGE = 0x04,
  GAMEPAD_ITEM_USAGE = 0x08,
  GAMEPAD_ITEM_LOGICAL_MIN = 0x14,
  GAMEPAD_ITEM_USAGE_MIN = 0x18,
  GAMEPAD_ITEM_LOGICAL_MAX = 0x24,
  GAMEPAD_ITEM_USAGE_MAX = 0x28,
  GAMEPAD_ITEM_REPORT_SIZE = 0x74,
  GAMEPAD_ITEM_INPUT = 0x80,
  GAMEPAD_ITEM_REPORT_ID = 0x84,
  GAMEPAD_ITEM_OUTPUT = 0x90,
  GAMEPAD_ITEM_REPORT_COUNT = 0x94,
  GAMEPAD_ITEM_COLLECTION = 0xA0,
  GAMEPAD_ITEM_PUSH = 0xA4,
  GAMEPAD_ITEM_FEATURE = 0xB0,
  GAMEPAD_ITEM_POP = 0xB4,
  GAMEPAD_ITEM_END_COLLECTION = 0xC0,
};

static constexpr uint32_t INPUT_CONSTANT = 0x01;
static constexpr uint32_t INPUT_VARIABLE = 0x02;
static constexpr uint32_t COLLECTION_APPLICATION = 0x01;

namespace {

struct GamepadGlobals {
  uint16_t usage_page{0};
  int32_t logical_min{0};
  int32_t logical_max{0};
  /// The same item, for a device that forgot that the value is signed
  uint32_t logical_max_unsigned{0};
  uint32_t report_size{0};
  uint32_t report_count{0};
  uint8_t report_id{0};
};

struct GamepadLocals {
  StaticVector<uint32_t, MAX_USAGES> usages;
  uint32_t usage_min{0};
  uint32_t usage_max{0};
};

struct GamepadReportLength {
  uint8_t report_id;
  uint32_t bits;
};

class GamepadParser {
 public:
  GamepadParser(GamepadFields &fields, size_t index) : fields_(fields), index_(index) {}

  bool parse(std::span<const uint8_t> descriptor) {
    size_t pos = 0;
    while (pos < descriptor.size()) {
      const uint8_t prefix = descriptor[pos++];
      if (prefix == LONG_ITEM) {
        if (pos == descriptor.size())
          return false;
        pos += 2 + descriptor[pos];
        continue;
      }
      const size_t size = (prefix & 0x03) == 3 ? 4 : (prefix & 0x03);
      if (descriptor.size() - pos < size)
        return false;
      uint32_t value = 0;
      for (size_t i = 0; i != size; i++)
        value |= static_cast<uint32_t>(descriptor[pos + i]) << (8 * i);
      pos += size;
      if (!this->item_(prefix & 0xFC, value, size))
        return false;
    }
    return !this->fields_.empty();
  }

 protected:
  bool item_(uint8_t item, uint32_t value, size_t size) {
    auto &globals = this->globals_;
    auto &locals = this->locals_;
    switch (item) {
      case GAMEPAD_ITEM_USAGE_PAGE:
        globals.usage_page = value;
        break;
      case GAMEPAD_ITEM_LOGICAL_MIN:
        globals.logical_min = sign_extend(value, size);
        break;
      case GAMEPAD_ITEM_LOGICAL_MAX:
        globals.logical_max = sign_extend(value, size);
        globals.logical_max_unsigned = value;
        break;
      case GAMEPAD_ITEM_REPORT_SIZE:
        globals.report_size = value;
        break;
      case GAMEPAD_ITEM_REPORT_COUNT:
        globals.report_count = value;
        break;
      case GAMEPAD_ITEM_REPORT_ID:
        globals.report_id = value;
        break;
      case GAMEPAD_ITEM_PUSH:
        this->pushed_ = globals;
        break;
      case GAMEPAD_ITEM_POP:
        globals = this->pushed_;
        break;
      case GAMEPAD_ITEM_USAGE:
        locals.usages.push_back(this->with_page_(value, size));
        break;
      case GAMEPAD_ITEM_USAGE_MIN:
        locals.usage_min = this->with_page_(value, size);
        break;
      case GAMEPAD_ITEM_USAGE_MAX:
        locals.usage_max = this->with_page_(value, size);
        break;
      case GAMEPAD_ITEM_COLLECTION:
        if (this->depth_++ == 0) {
          const uint32_t usage = locals.usages.empty() ? 0 : locals.usages[0];
          this->in_gamepad_ = value == COLLECTION_APPLICATION && (usage == USAGE_JOYSTICK || usage == USAGE_GAMEPAD);
        }
        locals = {};
        break;
      case GAMEPAD_ITEM_END_COLLECTION:
        if (this->depth_ == 0)
          return false;
        if (--this->depth_ == 0)
          this->in_gamepad_ = false;
        locals = {};
        break;
      case GAMEPAD_ITEM_INPUT: {
        const bool ok = this->input_(value);
        locals = {};
        return ok;
      }
      case GAMEPAD_ITEM_OUTPUT:
      case GAMEPAD_ITEM_FEATURE:
        locals = {};
        break;
      default:
        break;
    }
    return true;
  }

  bool input_(uint32_t flags) {
    const auto &globals = this->globals_;
    uint32_t *bits = this->report_bits_(globals.report_id);
    if (bits == nullptr || globals.report_size > 32 || globals.report_count > MAX_REPORT_BITS)
      return false;
    const uint32_t start = *bits;
    *bits += globals.report_size * globals.report_count;
    if (*bits > MAX_REPORT_BITS)
      return false;
    if (!this->in_gamepad_ || (flags & INPUT_CONSTANT) != 0 || (flags & INPUT_VARIABLE) == 0)
      return true;
    // The second gamepad of a device has another report ID
    if (std::find(this->report_ids_.begin(), this->report_ids_.end(), globals.report_id) == this->report_ids_.end())
      this->report_ids_.push_back(globals.report_id);
    if (this->report_ids_.size() <= this->index_ || this->report_ids_[this->index_] != globals.report_id)
      return true;
    for (uint32_t i = 0; i != globals.report_count; i++)
      this->add_(start + i * globals.report_size, this->usage_(i));
    return true;
  }

  void add_(uint32_t bit_offset, uint32_t usage) {
    const auto &globals = this->globals_;
    const uint16_t page = usage >> 16;
    const uint16_t id = usage;
    GamepadField field{
        .min = globals.logical_min,
        .max = globals.logical_max < globals.logical_min ? static_cast<int32_t>(globals.logical_max_unsigned)
                                                         : globals.logical_max,
        .bit_offset = static_cast<uint16_t>(bit_offset),
        .input = GamepadInput::GAMEPAD_INPUT_BUTTONS,
        .bit_size = static_cast<uint8_t>(globals.report_size),
        .report_id = globals.report_id,
        .first = 0,
        .count = 1,
    };
    if (page == USAGE_PAGE_BUTTON) {
      if (globals.report_size != 1 || id == 0 || id > MAX_GAMEPAD_BUTTONS)
        return;
      field.first = id - 1;
      if (!this->fields_.empty()) {
        auto &last = this->fields_[this->fields_.size() - 1];
        if (last.input == GamepadInput::GAMEPAD_INPUT_BUTTONS && last.first + last.count == field.first &&
            last.bit_offset + last.count == field.bit_offset) {
          last.count++;
          return;
        }
      }
    } else if (page == USAGE_PAGE_DESKTOP && id >= USAGE_X && id <= USAGE_RZ) {
      if (globals.report_size < 2 || globals.report_size > MAX_AXIS_BITS || field.max <= field.min)
        return;
      field.input = static_cast<GamepadInput>(id - USAGE_X);
      // Cheap gamepads name an axis more than once, and only the last one moves
      for (auto &known : this->fields_) {
        if (known.input == field.input) {
          known = field;
          return;
        }
      }
    } else if (page == USAGE_PAGE_DESKTOP && id == USAGE_HAT) {
      field.input = GamepadInput::GAMEPAD_INPUT_HAT;
    } else if (page == USAGE_PAGE_DESKTOP && id >= USAGE_DPAD_UP && id <= USAGE_DPAD_LEFT) {
      static constexpr uint8_t DIRECTIONS[] = {GAMEPAD_UP, GAMEPAD_DOWN, GAMEPAD_RIGHT, GAMEPAD_LEFT};
      field.input = GamepadInput::GAMEPAD_INPUT_DIRECTION;
      field.first = DIRECTIONS[id - USAGE_DPAD_UP];
    } else {
      return;
    }
    this->fields_.push_back(field);
  }

  /// The usage of a variable: from the list, or else from the range. The last one of a list counts for the rest.
  uint32_t usage_(uint32_t index) const {
    const auto &locals = this->locals_;
    if (index < locals.usages.size())
      return locals.usages[index];
    if (locals.usage_max == 0)
      return locals.usages.empty() ? 0 : locals.usages[locals.usages.size() - 1];
    const uint32_t usage = locals.usage_min + index - locals.usages.size();
    return usage <= locals.usage_max ? usage : 0;
  }

  uint32_t *report_bits_(uint8_t report_id) {
    for (auto &length : this->lengths_) {
      if (length.report_id == report_id)
        return &length.bits;
    }
    if (this->lengths_.size() == MAX_REPORT_IDS)
      return nullptr;
    this->lengths_.push_back({.report_id = report_id, .bits = 0});
    return &this->lengths_[this->lengths_.size() - 1].bits;
  }

  /// A usage of 4 bytes has its page in the upper half
  uint32_t with_page_(uint32_t usage, size_t size) const {
    return size == 4 ? usage : (static_cast<uint32_t>(this->globals_.usage_page) << 16) | usage;
  }

  static int32_t sign_extend(uint32_t value, size_t size) {
    if (size == 1)
      return static_cast<int8_t>(value);
    return size == 2 ? static_cast<int16_t>(value) : static_cast<int32_t>(value);
  }

  GamepadFields &fields_;
  GamepadGlobals globals_;
  GamepadGlobals pushed_;
  GamepadLocals locals_;
  StaticVector<GamepadReportLength, MAX_REPORT_IDS> lengths_;
  StaticVector<uint8_t, MAX_REPORT_IDS> report_ids_;
  uint32_t depth_{0};
  size_t index_;
  bool in_gamepad_{false};
};

}  // namespace

bool parse_gamepad_fields(std::span<const uint8_t> descriptor, GamepadFields &fields, size_t index) {
  fields.clear();
  return GamepadParser(fields, index).parse(descriptor);
}

/// Whether the report is long enough for the value
static bool read_bits(std::span<const uint8_t> report, uint32_t offset, uint8_t size, uint32_t &value) {
  if (offset + size > report.size() * 8)
    return false;
  value = 0;
  for (uint8_t i = 0; i != size; i++) {
    const uint32_t bit = offset + i;
    value |= ((report[bit / 8] >> (bit % 8)) & 1U) << i;
  }
  return true;
}

static int8_t scale_axis(int32_t value, int32_t min, int32_t max) {
  value = std::clamp(value, min, max);
  const int64_t range = static_cast<int64_t>(max) - min;
  return static_cast<int8_t>(((static_cast<int64_t>(value) - min) * 254 + range / 2) / range - 127);
}

static uint8_t hat_directions(int32_t value, int32_t min, int32_t max) {
  static constexpr uint8_t EIGHT[] = {
      GAMEPAD_UP,   GAMEPAD_UP | GAMEPAD_RIGHT,  GAMEPAD_RIGHT, GAMEPAD_DOWN | GAMEPAD_RIGHT,
      GAMEPAD_DOWN, GAMEPAD_DOWN | GAMEPAD_LEFT, GAMEPAD_LEFT,  GAMEPAD_UP | GAMEPAD_LEFT,
  };
  // Any value outside the range means that it is not pressed
  if (value < min || value > max)
    return 0;
  const uint32_t step = max - min == 3 ? 2 : 1;
  const uint32_t index = static_cast<uint32_t>(value - min) * step;
  return index < 8 ? EIGHT[index] : 0;
}

bool read_gamepad_report(const GamepadFields &fields, std::span<const uint8_t> report, GamepadState &result) {
  if (fields.empty())
    return false;
  if (const uint8_t report_id = fields[0].report_id; report_id != 0) {
    if (report.empty() || report[0] != report_id)
      return false;
    report = report.subspan(1);
  }
  bool has_z = false;
  bool has_rz = false;
  for (const auto &field : fields) {
    has_z |= field.input == GamepadInput::GAMEPAD_INPUT_Z;
    has_rz |= field.input == GamepadInput::GAMEPAD_INPUT_RZ;
  }
  GamepadState state = result;
  uint8_t directions = 0;
  for (const auto &field : fields) {
    uint32_t raw;
    if (field.input == GamepadInput::GAMEPAD_INPUT_BUTTONS) {
      for (uint8_t i = 0; i != field.count; i++) {
        if (!read_bits(report, field.bit_offset + i, 1, raw))
          return false;
        const uint32_t bit = 1UL << (field.first + i);
        state.buttons = raw != 0 ? state.buttons | bit : state.buttons & ~bit;
      }
      continue;
    }
    if (!read_bits(report, field.bit_offset, field.bit_size, raw))
      return false;
    auto value = static_cast<int32_t>(raw);
    if (field.min < 0 && field.bit_size < 32 && (raw >> (field.bit_size - 1)) != 0)
      value -= static_cast<int32_t>(1UL << field.bit_size);
    switch (field.input) {
      case GamepadInput::GAMEPAD_INPUT_X:
        state.x = scale_axis(value, field.min, field.max);
        break;
      case GamepadInput::GAMEPAD_INPUT_Y:
        state.y = scale_axis(value, field.min, field.max);
        break;
      // The right stick is Z and Rz, or Rx and Ry when Z and Rz are the triggers
      case GamepadInput::GAMEPAD_INPUT_Z:
        if (has_rz)
          state.right_x = scale_axis(value, field.min, field.max);
        break;
      case GamepadInput::GAMEPAD_INPUT_RZ:
        if (has_z)
          state.right_y = scale_axis(value, field.min, field.max);
        break;
      case GamepadInput::GAMEPAD_INPUT_RX:
        if (!has_z || !has_rz)
          state.right_x = scale_axis(value, field.min, field.max);
        break;
      case GamepadInput::GAMEPAD_INPUT_RY:
        if (!has_z || !has_rz)
          state.right_y = scale_axis(value, field.min, field.max);
        break;
      case GamepadInput::GAMEPAD_INPUT_HAT:
        directions |= hat_directions(value, field.min, field.max);
        break;
      case GamepadInput::GAMEPAD_INPUT_DIRECTION:
        if (raw != 0)
          directions |= field.first;
        break;
      default:
        break;
    }
  }
  state.directions = directions;
  result = state;
  return true;
}

}  // namespace esphome::usb_hid
