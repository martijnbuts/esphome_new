#include "media_keys.h"

namespace esphome::usb_hid {

static constexpr uint16_t USAGE_PAGE_KEYBOARD = 0x07;
static constexpr uint16_t USAGE_PAGE_CONSUMER = 0x0C;
static constexpr uint32_t USAGE_LEFT_CONTROL = (USAGE_PAGE_KEYBOARD << 16) | 0xE0;
static constexpr uint32_t USAGE_NO_KEY = USAGE_PAGE_KEYBOARD << 16;
static constexpr uint8_t LONG_ITEM = 0xFE;
static constexpr size_t MAX_USAGES = 32;
static constexpr size_t MAX_REPORT_IDS = 16;
/// Longer reports do not exist; a damaged descriptor can ask for them
static constexpr uint32_t MAX_REPORT_BITS = 8 * 1024;

// Items of a report descriptor, without the two bits for their size
enum HIDItem : uint8_t {
  HID_ITEM_USAGE_PAGE = 0x04,
  HID_ITEM_USAGE = 0x08,
  HID_ITEM_LOGICAL_MIN = 0x14,
  HID_ITEM_USAGE_MIN = 0x18,
  HID_ITEM_LOGICAL_MAX = 0x24,
  HID_ITEM_USAGE_MAX = 0x28,
  HID_ITEM_REPORT_SIZE = 0x74,
  HID_ITEM_INPUT = 0x80,
  HID_ITEM_REPORT_ID = 0x84,
  HID_ITEM_OUTPUT = 0x90,
  HID_ITEM_REPORT_COUNT = 0x94,
  HID_ITEM_COLLECTION = 0xA0,
  HID_ITEM_PUSH = 0xA4,
  HID_ITEM_FEATURE = 0xB0,
  HID_ITEM_POP = 0xB4,
  HID_ITEM_END_COLLECTION = 0xC0,
};

static constexpr uint32_t INPUT_CONSTANT = 0x01;
static constexpr uint32_t INPUT_VARIABLE = 0x02;

namespace {

struct Globals {
  uint16_t usage_page{0};
  int32_t logical_min{0};
  int32_t logical_max{0};
  /// The same item, for a device that forgot that the value is signed
  uint32_t logical_max_unsigned{0};
  uint32_t report_size{0};
  uint32_t report_count{0};
  uint8_t report_id{0};
};

struct Locals {
  StaticVector<uint32_t, MAX_USAGES> usages;
  uint32_t usage_min{0};
  uint32_t usage_max{0};
};

struct ReportLength {
  uint8_t report_id;
  uint32_t bits;
};

class MediaFieldParser {
 public:
  explicit MediaFieldParser(StaticVector<MediaField, MAX_MEDIA_FIELDS> &fields) : fields_(fields) {}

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
    return true;
  }

  bool sends_boot_reports() const {
    return this->boot_modifiers_ && this->boot_keys_ && this->lengths_.size() == 1 && this->lengths_[0].report_id == 0;
  }

 protected:
  bool item_(uint8_t item, uint32_t value, size_t size) {
    auto &globals = this->globals_;
    auto &locals = this->locals_;
    switch (item) {
      case HID_ITEM_USAGE_PAGE:
        globals.usage_page = value;
        break;
      case HID_ITEM_LOGICAL_MIN:
        globals.logical_min = sign_extend_(value, size);
        break;
      case HID_ITEM_LOGICAL_MAX:
        globals.logical_max = sign_extend_(value, size);
        globals.logical_max_unsigned = value;
        break;
      case HID_ITEM_REPORT_SIZE:
        globals.report_size = value;
        break;
      case HID_ITEM_REPORT_COUNT:
        globals.report_count = value;
        break;
      case HID_ITEM_REPORT_ID:
        globals.report_id = value;
        break;
      case HID_ITEM_PUSH:
        this->pushed_ = globals;
        break;
      case HID_ITEM_POP:
        globals = this->pushed_;
        break;
      case HID_ITEM_USAGE:
        locals.usages.push_back(this->with_page_(value, size));
        break;
      case HID_ITEM_USAGE_MIN:
        locals.usage_min = this->with_page_(value, size);
        break;
      case HID_ITEM_USAGE_MAX:
        locals.usage_max = this->with_page_(value, size);
        break;
      case HID_ITEM_INPUT: {
        const bool ok = this->input_(value);
        locals = {};
        return ok;
      }
      case HID_ITEM_OUTPUT:
      case HID_ITEM_FEATURE:
      case HID_ITEM_COLLECTION:
      case HID_ITEM_END_COLLECTION:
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
    if ((flags & INPUT_CONSTANT) != 0)
      return true;
    const bool variable = (flags & INPUT_VARIABLE) != 0;
    // Eight modifiers, a reserved byte and six key codes
    if (variable && start == 0 && globals.report_size == 1 && globals.report_count == 8 &&
        this->locals_.usage_min == USAGE_LEFT_CONTROL)
      this->boot_modifiers_ = true;
    if (!variable && start == 16 && globals.report_size == 8 && globals.report_count == 6 && globals.logical_min == 0 &&
        this->locals_.usage_min == USAGE_NO_KEY)
      this->boot_keys_ = true;
    return variable ? this->variable_(start) : this->array_(start);
  }

  /// One bit for each key
  bool variable_(uint32_t start) {
    if (this->globals_.report_size != 1)
      return true;
    for (uint32_t i = 0; i != this->globals_.report_count; i++) {
      const uint32_t usage = this->usage_(i);
      if (is_media_key_(usage) && !this->add_(start + i, usage, 1, 1))
        return false;
    }
    return true;
  }

  /// Each place holds the number of a key
  bool array_(uint32_t start) {
    const auto &globals = this->globals_;
    const uint32_t usage = this->locals_.usage_min;
    if (globals.report_size > 16 || (usage >> 16) != USAGE_PAGE_CONSUMER || this->locals_.usage_max < usage)
      return true;
    const uint32_t first = std::max<int32_t>(globals.logical_min, 0);
    const uint32_t logical_max =
        globals.logical_max < globals.logical_min ? globals.logical_max_unsigned : globals.logical_max;
    const uint32_t last = std::min({logical_max, first + this->locals_.usage_max - usage, uint32_t{0xFFFF}});
    if (first > last)
      return true;
    for (uint32_t i = 0; i != globals.report_count; i++) {
      if (!this->add_(start + i * globals.report_size, usage, first, last))
        return false;
    }
    return true;
  }

  bool add_(uint32_t bit_offset, uint32_t usage, uint16_t first, uint16_t last) {
    if (this->fields_.size() == MAX_MEDIA_FIELDS)
      return false;
    this->fields_.push_back({.bit_offset = static_cast<uint16_t>(bit_offset),
                             .usage = static_cast<uint16_t>(usage),
                             .first = first,
                             .last = last,
                             .bit_size = static_cast<uint8_t>(this->globals_.report_size),
                             .report_id = this->globals_.report_id});
    return true;
  }

  /// The usage of a variable: from the list, or else from the range
  uint32_t usage_(uint32_t index) const {
    const auto &locals = this->locals_;
    if (index < locals.usages.size())
      return locals.usages[index];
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

  static bool is_media_key_(uint32_t usage) { return (usage >> 16) == USAGE_PAGE_CONSUMER && (usage & 0xFFFF) != 0; }

  static int32_t sign_extend_(uint32_t value, size_t size) {
    if (size == 1)
      return static_cast<int8_t>(value);
    return size == 2 ? static_cast<int16_t>(value) : static_cast<int32_t>(value);
  }

  StaticVector<MediaField, MAX_MEDIA_FIELDS> &fields_;
  Globals globals_;
  Globals pushed_;
  Locals locals_;
  StaticVector<ReportLength, MAX_REPORT_IDS> lengths_;
  bool boot_modifiers_{false};
  bool boot_keys_{false};
};

}  // namespace

bool parse_media_fields(std::span<const uint8_t> descriptor, StaticVector<MediaField, MAX_MEDIA_FIELDS> &fields) {
  return MediaFieldParser(fields).parse(descriptor);
}

bool sends_boot_reports(std::span<const uint8_t> descriptor) {
  StaticVector<MediaField, MAX_MEDIA_FIELDS> fields;
  MediaFieldParser parser(fields);
  return parser.parse(descriptor) && parser.sends_boot_reports();
}

uint16_t pressed_media_usage(const MediaField &field, std::span<const uint8_t> report) {
  if (field.report_id != 0) {
    if (report.empty() || report[0] != field.report_id)
      return 0;
    report = report.subspan(1);
  }
  uint32_t value = 0;
  for (uint8_t i = 0; i != field.bit_size; i++) {
    const size_t bit = field.bit_offset + i;
    // A report can be shorter than its description
    if (bit / 8 >= report.size())
      return 0;
    value |= ((report[bit / 8] >> (bit % 8)) & 1U) << i;
  }
  if (value < field.first || value > field.last)
    return 0;
  return field.usage + (value - field.first);
}

}  // namespace esphome::usb_hid
