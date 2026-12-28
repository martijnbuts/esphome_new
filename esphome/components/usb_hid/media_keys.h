#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "esphome/core/helpers.h"

namespace esphome::usb_hid {

static constexpr size_t MAX_MEDIA_FIELDS = 24;
/// Media keys held down at the same time
static constexpr size_t MAX_MEDIA_KEYS_PRESSED = 4;

/// A place in a report that holds a media key: a value from first to last stands for the key usage + value - first.
struct MediaField {
  uint16_t bit_offset;  ///< Without the report ID
  uint16_t usage;
  uint16_t first;
  uint16_t last;
  uint8_t bit_size;
  uint8_t report_id;  ///< 0 when the device does not use report IDs
};

struct PressedMediaKey {
  uint16_t usage;  ///< 0 for a free place
  uint8_t report_id;
};

struct MediaKeys {
  StaticVector<MediaField, MAX_MEDIA_FIELDS> fields;
  std::array<PressedMediaKey, MAX_MEDIA_KEYS_PRESSED> pressed{};
};

/** Find the keys of the HID usage page "Consumer" in a report descriptor.
 *
 * @return false when the descriptor is damaged or has more keys than fit; the keys found until then are kept.
 */
bool parse_media_fields(std::span<const uint8_t> descriptor, StaticVector<MediaField, MAX_MEDIA_FIELDS> &fields);

/// Whether a keyboard sends the same reports in the report protocol as in the boot protocol
bool sends_boot_reports(std::span<const uint8_t> descriptor);

/// The usage of the key that is pressed in this field, 0 for none
uint16_t pressed_media_usage(const MediaField &field, std::span<const uint8_t> report);

/// Call on_change(usage, pressed) for each media key that a report changes. Keys are released before others are
/// pressed.
template<typename F> void compare_media_report(MediaKeys &keys, std::span<const uint8_t> report, F &&on_change) {
  if (report.empty())
    return;
  for (auto &key : keys.pressed) {
    // Another report says nothing about this key
    if (key.usage == 0 || (key.report_id != 0 && key.report_id != report[0]))
      continue;
    const bool held = std::any_of(keys.fields.begin(), keys.fields.end(), [&key, report](const MediaField &field) {
      return pressed_media_usage(field, report) == key.usage;
    });
    if (held)
      continue;
    const uint16_t usage = key.usage;
    key.usage = 0;
    on_change(usage, false);
  }
  for (const auto &field : keys.fields) {
    const uint16_t usage = pressed_media_usage(field, report);
    if (usage == 0)
      continue;
    PressedMediaKey *free_place = nullptr;
    bool known = false;
    for (auto &key : keys.pressed) {
      known |= key.usage == usage;
      if (key.usage == 0)
        free_place = &key;
    }
    if (known || free_place == nullptr)
      continue;
    *free_place = {.usage = usage, .report_id = field.report_id};
    on_change(usage, true);
  }
}

}  // namespace esphome::usb_hid
