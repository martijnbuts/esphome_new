#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "esphome/components/usb_hid/media_keys.h"

namespace esphome::usb_hid::testing {

using Bytes = std::vector<uint8_t>;

static constexpr uint16_t VOLUME_UP = 0xE9;
static constexpr uint16_t VOLUME_DOWN = 0xEA;
static constexpr uint16_t MUTE = 0xE2;

// Power keys in report 1 and media keys as a 16-bit value in report 2, as many keyboards do
static const Bytes ARRAY_DESCRIPTOR = {
    0x05, 0x01, 0x09, 0x80, 0xA1, 0x01, 0x85, 0x01, 0x19, 0x81, 0x29, 0x83, 0x15, 0x00,
    0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x05, 0x81, 0x01, 0xC0,  //
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x02, 0x19, 0x00, 0x2A, 0x3C, 0x02, 0x15,
    0x00, 0x26, 0x3C, 0x02, 0x95, 0x01, 0x75, 0x10, 0x81, 0x00, 0xC0,
};

// Five bits of padding, then volume up, volume down and mute as bits, without a report ID
static const Bytes BIT_DESCRIPTOR = {
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x05, 0x81,
    0x03, 0x09, 0xE9, 0x09, 0xEA, 0x0B, 0xE2, 0x00, 0x0C, 0x00, 0x95, 0x03, 0x81, 0x02, 0xC0,
};

static std::string changes(MediaKeys &keys, const Bytes &report) {
  std::string result;
  compare_media_report(keys, report, [&result](uint16_t usage, bool pressed) {
    result += (pressed ? "+" : "-") + std::to_string(usage) + " ";  // NOLINT
  });
  return result;
}

TEST(MediaKeys, Array) {
  MediaKeys keys;
  ASSERT_TRUE(parse_media_fields(ARRAY_DESCRIPTOR, keys.fields));
  ASSERT_EQ(keys.fields.size(), 1U);
  EXPECT_EQ(keys.fields[0].report_id, 2);
  EXPECT_EQ(changes(keys, {2, 0xE9, 0x00}), "+233 ");
  EXPECT_EQ(changes(keys, {2, 0xE9, 0x00}), "");  // Repeated by the keyboard
  EXPECT_EQ(changes(keys, {1, 0x01}), "");        // Another report does not release it
  EXPECT_EQ(changes(keys, {2, 0xEA, 0x00}), "-233 +234 ");
  EXPECT_EQ(changes(keys, {2, 0x92, 0x01}), "-234 +402 ");
  EXPECT_EQ(changes(keys, {2, 0x3D, 0x02}), "-402 ");  // Above the maximum
  EXPECT_EQ(changes(keys, {}), "");
}

TEST(MediaKeys, Bits) {
  MediaKeys keys;
  ASSERT_TRUE(parse_media_fields(BIT_DESCRIPTOR, keys.fields));
  ASSERT_EQ(keys.fields.size(), 3U);
  EXPECT_EQ(keys.fields[0].usage, VOLUME_UP);
  EXPECT_EQ(keys.fields[0].bit_offset, 5);
  EXPECT_EQ(keys.fields[1].usage, VOLUME_DOWN);
  EXPECT_EQ(keys.fields[2].usage, MUTE);
  EXPECT_EQ(changes(keys, {0x1F}), "");  // Padding
  EXPECT_EQ(changes(keys, {0x20}), "+233 ");
  EXPECT_EQ(changes(keys, {0xA0}), "+226 ");
  EXPECT_EQ(changes(keys, {0x80}), "-233 ");
  EXPECT_EQ(changes(keys, {0x00}), "-226 ");
}

TEST(MediaKeys, MaximumThatForgotItsSign) {
  // Logical maximum 0xFF in one byte, which reads as -1
  const Bytes descriptor = {0x05, 0x0C, 0x15, 0x00, 0x25, 0xFF, 0x19, 0x00,
                            0x29, 0xFF, 0x75, 0x08, 0x95, 0x01, 0x81, 0x00};
  MediaKeys keys;
  ASSERT_TRUE(parse_media_fields(descriptor, keys.fields));
  EXPECT_EQ(changes(keys, {0xE9}), "+233 ");
}

TEST(MediaKeys, OtherKeysAreIgnored) {
  // A keyboard: modifiers as bits and an array of key codes
  const Bytes descriptor = {0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81,
                            0x02, 0x95, 0x06, 0x75, 0x08, 0x26, 0xFF, 0x00, 0x19, 0x00, 0x29, 0xFF, 0x81, 0x00};
  MediaKeys keys;
  EXPECT_TRUE(parse_media_fields(descriptor, keys.fields));
  EXPECT_TRUE(keys.fields.empty());
}

// The keyboard in appendix E.6 of the HID specification, which sends the same reports in both protocols
static const Bytes BOOT_KEYBOARD_DESCRIPTOR = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01,
    0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06,
    0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0,
};

TEST(MediaKeys, SendsBootReports) {
  EXPECT_TRUE(sends_boot_reports(BOOT_KEYBOARD_DESCRIPTOR));
  EXPECT_FALSE(sends_boot_reports(ARRAY_DESCRIPTOR));
  EXPECT_FALSE(sends_boot_reports({}));
  // With a report ID, the keys are one byte further
  Bytes with_report_id = BOOT_KEYBOARD_DESCRIPTOR;
  with_report_id.insert(with_report_id.begin() + 6, {0x85, 0x01});
  EXPECT_FALSE(sends_boot_reports(with_report_id));
  // Without the reserved byte, the keys are one byte earlier
  Bytes without_reserved = BOOT_KEYBOARD_DESCRIPTOR;
  without_reserved.erase(without_reserved.begin() + 22, without_reserved.begin() + 28);
  EXPECT_FALSE(sends_boot_reports(without_reserved));
}

TEST(MediaKeys, DamagedDescriptors) {
  const Bytes cases[] = {
      {0x05},                                                  // Ends in an item
      {0xFE},                                                  // Ends in a long item
      {0x27, 0xFF, 0xFF},                                      // Four bytes announced, two there
      {0x05, 0x0C, 0x75, 0x40, 0x95, 0x01, 0x81, 0x00},        // Values of 64 bits
      {0x05, 0x0C, 0x75, 0x20, 0x96, 0xFF, 0x1F, 0x81, 0x00},  // A report of 32 kB
      // 32 bits of media keys, more than fit
      {0x05, 0x0C, 0x19, 0x01, 0x29, 0x20, 0x75, 0x01, 0x95, 0x20, 0x81, 0x02},
  };
  for (const auto &descriptor : cases) {
    MediaKeys keys;
    EXPECT_FALSE(parse_media_fields(descriptor, keys.fields));
    EXPECT_LE(keys.fields.size(), MAX_MEDIA_FIELDS);
  }
  // Any cut of a good descriptor must be safe
  for (const auto &descriptor : {ARRAY_DESCRIPTOR, BIT_DESCRIPTOR}) {
    for (size_t length = 0; length != descriptor.size(); length++) {
      MediaKeys keys;
      parse_media_fields(std::span(descriptor).first(length), keys.fields);
      changes(keys, {2, 0xE9, 0x00});
    }
  }
}

TEST(MediaKeys, TooManyPressed) {
  MediaKeys keys;
  const Bytes descriptor = {0x05, 0x0C, 0x19, 0x01, 0x29, 0x08, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02};
  ASSERT_TRUE(parse_media_fields(descriptor, keys.fields));
  EXPECT_EQ(changes(keys, {0xFF}), "+1 +2 +3 +4 ");
  EXPECT_EQ(changes(keys, {0x00}).size(), 12U);
}

}  // namespace esphome::usb_hid::testing
