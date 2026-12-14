#include <unity.h>

#include <cstdint>
#include <cstring>

// The native environment builds no application sources; this header is pure.
#include "../../src/services/factoryIdRecord.h"

using factoryId::decode;
using factoryId::Reading;
using factoryId::RECORD_BYTES;
using factoryId::State;

void setUp() {}
void tearDown() {}

namespace {

Reading read(const uint8_t (&record)[RECORD_BYTES]) { return decode(true, record); }

void assertNotValid(const Reading& reading, State state, const char* text) {
    TEST_ASSERT_TRUE(reading.state == state);
    TEST_ASSERT_TRUE(reading.id == 0U);
    TEST_ASSERT_EQUAL_STRING(text, reading.text);
}

}  // namespace

// The worked example in rad-app apps/lab/EFUSE_DEVICE_ID.md and R&D Ops'
// own codec test: ID 1234-5678-9ABC is the record d1 12 34 56 78 9a bc 36.
void test_worked_example_is_valid() {
    const uint8_t record[RECORD_BYTES] = {0xD1, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x36};
    TEST_ASSERT_EQUAL_HEX8(0x36, factoryId::crc8(record, 7));
    const Reading reading = read(record);
    TEST_ASSERT_TRUE(reading.state == State::Valid);
    TEST_ASSERT_TRUE(reading.id == 0x123456789ABCULL);
    TEST_ASSERT_EQUAL_STRING("1234-5678-9ABC", reading.text);
}

// eFuse words are little-endian: words 0x563412d1 and 0x36bc9a78 (the
// espefuse view) are the same record.
void test_little_endian_words_give_the_record() {
    const uint32_t words[2] = {0x563412D1U, 0x36BC9A78U};
    uint8_t record[RECORD_BYTES];
    for (size_t i = 0; i < RECORD_BYTES; ++i) {
        record[i] = static_cast<uint8_t>(words[i / 4] >> (8U * (i % 4)));
    }
    TEST_ASSERT_EQUAL_STRING("1234-5678-9ABC", read(record).text);
}

void test_other_valid_ids_print_upper_case_groups() {
    const uint8_t highest[RECORD_BYTES] = {0xD1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x8B};
    TEST_ASSERT_EQUAL_STRING("FFFF-FFFF-FFFF", read(highest).text);
    const uint8_t lowest[RECORD_BYTES] = {0xD1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xC4};
    const Reading one = read(lowest);
    TEST_ASSERT_TRUE(one.state == State::Valid);
    TEST_ASSERT_EQUAL_STRING("0000-0000-0001", one.text);
    const uint8_t mixed[RECORD_BYTES] = {0xD1, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0xE2};
    TEST_ASSERT_EQUAL_STRING("A1B2-C3D4-E5F6", read(mixed).text);
}

void test_all_zero_region_has_no_id() {
    const uint8_t record[RECORD_BYTES] = {};
    assertNotValid(read(record), State::Empty, "none");
}

void test_bad_tag_is_foreign() {
    const uint8_t record[RECORD_BYTES] = {0xD0, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x36};
    assertNotValid(read(record), State::Foreign, "foreign");
}

void test_bad_crc_is_foreign() {
    const uint8_t record[RECORD_BYTES] = {0xD1, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x37};
    assertNotValid(read(record), State::Foreign, "foreign");
}

void test_every_single_bit_flip_of_the_example_is_foreign() {
    const uint8_t example[RECORD_BYTES] = {0xD1, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x36};
    for (size_t bit = 0; bit < RECORD_BYTES * 8; ++bit) {
        uint8_t record[RECORD_BYTES];
        std::memcpy(record, example, sizeof(record));
        record[bit / 8] = static_cast<uint8_t>(record[bit / 8] ^ (1U << (bit % 8)));
        TEST_ASSERT_TRUE(read(record).state == State::Foreign);
    }
}

void test_all_ones_is_foreign() {
    uint8_t record[RECORD_BYTES];
    std::memset(record, 0xFF, sizeof(record));
    assertNotValid(read(record), State::Foreign, "foreign");
}

// R&D Ops never issues ID zero, so a record that checks out but holds it is
// not an ID either.
void test_zero_id_with_matching_crc_is_foreign() {
    const uint8_t record[RECORD_BYTES] = {0xD1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC3};
    TEST_ASSERT_EQUAL_HEX8(0xC3, factoryId::crc8(record, 7));
    assertNotValid(read(record), State::Foreign, "foreign");
}

void test_one_stray_byte_is_foreign() {
    const uint8_t record[RECORD_BYTES] = {0x01, 0, 0, 0, 0, 0, 0, 0};
    assertNotValid(read(record), State::Foreign, "foreign");
}

void test_refused_read_ignores_the_bytes() {
    const uint8_t record[RECORD_BYTES] = {0xD1, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x36};
    assertNotValid(decode(false, record), State::Unreadable, "unreadable");
}

// Serial identity and health records print the text inside JSON quotes.
void test_every_text_is_json_safe_and_fits() {
    const uint8_t valid[RECORD_BYTES] = {0xD1, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0x36};
    const uint8_t empty[RECORD_BYTES] = {};
    const uint8_t foreign[RECORD_BYTES] = {0xFF, 0, 0, 0, 0, 0, 0, 0};
    const Reading readings[] = {read(valid), read(empty), read(foreign), decode(false, valid)};
    for (const Reading& reading : readings) {
        const size_t length = std::strlen(reading.text);
        TEST_ASSERT_TRUE(length > 0 && length < factoryId::TEXT_CAPACITY);
        for (size_t i = 0; i < length; ++i) {
            const char c = reading.text[i];
            TEST_ASSERT_TRUE((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') ||
                             (c >= 'a' && c <= 'z') || c == '-');
        }
    }
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_worked_example_is_valid);
    RUN_TEST(test_little_endian_words_give_the_record);
    RUN_TEST(test_other_valid_ids_print_upper_case_groups);
    RUN_TEST(test_all_zero_region_has_no_id);
    RUN_TEST(test_bad_tag_is_foreign);
    RUN_TEST(test_bad_crc_is_foreign);
    RUN_TEST(test_every_single_bit_flip_of_the_example_is_foreign);
    RUN_TEST(test_all_ones_is_foreign);
    RUN_TEST(test_zero_id_with_matching_crc_is_foreign);
    RUN_TEST(test_one_stray_byte_is_foreign);
    RUN_TEST(test_refused_read_ignores_the_bytes);
    RUN_TEST(test_every_text_is_json_safe_and_fits);
    return UNITY_END();
}
