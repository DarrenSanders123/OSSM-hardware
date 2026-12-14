#include <unity.h>

#include "fts_logic.h"

void setUp() {}
void tearDown() {}

// The protocol's 0-180 position bytes map to 0-100 % as they always have.
void test_position_bytes_in_the_protocol_range_are_accepted() {
    const struct {
        uint8_t byte;
        uint8_t percent;
    } cases[] = {{0, 0}, {1, 0}, {90, 50}, {180, 100}};
    for (const auto &c : cases) {
        uint8_t percent = 255;
        TEST_ASSERT_TRUE_MESSAGE(fts_logic::decodePosition(c.byte, percent), "accepted");
        TEST_ASSERT_EQUAL_UINT8(c.percent, percent);
    }
}

// Every accepted byte decodes as byte / 1.8, truncated, inside 0-100 and never
// going back down as the byte rises.
void test_every_accepted_byte_keeps_the_previous_mapping() {
    uint8_t previous = 0;
    for (int byte = 0; byte <= 180; ++byte) {
        uint8_t percent = 255;
        TEST_ASSERT_TRUE(fts_logic::decodePosition(static_cast<uint8_t>(byte), percent));
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(byte / 1.8), percent);
        TEST_ASSERT_LESS_OR_EQUAL_UINT8(100, percent);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT8(previous, percent);
        previous = percent;
    }
}

// Bytes above 180 are outside the protocol: refused, and nothing is written.
void test_position_bytes_above_180_are_refused() {
    const uint8_t refused[] = {181, 200, 255};
    for (const uint8_t byte : refused) {
        uint8_t percent = 77;
        TEST_ASSERT_FALSE_MESSAGE(fts_logic::decodePosition(byte, percent), "refused");
        TEST_ASSERT_EQUAL_UINT8(77, percent);
    }
    for (int byte = 181; byte <= 255; ++byte) {
        uint8_t percent = 0;
        TEST_ASSERT_FALSE(fts_logic::decodePosition(static_cast<uint8_t>(byte), percent));
    }
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_position_bytes_in_the_protocol_range_are_accepted);
    RUN_TEST(test_every_accepted_byte_keeps_the_previous_mapping);
    RUN_TEST(test_position_bytes_above_180_are_refused);
    return UNITY_END();
}
