#include <unity.h>

#include <cstring>

#include "display_diff.h"
#include "knob_filter.h"
#include "ui.h"

using display_diff::changedSpans;
using display_diff::Span;

void setUp() {}
void tearDown() {}

static uint8_t shown[display_diff::rowBytes];
static uint8_t next[display_diff::rowBytes];

static void sameRows() {
    memset(shown, 0x5a, sizeof(shown));
    memcpy(next, shown, sizeof(next));
}

static void touch(int tile) { next[tile * display_diff::tileBytes + 3] ^= 0x01; }

void test_an_unchanged_row_sends_nothing() {
    sameRows();
    Span spans[display_diff::maxSpans];
    TEST_ASSERT_EQUAL_INT(0, changedSpans(shown, next, spans));
}

void test_one_changed_pixel_sends_one_tile() {
    sameRows();
    touch(11);
    Span spans[display_diff::maxSpans];
    TEST_ASSERT_EQUAL_INT(1, changedSpans(shown, next, spans));
    TEST_ASSERT_EQUAL_UINT8(11, spans[0].column);
    TEST_ASSERT_EQUAL_UINT8(1, spans[0].count);
}

void test_the_two_play_bars_are_sent_as_two_short_runs() {
    // Speed bar at the left edge, the active setting bar at the right edge:
    // the twelve tiles between them stay off the bus.
    sameRows();
    touch(0);
    touch(1);
    touch(14);
    Span spans[display_diff::maxSpans];
    TEST_ASSERT_EQUAL_INT(2, changedSpans(shown, next, spans));
    TEST_ASSERT_EQUAL_UINT8(0, spans[0].column);
    TEST_ASSERT_EQUAL_UINT8(2, spans[0].count);
    TEST_ASSERT_EQUAL_UINT8(14, spans[1].column);
    TEST_ASSERT_EQUAL_UINT8(1, spans[1].count);
}

void test_a_one_tile_gap_is_joined_and_a_two_tile_gap_is_not() {
    sameRows();
    touch(4);
    touch(6);   // one unchanged tile between: cheaper to send it
    touch(9);   // two unchanged tiles between: a new run
    Span spans[display_diff::maxSpans];
    TEST_ASSERT_EQUAL_INT(2, changedSpans(shown, next, spans));
    TEST_ASSERT_EQUAL_UINT8(4, spans[0].column);
    TEST_ASSERT_EQUAL_UINT8(3, spans[0].count);
    TEST_ASSERT_EQUAL_UINT8(9, spans[1].column);
    TEST_ASSERT_EQUAL_UINT8(1, spans[1].count);
}

void test_a_whole_changed_row_is_one_run() {
    sameRows();
    for (int tile = 0; tile < display_diff::tileColumns; ++tile) touch(tile);
    Span spans[display_diff::maxSpans];
    TEST_ASSERT_EQUAL_INT(1, changedSpans(shown, next, spans));
    TEST_ASSERT_EQUAL_UINT8(0, spans[0].column);
    TEST_ASSERT_EQUAL_UINT8(16, spans[0].count);
}

void test_every_changed_tile_is_covered_even_past_the_run_limit() {
    // Changed tiles three apart would be six runs; a seventh must not be lost.
    sameRows();
    for (int tile = 0; tile < display_diff::tileColumns; tile += 3) touch(tile);
    Span wide[display_diff::maxSpans];
    const int found = changedSpans(shown, next, wide, 1);
    TEST_ASSERT_LESS_OR_EQUAL_INT(display_diff::maxSpans, found);
    bool covered[display_diff::tileColumns] = {};
    for (int index = 0; index < found; ++index)
        for (int tile = wide[index].column; tile < wide[index].column + wide[index].count; ++tile)
            covered[tile] = true;
    for (int tile = 0; tile < display_diff::tileColumns; tile += 3) TEST_ASSERT_TRUE(covered[tile]);
}

void test_knob_average_matches_the_old_fifty_sample_mean() {
    knob_filter::MovingAverage knob;
    TEST_ASSERT_FALSE(knob.full());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, knob.percent());
    for (int sample = 0; sample < knob_filter::MovingAverage::capacity; ++sample) knob.push(2048);
    TEST_ASSERT_TRUE(knob.full());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.0f, knob.percent());
}

void test_knob_average_follows_a_turn_within_one_window() {
    knob_filter::MovingAverage knob;
    for (int sample = 0; sample < knob_filter::MovingAverage::capacity; ++sample) knob.push(0);
    for (int sample = 0; sample < knob_filter::MovingAverage::capacity / 2; ++sample) knob.push(4095);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 50.0f, knob.percent());
    for (int sample = 0; sample < knob_filter::MovingAverage::capacity / 2; ++sample) knob.push(4095);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, knob.percent());
}

void test_knob_average_before_it_fills_uses_what_it_has() {
    knob_filter::MovingAverage knob;
    knob.push(1024);
    knob.push(3072);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.0f, knob.percent());
}

void test_a_slow_drift_is_not_a_turn_but_a_quick_turn_is() {
    // The knob takes the speed back from Bluetooth when it moves more than
    // 2 % inside 150 ms, however often the loop looks at it.
    knob_filter::TurnDetector knob;
    knob.reset(40.0f, 0);
    // 0.1 % every 8 ms is 1.9 % per 150 ms window: noise, not a turn.
    float percent = 40.0f;
    for (uint32_t now = 8; now <= 1200; now += 8) {
        percent -= 0.1f;
        TEST_ASSERT_FALSE(knob.turned(percent, now));
    }
    // 0.5 % every 8 ms passes 2 % within 40 ms.
    bool turned = false;
    for (uint32_t now = 1208; now <= 1260 && !turned; now += 8) {
        percent -= 0.5f;
        turned = knob.turned(percent, now);
    }
    TEST_ASSERT_TRUE(turned);
    // The turn is reported once; holding still afterwards is quiet again.
    TEST_ASSERT_FALSE(knob.turned(percent, 1300));
}

// A buffer-only U8g2 display, as the firmware's 128x64 OLED sets it up.
static uint8_t noBus(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

static void blankDisplay(u8g2_t *u8g2) {
    u8g2_Setup_ssd1306_128x64_noname_f(u8g2, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(u8g2);
    u8g2_ClearBuffer(u8g2);
}

void test_header_icons_are_drawn_over_a_page_without_touching_it() {
    // The icons used to clear the whole buffer first (u8g2_ClearBuffer
    // ignores the clip window), leaving the panel and the buffer out of step.
    u8g2_t u8g2;
    blankDisplay(&u8g2);
    const char *items[] = {"Simple Penetration", "Stroke Engine", "Warm Up Mode"};
    ui::MenuData menu{items, 3, 1};
    ui::drawMenu(&u8g2, menu);
    uint8_t page[display_diff::frameBytes];
    memcpy(page, u8g2_GetBufferPtr(&u8g2), sizeof(page));

    ui::HeaderIconsData icons{ui::WifiStatus::CONNECTED, ui::BleStatus::CONNECTED, true};
    ui::drawHeaderIcons(&u8g2, icons);

    const uint8_t *after = u8g2_GetBufferPtr(&u8g2);
    for (int row = 0; row < display_diff::tileRows; ++row) {
        // Only the icon corner (top row, right of ICON_AREA_X) may differ.
        const int columns = row == 0 ? ui::ICON_AREA_X : ui::SCREEN_WIDTH;
        TEST_ASSERT_EQUAL_UINT8_ARRAY(page + row * display_diff::rowBytes,
                                      after + row * display_diff::rowBytes, columns);
    }
    // And the update that follows sends that corner, nothing else.
    for (int row = 0; row < display_diff::tileRows; ++row) {
        Span spans[display_diff::maxSpans];
        const int found = changedSpans(page + row * display_diff::rowBytes,
                                       after + row * display_diff::rowBytes, spans);
        if (row == 0) {
            TEST_ASSERT_EQUAL_INT(1, found);
            TEST_ASSERT_GREATER_OR_EQUAL_UINT8(ui::ICON_AREA_X / 8, spans[0].column);
        } else {
            TEST_ASSERT_EQUAL_INT(0, found);
        }
    }
}

void test_the_hat_icon_shows_only_when_a_hat_answers() {
    u8g2_t u8g2;
    blankDisplay(&u8g2);
    ui::HeaderIconsData icons{ui::WifiStatus::CONNECTED, ui::BleStatus::CONNECTED, true};
    ui::drawHeaderIcons(&u8g2, icons);
    const uint8_t *buffer = u8g2_GetBufferPtr(&u8g2);
    bool hat = false;
    for (int x = ui::HAT_ICON_X; x < ui::HAT_ICON_X + 8; ++x) hat |= buffer[x] != 0;
    TEST_ASSERT_TRUE(hat);

    icons.hat = false;
    ui::drawHeaderIcons(&u8g2, icons);
    for (int x = ui::HAT_ICON_X; x < ui::HAT_ICON_X + 8; ++x) TEST_ASSERT_EQUAL_UINT8(0, buffer[x]);
    // The Wi-Fi and Bluetooth icons are still there.
    bool others = false;
    for (int x = ui::WIFI_ICON_X; x < ui::SCREEN_WIDTH; ++x) others |= buffer[x] != 0;
    TEST_ASSERT_TRUE(others);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_header_icons_are_drawn_over_a_page_without_touching_it);
    RUN_TEST(test_the_hat_icon_shows_only_when_a_hat_answers);
    RUN_TEST(test_an_unchanged_row_sends_nothing);
    RUN_TEST(test_one_changed_pixel_sends_one_tile);
    RUN_TEST(test_the_two_play_bars_are_sent_as_two_short_runs);
    RUN_TEST(test_a_one_tile_gap_is_joined_and_a_two_tile_gap_is_not);
    RUN_TEST(test_a_whole_changed_row_is_one_run);
    RUN_TEST(test_every_changed_tile_is_covered_even_past_the_run_limit);
    RUN_TEST(test_knob_average_matches_the_old_fifty_sample_mean);
    RUN_TEST(test_knob_average_follows_a_turn_within_one_window);
    RUN_TEST(test_knob_average_before_it_fills_uses_what_it_has);
    RUN_TEST(test_a_slow_drift_is_not_a_turn_but_a_quick_turn_is);
    return UNITY_END();
}
