#include <unity.h>

#include "home_reference_logic.h"

using home_reference::Anchor;
using home_reference::dropsHome;

void setUp(void) {}
void tearDown(void) {}

void test_no_anchor_is_neither_known_nor_lost(void) {
    Anchor anchor;
    TEST_ASSERT_FALSE(anchor.known());
    TEST_ASSERT_FALSE(anchor.lost());
    // A machine without a measured home (no OSSM HAT, or not homed yet) has
    // nothing to lose, whatever its telemetry does.
    TEST_ASSERT_FALSE(anchor.observe(false, 0));
    TEST_ASSERT_FALSE(anchor.observe(true, 7));
    TEST_ASSERT_FALSE(anchor.lost());
}

void test_anchor_stands_while_readings_stay_in_its_continuity(void) {
    Anchor anchor;
    anchor.set(25080, 3);
    TEST_ASSERT_TRUE(anchor.known());
    TEST_ASSERT_EQUAL_INT32(25080, anchor.encoder());
    for (int reading = 0; reading < 1000; ++reading)
        TEST_ASSERT_TRUE(anchor.observe(true, 3));
    TEST_ASSERT_FALSE(anchor.lost());
}

void test_a_lost_reply_inside_the_freshness_window_keeps_the_home(void) {
    // One lost reply is asked for again within 40 ms. The newest reading is
    // still fresh and the continuity has not changed, in play or at rest.
    Anchor anchor;
    anchor.set(100, 5);
    TEST_ASSERT_TRUE(anchor.observe(true, 5));
    TEST_ASSERT_TRUE(anchor.observe(true, 5));
    TEST_ASSERT_TRUE(anchor.known());
    TEST_ASSERT_FALSE(dropsHome(true, anchor.lost(), false));
    TEST_ASSERT_FALSE(dropsHome(true, anchor.lost(), true));
}

void test_a_silent_servo_loses_the_anchor(void) {
    // Servo power off with the processor still up: no fresh reading.
    Anchor anchor;
    anchor.set(100, 5);
    TEST_ASSERT_FALSE(anchor.observe(false, 5));
    TEST_ASSERT_FALSE(anchor.known());
    TEST_ASSERT_TRUE(anchor.lost());
}

void test_readings_that_resume_do_not_revive_the_anchor(void) {
    // Power back on: fresh readings again, of a new continuity. Nobody looked
    // during the outage; the first look afterwards must still find it.
    Anchor anchor;
    anchor.set(100, 5);
    TEST_ASSERT_FALSE(anchor.observe(true, 6));
    TEST_ASSERT_TRUE(anchor.lost());
    // Not even a reading that carries the old number again.
    TEST_ASSERT_FALSE(anchor.observe(true, 5));
    TEST_ASSERT_FALSE(anchor.known());
    TEST_ASSERT_TRUE(anchor.lost());
}

void test_the_loss_is_remembered_until_a_homing_run_starts(void) {
    Anchor anchor;
    anchor.set(100, 5);
    anchor.observe(false, 0);
    for (int reading = 0; reading < 100; ++reading) anchor.observe(true, 6);
    TEST_ASSERT_TRUE(anchor.lost());
    anchor.clear();  // a homing pass begins
    TEST_ASSERT_FALSE(anchor.lost());
    TEST_ASSERT_FALSE(anchor.known());
    anchor.set(4200, 6);  // and ends
    TEST_ASSERT_TRUE(anchor.known());
    TEST_ASSERT_FALSE(anchor.lost());
    TEST_ASSERT_TRUE(anchor.observe(true, 6));
}

void test_a_reading_without_a_continuity_cannot_anchor(void) {
    Anchor anchor;
    anchor.set(100, 0);
    TEST_ASSERT_FALSE(anchor.known());
    TEST_ASSERT_FALSE(anchor.lost());
}

void test_an_idle_machine_gives_up_its_home_when_the_reference_is_lost(void) {
    TEST_ASSERT_TRUE(dropsHome(true, true, false));
    // Nothing to give up, or nothing lost.
    TEST_ASSERT_FALSE(dropsHome(false, true, false));
    TEST_ASSERT_FALSE(dropsHome(true, false, false));
    TEST_ASSERT_FALSE(dropsHome(false, false, false));
}

void test_a_running_pattern_keeps_its_home_until_it_ends(void) {
    // Lost in mid-pattern: the pattern is not cut off. The loss stays
    // recorded, so the home goes as soon as nothing runs.
    Anchor anchor;
    anchor.set(100, 5);
    anchor.observe(true, 6);
    TEST_ASSERT_FALSE(dropsHome(true, anchor.lost(), true));
    TEST_ASSERT_TRUE(dropsHome(true, anchor.lost(), false));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_no_anchor_is_neither_known_nor_lost);
    RUN_TEST(test_anchor_stands_while_readings_stay_in_its_continuity);
    RUN_TEST(test_a_lost_reply_inside_the_freshness_window_keeps_the_home);
    RUN_TEST(test_a_silent_servo_loses_the_anchor);
    RUN_TEST(test_readings_that_resume_do_not_revive_the_anchor);
    RUN_TEST(test_the_loss_is_remembered_until_a_homing_run_starts);
    RUN_TEST(test_a_reading_without_a_continuity_cannot_anchor);
    RUN_TEST(test_an_idle_machine_gives_up_its_home_when_the_reference_is_lost);
    RUN_TEST(test_a_running_pattern_keeps_its_home_until_it_ends);
    return UNITY_END();
}
