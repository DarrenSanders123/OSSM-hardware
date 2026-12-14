#include <unity.h>

#include "wifi_keeper.h"

static const uint32_t kFirst = 30000;
static const uint32_t kLongest = 300000;

void setUp() {}
void tearDown() {}

void test_a_connected_station_is_left_alone() {
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    TEST_ASSERT_FALSE(keeper.due(true, false, 0, 600000));
}

void test_the_core_s_own_retry_loop_is_left_alone() {
    // NO_AP_FOUND: the core tries again every 3.5 s and each failure is an
    // event, so the station is never quiet for the keeper's wait.
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    for (uint32_t now = 10000; now < 600000; now += 10000) {
        TEST_ASSERT_FALSE(keeper.due(false, false, now - 3500, now));
    }
}

void test_a_station_nobody_retries_is_asked_after_the_first_wait() {
    // Test Rig Canada: "Reason: 39 - TIMEOUT" at 24.1 s, then nothing.
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    const uint32_t lastEvent = 24100;
    TEST_ASSERT_FALSE(keeper.due(false, false, lastEvent, 34000));
    TEST_ASSERT_FALSE(keeper.due(false, false, lastEvent, 54000));
    TEST_ASSERT_TRUE(keeper.due(false, false, lastEvent, 54100));
}

void test_a_running_attempt_is_not_interrupted() {
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    TEST_ASSERT_FALSE(keeper.due(false, true, 0, 600000));
    TEST_ASSERT_TRUE(keeper.due(false, false, 0, 600000));
}

void test_the_wait_doubles_up_to_the_longest() {
    // A wrong password: each request ends in an event and then silence.
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    uint32_t now = 100000;
    uint32_t lastEvent = 0;
    const uint32_t expected[] = {60000, 120000, 240000, 300000, 300000};
    for (uint32_t wait : expected) {
        TEST_ASSERT_TRUE(keeper.due(false, false, lastEvent, now));
        TEST_ASSERT_EQUAL_UINT32(wait, keeper.waitMs());
        lastEvent = now + 2000;  // the attempt fails two seconds later
        TEST_ASSERT_FALSE(keeper.due(false, false, lastEvent, lastEvent + wait - 1));
        now = lastEvent + wait;
    }
}

void test_a_connection_or_new_credentials_bring_the_short_wait_back() {
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    TEST_ASSERT_TRUE(keeper.due(false, false, 0, 100000));
    TEST_ASSERT_TRUE(keeper.due(false, false, 0, 200000));
    TEST_ASSERT_EQUAL_UINT32(120000, keeper.waitMs());
    TEST_ASSERT_FALSE(keeper.due(true, false, 0, 210000));
    TEST_ASSERT_EQUAL_UINT32(kFirst, keeper.waitMs());
    TEST_ASSERT_TRUE(keeper.due(false, false, 300000, 330000));
    keeper.fresh();
    TEST_ASSERT_EQUAL_UINT32(kFirst, keeper.waitMs());
}

void test_the_clock_wrapping_does_not_stop_the_keeper() {
    wifi_keeper::Keeper keeper(kFirst, kLongest);
    const uint32_t lastEvent = 0xFFFFF000u;
    TEST_ASSERT_FALSE(keeper.due(false, false, lastEvent, lastEvent + 1000));
    TEST_ASSERT_TRUE(keeper.due(false, false, lastEvent, lastEvent + kFirst));  // wrapped
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_connected_station_is_left_alone);
    RUN_TEST(test_the_core_s_own_retry_loop_is_left_alone);
    RUN_TEST(test_a_station_nobody_retries_is_asked_after_the_first_wait);
    RUN_TEST(test_a_running_attempt_is_not_interrupted);
    RUN_TEST(test_the_wait_doubles_up_to_the_longest);
    RUN_TEST(test_a_connection_or_new_credentials_bring_the_short_wait_back);
    RUN_TEST(test_the_clock_wrapping_does_not_stop_the_keeper);
    return UNITY_END();
}
