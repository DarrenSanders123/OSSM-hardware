#include <unity.h>

#include "hat_discovery_logic.h"

using hat_discovery::BootSearch;

void setUp(void) {}
void tearDown(void) {}

void test_silent_bus_is_searched_quickly(void) {
    BootSearch search(true);
    TEST_ASSERT_TRUE(search.quick());
    TEST_ASSERT_EQUAL_UINT32(100, search.listenSlotMs(700));
    search.listeningDone();
    TEST_ASSERT_EQUAL_UINT32(20, search.quietBeforeProbeMs(1000));
}

void test_a_byte_while_listening_puts_the_search_on_the_slow_timing(void) {
    BootSearch search(true);
    search.heardByte();
    TEST_ASSERT_FALSE(search.quick());
    TEST_ASSERT_EQUAL_UINT32(700, search.listenSlotMs(700));
    search.listeningDone();
    TEST_ASSERT_EQUAL_UINT32(1000, search.quietBeforeProbeMs(1000));
    // One sweep ends it, as before.
    TEST_ASSERT_TRUE(search.sweepEndsSearch(4000));
}

void test_bytes_after_listening_are_the_probes_own(void) {
    BootSearch search(true);
    search.listeningDone();
    search.heardByte();
    TEST_ASSERT_TRUE(search.quick());
    TEST_ASSERT_EQUAL_UINT32(20, search.quietBeforeProbeMs(1000));
}

void test_a_board_without_a_hat_stops_after_one_quick_sweep(void) {
    BootSearch search(false);
    search.listeningDone();
    TEST_ASSERT_TRUE(search.sweepEndsSearch(900));
}

void test_a_remembered_hat_is_probed_for_as_long_as_before(void) {
    BootSearch search(true);
    search.listeningDone();
    TEST_ASSERT_FALSE(search.sweepEndsSearch(900));
    TEST_ASSERT_FALSE(search.sweepEndsSearch(7199));
    TEST_ASSERT_TRUE(search.sweepEndsSearch(7200));
}

void test_a_finished_search_keeps_the_slow_timing_afterwards(void) {
    BootSearch search(true);
    search.listeningDone();
    search.finished();
    TEST_ASSERT_FALSE(search.quick());
    TEST_ASSERT_EQUAL_UINT32(700, search.listenSlotMs(700));
    TEST_ASSERT_EQUAL_UINT32(1000, search.quietBeforeProbeMs(1000));
    TEST_ASSERT_TRUE(search.sweepEndsSearch(100));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_silent_bus_is_searched_quickly);
    RUN_TEST(test_a_byte_while_listening_puts_the_search_on_the_slow_timing);
    RUN_TEST(test_bytes_after_listening_are_the_probes_own);
    RUN_TEST(test_a_board_without_a_hat_stops_after_one_quick_sweep);
    RUN_TEST(test_a_remembered_hat_is_probed_for_as_long_as_before);
    RUN_TEST(test_a_finished_search_keeps_the_slow_timing_afterwards);
    return UNITY_END();
}
