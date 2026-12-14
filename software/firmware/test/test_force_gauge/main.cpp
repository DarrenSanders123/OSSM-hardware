#include <unity.h>

#include <cmath>

#include "force_gauge_logic.h"
#include "force_limit_logic.h"

using force_gauge::Meter;
using force_gauge::percent;

void setUp() {}
void tearDown() {}

// A reading at the ceiling of any setting reads that setting, so the gauge
// meets the Force Limit where the machine backs off.
void test_a_reading_at_a_ceiling_reads_as_that_setting() {
    for (int setting = 0; setting < 100; setting += 5)
        TEST_ASSERT_EQUAL(setting, percent(force_limit::ceilingAmps(setting, 0.03f, 2.8f), 0.03f, 2.8f));
}

void test_the_scale_ends_at_rest_and_at_a_stall() {
    TEST_ASSERT_EQUAL(0, percent(0.004f, 0.03f, 2.8f));   // at rest
    TEST_ASSERT_EQUAL(0, percent(0.03f, 0.03f, 2.8f));
    TEST_ASSERT_EQUAL(48, percent(0.5f, 0.03f, 2.8f));
    TEST_ASSERT_EQUAL(100, percent(2.8f, 0.03f, 2.8f));   // stalled
    TEST_ASSERT_EQUAL(100, percent(9.0f, 0.03f, 2.8f));
}

void test_the_sign_of_a_reading_is_ignored() {
    TEST_ASSERT_EQUAL(percent(0.5f, 0.03f, 2.8f), percent(-0.5f, 0.03f, 2.8f));
}

void test_no_number_or_no_range_reads_zero() {
    TEST_ASSERT_EQUAL(0, percent(NAN, 0.03f, 2.8f));
    TEST_ASSERT_EQUAL(0, percent(INFINITY, 0.03f, 2.8f));
    TEST_ASSERT_EQUAL(0, percent(1.0f, 0.0f, 2.8f));
    TEST_ASSERT_EQUAL(0, percent(1.0f, 2.8f, 0.03f));
    TEST_ASSERT_EQUAL(0, percent(1.0f, NAN, 2.8f));
}

void test_the_meter_holds_a_peak_then_falls() {
    Meter meter(300, 2.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, meter.update(0.0f, 1000));
    // A stroke's peak lasts a few readings; the level takes the highest.
    TEST_ASSERT_EQUAL_FLOAT(0.2f, meter.update(0.2f, 1005));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, meter.update(0.5f, 1010));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, meter.update(0.1f, 1015));
    // Held while a remote that hears four times a second can still see it.
    TEST_ASSERT_EQUAL_FLOAT(0.5f, meter.update(0.0f, 1310));
    // Then it falls at two amps a second: 0.1 A in 50 ms.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.4f, meter.update(0.0f, 1360));
    // A reading above the falling level takes over and is held in turn.
    TEST_ASSERT_EQUAL_FLOAT(0.45f, meter.update(0.45f, 1365));
    TEST_ASSERT_EQUAL_FLOAT(0.45f, meter.update(0.0f, 1600));
}

void test_the_meter_falls_to_zero_without_readings() {
    Meter meter(300, 2.0f);
    meter.update(1.0f, 1000);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, meter.update(NAN, 1200));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, meter.update(NAN, 3000));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, meter.update(NAN, 3005));
}

void test_the_meter_takes_the_size_of_a_negative_reading() {
    Meter meter;
    TEST_ASSERT_EQUAL_FLOAT(0.3f, meter.update(-0.3f, 10));
}

void test_reset_empties_the_meter() {
    Meter meter;
    meter.update(1.0f, 10);
    meter.reset();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, meter.level());
    TEST_ASSERT_EQUAL_FLOAT(0.2f, meter.update(0.2f, 5000));
}

// millis() wraps after 49 days; the hold and the fall use differences.
void test_the_meter_works_across_the_millisecond_wrap() {
    Meter meter(300, 2.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, meter.update(0.5f, 0xFFFFFF00u));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, meter.update(0.0f, 0x00000010u));   // 272 ms later: held
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.4f, meter.update(0.0f, 0x00000042u));  // 50 ms into the fall
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_reading_at_a_ceiling_reads_as_that_setting);
    RUN_TEST(test_the_scale_ends_at_rest_and_at_a_stall);
    RUN_TEST(test_the_sign_of_a_reading_is_ignored);
    RUN_TEST(test_no_number_or_no_range_reads_zero);
    RUN_TEST(test_the_meter_holds_a_peak_then_falls);
    RUN_TEST(test_the_meter_falls_to_zero_without_readings);
    RUN_TEST(test_the_meter_takes_the_size_of_a_negative_reading);
    RUN_TEST(test_reset_empties_the_meter);
    RUN_TEST(test_the_meter_works_across_the_millisecond_wrap);
    return UNITY_END();
}
