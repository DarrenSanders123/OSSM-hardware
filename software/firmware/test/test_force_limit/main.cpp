#include <unity.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "MenuItems.h"
#include "force_limit_logic.h"
#include "ui.h"

void setUp() {}
void tearDown() {}

using namespace force_limit;

void test_setting_is_clamped_and_100_is_off() {
    TEST_ASSERT_EQUAL(0, clampPercent(-5));
    TEST_ASSERT_EQUAL(30, clampPercent(30.4f));
    TEST_ASSERT_EQUAL(100, clampPercent(250));
    TEST_ASSERT_EQUAL(100, clampPercent(NAN));
    TEST_ASSERT_TRUE(enabled(0));
    TEST_ASSERT_TRUE(enabled(99));
    TEST_ASSERT_FALSE(enabled(100));
}

void test_the_setting_rises_gently_at_the_low_end() {
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, shareOfPercent(0));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, shareOfPercent(100));
    // A tenth of the dial is a fiftieth of the range, half of it under a fifth.
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.018f, shareOfPercent(10));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.076f, shareOfPercent(30));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.182f, shareOfPercent(50));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.727f, shareOfPercent(90));
    // Every step is larger than the one before it.
    for (int percent = 2; percent <= 100; ++percent)
        TEST_ASSERT_TRUE(shareOfPercent(percent) - shareOfPercent(percent - 1) >
                         shareOfPercent(percent - 1) - shareOfPercent(percent - 2));
    for (int percent = 0; percent <= 100; ++percent)
        TEST_ASSERT_EQUAL(percent, percentOfShare(shareOfPercent(percent)));
    TEST_ASSERT_EQUAL(0, percentOfShare(-0.2f));
    TEST_ASSERT_EQUAL(100, percentOfShare(3.0f));
    TEST_ASSERT_EQUAL(0, percentOfShare(NAN));
}

void test_ceiling_scales_between_the_two_currents() {
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.03f, ceilingAmps(0, 0.03f, 2.8f));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.242f, ceilingAmps(30, 0.03f, 2.8f));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.535f, ceilingAmps(50, 0.03f, 2.8f));
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 2.714f, ceilingAmps(99, 0.03f, 2.8f));
    for (int percent = 1; percent < 100; ++percent)
        TEST_ASSERT_TRUE(ceilingAmps(percent, 0.03f, 2.8f) > ceilingAmps(percent - 1, 0.03f, 2.8f));
    // Off, or a range that makes no sense: no ceiling at all.
    TEST_ASSERT_TRUE(std::isnan(ceilingAmps(100, 0.5f, 4.0f)));
    TEST_ASSERT_TRUE(std::isnan(ceilingAmps(50, 4.0f, 0.5f)));
    TEST_ASSERT_TRUE(std::isnan(ceilingAmps(50, 0.0f, 4.0f)));
}

void test_a_reading_maps_back_onto_the_settings_scale() {
    // The chart draws readings on the Force Limit's own 0-100 scale: a
    // reading at a setting's ceiling lands on that setting.
    for (int percent = 0; percent < 100; percent += 5)
        TEST_ASSERT_INT_WITHIN(1, percent, percentOfAmps(ceilingAmps(percent, 0.03f, 2.8f), 0.03f, 2.8f));
    TEST_ASSERT_EQUAL(0, percentOfAmps(0.004f, 0.03f, 2.8f));   // at rest
    TEST_ASSERT_EQUAL(100, percentOfAmps(3.5f, 0.03f, 2.8f));   // stalled
    TEST_ASSERT_EQUAL(30, percentOfAmps(-ceilingAmps(30, 0.03f, 2.8f), 0.03f, 2.8f)); // sign does not matter
    TEST_ASSERT_EQUAL(0, percentOfAmps(NAN, 0.03f, 2.8f));
    TEST_ASSERT_EQUAL(0, percentOfAmps(1.0f, 2.8f, 0.03f));
}

void test_free_travel_is_not_load() {
    // Standing still, all of a reading but the drive's own idle draw is load.
    TEST_ASSERT_FLOAT_WITHIN(0.006f, 0.2f, aboveFreeTravel(0.2f, 0.0f, 19.2f));
    TEST_ASSERT_FLOAT_WITHIN(0.006f, 0.2f, aboveFreeTravel(-0.2f, 0.0f, 19.2f));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, aboveFreeTravel(0.004f, 0.0f, 19.2f));
    // The baseline of 2026-12-10: 13.4 W at full speed, 4.0 W at half.
    TEST_ASSERT_TRUE(freeTravelWatts(815.0f) > 13.4f);
    // A 32 mm stroke at 100 % gets to 680 mm/s and draws 18.3 W: looked up
    // at the commanded speed, that is free travel.
    TEST_ASSERT_TRUE(freeTravelWatts(680.0f) < 18.3f);
    TEST_ASSERT_TRUE(freeTravelWatts(travelSpeedMmS(680.0f, 1000.0f)) > 18.3f);
    TEST_ASSERT_TRUE(freeTravelWatts(travelSpeedMmS(-443.0f, 500.0f)) > 5.7f);
    TEST_ASSERT_EQUAL_FLOAT(700.0f, travelSpeedMmS(-700.0f, 300.0f));
    TEST_ASSERT_EQUAL_FLOAT(300.0f, travelSpeedMmS(NAN, -300.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, travelSpeedMmS(NAN, NAN));
    // The most seen with the command above 850 mm/s was 23.5 W.
    TEST_ASSERT_TRUE(freeTravelWatts(1000.0f) > 23.5f);
    TEST_ASSERT_TRUE(freeTravelWatts(498.0f) > 4.0f);
    // The faster the carriage, the more of a reading is only travel.
    float last = 0;
    for (int speed = 50; speed <= 1000; speed += 50) {
        const float watts = freeTravelWatts(static_cast<float>(speed));
        TEST_ASSERT_TRUE(watts >= last);
        last = watts;
    }
    TEST_ASSERT_TRUE(freeTravelWatts(800.0f) > 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, freeTravelWatts(600.0f), freeTravelWatts(-600.0f));
    // What a bare carriage draws at full speed leaves nothing over.
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f,
                             aboveFreeTravel(0.9f * freeTravelWatts(700.0f) / 19.2f, 700.0f, 19.2f));
    // The same power at a higher supply voltage is less current.
    TEST_ASSERT_TRUE(aboveFreeTravel(0.5f, 500.0f, 24.0f) > aboveFreeTravel(0.5f, 500.0f, 19.2f));
    // No voltage reading: the voltage the table was measured at.
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, aboveFreeTravel(0.5f, 500.0f, 19.2f), aboveFreeTravel(0.5f, 500.0f, NAN));
    TEST_ASSERT_TRUE(std::isnan(aboveFreeTravel(NAN, 500.0f, 19.2f)));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, freeTravelWatts(NAN));
}

void test_the_speed_a_reading_belongs_to_is_the_recent_peak() {
    RecentSpeed recent(200);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 600.0f, recent.update(600.0f, 1000));
    // The carriage has slowed down; the reading still shows the fast part.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 600.0f, recent.update(-300.0f, 1060));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 600.0f, recent.update(50.0f, 1170));
    // The fast part has left the window: the next fastest stands, not the
    // newest reading.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 300.0f, recent.update(40.0f, 1215));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 50.0f, recent.update(30.0f, 1290));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 700.0f, recent.update(-700.0f, 1300));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 700.0f, recent.update(NAN, 1310));
    // Fed every 5 ms or every 25 ms, it answers the same.
    RecentSpeed fast(200), slow(200);
    float fastAnswer = 0, slowAnswer = 0;
    for (uint32_t now = 5000; now <= 6000; now += 5) {
        const float speed = now < 5400 ? 800.0f : 20.0f;
        fastAnswer = fast.update(speed, now);
        if (now % 25 == 0) slowAnswer = slow.update(speed, now);
        if (now == 5500) TEST_ASSERT_FLOAT_WITHIN(0.01f, 800.0f, fastAnswer);
        if (now % 25 == 0) TEST_ASSERT_FLOAT_WITHIN(0.01f, fastAnswer, slowAnswer);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 20.0f, fastAnswer);
    recent.reset();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, recent.mmS());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, recent.update(10.0f, 1320));
}

// Feeds readings 5 ms apart while the carriage keeps going the same way.
static bool feed(Limiter &limiter, uint32_t &sequence, uint32_t &now, int readings,
                 float amps, float ceiling, bool extending) {
    bool yielded = false;
    for (int i = 0; i < readings; ++i, now += 5)
        yielded |= limiter.sample(++sequence, now, amps, ceiling, extending);
    return yielded;
}

void test_brief_spike_does_not_yield() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 30, 0.2f, 1.0f, true);  // extending, settled
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 2.0f, 1.0f, true));
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 2.0f, 1.0f, true));
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 0.5f, 1.0f, true));  // back under
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 2.0f, 1.0f, true));
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 2.0f, 1.0f, true));
    TEST_ASSERT_EQUAL_UINT32(0, limiter.trips());
}

void test_three_readings_over_the_ceiling_end_an_extending_stroke() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 30, 0.2f, 1.0f, true);
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 1.05f, 1.0f, true));
    TEST_ASSERT_FALSE(limiter.sample(++sequence, now += 5, 1.05f, 1.0f, true));
    // Just over is over: there is no margin in which the speed is trimmed.
    TEST_ASSERT_TRUE(limiter.sample(++sequence, now += 5, 1.05f, 1.0f, true));
    TEST_ASSERT_EQUAL_UINT32(1, limiter.trips());
}

void test_reaching_the_ceiling_never_reduces_the_speed() {
    // The old limiter multiplied the requested speed by a scale that every
    // yield lowered. The knob is a potentiometer: the user could not wind
    // that back, and a low ceiling ran the pattern down to a stop.
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    for (int stroke = 0; stroke < 200; ++stroke) {
        // Far over the ceiling on every stroke: each one yields, and the
        // mode turns it around.
        bool yielded = false;
        for (int reading = 0; reading < 60 && !yielded; ++reading, now += 5)
            yielded = limiter.sample(++sequence, now, 5.0f, 1.0f, true);
        TEST_ASSERT_TRUE(yielded);
        TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
        feed(limiter, sequence, now, 60, 5.0f, 1.0f, false);   // retract
        limiter.tick(now, 1.0f);
        TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
    }
    TEST_ASSERT_EQUAL_UINT32(200, limiter.trips());
    TEST_ASSERT_FALSE(limiter.stale());
}

void test_a_retracting_stroke_is_never_cut_short() {
    // Ending a retraction early would send the carriage back in.
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 400, 9.0f, 1.0f, false));
    TEST_ASSERT_EQUAL_UINT32(0, limiter.trips());
}

void test_a_stopped_carriage_does_not_yield() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    // TravelDirection reports a stopped carriage as not extending.
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 400, 9.0f, 1.0f, false));
}

void test_the_turn_around_before_an_extension_does_not_end_it() {
    // The first readings of an extension can still show the stroke before it.
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 40, 3.0f, 1.0f, false);          // retracting, drawing power
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 6, 3.0f, 1.0f, true));  // first 30 ms out
    // Still over once the reading belongs to this stroke: yield.
    TEST_ASSERT_TRUE(feed(limiter, sequence, now, 4, 3.0f, 1.0f, true));
}

void test_a_fast_stroke_is_ended_while_there_is_stroke_left_to_save() {
    // A 170 ms extension at 850 mm/s (the Test Rig's Simple Stroke at 85 %):
    // the reading passes the ceiling 40 ms in. The yield must come by 80 ms,
    // leaving time for the 40 ms brake before the stroke would have ended.
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 30, 0.01f, 0.28f, false);        // turn-around, near zero
    const uint32_t started = now;
    feed(limiter, sequence, now, 8, 0.03f, 0.28f, true);          // 40 ms: accelerating
    bool yielded = false;
    while (!yielded && now - started < 170) {
        yielded = limiter.sample(++sequence, now, 0.44f, 0.28f, true);
        now += 5;
    }
    TEST_ASSERT_TRUE(yielded);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(80, now - started);
}

void test_an_extension_yields_once() {
    // The brake that ends the stroke is still an extension and draws current
    // of its own. A second yield would be taken by the retraction.
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 30, 0.2f, 1.0f, true);
    TEST_ASSERT_TRUE(feed(limiter, sequence, now, 3, 2.0f, 1.0f, true));
    // The 40 ms brake, still extending and far over the ceiling.
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 8, 4.0f, 1.0f, true));
    TEST_ASSERT_EQUAL_UINT32(1, limiter.trips());
    // The retraction, then the next extension: it may yield again.
    feed(limiter, sequence, now, 60, 0.3f, 1.0f, false);
    feed(limiter, sequence, now, 30, 0.3f, 1.0f, true);
    TEST_ASSERT_TRUE(feed(limiter, sequence, now, 3, 2.0f, 1.0f, true));
    TEST_ASSERT_EQUAL_UINT32(2, limiter.trips());
}

void test_a_yield_nobody_acted_on_is_raised_again() {
    // The mode did not end the stroke (its task was late): the carriage is
    // still extending 150 ms later and still over the ceiling.
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 30, 0.2f, 1.0f, true);
    TEST_ASSERT_TRUE(feed(limiter, sequence, now, 3, 2.0f, 1.0f, true));
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 28, 2.0f, 1.0f, true));  // 140 ms
    TEST_ASSERT_TRUE(feed(limiter, sequence, now, 8, 2.0f, 1.0f, true));
    TEST_ASSERT_EQUAL_UINT32(2, limiter.trips());
}

void test_the_same_reading_is_counted_once() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    feed(limiter, sequence, now, 30, 0.2f, 1.0f, true);
    for (int i = 0; i < 10; ++i) TEST_ASSERT_FALSE(limiter.sample(7777, now + i, 3.0f, 1.0f, true));
    TEST_ASSERT_EQUAL_UINT32(0, limiter.trips());
}

void test_no_readings_with_a_ceiling_set_stops_the_machine() {
    // The one case that changes the speed: a ceiling that cannot be measured.
    Limiter limiter;
    limiter.tick(0, 1.0f);
    TEST_ASSERT_TRUE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limiter.speedScale());
    limiter.sample(1, 10, 0.2f, 1.0f, false);
    limiter.tick(10, 1.0f);
    TEST_ASSERT_FALSE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
    // The HAT goes quiet.
    limiter.tick(200, 1.0f);
    TEST_ASSERT_FALSE(limiter.stale());
    limiter.tick(300, 1.0f);
    TEST_ASSERT_TRUE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limiter.speedScale());
}

void test_with_the_ceiling_off_nothing_yields() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 200, 9.0f, NAN, true));
    limiter.tick(now + 5000, NAN);
    TEST_ASSERT_FALSE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
    // Switching it off mid-stroke forgets a count in progress.
    feed(limiter, sequence, now, 30, 0.2f, 1.0f, true);
    feed(limiter, sequence, now, 2, 2.0f, 1.0f, true);
    limiter.sample(++sequence, now += 5, 2.0f, NAN, true);
    TEST_ASSERT_FALSE(feed(limiter, sequence, now, 2, 2.0f, 1.0f, true));
}

void test_direction_follows_the_step_counter_in_either_frame() {
    // Stroke Engine frame: extension counts up.
    TravelDirection engine;
    engine.sample(1000, true, 0);
    TEST_ASSERT_FALSE(engine.extending());
    engine.sample(1040, true, 5);
    TEST_ASSERT_TRUE(engine.extending());
    engine.sample(1010, true, 10);
    TEST_ASSERT_TRUE(engine.retracting());
    TEST_ASSERT_FALSE(engine.extending());

    // Native frame (Simple Penetration, Streaming): extension counts down.
    TravelDirection native;
    native.sample(0, false, 0);
    native.sample(-40, false, 5);
    TEST_ASSERT_TRUE(native.extending());
    native.sample(-10, false, 10);
    TEST_ASSERT_TRUE(native.retracting());
}

void test_a_slow_stroke_keeps_its_direction_between_steps() {
    // One step every 20 ms: three samples in four see no movement.
    TravelDirection slow;
    slow.sample(0, true, 0);
    int position = 0;
    for (uint32_t now = 5; now <= 400; now += 5) {
        if (now % 20 == 0) ++position;
        slow.sample(position, true, now);
        if (now >= 20) TEST_ASSERT_TRUE(slow.extending());
    }
    // Stopped: the direction lapses after 60 ms without a step.
    for (uint32_t now = 405; now <= 460; now += 5) slow.sample(position, true, now);
    TEST_ASSERT_TRUE(slow.extending());
    slow.sample(position, true, 470);
    TEST_ASSERT_FALSE(slow.extending());
    TEST_ASSERT_FALSE(slow.retracting());
}

void test_translating_the_counter_into_the_other_frame_is_not_movement() {
    // Entering Stroke Engine mirrors the counter with the motor stopped.
    TravelDirection travel;
    travel.sample(-2000, false, 0);
    travel.sample(-2000, false, 5);
    travel.sample(1900, true, 10);  // same place, other frame
    TEST_ASSERT_FALSE(travel.extending());
    TEST_ASSERT_FALSE(travel.retracting());
    travel.sample(1930, true, 15);
    TEST_ASSERT_TRUE(travel.extending());
}

void test_a_counter_jump_is_not_movement() {
    // Top speed 20,000 steps a second: a 5 ms sample covers 100 steps. The
    // check allows twice the top speed with one sample of slack, 400 steps.
    TravelDirection travel(60, 20000);
    travel.sample(1000, true, 0);
    travel.sample(1090, true, 5);  // 18,000 steps/s: travel
    TEST_ASSERT_TRUE(travel.extending());
    travel.sample(-1210, true, 10);  // the counter was set while it ran
    TEST_ASSERT_FALSE(travel.extending());
    TEST_ASSERT_FALSE(travel.retracting());
    travel.sample(-1150, true, 15);  // travel again, from the new count
    TEST_ASSERT_TRUE(travel.extending());

    // A late timer sees more ground covered between samples: still travel.
    TravelDirection late(60, 20000);
    late.sample(0, true, 0);
    late.sample(700, true, 40);  // 17,500 steps/s over 40 ms
    TEST_ASSERT_TRUE(late.extending());

    // Without a top speed every step counts, as before.
    TravelDirection unchecked;
    unchecked.sample(0, true, 0);
    unchecked.sample(50000, true, 5);
    TEST_ASSERT_TRUE(unchecked.extending());
}

void test_direction_starts_again_after_a_reset() {
    // Homing owns the counter: the limiter forgets it. The first sample
    // afterwards is only a reference, wherever the counter now is.
    TravelDirection travel(60, 20000);
    travel.sample(0, false, 0);
    travel.sample(-50, false, 5);
    TEST_ASSERT_TRUE(travel.extending());
    travel.reset();
    TEST_ASSERT_FALSE(travel.extending());
    TEST_ASSERT_FALSE(travel.retracting());
    travel.sample(-90, false, 10);
    TEST_ASSERT_FALSE(travel.extending());
    travel.sample(-130, false, 15);
    TEST_ASSERT_TRUE(travel.extending());
}

void test_a_yield_is_used_only_while_the_carriage_still_extends() {
    TEST_ASSERT_TRUE(yieldUsable(1000, 1004, true));
    // The stroke finished first: the retraction that has begun is left alone.
    TEST_ASSERT_FALSE(yieldUsable(1000, 1004, false));
    // No yield stored, and one that waited too long.
    TEST_ASSERT_FALSE(yieldUsable(0, 4, true));
    TEST_ASSERT_FALSE(yieldUsable(1000, 1101, true));
}

void test_the_stroke_after_a_yield_always_takes_the_carriage_back() {
    // Stroke Engine frame: extension counts up. The extension began at 400
    // and the limit stopped the carriage at 2000.
    // The pattern's own next target is behind the carriage: its retraction.
    TEST_ASSERT_EQUAL_INT32(400, strokeAfterYield(400, 2000, 400));
    TEST_ASSERT_EQUAL_INT32(1999, strokeAfterYield(1999, 2000, 400));
    // Its next target is still ahead (Insist on its way in), or exactly
    // where the carriage is: back to where the extension began.
    TEST_ASSERT_EQUAL_INT32(400, strokeAfterYield(3500, 2000, 400));
    TEST_ASSERT_EQUAL_INT32(400, strokeAfterYield(2000, 2000, 400));
    // Never a push: with no ground behind it the carriage stays put.
    TEST_ASSERT_EQUAL_INT32(2000, strokeAfterYield(3500, 2000, 2600));
}

void test_chart_adds_one_column_per_interval_holding_the_peak() {
    Chart chart;
    TEST_ASSERT_FALSE(chart.add(10, 1000));
    TEST_ASSERT_FALSE(chart.add(40, 1008));   // the peak of this column
    TEST_ASSERT_FALSE(chart.add(20, 1016));
    TEST_ASSERT_EQUAL(0, chart.count());
    TEST_ASSERT_TRUE(chart.add(5, 1033));
    TEST_ASSERT_EQUAL(1, chart.count());
    TEST_ASSERT_EQUAL_UINT8(40, chart.values()[0]);
    // The next column starts empty.
    TEST_ASSERT_TRUE(chart.add(7, 1066));
    TEST_ASSERT_EQUAL_UINT8(7, chart.values()[1]);
    // Out of range readings are clamped.
    chart.add(250, 1070);
    chart.add(-5, 1099);
    TEST_ASSERT_EQUAL_UINT8(100, chart.values()[2]);
}

void test_chart_scrolls_when_full_and_keeps_the_newest_at_the_end() {
    Chart chart;
    uint32_t now = 0;
    chart.add(0, now);
    for (int value = 1; value <= Chart::columns + 10; ++value) {
        now += Chart::columnMs;
        chart.add(value > 100 ? 100 : value, now);
    }
    TEST_ASSERT_EQUAL(Chart::columns, chart.count());
    // Columns hold the reading that closed the one before: 11 .. 90.
    TEST_ASSERT_EQUAL_UINT8(11, chart.values()[0]);
    TEST_ASSERT_EQUAL_UINT8(90, chart.values()[Chart::columns - 1]);
}

void test_a_flat_chart_does_not_ask_for_a_redraw() {
    // At rest the trace scrolls over itself: nothing on screen changes.
    Chart chart;
    uint32_t now = 0;
    chart.add(0, now);
    for (int i = 0; i < 200; ++i) TEST_ASSERT_FALSE(chart.add(0, now += Chart::columnMs));
    // A reading appears, then scrolls out again.
    chart.add(30, now += 5);
    TEST_ASSERT_TRUE(chart.add(0, now += Chart::columnMs));
    for (int i = 0; i < Chart::columns - 1; ++i) TEST_ASSERT_TRUE(chart.add(0, now += Chart::columnMs));
    TEST_ASSERT_TRUE(chart.add(0, now += Chart::columnMs));   // the last trace of it leaves
    TEST_ASSERT_FALSE(chart.add(0, now += Chart::columnMs));
    chart.reset();
    TEST_ASSERT_EQUAL(0, chart.count());
}

// A buffer-only U8g2 display, as the firmware's 128x64 OLED sets it up.
static uint8_t noBus(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

static bool lit(u8g2_t *u8g2, int x, int y) {
    return (u8g2_GetBufferPtr(u8g2)[(y / 8) * 128 + x] >> (y % 8)) & 1;
}

static ui::PlayControlsData strokeEnginePage() {
    ui::PlayControlsData data{};
    data.speed = 45; data.stroke = 60; data.sensation = 50; data.depth = 80;
    data.activeControl = ui::PlayControl::STROKE;
    data.isStrokeEngine = true;
    data.headerText = "Simple Stroke";
    data.speedLabel = "Speed"; data.strokeLabel = "Stroke"; data.timeStr = "00:30";
    return data;
}

void test_play_screen_draws_the_load_trace_and_the_limit_line() {
    u8g2_t u8g2;
    u8g2_Setup_ssd1306_128x64_noname_f(&u8g2, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(&u8g2);

    // Newest reading 50 %, the one before it 0 %, a limit at 30 %.
    Chart chart;
    uint32_t now = 0;
    chart.add(0, now);
    chart.add(0, now += Chart::columnMs);
    chart.add(50, now += 1);
    chart.add(0, now += Chart::columnMs);
    auto data = strokeEnginePage();
    data.showForce = true;
    data.force = 30;
    data.forceTrace = chart.values();
    data.forceTraceCount = chart.count();
    ui::drawPlayControls(&u8g2, data);

    const int right = ui::FORCE_CHART_X + ui::FORCE_CHART_W - 1;
    const int base = ui::FORCE_CHART_Y + ui::FORCE_CHART_H - 1;
    const int span = ui::FORCE_CHART_H - 2;
    // The newest column is at the right edge, half the chart high.
    TEST_ASSERT_TRUE(lit(&u8g2, right, base));
    TEST_ASSERT_TRUE(lit(&u8g2, right, base - span / 2 + 1));
    TEST_ASSERT_FALSE(lit(&u8g2, right, base - span / 2 - 2));
    // The column before it is empty above the baseline.
    TEST_ASSERT_TRUE(lit(&u8g2, right - 1, base));
    TEST_ASSERT_FALSE(lit(&u8g2, right - 1, base - 3));
    // The limit is a dotted line at 30 % of the height, across the chart.
    const int level = base - (30 * span + 50) / 100;
    TEST_ASSERT_TRUE(lit(&u8g2, ui::FORCE_CHART_X, level));
    TEST_ASSERT_FALSE(lit(&u8g2, ui::FORCE_CHART_X + 1, level));
    TEST_ASSERT_TRUE(lit(&u8g2, ui::FORCE_CHART_X + 3, level));
    // Where the trace is above the line, the dot shows as a gap in it.
    int dotted = right - (right - ui::FORCE_CHART_X) % 3;
    if (dotted == right) TEST_ASSERT_FALSE(lit(&u8g2, right, level));

    // With the limit off there is a trace and no line.
    data.force = 100;
    ui::drawPlayControls(&u8g2, data);
    TEST_ASSERT_TRUE(lit(&u8g2, right, base - span / 2 + 1));
    TEST_ASSERT_FALSE(lit(&u8g2, ui::FORCE_CHART_X, level));
}

void test_play_screen_without_a_hat_is_unchanged() {
    // No trace: the page is exactly the page 1.0.74 drew. (U8g2 keeps one
    // static buffer per display type, so the first page is copied out.)
    u8g2_t u8g2;
    u8g2_Setup_ssd1306_128x64_noname_f(&u8g2, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(&u8g2);
    auto data = strokeEnginePage();
    ui::drawPlayControls(&u8g2, data);
    uint8_t without[1024];
    memcpy(without, u8g2_GetBufferPtr(&u8g2), sizeof(without));

    // The chart fits between the labels and the timer: it touches no pixel
    // the page already uses, in any of the bar layouts.
    Chart chart;
    uint32_t now = 0;
    chart.add(0, now);
    for (int i = 0; i < Chart::columns; ++i) chart.add(100, now += Chart::columnMs);
    for (const auto control : {ui::PlayControl::STROKE, ui::PlayControl::DEPTH,
                               ui::PlayControl::SENSATION, ui::PlayControl::FORCE}) {
        for (const bool showForce : {false, true}) {
            if (control == ui::PlayControl::FORCE && !showForce) continue;
            data = strokeEnginePage();
            data.activeControl = control;
            data.showForce = showForce;
            data.force = 100;
            ui::drawPlayControls(&u8g2, data);
            memcpy(without, u8g2_GetBufferPtr(&u8g2), sizeof(without));
            data.forceTrace = chart.values();
            data.forceTraceCount = chart.count();
            ui::drawPlayControls(&u8g2, data);
            const uint8_t *with = u8g2_GetBufferPtr(&u8g2);
            for (int y = 0; y < 64; ++y)
                for (int x = 0; x < 128; ++x) {
                    const bool inside = x >= ui::FORCE_CHART_X && x < ui::FORCE_CHART_X + ui::FORCE_CHART_W &&
                                        y >= ui::FORCE_CHART_Y && y < ui::FORCE_CHART_Y + ui::FORCE_CHART_H;
                    const bool before = (without[(y / 8) * 128 + x] >> (y % 8)) & 1;
                    const bool after = (with[(y / 8) * 128 + x] >> (y % 8)) & 1;
                    if (inside ? before : before != after) {
                        char where[80];
                        snprintf(where, sizeof(where), "%s at %d,%d (control %d, force bar %d)",
                                 inside ? "the page already draws inside the chart" : "the chart drew outside its area",
                                 x, y, static_cast<int>(control), showForce ? 1 : 0);
                        TEST_FAIL_MESSAGE(where);
                    }
                }
        }
    }
}

void test_brake_stops_within_the_time_but_never_gentler_than_the_stroke() {
    // 100 mm/s at 20 steps/mm, stopped in 40 ms: 2 mm of travel.
    TEST_ASSERT_EQUAL_UINT32(50000, brakeAcceleration(2000, 1000, 40, 1000000));
    // 660 mm/s: 16.5 m/s2, about what the pattern's own turn-around uses.
    TEST_ASSERT_EQUAL_UINT32(330000, brakeAcceleration(13200, 1000, 40, 1000000));
    // The stroke's own ramp already stops sooner.
    TEST_ASSERT_EQUAL_UINT32(90000, brakeAcceleration(2000, 90000, 40, 1000000));
    // Never above the machine's limit.
    TEST_ASSERT_EQUAL_UINT32(1000000, brakeAcceleration(60000, 1000, 40, 1000000));
    TEST_ASSERT_EQUAL_UINT32(1, brakeAcceleration(0, 0, 0, 1000000));
}

void test_a_yield_nobody_took_in_time_is_dropped() {
    TEST_ASSERT_TRUE(yieldCurrent(1000, 1000));
    TEST_ASSERT_TRUE(yieldCurrent(1000, 1100));
    TEST_ASSERT_FALSE(yieldCurrent(1000, 1101));
    // millis() wrapping between the yield and the mode taking it.
    TEST_ASSERT_TRUE(yieldCurrent(0xFFFFFFF0u, 0x00000010u));
    TEST_ASSERT_FALSE(yieldCurrent(0xFFFFFFF0u, 0x00000100u));
}

struct FakeAxis {
    bool running = true;
    uint32_t acceleration = 4000;
    uint32_t speedMilliHz = 2000000;
    int applied = 0, stops = 0;
    uint32_t stopAcceleration = 0;
    bool isRunning() { return running; }
    uint32_t getAcceleration() { return acceleration; }
    int8_t setAcceleration(int32_t value) { acceleration = value; return 0; }
    uint32_t getSpeedInMilliHz() { return speedMilliHz; }
    void applySpeedAcceleration() { ++applied; }
    void stopMoveForOwner(uint64_t, bool (*)(uint64_t)) { ++stops; stopAcceleration = acceleration; }
};

void test_end_stroke_brakes_then_restores_the_ramp() {
    FakeAxis axis;
    int waits = 0;
    endStroke(axis, 1000000, 1, nullptr, [&] {
        if (++waits == 3) axis.running = false;
        return true;
    });
    TEST_ASSERT_EQUAL(1, axis.stops);
    TEST_ASSERT_EQUAL(1, axis.applied);
    TEST_ASSERT_EQUAL_UINT32(50000, axis.stopAcceleration);
    TEST_ASSERT_EQUAL_UINT32(4000, axis.acceleration);
    TEST_ASSERT_EQUAL(3, waits);
}

void test_end_stroke_leaves_a_stopped_axis_alone_and_gives_up_when_told() {
    FakeAxis stopped;
    stopped.running = false;
    endStroke(stopped, 1000000, 1, nullptr, [] { return true; });
    TEST_ASSERT_EQUAL(0, stopped.stops);

    FakeAxis stuck;
    int waits = 0;
    endStroke(stuck, 1000000, 1, nullptr, [&] { return ++waits < 5; });
    TEST_ASSERT_EQUAL(5, waits);
    TEST_ASSERT_EQUAL_UINT32(4000, stuck.acceleration);
}

void test_force_joins_the_stroke_engine_click_cycle_only_when_offered() {
    // Stroke 0, Depth 1, Sensation 2, Buffer 3 (Streaming only), Force 4.
    TEST_ASSERT_EQUAL(1, nextStrokeEngineControl(0, false));
    TEST_ASSERT_EQUAL(2, nextStrokeEngineControl(1, false));
    TEST_ASSERT_EQUAL(0, nextStrokeEngineControl(2, false));
    TEST_ASSERT_EQUAL(4, nextStrokeEngineControl(2, true));
    TEST_ASSERT_EQUAL(0, nextStrokeEngineControl(4, true));
    // The ceiling was switched off while the knob was on Force.
    TEST_ASSERT_EQUAL(0, nextStrokeEngineControl(4, false));
}

void test_warm_up_mode_is_listed_only_with_a_hat() {
    Menu rows[Menu::NUM_OPTIONS];
    const int without = visibleMenuOptions(false, rows);
    TEST_ASSERT_EQUAL(Menu::NUM_OPTIONS - 3, without);
    for (int row = 0; row < without; ++row) {
        TEST_ASSERT_TRUE(rows[row] != Menu::WarmUp);
        // Without a HAT the menu is exactly what it was before.
        TEST_ASSERT_EQUAL(row, rows[row]);
    }
    const int with = visibleMenuOptions(true, rows);
    TEST_ASSERT_EQUAL(Menu::NUM_OPTIONS - 2, with);
    TEST_ASSERT_EQUAL(Menu::SimplePenetration, rows[0]);
    TEST_ASSERT_EQUAL(Menu::StrokeEngine, rows[1]);
    TEST_ASSERT_EQUAL(Menu::WarmUp, rows[2]);
    TEST_ASSERT_EQUAL(Menu::Streaming, rows[3]);
    TEST_ASSERT_EQUAL_STRING("Warm Up Mode", menuStrings[Menu::WarmUp]);
    TEST_ASSERT_EQUAL(2, menuRowOf(Menu::WarmUp, rows, with));
    // Selected, then the HAT stopped answering: fall back to the first row.
    const int gone = visibleMenuOptions(false, rows);
    TEST_ASSERT_EQUAL(0, menuRowOf(Menu::WarmUp, rows, gone));
}

void test_bluetooth_rows_follow_wifi_setup_only_when_pairing() {
    Menu rows[Menu::NUM_OPTIONS];
    // Builds without pairing (development, OSSM ALT) list neither row.
    const int open = visibleMenuOptions(true, rows, false);
    for (int row = 0; row < open; ++row) {
        TEST_ASSERT_TRUE(rows[row] != Menu::BluetoothPairing);
        TEST_ASSERT_TRUE(rows[row] != Menu::ForgetBluetooth);
    }
    const int paired = visibleMenuOptions(false, rows, true);
    TEST_ASSERT_EQUAL(Menu::NUM_OPTIONS - 1, paired);
    const int wifi = menuRowOf(Menu::WiFiSetup, rows, paired);
    TEST_ASSERT_EQUAL(Menu::BluetoothPairing, rows[wifi + 1]);
    TEST_ASSERT_EQUAL(Menu::ForgetBluetooth, rows[wifi + 2]);
    TEST_ASSERT_EQUAL(Menu::Help, rows[wifi + 3]);
    TEST_ASSERT_EQUAL_STRING("Bluetooth Pairing", menuStrings[Menu::BluetoothPairing]);
    TEST_ASSERT_EQUAL_STRING("Forget Bluetooth", menuStrings[Menu::ForgetBluetooth]);
    // Every option fits, with a HAT too.
    TEST_ASSERT_EQUAL(Menu::NUM_OPTIONS, visibleMenuOptions(true, rows, true));
    TEST_ASSERT_EQUAL(Menu::WarmUp, rows[2]);
}

void test_existing_menu_values_did_not_move() {
    // These values are also sent over BLE.
    TEST_ASSERT_EQUAL(0, Menu::SimplePenetration);
    TEST_ASSERT_EQUAL(1, Menu::StrokeEngine);
    TEST_ASSERT_EQUAL(2, Menu::Streaming);
    TEST_ASSERT_EQUAL(8, Menu::SavedPatterns);
    TEST_ASSERT_EQUAL(9, Menu::WarmUp);
    TEST_ASSERT_EQUAL(10, Menu::BluetoothPairing);
    TEST_ASSERT_EQUAL(11, Menu::ForgetBluetooth);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_setting_is_clamped_and_100_is_off);
    RUN_TEST(test_the_setting_rises_gently_at_the_low_end);
    RUN_TEST(test_ceiling_scales_between_the_two_currents);
    RUN_TEST(test_free_travel_is_not_load);
    RUN_TEST(test_the_speed_a_reading_belongs_to_is_the_recent_peak);
    RUN_TEST(test_a_reading_maps_back_onto_the_settings_scale);
    RUN_TEST(test_brief_spike_does_not_yield);
    RUN_TEST(test_three_readings_over_the_ceiling_end_an_extending_stroke);
    RUN_TEST(test_reaching_the_ceiling_never_reduces_the_speed);
    RUN_TEST(test_a_retracting_stroke_is_never_cut_short);
    RUN_TEST(test_a_stopped_carriage_does_not_yield);
    RUN_TEST(test_the_turn_around_before_an_extension_does_not_end_it);
    RUN_TEST(test_a_fast_stroke_is_ended_while_there_is_stroke_left_to_save);
    RUN_TEST(test_an_extension_yields_once);
    RUN_TEST(test_a_yield_nobody_acted_on_is_raised_again);
    RUN_TEST(test_the_same_reading_is_counted_once);
    RUN_TEST(test_no_readings_with_a_ceiling_set_stops_the_machine);
    RUN_TEST(test_with_the_ceiling_off_nothing_yields);
    RUN_TEST(test_direction_follows_the_step_counter_in_either_frame);
    RUN_TEST(test_a_slow_stroke_keeps_its_direction_between_steps);
    RUN_TEST(test_translating_the_counter_into_the_other_frame_is_not_movement);
    RUN_TEST(test_a_counter_jump_is_not_movement);
    RUN_TEST(test_direction_starts_again_after_a_reset);
    RUN_TEST(test_a_yield_is_used_only_while_the_carriage_still_extends);
    RUN_TEST(test_the_stroke_after_a_yield_always_takes_the_carriage_back);
    RUN_TEST(test_chart_adds_one_column_per_interval_holding_the_peak);
    RUN_TEST(test_chart_scrolls_when_full_and_keeps_the_newest_at_the_end);
    RUN_TEST(test_a_flat_chart_does_not_ask_for_a_redraw);
    RUN_TEST(test_play_screen_draws_the_load_trace_and_the_limit_line);
    RUN_TEST(test_play_screen_without_a_hat_is_unchanged);
    RUN_TEST(test_brake_stops_within_the_time_but_never_gentler_than_the_stroke);
    RUN_TEST(test_a_yield_nobody_took_in_time_is_dropped);
    RUN_TEST(test_end_stroke_brakes_then_restores_the_ramp);
    RUN_TEST(test_end_stroke_leaves_a_stopped_axis_alone_and_gives_up_when_told);
    RUN_TEST(test_force_joins_the_stroke_engine_click_cycle_only_when_offered);
    RUN_TEST(test_warm_up_mode_is_listed_only_with_a_hat);
    RUN_TEST(test_bluetooth_rows_follow_wifi_setup_only_when_pairing);
    RUN_TEST(test_existing_menu_values_did_not_move);
    return UNITY_END();
}
