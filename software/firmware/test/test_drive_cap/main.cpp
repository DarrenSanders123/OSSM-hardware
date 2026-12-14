#include <unity.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "../../src/services/ossmHatProtocol.hpp"
#include "../../src/services/ossmHatTxAudit.hpp"
#include "drive_cap_logic.h"
#include "force_limit_logic.h"

void setUp() {}
void tearDown() {}

using namespace drive_cap;

namespace {

const Model model;

// The cap, in register units, for a Force Limit setting under a pattern of
// this top speed on the reference supply.
uint16_t capFor(float percent, float patternMmS) {
    return select(model, force_limit::shareOfPercent(percent), 560, 19.2f, false, runningPercent(patternMmS));
}
const float warmUp = force_limit::warmUpPercent;

// Test Rig Thailand, 2026-12-07: a cap of 12 % held a wall at 0.064 A and one
// of 15 % at 0.152 A (the drive reported 11.72 % and 14.65 %).
void test_press_cap_matches_the_measured_stall_currents() {
    TEST_ASSERT_FLOAT_WITHIN(0.4f, 11.72f, pressPercent(model, 0.064f, 19.2f));
    TEST_ASSERT_FLOAT_WITHIN(0.4f, 14.65f, pressPercent(model, 0.152f, 19.2f));
    TEST_ASSERT_TRUE(std::isnan(pressPercent(model, 0.0f, 19.2f)));
    TEST_ASSERT_TRUE(std::isnan(pressPercent(model, NAN, 19.2f)));
}

void test_a_stiffer_supply_needs_less_output_for_the_same_push() {
    const float at19 = pressPercent(model, 0.2f, 19.2f);
    const float at24 = pressPercent(model, 0.2f, 24.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, at19 * 19.2f / 24.0f, at24);
    // A reading that cannot be a supply voltage changes nothing.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, at19, pressPercent(model, 0.2f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, at19, pressPercent(model, 0.2f, NAN));
}

void test_the_cap_follows_the_settled_supply_not_each_reading() {
    SupplyAverage supply;
    TEST_ASSERT_TRUE(std::isnan(supply.volts()));
    supply.sample(19.2f, 0);
    TEST_ASSERT_EQUAL_FLOAT(19.2f, supply.volts());
    // One turn-round of a fast pattern pumps the supply to 25 V for 50 ms.
    supply.sample(25.0f, 25);
    supply.sample(25.0f, 50);
    supply.sample(19.2f, 75);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 19.2f, supply.volts());
    // A fast pattern doing that seven times a second for ten seconds: still
    // the supply's own level, not the average of the two.
    uint32_t now = 100;
    for (; now <= 10000; now += 25) supply.sample((now / 25) % 6 < 2 ? 25.0f : 19.2f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 19.3f, supply.volts());
    // A supply that stays higher is followed within half a minute.
    for (; now <= 50000; now += 25) supply.sample(24.0f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 24.0f, supply.volts());
    // A lower one at once.
    for (; now <= 51000; now += 25) supply.sample(19.2f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 19.2f, supply.volts());
    // A reading that cannot be a supply voltage changes nothing.
    supply.sample(NAN, 51025);
    supply.sample(0.0f, 51050);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 19.2f, supply.volts());
}

void test_register_is_a_whole_percent_within_the_drives_own_value() {
    TEST_ASSERT_EQUAL_UINT16(120, toRegister(11.2f, 560));
    TEST_ASSERT_EQUAL_UINT16(120, toRegister(12.0f, 560));
    TEST_ASSERT_EQUAL_UINT16(130, toRegister(12.01f, 560));
    // Never above the drive's own value, which is passed through as it is.
    TEST_ASSERT_EQUAL_UINT16(560, toRegister(56.0f, 560));
    TEST_ASSERT_EQUAL_UINT16(565, toRegister(80.0f, 565));
    TEST_ASSERT_EQUAL_UINT16(565, toRegister(NAN, 565));
    // Never below the lowest cap that still moves a carriage.
    TEST_ASSERT_EQUAL_UINT16(minimumRegister, toRegister(1.0f, 560));
    TEST_ASSERT_EQUAL_UINT16(minimumRegister, toRegister(-3.0f, 560));
    // The units digit is the stall alarm time: a cap never sets one.
    TEST_ASSERT_EQUAL_UINT16(0, toRegister(17.3f, 565) % 10);
}

void test_a_short_move_peaks_below_its_cruise_speed() {
    // 10 mm at 1000 mm/s2 from rest: sqrt(1000 x 10) = 100 mm/s.
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, plannedPeakMmS(0, 400.0f, 1000.0f, 10.0f));
    // A long one reaches cruise.
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 400.0f, plannedPeakMmS(0, 400.0f, 1000.0f, 500.0f));
    // Never below the speed it already has.
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 80.0f, plannedPeakMmS(80.0f, 400.0f, 1000.0f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 400.0f, plannedPeakMmS(0, -400.0f, 0.0f, 10.0f));
}

void test_envelope_holds_the_peak_then_lets_it_go() {
    Envelope envelope;
    float position = 0;
    uint32_t now = 0;
    // 100 mm/s for 200 ms.
    for (; now <= 200; now += 5) {
        envelope.sample(position, now);
        position += 0.5f;
    }
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, envelope.speedMmS());
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, envelope.peakSpeedMmS());
    // Stopped: the peak stays for the hold time.
    for (; now <= 1500; now += 5) envelope.sample(position, now);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, envelope.speedMmS());
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, envelope.peakSpeedMmS());
    // ...and is gone a few seconds later.
    for (; now <= 9000; now += 5) envelope.sample(position, now);
    TEST_ASSERT_TRUE(envelope.peakSpeedMmS() < 2.0f);
}

void test_envelope_counts_speeding_up_not_slowing_down() {
    Envelope envelope;
    float position = 0, speed = 0;
    uint32_t now = 0;
    // 1000 mm/s2 up to 100 mm/s...
    for (; now < 100; now += 5) {
        envelope.sample(position, now);
        speed += 5.0f;
        position += speed * 0.005f;
    }
    const float gained = envelope.peakAccelMmS2();
    TEST_ASSERT_FLOAT_WITHIN(250.0f, 1000.0f, gained);
    // ...then a brake four times as steep.
    for (; now < 130 && speed > 0; now += 5) {
        envelope.sample(position, now);
        speed -= 20.0f;
        if (speed < 0) speed = 0;
        position += speed * 0.005f;
    }
    for (; now < 200; now += 5) envelope.sample(position, now);
    TEST_ASSERT_EQUAL_FLOAT(gained, envelope.peakAccelMmS2());
}

void test_envelope_ignores_the_counter_being_set() {
    Envelope envelope;
    envelope.sample(0, 0);
    envelope.sample(0, 20);
    envelope.sample(-170.0f, 40);  // translated into the other frame
    envelope.sample(-170.0f, 60);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, envelope.peakSpeedMmS());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, envelope.speedMmS());
}

void test_a_planned_move_raises_the_envelope_before_it_gets_going() {
    Envelope envelope;
    envelope.sample(0, 0);
    envelope.plan(250.0f, 3000.0f, 5);
    TEST_ASSERT_EQUAL_FLOAT(250.0f, envelope.peakSpeedMmS());
    TEST_ASSERT_EQUAL_FLOAT(3000.0f, envelope.peakAccelMmS2());
    envelope.plan(NAN, NAN, 10);
    TEST_ASSERT_EQUAL_FLOAT(250.0f, envelope.peakSpeedMmS());
}

void test_command_history_gives_the_position_at_a_readings_own_time() {
    CommandHistory history;
    float where = 0;
    TEST_ASSERT_FALSE(history.at(0, where));
    for (uint32_t now = 1000; now <= 1100; now += 5) history.add((now - 1000) * 0.1f, now);
    TEST_ASSERT_TRUE(history.at(1050, where));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, where);
    TEST_ASSERT_TRUE(history.at(1052, where));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.2f, where);
    // Ahead of the newest entry, or before the oldest: no answer.
    TEST_ASSERT_FALSE(history.at(1101, where));
    TEST_ASSERT_FALSE(history.at(900, where));
    // Only the newest 64 entries are kept.
    for (uint32_t now = 1105; now <= 2000; now += 5) history.add(0, now);
    TEST_ASSERT_FALSE(history.at(1050, where));
    TEST_ASSERT_TRUE(history.at(1900, where));
}

void test_a_free_carriage_trailing_its_command_is_not_held() {
    PressDetector press;
    // 200 mm/s with the measured 3.5 to 4 mm of lag, carriage keeping up.
    for (uint32_t sequence = 1; sequence < 50; ++sequence)
        TEST_ASSERT_FALSE(press.sample(sequence, 4.0f, 200.0f, 195.0f));
    TEST_ASSERT_EQUAL_UINT32(0, press.presses());
}

void test_a_carriage_left_behind_and_not_moving_is_held_after_two_readings() {
    PressDetector press;
    TEST_ASSERT_FALSE(press.sample(1, 2.5f, 20.0f, 0.5f));
    // The same reading again is not a second one.
    TEST_ASSERT_FALSE(press.sample(1, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_TRUE(press.sample(2, 2.9f, 20.0f, 0.2f));
    TEST_ASSERT_EQUAL_UINT32(1, press.presses());
    TEST_ASSERT_FALSE(press.holdDue());
    // Beyond the bound the mode stops feeding steps.
    TEST_ASSERT_TRUE(press.sample(3, 3.4f, 20.0f, 0.0f));
    TEST_ASSERT_TRUE(press.holdDue());
    TEST_ASSERT_FALSE(press.brakeDue());
    // It stays held while the command is ahead, whatever the speed...
    TEST_ASSERT_TRUE(press.sample(4, 1.0f, -20.0f, 0.0f));
    // ...and ends when the command has come back to the carriage.
    TEST_ASSERT_FALSE(press.sample(5, 0.5f, -20.0f, -1.0f));
    TEST_ASSERT_FALSE(press.holdDue());
}

void test_one_slow_reading_between_fast_ones_is_not_held() {
    PressDetector press;
    TEST_ASSERT_FALSE(press.sample(1, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_FALSE(press.sample(2, 2.5f, 20.0f, 18.0f));
    TEST_ASSERT_FALSE(press.sample(3, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_FALSE(press.pressing());
}

void test_a_motor_turning_round_far_behind_a_fast_pattern_is_not_held() {
    PressDetector press;
    // Simple Penetration at 100 % on a 19 V machine, 2026-12-08: the command
    // is 60 mm ahead and running out at 1500 mm/s while the carriage is
    // still coming back, then turns round at 26000 mm/s2.
    TEST_ASSERT_FALSE(press.sample(1, 55.0f, 1500.0f, -800.0f, 0.0f));
    TEST_ASSERT_FALSE(press.sample(2, 60.0f, 1500.0f, -649.0f, 9400.0f));
    TEST_ASSERT_FALSE(press.sample(3, 62.0f, 1500.0f, 220.0f, 26400.0f));
    TEST_ASSERT_FALSE(press.sample(4, 58.0f, 1500.0f, 811.0f, 19800.0f));
    TEST_ASSERT_EQUAL_UINT32(0, press.presses());
    // The same distance behind and stopped is a hold.
    TEST_ASSERT_FALSE(press.sample(5, 60.0f, 1500.0f, 0.0f, -35000.0f));
    TEST_ASSERT_TRUE(press.sample(6, 62.0f, 1500.0f, 0.0f, 0.0f));
    // A carriage creeping into something soft is one too: it gains nothing
    // like what a free motor does.
    PressDetector soft;
    TEST_ASSERT_FALSE(soft.sample(1, 20.0f, 300.0f, 10.0f, 300.0f));
    TEST_ASSERT_TRUE(soft.sample(2, 26.0f, 300.0f, 14.0f, 180.0f));
    // Without an earlier speed to compare with, the older rule stands.
    PressDetector first;
    TEST_ASSERT_FALSE(first.sample(1, 60.0f, 1500.0f, 0.0f));
    TEST_ASSERT_TRUE(first.sample(2, 60.0f, 1500.0f, 0.0f));
}

void test_a_bad_reading_neither_starts_nor_ends_a_press() {
    PressDetector press;
    press.sample(1, 2.5f, 20.0f, 0.5f);
    TEST_ASSERT_FALSE(press.sample(2, NAN, 20.0f, 0.5f));
    TEST_ASSERT_FALSE(press.sample(3, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_TRUE(press.sample(4, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_TRUE(press.sample(5, NAN, 20.0f, 0.5f));
}

void test_a_stream_far_ahead_of_a_held_carriage_is_braked() {
    PressDetector press;
    press.sample(1, 20.0f, 50.0f, 0.0f);
    press.sample(2, 25.0f, 50.0f, 0.0f);
    TEST_ASSERT_TRUE(press.holdDue());
    TEST_ASSERT_FALSE(press.brakeDue());
    press.sample(3, 31.0f, 50.0f, 0.0f);
    TEST_ASSERT_TRUE(press.brakeDue());
}

void test_retraction_gets_the_drives_own_cap_only_once_the_command_is_back() {
    RetractDetector retract;
    // Command on its way back but still ahead of the held carriage: the
    // drive is still pushing out.
    TEST_ASSERT_FALSE(retract.sample(-20.0f, 3.0f, 20.0f, true, -20.0f, NAN));
    TEST_ASSERT_FALSE(retract.sample(-20.0f, 1.0f, 20.0f, false, -20.0f, NAN));
    // Back at the carriage but not past it: a higher cap would still close
    // up on whatever holds the carriage.
    TEST_ASSERT_FALSE(retract.sample(-20.0f, 0.3f, 20.0f, false, -20.0f, NAN));
    TEST_ASSERT_FALSE(retract.sample(-20.0f, -0.1f, 20.0f, false, -20.0f, NAN));
    // Past the carriage, the drive pulling back: two readings, then up.
    TEST_ASSERT_FALSE(retract.sample(-20.0f, -0.3f, 20.0f, false, -20.0f, NAN));
    TEST_ASSERT_TRUE(retract.sample(-20.0f, -0.4f, 20.0f, false, -20.0f, NAN));
    TEST_ASSERT_TRUE(retract.retracting());
    // The command stops retracting between two readings: down at once.
    retract.commanded(-1.0f);
    TEST_ASSERT_FALSE(retract.retracting());
}

void test_a_fast_pattern_keeps_the_pressing_cap_unless_the_carriage_is_held_in() {
    RetractDetector retract;
    // Trailing a fast retraction by the usual amount: the pressing cap stays.
    TEST_ASSERT_FALSE(retract.sample(-200.0f, -4.0f, 220.0f, false, -190.0f, NAN));
    TEST_ASSERT_FALSE(retract.sample(-200.0f, -4.0f, 220.0f, false, -190.0f, NAN));
    // 14 mm behind and standing still is held in: two readings, then up.
    TEST_ASSERT_FALSE(retract.sample(-200.0f, -12.0f, 220.0f, false, 0.0f, NAN));
    TEST_ASSERT_TRUE(retract.sample(-200.0f, -14.0f, 220.0f, false, 0.0f, NAN));
}

void test_a_carriage_that_is_only_late_is_not_held_in() {
    // 800 mm/s pattern under a flat cap: the command is 40 mm on its way
    // back while the carriage is still flying out.
    RetractDetector flying;
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FALSE(flying.sample(-800.0f, -40.0f, 800.0f, false, 800.0f, 0.0f));
    // ...then it turns round hard: slow for a reading, but coming back.
    RetractDetector turning;
    TEST_ASSERT_FALSE(turning.sample(-800.0f, -60.0f, 800.0f, false, 90.0f, -15000.0f));
    TEST_ASSERT_FALSE(turning.sample(-800.0f, -70.0f, 800.0f, false, -150.0f, -10000.0f));
    TEST_ASSERT_FALSE(turning.sample(-800.0f, -60.0f, 800.0f, false, -600.0f, -19000.0f));
    // Coming back well behind the command is late too, not held.
    RetractDetector late;
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FALSE(late.sample(-800.0f, -40.0f, 800.0f, false, -500.0f, 0.0f));
}

// Stroke Engine's simple stroke: a third of the stroke each for speeding up,
// cruising and slowing down, so the ramps accelerate at 2 v^2 / stroke.
float strokeAccel(float speedMmS, float strokeMm) { return 2.0f * speedMmS * speedMmS / strokeMm; }
int floorFor(float speedMmS, float strokeMm) {
    return static_cast<int>(std::lround(runningPercent(speedMmS, strokeAccel(speedMmS, strokeMm))));
}

void test_the_floor_is_what_a_free_stroke_needs_at_the_patterns_speed() {
    // Never lower for a faster pattern, or for one that accelerates harder.
    for (int speed = 10; speed <= 1000; speed += 10) {
        TEST_ASSERT_TRUE(runningPercent(static_cast<float>(speed)) >= runningPercent(static_cast<float>(speed - 10)));
        for (float accel = 1000.0f; accel <= 50000.0f; accel += 1000.0f)
            TEST_ASSERT_TRUE(runningPercent(static_cast<float>(speed), accel) >=
                             runningPercent(static_cast<float>(speed), accel - 1000.0f) - 0.001f);
    }
    // Slow patterns: the cap clamps the speed itself. 7 % ran 10 mm/s on
    // Test Rig Thailand, 8 % 20, 10 % 33, 11 % 43 and 53, 12 % 63: one or
    // two more than each.
    const float ran[][2] = {{10, 7}, {20, 8}, {33, 10}, {43, 11}, {53, 11}, {63, 12}};
    for (const auto &point : ran) {
        TEST_ASSERT_TRUE(std::lround(runningPercent(point[0])) >= point[1] + 1);
        TEST_ASSERT_TRUE(std::lround(runningPercent(point[0])) <= point[1] + 2);
    }
    // Faster, with gentle ramps: 14 % ran every speed (13 % raced, 12 %
    // crawled).
    TEST_ASSERT_EQUAL_FLOAT(15.0f, runningPercent(70.0f));
    TEST_ASSERT_EQUAL_FLOAT(15.0f, runningPercent(1000.0f));
    TEST_ASSERT_EQUAL_FLOAT(15.0f, runningPercent(300.0f, 2000.0f));
    // The lowest cap that ran each stroke length cleanly at each speed, on
    // the same rig: {stroke mm, speed mm/s, lowest clean cap %}. The floor
    // is one to three above each (32 mm at 800 mm/s ran clean at 22 % once;
    // the next time 23 and 24 % overshot and 25 % all but ran clean).
    const float clean[][3] = {
        {32, 200, 14},  {32, 300, 15},  {32, 400, 16},  {32, 500, 18},  {32, 600, 20},  {32, 800, 25},
        {65, 100, 14},  {65, 300, 14},  {65, 400, 14},  {65, 450, 15},  {65, 500, 15},  {65, 550, 16},
        {65, 600, 16},  {65, 700, 16},  {65, 800, 16},  {65, 850, 16},  {65, 900, 14},
        {130, 300, 14}, {130, 500, 14}, {130, 600, 14}, {130, 700, 15}, {130, 800, 15}, {130, 900, 14},
        {130, 1000, 15},
    };
    for (const auto &point : clean) {
        const int floor = floorFor(point[1], point[0]);
        TEST_ASSERT_TRUE_MESSAGE(floor >= point[2] + 1, "floor too low");
        TEST_ASSERT_TRUE_MESSAGE(floor <= point[2] + 3, "floor too high");
    }
    // Stroke lengths of 65 mm and more stay within the caps the wall
    // contacts were measured at (14 and 17 %) up to the speed the rig runs.
    for (float stroke : {65.0f, 98.0f, 130.0f, 180.0f})
        for (float speed = 50.0f; speed <= 900.0f; speed += 50.0f)
            TEST_ASSERT_TRUE(runningPercent(speed, strokeAccel(speed, stroke)) <= 17.0f);
    // Nothing known about the ramps, or nonsense: the gentle floor.
    TEST_ASSERT_EQUAL_FLOAT(runningPercent(300.0f), runningPercent(300.0f, NAN));
    TEST_ASSERT_EQUAL_FLOAT(runningPercent(300.0f), runningPercent(300.0f, -5.0f));
    TEST_ASSERT_EQUAL_FLOAT(runningPercent(0.0f), runningPercent(NAN));
    TEST_ASSERT_EQUAL_FLOAT(runningPercent(300.0f), runningPercent(-300.0f));
    TEST_ASSERT_EQUAL_FLOAT(runningPercent(300.0f, 9000.0f), runningPercent(-300.0f, 9000.0f));
}

void test_cap_selection() {
    const float share = force_limit::shareOfPercent(warmUp);
    // 0 % is the floor for the pattern's speed, 100 % the drive's own value.
    TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(std::lround(runningPercent(500.0f)) * 10), capFor(0, 500.0f));
    TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(std::lround(runningPercent(20.0f)) * 10), capFor(0, 20.0f));
    TEST_ASSERT_EQUAL_UINT16(560, capFor(100, 500.0f));
    // In between it never falls as the setting rises, and the low end moves
    // in single percents.
    for (float speed : {0.0f, 40.0f, 200.0f, 1000.0f}) {
        for (int percent = 1; percent <= 100; ++percent)
            TEST_ASSERT_TRUE(capFor(percent, speed) >= capFor(percent - 1, speed));
        TEST_ASSERT_TRUE(capFor(10, speed) - capFor(0, speed) <= 10);
        TEST_ASSERT_TRUE(capFor(30, speed) - capFor(0, speed) <= 40);
        TEST_ASSERT_TRUE(capFor(99, speed) >= 540);
    }
    // Warm Up Mode's setting: three percent over the floor.
    TEST_ASSERT_EQUAL_UINT16(180, capFor(warmUp, 200.0f));
    TEST_ASSERT_EQUAL_UINT16(120, capFor(warmUp, 0.0f));
    TEST_ASSERT_EQUAL_UINT16(200, select(model, share, 560, 19.2f, false, 17.0f));
    // A stiffer supply needs less; no reading yet, no scaling.
    TEST_ASSERT_TRUE(select(model, share, 560, 24.0f, false, runningPercent(800.0f)) < capFor(warmUp, 800.0f));
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 800.0f), select(model, share, 560, NAN, false, runningPercent(800.0f)));
    // Retracting, or the limit off: the drive's own value.
    TEST_ASSERT_EQUAL_UINT16(560, select(model, share, 560, 19.2f, true, 15.0f));
    TEST_ASSERT_EQUAL_UINT16(560, select(model, NAN, 560, 19.2f, false, 15.0f));
    TEST_ASSERT_EQUAL_UINT16(560, select(model, 1.0f, 560, 19.2f, false, 15.0f));
    // A drive whose own value is below the floor keeps its own value.
    TEST_ASSERT_EQUAL_UINT16(120, select(model, 0.0f, 120, 19.2f, false, 15.0f));
}

void test_a_reading_sits_on_the_settings_scale_where_a_held_carriage_would_draw_it() {
    for (float floor : {8.0f, 15.0f, 21.0f}) {
        for (int percent = 5; percent < 100; percent += 5) {
            const float share = force_limit::shareOfPercent(percent);
            const float amps = heldAmps(model, settingPercent(model, share, 56.0f, 19.2f, floor));
            TEST_ASSERT_INT_WITHIN(1, percent,
                                   force_limit::percentOfShare(shareOfAmps(model, amps, 56.0f, 19.2f, floor)));
        }
        // Nothing over free travel reads zero; a stall reads the top.
        TEST_ASSERT_EQUAL_FLOAT(0.0f, shareOfAmps(model, 0.0f, 56.0f, 19.2f, floor));
        TEST_ASSERT_EQUAL_FLOAT(1.0f, shareOfAmps(model, 9.0f, 56.0f, 19.2f, floor));
    }
    // The measured pair: a 12 % cap holds a wall at 0.064 A, 15 % at 0.152 A.
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.064f, heldAmps(model, 11.72f));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.152f, heldAmps(model, 14.65f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, heldAmps(model, 5.0f));
}

void test_the_floor_follows_the_pattern_up_at_once_and_down_slowly() {
    FloorLevel floor;
    TEST_ASSERT_EQUAL_FLOAT(8.0f, floor.percent());
    TEST_ASSERT_EQUAL_FLOAT(9.0f, floor.update(9.0f, false, 0));
    TEST_ASSERT_EQUAL_FLOAT(17.0f, floor.update(17.0f, false, 5));
    // A slower half, the end of a move or a pause: not followed.
    TEST_ASSERT_EQUAL_FLOAT(17.0f, floor.update(10.0f, false, 1000));
    TEST_ASSERT_EQUAL_FLOAT(17.0f, floor.update(16.8f, false, 2000));
    TEST_ASSERT_EQUAL_FLOAT(17.0f, floor.update(10.0f, false, 3000));
    TEST_ASSERT_EQUAL_FLOAT(17.0f, floor.update(12.0f, false, 6900));
    // Less for long enough: down to the most it has needed since.
    TEST_ASSERT_EQUAL_FLOAT(12.0f, floor.update(9.0f, false, 7000));
    // Held: it does not move, whichever way the pattern goes.
    TEST_ASSERT_EQUAL_FLOAT(12.0f, floor.update(23.0f, true, 7100));
    TEST_ASSERT_EQUAL_FLOAT(12.0f, floor.update(8.0f, true, 20000));
    TEST_ASSERT_EQUAL_FLOAT(23.0f, floor.update(23.0f, false, 20005));
    floor.reset();
    TEST_ASSERT_EQUAL_FLOAT(8.0f, floor.percent());
}

void test_writer_spaces_writes() {
    Writer writer;
    // Nothing to do.
    TEST_ASSERT_FALSE(writer.due(0, 560, true, 0));
    TEST_ASSERT_FALSE(writer.due(560, 560, true, 0));
    // Any change goes, up or down, and anything while the value is unknown:
    // at the low end of the dial one percent is the whole step.
    TEST_ASSERT_TRUE(writer.due(560, 170, false, 0));
    TEST_ASSERT_TRUE(writer.due(170, 560, false, 0));
    TEST_ASSERT_TRUE(writer.due(170, 0, false, 0));
    TEST_ASSERT_TRUE(writer.due(160, 170, false, 0));
    TEST_ASSERT_TRUE(writer.due(180, 170, false, 0));
    writer.attempted(true, 100);
    TEST_ASSERT_EQUAL_UINT32(1, writer.writes());
    TEST_ASSERT_FALSE(writer.due(170, 300, true, 120));
    TEST_ASSERT_TRUE(writer.due(170, 300, true, 140));
}

void test_a_drifting_supply_does_not_rewrite_the_cap() {
    SupplyAverage supply;
    TEST_ASSERT_TRUE(std::isnan(supply.stepped()));
    supply.sample(19.2f, 0);
    TEST_ASSERT_EQUAL_FLOAT(19.2f, supply.stepped());
    // The level moves by half a volt: not followed.
    for (uint32_t now = 25; now <= 40000; now += 25) supply.sample(19.8f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 19.8f, supply.volts());
    TEST_ASSERT_EQUAL_FLOAT(19.2f, supply.stepped());
    TEST_ASSERT_EQUAL_FLOAT(19.2f, supply.latched());
    // A different supply is.
    for (uint32_t now = 40025; now <= 90000; now += 25) supply.sample(24.0f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 24.0f, supply.stepped());
    supply.reset();
    TEST_ASSERT_TRUE(std::isnan(supply.stepped()));
}

void test_writer_backs_off_and_reports_a_drive_that_does_not_answer() {
    Writer writer;
    writer.attempted(false, 0);
    TEST_ASSERT_FALSE(writer.due(170, 560, true, 100));
    TEST_ASSERT_TRUE(writer.due(170, 560, true, 250));
    TEST_ASSERT_FALSE(writer.unreliable());
    writer.attempted(false, 250);
    writer.attempted(false, 500);
    TEST_ASSERT_TRUE(writer.unreliable());
    TEST_ASSERT_EQUAL_UINT8(3, writer.failures());
    writer.attempted(true, 750);
    TEST_ASSERT_FALSE(writer.unreliable());
    TEST_ASSERT_EQUAL_UINT32(1, writer.writes());
}

std::vector<uint8_t> capWrite(uint16_t value) {
    std::vector<uint8_t> frame(8);
    AimFrame::buildWriteSingle(frame.data(), 1, outputCapRegister, value);
    return frame;
}

void test_a_late_echo_of_our_own_write_is_recognised() {
    const auto request = capWrite(170);
    LateEcho late;
    // Nothing is expected: nothing matches.
    for (uint8_t byte : request) TEST_ASSERT_FALSE(late.push(byte, 0, AimFrame::crc16));
    late.expect(request.data(), 1000);
    // Line noise before the frame does not hide it.
    TEST_ASSERT_FALSE(late.push(0x00, 1050, AimFrame::crc16));
    for (size_t i = 0; i + 1 < request.size(); ++i)
        TEST_ASSERT_FALSE(late.push(request[i], 1050, AimFrame::crc16));
    TEST_ASSERT_TRUE(late.push(request.back(), 1051, AimFrame::crc16));
    // Once.
    for (uint8_t byte : request) TEST_ASSERT_FALSE(late.push(byte, 1060, AimFrame::crc16));
}

void test_a_late_echo_may_carry_the_value_the_drive_kept() {
    const auto request = capWrite(170);
    const auto reply = capWrite(560);  // not applied: answered with its own value
    LateEcho late;
    late.expect(request.data(), 0);
    bool seen = false;
    for (uint8_t byte : reply) seen = late.push(byte, 10, AimFrame::crc16);
    TEST_ASSERT_TRUE(seen);
}

void test_another_masters_write_is_not_taken_for_our_echo() {
    const auto request = capWrite(170);
    LateEcho late;
    late.expect(request.data(), 0);
    std::vector<uint8_t> other(8);
    AimFrame::buildWriteSingle(other.data(), 1, 1, 0);  // the guard's output-off
    for (uint8_t byte : other) TEST_ASSERT_FALSE(late.push(byte, 10, AimFrame::crc16));
    // A corrupted echo is not ours either.
    late.expect(request.data(), 20);
    auto broken = request;
    broken[5] ^= 0x01;
    for (uint8_t byte : broken) TEST_ASSERT_FALSE(late.push(byte, 30, AimFrame::crc16));
    // And it is not waited for forever.
    late.expect(request.data(), 100);
    bool seen = false;
    for (uint8_t byte : request) seen = late.push(byte, 100 + LateEcho::lifetimeMs + 1, AimFrame::crc16) || seen;
    TEST_ASSERT_FALSE(seen);
}

// The bus parser takes a register write it did not expect for another master
// and goes receive-only until reboot. The late echo is what tells them apart.
void test_the_bus_parser_sees_the_echo_on_the_same_byte() {
    const auto request = capWrite(170);
    ossm_hat::Decoder decoder;
    LateEcho late;
    late.expect(request.data(), 0);
    for (size_t i = 0; i < request.size(); ++i) {
        const bool ours = late.push(request[i], 5, AimFrame::crc16);
        const uint8_t events = decoder.push(request[i], 5);
        const bool external = events & ossm_hat::Decoder::ExternalRequest;
        TEST_ASSERT_EQUAL(i + 1 == request.size(), external);
        TEST_ASSERT_EQUAL(external, ours);
    }
}

void test_cap_writes_are_audited_as_their_own_kind() {
    ossm_hat::TxAudit audit;
    const auto request = capWrite(170);
    audit.accepted(request.data(), request.size(), request.size(), 42);
    const auto seen = audit.snapshot();
    TEST_ASSERT_EQUAL_UINT64(1, seen.controlWrites);
    TEST_ASSERT_EQUAL_UINT64(1, seen.outputCapWrites);
    TEST_ASSERT_EQUAL_UINT64(0, seen.setupWrites);
    TEST_ASSERT_EQUAL_UINT64(0, seen.modeWrites);
    TEST_ASSERT_EQUAL_UINT64(0, seen.outputEnables);
    TEST_ASSERT_EQUAL(static_cast<int>(OssmHatControlWriteType::OutputCap), static_cast<int>(seen.lastType));
    TEST_ASSERT_EQUAL_UINT16(0x18, seen.lastRegister);
    TEST_ASSERT_EQUAL_INT32(170, seen.lastValue);
}

void test_a_stopped_stroke_waits_as_long_as_the_pattern_would_have_run() {
    // 60 mm stroke at 20 mm/s and 200 mm/s2, stopped 10 mm short: the
    // pattern would be back at this point 1.0 s later (0.5 s out over
    // the last 10 mm at cruise and the slow-down, and as long back).
    const float whole = moveSeconds(60, 20, 200);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.1f, whole);
    const uint32_t wait = holdMilliseconds(10, 60, 20, 200);
    TEST_ASSERT_UINT32_WITHIN(5, static_cast<uint32_t>((moveSeconds(10, 20, 200) + whole -
                                                       moveSeconds(50, 20, 200)) * 1000), wait);
    TEST_ASSERT_TRUE(wait > 700 && wait < 1500);
    // Stopped right at the start: a whole stroke out and back.
    TEST_ASSERT_UINT32_WITHIN(5, 6200, holdMilliseconds(60, 60, 20, 200));
    // Nothing left: no wait. Direction and units do not matter.
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(0, 60, 20, 200));
    TEST_ASSERT_EQUAL_UINT32(holdMilliseconds(10, 60, 20, 200), holdMilliseconds(-10, -60, 20, 200));
    // Bounded, and safe on values that make no sense.
    TEST_ASSERT_EQUAL_UINT32(10000, holdMilliseconds(500, 500, 1, 1));
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(10, 60, 0, 200));
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(10, 60, 20, 0));
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(NAN, 60, 20, 200));
}

void test_a_cap_that_outlived_a_restart_is_not_taken_for_the_drives_own_value() {
    // Restarted with the motor still powered: the register holds our cap.
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(560, 170));
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(560, 50));
    // Nothing on record: what the drive reports.
    TEST_ASSERT_EQUAL_UINT16(170, originalAtBoot(0, 170));
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(0, 560));
    // The drive was set higher since, or is as recorded: its value wins.
    TEST_ASSERT_EQUAL_UINT16(600, originalAtBoot(560, 600));
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(560, 560));
    // A lower value this firmware never writes (a stall time in the units
    // digit, or under the floor) is the drive's own.
    TEST_ASSERT_EQUAL_UINT16(405, originalAtBoot(560, 405));
    TEST_ASSERT_EQUAL_UINT16(40, originalAtBoot(560, 40));
    // A record that cannot be a cap is ignored.
    TEST_ASSERT_EQUAL_UINT16(170, originalAtBoot(20, 170));
    TEST_ASSERT_EQUAL_UINT16(170, originalAtBoot(9999, 170));
}

// A carriage on a servo: follows the command with the measured 17 ms of lag,
// stops at an obstacle, and its reading reaches the controller every 23 ms,
// 14 ms old.
struct Bench {
    Controller controller;
    uint32_t now = 1000;
    float commanded = 0;       // extension axis, mm
    float carriage = 0;
    float obstacle = 1e9f;
    float limitShare = force_limit::shareOfPercent(force_limit::warmUpPercent);
    bool resting = false;
    uint16_t original = 560;
    uint32_t sequence = 0;
    uint32_t nextReadingAt = 1000;
    float readingMm = 0;
    uint32_t readingAt = 0;
    bool haveReading = false;
    float delayed[4] = {};     // 15 ms of history for the reading's age
    Controller::Output last;
    uint32_t holdYields = 0;
    uint32_t brakeYields = 0;
    uint16_t highestCap = 0;
    uint16_t lowestCap = UINT16_MAX;

    // Advance 5 ms with the command moving at `speed` (mm/s).
    void step(float speed, bool planned = false, float cruise = 0, float accel = 0, float remaining = 0) {
        now += 5;
        commanded += speed * 0.005f;
        carriage += (commanded - carriage) * (5.0f / 17.0f);
        if (carriage > obstacle) carriage = obstacle;
        for (int i = 3; i > 0; --i) delayed[i] = delayed[i - 1];
        delayed[0] = carriage;
        if (now >= nextReadingAt) {
            nextReadingAt = now + 23;
            ++sequence;
            readingMm = delayed[3];
            readingAt = now;
            haveReading = true;
        }
        Controller::Input in;
        in.nowMs = now;
        in.counterValid = true;
        in.commandedMm = commanded;
        in.extending = speed > 0;
        in.planned = planned;
        in.plannedSpeedMmS = cruise;
        in.plannedAccelMmS2 = accel;
        in.remainingMm = remaining;
        in.targetMm = commanded + remaining;
        in.sampleValid = haveReading;
        in.sequence = sequence;
        in.sampledAtMs = readingAt;
        in.sampleAgeMs = 14;
        in.measuredMm = readingMm;
        in.volts = 19.2f;
        in.limitShare = limitShare;
        in.resting = resting;
        in.original = original;
        last = controller.tick(in);
        if (last.holdYield) ++holdYields;
        if (last.brakeYield) ++brakeYields;
        if (last.cap != 0) {
            if (last.cap > highestCap) highestCap = last.cap;
            if (last.cap < lowestCap) lowestCap = last.cap;
        }
    }

    void run(float speed, uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += 5) step(speed);
    }
};

// One ramped move of `distance` mm (signed) as the pulse generator runs it:
// speed up at `accel`, cruise at `cruise`, slow down, stop on the target.
// With `changeAtMm` set, the speed setting changes with that much left to
// go: same target, new speed and acceleration.
void rampedMove(Bench &bench, float distance, float cruise, float accel, float changeAtMm = -1.0f,
                float cruiseAfter = 0, float accelAfter = 0) {
    const float target = bench.commanded + distance;
    const float sign = distance < 0 ? -1.0f : 1.0f;
    float speed = 0;
    for (int guard = 0; guard < 4000; ++guard) {
        const float remaining = (target - bench.commanded) * sign;
        if (remaining <= 0.01f) break;
        if (changeAtMm > 0 && remaining <= changeAtMm) {
            cruise = cruiseAfter;
            accel = accelAfter;
            changeAtMm = -1.0f;
        }
        const float brakeFrom = std::sqrt(2.0f * accel * remaining);
        speed += accel * 0.005f;
        if (speed > cruise) speed = cruise;
        if (speed > brakeFrom) speed = brakeFrom;
        if (speed * 0.005f > remaining) speed = remaining / 0.005f;
        bench.step(sign * speed, true, cruise, accel, sign * (remaining - speed * 0.005f));
    }
}

void test_the_floor_is_sized_by_the_ramp_of_each_move() {
    // Force Limit 0 %: the cap is the floor itself.
    // 65 mm strokes at 800 mm/s (ramps of 41 ms): 17 %, at the start of the
    // move and at its end, where the little speed still to come must not be
    // read as a ramp of a few milliseconds.
    Bench fast;
    fast.limitShare = 0.0f;
    for (int i = 0; i < 6; ++i) {
        rampedMove(fast, i % 2 ? -65.0f : 65.0f, 800.0f, strokeAccel(800.0f, 65.0f));
        if (i == 0) fast.highestCap = 0;  // the first stroke starts from rest
    }
    TEST_ASSERT_EQUAL_UINT16(170, fast.last.cap);
    TEST_ASSERT_EQUAL_UINT16(170, fast.highestCap);
    // 32 mm strokes at 500 mm/s (ramps of 32 ms) need more: 19 %.
    Bench brisk;
    brisk.limitShare = 0.0f;
    for (int i = 0; i < 6; ++i) rampedMove(brisk, i % 2 ? -32.0f : 32.0f, 500.0f, strokeAccel(500.0f, 32.0f));
    TEST_ASSERT_EQUAL_UINT16(190, brisk.last.cap);
    TEST_ASSERT_EQUAL_UINT16(190, brisk.highestCap);
    // The speed setting changes where a stroke is nearly over: the 5 mm
    // still to go are not a ramp of a few milliseconds.
    Bench changed;
    changed.limitShare = 0.0f;
    for (int i = 0; i < 4; ++i) rampedMove(changed, i % 2 ? -98.0f : 98.0f, 900.0f, strokeAccel(900.0f, 98.0f));
    changed.highestCap = 0;
    rampedMove(changed, 98.0f, 900.0f, strokeAccel(900.0f, 98.0f), 5.0f, 1000.0f, strokeAccel(1000.0f, 98.0f));
    for (int i = 0; i < 4; ++i) rampedMove(changed, i % 2 ? 98.0f : -98.0f, 1000.0f, strokeAccel(1000.0f, 98.0f));
    TEST_ASSERT_EQUAL_UINT16(170, changed.highestCap);
    // The speed is turned down in the middle of a stroke. The pattern keeps
    // the acceleration of the faster move for what is left of it; that is
    // not a ramp, and the cap does not go up.
    Bench eased;
    eased.limitShare = 0.0f;
    for (int i = 0; i < 4; ++i) rampedMove(eased, i % 2 ? -65.0f : 65.0f, 1000.0f, strokeAccel(1000.0f, 65.0f));
    const uint16_t fastCap = eased.last.cap;
    TEST_ASSERT_EQUAL_UINT16(190, fastCap);
    eased.highestCap = 0;
    rampedMove(eased, 65.0f, 1000.0f, strokeAccel(1000.0f, 65.0f), 30.0f, 300.0f, strokeAccel(1000.0f, 65.0f));
    for (int i = 0; i < 4; ++i) rampedMove(eased, i % 2 ? 65.0f : -65.0f, 300.0f, strokeAccel(300.0f, 65.0f));
    TEST_ASSERT_EQUAL_UINT16(fastCap, eased.highestCap);
    // The speed is turned up in the last half millimetre of a stroke: what
    // is left of it is not a ramp either.
    Bench tail;
    tail.limitShare = 0.0f;
    for (int i = 0; i < 4; ++i) rampedMove(tail, i % 2 ? -65.0f : 65.0f, 200.0f, strokeAccel(200.0f, 65.0f));
    tail.highestCap = 0;
    rampedMove(tail, 65.0f, 200.0f, strokeAccel(200.0f, 65.0f), 0.4f, 900.0f, strokeAccel(900.0f, 65.0f));
    for (int i = 0; i < 4; ++i) rampedMove(tail, i % 2 ? 65.0f : -65.0f, 900.0f, strokeAccel(900.0f, 65.0f));
    TEST_ASSERT_EQUAL_UINT16(170, tail.highestCap);
    // A slow move at the acceleration of a fast one (the pattern was paused
    // at 100 % and picked up at 20 %) is up to speed within half a
    // millimetre: no ramp.
    Bench resumed;
    resumed.limitShare = 0.0f;
    resumed.run(0.0f, 100);
    rampedMove(resumed, 60.0f, 200.0f, 50000.0f);
    TEST_ASSERT_EQUAL_UINT16(150, resumed.highestCap);
    // Slow strokes get by on the clamp alone, and the cap is up before the
    // first stroke has got going.
    Bench slow;
    slow.limitShare = 0.0f;
    slow.run(0.0f, 100);
    TEST_ASSERT_EQUAL_UINT16(80, slow.last.cap);
    slow.step(0.5f, true, 30.0f, strokeAccel(30.0f, 24.0f), 24.0f);
    TEST_ASSERT_EQUAL_UINT16(110, slow.last.cap);
    // The pattern slows down: the cap follows after four seconds, not at once.
    for (int i = 0; i < 4; ++i) rampedMove(fast, i % 2 ? -65.0f : 65.0f, 200.0f, strokeAccel(200.0f, 65.0f));
    TEST_ASSERT_EQUAL_UINT16(170, fast.last.cap);
    for (int i = 0; i < 14; ++i) rampedMove(fast, i % 2 ? -65.0f : 65.0f, 200.0f, strokeAccel(200.0f, 65.0f));
    TEST_ASSERT_EQUAL_UINT16(150, fast.last.cap);
}

void test_a_slow_stroke_into_a_wall_presses_at_the_cap_and_waits() {
    Bench bench;
    bench.obstacle = 20.0f;
    // 20 mm/s outwards: free for a second, then against the wall.
    bench.run(20.0f, 1000);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(0, bench.holdYields);
    // The cap never left the pressing value for a pattern this slow: the
    // first touch is limited.
    const uint16_t pressing = capFor(warmUp, 20.0f);
    TEST_ASSERT_EQUAL_UINT16(pressing, bench.highestCap);
    TEST_ASSERT_TRUE(bench.lowestCap >= capFor(warmUp, 0.0f));
    uint32_t pressedAfter = 0;
    while (bench.holdYields == 0 && pressedAfter < 1000) {
        bench.step(20.0f);
        pressedAfter += 5;
    }
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_TRUE(bench.last.urgent);
    // The mode is told to stop feeding steps about 3 mm past the wall.
    TEST_ASSERT_EQUAL_UINT32(1, bench.holdYields);
    TEST_ASSERT_FLOAT_WITHIN(1.2f, 3.5f, bench.commanded - bench.obstacle);
    // It brakes and waits: no second yield, the cap stays where it is.
    bench.run(0.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(1, bench.holdYields);
    TEST_ASSERT_EQUAL_UINT16(pressing, bench.highestCap);
    // The pattern comes back: the press ends, then the drive's own cap.
    bool raisedWhilePressing = false;
    for (uint32_t t = 0; t < 600; t += 5) {
        bench.step(-20.0f);
        if (bench.last.pressing && bench.last.cap > pressing) raisedWhilePressing = true;
    }
    TEST_ASSERT_FALSE(raisedWhilePressing);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_TRUE(bench.last.retracting);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
    // Turning round: down again at once, before the next push gets going.
    bench.run(0.0f, 30);
    TEST_ASSERT_EQUAL_UINT16(pressing, bench.last.cap);
    TEST_ASSERT_TRUE(bench.last.urgent);
    TEST_ASSERT_EQUAL_UINT32(1, bench.controller.holds());
}

void test_a_fast_free_stroke_keeps_the_pressing_cap_and_is_not_held() {
    Bench bench;
    // 0 to 200 mm/s at 2000 mm/s2, 300 ms of cruise, and down again.
    float speed = 0;
    while (speed < 200.0f) {
        speed += 10.0f;
        bench.step(speed, true, 200.0f, 2000.0f, 80.0f);
        TEST_ASSERT_FALSE(bench.last.pressing);
    }
    for (int i = 0; i < 60; ++i) {
        bench.step(200.0f, true, 200.0f, 2000.0f, 40.0f);
        TEST_ASSERT_FALSE(bench.last.pressing);
    }
    while (speed > 0) {
        speed -= 10.0f;
        bench.step(speed, true, 200.0f, 2000.0f, 5.0f);
        TEST_ASSERT_FALSE(bench.last.pressing);
    }
    bench.run(0.0f, 200);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(0, bench.holdYields);
    // The cap was at this pattern's value from the first step, before the
    // carriage got going, and never went past it.
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 200.0f), bench.highestCap);
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 200.0f), bench.lowestCap);
    TEST_ASSERT_TRUE(bench.highestCap <= 200);
}

void test_a_fast_stroke_meets_a_wall_with_the_pressing_cap_already_in_force() {
    Bench bench;
    bench.obstacle = 30.0f;
    uint32_t afterContact = 0;
    bool contact = false;
    while (!bench.last.pressing && afterContact < 500) {
        bench.step(200.0f, true, 200.0f, 2000.0f, 60.0f);
        if (bench.carriage >= bench.obstacle) contact = true;
        if (contact) afterContact += 5;
    }
    // The cap was the pressing value before, at and after the contact.
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 200.0f), bench.highestCap);
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 200.0f), bench.last.cap);
    // The hold is recognised within a few readings of the contact.
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_TRUE(afterContact <= 120);
    TEST_ASSERT_TRUE(bench.last.urgent);
    TEST_ASSERT_TRUE(bench.holdYields >= 1);
}

void test_switching_the_limit_off_does_not_raise_the_cap_on_a_held_carriage() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    bench.limitShare = NAN;
    bench.run(0.0f, 200);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(0, bench.last.cap);  // leave the drive as it is
    // Once the command has come back, the drive's own value.
    bench.run(-20.0f, 600);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
}

void test_when_play_ends_a_free_carriage_gets_the_drives_own_cap_back() {
    Bench bench;
    bench.run(20.0f, 500);
    bench.run(0.0f, 300);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_TRUE(bench.last.cap < 560);
    bench.resting = true;
    bench.run(0.0f, 50);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
    TEST_ASSERT_FALSE(bench.last.urgent);
}

void test_when_play_ends_a_held_carriage_keeps_its_cap_until_it_is_free() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    bench.run(0.0f, 200);
    TEST_ASSERT_TRUE(bench.last.pressing);
    bench.resting = true;
    bench.run(0.0f, 2000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(0, bench.last.cap);  // leave the drive as it is
    // Whatever held it is taken away: the carriage closes up on the command
    // at the pressing cap, and only then is the drive's own value asked for.
    bench.obstacle = 1e9f;
    bench.run(0.0f, 600);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
}

void test_without_readings_nothing_is_held_and_nothing_is_raised() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    // The readings stop.
    Controller::Input in;
    in.nowMs = bench.now + 5;
    in.counterValid = true;
    in.commandedMm = bench.commanded;
    in.limitShare = bench.limitShare;
    in.original = bench.original;
    const auto out = bench.controller.tick(in);
    TEST_ASSERT_FALSE(out.pressing);
    TEST_ASSERT_FALSE(out.retracting);
    // The caller keeps its last request in this state (services/forceLimit.cpp);
    // what the controller offers is still not the drive's own value.
    TEST_ASSERT_TRUE(out.cap < 560);
}

void test_a_stream_far_ahead_is_told_to_brake_once() {
    Bench bench;
    bench.obstacle = 5.0f;
    bench.run(50.0f, 1500);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(1, bench.brakeYields);
}

void test_the_counter_changing_frame_forgets_the_motion() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    Controller::Input in;
    in.nowMs = bench.now + 5;
    in.counterValid = false;
    in.limitShare = bench.limitShare;
    in.original = bench.original;
    const auto out = bench.controller.tick(in);
    TEST_ASSERT_FALSE(out.pressing);
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 0.0f), out.cap);
}

void test_a_faster_setting_does_not_raise_the_cap_on_a_held_carriage() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    const uint16_t held = bench.last.cap;
    TEST_ASSERT_EQUAL_UINT16(capFor(warmUp, 20.0f), held);
    // The user turns the speed up while the carriage is held: the next move
    // is planned at 600 mm/s. The cap stays until the carriage is free.
    for (int i = 0; i < 60; ++i) {
        bench.step(0.0f, true, 600.0f, 20000.0f, 50.0f);
        TEST_ASSERT_TRUE(bench.last.pressing);
        TEST_ASSERT_EQUAL_UINT16(held, bench.last.cap);
    }
}

}  // namespace

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_press_cap_matches_the_measured_stall_currents);
    RUN_TEST(test_a_stiffer_supply_needs_less_output_for_the_same_push);
    RUN_TEST(test_the_cap_follows_the_settled_supply_not_each_reading);
    RUN_TEST(test_register_is_a_whole_percent_within_the_drives_own_value);
    RUN_TEST(test_a_short_move_peaks_below_its_cruise_speed);
    RUN_TEST(test_envelope_holds_the_peak_then_lets_it_go);
    RUN_TEST(test_envelope_counts_speeding_up_not_slowing_down);
    RUN_TEST(test_envelope_ignores_the_counter_being_set);
    RUN_TEST(test_a_planned_move_raises_the_envelope_before_it_gets_going);
    RUN_TEST(test_the_floor_is_sized_by_the_ramp_of_each_move);
    RUN_TEST(test_command_history_gives_the_position_at_a_readings_own_time);
    RUN_TEST(test_a_free_carriage_trailing_its_command_is_not_held);
    RUN_TEST(test_a_carriage_left_behind_and_not_moving_is_held_after_two_readings);
    RUN_TEST(test_one_slow_reading_between_fast_ones_is_not_held);
    RUN_TEST(test_a_motor_turning_round_far_behind_a_fast_pattern_is_not_held);
    RUN_TEST(test_a_bad_reading_neither_starts_nor_ends_a_press);
    RUN_TEST(test_a_stream_far_ahead_of_a_held_carriage_is_braked);
    RUN_TEST(test_retraction_gets_the_drives_own_cap_only_once_the_command_is_back);
    RUN_TEST(test_a_fast_pattern_keeps_the_pressing_cap_unless_the_carriage_is_held_in);
    RUN_TEST(test_a_carriage_that_is_only_late_is_not_held_in);
    RUN_TEST(test_the_floor_is_what_a_free_stroke_needs_at_the_patterns_speed);
    RUN_TEST(test_cap_selection);
    RUN_TEST(test_a_reading_sits_on_the_settings_scale_where_a_held_carriage_would_draw_it);
    RUN_TEST(test_the_floor_follows_the_pattern_up_at_once_and_down_slowly);
    RUN_TEST(test_writer_spaces_writes);
    RUN_TEST(test_a_drifting_supply_does_not_rewrite_the_cap);
    RUN_TEST(test_writer_backs_off_and_reports_a_drive_that_does_not_answer);
    RUN_TEST(test_a_late_echo_of_our_own_write_is_recognised);
    RUN_TEST(test_a_late_echo_may_carry_the_value_the_drive_kept);
    RUN_TEST(test_another_masters_write_is_not_taken_for_our_echo);
    RUN_TEST(test_the_bus_parser_sees_the_echo_on_the_same_byte);
    RUN_TEST(test_cap_writes_are_audited_as_their_own_kind);
    RUN_TEST(test_a_stopped_stroke_waits_as_long_as_the_pattern_would_have_run);
    RUN_TEST(test_a_cap_that_outlived_a_restart_is_not_taken_for_the_drives_own_value);
    RUN_TEST(test_a_slow_stroke_into_a_wall_presses_at_the_cap_and_waits);
    RUN_TEST(test_a_fast_free_stroke_keeps_the_pressing_cap_and_is_not_held);
    RUN_TEST(test_a_fast_stroke_meets_a_wall_with_the_pressing_cap_already_in_force);
    RUN_TEST(test_switching_the_limit_off_does_not_raise_the_cap_on_a_held_carriage);
    RUN_TEST(test_when_play_ends_a_free_carriage_gets_the_drives_own_cap_back);
    RUN_TEST(test_when_play_ends_a_held_carriage_keeps_its_cap_until_it_is_free);
    RUN_TEST(test_without_readings_nothing_is_held_and_nothing_is_raised);
    RUN_TEST(test_a_stream_far_ahead_is_told_to_brake_once);
    RUN_TEST(test_the_counter_changing_frame_forgets_the_motion);
    RUN_TEST(test_a_faster_setting_does_not_raise_the_cap_on_a_held_carriage);
    return UNITY_END();
}
