#include <unity.h>
#include "homing_logic.h"
#include "simple_pen_logic.h"
#include "streaming_logic.h"

void setUp(void) {}
void tearDown(void) {}

// ─── calculateMaxStroke ───

void test_calculateMaxStroke_stroke_less_than_depth(void) {
    // stroke=50%, depth=80%, measured=10000 → min(50,80)=50% → 5000
    int32_t result = streaming_logic::calculateMaxStroke(50.0f, 80.0f, 10000.0f);
    TEST_ASSERT_EQUAL_INT32(4000, result);
}

void test_calculateMaxStroke_depth_less_than_stroke(void) {
    // stroke=80%, depth=50%, measured=10000 → min(80,50)=50% → 5000
    int32_t result = streaming_logic::calculateMaxStroke(80.0f, 50.0f, 10000.0f);
    TEST_ASSERT_EQUAL_INT32(4000, result);
}

void test_calculateMaxStroke_both_100(void) {
    // stroke=100%, depth=100%, measured=10000 → 10000
    int32_t result = streaming_logic::calculateMaxStroke(100.0f, 100.0f, 10000.0f);
    TEST_ASSERT_EQUAL_INT32(10000, result);
}

// ─── calculateDepthOffset ───

void test_calculateDepthOffset_full_depth(void) {
    // measured=10000, maxStroke=5000, depthPct=100 → (10000-5000)*1.0 = 5000
    int32_t result = streaming_logic::calculateDepthOffset(10000.0f, 5000, 100.0f);
    TEST_ASSERT_EQUAL_INT32(5000, result);
}

void test_calculateDepthOffset_zero_depth(void) {
    // depthPct=0 → 0
    int32_t result = streaming_logic::calculateDepthOffset(10000.0f, 5000, 0.0f);
    TEST_ASSERT_EQUAL_INT32(-5000, result);
}

// ─── scaleStreamPosition ───

void test_scaleStreamPosition_100_percent(void) {
    // posPercent=100 → -(1-1.0)*maxStroke - depth = -depth
    int32_t maxStroke = 5000;
    int32_t depth = 2000;
    int32_t result = streaming_logic::scaleStreamPosition(100, maxStroke, depth);
    TEST_ASSERT_EQUAL_INT32(-depth, result);
}

void test_scaleStreamPosition_0_percent(void) {
    // posPercent=0 → -(1-0)*maxStroke - depth = -maxStroke - depth
    int32_t maxStroke = 5000;
    int32_t depth = 2000;
    int32_t result = streaming_logic::scaleStreamPosition(0, maxStroke, depth);
    TEST_ASSERT_EQUAL_INT32(-maxStroke - depth, result);
}

void test_scaleStreamPosition_50_percent(void) {
    // posPercent=50 → -(1-0.5)*5000 - 2000 = -2500 - 2000 = -4500
    int32_t maxStroke = 5000;
    int32_t depth = 2000;
    int32_t result = streaming_logic::scaleStreamPosition(50, maxStroke, depth);
    TEST_ASSERT_EQUAL_INT32(-4500, result);
}

// A percentage outside 0-100 is taken as the nearer end.
void test_scaleStreamPosition_clamps_the_percentage(void) {
    const int32_t maxStroke = 5000;
    const int32_t depth = 2000;
    TEST_ASSERT_EQUAL_INT32(streaming_logic::scaleStreamPosition(100, maxStroke, depth),
                            streaming_logic::scaleStreamPosition(141, maxStroke, depth));
    TEST_ASSERT_EQUAL_INT32(streaming_logic::scaleStreamPosition(100, maxStroke, depth),
                            streaming_logic::scaleStreamPosition(255, maxStroke, depth));
    TEST_ASSERT_EQUAL_INT32(streaming_logic::scaleStreamPosition(0, maxStroke, depth),
                            streaming_logic::scaleStreamPosition(-5, maxStroke, depth));
}

// ─── clampToHomedTravel ───
// Native frame: home is 0, the calibrated rail reaches -measuredStrokeSteps.

void test_clampToHomedTravel_leaves_targets_inside_the_travel(void) {
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(0, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(-1, streaming_logic::clampToHomedTravel(-1, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(-4500, streaming_logic::clampToHomedTravel(-4500, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(-10000, streaming_logic::clampToHomedTravel(-10000, 10000.0f));
}

void test_clampToHomedTravel_stops_at_home(void) {
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(1, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(4100, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(INT32_MAX, 10000.0f));
}

void test_clampToHomedTravel_stops_at_the_far_end(void) {
    TEST_ASSERT_EQUAL_INT32(-10000, streaming_logic::clampToHomedTravel(-10001, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(-10000, streaming_logic::clampToHomedTravel(-14100, 10000.0f));
    TEST_ASSERT_EQUAL_INT32(-10000, streaming_logic::clampToHomedTravel(INT32_MIN, 10000.0f));
}

void test_clampToHomedTravel_without_a_measured_travel_holds_home(void) {
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(-500, 0.0f));
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(-500, NAN));
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(-500, INFINITY));
    TEST_ASSERT_EQUAL_INT32(0, streaming_logic::clampToHomedTravel(500, NAN));
}

// Every position a queue entry can hold (0-255), at any stroke and depth,
// ends inside the homed travel once scaled and clamped.
void test_any_streamed_byte_stays_inside_the_homed_travel(void) {
    const float measured = 10000.0f;
    for (int depth = 0; depth <= 100; depth += 10) {
        for (int stroke = 0; stroke <= 100; stroke += 10) {
            const int32_t maxStroke = streaming_logic::calculateMaxStroke(
                stroke, depth, measured);
            const int32_t offset = streaming_logic::calculateDepthOffset(
                measured, maxStroke, depth);
            for (int position = 0; position <= 255; ++position) {
                const int32_t target = streaming_logic::clampToHomedTravel(
                    streaming_logic::scaleStreamPosition(position, maxStroke, offset),
                    measured);
                TEST_ASSERT_LESS_OR_EQUAL_INT32(0, target);
                TEST_ASSERT_GREATER_OR_EQUAL_INT32(-10000, target);
            }
        }
    }
}

// ─── Frame shared with homing and Simple Penetration ───

// Regression: OSSM V2 1.0.60 scaled every Funscript position behind the homed
// rest position, so playback pulled into the retracted stop and never
// extended. Homing parks at counter 0 with extension negative, and Simple
// Penetration strokes in that frame; every streaming target must stay inside
// the same working range for any depth, stroke and position.
void test_streaming_targets_stay_inside_the_homed_range(void) {
    const float measured = 10000.0f;
    TEST_ASSERT_EQUAL_INT32(
        0, homing_logic::calculatePostHomingPosition(1, measured, 0.0f, 80.0f));
    const int32_t deepest =
        simple_pen_logic::calculateTarget(true, 100.0f, measured);
    TEST_ASSERT_LESS_THAN_INT32(0, deepest);

    for (int depth = 0; depth <= 100; depth += 5) {
        for (int stroke = 0; stroke <= 100; stroke += 5) {
            const int32_t maxStroke = streaming_logic::calculateMaxStroke(
                stroke, depth, measured);
            const int32_t offset = streaming_logic::calculateDepthOffset(
                measured, maxStroke, depth);
            for (int position = 0; position <= 100; position += 5) {
                const int32_t target = streaming_logic::scaleStreamPosition(
                    position, maxStroke, offset);
                TEST_ASSERT_LESS_OR_EQUAL_INT32(0, target);
                TEST_ASSERT_GREATER_OR_EQUAL_INT32(deepest, target);
            }
        }
    }
}

// A deeper Funscript position (lower number) extends further than a
// shallower one, in the same direction Simple Penetration extends.
void test_lower_streaming_position_extends_further(void) {
    const float measured = 10000.0f;
    const int32_t maxStroke =
        streaming_logic::calculateMaxStroke(50.0f, 80.0f, measured);
    const int32_t offset =
        streaming_logic::calculateDepthOffset(measured, maxStroke, 80.0f);
    const int32_t deep =
        streaming_logic::scaleStreamPosition(0, maxStroke, offset);
    const int32_t shallow =
        streaming_logic::scaleStreamPosition(100, maxStroke, offset);
    TEST_ASSERT_LESS_THAN_INT32(shallow, deep);
}

// ─── ExtensionHold: the force limit on a streamed position ───
// Native frame: extension is negative counts. 20 steps to the millimetre.

void test_extension_hold_passes_every_move_until_a_yield(void) {
    streaming_logic::ExtensionHold hold;
    TEST_ASSERT_FALSE(hold.held());
    TEST_ASSERT_TRUE(hold.allows(-1000, -3000, 20));  // deeper
    TEST_ASSERT_TRUE(hold.allows(-3000, -500, 20));   // back
    TEST_ASSERT_FALSE(hold.held());
}

void test_extension_hold_refuses_deeper_points_after_a_yield(void) {
    streaming_logic::ExtensionHold hold;
    hold.yielded();
    // The carriage stopped at -2000 and the stream keeps asking for depth.
    TEST_ASSERT_FALSE(hold.allows(-2000, -3000, 20));
    TEST_ASSERT_FALSE(hold.allows(-2000, -2001, 20));
    TEST_ASSERT_FALSE(hold.allows(-2000, -2000, 20));
    // A nudge back of less than a millimetre is not a retraction.
    TEST_ASSERT_FALSE(hold.allows(-2000, -1981, 20));
    TEST_ASSERT_TRUE(hold.held());
}

void test_extension_hold_ends_with_the_streams_retraction(void) {
    streaming_logic::ExtensionHold hold;
    hold.yielded();
    TEST_ASSERT_FALSE(hold.allows(-2000, -3000, 20));
    TEST_ASSERT_TRUE(hold.allows(-2000, -1980, 20));  // 1 mm back
    TEST_ASSERT_FALSE(hold.held());
    // The next push is a new extension and may go in.
    TEST_ASSERT_TRUE(hold.allows(-1980, -3000, 20));
}

void test_extension_hold_is_dropped_when_the_limit_is_switched_off(void) {
    streaming_logic::ExtensionHold hold;
    hold.yielded();
    hold.clear();
    TEST_ASSERT_FALSE(hold.held());
    TEST_ASSERT_TRUE(hold.allows(-2000, -3000, 20));
}

void test_a_stream_into_a_load_waits_then_rejoins_on_the_way_out(void) {
    // A script that strokes between 100 (out) and 0 (deep) over the whole
    // rail. The limit stops the carriage at 40 on the way in.
    const int32_t maxStroke = streaming_logic::calculateMaxStroke(100.0f, 100.0f, 4000.0f);
    const int32_t offset = streaming_logic::calculateDepthOffset(4000.0f, maxStroke, 100.0f);
    auto at = [&](int percent) {
        return streaming_logic::scaleStreamPosition(percent, maxStroke, offset);
    };
    streaming_logic::ExtensionHold hold;
    int32_t carriage = at(40);
    hold.yielded();
    const int points[] = {20, 0, 0, 10, 60, 100, 0};
    const bool moves[] = {false, false, false, false, true, true, true};
    for (unsigned i = 0; i < sizeof(points) / sizeof(points[0]); ++i) {
        const int32_t requested = at(points[i]);
        const bool allowed = hold.allows(carriage, requested, 20);
        TEST_ASSERT_EQUAL_MESSAGE(moves[i], allowed, "streamed point after a yield");
        if (allowed) carriage = requested;
    }
    // The push after the retraction reached full depth again.
    TEST_ASSERT_EQUAL_INT32(at(0), carriage);
}

// ─── planMotion ───

void test_planMotion_short_distance_plenty_of_time(void) {
    // Short move with ample time → valid triangular profile
    auto profile = streaming_logic::planMotion(
        0,       // currentPosition
        1000,    // targetPosition
        1.0f,    // timeSeconds
        50000,   // maxSpeed
        100000,  // maxAccel
        1        // stepsPerMm
    );
    TEST_ASSERT_GREATER_THAN(0u, profile.speed);
    TEST_ASSERT_GREATER_THAN(0u, profile.acceleration);
    TEST_ASSERT_EQUAL_INT32(1000, profile.distance);
    TEST_ASSERT_EQUAL_INT32(1000, profile.targetPosition);
}

void test_planMotion_distance_exceeds_max(void) {
    // Very large distance, small time → distance gets clamped
    auto profile = streaming_logic::planMotion(
        0,       // currentPosition
        100000,  // targetPosition (way too far)
        0.1f,    // timeSeconds (very short)
        5000,    // maxSpeed
        100000,  // maxAccel
        1        // stepsPerMm
    );
    // Distance should be clamped below the requested 100000
    TEST_ASSERT_LESS_THAN(100000, profile.distance);
    // Target should be adjusted
    TEST_ASSERT_LESS_THAN(100000, profile.targetPosition);
    TEST_ASSERT_GREATER_THAN(0u, profile.speed);
    TEST_ASSERT_GREATER_THAN(0u, profile.acceleration);
}

void test_planMotion_speed_clamped_to_max(void) {
    // Large distance, short time → speed would exceed maxSpeed, should be clamped
    uint32_t maxSpeed = 1000;
    auto profile = streaming_logic::planMotion(
        0,       // currentPosition
        500,     // targetPosition
        0.5f,    // timeSeconds
        maxSpeed,// maxSpeed
        100000,  // maxAccel
        1        // stepsPerMm
    );
    TEST_ASSERT_LESS_OR_EQUAL(maxSpeed, profile.speed);
}

void test_planMotion_accel_clamped_to_max(void) {
    uint32_t maxAccel = 500;
    auto profile = streaming_logic::planMotion(
        0,       // currentPosition
        100,     // targetPosition
        0.5f,    // timeSeconds
        50000,   // maxSpeed
        maxAccel,// maxAccel
        1        // stepsPerMm
    );
    TEST_ASSERT_LESS_OR_EQUAL(maxAccel, profile.acceleration);
}

void test_planMotion_at_minimum_time_holds_position(void) {
    auto profile = streaming_logic::planMotion(
        0,       // currentPosition
        5000,    // targetPosition
        0.01f,   // timeSeconds
        50000,   // maxSpeed
        100000,  // maxAccel
        1        // stepsPerMm
    );
    TEST_ASSERT_EQUAL_UINT32(0, profile.speed);
    TEST_ASSERT_EQUAL_UINT32(0, profile.acceleration);
    TEST_ASSERT_EQUAL_INT32(0, profile.targetPosition);
}

void test_first_hold_and_reversal_preserve_direction() {
    TEST_ASSERT_EQUAL_INT(0, streaming_logic::waypointDirection(0, 0));
    TEST_ASSERT_EQUAL_INT(1, streaming_logic::waypointDirection(0, 1));
    TEST_ASSERT_EQUAL_INT(-1, streaming_logic::waypointDirection(0, -1));
    TEST_ASSERT_EQUAL_INT(1, streaming_logic::waypointDirection(9, 0));
    TEST_ASSERT_EQUAL_INT(-1, streaming_logic::waypointDirection(-9, 1));
}

void test_shortened_move_never_reverses_to_make_the_margin() {
    const auto result = streaming_logic::planMotion(-350, -1000, .021f, 100, 1200, 20);
    TEST_ASSERT_EQUAL_INT32(-350, result.targetPosition);
    TEST_ASSERT_EQUAL_INT32(0, result.distance);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_first_hold_and_reversal_preserve_direction);
    RUN_TEST(test_shortened_move_never_reverses_to_make_the_margin);

    RUN_TEST(test_calculateMaxStroke_stroke_less_than_depth);
    RUN_TEST(test_calculateMaxStroke_depth_less_than_stroke);
    RUN_TEST(test_calculateMaxStroke_both_100);

    RUN_TEST(test_calculateDepthOffset_full_depth);
    RUN_TEST(test_calculateDepthOffset_zero_depth);

    RUN_TEST(test_scaleStreamPosition_100_percent);
    RUN_TEST(test_scaleStreamPosition_0_percent);
    RUN_TEST(test_scaleStreamPosition_50_percent);
    RUN_TEST(test_scaleStreamPosition_clamps_the_percentage);
    RUN_TEST(test_clampToHomedTravel_leaves_targets_inside_the_travel);
    RUN_TEST(test_clampToHomedTravel_stops_at_home);
    RUN_TEST(test_clampToHomedTravel_stops_at_the_far_end);
    RUN_TEST(test_clampToHomedTravel_without_a_measured_travel_holds_home);
    RUN_TEST(test_any_streamed_byte_stays_inside_the_homed_travel);
    RUN_TEST(test_streaming_targets_stay_inside_the_homed_range);
    RUN_TEST(test_lower_streaming_position_extends_further);

    RUN_TEST(test_extension_hold_passes_every_move_until_a_yield);
    RUN_TEST(test_extension_hold_refuses_deeper_points_after_a_yield);
    RUN_TEST(test_extension_hold_ends_with_the_streams_retraction);
    RUN_TEST(test_extension_hold_is_dropped_when_the_limit_is_switched_off);
    RUN_TEST(test_a_stream_into_a_load_waits_then_rejoins_on_the_way_out);

    RUN_TEST(test_planMotion_short_distance_plenty_of_time);
    RUN_TEST(test_planMotion_distance_exceeds_max);
    RUN_TEST(test_planMotion_speed_clamped_to_max);
    RUN_TEST(test_planMotion_accel_clamped_to_max);
    RUN_TEST(test_planMotion_at_minimum_time_holds_position);

    return UNITY_END();
}
