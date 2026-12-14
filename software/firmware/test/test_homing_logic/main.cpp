#include <unity.h>
#include "homing_logic.h"

void setUp(void) {}
void tearDown(void) {}

// ─── isCurrentOverLimit ───

void test_isCurrentOverLimit_above_threshold(void) {
    // reading=5.0, offset=1.0, threshold=3.0 → (5-1)=4 > 3 → true
    TEST_ASSERT_TRUE(homing_logic::isCurrentOverLimit(5.0f, 1.0f, 3.0f));
}

void test_isCurrentOverLimit_below_threshold(void) {
    // reading=3.0, offset=1.0, threshold=3.0 → (3-1)=2 > 3 → false
    TEST_ASSERT_FALSE(homing_logic::isCurrentOverLimit(3.0f, 1.0f, 3.0f));
}

void test_isCurrentOverLimit_exactly_at_threshold(void) {
    // reading=4.5, offset=1.0, threshold=3.5 → (4.5-1)=3.5 > 3.5 → false (not strictly greater)
    TEST_ASSERT_FALSE(homing_logic::isCurrentOverLimit(4.5f, 1.0f, 3.5f));
}

// ─── calculateMeasuredStroke ───

void test_calculateMeasuredStroke_positive_position(void) {
    // position=5000, max=10000 → 5000
    float result = homing_logic::calculateMeasuredStroke(5000, 10000.0f);
    TEST_ASSERT_EQUAL_FLOAT(5000.0f, result);
}

void test_calculateMeasuredStroke_negative_position(void) {
    // position=-5000, max=10000 → abs → 5000
    float result = homing_logic::calculateMeasuredStroke(-5000, 10000.0f);
    TEST_ASSERT_EQUAL_FLOAT(5000.0f, result);
}

void test_calculateMeasuredStroke_clamped_to_max(void) {
    // position=15000, max=10000 → clamped to 10000
    float result = homing_logic::calculateMeasuredStroke(15000, 10000.0f);
    TEST_ASSERT_EQUAL_FLOAT(10000.0f, result);
}

// ─── calculatePostHomingPosition ───

void test_final_home_park_uses_millimetres_from_retracted_reference(void) {
    TEST_ASSERT_EQUAL_INT32(-100, homing_logic::calculatePostHomingPosition(1, 5000, 12.5f, 8));
    TEST_ASSERT_EQUAL_INT32(-50, homing_logic::calculatePostHomingPosition(1, 5000, 0.5f, 100));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, 0.0f, 100));
}

void test_final_home_park_stays_in_calibrated_travel(void) {
    TEST_ASSERT_EQUAL_INT32(-800, homing_logic::calculatePostHomingPosition(1, 800, 100, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, -1, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, NAN, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, NAN, 50, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, 50, 0));
}

void test_first_pass_uses_measured_return_independent_of_park_setting(void) {
    TEST_ASSERT_EQUAL_INT32(5000, homing_logic::calculatePostHomingPosition(-1, 5000, 12.5f, 8));
}

// ─── isHomingTimedOut ───

void test_isHomingTimedOut_not_timed_out(void) {
    // 30000ms, timeout=40000 → false
    TEST_ASSERT_FALSE(homing_logic::isHomingTimedOut(30000, 40000));
}

void test_isHomingTimedOut_timed_out(void) {
    // 41000ms, timeout=40000 → true
    TEST_ASSERT_TRUE(homing_logic::isHomingTimedOut(41000, 40000));
}

// ─── isStrokeTooShortLogic ───

void test_isStrokeTooShort_above_min(void) {
    // measured=100, min=50 → false (100 > 50)
    TEST_ASSERT_FALSE(homing_logic::isStrokeTooShortLogic(100.0f, 50.0f));
}

void test_isStrokeTooShort_below_min(void) {
    // measured=30, min=50 → true (30 <= 50)
    TEST_ASSERT_TRUE(homing_logic::isStrokeTooShortLogic(30.0f, 50.0f));
}

void test_isStrokeTooShort_equal_to_min(void) {
    // measured=50, min=50 → true (50 <= 50, equal)
    TEST_ASSERT_TRUE(homing_logic::isStrokeTooShortLogic(50.0f, 50.0f));
}

void test_sensorless_seek_requires_contact_before_travel_ends(void) {
    using namespace homing_logic;
    // Current rise and default threshold from the reported missed end stop.
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, true, 4.07f, 6) == SeekResult::Seeking);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, false, 4.07f, 6) == SeekResult::TravelEnded);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, false, 7, 6) == SeekResult::TravelEnded);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, true, 7, 6) == SeekResult::Contact);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(true, true, 7, 6) == SeekResult::TimedOut);
}

// ─── RestUnload: a servo left pressing on a stop ───

namespace {
using homing_logic::RestUnload;
using Action = homing_logic::RestUnload::Action;
constexpr float contactAmps = 1.2f;  // Config::Hat::homingCurrentAmps

// A stop on the side where the encoder counts up, with the servo's target
// `beyondMm` past the point where the carriage touches it. Under a full push
// the stop gives `giveMm`. nativeSign is +1 where native pulses count the
// encoder up (the machines measured) and -1 where they count it down.
// `halved` is the drive after a few seconds of pressing: half its output.
struct PressedCarriage {
    float beyondMm;
    float giveMm = 0.4f;
    int8_t nativeSign = 1;
    bool halved = false;
    float fullAmps = 3.9f;
    float offsetMm = 0;  // native, from where the target stood
    float target() const { return beyondMm + nativeSign * offsetMm; }
    float carriage() const {
        const float t = target();
        return t <= 0 ? t : (t < giveMm ? t : giveMm);
    }
    float errorMm() const { return target() - carriage(); }
    float amps() const {
        const float t = target();
        if (t <= 0) return 0.004f;
        const float push = t < giveMm ? t / giveMm : 1.0f;
        return fullAmps * push * (halved ? 0.22f : 1.0f);
    }
};

// Runs the unload against the model; returns the last answer.
RestUnload::Step runUnload(RestUnload &unload, PressedCarriage &machine,
                           int &moves, float &deepest) {
    moves = 0;
    deepest = machine.target();
    for (int guard = 0; guard < 100; ++guard) {
        const auto step = unload.next(machine.amps(), machine.errorMm());
        if (step.action != Action::Move) return step;
        machine.offsetMm = step.offsetMm;
        ++moves;
        if (machine.target() > deepest) deepest = machine.target();
    }
    TEST_FAIL_MESSAGE("unload never finished");
    return {Action::Fail, 0};
}
}  // namespace

void test_unload_free_carriage_starts_the_pass_at_once(void) {
    RestUnload unload(contactAmps);
    TEST_ASSERT_FALSE(unload.loaded(0.004f));
    // A light hold (a vertical machine carrying its own weight) is not a press.
    TEST_ASSERT_FALSE(unload.loaded(0.25f));
    TEST_ASSERT_TRUE(unload.loaded(0.86f));
    // A reading that is no number is not "free".
    TEST_ASSERT_TRUE(unload.loaded(NAN));
    TEST_ASSERT_FALSE(unload.wasPressed());
}

void test_unload_takes_the_target_back_by_the_following_error(void) {
    // Test Rig Thailand, 2026-12-11: reset at the rear stop's contact, the
    // target 0.81 mm past the carriage, 3.99 A at rest.
    RestUnload unload(contactAmps);
    TEST_ASSERT_TRUE(unload.needsError());
    auto step = unload.next(3.99f, 0.81f);
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.81f, step.offsetMm);  // the error and 1 mm more
    TEST_ASSERT_TRUE(unload.wasPressed());
    step = unload.next(0.004f, 0.01f);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.81f, step.offsetMm);  // it stays where it came free
    // Asked again, the answer stands.
    TEST_ASSERT_TRUE(unload.next(2.0f, 5.0f).action == Action::Proceed);
}

void test_unload_goes_the_other_way_for_a_negative_error(void) {
    RestUnload unload(contactAmps);
    const auto step = unload.next(1.6f, -0.6f);
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.6f, step.offsetMm);
}

void test_unload_does_not_care_what_the_drive_does_to_its_output(void) {
    // The run that failed on the rig: the drive had halved its output (0.86 A
    // for a 3.9 A press) and the homing pass put it back, so the reading rose
    // between the first look and the second. The error says the same thing
    // both times, and the target never goes deeper.
    for (int restoredAfter = 0; restoredAfter < 3; ++restoredAfter) {
        PressedCarriage machine{0.81f};
        machine.halved = true;
        RestUnload unload(contactAmps);
        TEST_ASSERT_TRUE(unload.loaded(machine.amps()));
        float deepest = machine.target();
        RestUnload::Step step{Action::Move, 0};
        int moves = 0;
        for (; moves < 20; ++moves) {
            if (moves == restoredAfter) machine.halved = false;
            step = unload.next(machine.amps(), machine.errorMm());
            if (step.action != Action::Move) break;
            machine.offsetMm = step.offsetMm;
            if (machine.target() > deepest) deepest = machine.target();
        }
        TEST_ASSERT_TRUE(step.action == Action::Proceed);
        TEST_ASSERT_EQUAL_INT(1, moves);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.81f, deepest);
        TEST_ASSERT_TRUE(machine.amps() <= 0.3f);
    }
}

void test_unload_frees_a_target_far_inside_the_stop_in_one_move(void) {
    // 20.8 mm: what the first version's sweep into the stop left behind.
    PressedCarriage machine{20.8f};
    RestUnload unload(contactAmps);
    int moves;
    float deepest;
    const auto step = runUnload(unload, machine, moves, deepest);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_INT(1, moves);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -21.4f, step.offsetMm);  // 20.4 mm of error, 1 mm clear
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 20.8f, deepest);
    TEST_ASSERT_TRUE(machine.amps() <= 0.3f);
}

void test_unload_learns_a_machine_that_counts_the_other_way_round(void) {
    // Native pulses count the encoder down: the first correction goes into
    // the stop, the error grows by what was meant to cancel it, and the
    // second correction goes the right way.
    PressedCarriage machine{0.9f};
    machine.nativeSign = -1;
    RestUnload unload(contactAmps);
    int moves;
    float deepest;
    const auto step = runUnload(unload, machine, moves, deepest);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_INT(2, moves);
    TEST_ASSERT_TRUE(deepest < 0.9f + 0.5f + 1.0f + 1e-3f);  // once, by the error and the clearance
    TEST_ASSERT_TRUE(machine.target() <= 0);
    TEST_ASSERT_TRUE(machine.amps() <= 0.3f);
    TEST_ASSERT_TRUE(step.offsetMm > 0);  // away, in this machine's native direction
}

void test_unload_steps_on_while_a_soft_stop_still_holds_the_carriage(void) {
    // A stop that gives 2.2 mm: with the target back at the carriage and 1 mm
    // clear, the servo still holds the stop squeezed. It steps away 0.5 mm at
    // a time until the reading falls.
    PressedCarriage machine{3.0f};
    machine.giveMm = 2.2f;
    RestUnload unload(contactAmps);
    int moves;
    float deepest;
    const auto step = runUnload(unload, machine, moves, deepest);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    // 0.8 mm of error and 1 mm clear leaves the target 1.2 mm inside the
    // stop's give: 1.2 / 2.2 x 3.9 A. Three steps of 0.5 mm clear it.
    TEST_ASSERT_EQUAL_INT(1 + 3, moves);
    TEST_ASSERT_FALSE(unload.needsError());
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.0f, deepest);
    TEST_ASSERT_TRUE(machine.amps() <= 0.3f);
}

void test_unload_lets_a_steady_load_through_without_moving(void) {
    // 0.6 A carried at rest with the target where the carriage is (a heavy
    // load, a vertical machine): not a press. The pass starts from where the
    // carriage stood and judges contact by its own threshold.
    RestUnload unload(contactAmps);
    TEST_ASSERT_TRUE(unload.loaded(0.6f));
    const auto step = unload.next(0.6f, 0.02f);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, step.offsetMm);
    TEST_ASSERT_FALSE(unload.wasPressed());
}

void test_unload_is_bounded(void) {
    // An error past what the drive can count: no move at all.
    RestUnload far(contactAmps);
    auto step = far.next(3.9f, 60.0f);
    TEST_ASSERT_TRUE(step.action == Action::Fail);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, step.offsetMm);
    TEST_ASSERT_TRUE(far.next(0.0f, 0.0f).action == Action::Fail);  // it stays failed

    // An error that no move changes: three corrections and no more, and the
    // target never further than the limit from where it stood.
    RestUnload stuck(contactAmps);
    int moves = 0;
    for (; moves < 50; ++moves) {
        step = stuck.next(3.9f, 5.0f);
        if (step.action != Action::Move) break;
        TEST_ASSERT_TRUE(std::fabs(step.offsetMm) <= 45.0f);
    }
    TEST_ASSERT_TRUE(step.action == Action::Fail);
    TEST_ASSERT_EQUAL_INT(3, moves);

    // The target is back but the reading stays an end-stop reading: ten
    // steps of 0.5 mm away, then it fails.
    RestUnload held(contactAmps);
    TEST_ASSERT_TRUE(held.next(3.9f, 0.8f).action == Action::Move);
    moves = 0;
    for (; moves < 50; ++moves) {
        step = held.next(2.0f, 0.0f);
        if (step.action != Action::Move) break;
    }
    TEST_ASSERT_TRUE(step.action == Action::Fail);
    TEST_ASSERT_EQUAL_INT(10, moves);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -(1.8f + 5.0f), step.offsetMm);

    // The same with a reading below the contact threshold: the pass may start.
    RestUnload carried(contactAmps);
    TEST_ASSERT_TRUE(carried.next(3.9f, 0.8f).action == Action::Move);
    for (moves = 0; moves < 50; ++moves) {
        step = carried.next(0.6f, 0.0f);
        if (step.action != Action::Move) break;
    }
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
}

void test_following_error_is_read_low_word_first(void) {
    // Test Rig Thailand, 2026-12-11.
    TEST_ASSERT_EQUAL_INT32(7, homing_logic::followingErrorCounts(7, 0));
    TEST_ASSERT_EQUAL_INT32(-428, homing_logic::followingErrorCounts(65108, 65535));
    TEST_ASSERT_EQUAL_INT32(444, homing_logic::followingErrorCounts(444, 0));
    TEST_ASSERT_EQUAL_INT32(17050, homing_logic::followingErrorCounts(17050, 0));
    TEST_ASSERT_EQUAL_INT32(70000, homing_logic::followingErrorCounts(4464, 1));
    TEST_ASSERT_EQUAL_UINT8(0x0C, homing_logic::followingErrorRegister);
}

void test_unload_fails_on_a_reading_it_cannot_judge(void) {
    RestUnload current(contactAmps);
    TEST_ASSERT_TRUE(current.next(NAN, 0.8f).action == Action::Fail);
    RestUnload error(contactAmps);
    TEST_ASSERT_TRUE(error.next(2.0f, NAN).action == Action::Fail);
    homing_logic::UnloadTuning broken;
    broken.stepMm = 0;
    RestUnload tuning(contactAmps, broken);
    TEST_ASSERT_TRUE(tuning.next(2.0f, 0.8f).action == Action::Fail);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();

    RUN_TEST(test_isCurrentOverLimit_above_threshold);
    RUN_TEST(test_isCurrentOverLimit_below_threshold);
    RUN_TEST(test_isCurrentOverLimit_exactly_at_threshold);

    RUN_TEST(test_calculateMeasuredStroke_positive_position);
    RUN_TEST(test_calculateMeasuredStroke_negative_position);
    RUN_TEST(test_calculateMeasuredStroke_clamped_to_max);

    RUN_TEST(test_final_home_park_uses_millimetres_from_retracted_reference);
    RUN_TEST(test_final_home_park_stays_in_calibrated_travel);
    RUN_TEST(test_first_pass_uses_measured_return_independent_of_park_setting);

    RUN_TEST(test_sensorless_seek_requires_contact_before_travel_ends);
    RUN_TEST(test_isHomingTimedOut_not_timed_out);
    RUN_TEST(test_isHomingTimedOut_timed_out);

    RUN_TEST(test_isStrokeTooShort_above_min);
    RUN_TEST(test_isStrokeTooShort_below_min);
    RUN_TEST(test_isStrokeTooShort_equal_to_min);

    RUN_TEST(test_unload_free_carriage_starts_the_pass_at_once);
    RUN_TEST(test_unload_takes_the_target_back_by_the_following_error);
    RUN_TEST(test_unload_goes_the_other_way_for_a_negative_error);
    RUN_TEST(test_unload_does_not_care_what_the_drive_does_to_its_output);
    RUN_TEST(test_unload_frees_a_target_far_inside_the_stop_in_one_move);
    RUN_TEST(test_unload_learns_a_machine_that_counts_the_other_way_round);
    RUN_TEST(test_unload_steps_on_while_a_soft_stop_still_holds_the_carriage);
    RUN_TEST(test_unload_lets_a_steady_load_through_without_moving);
    RUN_TEST(test_unload_is_bounded);
    RUN_TEST(test_unload_fails_on_a_reading_it_cannot_judge);
    RUN_TEST(test_following_error_is_read_low_word_first);

    return UNITY_END();
}
