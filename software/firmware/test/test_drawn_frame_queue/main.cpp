#include <unity.h>
#include <array>
#include <deque>
#include "../../src/ossm/streaming/drawn_frame_queue.h"

using namespace streaming::frame_plan;
using namespace drawn_pattern;

namespace {
size_t refuseArraySize = 0;
}

void *operator new[](size_t size, const std::nothrow_t &) noexcept {
    if (size == refuseArraySize) return nullptr;
    return ::operator new[](size);
}

namespace {
void test_startup_buffers_fail_cleanly_and_succeed_on_retry() {
    Modifiers marks;
    TEST_ASSERT_TRUE(marks.reserve(11));
    for (uint16_t i = 0; i < 10; ++i) marks.entries[marks.count++] = {uint16_t(i * 50), uint16_t(i * 50), uint16_t(i + 1)};
    marks.entries[marks.count++] = {600, 700, 0};
    TEST_ASSERT_TRUE(marks.valid());
    MarkerIndex index;
    refuseArraySize = 10 * sizeof(uint16_t); // the pause table beside a vibration
    TEST_ASSERT_FALSE(index.reset(marks, .25));
    refuseArraySize = 3840;
    FrameQueue refused;
    TEST_ASSERT_FALSE(refused.hasStorage());
    refuseArraySize = 0;
    FrameQueue retry;
    TEST_ASSERT_TRUE(retry.hasStorage());
    TEST_ASSERT_TRUE(index.reset(marks, .25));
    uint16_t duration = 0;
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, .05, index.upcoming(.01, duration)); // authored 300
    TEST_ASSERT_EQUAL_UINT16(7, duration);
}

void equalCursor(const Cursor &expected, const Cursor &actual) {
    TEST_ASSERT_EQUAL_MEMORY(&expected.phase, &actual.phase, sizeof(MarkedPhase));
    TEST_ASSERT_EQUAL_MEMORY(&expected.vibration, &actual.vibration, sizeof(VibrationClock));
    TEST_ASSERT_EQUAL_INT32(expected.target, actual.target);
    TEST_ASSERT_EQUAL(expected.targetKnown, actual.targetKnown);
}

void equalFrame(const Frame &expected, const Frame *actual) {
    TEST_ASSERT_NOT_NULL(actual);
    equalCursor(expected, *actual);
    TEST_ASSERT_EQUAL_INT32(expected.from, actual->from);
    TEST_ASSERT_EQUAL_UINT32(expected.planUs, actual->planUs);
    TEST_ASSERT_EQUAL_UINT16(expected.crossing, actual->crossing);
    TEST_ASSERT_EQUAL(expected.valid, actual->valid);
    TEST_ASSERT_EQUAL(expected.offered, actual->offered);
}

Frame advanceFrame(const Cursor &before, const MarkerIndex &index, unsigned sequence) {
    Frame frame{};
    static_cast<Cursor &>(frame) = before;
    const PhaseLimits limits{.7, 1.3, 18.};
    // Exercise simultaneous phase, slew, dwell and carrier progress, through
    // the authored seam and alternately zero/nonzero live Sensation.
    const double strength = (sequence / 570) % 3 * .5;
    frame.phase.advance(.002, limits, index, strength);
    frame.vibration.advance(.002, strength);
    frame.from = before.target;
    frame.target = static_cast<int32_t>(frame.phase.phase * 10000) - 5000;
    frame.targetKnown = true;
    frame.planUs = sequence ? 73 * sequence : UINT32_MAX;
    frame.crossing = static_cast<uint16_t>(sequence * 1999);
    frame.valid = true;
    return frame;
}

void test_retries_wrap_marks_and_retained_boundary_match_uncompressed_rows() {
    Modifiers spec;
    spec.count = 2;
    spec.entries[0] = {120, 120, 250};
    spec.entries[1] = {180, 870, 0};
    MarkerIndex index;
    TEST_ASSERT_TRUE(index.reset(spec, .375));
    FrameQueue queue;
    std::deque<Frame> expected;
    Cursor accepted{}, tail{};
    queue.clear(accepted);
    unsigned produced = 0;
    unsigned peak = 0;
    for (unsigned iteration = 0; iteration < 2500; ++iteration) {
        while (!queue.full()) {
            auto next = advanceFrame(tail, index, produced++);
            TEST_ASSERT_TRUE(queue.push(next, tail));
            expected.push_back(next);
            tail = next;
        }
        peak = std::max(peak, queue.size());
        TEST_ASSERT_EQUAL_UINT(expected.size(), queue.size());
        auto *first = queue.front();
        equalFrame(expected.front(), first);
        first->offered = expected.front().offered = true;
        TEST_ASSERT_EQUAL_PTR(first, queue.front());
        if (iteration % 11 == 0) {
            const unsigned requested = (iteration / 11) % (FrameQueue::maxRetained + 4);
            const unsigned keep = std::min(requested, FrameQueue::maxRetained);
            Cursor boundary{};
            TEST_ASSERT_EQUAL_UINT(keep, queue.truncate(requested, boundary));
            while (expected.size() > keep) expected.pop_back();
            equalCursor(keep ? static_cast<const Cursor &>(expected.back()) : accepted, boundary);
            tail = boundary;
            if (!keep) {
                TEST_ASSERT_NULL(queue.front());
                continue;
            }
            TEST_ASSERT_EQUAL_PTR(first, queue.front());
            TEST_ASSERT_TRUE(first->offered);
        }
        PreparedPulses projection;
        queue.successors(projection, 2);
        unsigned wanted = 0;
        while (wanted + 1 < expected.size() && wanted < 2) {
            const auto &before = expected[wanted];
            const auto &row = expected[wanted + 1];
            TEST_ASSERT_EQUAL(row.vibration.gain.goal() != before.vibration.gain.goal(),
                              projection.boundaryAt(wanted + 1));
            TEST_ASSERT_EQUAL_INT32(row.target, projection.targets[wanted].position);
            TEST_ASSERT_EQUAL_UINT16(row.crossing, projection.targets[wanted].crossing);
            ++wanted;
        }
        TEST_ASSERT_EQUAL_UINT(wanted, projection.count);
        const unsigned pops = std::min(3u, queue.size());
        for (unsigned k = 0; k < pops; ++k) {
            equalFrame(expected.front(), queue.front());
            accepted = expected.front();
            expected.pop_front();
            queue.pop();
        }
    }
    TEST_ASSERT_EQUAL_UINT(FrameQueue::capacity, peak);
    Cursor reset{};
    reset.target = INT32_MIN;
    queue.clear(reset);
    TEST_ASSERT_NULL(queue.front());
    Cursor boundary{};
    TEST_ASSERT_EQUAL_UINT(0, queue.truncate(8, boundary));
    equalCursor(reset, boundary);
}

// On the supported little-endian IEEE platforms, every word filled with
// zero or the integer 1 gives valid booleans, enum values and finite doubles.
// This forces all words of the cursor to change, independently of any ratio
// achieved by a particular artwork. The supplied cursors are never advanced.
Cursor literalCursor(uint32_t value) {
    std::array<uint32_t, sizeof(Cursor) / sizeof(uint32_t)> words{};
    words.fill(value);
    Cursor cursor;
    std::memcpy(static_cast<void *>(&cursor), words.data(), sizeof(cursor));
    return cursor;
}

void test_fade_end_and_speed_park_limit_only_the_required_prepared_prefix() {
    FrameQueue queue;
    Cursor tail{};
    tail.vibration.gain.advance(StrengthRamp::seconds, 1.);
    tail.phase.clock.setGoal(1., 2., 8.);
    tail.phase.clock.advance(2.);
    queue.clear(tail);
    for (unsigned i = 0; i < 8; ++i) {
        Frame row;
        static_cast<Cursor &>(row) = tail;
        row.valid = row.targetKnown = true;
        if (i == 1) row.vibration.gain.advance(.002, 0.);
        if (i == 3) row.vibration.gain.advance(StrengthRamp::seconds, 0.);
        if (i == 6) {
            row.phase.clock.setGoal(0., 2., 8.);
            row.phase.clock.advance(2.);
        }
        TEST_ASSERT_TRUE(queue.push(row, tail));
        tail = row;
    }
    PreparedPulses steady, fade, parking, outgoing;
    queue.successors(steady, 7);
    queue.successors(fade, 7, 0, true, false);
    queue.successors(parking, 7, 0, false, true);
    queue.successors(outgoing, 7, 5, true, false);
    TEST_ASSERT_EQUAL_UINT(7, steady.count);
    TEST_ASSERT_EQUAL_HEX8(2, steady.gainBoundaries);
    TEST_ASSERT_EQUAL_UINT(3, fade.count); // Include the exact first quiet row.
    TEST_ASSERT_EQUAL_UINT(5, parking.count); // Driver parking confirms the rest individually.
    TEST_ASSERT_EQUAL_UINT(5, outgoing.count); // Recompute only after the new law begins.
}

void test_complete_literal_rows_and_full_queue_refusal_are_lossless() {
    FrameQueue queue;
    Cursor before = literalCursor(0);
    queue.clear(before);
    std::deque<Frame> expected;
    unsigned produced = 0;
    for (unsigned round = 0; round < 50; ++round) {
        while (!queue.full()) {
            Frame row{};
            static_cast<Cursor &>(row) = literalCursor((produced + 1) % 2);
            row.from = produced % 2 ? INT32_MIN : INT32_MAX;
            row.planUs = UINT32_MAX - produced;
            row.crossing = produced % 2 ? 0 : UINT16_MAX;
            row.valid = produced % 2;
            row.offered = !row.valid;
            TEST_ASSERT_TRUE(queue.push(row, before));
            expected.push_back(row);
            before = row;
            ++produced;
        }
        TEST_ASSERT_GREATER_OR_EQUAL_UINT(12, queue.size());
        TEST_ASSERT_LESS_THAN_UINT(FrameQueue::capacity, queue.size());
        TEST_ASSERT_FALSE(queue.push(Frame{}, before));
        TEST_ASSERT_EQUAL_UINT(expected.size(), queue.size());
        for (unsigned i = 0; i < 8; ++i) {
            equalFrame(expected.front(), queue.front());
            queue.pop();
            expected.pop_front();
        }
    }
    while (!expected.empty()) {
        equalFrame(expected.front(), queue.front());
        queue.pop();
        expected.pop_front();
    }
    queue.pop();
    TEST_ASSERT_NULL(queue.front());
}

void test_fully_populated_markers_survive_queue_clear_and_new_generation() {
    Modifiers spec;
    TEST_ASSERT_TRUE(spec.reserve(Modifiers::capacity));
    spec.count = Modifiers::capacity;
    for (uint16_t i = 0; i < spec.count; ++i) spec.entries[i] = {i, i, 1};
    MarkerIndex index;
    TEST_ASSERT_TRUE(index.reset(spec, 0));
    FrameQueue queue;
    Cursor before{};
    for (unsigned gen = 1; gen <= 8; ++gen) {
        queue.clear(before);
        std::deque<Frame> expected;
        while (!queue.full()) {
            const auto row = advanceFrame(before, index, 570 * gen + queue.size());
            TEST_ASSERT_TRUE(queue.push(row, before));
            before = row;
            expected.push_back(row);
        }
        while (!expected.empty()) {
            equalFrame(expected.front(), queue.front());
            before = expected.front();
            expected.pop_front();
            queue.pop();
        }
        TEST_ASSERT_NULL(queue.front());
    }
}
}

void setUp() { refuseArraySize = 0; }
void tearDown() {}

// While Streaming is open one ring's storage outlives its queue and serves
// the next one, even when the heap could not supply it again.
void test_kept_ring_storage_is_reused_until_released() {
    const auto before = FrameQueue::storageAllocations();
    FrameQueue::keepStorage(true);
    { FrameQueue first; TEST_ASSERT_TRUE(first.hasStorage()); }
    TEST_ASSERT_TRUE(FrameQueue::holdingStorage());
    refuseArraySize = 3840;
    { FrameQueue reused; TEST_ASSERT_TRUE(reused.hasStorage()); }
    refuseArraySize = 0;
    TEST_ASSERT_EQUAL_UINT32(before + 1, FrameQueue::storageAllocations());
    {
        FrameQueue a, b; // overlapping Plays: the second ring is fresh
        TEST_ASSERT_TRUE(a.hasStorage());
        TEST_ASSERT_TRUE(b.hasStorage());
    }
    TEST_ASSERT_EQUAL_UINT32(before + 2, FrameQueue::storageAllocations());
    TEST_ASSERT_TRUE(FrameQueue::holdingStorage()); // one kept, one freed
    FrameQueue::keepStorage(false);
    TEST_ASSERT_FALSE(FrameQueue::holdingStorage());
    refuseArraySize = 3840;
    { FrameQueue refused; TEST_ASSERT_FALSE(refused.hasStorage()); }
    refuseArraySize = 0;
    { FrameQueue fresh; TEST_ASSERT_TRUE(fresh.hasStorage()); }
    TEST_ASSERT_FALSE(FrameQueue::holdingStorage());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_kept_ring_storage_is_reused_until_released);
    RUN_TEST(test_startup_buffers_fail_cleanly_and_succeed_on_retry);
    RUN_TEST(test_retries_wrap_marks_and_retained_boundary_match_uncompressed_rows);
    RUN_TEST(test_fade_end_and_speed_park_limit_only_the_required_prepared_prefix);
    RUN_TEST(test_complete_literal_rows_and_full_queue_refusal_are_lossless);
    RUN_TEST(test_fully_populated_markers_survive_queue_clear_and_new_generation);
    return UNITY_END();
}
