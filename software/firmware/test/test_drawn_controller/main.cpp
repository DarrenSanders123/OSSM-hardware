#include <unity.h>
#include <algorithm>
#include <cstdio>
#include <cmath>
#include <vector>
#include <thread>
#include "../../src/ossm/state/ble.cpp"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/services/communication/leased_speed.h"
#include "../../src/ossm/streaming/drawn_pattern.cpp"

// Refuses one nothrow array size: a Play whose ring storage cannot be had.
size_t refuseArraySize = 0;
void *operator new[](size_t size, const std::nothrow_t &) noexcept {
    if (size == refuseArraySize) return nullptr;
    return ::operator new[](size);
}

namespace io = streaming::pattern_motor;
using namespace streaming;
namespace {
io::State motor;
uint64_t revision;
uint32_t clockMs;
int stops;
bool deferEntry;
int entryPauses;
io::Park parkState;
unsigned parkPolls;
int entrySubmissions;
int entryUpdates;
unsigned finiteReads, legacyQueueReads;
double entrySpeed, entryAcceleration;
bool timedPulses = false, simulateReserve = false;
// Most tests start a loop with the shaft already resting on the drawing's
// first point. Approach tests clear this and place motor.position.
bool restAtEntry = true;
bool compactHolds = false;
size_t stopAtFrame = 0;
size_t guardTripAfter = SIZE_MAX;
size_t expireAfter = SIZE_MAX;
unsigned timedWriteCostMs = 0;
std::vector<uint32_t> acceptedAtMs;
uint32_t reserveThrough = 0;
uint32_t nextPulseAt = 0;
std::vector<int32_t> frames;
std::vector<uint16_t> crossings;
io::FrameResult feedback;
enum class BlockedCommand { None, Entry, Frame };
BlockedCommand blockedCommand;
std::atomic<bool> atMotorGate{false}, releaseMotorGate{false};
float depthAtMotorWrite, depthAtStop;
void waitAtMotorGate(BlockedCommand command) {
    if (command != blockedCommand) return;
    atMotorGate.store(true);
    while (!releaseMotorGate.load()) std::this_thread::yield();
    depthAtMotorWrite = settings.depth;
}
constexpr char shelfQ16[] =
        "00000285097b1400212f302640004fda5ed06c0076847d7b8000800080008000"
        "8000800080007fff8000800080007fff80008000800080008000800080008000"
        "80008000800080008000800080008000800080008000857f93ffa87fbfffd77f"
        "ebfffa7ffffffc44f1d1e1c5cd3fb55d9b3d800064c24aa232c01e3a0e2e03bb";
const char samples[] = "00081b335a8ee4ffffc4a75d3c3c1603";

PatternStart start(bool local = false) { return startDrawnPattern(samples, 32, 2000, revision, local); }
void tick(uint32_t count = 1) {
    for (uint32_t i = 0; i < count; ++i) {
        ++clockMs;
        if (simulateReserve) io::observedPulseRunning = clockMs < reserveThrough;
        serviceDrawnPattern(revision);
    }
}
}
namespace streaming::pattern_motor {
void setSensation(uint8_t value) {
    settings.sensation = value;
    motor.strength = value * .01;
}
State read(uint64_t ticket, bool) {
    auto copy = motor;
    copy.moving = copy.queued = false;
    copy.position = 0;
    copy.ready = copy.ready && ticket == revision && frames.size() < guardTripAfter;
    copy.fullSpeed = std::max(20000., copy.speed);
    copy.nominalSpeed = copy.fullSpeed;
    copy.fraction = copy.speed / copy.fullSpeed;
    copy.stepsPerMm = 20;
    return copy;
}
void readFiniteState(State &out, bool checkQueue) {
    ++finiteReads;
    out.moving = motor.moving;
    if (!out.moving) out.position = restAtEntry ? curve.nativeTarget(0, lower, upper) : motor.position;
    if (checkQueue) {
        ++legacyQueueReads;
        out.queued = motor.queued;
    }
}
uint32_t now() { return clockMs; }
bool current(uint64_t ticket) { return ticket == revision; }
bool configureEntry(uint64_t ticket, const State &caps) {
    if (!read(ticket).ready) return false;
    waitAtMotorGate(BlockedCommand::Entry);
    ++entrySubmissions;
    entrySpeed = caps.speed;
    entryAcceleration = caps.acceleration;
    return true;
}
FrameResult submit(int32_t target, uint64_t ticket, bool, uint16_t crossing, unsigned followingHolds) {
    waitAtMotorGate(BlockedCommand::Frame);
    if (stopAtFrame) {
        if (!read(ticket).ready) return {Frame::Rejected, "guard"};
        if (frames.size() == stopAtFrame) return {Frame::Retry, "pulse_full"};
        const auto extra = compactHolds ? std::min<size_t>(followingHolds, stopAtFrame - frames.size() - 1) : 0;
        const auto count = static_cast<uint8_t>(1 + extra);
        frames.insert(frames.end(), count, target);
        return {Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000, count};
    }
    if (!read(ticket).ready) return {Frame::Rejected, "guard"};
    if (simulateReserve) {
        if (!observedPulseRunning) return {Frame::Rejected, "pulse_underrun"};
        if (reserveThrough + 2 > clockMs + 16) return {Frame::Retry, "pulse_full"};
        const unsigned rows = compactHolds && followingHolds && reserveThrough + 4 <= clockMs + 16 ? 2 : 1;
        reserveThrough += rows * 2;
        frames.insert(frames.end(), rows, target);
        if (timedWriteCostMs) {
            clockMs += timedWriteCostMs;
            acceptedAtMs.push_back(clockMs);
        }
        const auto queuedUs = static_cast<uint16_t>((reserveThrough - clockMs) * 1000);
        if (frames.size() == expireAfter) clockMs += drawn_pattern::leaseMs;
        return {Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0,
                queuedUs, static_cast<uint8_t>(rows)};
    }
    if (timedPulses && clockMs < nextPulseAt) return {Frame::Retry, "pulse_full"};
    if (feedback.state == Frame::Accepted) {
        frames.push_back(target);
        crossings.push_back(crossing);
        nextPulseAt = clockMs + drawn_pattern::pulseFrameMs;
    }
    return feedback;
}
Park park(uint64_t ticket, int32_t target, bool) {
    if (ticket != revision || !motor.ready) return Park::Failed;
    ++parkPolls;
    if (parkState == Park::Parked) motor.position = target;
    return parkState;
}
void stop(uint64_t ticket) {
    if (ticket == revision) {
        ++stops;
        depthAtStop = settings.depth;
    }
}
}

void setUp() {
    ++revision;
    motor = {true, false, false, false, -100, -2000, -1000, 0, 8000};
    restAtEntry = true;
    clockMs = 0;
    frames.clear();
    crossings.clear();
    stops = 0;
    deferEntry = false;
    parkPolls = 0;
    entryPauses = 0;
    parkState = io::Park::Parked;
    entrySubmissions = 0;
    entryUpdates = 0;
    finiteReads = legacyQueueReads = 0;
    frame_plan::RawFramePlanner::pumpInline = true;
    frame_plan::RawFramePlanner::workerAvailable = true;
    frame_plan::RawFramePlanner::assistAvailable = true;
    io::observedPulseRunning = true;
    timedPulses = simulateReserve = compactHolds = false;
    stopAtFrame = 0;
    guardTripAfter = expireAfter = SIZE_MAX;
    timedWriteCostMs = 0;
    acceptedAtMs.clear();
    nextPulseAt = 0;
    settings = {};
    blockedCommand = BlockedCommand::None;
    atMotorGate = releaseMotorGate = false;
    bleState = {};
    feedback = {io::Frame::Accepted};
    setDrawnPatternReady(revision, true);
}
void tearDown() { setDrawnPatternReady(revision, false); }

void test_worker_allocation_failure_leaves_motor_and_serial_available() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::workerAvailable = false;
    motor.speed = 250;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::WorkerMemory), int(start()));
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(0, entrySubmissions);
    TEST_ASSERT_EQUAL_UINT(0, stops);
    motor.serial = true;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(25);
    TEST_ASSERT_FALSE(frames.empty());
    cancelDrawnPattern();
    Planner::workerAvailable = true;
    motor.serial = false;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
}

void test_retired_planner_keeps_its_own_source_and_cannot_publish_after_stop() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::pumpInline = false;
    motor.speed = 500;
    motor.strength = .5;
    drawn_pattern::Modifiers marked;
    marked.entries[marked.count++] = {150, 420, 0};
    marked.entries[marked.count++] = {530, 530, 30000};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(samples, 32, 2000, revision,
                              false, drawn_pattern::SampleFormat::Q8, marked)));
    tick(2);
    auto *old = rawPlanner;
    old->retainForTest(); // the active worker's reference
    const auto result = old->prepare([&] {
        cancelDrawnPattern();
        TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
        tick(2);
    });
    TEST_ASSERT_EQUAL_INT(int(Planner::Action::Exit), int(result));
    old->releaseForTest();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_TRUE(frames.empty());
    for (unsigned i = 0; i < Planner::capacity; ++i) rawPlanner->prepare([] {});
    tick();
    TEST_ASSERT_EQUAL_UINT(3, frames.size());
}

void test_worker_retargets_from_last_accepted_frame_with_continuous_slider_changes() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::pumpInline = false;
    motor.speed = 200;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(2);
    auto produce = [] { return rawPlanner->prepare([] {}); };
    for (unsigned i = 1; i < Planner::warmupRows; ++i) produce();
    tick();
    TEST_ASSERT_TRUE(frames.empty()); // finite entry done; software rows cannot start the clock yet
    produce();
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 6400};
    tick(2); // low hardware reserve drains precisely the precomputed warmup rows
    TEST_ASSERT_EQUAL_UINT(Planner::warmupRows, frames.size());
    // On a new positive setting and then zero, even an almost-completed
    // calculation from the prior setting cannot extend the submitted path.
    for (unsigned edit = 1; edit <= 64; ++edit) {
        const auto before = frames.size();
        const auto phase = motionPhase.phase;
        rawPlanner->prepare([&] {
            motor.speed = edit == 64 ? 0 : 200 + 20 * edit;
            tick();
            TEST_ASSERT_LESS_OR_EQUAL_UINT(Planner::retargetPrefix, frames.size() - before);
            if (frames.size() == before) TEST_ASSERT_EQUAL_DOUBLE(phase, motionPhase.phase);
        });
        tick(3);
        TEST_ASSERT_GREATER_THAN_UINT(before, frames.size()); // no full warmup after an edit
        TEST_ASSERT_EQUAL_DOUBLE(edit == 64 ? 0 : drawnPatternStatus().speed.phaseRateHz, stampedGoal);
    }
    io::observedPulseRunning = false;
    motor.speed = 900; // retire a possible one-row assist from the previous goal
    tick();
    TEST_ASSERT_EQUAL_STRING("pulse_underrun", drawnPatternStatus().lastStop.reason);
    PatternWork stats;
    TEST_ASSERT_TRUE(stoppedPatternWork(stats));
    TEST_ASSERT_EQUAL_UINT(Planner::warmupRows, stats.maxPrepared);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(64, stats.discarded);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(64, stats.emptyTurns);
}

// Calculate the rows the controller must play after a live edit at the
// current accepted cursor: the ready prefix of the running law, then the new
// law from that prefix's exact final cursor.
std::vector<frame_plan::Frame> expectedHandoff(double nextRate, bool nextZero, unsigned nextRows,
                                               float *boundaryPhase = nullptr) {
    using Planner = frame_plan::RawFramePlanner;
    frame_plan::Inputs in;
    in.limits = {goalRate, clockAcceleration, clockJerk};
    in.dt = .002;
    in.lower = lower;
    in.upper = upper;
    frame_plan::Cursor cursor{motionPhase, vibration, committedTarget, true};
    std::vector<frame_plan::Frame> rows;
    frame_plan::Frame row;
    for (unsigned i = 0; i < Planner::retargetPrefix + nextRows; ++i) {
        if (i == Planner::retargetPrefix) {
            if (boundaryPhase) *boundaryPhase = static_cast<float>(cursor.phase.phase);
            in.limits.rate = nextRate;
            in.zero = nextZero;
        }
        frame_plan::calculate(in, cursor, row, curve, nullptr);
        rows.push_back(row);
        cursor = row;
    }
    return rows;
}

// A pause to zero finishes the ready prefix of the running law and brakes
// from its exact final cursor. Neither CPU has to calculate a row on demand.
void test_zero_speed_finishes_ready_prefix_and_brakes_from_its_exact_cursor() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::pumpInline = true;
    motor.from = -2231;
    motor.to = motor.position = -1049;
    motor.speed = 3000;
    motor.acceleration = 500000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
        shelfQ16, sizeof(shelfQ16)-1, 12000, revision, true, drawn_pattern::SampleFormat::Q16)));
    stopAtFrame = 600;
    for (unsigned i = 0; frames.size() < stopAtFrame && i < 2000; ++i) tick();
    TEST_ASSERT_EQUAL_UINT(stopAtFrame, frames.size());
    float boundaryPhase = 0;
    const auto expected = expectedHandoff(0, true, 8, &boundaryPhase);

    // Stall both CPUs at the edit. Only rows prepared before it can run.
    Planner::pumpInline = false;
    Planner::assistAvailable = false;
    stopAtFrame = 0;
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 8000};
    const auto crossed = crossings.size();
    motor.speed = 0;
    tick();
    TEST_ASSERT_TRUE(rawPlanner->positivePending());
    TEST_ASSERT_EQUAL_DOUBLE(15, drawnPatternStatus().speed.speedPct); // applied until its boundary
    tick(20);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(600 + Planner::retargetPrefix, frames.size());
    TEST_ASSERT_EQUAL_STRING("running", drawnPatternStatus().speed.state);

    Planner::pumpInline = true;
    Planner::assistAvailable = true;
    tick(10);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(600 + expected.size(), frames.size());
    for (unsigned i = 0; i < expected.size(); ++i) {
        TEST_ASSERT_EQUAL_INT32(expected[i].target, frames[600 + i]);
        TEST_ASSERT_EQUAL_UINT16(expected[i].crossing, crossings[crossed + i]);
    }
    PatternRateStamp stamp{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, stamp));
    TEST_ASSERT_EQUAL_UINT32(600 + Planner::retargetPrefix, stamp.frameIndex);
    TEST_ASSERT_EQUAL_FLOAT(boundaryPhase, stamp.phase);
    TEST_ASSERT_EQUAL_DOUBLE(0., stamp.goalRateHz);
    TEST_ASSERT_FALSE(rawPlanner->positivePending());
    TEST_ASSERT_EQUAL_STRING("pausing", drawnPatternStatus().speed.state);
    cancelDrawnPattern();
    PatternWork stats;
    TEST_ASSERT_TRUE(stoppedPatternWork(stats));
    TEST_ASSERT_EQUAL_UINT(1, stats.pauseChanges);
    TEST_ASSERT_EQUAL_UINT(Planner::retargetPrefix, stats.pauseAdopted);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(8, stats.pauseComputed);
}

// The rig failures followed live edits: a 16 ms peripheral queue and
// planner turns of 20-31 ms. A pause, an increase, a resume while braking and
// a Sensation edit on a marked drawing must each leave enough ready rows to
// cover a stall of BOTH planners.
void test_speed_edits_keep_the_peripheral_fed_through_a_40ms_stall_of_both_planners() {
    using Planner = frame_plan::RawFramePlanner;
    enum class Edit { Pause, Faster, Resume, Sensation };
    for (const auto edit : {Edit::Pause, Edit::Faster, Edit::Resume, Edit::Sensation}) {
        clockMs = 0;
        frames.clear();
        simulateReserve = false;
        io::observedPulseRunning = true;
        Planner::pumpInline = Planner::assistAvailable = true;
        motor.speed = 16000; // 80%
        motor.strength = 0;
        drawn_pattern::Modifiers marks;
        if (edit == Edit::Sensation) {
            marks.entries[marks.count++] = {150, 420, 0};
            marks.entries[marks.count++] = {530, 530, 30000};
        }
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
            samples, 32, 2000, revision, false, drawn_pattern::SampleFormat::Q8, marks)));
        feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
        tick(3);
        simulateReserve = true;
        reserveThrough = clockMs + 16;
        if (edit == Edit::Resume) {
            motor.speed = 0;
            tick(60); // past the ready prefix, into actual braking
            TEST_ASSERT_FALSE(rawPlanner->positivePending());
            TEST_ASSERT_EQUAL_STRING("pausing", drawnPatternStatus().speed.state);
        }
        tick(10);
        TEST_ASSERT_TRUE(drawnPatternActive());
        const auto before = frames.size();
        Planner::pumpInline = Planner::assistAvailable = false;
        if (edit == Edit::Sensation) motor.strength = .5;
        else motor.speed = edit == Edit::Pause ? 0 : 20000;
        for (unsigned ms = 0; ms < 40; ++ms) {
            tick();
            TEST_ASSERT_TRUE(drawnPatternActive());
        }
        TEST_ASSERT_GREATER_OR_EQUAL_UINT32(clockMs + 6, reserveThrough);
        Planner::pumpInline = Planner::assistAvailable = true;
        for (unsigned ms = 0; ms < 100; ++ms) {
            tick();
            TEST_ASSERT_GREATER_OR_EQUAL_UINT32(clockMs + 6, reserveThrough);
        }
        TEST_ASSERT_TRUE(drawnPatternActive());
        TEST_ASSERT_EQUAL_STRING(edit == Edit::Pause ? "pausing" : "running", drawnPatternStatus().speed.state);
        TEST_ASSERT_EQUAL_DOUBLE(edit == Edit::Pause ? 0 : edit == Edit::Sensation ? 80 : 100,
                                 drawnPatternStatus().speed.speedPct);
        if (edit == Edit::Sensation) {
            // The new strength is recorded where the hardware first used it.
            PatternRateStamp feel{}, first{};
            for (uint32_t sequence = rateSequence; sequence && drawnPatternRateStamp(sequence, feel); --sequence) {
                if (feel.requestedStrength != .5f) break;
                first = feel;
            }
            TEST_ASSERT_EQUAL_FLOAT(.5f, first.requestedStrength);
            TEST_ASSERT_EQUAL_UINT32(before + Planner::retargetPrefix, first.frameIndex);
            TEST_ASSERT_EQUAL_FLOAT(0.f, feel.requestedStrength); // the stamp before it kept zero
        }
        cancelDrawnPattern();
        TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
    }
}

// An ordinary user Stop follows the same ready prefix and jerk-limited
// braking as Speed zero, then ends. Revocation and a second Stop still end
// playback at once.
void test_user_stop_brakes_along_the_pause_path_and_revocation_stays_immediate() {
    using Planner = frame_plan::RawFramePlanner;
    enum class Then { Settle, SecondStop, Guard, Lease };
    for (const auto then : {Then::Settle, Then::SecondStop, Then::Guard, Then::Lease}) {
        clockMs = 0;
        frames.clear();
        simulateReserve = false;
        io::observedPulseRunning = true;
        Planner::pumpInline = Planner::assistAvailable = true;
        motor.ready = true;
        motor.speed = 16000;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
        feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
        tick(3);
        simulateReserve = true;
        reserveThrough = clockMs + 16;
        tick(50);
        const auto before = frames.size();
        const auto expected = expectedHandoff(0, true, 8);
        requestDrawnPatternStop();
        TEST_ASSERT_TRUE(drawnPatternActive());
        tick(3);
        TEST_ASSERT_TRUE(drawnPatternActive());
        TEST_ASSERT_GREATER_THAN_UINT(before, frames.size()); // still feeding the moving shaft
        const auto braking = frames.size();
        if (then == Then::SecondStop) {
            requestDrawnPatternStop();
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
        } else if (then == Then::Guard) {
            motor.ready = false;
            tick();
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
        } else if (then == Then::Lease) {
            // A lapsing lease cannot restart or extend a brake. Past the
            // brake bound the session ends as the Stop it already is.
            clockMs += drawn_pattern::leaseMs;
            tick();
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
        } else {
            unsigned elapsed = 0;
            for (; elapsed < 3000 && drawnPatternActive(); ++elapsed) {
                if (elapsed % 1000 == 999) TEST_ASSERT_TRUE(renewDrawnPattern(revision));
                tick();
                if (drawnPatternActive()) TEST_ASSERT_GREATER_THAN_UINT32(clockMs, reserveThrough);
            }
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
            // The shaft finished the ready prefix, then braked exactly like a pause.
            TEST_ASSERT_GREATER_OR_EQUAL_UINT(before + expected.size(), frames.size());
            for (unsigned i = 0; i < expected.size(); ++i)
                TEST_ASSERT_EQUAL_INT32(expected[i].target, frames[before + i]);
            TEST_ASSERT_GREATER_THAN_UINT(before + expected.size(), frames.size());
            TEST_ASSERT_EQUAL_INT32(frames[frames.size() - 2], frames.back()); // came to rest
            PatternWork stats;
            TEST_ASSERT_TRUE(stoppedPatternWork(stats));
            TEST_ASSERT_EQUAL_UINT(1, stats.pauseChanges);
            continue;
        }
        const auto atStop = frames.size();
        TEST_ASSERT_LESS_OR_EQUAL_UINT(braking + 8, atStop);
        tick(5);
        TEST_ASSERT_EQUAL_UINT(atStop, frames.size());
    }
    // A loop that is still waiting at zero has nothing to brake.
    motor.ready = true;
    motor.speed = 0;
    simulateReserve = false;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick();
    requestDrawnPatternStop();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
}

// Losing the controlling connection leaves an explicit zero at once, so the
// lost controller's Speed cannot reach the menu or the next Play. A moving
// remote loop brakes along its drawing (never a hard stop), then ends with
// "remote_release". Wired recall and an idle controller are unaffected.
void test_controller_loss_resets_the_remote_speed() {
    using Planner = frame_plan::RawFramePlanner;
    settings.speedBLE = 60;
    motor.speed = 16000;
    Planner::pumpInline = Planner::assistAvailable = true;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    tick(3);
    simulateReserve = true;
    reserveThrough = clockMs + 16;
    tick(50);
    TEST_ASSERT_TRUE(drawnPatternActive());
    const auto before = frames.size();
    const auto expected = expectedHandoff(0, true, 8);
    TEST_ASSERT_TRUE(cancelRemoteDrawnPattern());
    TEST_ASSERT_TRUE(settings.speedBLE.has_value());
    TEST_ASSERT_EQUAL_FLOAT(0, settings.speedBLE.value());
    TEST_ASSERT_TRUE(bleState.lastSpeedCommandWasFromBLE);
    TEST_ASSERT_TRUE(drawnPatternActive()); // braking, not cut
    TEST_ASSERT_TRUE(cancelRemoteDrawnPattern()); // a repeat keeps braking
    // No renewals arrive from a lost controller. The brake still finishes.
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("remote_release", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(before + expected.size(), frames.size());
    for (unsigned i = 0; i < expected.size(); ++i)
        TEST_ASSERT_EQUAL_INT32(expected[i].target, frames[before + i]);
    TEST_ASSERT_EQUAL_INT32(frames[frames.size() - 2], frames.back()); // came to rest
    TEST_ASSERT_FALSE(cancelRemoteDrawnPattern());
    simulateReserve = false;

    settings.speedBLE = 60;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    tick(3);
    cancelRemoteDrawnPattern();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_FLOAT(60, settings.speedBLE.value());
    cancelDrawnPattern();
    cancelRemoteDrawnPattern();
    TEST_ASSERT_EQUAL_FLOAT(60, settings.speedBLE.value());
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
}

// A worker calculation held outside the ring lock across a pause, Stop or
// revocation can never publish after that change.
void test_inflight_row_cannot_cross_a_pause_handoff_or_owner_change() {
    using Planner = frame_plan::RawFramePlanner;
    enum class Change { Pause, Stop, Guard, Lease, Geometry };
    for (auto change : {Change::Pause, Change::Stop, Change::Guard, Change::Lease, Change::Geometry}) {
        clockMs = 0;
        frames.clear();
        crossings.clear();
        Planner::pumpInline = true;
        motor.from = -1182;
        motor.to = motor.position = 0;
        motor.speed = 3000;
        motor.acceleration = 500000;
        motor.ready = true;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
            shelfQ16, sizeof(shelfQ16)-1, 12000, revision, false, drawn_pattern::SampleFormat::Q16)));
        stopAtFrame = 500;
        for (unsigned i = 0; frames.size() < stopAtFrame && i < 2000; ++i) tick();
        Planner::pumpInline = false;
        stopAtFrame = 501;
        tick();
        TEST_ASSERT_EQUAL_UINT(stopAtFrame, frames.size());
        const auto before = frames.size();
        const auto expected = expectedHandoff(0, true, 4);
        // The accepted row opened one ring slot. Hold the worker's next
        // positive row outside the ring lock while the controls change.
        auto *planner = rawPlanner;
        std::atomic<bool> captured{false}, resume{false};
        planner->retainForTest();
        std::thread worker([&] {
            planner->prepare([&] {
                captured = true;
                while (!resume.load()) std::this_thread::yield();
            });
            planner->releaseForTest();
        });
        while (!captured.load()) std::this_thread::yield();
        stopAtFrame = 0;
        feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 8000};
        if (change == Change::Guard) motor.ready = false;
        if (change == Change::Lease) renewedAt = clockMs - drawn_pattern::leaseMs; // lapse, no gap
        if (change == Change::Geometry) motor.from += 20;
        if (change == Change::Stop) cancelDrawnPattern();
        motor.speed = 0;
        tick();
        const bool active = drawnPatternActive();
        const auto after = frames.size();
        resume = true;
        worker.join();
        if (change == Change::Pause || change == Change::Lease || change == Change::Geometry) {
            // A lapsed lease or a new window brakes exactly like a pause.
            TEST_ASSERT_TRUE(active);
            TEST_ASSERT_LESS_OR_EQUAL_UINT(before + Planner::retargetPrefix, after);
            Planner::pumpInline = true;
            tick(20);
            TEST_ASSERT_GREATER_OR_EQUAL_UINT(before + expected.size(), frames.size());
            for (unsigned i = 0; i < expected.size(); ++i) {
                TEST_ASSERT_EQUAL_INT32(expected[i].target, frames[before + i]);
                TEST_ASSERT_EQUAL_UINT16(expected[i].crossing, crossings[i]);
            }
            if (change == Change::Pause) {
                cancelDrawnPattern();
            } else {
                for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
                TEST_ASSERT_FALSE(drawnPatternActive());
                TEST_ASSERT_EQUAL_STRING(change == Change::Lease ? "lease_expired" : "window_changed",
                                         drawnPatternStatus().lastStop.reason);
            }
            PatternWork stats;
            TEST_ASSERT_TRUE(stoppedPatternWork(stats));
            TEST_ASSERT_EQUAL_UINT(Planner::retargetPrefix, stats.pauseAdopted);
        } else {
            TEST_ASSERT_FALSE(active);
            TEST_ASSERT_EQUAL_UINT(before, after);
            tick();
            TEST_ASSERT_EQUAL_UINT(before, frames.size());
        }
    }
}

void test_live_clock_survives_observed_22ms_without_background_rows_and_stops_on_real_exhaustion() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::pumpInline = false;
    motor.speed = 1600;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(2);
    for (unsigned i = 0; i < Planner::warmupRows; ++i) rawPlanner->prepare([] {});
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 6400};
    tick(2);
    TEST_ASSERT_EQUAL_UINT(Planner::warmupRows, frames.size());
    // The 16 ms observed electrical reserve is all the hardware can use.
    // Suspend the background planner for the failed 22 ms, then longer.
    simulateReserve = true;
    reserveThrough = clockMs + 16;
    tick(22);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(10, frames.size() - Planner::warmupRows);
    tick(60);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_LESS_OR_EQUAL_UINT(16, reserveThrough - clockMs);
    const auto accepted = frames.size();
    clockMs = reserveThrough;
    tick(); // now suspend BOTH service paths past electrical exhaustion
    TEST_ASSERT_EQUAL_STRING("pulse_underrun", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_UINT(accepted, frames.size());
    PatternFeedGap gap;
    TEST_ASSERT_TRUE(stoppedPatternFeedGap(gap));
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(35, gap.assistPublished);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(gap.assistPublished, gap.assistAttempts);
}

void test_two_planners_publish_one_ordinal_and_an_explicit_stop_during_assist_retains_nothing() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::pumpInline = false;
    motor.speed = 1000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(2);
    for (unsigned i = 0; i < Planner::warmupRows; ++i) rawPlanner->prepare([] {});
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 6400};
    tick(2);
    auto *old = rawPlanner;
    TEST_ASSERT_TRUE(old->requestAssist(0));
    old->assist([&] { old->prepare([] {}); }); // CPU0 wins this ordinal
    TEST_ASSERT_NOT_NULL(old->front());
    old->pop();
    TEST_ASSERT_NULL(old->front());
    old->prepare([&] {
        TEST_ASSERT_TRUE(old->requestAssist(0));
        old->assist([] {}); // CPU1 wins the next ordinal
    });
    TEST_ASSERT_NOT_NULL(old->front());
    old->pop();
    TEST_ASSERT_NULL(old->front());
    const auto accepted = frames.size();
    TEST_ASSERT_TRUE(old->requestAssist(0));
    old->assist([&] {
        cancelDrawnPattern();
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
        tick(2);
    });
    TEST_ASSERT_EQUAL_UINT(accepted, frames.size());
    TEST_ASSERT_NULL(rawPlanner->front()); // old in-flight row never entered replacement
}

void test_live_positive_retarget_recharges_low_peripheral_and_stamps_only_latest_boundary() {
    using Planner = frame_plan::RawFramePlanner;
    motor.speed = 5000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    tick(3);
    Planner::pumpInline = false;
    const auto before = frames.size();
    PatternRateStamp original{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, original));
    const auto initialRate = drawnPatternStatus().speed.phaseRateHz;
    motor.speed = 14000;
    simulateReserve = true;
    reserveThrough = clockMs + 7; // 6 ms before an append, 8 ms after one
    tick();
    TEST_ASSERT_EQUAL_UINT(before + 4, frames.size());
    TEST_ASSERT_EQUAL_UINT32(14, reserveThrough - clockMs);
    TEST_ASSERT_EQUAL_DOUBLE(initialRate, drawnPatternStatus().speed.phaseRateHz);
    // The physical failure followed one new-goal append by 13.064 ms.
    // Here that turn had an existing valid prefix, despite a stopped worker.
    clockMs += 12;
    motor.speed = 20000; // replace the pending edit; never extend its boundary
    tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    // Only ready rows of the applied law, as far as the 16 ms reserve allows.
    TEST_ASSERT_EQUAL_UINT(before + 11, frames.size());
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(14, reserveThrough - clockMs);
    TEST_ASSERT_EQUAL_DOUBLE(initialRate, drawnPatternStatus().speed.phaseRateHz);
    for (unsigned i = 0; i < 20; ++i) rawPlanner->prepare([] {});
    tick(12);
    TEST_ASSERT_GREATER_THAN_UINT(before + Planner::retargetPrefix, frames.size());
    PatternRateStamp changed{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, changed));
    TEST_ASSERT_EQUAL_UINT32(original.sequence + 1, changed.sequence);
    TEST_ASSERT_EQUAL_UINT32(before + Planner::retargetPrefix, changed.frameIndex);
    TEST_ASSERT_EQUAL_DOUBLE(100,drawnPatternStatus().speed.speedPct);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(16, reserveThrough - clockMs);
}

void test_steady_raw_recharges_with_ready_frames_without_a_live_edit() {
    motor.speed = 5000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    tick(3);
    TEST_ASSERT_FALSE(rawPlanner->positivePending());

    const auto before = frames.size();
    simulateReserve = true;
    reserveThrough = clockMs + 3; // 2 ms left on the next service
    tick();
    TEST_ASSERT_EQUAL_UINT(6, frames.size() - before);
    TEST_ASSERT_EQUAL_UINT32(14, reserveThrough - clockMs);

    clockMs += 6; // the measured no-append interval was 6.556 ms
    tick();       // one millisecond host tick, peripheral still running
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(14, reserveThrough - clockMs);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(16, reserveThrough - clockMs);

    const auto last = frames.size();
    clockMs = reserveThrough; // a genuine exhaustion still stops before another pulse
    tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(last, frames.size());
    TEST_ASSERT_EQUAL_STRING("pulse_underrun", drawnPatternStatus().lastStop.reason);
}

void test_saved_marked_speed_change_refills_through_the_first_fading_gain_command() {
    using namespace drawn_pattern;
    // Actual 23.95 mm saved Q16 trial, before the vibration window.
    // The 1% path was still active when a 16% Speed edit began its fade.

    Modifiers marks;
    marks.entries[marks.count++] = {200,625,0};
    marks.entries[marks.count++] = {875,875,30000};
    motor.from = -479;
    motor.to = 0;
    motor.speed = 200;
    motor.strength = 1;
    motor.acceleration = 500000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
        shelfQ16, sizeof(shelfQ16)-1, 12000, revision, true, SampleFormat::Q16, marks)));
    compactHolds = true;
    stopAtFrame = 443;
    while (frames.size() < stopAtFrame && clockMs < 3000) tick();
    TEST_ASSERT_EQUAL_UINT(443, frames.size());
    TEST_ASSERT_EQUAL_DOUBLE(1, vibration.gain.value());
    const PhaseLimits outgoing{goalRate, clockAcceleration, clockJerk};
    motor.speed = 3200;
    stopAtFrame = 447;
    while (frames.size() < stopAtFrame && clockMs < 3000) tick();
    TEST_ASSERT_EQUAL_UINT(447, frames.size());
    TEST_ASSERT_TRUE(reconfigureAfterFade);
    const unsigned boundary = 443 + frame_plan::RawFramePlanner::retargetPrefix;
    auto expectedPhase = motionPhase;
    for (unsigned i=447; i<boundary; ++i)
        expectedPhase.advance(.002, outgoing, activeMarkers->index, motor.strength);
    stopAtFrame = 0;
    simulateReserve = true;
    timedWriteCostMs = 1;
    reserveThrough = clockMs + 7;
    tick();
    TEST_ASSERT_GREATER_THAN_UINT(451, frames.size());
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(14, reserveThrough - clockMs);
    timedWriteCostMs = 0;
    for (unsigned i = 0; i < 20 && frames.size() <= boundary; ++i) {
        tick();
        TEST_ASSERT_GREATER_OR_EQUAL_UINT(13, reserveThrough - clockMs);
    }
    PatternRateStamp stamp{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, stamp));
    TEST_ASSERT_EQUAL_UINT32(boundary, stamp.frameIndex);
    TEST_ASSERT_EQUAL_DOUBLE(1, stamp.gain);
    TEST_ASSERT_EQUAL_DOUBLE(0, stamp.targetGain);
    TEST_ASSERT_FLOAT_WITHIN(1e-7, expectedPhase.phase, stamp.phase);
    // Actual 8.649 ms without another write exhausted the old 6 ms queue.
    timedWriteCostMs = 0;
    clockMs += 8;
    tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_LESS_OR_EQUAL_UINT(16, reserveThrough - clockMs);
}

void test_real_slow_to_fast_boundary_commits_its_actual_frame_clock_during_refill() {
    // Actual Q8, 30.6 mm travel, 5% Sensation and 1 -> 18% Speed.
    // The retained 1% law ends before row 414. Near this phase the next
    // dozen targets can be identical, although their clocks differ.
    const char brake[] = "000103060b11181f28313b46515c6874808b97a3aeb9c4ced7e0e7eef4f9fcfe"
                         "fffefcf9f4eee7e0d7cec4b9aea3978b8074685c51463b31281f18110b060301";
    motor.from = -612;
    motor.to = 0;
    motor.speed = 200;
    motor.acceleration = 50000;
    motor.strength = .05;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
                          int(startDrawnPattern(brake, sizeof(brake)-1, 18850, revision, true)));
    stopAtFrame = 398;
    while (frames.size() < stopAtFrame && clockMs < 3000) tick();
    TEST_ASSERT_EQUAL_UINT(398, frames.size());
    PatternRateStamp old{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, old));
    using Planner = frame_plan::RawFramePlanner;
    auto expected = motionPhase;
    const drawn_pattern::PhaseLimits oldLimits{goalRate, clockAcceleration, clockJerk};
    for (unsigned i = 0; i < Planner::retargetPrefix; ++i)
        expected.advance(.002, oldLimits, unmarked, motor.strength);
    motor.speed = 3600;
    const unsigned boundary = 398 + Planner::retargetPrefix;
    stopAtFrame = boundary - 4;
    while (frames.size() < stopAtFrame && clockMs < 3000) tick();
    TEST_ASSERT_EQUAL_UINT(boundary - 4, frames.size());
    PatternRateStamp pendingStamp{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, pendingStamp));
    TEST_ASSERT_EQUAL_UINT32(old.sequence, pendingStamp.sequence);

    stopAtFrame = 0;
    simulateReserve = true;
    timedWriteCostMs = 1;
    reserveThrough = clockMs + 5;
    tick();
    TEST_ASSERT_EQUAL_UINT(boundary + 4, frames.size());
    PatternRateStamp changed{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, changed));
    TEST_ASSERT_EQUAL_UINT32(old.sequence + 1, changed.sequence);
    TEST_ASSERT_EQUAL_UINT32(boundary, changed.frameIndex);
    TEST_ASSERT_EQUAL_UINT32(acceptedAtMs[4], changed.atMs);
    TEST_ASSERT_LESS_THAN_UINT32(acceptedAtMs.back(), changed.atMs);
    TEST_ASSERT_FLOAT_WITHIN(1.e-7f, expected.phase, changed.phase);
    TEST_ASSERT_FLOAT_WITHIN(1.e-7f, expected.clock.rate(), changed.rateHz);
    // Reproduce the recorded 6.701ms interruption after healthy refilling.
    timedWriteCostMs = 0;
    clockMs += 6;
    tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(16, reserveThrough - clockMs);
}

void test_steady_recharge_rechecks_guard_before_its_next_prepared_row() {
    motor.speed = 5000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    tick(3);
    guardTripAfter = frames.size() + 4;
    simulateReserve = true;
    reserveThrough = clockMs + 3;
    tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(guardTripAfter, frames.size());
    TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
}

// A lease that lapses at a ready pulse boundary never extends the positive
// law: the following rows are the brake, and the loop ends at rest.
void test_owner_lease_expiring_at_a_ready_pulse_boundary_brakes_and_never_restarts() {
    motor.speed = 5000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    tick(3);
    simulateReserve = true;
    reserveThrough = clockMs + 16;
    tick(40);
    TEST_ASSERT_TRUE(drawnPatternActive());
    const auto before = frames.size();
    const auto expected = expectedHandoff(0, true, 8);
    renewedAt = clockMs - drawn_pattern::leaseMs; // lapses at this boundary
    tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_FALSE(renewDrawnPattern(revision)); // a late renewal cannot revive it
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("lease_expired", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(before + expected.size(), frames.size());
    for (unsigned i = 0; i < expected.size(); ++i)
        TEST_ASSERT_EQUAL_INT32(expected[i].target, frames[before + i]);
    TEST_ASSERT_EQUAL_INT32(frames[frames.size() - 2], frames.back());
    PatternWork stopped;
    TEST_ASSERT_TRUE(stoppedPatternWork(stopped));
    TEST_ASSERT_EQUAL_UINT(frames.size(), stopped.frames);
    const auto atStop = frames.size();
    tick(20);
    TEST_ASSERT_EQUAL_UINT(atStop, frames.size());
}

void test_guard_is_rechecked_before_extra_handoff_recharge_row() {
    motor.speed = 5000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    tick(3);
    guardTripAfter = frames.size() + 3;
    simulateReserve = true;
    reserveThrough = clockMs + 7;
    motor.speed = 20000;
    tick();
    TEST_ASSERT_EQUAL_UINT(guardTripAfter, frames.size());
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
}

void test_zero_replaces_a_pending_positive_goal_at_its_boundary_and_stop_stays_immediate() {
    using drawn_pattern::FrameTiming;
    motor.speed = 4000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, FrameTiming::Running, 0, 16000};
    tick(3);
    PatternRateStamp original{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, original));
    motor.speed = 20000;
    feedback = {io::Frame::Retry,"pulse_full",0,FrameTiming::Running};
    tick();
    TEST_ASSERT_TRUE(rawPlanner->positivePending());
    const auto boundary = frames.size() + frame_plan::RawFramePlanner::retargetPrefix;
    // Zero replaces the pending 100% goal at the same boundary. The applied
    // 20% rows that are already prepared still run, so braking never waits
    // for a row calculated after the edit.
    motor.speed = 0;
    feedback = {io::Frame::Accepted,nullptr,0,FrameTiming::Running};
    tick();
    TEST_ASSERT_EQUAL_DOUBLE(20, drawnPatternStatus().speed.speedPct);
    tick(20);
    PatternRateStamp zero{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, zero));
    TEST_ASSERT_EQUAL_UINT32(original.sequence + 1, zero.sequence); // 100% was never applied
    TEST_ASSERT_EQUAL_UINT(boundary, zero.frameIndex);
    TEST_ASSERT_EQUAL_DOUBLE(0, zero.goalRateHz);
    TEST_ASSERT_FALSE(rawPlanner->positivePending());
    TEST_ASSERT_EQUAL_STRING("pausing", drawnPatternStatus().speed.state);
    motor.speed = 4000; // resume while braking
    tick();
    motor.speed = 20000;
    feedback = {io::Frame::Retry,"pulse_full",0,FrameTiming::Running};
    tick();
    TEST_ASSERT_TRUE(rawPlanner->positivePending());
    const auto accepted = frames.size();
    cancelDrawnPattern();
    feedback = {io::Frame::Accepted,nullptr,0,FrameTiming::Running};
    tick(20);
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(accepted, frames.size());
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
}

void test_rejected_next_row_does_not_hide_a_started_prefill() {
    using Planner = frame_plan::RawFramePlanner;
    Planner::pumpInline = false;
    motor.speed = 500;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(2);
    for (unsigned i = 0; i < Planner::capacity; ++i) rawPlanner->prepare([] {});
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Prefill};
    tick(2);
    feedback = {io::Frame::Retry, "pulse_full", 0, drawn_pattern::FrameTiming::Started};
    tick();
    const auto accepted = frames.size();
    motor.speed = 700; // invalidates only future RAM rows
    io::observedPulseRunning = false; // prefilled driver exhausted before a new row
    tick();
    TEST_ASSERT_EQUAL_STRING("pulse_underrun", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_UINT(accepted, frames.size());
}

void test_raw_low_water_reenters_with_unlocked_owner_and_bounded_cpu_turns() {
    motor.speed = 240;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(); // guarded finite move
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 6400};
    bool again = false;
    auto turn = [&]() { return serviceDrawnPattern(revision, 0, &again); };
    TEST_ASSERT_TRUE(turn());
    TEST_ASSERT_TRUE(again);
    const auto entryReads = finiteReads;
    const auto queueReads = legacyQueueReads;
    TEST_ASSERT_TRUE(renewDrawnPattern(revision));
    TEST_ASSERT_TRUE(turn());
    TEST_ASSERT_TRUE(again);
    TEST_ASSERT_TRUE(turn());
    TEST_ASSERT_FALSE(again); // lower-priority tasks get a blocking tick
    TEST_ASSERT_EQUAL_UINT(entryReads, finiteReads);
    TEST_ASSERT_EQUAL_UINT(queueReads, legacyQueueReads);
    feedback.queuedUs = drawn_pattern::refillBelowUs;
    TEST_ASSERT_TRUE(turn());
    TEST_ASSERT_FALSE(again);
    feedback.queuedUs = 1300;
    TEST_ASSERT_TRUE(turn());
    TEST_ASSERT_TRUE(again);
    feedback = {io::Frame::Retry, "pulse_full"};
    TEST_ASSERT_TRUE(turn());
    TEST_ASSERT_FALSE(again); // no spin when the hardware cannot accept a frame
    cancelDrawnPattern();
    const auto atStop = frames.size();
    TEST_ASSERT_FALSE(turn());
    TEST_ASSERT_FALSE(again);
    TEST_ASSERT_EQUAL_UINT(atStop, frames.size());
    PatternWork stopped;
    TEST_ASSERT_TRUE(stoppedPatternWork(stopped));
    TEST_ASSERT_EQUAL_UINT(3, stopped.immediateTurns);
    TEST_ASSERT_EQUAL_UINT(1, stopped.lowWaterYields);
    TEST_ASSERT_EQUAL_UINT(1300, stopped.minRunningUs);
    TEST_ASSERT_EQUAL_UINT(drawn_pattern::refillBelowUs, stopped.maxQueuedUs);
}




void test_zero_speed_arms_but_expiry_never_restarts() {
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(4999);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_TRUE(frames.empty());
    tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_FALSE(renewDrawnPattern(revision));
    motor.speed = 100;
    tick(25);
    TEST_ASSERT_TRUE(frames.empty());
}

void test_remote_renewal_zero_pause_and_no_restart_after_stop() {
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Busy), int(start()));
    tick(4990);
    TEST_ASSERT_TRUE(renewDrawnPattern(revision));
    motor.speed = 240;
    tick(700);
    TEST_ASSERT_FALSE(frames.empty());
    for (int32_t v : frames) TEST_ASSERT_TRUE(v >= motor.from && v <= motor.to);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(2000, drawnPatternStatus().periodMs);
    motor.speed = 0;
    tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT32(0, drawnPatternStatus().speed.periodMs);
    tick(1000);
    TEST_ASSERT_EQUAL_STRING("paused", drawnPatternStatus().speed.state);
    cancelDrawnPattern();
    TEST_ASSERT_EQUAL_INT(1, stops);
    const auto emitted = frames.size();
    motor.speed = 100;
    tick(20);
    TEST_ASSERT_EQUAL_UINT(emitted, frames.size());
}

void test_local_recall_survives_unrelated_remote_lease_but_obeys_user_controls() {
    motor.speed = 130;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    tick(5300);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_FALSE(renewDrawnPattern(revision));
    TEST_ASSERT_FALSE(cancelRemoteDrawnPattern());
    TEST_ASSERT_TRUE(drawnPatternActive());
    ++motor.from;
    tick();
    // A new window brakes on the old one, then ends.
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("window_changed", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_INT(1, stops);
}

void test_stored_lookup_preflight_rejects_active_legacy_or_drawn_motion() {
    TEST_ASSERT_EQUAL_INT(int(PatternStart::NotReady), int(drawnPatternStartStatus(revision - 1)));
    motor.queued = true;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Busy), int(drawnPatternStartStatus(revision)));
    motor.queued = false;
    motor.moving = true;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Busy), int(drawnPatternStartStatus(revision)));
    motor.moving = false;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(drawnPatternStartStatus(revision)));
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Busy), int(drawnPatternStartStatus(revision)));
}

void test_guard_rejection_and_stale_task_do_not_touch_a_new_owner() {
    motor.speed = 100;
    motor.moving = true;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Busy), int(start()));
    motor.moving = false;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    setDrawnPatternReady(revision - 1, false);
    TEST_ASSERT_FALSE(renewDrawnPattern(revision - 1));
    TEST_ASSERT_FALSE(serviceDrawnPattern(revision - 1));
    tick(100);
    TEST_ASSERT_TRUE(drawnPatternActive());
    motor.ready = false;
    tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::NotReady), int(start()));
}

void test_no_phase_catchup_after_backpressure_or_a_scheduling_gap() {
    motor.speed = 200;
    motor.serial = true;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(30);
    TEST_ASSERT_EQUAL_UINT(1, frames.size());
    feedback = {io::Frame::Retry, "serial_pending"};
    tick(100);
    TEST_ASSERT_EQUAL_UINT(1, frames.size());
    feedback = {io::Frame::Accepted};
    tick();
    TEST_ASSERT_EQUAL_UINT(2, frames.size());
    TEST_ASSERT_TRUE(std::abs(frames[1] - frames[0]) <= 4);
    clockMs += 201;
    tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(2, frames.size());
}

void test_verified_prime_tail_freezes_phase_and_preserves_raw_starvation_deadline() {
    motor.speed = 2;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    feedback = {io::Frame::Retry, "pulse_priming", 0, drawn_pattern::FrameTiming::PrimeTail};
    tick(500);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_TRUE(frames.empty());
    feedback = {io::Frame::Accepted};
    tick();
    TEST_ASSERT_EQUAL_INT(motor.to, frames.front());
    feedback = {io::Frame::Retry, "pulse_full"};
    tick(199);
    TEST_ASSERT_TRUE(drawnPatternActive());
    tick();
    TEST_ASSERT_EQUAL_STRING("pulse_full", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_UINT32(200, drawnPatternStatus().lastStop.frameGapMs);
}

void test_prime_tail_still_obeys_stop_zero_guard_lease_owner_and_service_loss() {
    motor.speed = 2;
    feedback = {io::Frame::Retry, "pulse_priming", 0, drawn_pattern::FrameTiming::PrimeTail};
    auto begin = [] {
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
        tick(260);
        TEST_ASSERT_TRUE(drawnPatternActive());
    };
    begin(); cancelDrawnPattern();
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
    begin(); motor.speed = 0; tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("pausing", drawnPatternStatus().speed.state);
    cancelDrawnPattern();
    motor.speed = 2;
    begin(); motor.ready = false; tick();
    TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
    motor.ready = true;
    begin(); tick(drawn_pattern::leaseMs - 260);
    // A brake that cannot progress past the prime tail ends at its bound.
    for (unsigned elapsed = 0; elapsed < 6000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("lease_expired", drawnPatternStatus().lastStop.reason);
    begin(); setDrawnPatternReady(revision, false, "mode_exit");
    TEST_ASSERT_EQUAL_STRING("mode_exit", drawnPatternStatus().lastStop.reason);
    setDrawnPatternReady(revision, true);
    begin(); clockMs += 200; tick();
    TEST_ASSERT_EQUAL_STRING("scheduler_gap", drawnPatternStatus().lastStop.reason);
}

void test_asymmetric_extension_loop_enters_at_shallow_end_and_reaches_deep_end() {
    motor.serial = true;
    motor.from = -1997;  // deepest native target
    motor.to = -1000;    // shallowest native target
    motor.speed = 100000;
    motor.acceleration = 100000000;
    const char pattern[] = "000000ffffffffff8080808040404000";
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
        int(startDrawnPattern(pattern, sizeof(pattern) - 1, 2000, revision)));
    tick(2001);
    TEST_ASSERT_EQUAL_UINT32(100, frames.size());
    TEST_ASSERT_EQUAL_INT32(-1000, frames[0]);   // y = 0
    TEST_ASSERT_TRUE(std::find(frames.begin(), frames.end(), -1997) != frames.end());
    TEST_ASSERT_TRUE(std::find(frames.begin(), frames.end(), -1500) != frames.end());
    TEST_ASSERT_TRUE(std::find(frames.begin(), frames.end(), -1250) != frames.end());
    TEST_ASSERT_TRUE(std::find(frames.begin()+1, frames.end(), -1000) != frames.end());
}

void test_first_stop_diagnostic_survives_idle_stops_and_clears_only_at_accepted_start() {
    motor.speed = 160;
    clockMs = 100;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(20);
    feedback = {io::Frame::Rejected, "pulse_start", -2};
    tick();
    cancelDrawnPattern();
    cancelRemoteDrawnPattern();
    setDrawnPatternReady(revision, false);
    auto status = drawnPatternStatus();
    TEST_ASSERT_FALSE(status.active);
    TEST_ASSERT_EQUAL_STRING("pulse_start", status.lastStop.reason);
    TEST_ASSERT_EQUAL_STRING("playing", status.lastStop.stage);
    TEST_ASSERT_EQUAL_UINT32(121, status.lastStop.atMs);
    TEST_ASSERT_EQUAL_UINT32(21, status.lastStop.elapsedMs);
    TEST_ASSERT_EQUAL_INT(-2, status.lastStop.driverResult);
    TEST_ASSERT_EQUAL_UINT32(1, status.lastStop.frameGapMs);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::NotReady), int(start()));
    TEST_ASSERT_EQUAL_STRING("pulse_start", drawnPatternStatus().lastStop.reason);
    setDrawnPatternReady(revision, true);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_NULL(drawnPatternStatus().lastStop.reason);
}

// Exercise the same JSON dispatcher the RAD setting.write handler uses after
// lease validation, the actual owner/mailbox and the production speed setter.
motion_link::SpeedWrite writeSpeed(motion_link::Owner &link, uint16_t connection,
                                  const char *path, double value) {
    JsonDocument args;
    if (value == std::floor(value)) args["value"] = static_cast<int>(value);
    else args["value"] = value;
    return motion_link::dispatchLeasedSpeed(path, args["value"], connection,
        [&](uint16_t source, float speed, bool select) {
            return applyLeasedBleSpeed(link, source, speed, select);
        });
}

void test_only_leased_current_owner_changes_live_speed_and_zero_retains_ownership() {
    using motion_link::SpeedWrite;
    motion_link::Owner link;
    link.onMotionCommand(7);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_EQUAL_INT(int(SpeedWrite::Invalid), int(writeSpeed(link, 7, "motion.speed", 32.5)));
    TEST_ASSERT_EQUAL_INT(int(SpeedWrite::Invalid), int(writeSpeed(link, 7, "motion.speed", 101)));
    TEST_ASSERT_EQUAL_INT(int(SpeedWrite::Disconnected),
                          int(writeSpeed(link, motion_link::kNoConnection, "motion.speed", 10)));
    TEST_ASSERT_FALSE(settings.speedBLE.has_value());
    TEST_ASSERT_EQUAL_INT(int(SpeedWrite::Applied), int(writeSpeed(link, 7, "motion.speedBle", 25.5)));
    TEST_ASSERT_FLOAT_WITHIN(.001f, 25.5f, settings.speedBLE.value());
    TEST_ASSERT_FALSE(bleState.lastSpeedCommandWasFromBLE);
    TEST_ASSERT_EQUAL_INT(int(SpeedWrite::Applied), int(writeSpeed(link, 7, "motion.speed", 50)));
    TEST_ASSERT_TRUE(bleState.lastSpeedCommandWasFromBLE);
    TEST_ASSERT_FLOAT_WITHIN(.001f, 50, settings.speedBLE.value());
    TEST_ASSERT_FLOAT_WITHIN(.001f, 0, settings.speed); // effective value remains owned by knob arbitration
    motor.speed = 200;
    tick(50);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_INT(int(SpeedWrite::Applied), int(writeSpeed(link, 7, "motion.speed", 0)));
    motor.speed = 0; // effective arbitrated input
    tick(500);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("paused", drawnPatternStatus().speed.state);
    TEST_ASSERT_EQUAL_INT(0, stops);
    writeSpeed(link, 7, "motion.speed", 100);
    motor.speed = 20000;
    tick();
    TEST_ASSERT_TRUE(drawnPatternActive());
    writeSpeed(link, 8, "motion.speed", 75);
    // Another controller's write takes ownership; the moving loop brakes.
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_UINT16(8, link.owner());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    writeSpeed(link, 8, "motion.speed", 75); // a wired loop has no BLE owner
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_TRUE(link.takeCommand(8, "set:speed:75", cancelDrawnPattern));
    TEST_ASSERT_FALSE(drawnPatternActive()); // unleased legacy text on the same link
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(4900);
    writeSpeed(link, 8, "motion.speed", 50);
    tick(100);
    // A setting write does not renew the five-second lease: the loop brakes.
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("lease_expired", drawnPatternStatus().lastStop.reason);
}

void test_full_stroke_high_speed_and_live_changes_preserve_phase_and_limits() {
    motion_link::Owner link;
    link.onMotionCommand(8);
    motor.from = -10000; // maximum configured 500 mm, 20 steps/mm
    motor.to = 0;
    motor.acceleration = 1000000; // classic 50,000 mm/s²
    timedPulses = true;
    const char smooth[] = "000a254f7fb0daf5fff5dab07f4f250a";
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
        int(startDrawnPattern(smooth, sizeof(smooth)-1, 500, revision)));
    drawn_pattern::Waveform wave;
    TEST_ASSERT_TRUE(wave.decode(smooth, sizeof(smooth)-1, 500));
    unsigned peaks = 0;
    int32_t previous = motor.to;
    for (int percent : {15, 100, 35, 80, 25, 100, 25}) {
        TEST_ASSERT_EQUAL_INT(int(motion_link::SpeedWrite::Applied),
                              int(writeSpeed(link, 8, "motion.speed", percent)));
        motor.speed = 200.0 * settings.speedBLE.value(); // 20kHz at 100%
        const uint32_t period = wave.pace(10000, 20000, motor.acceleration, motor.speed/20000, 2).periodMs;
        tick(2);
        TEST_ASSERT_EQUAL_UINT32(period, drawnPatternStatus().periodMs);
        const auto stepCount = frames.size();
        for (uint32_t elapsed = 0; elapsed < period + 250; ++elapsed) {
            if (elapsed % 1000 == 0) TEST_ASSERT_TRUE(renewDrawnPattern(revision));
            tick();
        }
        TEST_ASSERT_TRUE(drawnPatternActive());
        const auto first = frames.begin() + stepCount;
        TEST_ASSERT_LESS_OR_EQUAL_INT32(motor.from+2, *std::min_element(first, frames.end()));
        TEST_ASSERT_GREATER_OR_EQUAL_INT32(motor.to-2, *std::max_element(first, frames.end()));
    }
    for (const int32_t target : frames) {
        TEST_ASSERT_TRUE(target >= motor.from && target <= motor.to);
        const auto steps = static_cast<unsigned>(std::abs(target-previous));
        TEST_ASSERT_LESS_OR_EQUAL_UINT(40, steps); // includes live changes, no phase jumps
        peaks = std::max(peaks, steps);
        previous = target;
    }
    TEST_ASSERT_EQUAL_UINT(40, peaks);
    TEST_ASSERT_EQUAL_INT(0, stops);
}

void test_rate_stamp_history_uses_accepted_frames_and_preserves_real_prefill_time() {
    using drawn_pattern::FrameTiming;
    motor.speed=20;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),int(start()));
    feedback={io::Frame::Accepted,nullptr,0,FrameTiming::Prefill};
    tick(2);
    PatternRateStamp first{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0,first));
    TEST_ASSERT_TRUE(first.first);
    TEST_ASSERT_FALSE(first.leadKnown);
    TEST_ASSERT_FLOAT_WITHIN(.000001,0.,first.phase);
    clockMs+=37;
    feedback={io::Frame::Retry,"pulse_full",0,FrameTiming::Started};
    tick();
    PatternRateStamp revised{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(first.sequence,revised));
    TEST_ASSERT_TRUE(revised.leadKnown);
    TEST_ASSERT_EQUAL_UINT32(first.atMs,revised.atMs);
    TEST_ASSERT_EQUAL_UINT32(clockMs-first.atMs+27,revised.leadBoundMs);
    const auto boundary = frames.size() + frame_plan::RawFramePlanner::retargetPrefix;
    motor.speed=120;
    tick();
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0,revised));
    TEST_ASSERT_EQUAL_UINT32(first.sequence,revised.sequence);
    feedback={io::Frame::Accepted,nullptr,0,FrameTiming::Running};
    tick(8); // through the 32 ms prefix of the applied law
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0,revised));
    TEST_ASSERT_EQUAL_UINT32(first.sequence+1,revised.sequence);
    TEST_ASSERT_EQUAL_UINT32(boundary,revised.frameIndex);
    TEST_ASSERT_NOT_EQUAL(first.periodMs,revised.periodMs);
    TEST_ASSERT_FALSE(revised.first);
    TEST_ASSERT_TRUE(revised.leadKnown);
    TEST_ASSERT_EQUAL_UINT16(27,revised.leadBoundMs);
    const auto change=revised.sequence;
    cancelDrawnPattern();
    TEST_ASSERT_TRUE(drawnPatternRateStamp(change,revised));
    TEST_ASSERT_TRUE(drawnPatternRateStamp(first.sequence,revised));
    // A stop before hardware start cannot turn this Play's unknown queue
    // latency into a known value when some later Play starts.
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),int(start()));
    feedback={io::Frame::Accepted,nullptr,0,FrameTiming::Prefill};
    tick(2);
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0,revised));
    const auto abandoned=revised.sequence;
    TEST_ASSERT_TRUE(revised.first);
    cancelDrawnPattern();
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),int(start()));
    feedback={io::Frame::Accepted,nullptr,0,FrameTiming::Started};
    tick(2);
    TEST_ASSERT_TRUE(drawnPatternRateStamp(abandoned,revised));
    TEST_ASSERT_FALSE(revised.leadKnown);
    // Eight retained events, including the latest, span multiple Plays.
    for (int i=0;i<9;++i) { motor.speed=30+3*i; tick(8); }
    TEST_ASSERT_FALSE(drawnPatternRateStamp(first.sequence,revised));
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0,revised));
    const auto latest=revised.sequence;
    for (uint32_t seq=latest-7;seq<=latest;++seq)
        TEST_ASSERT_TRUE(drawnPatternRateStamp(seq,revised));
}

void test_modifier_zero_reproduces_each_original_target_and_strength_writes_obey_ownership() {
    using namespace drawn_pattern;
    motor.speed = 320;
    motor.stepsPerMm = 20;
    timedPulses = true;
    const auto plain = start(true);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(plain));
    tick(3500);
    const auto reference = frames;
    cancelDrawnPattern();
    frames.clear();
    nextPulseAt = 0;
    Modifiers m;
    m.count = 2;
    m.entries[0] = {200, 400, 0};
    m.entries[1] = {700, 700, 250};
    const auto launch = [&](bool local = false) {
        return startDrawnPattern(samples, 32, 2000, revision, local, SampleFormat::Q8, m);
    };
    motion_link::Owner link;
    link.onMotionCommand(7);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(launch()));
    tick(3500);
    TEST_ASSERT_TRUE(reference == frames);
    PatternRateStamp before{}, after{};
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, before));
    TEST_ASSERT_TRUE(applyLeasedBleSensation(link, 7, 50));
    tick(8);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, after));
    TEST_ASSERT_TRUE(after.sequence > before.sequence);
    TEST_ASSERT_EQUAL_UINT32(0, before.frameIndex);
    TEST_ASSERT_TRUE(after.frameIndex > before.frameIndex);
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, std::fmod(after.frameIndex * .012, 1.), after.carrier);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, .5, after.requestedStrength);
    TEST_ASSERT_TRUE(after.carrier >= 0 && after.carrier < 1);
    TEST_ASSERT_FALSE(applyLeasedBleSensation(link, motion_link::kNoConnection, 80));
    TEST_ASSERT_FALSE(applyLeasedBleSensation(link, 7, 180));
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_TRUE(applyLeasedBleSensation(link, 7, 0));
    tick(4);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_TRUE(applyLeasedBleSensation(link, 8, 80));
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_INT(8, link.owner());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(launch(true)));
    TEST_ASSERT_TRUE(applyLeasedBleSensation(link, 8, 20));
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_TRUE(applyLeasedBleSensation(link, 8, 20));
    TEST_ASSERT_TRUE(drawnPatternActive());
}

void test_sensation_preserves_plain_commands_including_live_edits_and_speed_zero() {
    const char fullWidth[] =
        "000000990266056509970efc15931d5e265b308a3ba8470a526f5dd36937749b"
        "80008b6496c8a22cad90b8f5c457cf75d9a4e2a1ea6cf103f668fa9afd99"
        "ff66ffffff66fd99fa9af668f103ea6ce2a1d9a4cf75c457b8f5ad90a22"
        "c96c88b648000749b69375dd3526f470a3ba8308a265b1d5e15930efc0997"
        "056502660099";
    for (bool serial : {false, true}) {
        std::vector<int32_t> reference;
        std::vector<uint16_t> edges;
        for (int level : {50, 0, 1, 100, -1}) {
            setUp();
            motor.serial = serial;
            motor.from = -3280;
            motor.to = 0;
            motor.acceleration = io::baseAcceleration(1000000);
            timedPulses = !serial;
            io::setSensation(level < 0 ? 0 : level);
            motion_link::Owner lease;
            lease.onMotionCommand(7);
            TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
                fullWidth, sizeof(fullWidth) - 1, 12000, revision, false, drawn_pattern::SampleFormat::Q16)));
            tick(20);
            TEST_ASSERT_EQUAL_STRING("waiting", drawnPatternStatus().speed.state);
            TEST_ASSERT_TRUE(frames.empty());
            motor.speed = serial ? 1000 : 20000;
            for (unsigned t = 0; t < 6200; ++t) {
                if (t % 1000 == 0) TEST_ASSERT_TRUE(renewDrawnPattern(revision));
                if (t == 900) motor.speed = 0;
                if (t == 4000) {
                    TEST_ASSERT_EQUAL_STRING("paused", drawnPatternStatus().speed.state);
                    motor.speed = serial ? 250 : 5000;
                }
                if (t == 4800) motor.speed *= 4;
                if (level < 0 && t % 137 == 0) {
                    constexpr unsigned levels[] = {0, 1, 50, 100};
                    TEST_ASSERT_TRUE(applyLeasedBleSensation(lease, 7, levels[(t / 137) % 4]));
                }
                tick();
            }
            TEST_ASSERT_TRUE(drawnPatternActive());
            TEST_ASSERT_TRUE(*std::min_element(frames.begin(), frames.end()) <
                             *std::max_element(frames.begin(), frames.end()));
            if (reference.empty()) { reference = frames; edges = crossings; }
            else { TEST_ASSERT_TRUE(reference == frames); TEST_ASSERT_TRUE(edges == crossings); }
            cancelDrawnPattern();
            const auto committed = frames.size();
            tick(10);
            TEST_ASSERT_EQUAL_UINT(committed, frames.size());
        }
    }
}

void test_whole_sine_range_has_an_effect_at_low_speed_without_retiming_the_base() {
    using namespace drawn_pattern;
    const char sine[] = "000009be257d4f047fffb0fbda82f641fffff641da82b0fb80004f04257d09be";
    Modifiers marked;
    marked.entries[marked.count++] = {0, 1000, 0};
    for (const auto speed : {1000, 5000}) {
        std::vector<double> basePhase;
        std::vector<int32_t> baseRows;
        for (const unsigned strength : {0, 50, 100}) {
            setUp();
            timedPulses = true;
            motor.from = -3280;
            motor.to = 0;
            motor.speed = speed;
            motor.acceleration = io::baseAcceleration(1000000);
            io::setSensation(strength);
            TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
                sine, sizeof(sine) - 1, 12000, revision, true, SampleFormat::Q16, marked)));
            unsigned differences = 0;
            for (unsigned i = 0; i < 6000; ++i) {
                tick(2);
                const auto row = frames.empty() ? motor.position : frames.back();
                if (strength == 0) {
                    basePhase.push_back(motionPhase.phase);
                    baseRows.push_back(row);
                } else {
                    TEST_ASSERT_EQUAL_DOUBLE(basePhase[i], motionPhase.phase);
                    if (baseRows[i] != row) ++differences;
                }
            }
            if (strength) TEST_ASSERT_GREATER_THAN_UINT(100, differences);
            cancelDrawnPattern();
        }
    }
}

void test_marked_plateau_streams_six_hz_through_both_backends_and_hard_stop() {
    using namespace drawn_pattern;
    const char flat[] = "80808080808080808080808080808080";
    Modifiers m;
    m.count = 1;
    m.entries[0] = {0, 1000, 0};
    motor.speed = 20000;
    motor.acceleration = 100000;
    motor.stepsPerMm = 20;
    motor.strength = 1;
    for (bool serial : {false, true}) {
        motor.serial = serial;
        timedPulses = !serial;
        nextPulseAt = 0;
        frames.clear();
        motor.ready = true;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
                              int(startDrawnPattern(flat, 32, 4000, revision, true, SampleFormat::Q8, m)));
        tick(4500);
        TEST_ASSERT_TRUE(drawnPatternActive());
        const int32_t centre = motor.to - std::lround((motor.to - motor.from) * 128. / 255.);
        bool above = false, below = false;
        unsigned crossings = 0;
        for (size_t i = 1; i < frames.size(); ++i) {
            TEST_ASSERT_TRUE(frames[i] >= motor.from && frames[i] <= motor.to);
            above |= frames[i] > centre + 2;
            below |= frames[i] < centre - 2;
            if (frames[i] > centre && frames[i - 1] <= centre) ++crossings;
        }
        TEST_ASSERT_TRUE(above && below);
        TEST_ASSERT_GREATER_THAN_UINT32(12, crossings);
        motor.ready = false;
        tick(1);
        TEST_ASSERT_FALSE(drawnPatternActive());
        TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
    }
}
void test_paged_markers_survive_controller_copy_and_give_exact_pause() {
    using namespace drawn_pattern;
    Modifiers list;
    TEST_ASSERT_TRUE(list.reserve(17));
    for (uint16_t i = 0; i < 15; ++i) list.entries[list.count++] = {uint16_t(i * 40), uint16_t(i * 40), 20};
    list.entries[list.count++] = {600, 700, 0};
    list.entries[list.count++] = {900, 900, 1234};
    TEST_ASSERT_TRUE(list.valid() && effectsSpaced(list));
    motor.strength = 1;
    motor.speed = 2000;
    motor.stepsPerMm = 20;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
                          int(startDrawnPattern(samples, 32, 2000, revision, true, SampleFormat::Q8, list)));
    // The mailbox owns this data independently of the upload's lifetime.
    list.entries[16] = {910, 910, 999};
    uint16_t duration = 0;
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, .9, activeMarkers->index.upcoming(.8, duration));
    TEST_ASSERT_EQUAL_UINT16(1234, duration);
    TEST_ASSERT_TRUE(activeMarkers->index.range(.65) != nullptr);
    tick(25);
    TEST_ASSERT_TRUE(drawnPatternActive());
    cancelDrawnPattern();
    TEST_ASSERT_FALSE(activeMarkers);
}

void test_effects_closer_than_the_minimum_gap_are_refused_before_playback() {
    using namespace drawn_pattern;
    motor.speed = 450;
    motor.stepsPerMm = 20;
    motor.strength = 1.;
    auto grid = std::make_unique<Modifiers>();
    TEST_ASSERT_TRUE(grid->reserve(Modifiers::capacity));
    for (uint16_t i = 0; i < Modifiers::capacity; ++i) grid->entries[grid->count++] = {i, i, uint16_t(i + 1)};
    TEST_ASSERT_TRUE(grid->valid());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::TooDense),
                          int(startOwnedDrawnPattern(samples, 32, 2000, revision, true,
                                                     SampleFormat::Q8, std::move(grid))));
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_FALSE(activeMarkers);

    Modifiers close;
    close.count = 2;
    close.entries[0] = {500, 500, 100};
    close.entries[1] = {uint16_t(500 + minEffectGap - 1), uint16_t(500 + minEffectGap - 1), 100};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::TooDense),
                          int(startDrawnPattern(samples, 32, 2000, revision, true, SampleFormat::Q8, close)));
    close.entries[1] = {uint16_t(500 + minEffectGap), uint16_t(500 + minEffectGap), 100};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
                          int(startDrawnPattern(samples, 32, 2000, revision, true, SampleFormat::Q8, close)));
    cancelDrawnPattern();
}

void test_remote_long_hold_keeps_lease_stop_and_guard_live_on_both_backends() {
    using namespace drawn_pattern;
    Modifiers markers;
    markers.count = 1;
    markers.entries[0] = {0, 0, 60000};
    motor.speed = 450;
    motor.stepsPerMm = 20;
    motor.strength = 1.;
    for (bool serial : {false, true}) {
        timedPulses = !serial;
        motor.serial = serial;
        auto play = [&]() {
            nextPulseAt = 0;
            frames.clear();
            TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
                samples, 32, 2000, revision, false, SampleFormat::Q8, markers)));
        };
        play();
        for (unsigned seconds = 0; seconds < 32; seconds += 4) {
            tick(4000);
            TEST_ASSERT_TRUE(renewDrawnPattern(revision));
        }
        TEST_ASSERT_TRUE(drawnPatternActive());
        TEST_ASSERT_FALSE(frames.empty());
        TEST_ASSERT_TRUE(std::all_of(frames.begin(), frames.end(), [&](int32_t v) { return v == motor.to; }));
        cancelDrawnPattern();
        TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
        play();
        tick(leaseMs);
        for (unsigned elapsed = 0; elapsed < 1000 && drawnPatternActive(); ++elapsed) tick();
        TEST_ASSERT_FALSE(drawnPatternActive());
        TEST_ASSERT_EQUAL_STRING("lease_expired", drawnPatternStatus().lastStop.reason);
        play();
        tick(100);
        motor.ready = false;
        tick();
        TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
        motor.ready = true;
    }
}

void test_refill_turn_is_bounded_and_retains_work_only_after_stop() {
    motor.speed = 500;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    PatternWork summary;
    TEST_ASSERT_FALSE(stoppedPatternWork(summary));
    tick(); // the first turn already issues rows: there is no finite entry move
    TEST_ASSERT_EQUAL_UINT(3, frames.size());
    tick();
    TEST_ASSERT_EQUAL_UINT(6, frames.size());
    feedback = {io::Frame::Retry, "pulse_full"};
    tick(4);
    TEST_ASSERT_TRUE(renewDrawnPattern(revision));
    cancelDrawnPattern();
    TEST_ASSERT_TRUE(stoppedPatternWork(summary));
    TEST_ASSERT_EQUAL_UINT(6, summary.frames);
    TEST_ASSERT_EQUAL_UINT(4, summary.retries);
    TEST_ASSERT_EQUAL_UINT(7, summary.plans);
    TEST_ASSERT_EQUAL_UINT(10, summary.submissions);
    TEST_ASSERT_LESS_OR_EQUAL_UINT(summary.plans, summary.movingPlans);
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_FALSE(stoppedPatternWork(summary));
    cancelDrawnPattern();
    TEST_ASSERT_TRUE(stoppedPatternWork(summary));
    TEST_ASSERT_EQUAL_UINT(0, summary.frames);
    TEST_ASSERT_EQUAL_UINT(0, summary.retries);
}

void test_raw_queue_acquisition_restamps_delayed_stationary_entry() {
    using drawn_pattern::FrameTiming;
    motor.speed = 500;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    feedback = {io::Frame::Accepted, nullptr, 0, FrameTiming::EntryHold};
    tick(3);
    PatternRateStamp entry, raw;
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, entry));
    TEST_ASSERT_TRUE(entry.first && entry.leadKnown);
    TEST_ASSERT_EQUAL_UINT16(0, entry.leadBoundMs);
    const auto entryFrames = frames.size();
    clockMs += 22;
    feedback = {io::Frame::Accepted, nullptr, 0, FrameTiming::Prefill};
    tick();
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, raw));
    TEST_ASSERT_EQUAL_UINT32(entry.sequence + 1, raw.sequence);
    TEST_ASSERT_EQUAL_UINT32(entryFrames, raw.frameIndex);
    TEST_ASSERT_EQUAL_UINT32(entry.periodMs, raw.periodMs);
    TEST_ASSERT_FALSE(raw.first || raw.leadKnown);
    const auto submittedAt = raw.atMs;
    clockMs += 4;
    feedback = {io::Frame::Retry, "pulse_full", 0, FrameTiming::Started};
    tick();
    TEST_ASSERT_TRUE(drawnPatternRateStamp(0, raw));
    TEST_ASSERT_TRUE(raw.leadKnown);
    TEST_ASSERT_EQUAL_UINT32(clockMs - submittedAt + 27, raw.leadBoundMs);
    cancelDrawnPattern();
    PatternWork summary;
    TEST_ASSERT_TRUE(stoppedPatternWork(summary));
    TEST_ASSERT_EQUAL_UINT32(raw.sequence, summary.rawStartSequence);
}

void test_stationary_lead_starts_a_fresh_clock_for_a_speed_edit_and_new_owner() {
    motor.speed = 500;
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::EntryHold};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(8);
    TEST_ASSERT_FALSE(frames.empty());
    const auto beforeEdit = frames.size();
    clockMs += 40;
    motor.speed = 600;
    for (int i = 0; i < 5; ++i) serviceDrawnPattern(revision);
    TEST_ASSERT_EQUAL_UINT(beforeEdit + 1, frames.size());
    tick(2);
    TEST_ASSERT_EQUAL_UINT(beforeEdit + 2, frames.size());

    const auto beforeRestart = frames.size();
    ++revision;
    setDrawnPatternReady(revision, true);
    clockMs += 40;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    for (int i = 0; i < 5; ++i) serviceDrawnPattern(revision);
    TEST_ASSERT_EQUAL_UINT(beforeRestart + 1, frames.size());
    tick(2);
    TEST_ASSERT_EQUAL_UINT(beforeRestart + 2, frames.size());
}

void test_retry_reuses_frame_but_replans_for_live_inputs_and_safety() {
    motor.speed = 500;
    motor.strength = .5;
    drawn_pattern::Modifiers marked;
    marked.entries[marked.count++] = {200, 625, 0};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(samples, 32, 2000, revision,
                               false, drawn_pattern::SampleFormat::Q8, marked)));
    feedback = {io::Frame::Retry, "pulse_full"};
    tick(8);
    motor.strength = 1;
    tick(2);
    motor.speed = 1000;
    tick(2);
    feedback = {io::Frame::Accepted};
    tick();
    motor.ready = false;
    tick();
    PatternWork summary;
    TEST_ASSERT_TRUE(stoppedPatternWork(summary));
    TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_UINT(3, summary.frames);
    TEST_ASSERT_EQUAL_UINT(12, summary.retries);
    TEST_ASSERT_EQUAL_UINT(15, summary.submissions);
    TEST_ASSERT_EQUAL_UINT(5, summary.plans);
}

void test_indefinite_zero_parks_and_resumes_same_phase_on_both_backends() {
    using namespace drawn_pattern;
    Modifiers modifiers;
    modifiers.entries[modifiers.count++] = {100, 650, 0};
    modifiers.entries[modifiers.count++] = {875, 875, 30000};
    for (bool serial : {false, true}) {
        motor.serial = serial;
        motor.acceleration = 500000;
        motor.strength = .5;
        motor.speed = 0;
        nextPulseAt = 0;
        timedPulses = !serial;
        const auto previousEntries = entrySubmissions;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
            samples, 32, 12000, revision, false, SampleFormat::Q8, modifiers)));
        tick(200);
        TEST_ASSERT_EQUAL_INT(previousEntries, entrySubmissions);
        TEST_ASSERT_EQUAL_STRING("waiting", drawnPatternStatus().speed.state);
        motor.speed = 5000;
        tick(800);
        TEST_ASSERT_TRUE(drawnPatternActive());
        TEST_ASSERT_EQUAL_INT(previousEntries+1, entrySubmissions);
        motor.speed = 0;
        tick();
        for (unsigned i=0; i<2000 && std::string(drawnPatternStatus().speed.state)!="paused"; ++i) tick();
        const auto quiet = drawnPatternStatus();
        TEST_ASSERT_TRUE(quiet.active);
        TEST_ASSERT_EQUAL_STRING("paused", quiet.speed.state);
        TEST_ASSERT_EQUAL_UINT32(0, quiet.periodMs);
        TEST_ASSERT_EQUAL_DOUBLE(0, quiet.speed.phaseRateHz);
        const auto at = motionPhase.phase;
        const auto carrier = vibration.carrier;
        TEST_ASSERT_TRUE(vibration.gain.atZero());
        const auto count = frames.size();
        for (unsigned j=0;j<8;++j) {
            TEST_ASSERT_TRUE(renewDrawnPattern(revision));
            tick(4000);
        }
        TEST_ASSERT_EQUAL_UINT(count, frames.size());
        TEST_ASSERT_EQUAL_DOUBLE(at, motionPhase.phase);
        TEST_ASSERT_EQUAL_DOUBLE(carrier, vibration.carrier);
        TEST_ASSERT_FALSE(stoppedPatternWork(work));
        motor.speed = 10000;
        tick(serial ? 22 : 3);
        TEST_ASSERT_EQUAL_STRING("running", drawnPatternStatus().speed.state);
        TEST_ASSERT_TRUE(drawnPatternActive());
        TEST_ASSERT_EQUAL_INT(previousEntries+1, entrySubmissions);
        TEST_ASSERT_DOUBLE_WITHIN(.002, at, motionPhase.phase);
        cancelDrawnPattern();
        TEST_ASSERT_FALSE(drawnPatternActive());
        const auto last = frames.size();
        tick(60);
        TEST_ASSERT_EQUAL_UINT(last, frames.size());
    }
}

void test_operator_pause_preserves_remaining_authored_hold() {
    drawn_pattern::Modifiers marks;
    marks.entries[marks.count++] = {0, 0, 30000};
    drawn_pattern::MarkerIndex index;
    TEST_ASSERT_TRUE(index.reset(marks, 0));
    drawn_pattern::MarkedPhase clock;
    const drawn_pattern::PhaseLimits limits{.5, 1, 4};
    for (int i = 0; i < 2500; ++i) clock.advance(.002, limits, index, .5);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0, clock.phase);
    for (int i = 0; i < 60000; ++i) clock.brakeForUser(.002, limits);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0, clock.phase);
    for (int i = 0; i < 4999; ++i) clock.advance(.002, limits, index, .5);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0, clock.phase);
    for (int i = 0; i < 5; ++i) clock.advance(.002, limits, index, .5);
    TEST_ASSERT_GREATER_THAN_DOUBLE(0, clock.phase);
}

void test_paired_holds_commit_every_cursor_and_stop_at_the_same_phase() {
    const char curve[] = "0003091625364f688398b1c9dae9f6fcfffcf6e9dac9b19883684f3625160903";
    std::vector<int32_t> plain;
    double finalPhase = 0;
    for (bool compact : {false,true}) {
        frames.clear();
        motor.from = -240;
        motor.to = motor.position = 0;
        motor.strength = .05;
        motor.acceleration = 50000;
        motor.speed = 1600;
        compactHolds = compact;
        stopAtFrame = 7350;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted),
                int(startDrawnPattern(curve, sizeof(curve)-1, 12000, revision, true)));
        for (unsigned t = 0; frames.size() < stopAtFrame && t < 10000; ++t) tick();
        TEST_ASSERT_EQUAL_UINT32(stopAtFrame, frames.size());
        const double phase = motionPhase.phase;
        cancelDrawnPattern();
        PatternFeedGap gap;
        PatternWork costs;
        TEST_ASSERT_TRUE(stoppedPatternFeedGap(gap));
        TEST_ASSERT_TRUE(stoppedPatternWork(costs));
        TEST_ASSERT_EQUAL_UINT32(stopAtFrame, gap.frame);
        TEST_ASSERT_EQUAL_UINT32(stopAtFrame, costs.frames);
        if (compact) {
            TEST_ASSERT_TRUE(frames == plain);
            TEST_ASSERT_EQUAL_DOUBLE(finalPhase,phase);
            TEST_ASSERT_GREATER_THAN_UINT32(1500,gap.combinedHoldFrames);
            TEST_ASSERT_LESS_THAN_UINT32(stopAtFrame-1000,costs.submissions);
        } else {
            plain = frames;
            finalPhase = phase;
            TEST_ASSERT_EQUAL_UINT32(0,gap.combinedHoldFrames);
        }
        tick(10);
        TEST_ASSERT_EQUAL_UINT32(stopAtFrame,frames.size());
    }
}

void test_feed_gap_retains_driver_retry_after_a_single_accepted_edge() {
    using drawn_pattern::FrameTiming;
    feedGap = {};
    recordPulseSubmit({io::Frame::Accepted, nullptr, 0, FrameTiming::Running, 0, 6000, 2}, 7295, 10000);
    recordPulseSubmit({io::Frame::Accepted, nullptr, 0, FrameTiming::Running, 0, 0}, 7296, 14000);
    recordPulseSubmit({io::Frame::Retry, "pulse_append", 4}, 7297, 16450);
    TEST_ASSERT_EQUAL_UINT32(7296, feedGap.frame);
    TEST_ASSERT_EQUAL_UINT32(6000, feedGap.previousQueuedUs);
    TEST_ASSERT_EQUAL_UINT32(4000, feedGap.previousAppendIntervalUs);
    TEST_ASSERT_EQUAL_UINT32(1, feedGap.otherRetries);
    TEST_ASSERT_EQUAL_UINT32(2450, feedGap.lastOtherOffsetUs);
    TEST_ASSERT_EQUAL_INT8(4, feedGap.lastOtherDriverCode);
    TEST_ASSERT_EQUAL_UINT32(1, feedGap.combinedHoldFrames);
    recordPulseSubmit({io::Frame::Accepted, nullptr, 4, FrameTiming::Running, 0, 2000}, 7297, 17000);
    TEST_ASSERT_EQUAL_UINT32(1, feedGap.otherRetries);
    TEST_ASSERT_EQUAL_INT8(4, feedGap.lastOtherDriverCode);
    TEST_ASSERT_EQUAL_UINT32(0, feedGap.lastOtherOffsetUs);
}

void test_stopped_service_cost_retains_failing_turn_and_longest_interval() {
    motor.speed = 200;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    tick(8);
    feedback = {io::Frame::Rejected, "pulse_underrun", 0, drawn_pattern::FrameTiming::Running, 3900};
    const auto frame = frames.size();
    tick();
    PatternWork retained;
    TEST_ASSERT_TRUE(stoppedPatternWork(retained));
    TEST_ASSERT_EQUAL_UINT32(frame, retained.lastService.frame);
    TEST_ASSERT_EQUAL_UINT32(clockMs, retained.lastService.atMs);
    TEST_ASSERT_EQUAL_UINT32(3900, retained.lastService.commandGateUs);
    TEST_ASSERT_TRUE(retained.longestService.intervalUs() >= retained.lastService.intervalUs());
    tick(2);
    PatternWork later;
    TEST_ASSERT_TRUE(stoppedPatternWork(later));
    TEST_ASSERT_EQUAL_UINT32(retained.lastService.atMs, later.lastService.atMs);
}

void test_pause_drain_deadline_and_resume_position_fail_closed() {
    motor.speed = 4000;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    tick(100);
    motor.speed = 0;
    parkState = io::Park::Draining;
    for (unsigned i=0; i<2000 && parkPolls==0; ++i) tick();
    TEST_ASSERT_GREATER_THAN_UINT(0, parkPolls);
    tick(25);
    TEST_ASSERT_EQUAL_STRING("park_position",drawnPatternStatus().lastStop.reason);
    motor.speed = 4000;
    parkState = io::Park::Parked;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    tick(100);
    motor.speed=0;
    tick(1000);
    TEST_ASSERT_EQUAL_STRING("paused",drawnPatternStatus().speed.state);
    motor.acceleration=0;
    tick(200);
    TEST_ASSERT_TRUE(drawnPatternActive());
    motor.acceleration=8000;
    motor.speed=2000;
    parkState=io::Park::Failed;
    tick();
    TEST_ASSERT_EQUAL_STRING("park_position",drawnPatternStatus().lastStop.reason);
}


static void checkWindowEditsAtDriverAdmission(bool viaBle) {
    const auto waitFor = [](auto ready) {
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!ready() && std::chrono::steady_clock::now() < until) std::this_thread::yield();
        return ready();
    };
    for (bool serial : {false, true}) {
        for (auto command : {BlockedCommand::Entry, BlockedCommand::Frame}) {
            motor.serial = serial;
            motor.rail = 2000;
            motor.speed = 1000;
            motor.from = -2000;
            motor.to = -1000;
            settings.stroke = 50;
            settings.depth = 100;
            TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
            if (command == BlockedCommand::Frame) tick();
            blockedCommand = command;
            atMotorGate = releaseMotorGate = false;
            std::thread feeder([] { for (int i = 0; i < 40 && !atMotorGate.load(); ++i) tick(); });
            if (!waitFor([] { return atMotorGate.load(); })) {
                releaseMotorGate = true;
                feeder.join();
                TEST_FAIL_MESSAGE("Expected a real driver admission");
            }
            std::thread control([viaBle] {
                if (viaBle) {
                    motion_link::Owner link;
                    link.onMotionCommand(7);
                    link.takeCommand(7, "set:depth:20", [] { brakeDrawnPattern("window_changed"); });
                }
                DrawnWindowEdit edit;
                edit.set(50, 20);
            });
            const bool editPending = waitFor([] { return streaming::pendingControl.load() != 0; });
            releaseMotorGate = true;
            feeder.join();
            control.join();
            blockedCommand = BlockedCommand::None;
            TEST_ASSERT_TRUE(editPending);
            TEST_ASSERT_EQUAL_FLOAT(100, depthAtMotorWrite);
            TEST_ASSERT_EQUAL_FLOAT(20, settings.depth);
            // The loop brakes on the window it was planned for, then ends.
            const auto edited = frames.size();
            for (unsigned elapsed = 0; elapsed < 6000 && drawnPatternActive(); ++elapsed) tick();
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_STRING("window_changed", drawnPatternStatus().lastStop.reason);
            for (size_t i = edited; i < frames.size(); ++i)
                TEST_ASSERT_TRUE(frames[i] >= -2000 && frames[i] <= -1000);
            const auto count = frames.size();
            tick(50);
            TEST_ASSERT_EQUAL_UINT(count, frames.size());
        }
    }
}

void test_window_edit_serializes_with_finite_and_timed_driver_admission() {
    checkWindowEditsAtDriverAdmission(false);
    checkWindowEditsAtDriverAdmission(true);
}

void test_window_edits_at_zero_wait_for_deliberate_motion_and_preserve_equal_step_bounds() {
    motor.rail = 100;
    settings.stroke = 100;
    settings.depth = 100;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
    { DrawnWindowEdit edit; edit.set(25, 10); }
    motor.from = -10;
    motor.to = -8;
    tick(20);
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT(0, entrySubmissions);
    motor.speed = 1000;
    tick(10);
    { DrawnWindowEdit edit; edit.set(26, 10); }
    TEST_ASSERT_TRUE(drawnPatternActive());
    { DrawnWindowEdit edit; edit.set(0, 10); }
    for (unsigned elapsed = 0; elapsed < 3000 && drawnPatternActive(); ++elapsed) tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("limits_zero", drawnPatternStatus().lastStop.reason);
    { DrawnWindowEdit edit; edit.set(25, 10); }
    tick(20);
    TEST_ASSERT_FALSE(drawnPatternActive());
}

void test_zero_window_rejects_direct_and_stored_play_without_arming() {
    using drawn_pattern::SampleFormat;
    for (bool serial : {false, true}) {
        motor.serial = serial;
        motor.rail = 3276;
        for (const auto &[depth, stroke] : {std::pair{80, 0}, {0, 100}, {1, 1}}) {
            const auto span = streaming_logic::calculateMaxStroke(stroke, depth, motor.rail);
            const auto near = streaming_logic::calculateDepthOffset(motor.rail, span, depth);
            TEST_ASSERT_EQUAL_INT(0, span);
            motor.from = motor.to = -near;
            for (auto speed : {0, 5000}) {
                motor.speed = speed;
                // Wired recall and BLE stored-slot Play preflight before reading flash.
                TEST_ASSERT_EQUAL_INT(int(PatternStart::NoTravel), int(drawnPatternStartStatus(revision)));
                TEST_ASSERT_EQUAL_INT(int(PatternStart::NoTravel), int(start()));
                auto marks = std::make_unique<drawn_pattern::Modifiers>();
                marks->entries[marks->count++] = {0, 1000, 0};
                TEST_ASSERT_EQUAL_INT(int(PatternStart::NoTravel), int(startOwnedDrawnPattern(
                    samples, 32, 2000, revision, true, SampleFormat::Q8, std::move(marks))));
                TEST_ASSERT_FALSE(drawnPatternActive());
            }
            motor.from = -2620;
            motor.to = -1965;
            tick(300);
            TEST_ASSERT_EQUAL_UINT(0, entrySubmissions);
            TEST_ASSERT_TRUE(frames.empty());
        }
    }
}

void test_changed_positive_waiting_window_requires_new_play_before_first_driver_write() {
    for (bool serial : {false, true}) {
        for (bool wiredEdit : {false, true}) {
            motor.serial = serial;
            motor.rail = 3276;
            motor.from = -3276;
            motor.to = 0;
            settings.stroke = settings.depth = 100;
            settings.speed = 25;
            motor.speed = 5000;
            TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
            if (wiredEdit) {
                DrawnWindowEdit edit;
                edit.set(25, 80);
            }
            // The fallback covers a changed motor snapshot even before the first tick.
            motor.from = -2620;
            motor.to = -1965;
            tick(300);
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_STRING("window_changed", drawnPatternStatus().lastStop.reason);
            TEST_ASSERT_EQUAL_UINT(0, entrySubmissions);
            TEST_ASSERT_TRUE(frames.empty());
        }
    }
}

void test_collapsing_a_valid_waiting_window_disarms_it_at_zero_speed() {
    for (bool serial : {false, true}) {
        motor.serial = serial;
        motor.rail = 3276;
        motor.from = -3276;
        motor.to = 0;
        motor.speed = settings.speed = 0;
        settings.stroke = settings.depth = 100;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
        { DrawnWindowEdit edit; edit.set(0, 100); }
        TEST_ASSERT_FALSE(drawnPatternActive());
        TEST_ASSERT_EQUAL_STRING("limits_zero", drawnPatternStatus().lastStop.reason);
        { DrawnWindowEdit edit; edit.set(100, 100); }
        motor.speed = 5000;
        tick(300);
        TEST_ASSERT_EQUAL_UINT(0, entrySubmissions);
        TEST_ASSERT_TRUE(frames.empty());
    }
}

namespace {
uint32_t livePlanners() {
    return frame_plan::RawFramePlanner::created() - frame_plan::RawFramePlanner::destroyed();
}
void runUntilStopped(unsigned limitMs) {
    for (unsigned i = 0; i < limitMs && drawnPatternActive(); ++i) tick();
}
}

// Whatever ends a Play, its planner ends with it. While Streaming stays open
// later Plays reuse the first Play's planner and ring blocks; an overlapping
// Play takes one more set; leaving Streaming releases what was kept.
void test_planner_lifecycle_ends_every_play_and_reuses_its_blocks() {
    using Planner = frame_plan::RawFramePlanner;
    using frame_plan::FrameQueue;
    TEST_ASSERT_EQUAL_UINT32(0, livePlanners());
    TEST_ASSERT_FALSE(Planner::holdingObject());
    TEST_ASSERT_FALSE(FrameQueue::holdingStorage());
    const auto objects = Planner::objectAllocations();
    const auto rings = FrameQueue::storageAllocations();
    const auto created = Planner::created();
    enum class End { Brake, Cancel, Guard, Lease, ControllerLoss, WaitingStop, WorkerFailure, Marked, LiveEdit, Assist };
    unsigned plays = 0;
    for (unsigned round = 0; round < 3; ++round) {
        for (const auto end : {End::Brake, End::Cancel, End::Guard, End::Lease, End::ControllerLoss,
                               End::WaitingStop, End::WorkerFailure, End::Marked, End::LiveEdit, End::Assist}) {
            clockMs = 0;
            frames.clear();
            crossings.clear();
            simulateReserve = false;
            io::observedPulseRunning = true;
            Planner::pumpInline = Planner::assistAvailable = Planner::workerAvailable = true;
            motor.ready = true;
            motor.speed = 250;
            motor.strength = 0;
            feedback = {io::Frame::Accepted};
            ++plays;
            switch (end) {
            case End::Brake:
                motor.speed = 16000;
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start(true)));
                feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
                tick(3);
                simulateReserve = true;
                reserveThrough = clockMs + 16;
                tick(50);
                requestDrawnPatternStop();
                tick(3);
                TEST_ASSERT_TRUE(drawnPatternActive()); // braking keeps its planner
                TEST_ASSERT_EQUAL_UINT32(1, livePlanners());
                runUntilStopped(6000);
                TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
                break;
            case End::Cancel:
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                tick(25);
                TEST_ASSERT_FALSE(frames.empty());
                cancelDrawnPattern();
                break;
            case End::Guard:
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                tick(10);
                motor.ready = false;
                tick();
                TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
                break;
            case End::Lease:
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                tick(5);
                renewedAt = clockMs - drawn_pattern::leaseMs; // lapses without a scheduling gap
                runUntilStopped(6000);
                TEST_ASSERT_EQUAL_STRING("lease_expired", drawnPatternStatus().lastStop.reason);
                break;
            case End::ControllerLoss:
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                tick(5);
                cancelRemoteDrawnPattern();
                runUntilStopped(6000);
                TEST_ASSERT_EQUAL_STRING("remote_release", drawnPatternStatus().lastStop.reason);
                break;
            case End::WaitingStop:
                motor.speed = 0;
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                tick();
                requestDrawnPatternStop();
                break;
            case End::WorkerFailure:
                Planner::workerAvailable = false;
                TEST_ASSERT_EQUAL_INT(int(PatternStart::WorkerMemory), int(start()));
                break;
            case End::Marked: {
                drawn_pattern::Modifiers marked;
                marked.entries[marked.count++] = {150, 420, 0};
                marked.entries[marked.count++] = {530, 530, 30000};
                motor.strength = .5;
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(
                    samples, 32, 2000, revision, true, drawn_pattern::SampleFormat::Q8, marked)));
                tick(25);
                requestDrawnPatternStop();
                runUntilStopped(6000);
                break;
            }
            case End::LiveEdit:
                motor.speed = 5000;
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
                tick(3);
                for (const double speed : {14000., 0., 9000.}) {
                    motor.speed = speed; // retains a prepared prefix each time
                    tick(5);
                }
                cancelDrawnPattern();
                break;
            case End::Assist: {
                Planner::pumpInline = false;
                motor.speed = 1000;
                TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
                tick(2);
                for (unsigned i = 0; i < Planner::warmupRows; ++i) rawPlanner->prepare([] {});
                feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 6400};
                tick(2);
                auto *planner = rawPlanner;
                TEST_ASSERT_TRUE(planner->requestAssist(0));
                planner->assist([] {
                    cancelDrawnPattern();
                    TEST_ASSERT_EQUAL_UINT32(1, livePlanners()); // the helper's reference
                });
                break;
            }
            }
            TEST_ASSERT_FALSE(drawnPatternActive());
            TEST_ASSERT_EQUAL_UINT32(0, livePlanners());
        }
    }
    TEST_ASSERT_EQUAL_UINT32(created + plays, Planner::created());
    TEST_ASSERT_EQUAL_UINT32(objects + 1, Planner::objectAllocations());
    TEST_ASSERT_EQUAL_UINT32(rings + 1, FrameQueue::storageAllocations());

    // A worker still finishing the stopped Play's calculation: the next Play
    // takes a second set, and only one set is kept afterwards.
    Planner::pumpInline = true;
    simulateReserve = false;
    motor.ready = true;
    motor.speed = 250;
    feedback = {io::Frame::Accepted};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick(5);
    auto *old = rawPlanner;
    old->retainForTest();
    cancelDrawnPattern();
    TEST_ASSERT_EQUAL_UINT32(1, livePlanners());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_EQUAL_UINT32(2, livePlanners());
    TEST_ASSERT_EQUAL_UINT32(objects + 2, Planner::objectAllocations());
    TEST_ASSERT_EQUAL_UINT32(rings + 2, FrameQueue::storageAllocations());
    old->releaseForTest();
    TEST_ASSERT_EQUAL_UINT32(1, livePlanners());
    tick(5);
    cancelDrawnPattern();
    TEST_ASSERT_EQUAL_UINT32(0, livePlanners());
    TEST_ASSERT_TRUE(Planner::holdingObject());
    TEST_ASSERT_TRUE(FrameQueue::holdingStorage());

    // Leaving Streaming returns the kept blocks to the heap.
    setDrawnPatternReady(revision, false);
    TEST_ASSERT_FALSE(Planner::holdingObject());
    TEST_ASSERT_FALSE(FrameQueue::holdingStorage());
    const auto lifetime = drawnPatternPlannerLifetime();
    TEST_ASSERT_EQUAL_UINT32(lifetime.created, lifetime.destroyed);
    setDrawnPatternReady(revision, true);
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_EQUAL_UINT32(objects + 3, Planner::objectAllocations());
    cancelDrawnPattern();
    TEST_ASSERT_EQUAL_UINT32(0, livePlanners());
}

// Without ring storage Play is refused, the half-built planner ends at once
// and a retry reuses its kept object block.
void test_play_without_ring_storage_ends_its_planner_and_a_retry_reuses_it() {
    using Planner = frame_plan::RawFramePlanner;
    TEST_ASSERT_FALSE(frame_plan::FrameQueue::holdingStorage());
    const auto objects = Planner::objectAllocations();
    motor.speed = 250;
    refuseArraySize = 3840;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::QueueMemory), int(start()));
    refuseArraySize = 0;
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_UINT32(0, livePlanners());
    TEST_ASSERT_TRUE(Planner::holdingObject());
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    TEST_ASSERT_EQUAL_UINT32(objects + 1, Planner::objectAllocations());
    tick(25);
    TEST_ASSERT_FALSE(frames.empty());
    cancelDrawnPattern();
    TEST_ASSERT_EQUAL_UINT32(0, livePlanners());
}


// Rows with vibration and pauses search for their first STEP edge outward
// from a linear estimate. Every monotone row must get exactly the edge that
// a bisection of the whole grid finds, at each Speed and effect strength.
void test_marked_rows_find_the_same_edge_as_whole_grid_bisection() {
    using namespace drawn_pattern;
    constexpr unsigned n = 64;
    char hex[4 * n + 1];
    for (unsigned i = 0; i < n; ++i)
        std::snprintf(hex + 4 * i, 5, "%04x", unsigned(std::lround((1 - std::cos(2 * M_PI * i / n)) / 2 * 65535)));
    Waveform curve;
    TEST_ASSERT_TRUE(curve.decode(hex, 4 * n, 2000, SampleFormat::Q16));
    const std::vector<std::vector<Modifier>> markings = {
        {{450, 900, 0}, {980, 980, 600}},
        {{28, 60, 0}, {70, 119, 0}, {125, 156, 0}, {163, 219, 0}, {234, 281, 0}, {296, 296, 1493},
         {330, 380, 0}, {400, 440, 0}, {470, 470, 800}, {520, 600, 0}, {640, 700, 0}, {720, 720, 400},
         {760, 820, 0}, {850, 900, 0}, {930, 930, 300}},
    };
    frame_plan::CrossingAudit audit;
    frame_plan::crossingAuditForTest = &audit;
    const double stepsPerMm = 20, span = 100 * stepsPerMm, full = 1000 * stepsPerMm, accel = 25000 * stepsPerMm;
    for (const auto &marks : markings) {
        for (double fraction : {.15, .5, 1.}) {
            for (double strength : {.3, 1.}) {
                frame_plan::Marking marking;
                TEST_ASSERT_TRUE(marking.authored.reserve(marks.size()));
                for (const auto &m : marks) marking.authored.entries[marking.authored.count++] = m;
                TEST_ASSERT_TRUE(marking.index.reset(marking.authored, curve.authoredStart(), &curve));
                const auto pace = curve.pace(span, full, accel, fraction, 2);
                frame_plan::Inputs in;
                in.limits = {pace.rate, pace.phaseAcceleration, pace.phaseJerk};
                in.dt = .002;
                in.lower = -4000;
                in.upper = in.lower + int32_t(span);
                in.strength = strength;
                in.vibrationEnabled = true;
                in.budget = {span, full * fraction, accel, stepsPerMm,
                             {std::min(pace.rate / fraction, pace.rate + pace.phaseAcceleration * .52),
                              pace.phaseAcceleration, pace.phaseJerk},
                             pace.fullPathJerkLimit, full, pace.rate,
                             curve.maximumSlope(span), curve.maximumCurvature(span), curve.maximumThird(span)};
                marking.brakeBounds.reset(in.limits);
                in.brake = marking.brakeBounds;
                frame_plan::Cursor cursor{};
                frame_plan::Frame row{};
                for (unsigned k = 0; k < 2500; ++k) {
                    frame_plan::calculate(in, cursor, row, curve, &marking.index);
                    cursor = row;
                }
            }
        }
    }
    frame_plan::crossingAuditForTest = nullptr;
    TEST_ASSERT_GREATER_THAN_UINT32(5000, audit.rows);
    TEST_ASSERT_EQUAL_UINT32(0, audit.mismatched);
    // Reversals inside one 2 ms row are rare: turns only.
    TEST_ASSERT_LESS_THAN_UINT32(audit.rows / 20, audit.reversing);
}


// Path bounds of the approach rows: zero speed at both ends, and per-row
// speed and change of speed within the smooth curve's limits.
static void checkApproachRows(const std::vector<int32_t> &rows, int32_t from, int32_t to, double rowsPerSecond) {
    using drawn_pattern::Approach;
    const double distance = std::abs(double(to) - from);
    const auto limits = approachLimits;
    const double dt = 1 / rowsPerSecond;
    const double speed = Approach::slope * distance * limits.rate * dt + 2;
    const double change = distance * (Approach::curvature * limits.rate * limits.rate +
                                      Approach::slope * limits.acceleration) * dt * dt + 3;
    TEST_ASSERT_LESS_OR_EQUAL_INT32(1, std::abs(rows.front() - from));
    int32_t previous = from, previousStep = 0;
    for (const auto row : rows) {
        const int32_t step = row - previous;
        TEST_ASSERT_TRUE(to < from ? step <= 0 : step >= 0);      // monotone
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(speed, std::abs(step));
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(change, std::abs(step - previousStep));
        previous = row;
        previousStep = step;
    }
    TEST_ASSERT_EQUAL_INT32(to, rows.back());
    // Arrival at rest: the last row moves a few steps at most (2 ms or 20 ms).
    TEST_ASSERT_LESS_OR_EQUAL_INT32(rowsPerSecond > 100 ? 1 : 3, std::abs(rows[rows.size() - 1] - rows[rows.size() - 2]));
}

// The move from rest to the drawing's first point is ordinary timed rows on a
// smooth curve, never a finite (trapezoidal) move, on both backends. The
// drawing then starts from rest at its first point.
void test_approach_reaches_the_first_point_smoothly_then_plays() {
    for (bool serial : {false, true}) {
        restAtEntry = false;
        timedPulses = !serial;
        motor.serial = serial;
        motor.position = -100;
        motor.speed = 16000;
        motor.acceleration = 500000;
        frames.clear();
        nextPulseAt = 0;
        entrySubmissions = 0;
        feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
        const int32_t entry = -1000; // `samples` begins at its minimum: the shallow end
        for (unsigned ms = 1; ms <= 20000 && (frames.empty() || frames.back() != entry); ++ms) {
            tick();
            if (ms % 1000 == 0) TEST_ASSERT_TRUE(renewDrawnPattern(revision));
            if (frames.size() && frames.back() != entry) TEST_ASSERT_EQUAL_STRING("positioning", stageName());
        }
        TEST_ASSERT_GREATER_THAN_UINT(20, frames.size());
        checkApproachRows(frames, -100, entry, serial ? 50 : 500);
        TEST_ASSERT_EQUAL_INT(1, entrySubmissions); // backend limits only, never a move
        TEST_ASSERT_EQUAL_INT32(-100, motor.position);
        const auto arrived = frames.size();
        for (unsigned ms = 1; ms <= 3000; ++ms) {
            tick();
            if (ms % 1000 == 0) TEST_ASSERT_TRUE(renewDrawnPattern(revision));
        }
        TEST_ASSERT_EQUAL_STRING("playing", stageName());
        // The drawing starts from rest and reaches its deep end.
        TEST_ASSERT_LESS_OR_EQUAL_INT32(1, std::abs(frames[arrived] - entry));
        TEST_ASSERT_TRUE(*std::min_element(frames.begin() + arrived, frames.end()) < -1900);
        cancelDrawnPattern();
    }
    motor.serial = false;
}

// Speed flipping between 20% and 100% while the shaft approaches its first
// point retimes the approach on its own curve: no row jumps by more than the
// distance full speed covers in two rows, the path stays monotone, and the
// drawing still starts from its first point.
void test_approach_follows_live_speed_flips_without_a_jump() {
    restAtEntry = false;
    timedPulses = true;
    motor.position = -100;
    motor.acceleration = 500000;
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    frames.clear();
    nextPulseAt = 0;
    const int32_t entry = -1000;
    for (unsigned period : {6u, 10u, 24u, 50u}) {
        motor.speed = 4000;
        motor.position = -100;
        frames.clear();
        nextPulseAt = 0;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
        for (unsigned ms = 1; ms <= 20000 && (frames.empty() || frames.back() != entry); ++ms) {
            if (ms % period == 0) motor.speed = motor.speed == 4000 ? 20000 : 4000;
            tick();
            if (ms % 1000 == 0) TEST_ASSERT_TRUE(renewDrawnPattern(revision));
            TEST_ASSERT_TRUE(drawnPatternActive());
        }
        TEST_ASSERT_EQUAL_INT32(entry, frames.back());
        const double fullRow = 20000 * drawn_pattern::pulseFrameMs * .001;
        int32_t previous = -100;
        for (const auto row : frames) {
            TEST_ASSERT_TRUE(row <= previous);                                   // monotone toward the entry
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(2 * fullRow, double(previous - row)); // never past two rows of full speed
            previous = row;
        }
        cancelDrawnPattern();
    }
}

// Each planner lane calculates into one reused row buffer. The assist lane
// can last have calculated a row early in the approach, then a drawing row
// much later. That drawing row must not keep the old approach progress: the
// following row would restart the approach from that point, a jump of
// thousands of steps back toward where the shaft rested.
void test_a_drawing_row_never_inherits_a_previous_rows_approach_progress() {
    restAtEntry = false;
    timedPulses = true;
    motor.position = -100;
    motor.speed = 16000;
    motor.acceleration = 500000;
    frames.clear();
    nextPulseAt = 0;
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick();
    frame_plan::Inputs in;
    in.limits = {goalRate, clockAcceleration, clockJerk};
    in.dt = drawn_pattern::pulseFrameMs * .001;
    in.lower = lower;
    in.upper = upper;
    in.approach = approachLimits;
    in.approachFrom = approachFrom;
    in.approachTo = entry;

    frame_plan::Cursor approaching{};
    approaching.target = approachFrom;
    approaching.targetKnown = true;
    approaching.approach = .39;
    frame_plan::Frame lane;
    frame_plan::calculate(in, approaching, lane, curve, nullptr);
    TEST_ASSERT_TRUE(lane.approach < 1);

    frame_plan::Cursor playing{};
    playing.target = entry;
    playing.targetKnown = true;
    frame_plan::Frame fresh;
    frame_plan::calculate(in, playing, lane, curve, nullptr);
    frame_plan::calculate(in, playing, fresh, curve, nullptr);
    TEST_ASSERT_EQUAL_DOUBLE(playing.approach, lane.approach);
    TEST_ASSERT_EQUAL_INT32(fresh.target, lane.target);
    TEST_ASSERT_EQUAL_INT32(fresh.from, lane.from);
    TEST_ASSERT_EQUAL_UINT16(fresh.crossing, lane.crossing);
    cancelDrawnPattern();
}

// A pause to zero brakes the approach along its own curve and resumes from
// the same point; Stop and a lapsed lease brake it and end; the guard is
// immediate. A loop already resting on its first point has no approach.
void test_approach_pauses_resumes_brakes_and_stays_guarded() {
    restAtEntry = false;
    timedPulses = true;
    motor.acceleration = 500000;
    feedback = {io::Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::Running, 0, 16000};
    unsigned ms = 0;
    const auto begin = [&] {
        frames.clear();
        nextPulseAt = 0;
        motor.position = -100;
        motor.speed = 16000;
        TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    };
    const auto run = [&](auto until) {
        for (unsigned limit = 0; limit < 20000 && !until(); ++limit) {
            tick();
            if (++ms % 1000 == 0) renewDrawnPattern(revision);
        }
    };
    const auto midway = [] { return !frames.empty() && frames.back() <= -400; };

    begin();
    run(midway);
    TEST_ASSERT_EQUAL_STRING("positioning", drawnPatternStatus().stage);
    TEST_ASSERT_NULL(drawnPatternStatus().stopReason);
    motor.speed = 0;
    run([] { return std::string(drawnPatternStatus().speed.state) == "paused"; });
    TEST_ASSERT_EQUAL_STRING("paused", drawnPatternStatus().speed.state);
    TEST_ASSERT_EQUAL_STRING("paused", drawnPatternStatus().stage);
    TEST_ASSERT_EQUAL_STRING("positioning", stageName());
    const int32_t held = frames.back();
    TEST_ASSERT_TRUE(held < -400 && held > -1000);
    motor.speed = 16000;
    run([] { return !frames.empty() && frames.back() == -1000; });
    checkApproachRows(frames, -100, -1000, 500);
    cancelDrawnPattern();

    begin();
    run(midway);
    requestDrawnPatternStop();
    TEST_ASSERT_TRUE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("braking", drawnPatternStatus().stage);
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().stopReason);
    run([] { return !drawnPatternActive(); });
    TEST_ASSERT_NULL(drawnPatternStatus().stage);
    TEST_ASSERT_NULL(drawnPatternStatus().stopReason);
    TEST_ASSERT_EQUAL_STRING("stop", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_STRING("positioning", drawnPatternStatus().lastStop.stage);
    TEST_ASSERT_TRUE(frames.back() > -1000 && frames.back() < -400);
    TEST_ASSERT_EQUAL_INT32(frames[frames.size() - 2], frames.back()); // came to rest
    for (size_t i = 1; i < frames.size(); ++i) TEST_ASSERT_LESS_OR_EQUAL_INT32(frames[i - 1], frames[i]); // monotone

    begin();
    run(midway);
    renewedAt = clockMs - drawn_pattern::leaseMs; // lapses with no scheduling gap
    run([] { return !drawnPatternActive(); });
    TEST_ASSERT_EQUAL_STRING("lease_expired", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_TRUE(frames.back() > -1000);

    begin();
    run(midway);
    motor.ready = false;
    tick();
    TEST_ASSERT_FALSE(drawnPatternActive());
    TEST_ASSERT_EQUAL_STRING("guard", drawnPatternStatus().lastStop.reason);
    TEST_ASSERT_EQUAL_STRING("positioning", drawnPatternStatus().lastStop.stage);
    motor.ready = true;

    // Already on the first point: the drawing starts at once.
    restAtEntry = true;
    frames.clear();
    nextPulseAt = 0;
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(start()));
    tick();
    TEST_ASSERT_EQUAL_STRING("playing", stageName());
    TEST_ASSERT_EQUAL_STRING("playing", drawnPatternStatus().stage);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_approach_reaches_the_first_point_smoothly_then_plays);
    RUN_TEST(test_approach_pauses_resumes_brakes_and_stays_guarded);
    RUN_TEST(test_approach_follows_live_speed_flips_without_a_jump);
    RUN_TEST(test_a_drawing_row_never_inherits_a_previous_rows_approach_progress);
    RUN_TEST(test_marked_rows_find_the_same_edge_as_whole_grid_bisection);
    RUN_TEST(test_planner_lifecycle_ends_every_play_and_reuses_its_blocks);
    RUN_TEST(test_play_without_ring_storage_ends_its_planner_and_a_retry_reuses_it);
    RUN_TEST(test_window_edit_serializes_with_finite_and_timed_driver_admission);
    RUN_TEST(test_window_edits_at_zero_wait_for_deliberate_motion_and_preserve_equal_step_bounds);
    RUN_TEST(test_zero_window_rejects_direct_and_stored_play_without_arming);
    RUN_TEST(test_changed_positive_waiting_window_requires_new_play_before_first_driver_write);
    RUN_TEST(test_collapsing_a_valid_waiting_window_disarms_it_at_zero_speed);
    RUN_TEST(test_worker_allocation_failure_leaves_motor_and_serial_available);
    RUN_TEST(test_retired_planner_keeps_its_own_source_and_cannot_publish_after_stop);
    RUN_TEST(test_worker_retargets_from_last_accepted_frame_with_continuous_slider_changes);
    RUN_TEST(test_inflight_row_cannot_cross_a_pause_handoff_or_owner_change);
    RUN_TEST(test_zero_speed_finishes_ready_prefix_and_brakes_from_its_exact_cursor);
    RUN_TEST(test_speed_edits_keep_the_peripheral_fed_through_a_40ms_stall_of_both_planners);
    RUN_TEST(test_user_stop_brakes_along_the_pause_path_and_revocation_stays_immediate);
    RUN_TEST(test_controller_loss_resets_the_remote_speed);
    RUN_TEST(test_live_clock_survives_observed_22ms_without_background_rows_and_stops_on_real_exhaustion);
    RUN_TEST(test_two_planners_publish_one_ordinal_and_an_explicit_stop_during_assist_retains_nothing);
    RUN_TEST(test_live_positive_retarget_recharges_low_peripheral_and_stamps_only_latest_boundary);
    RUN_TEST(test_steady_raw_recharges_with_ready_frames_without_a_live_edit);
    RUN_TEST(test_saved_marked_speed_change_refills_through_the_first_fading_gain_command);
    RUN_TEST(test_real_slow_to_fast_boundary_commits_its_actual_frame_clock_during_refill);
    RUN_TEST(test_steady_recharge_rechecks_guard_before_its_next_prepared_row);
    RUN_TEST(test_guard_is_rechecked_before_extra_handoff_recharge_row);
    RUN_TEST(test_owner_lease_expiring_at_a_ready_pulse_boundary_brakes_and_never_restarts);
    RUN_TEST(test_zero_replaces_a_pending_positive_goal_at_its_boundary_and_stop_stays_immediate);
    RUN_TEST(test_rejected_next_row_does_not_hide_a_started_prefill);
    RUN_TEST(test_raw_low_water_reenters_with_unlocked_owner_and_bounded_cpu_turns);
    RUN_TEST(test_operator_pause_preserves_remaining_authored_hold);
    RUN_TEST(test_paired_holds_commit_every_cursor_and_stop_at_the_same_phase);
    RUN_TEST(test_feed_gap_retains_driver_retry_after_a_single_accepted_edge);
    RUN_TEST(test_stopped_service_cost_retains_failing_turn_and_longest_interval);
    RUN_TEST(test_pause_drain_deadline_and_resume_position_fail_closed);
    RUN_TEST(test_indefinite_zero_parks_and_resumes_same_phase_on_both_backends);
    RUN_TEST(test_raw_queue_acquisition_restamps_delayed_stationary_entry);
    RUN_TEST(test_stationary_lead_starts_a_fresh_clock_for_a_speed_edit_and_new_owner);
    RUN_TEST(test_retry_reuses_frame_but_replans_for_live_inputs_and_safety);
    RUN_TEST(test_refill_turn_is_bounded_and_retains_work_only_after_stop);
    RUN_TEST(test_remote_long_hold_keeps_lease_stop_and_guard_live_on_both_backends);
    RUN_TEST(test_effects_closer_than_the_minimum_gap_are_refused_before_playback);
    RUN_TEST(test_paged_markers_survive_controller_copy_and_give_exact_pause);
    RUN_TEST(test_modifier_zero_reproduces_each_original_target_and_strength_writes_obey_ownership);
    RUN_TEST(test_sensation_preserves_plain_commands_including_live_edits_and_speed_zero);
    RUN_TEST(test_whole_sine_range_has_an_effect_at_low_speed_without_retiming_the_base);
    RUN_TEST(test_marked_plateau_streams_six_hz_through_both_backends_and_hard_stop);
    RUN_TEST(test_rate_stamp_history_uses_accepted_frames_and_preserves_real_prefill_time);
    RUN_TEST(test_only_leased_current_owner_changes_live_speed_and_zero_retains_ownership);
    RUN_TEST(test_full_stroke_high_speed_and_live_changes_preserve_phase_and_limits);
    RUN_TEST(test_verified_prime_tail_freezes_phase_and_preserves_raw_starvation_deadline);
    RUN_TEST(test_prime_tail_still_obeys_stop_zero_guard_lease_owner_and_service_loss);
    RUN_TEST(test_asymmetric_extension_loop_enters_at_shallow_end_and_reaches_deep_end);
    RUN_TEST(test_first_stop_diagnostic_survives_idle_stops_and_clears_only_at_accepted_start);
    RUN_TEST(test_zero_speed_arms_but_expiry_never_restarts);
    RUN_TEST(test_remote_renewal_zero_pause_and_no_restart_after_stop);
    RUN_TEST(test_local_recall_survives_unrelated_remote_lease_but_obeys_user_controls);
    RUN_TEST(test_guard_rejection_and_stale_task_do_not_touch_a_new_owner);
    RUN_TEST(test_no_phase_catchup_after_backpressure_or_a_scheduling_gap);
    RUN_TEST(test_stored_lookup_preflight_rejects_active_legacy_or_drawn_motion);
    return UNITY_END();
}
