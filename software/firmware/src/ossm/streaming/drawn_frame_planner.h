#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include "drawn_frame_queue.h"
#include "drawn_pattern.h"
#include "drawn_waveform.h"

#ifdef ARDUINO
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

namespace streaming {
uint32_t patternServiceMicros();

namespace frame_plan {

struct Marking {
    drawn_pattern::Modifiers authored;
    drawn_pattern::MarkerIndex index;
    drawn_pattern::PauseBrakeBounds brakeBounds;
};

struct Inputs {
    drawn_pattern::PhaseLimits limits{};
    drawn_pattern::PauseBrakeBounds brake;
    drawn_pattern::VibrationBudget budget;
    double strength = 0, dt = 0;
    int32_t lower = 0, upper = 0;
    bool zero = false, serial = false, vibrationEnabled = false;
    // The smooth approach from the resting position to the first point.
    drawn_pattern::PhaseLimits approach{};
    int32_t approachFrom = 0, approachTo = 0;
};

// One row of the approach. Progress is monotone, so the first STEP edge is
// found exactly by the same outward search as a marked row.
inline void approachRow(const Inputs &in, const Cursor &begin, Frame &frame) {
    using drawn_pattern::Approach;
    const double span = double(in.approachTo) - in.approachFrom;
    const auto at = [&](double progress) {
        return in.approachFrom + static_cast<int32_t>(std::lround(span * Approach::position(progress)));
    };
    static_cast<Cursor &>(frame) = begin;
    auto &clock = frame.phase.clock;
    clock.setGoal(in.zero ? 0 : in.approach.rate, in.approach.acceleration, in.approach.jerk);
    const auto ramp = clock;
    const double progress = begin.approach + clock.advance(in.dt);
    frame.target = at(progress);
    if (progress >= 1) {
        // Arrived with zero speed, acceleration and jerk. The drawing starts
        // from rest on the next row.
        frame.approach = 2;
        clock = {};
    } else {
        frame.approach = progress;
    }
    frame.targetKnown = true;
    frame.from = begin.targetKnown ? begin.target : at(begin.approach);
    frame.crossing = 32768;
    if (!in.serial && frame.from != frame.target) {
        const double opening = span * Approach::position(begin.approach);
        const double end = span * Approach::position(std::min(progress, 1.));
        const double threshold = double(frame.from) - in.approachFrom + (frame.target > frame.from ? .5 : -.5);
        const double estimate = (threshold - opening) / (end - opening);
        const unsigned guess = std::isfinite(estimate) && estimate > 0
            ? static_cast<unsigned>(std::min(1., estimate) * drawn_pattern::crossingGrid)
            : 0;
        frame.crossing = drawn_pattern::encodeStepCrossing(drawn_pattern::gallopingStepCrossing(
            guess, [&](unsigned grid) {
                return at(begin.approach + ramp.distanceAt(in.dt * (double(grid) / drawn_pattern::crossingGrid))) ==
                       frame.from;
            }));
    }
}

#ifndef ARDUINO
// Host tests compare every marked row's edge with a whole-grid bisection.
struct CrossingAudit {
    unsigned rows = 0, reversing = 0, mismatched = 0;
};
inline CrossingAudit *crossingAuditForTest = nullptr;
#endif

// One lane's previous row ends where its next row begins. Its unrounded
// extension only seeds the next edge estimate: a stale value can cost a few
// extra probes, never a different edge.
struct RowCarry {
    double phase = -1, carrier = -1, extension = 0;
    int32_t target = 0;
};

inline void calculate(const Inputs &in, const Cursor &begin, Frame &frame,
                      const drawn_pattern::Waveform &curve, const drawn_pattern::MarkerIndex *markers,
                      RowCarry *carry = nullptr) {
    static const drawn_pattern::MarkerIndex empty;
    const auto &index = markers ? *markers : empty;
    const uint32_t start = patternServiceMicros();
    if (begin.approach < 1) {
        approachRow(in, begin, frame);
        frame.valid = true;
        frame.offered = false;
        frame.planUs = patternServiceMicros() - start;
        return;
    }
    const auto &phase = begin.phase;
    const auto &vibration = begin.vibration;
    const bool withinEnvelope = phase.clock.secondsToGoal() == 0 &&
                                phase.clock.rate() <= in.limits.rate + 1e-12;
    const double amplitude = in.vibrationEnabled && phase.clock.rate() <= in.budget.cruiseRate + 1e-12 &&
                             (withinEnvelope || !vibration.gain.atZero())
                                 ? in.strength : 0;
    drawn_pattern::FrameBrake brake;
    if (index.holds) brake.bounds = &in.brake;
    const auto advance = [&](auto &p, auto &v, double seconds) {
        if (in.zero) p.brakeForUser(seconds, in.limits);
        else p.advance(seconds, in.limits, index, in.strength, &brake);
        if (index.hasVibration) v.advance(seconds, amplitude);
    };
    // Every trial of one row reuses its marker and carrier-window lookup.
    drawn_pattern::CarrierLookup lookup;
    // Unrounded extension below `upper`, in steps.
    const auto extension = [&](const auto &p, const auto &v) {
        const double y = curve.position(p.phase);
        return (in.upper - in.lower) * y + v.offset(y, p.phase, index, in.budget, &lookup);
    };
    const auto target = [&](const auto &p, const auto &v) {
        if (v.gain.atZero()) return curve.nativeTarget(p.phase, in.lower, in.upper);
        return in.upper - static_cast<int32_t>(std::lround(extension(p, v)));
    };

    // A row is a function of its inputs and the cursor it starts from. Each
    // lane reuses one row buffer, so start from the whole cursor: a field
    // left by that lane's previous row (an approach progress, say) must not
    // reach the ring.
    static_cast<Cursor &>(frame) = begin;
    advance(frame.phase, frame.vibration, in.dt);
    // A marked row keeps its unrounded end for the edge estimate. Without a
    // carrier it is exactly the plain target's span * position.
    const double end = markers ? extension(frame.phase, frame.vibration) : 0;
    frame.target = markers ? in.upper - static_cast<int32_t>(std::lround(end)) : target(frame.phase, frame.vibration);
    frame.targetKnown = true;
    frame.from = begin.targetKnown ? begin.target : target(phase, vibration);
    frame.crossing = 32768;
    if (!in.serial && frame.from != frame.target) {
        if (!markers) {
            auto clock = phase.clock;
            clock.setGoal(in.limits.rate, in.limits.acceleration, in.limits.jerk);
            frame.crossing = curve.firstPlainStepCrossing(frame.from, frame.target, phase.phase,
                                                          clock, in.dt, in.lower, in.upper);
        } else {
            // Search the original grid outward from a linear estimate of
            // the half-step crossing between this row's two ends. A monotone
            // row gets the same edge as bisection in two or three trials
            // instead of eleven. A row that reverses inside its 2 ms can
            // resolve to a different flip of the same predicate.
            const double opening = carry && carry->phase == phase.phase && carry->carrier == vibration.carrier &&
                                           carry->target == frame.from
                                       ? carry->extension
                                       : extension(phase, vibration);
            const double threshold = double(in.upper) - frame.from + (frame.target < frame.from ? .5 : -.5);
            const double estimate = (threshold - opening) / (end - opening);
            const unsigned guess = std::isfinite(estimate) && estimate > 0
                ? static_cast<unsigned>(std::min(1., estimate) * drawn_pattern::crossingGrid)
                : 0;
            const auto beforeEdge = [&](unsigned grid) {
                auto p = phase;
                auto v = vibration;
                advance(p, v, in.dt * (double(grid) / drawn_pattern::crossingGrid));
                return target(p, v) == frame.from;
            };
            frame.crossing = drawn_pattern::encodeStepCrossing(
                drawn_pattern::gallopingStepCrossing(guess, beforeEdge));
#ifndef ARDUINO
            if (crossingAuditForTest) {
                auto &audit = *crossingAuditForTest;
                ++audit.rows;
                bool monotone = true, after = false;
                for (unsigned grid = 0; grid <= drawn_pattern::crossingGrid; ++grid) {
                    if (!beforeEdge(grid)) after = true;
                    else if (after) monotone = false;
                }
                const auto bisected = drawn_pattern::encodeStepCrossing(
                    drawn_pattern::bisectStepCrossing(0, drawn_pattern::crossingGrid, beforeEdge));
                if (!monotone) ++audit.reversing;
                else if (bisected != frame.crossing) ++audit.mismatched;
            }
#endif
        }
    }
    if (carry && markers) *carry = {frame.phase.phase, frame.vibration.carrier, end, frame.target};
    frame.valid = true;
    frame.offered = false;
    frame.planUs = patternServiceMicros() - start;
}

// The feeder may run on the opposite core immediately after the planner
// starts publishing. Keep these bounded copies preemption-safe on ESP32;
// no driver, allocation, notification or curve evaluation holds this lock.
#ifdef ARDUINO
class RingMutex {
public:
    void lock() { portENTER_CRITICAL(&mux_); }
    void unlock() { portEXIT_CRITICAL(&mux_); }
private:
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
#else
using RingMutex = std::mutex;
#endif

class RawFramePlanner;
#ifdef ARDUINO
// One planning task serves each Play in turn. Between Plays it parks with no
// planner; it exits only after Streaming closes (retire).
struct PlannerWorkerSlot {
    RingMutex mux;
    TaskHandle_t task = nullptr;
    RawFramePlanner *next = nullptr; // carries the worker's reference
    bool retire = false;
};
#endif

// The planner can only publish RAM. The feeder retains exclusive ownership
// of the motor and of accepted cursor state. A generation change discards
// completed rows AND any calculation currently outside the short ring lock.
class RawFramePlanner {
public:
    static constexpr unsigned capacity = FrameQueue::capacity;
    static constexpr unsigned warmupRows = 12;
    // Every live Speed edit, including a pause to zero and a resume while
    // braking, finishes at most this already-planned prefix (32 ms). No row
    // of the new law, braking included, is ever needed sooner. A second edit
    // cannot extend the boundary while rows of the applied law remain.
    static constexpr unsigned retargetPrefix = FrameQueue::maxRetained;
    static constexpr unsigned reserveForAssist = 16;
    static constexpr unsigned stackBytes = 4096;
    const std::unique_ptr<Marking> marking;
    // The motor consumer alone tracks the applied law across a positive
    // edit. No static allocation or worker access is needed while idle.
    PatternSpeedStatus previousSpeed;
    drawn_pattern::VibrationBudget previousBudget;
    double previousStrength = 0;
    struct Counters {
        uint32_t produced = 0, discarded = 0, emptyTurns = 0, peakDepth = 0;
        uint32_t pauseComputed = 0, pauseAdopted = 0, pauseChanges = 0, pauseMaxUs = 0;
        uint32_t stackFree = 0, assistAttempts = 0, assistPublished = 0, assistMaxUs = 0;
    };

    RawFramePlanner(const drawn_pattern::Waveform &source, std::unique_ptr<Marking> markers)
        : marking(std::move(markers)), workerLane_(source), assistLane_(source) { ++created_; }
    ~RawFramePlanner() { ++destroyed_; }

    // While Streaming is open, a stopped planner's object block and ring
    // storage are kept for the next Play, and the worker task parks instead
    // of exiting. Each Play then reuses the same internal RAM blocks rather
    // than allocating ~11 KB in four blocks from a heap that radio and TLS
    // work fragment between Plays. Leaving Streaming releases all of them.
    static void *operator new(std::size_t, const std::nothrow_t &) noexcept { return objectCache_.take(); }
    static void operator delete(void *block) noexcept { objectCache_.give(block); }
    static void operator delete(void *block, const std::nothrow_t &) noexcept { objectCache_.give(block); }
    static void keepBetweenPlays(bool enabled) {
        objectCache_.keep(enabled);
        FrameQueue::keepStorage(enabled);
#ifdef ARDUINO
        // A parked worker notices within one park interval and exits.
        if (!enabled) {
            std::lock_guard<RingMutex> guard(shared_.mux);
            shared_.retire = true;
        }
#endif
    }
    // Lifetime counts since boot for the USB `patternheap` diagnostic.
    static uint32_t created() { return created_.load(); }
    static uint32_t destroyed() { return destroyed_.load(); }
    static uint32_t workersStarted() { return workersStarted_.load(); }
    static uint32_t workersExited() { return workersExited_.load(); }
    static uint32_t objectAllocations() { return objectCache_.allocations(); }
    static bool holdingObject() { return objectCache_.holding(); }

    bool hasQueueStorage() const { return rows_.hasStorage(); }

    // A Play is refused only if the worker's stack cannot be had within about
    // three seconds (a TLS handshake's length). Internal RAM is briefly short while a background TLS round or
    // the previous pattern's worker is still being released.
    static constexpr unsigned startAttempts = 60, startRetryMs = 50;
    // A parked worker wakes this often to notice that Streaming has closed.
    static constexpr unsigned parkMs = 250;

    bool start() {
        if (!hasQueueStorage()) return false;
#ifdef ARDUINO
        ++references_; // the worker's reference, handed over below
        worker_ = acquireWorker();
        if (!worker_) {
            --references_;
            return false;
        }
        RawFramePlanner *displaced;
        {
            std::lock_guard<RingMutex> guard(shared_.mux);
            displaced = shared_.next;
            shared_.next = this;
        }
        // A planner stopped before the worker reached it never runs.
        if (displaced) displaced->release();
        xTaskNotifyGive(worker_);
#else
        if (!workerAvailable) return false;
#endif
        return true;
    }

    // Called exactly once by the feeder, including after task creation fails.
    void close(Counters &out) {
        {
            std::lock_guard<RingMutex> guard(mux_);
            closed_ = true;
            out = counters_;
        }
        release();
    }

    // All configuration/consume calls are serialized by the controller.
    bool configured() const { return configured_; }
    void configure(const Inputs &in, const Cursor &accepted) {
        {
            std::lock_guard<RingMutex> guard(mux_);
            inputs_ = in;
            if (!retained_) {
                rows_.clear(accepted);
                tail_ = accepted;
            }
            configured_ = true;
        }
        wake();
    }

    void invalidate(bool warmup = false) {
        std::lock_guard<RingMutex> guard(mux_);
        ++generation_;
        counters_.discarded += rows_.size();
        rows_.clear(tail_);
        configured_ = false;
        retained_ = 0;
        positivePending_ = false;
        if (warmup) warmed_ = false;
    }

    // Keep the first rows of the applied law. Their final cursor is the sole
    // origin for the new generation, whether that law is a new positive
    // Speed, braking to zero or a resume from braking. Old work outside this
    // prefix, including any calculation on either CPU, cannot publish. The
    // hardware keeps receiving these ready rows while the new law is planned,
    // so a Speed edit never waits for a row calculated on demand.
    void retarget(drawn_pattern::VibrationClock &boundaryVibration, bool toZero = false) {
        unsigned limit, before;
        {
            std::lock_guard<RingMutex> guard(mux_);
            ++generation_;
            configured_ = false;
            before = rows_.size();
            // Once every applied row is consumed the pending law is at the
            // front. A further edit then retains a full prefix of that law.
            limit = positivePending_ && retained_ ? retained_ : retargetPrefix;
        }
        // Neither producer can push into an unconfigured new generation and
        // only this serialized consumer pops. Decode the retained prefix
        // with interrupts enabled, then publish the cut under the ring lock.
        Cursor tail;
        const auto kept = rows_.prefix(limit, tail);
        {
            std::lock_guard<RingMutex> guard(mux_);
            rows_.keep(kept);
            tail_ = tail;
            retained_ = kept.rows;
            counters_.discarded += before - kept.rows;
            if (toZero) {
                ++counters_.pauseChanges;
                counters_.pauseAdopted += kept.rows;
            }
            positivePending_ = true;
        }
        if (kept.rows) boundaryVibration = tail.vibration;
    }

    // Only the serialized motor consumer reads or changes these two fields.
    bool retainedFront() const { return retained_ != 0; }
    // A Speed handoff (positive, zero or resume) is waiting behind the
    // retained rows of the applied law.
    bool positivePending() const { return positivePending_; }

    enum class Action { Produced, Wait, Exit };

    template<class AfterSnapshot>
    Action prepare(AfterSnapshot afterSnapshot) {
        return prepareRow(workerLane_, capacity - 1, false, afterSnapshot);
    }

    // Called with playback ownership still held. A helper holds a lifetime
    // reference, not a motor lease. No helper can submit to the peripheral.
    bool requestAssist(unsigned maximumReady) {
        std::lock_guard<RingMutex> guard(mux_);
#ifndef ARDUINO
        if (!assistAvailable) return false;
#endif
        if (!configured_ || !warmed_ || closed_ || assisting_ || rows_.size() > maximumReady) return false;
        assisting_ = true;
        assistAtDepth_ = maximumReady;
        ++references_;
        return true;
    }

    // The feeder invokes this outside the controller mailbox. An explicit
    // Stop can close this session, even during a marked crossing solve.
    template<class AfterSnapshot>
    void assist(AfterSnapshot afterSnapshot) {
        prepareRow(assistLane_, assistAtDepth_, true, afterSnapshot);
        {
            std::lock_guard<RingMutex> guard(mux_);
            assisting_ = false;
        }
        release();
    }

    // Only this consumer can release a row. The producer never writes into
    // the front slot, even while the motor is retrying its previous submit.
    Frame *front() {
#ifndef ARDUINO
        if (pumpInline) {
            while (prepare([] {}) == Action::Produced) {}
        }
#endif
        std::lock_guard<RingMutex> guard(mux_);
        if (warmed_ && rows_.size()) return rows_.front();
        if (warmed_) ++counters_.emptyTurns;
        return nullptr;
    }

    void successors(drawn_pattern::PreparedPulses &out, unsigned maximum,
                    bool endAtQuiet = false, bool parking = false) {
        std::lock_guard<RingMutex> guard(mux_);
        if (!warmed_) return;
        rows_.successors(out, maximum, retained_, endAtQuiet, parking);
        if (positivePending_ && retained_ <= out.count) out.rateBoundary = retained_;
    }

    bool hasPreparedFrame() {
        std::lock_guard<RingMutex> guard(mux_);
        return warmed_ && rows_.size() != 0;
    }

    // A multi-row hardware acceptance owns every successor in its prefix.
    // Advance to that known next row under the same lock as the pop.
    Frame *pop(bool decodeNext = false) {
        bool refill;
        Frame *next = nullptr;
        {
            std::lock_guard<RingMutex> guard(mux_);
            if (retained_) --retained_;
            else positivePending_ = false;
            const bool full = rows_.full();
            rows_.pop();
            if (decodeNext) next = rows_.front();
            refill = full && !rows_.full();
        }
        if (refill) wake();
        return next;
    }

#ifndef ARDUINO
    // The deterministic host runner advances the same production planner on
    // demand. Threaded tests use the worker's prepare/release lifetime.
    // assistAvailable=false models a feeder that cannot calculate either,
    // so only already prepared rows can reach the peripheral.
    inline static bool pumpInline = true, workerAvailable = true, assistAvailable = true;
    void retainForTest() { ++references_; }
    void releaseForTest() { release(); }
#endif

private:
    struct ObjectBlocks {
        static void *allocate() { return ::operator new(sizeof(RawFramePlanner), std::nothrow); }
        static void free(void *block) { ::operator delete(block); }
    };
    inline static BlockCache<ObjectBlocks> objectCache_;
    inline static std::atomic<uint32_t> created_{0}, destroyed_{0}, workersStarted_{0}, workersExited_{0};
    RingMutex mux_;
    std::atomic<unsigned> references_{1};
    struct Lane {
        explicit Lane(const drawn_pattern::Waveform &source) : model(source) {}
        drawn_pattern::Waveform model; // polynomial and vibration caches are private per core
        Inputs inputs;
        Cursor start;
        Frame row;
        RowCarry carry;
        uint32_t generation = 0;
        bool reloadInputs = true;
    };
    Lane workerLane_, assistLane_;
    Inputs inputs_;
    Cursor tail_;
    FrameQueue rows_;
    Counters counters_;
    unsigned assistAtDepth_ = 0, retained_ = 0;
    uint32_t generation_ = 0, tailOrdinal_ = 0;
    bool configured_ = false, warmed_ = false, closed_ = false, assisting_ = false, positivePending_ = false;

    template<class AfterSnapshot>
    Action prepareRow(Lane &lane, unsigned maximumReady, bool assist, AfterSnapshot afterSnapshot) {
        uint32_t ordinal;
        {
            std::lock_guard<RingMutex> guard(mux_);
            if (closed_) return Action::Exit;
            if (!configured_ || rows_.full() || rows_.size() > maximumReady) return Action::Wait;
            ordinal = tailOrdinal_;
            lane.start = tail_;
            if (lane.reloadInputs || lane.generation != generation_) {
                lane.reloadInputs = false;
                lane.generation = generation_;
                lane.inputs = inputs_;
            }
            if (assist) ++counters_.assistAttempts;
        }
        afterSnapshot();
        calculate(lane.inputs, lane.start, lane.row, lane.model, marking ? &marking->index : nullptr, &lane.carry);
        {
            std::lock_guard<RingMutex> guard(mux_);
            if (closed_) return Action::Exit;
            if (assist) counters_.assistMaxUs = std::max(counters_.assistMaxUs, lane.row.planUs);
            if (lane.generation == generation_ && ordinal == tailOrdinal_) {
                // No other producer advanced this ordinal after our snapshot.
                rows_.push(lane.row, tail_);
                tail_ = lane.row;
                ++tailOrdinal_;
                ++counters_.produced;
                if (assist) ++counters_.assistPublished;
                if (lane.inputs.zero) {
                    ++counters_.pauseComputed;
                    counters_.pauseMaxUs = std::max(counters_.pauseMaxUs, lane.row.planUs);
                }
                counters_.peakDepth = std::max(counters_.peakDepth, rows_.size());
                if (rows_.size() >= warmupRows) warmed_ = true;
            } else if (lane.generation != generation_) {
                ++counters_.discarded;
            }
        }
        return Action::Produced;
    }
#ifdef ARDUINO
    // The worker's handle while this planner is open. The shared worker
    // cannot exit before Streaming closes, which first closes this planner.
    TaskHandle_t worker_ = nullptr;
    inline static PlannerWorkerSlot shared_;

    // Called only by the controller, under its mailbox.
    static TaskHandle_t acquireWorker() {
        {
            std::lock_guard<RingMutex> guard(shared_.mux);
            shared_.retire = false;
            if (shared_.task) return shared_.task;
        }
        TaskHandle_t task = nullptr;
        bool created = false;
        for (unsigned attempt = 0; attempt < startAttempts && !created; ++attempt) {
            if (attempt) vTaskDelay(pdMS_TO_TICKS(startRetryMs));
            created = xTaskCreatePinnedToCore(workerMain, "drawnPlan", stackBytes, nullptr, 8, &task, 0) == pdPASS;
        }
        if (!created) return nullptr;
        ++workersStarted_;
        std::lock_guard<RingMutex> guard(shared_.mux);
        shared_.task = task;
        return task;
    }

    static void workerMain(void *) {
        for (;;) {
            RawFramePlanner *planner;
            {
                std::lock_guard<RingMutex> guard(shared_.mux);
                planner = shared_.next;
                shared_.next = nullptr;
                if (!planner && shared_.retire) {
                    // Nobody notifies a retiring worker: it only parks with
                    // a timeout, so its handle is never used after this.
                    shared_.task = nullptr;
                    shared_.retire = false;
                    break;
                }
            }
            if (!planner) {
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(parkMs));
                continue;
            }
            planner->run();
            planner->release();
        }
        ++workersExited_;
        vTaskDelete(nullptr);
    }

    void run() {
        unsigned batch = 0;
        TickType_t measuredAt = xTaskGetTickCount() - pdMS_TO_TICKS(1000);
        for (;;) {
            const auto action = prepare([] {});
            if (action == Action::Exit) return;
            if (action == Action::Wait) {
                const auto now = xTaskGetTickCount();
                if (now - measuredAt >= pdMS_TO_TICKS(1000)) {
                    const auto free = uxTaskGetStackHighWaterMark(nullptr);
                    std::lock_guard<RingMutex> guard(mux_);
                    counters_.stackFree = free;
                    measuredAt = now;
                }
                // A finite wait also notices a planner closed while asleep.
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
                batch = 0;
            } else if (++batch == 6) {
                // Lower-priority networking and idle work still get a tick,
                // even with continuous control edits or CPU-heavy curves.
                vTaskDelay(1);
                batch = 0;
            }
        }
    }
#endif
    void wake() {
#ifdef ARDUINO
        if (worker_) xTaskNotifyGive(worker_);
#endif
    }
    void release() {
        if (--references_ == 0) delete this;
    }
};
}
}
