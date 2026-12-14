#include "homing.h"

#include "Strings.h"
#include "home_reference_logic.h"
#include "homing_logic.h"
#include "motor_feedback_logic.h"
#include "motor_supply.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "constants/UserConfig.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "ossm/state/state.h"
#include "services/forceLimit.h"
#include "services/communication/mqtt.h"
#include "services/led.h"
#include "services/motor.h"
#include "services/stepper.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/feedbackTiming.h"
#include "services/motorSafety.h"
#include "services/tasks.h"
#include "utils/analog.h"

#include <esp_heap_caps.h>
#include <new>
#include <atomic>
#include <cmath>

namespace sml = boost::sml;
using namespace sml;

namespace homing {

namespace {

struct HomingTaskContext {
    MotorHomingTicket ticket;
    uint8_t pass;
    bool useHat;
    // False for STEP/DIR motion, including a receive-only HAT whose bus
    // another master guards: its telemetry is used, its transmitter is not.
    bool serialMotion;
};

bool mqttPausedForHoming = false;
SemaphoreHandle_t mqttMutex = nullptr;
std::atomic_bool taskCreationFailed{false};

void failHoming(const HomingTaskContext &context, const char *message) {
    ESP_LOGE("Homing", "Pass %u failed (%s): %s", context.pass,
             context.useHat ? "HAT" : "current sensor", message);
    if (!commitMotorHomingState(context.ticket, [&] {
        digitalWrite(Pins::Driver::motorEnablePin, HIGH);
        calibration.isHomed = false;
        calibration.justHomed = false;
        calibration.measuredStrokeSteps = 0;
        setHomingActive(false, false);
        return true;
    })) return;
    if (!runMotorHomingCommand(context.ticket, [] {
        stepper->forceStop();
        stepper->disableOutputs();
        digitalWrite(Pins::Driver::motorEnablePin, HIGH);
        return true;
    })) return;
    // SML validates the same ticket again while processing the event. Cleanup
    // from an obsolete task cannot fail or stop a newer home.
    stateMachine->process_event(HomingFailed{context.ticket, message});
}

bool hatSampleReady(OssmHatTelemetry &sample) {
    return readOssmHatTelemetry(sample) &&
           static_cast<uint32_t>(millis() - sample.updatedAtMs) <= 100 &&
           sample.voltageVolts >= motor_supply::minimumVolts &&
           (sample.alarm == 0 || sample.alarm == 0x10);
}

bool submitMove(const HomingTaskContext &context, int32_t target, bool markMotion) {
    return runMotorHomingCommand(context.ticket, [&] {
        if (markMotion && !motorSafetyBeginHomingMotion(context.ticket)) return false;
        return stepper->moveTo(target, false) == 0;
    });
}

bool moveAndWait(const HomingTaskContext &context, int32_t target, bool markMotion = false) {
    if (!submitMove(context, target, markMotion)) return false;
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        if (context.useHat) {
            OssmHatTelemetry sample;
            if (!hatSampleReady(sample) || !motorSafetyCanEnableOutputs()) {
                failHoming(context, "OSSM HAT feedback lost. Check motor power and RS485.");
                return false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return motorHomingTicketCurrent(context.ticket);
}

// A reading taken at rest at least settleMs after `since`, the moment the
// last move ended. False without one inside the wait.
bool settledHatSample(const HomingTaskContext &context, uint32_t since,
                      OssmHatTelemetry &sample) {
    constexpr uint32_t settleMs = 150;
    constexpr uint32_t waitMs = 600;
    while (static_cast<uint32_t>(millis() - since) < waitMs) {
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        if (hatSampleReady(sample)) {
            const uint32_t after = sample.updatedAtMs - since;
            if (after >= settleMs && after < 0x80000000U) return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

#if OSSM_HAT_SERIAL_BACKEND
// The drive's following error at rest, in millimetres (the target's place
// minus the carriage's, positive where the encoder counts up), from a full
// register read taken at least settleMs after `since`. As the bus's master
// this board asks for that read at once; on a bus another master owns it
// waits for that master's (at least one every two seconds).
bool settledFollowingError(const HomingTaskContext &context, uint32_t since, float &errorMm) {
    constexpr uint32_t settleMs = 150;
    constexpr uint32_t waitMs = 2500;
    uint32_t askedAt = 0;
    bool asked = false;
    while (static_cast<uint32_t>(millis() - since) < waitMs) {
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        OssmHatDriveConfig config;
        if (readOssmHatDriveConfig(config)) {
            const uint32_t after = config.observedAtMs - since;
            if (after >= settleMs && after < 0x80000000U) {
                const uint8_t *words =
                    config.frame + 3 + 2 * homing_logic::followingErrorRegister;
                const int32_t counts = homing_logic::followingErrorCounts(
                    static_cast<uint16_t>((words[0] << 8) | words[1]),
                    static_cast<uint16_t>((words[2] << 8) | words[3]));
                errorMm = static_cast<float>(
                    counts / (Config::Hat::countsPerPulse * Config::Driver::stepsPerMM));
                return true;
            }
        }
        const uint32_t now = millis();
        if (static_cast<uint32_t>(now - since) >= settleMs &&
            (!asked || static_cast<uint32_t>(now - askedAt) >= 100)) {
            requestOssmHatDriveConfigRead();
            asked = true;
            askedAt = now;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}
#else
bool settledFollowingError(const HomingTaskContext &, uint32_t, float &) { return false; }
#endif

// A servo left pressing on a stop (it keeps its STEP target through a
// processor restart) would be read as an end stop on the pass's first sample.
// Take its target back to where the carriage stands, by the drive's own
// following error (homing_logic::RestUnload). A carriage that reads free at
// rest costs nothing here. Returns false when the run has failed or is no
// longer current.
bool unloadRestingPress(const HomingTaskContext &context) {
    OssmHatTelemetry sample;
    if (!hatSampleReady(sample)) {
        failHoming(context, "OSSM HAT feedback lost. Check motor power and RS485.");
        return false;
    }
    homing_logic::RestUnload unload(Config::Hat::homingCurrentAmps);
    if (!unload.loaded(sample.currentAmps)) return motorHomingTicketCurrent(context.ticket);
    using Action = homing_logic::RestUnload::Action;
    const float restAmps = sample.currentAmps;
    float restErrorMm = NAN;
    const int32_t origin = stepper->getCurrentPosition();
    // The first look may be any full read from now on: nothing has moved.
    uint32_t since = millis() - 150;
    for (;;) {
        float errorMm = 0;
        if (unload.needsError()) {
            if (!settledFollowingError(context, since, errorMm)) {
                failHoming(context, "OSSM HAT feedback lost. Check motor power and RS485.");
                return false;
            }
            if (std::isnan(restErrorMm)) restErrorMm = errorMm;
        }
        const auto step = unload.next(sample.currentAmps, errorMm);
        if (step.action == Action::Proceed) {
            if (unload.wasPressed())
                ESP_LOGW("Homing", "Pass %u: motor was pressing at rest (%.2f A, its target %.2f mm "
                         "past the carriage); now %.2f A with the target moved %.2f mm.",
                         context.pass, restAmps, restErrorMm, sample.currentAmps, step.offsetMm);
            return motorHomingTicketCurrent(context.ticket);
        }
        if (step.action == Action::Fail) {
            ESP_LOGE("Homing", "Pass %u: motor still pressing at rest (%.2f A and %.2f mm at first, "
                     "%.2f A and %.2f mm now, target moved %.2f mm).", context.pass, restAmps,
                     restErrorMm, sample.currentAmps, errorMm, step.offsetMm);
            failHoming(context, "Motor is pressing on something and could not be freed. "
                                "Turn the motor power off and on.");
            return false;
        }
        // Native pulses count the encoder up (Config::Hat::countsPerPulse),
        // so the offset is in native steps as it stands; RestUnload turns it
        // round on a machine that shows otherwise.
        const int32_t target = origin +
            static_cast<int32_t>(lroundf(step.offsetMm * Config::Driver::stepsPerMM));
        if (!moveAndWait(context, target, true)) {
            failHoming(context, motorSafetyReason());
            return false;
        }
        since = millis();
        if (!settledHatSample(context, since, sample)) {
            failHoming(context, "OSSM HAT feedback lost. Check motor power and RS485.");
            return false;
        }
    }
}

bool pauseMqttForHoming(MotorHomingTicket ticket) {
    if (mqttMutex == nullptr) return false;
    while (xSemaphoreTake(mqttMutex, pdMS_TO_TICKS(20)) != pdTRUE)
        if (!motorHomingTicketCurrent(ticket)) return false;
    if (!motorHomingTicketCurrent(ticket)) {
        xSemaphoreGive(mqttMutex);
        return false;
    }
    if (!mqttPausedForHoming) {
        // Held even before the client exists, so MQTT cannot come up while
        // this run homes. May block; never owns a motion lock.
        mqttPause();
        mqttPausedForHoming = true;
    }
    xSemaphoreGive(mqttMutex);
    return motorHomingTicketCurrent(ticket);
}

void resumeMqttAfterHoming() {
    if (mqttMutex == nullptr) return;
    xSemaphoreTake(mqttMutex, portMAX_DELAY);
    // A new home can own the pause even while an older SDK stop call returns.
    if (!motorHomingSessionActive() && mqttPausedForHoming) {
        mqttPausedForHoming = false;
        mqttResume();  // MQTT starts again unless a TLS job still holds it
    }
    xSemaphoreGive(mqttMutex);
}

bool prepareHoming(const HomingTaskContext &context) {
    // A serial target can still be decelerating after output disable. Frame
    // translation/direction changes require fresh stationary encoder data.
    const uint32_t waitingAt = millis();
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(context.ticket) || millis() - waitingAt >= 200)
            return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!runMotorHomingCommand(context.ticket, [&] {
        if (!stepper->isRunning()) stepperTranslateFrame(StepperFrame::Native);
        stepper->setAcceleration(1000_mm);
        stepper->setSpeedInHz(25_mm);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        return true;
    })) return false;
    float offset = 0;
    if (!context.useHat)
        offset = getAnalogAveragePercent(SampleOnPin{Pins::Driver::currentSensorPin, 1000});
    return commitMotorHomingState(context.ticket, [&] {
        setHomingActive(true, false);
        calibration.isHomed = false;
        calibration.isForward = true;  // preserve the legacy next-stroke direction
        calibration.measuredStrokeSteps = 0;
        if (!context.useHat) calibration.currentSensorOffset = offset;
        return true;
    });
}

void runHomingPass(const HomingTaskContext &context) {
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!pauseMqttForHoming(context.ticket)) {
        failHoming(context, "Could not prepare homing network resources.");
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!prepareHoming(context)) {
        failHoming(context, "Motor did not become stationary before homing setup.");
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
#ifdef AJ_DEVELOPMENT_HARDWARE
    if (!runMotorHomingCommand(context.ticket, [] {
        stepper->forceStopAndNewPosition(0);
        stepperFrame = StepperFrame::Native;
        return true;
    })) return;
    stateMachine->process_event(HomingPassDone{context.ticket, context.pass});
    return;
#endif
    if (!motorSafetyBeginHomingPass(context.pass, context.ticket)) {
        failHoming(context, motorSafetyReason());
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    // STEP/DIR with an OSSM HAT steps a servo that was left pressing on a
    // stop off it before the pass (unloadRestingPress). Not under the onboard
    // guard: it accepts one approach and one retreat per pass, and judges a
    // loaded rest itself.
    const bool unloadsFirst = context.useHat && !context.serialMotion &&
                              !getMotorSafetyStatus().required;
    if (context.useHat) {
        // The Force Limit may have left the servo's output capped (a restart
        // during play, or a new home after it). Finding the end stops takes
        // the servo's whole output.
        if (!forceLimit::releaseDriveCap(1500)) {
            failHoming(context, "Motor force cap could not be reset. Turn the motor power off and on.");
            return;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return;
        // A pass that unloads first takes its start reading further down,
        // once the carriage stands free.
        OssmHatTelemetry sample;
        if (!hatSampleReady(sample) ||
            (!unloadsFirst && !beginMotorFeedbackHomingPass(context.ticket))) {
            failHoming(context, "OSSM HAT feedback unavailable. Check motor power and RS485.");
            return;
        }
    } else if (ossmHatDetected()) {
        failHoming(context, "OSSM HAT appeared during homing setup. Request a new home.");
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!enableMotorSafetyHomingOutputs(context.ticket)) {
        failHoming(context, motorSafetyReason());
        return;
    }
    if (unloadsFirst) {
        if (!unloadRestingPress(context)) return;
        if (!beginMotorFeedbackHomingPass(context.ticket)) {
            failHoming(context, "OSSM HAT feedback unavailable. Check motor power and RS485.");
            return;
        }
    }
    const bool backward = context.pass == 2;
    const float parkExtensionMm = UserConfig::afterHomingPositionMm.load();
    const int16_t sign = backward ? 1 : -1;
    const int32_t target = round(sign * Config::Driver::maxStrokeSteps);
    if (!submitMove(context, target, true)) {
        failHoming(context, motorSafetyReason());
        return;
    }
    const TickType_t started = xTaskGetTickCount();
    auto timedOut = [started] {
        return homing_logic::isHomingTimedOut(
            (xTaskGetTickCount() - started) * portTICK_PERIOD_MS, 40000);
    };
    float peakCurrentRise = 0;
    motor_feedback_logic::HatContactDetector hatContact;
    while (motorHomingTicketCurrent(context.ticket)) {
        bool overLimit;
        if (context.useHat) {
            if (timedOut()) {
                failHoming(context, ui::strings::homingTookTooLong);
                return;
            }
            OssmHatTelemetry sample;
            if (!hatSampleReady(sample)) {
                failHoming(context, "OSSM HAT feedback lost. Check motor power and RS485.");
                return;
            }
            const float current = sample.currentAmps;
            // On STEP/DIR the pulses already sent keep pressing the stop
            // until they are taken back. React to the first loaded sample
            // and retreat quickly, as boards without a HAT do, so the contact
            // ends well inside an external guard's 200 ms limit.
            overLimit = context.serialMotion
                ? hatContact.update(sample.sequence, sample.updatedAtMs,
                      sample.positionCounts, current, Config::Hat::sensorlessCurrentLimitAmps,
                      32768.0 / (Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm))
                : homing_logic::isCurrentOverLimit(current, 0, Config::Hat::homingCurrentAmps);
        } else {
            const float current = motor::getCurrent();
            const float limit = motor::getHomingCurrentLimit();
            peakCurrentRise = std::max(peakCurrentRise, current);
            using homing_logic::SeekResult;
            const auto result = homing_logic::evaluateSensorlessSeek(
                timedOut(), stepper->isRunning(), current, limit);
            if (result == SeekResult::TravelEnded || result == SeekResult::TimedOut) {
                const char *message = result == SeekResult::TravelEnded
                    ? ui::strings::homingNoContact : ui::strings::homingTookTooLong;
                failHoming(context, message);
                ESP_LOGE("Homing", "Pass %u: %s Peak current %.2f%% above idle, limit %.2f%%.",
                         context.pass, message, peakCurrentRise, limit);
                return;
            }
            overLimit = result == SeekResult::Contact;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return;
        if (!overLimit) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        int32_t retreat = 0;
        if (!runMotorHomingCommand(context.ticket, [&] {
            stepper->stopMove();
            stepper->setSpeedInHz(context.serialMotion ? 25_mm : 250_mm);
            retreat = stepper->getCurrentPosition() - sign * Config::Driver::homingOffsetMn;
            return true;
        })) return;
        if (!moveAndWait(context, retreat, true)) {
            failHoming(context, motorSafetyReason());
            return;
        }
        // The serial axis reads telemetry and takes its own short lock. Keep
        // that work outside the guard's publication critical section.
        const int32_t stoppedPosition = stepper->getCurrentPosition();
        if (!commitMotorHomingState(context.ticket, [&] {
            calibration.measuredStrokeSteps = homing_logic::calculateMeasuredStroke(
                stoppedPosition, Config::Driver::maxStrokeSteps);
            return true;
        })) return;
        if (context.useHat) finishMotorFeedbackHomingPass(context.ticket);
        if (!motorSafetyEndHomingPass(context.ticket)) {
            failHoming(context, motorSafetyReason());
            return;
        }
        if (!runMotorHomingCommand(context.ticket, [] {
            stepper->forceStopAndNewPosition(0);
            stepperFrame = StepperFrame::Native;
            return true;
        })) return;
        if (context.useHat && !rebaseMotorFeedbackAtHome(context.ticket) && backward) {
            failHoming(context, "OSSM HAT position reference failed. Re-home before use.");
            return;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return;
        if (backward && !motorSafetyBeginNormalOperation(context.ticket)) {
            failHoming(context, motorSafetyReason());
            return;
        }
        const int32_t rest = homing_logic::calculatePostHomingPosition(
            sign, calibration.measuredStrokeSteps, parkExtensionMm, Config::Driver::stepsPerMM);
        if ((!context.useHat || backward) && !moveAndWait(context, rest)) {
            failHoming(context, motorSafetyReason());
            return;
        }
        if (!commitMotorHomingState(context.ticket, [] { setHomingActive(false, false); return true; })) return;
        if (backward) feedbackTimingMilestone(feedback_timing::Milestone::HomingDone);
        stateMachine->process_event(HomingPassDone{context.ticket, context.pass});
        return;
    }
}

void startHomingTask(void *parameter) {
    const HomingTaskContext context = *static_cast<HomingTaskContext *>(parameter);
    delete static_cast<HomingTaskContext *>(parameter);
    runHomingPass(context);
    resumeMqttAfterHoming();
    vTaskDelete(nullptr);
}

void createHomingTask(MotorHomingTicket ticket, uint8_t pass) {
    if (!motorHomingTicketCurrent(ticket)) return;
    auto *context = new (std::nothrow) HomingTaskContext{ticket, pass, ossmHatDetected(),
                                                           motorMotionUsesSerial()};
    BaseType_t created = pdFAIL;
    for (int attempt = 0; context != nullptr && attempt < 20 && created != pdPASS; ++attempt) {
        if (attempt > 0) vTaskDelay(pdMS_TO_TICKS(250));
        if (!motorHomingTicketCurrent(ticket)) break;
        created = xTaskCreatePinnedToCore(startHomingTask, "startHomingTask",
            10 * configMINIMAL_STACK_SIZE, context, configMAX_PRIORITIES - 1,
            &Tasks::runHomingTaskH, Tasks::operationTaskCore);
    }
    if (created == pdPASS) return;
    delete context;
    if (commitMotorHomingState(ticket, [] { taskCreationFailed.store(true); return true; })) {
        errorState.message = ui::strings::homingTookTooLong;
        const HomingTaskContext failed{ticket, pass, ossmHatDetected(), motorMotionUsesSerial()};
        failHoming(failed, ui::strings::homingTookTooLong);
    }
}

}  // namespace

void startHoming() {
    // First instruction reserves this request. No asynchronous work may adopt
    // a later ticket after a stop, even if task creation or setup takes seconds.
    const auto ticket = beginMotorHomingSession();
    taskCreationFailed.store(false);
    if (mqttMutex == nullptr) mqttMutex = xSemaphoreCreateMutex();
    createHomingTask(ticket, 1);
}

void startSecondHoming(homing_session::Ticket ticket) {
    // SML executes this while the source state is still forward. Pass number
    // and authorization come from the completed request, never current UI.
    createHomingTask(ticket, 2);
}

bool hasTaskCreationFailed() { return taskCreationFailed.load(); }

bool dropHomeIfReferenceLost(bool patternRunning) {
    if (!calibration.isHomed) return false;
    if (!home_reference::dropsHome(true, motorHomeReferenceLost(), patternRunning)) return false;
    calibration.isHomed = false;
    ESP_LOGW("Homing", "The motor stopped answering after the last home, so its position "
             "reference is gone. The next mode homes first.");
    return true;
}

bool isStrokeTooShort() {
    if (calibration.measuredStrokeSteps > Config::Driver::minStrokeLengthMm) {
        return false;
    }
    errorState.message = ui::strings::strokeTooShort;
    return true;
}

}  // namespace homing
