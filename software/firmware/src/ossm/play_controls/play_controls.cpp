#include "play_controls.h"
#include "ossm/streaming/drawn_pattern.h"
#include "ossm/streaming/saved_pattern.h"

#include <cmath>
#include <mutex>
#include <optional>

#include "Strings.h"
#include "constants/Config.h"
#include "constants/Menu.h"
#include "constants/Pins.h"
#include "services/board.h"
#include "ossm/state/ble.h"
#include "ossm/state/menu.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/screenPacer.h"
#include "guard_logic.h"
#include "knob_filter.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "force_limit_logic.h"
#include "services/tasks.h"
#include "structs/SettingPercents.h"
#include "ui.h"
#include "utils/analog.h"
#include "utils/format.h"
#include "components/HeaderBar.h"

namespace sml = boost::sml;
using namespace sml;

namespace play_controls {

static ui::PlayControl toUiPlayControl(PlayControls pc) {
    switch (pc) {
        case PlayControls::STROKE:    return ui::PlayControl::STROKE;
        case PlayControls::SENSATION: return ui::PlayControl::SENSATION;
        case PlayControls::DEPTH:     return ui::PlayControl::DEPTH;
        case PlayControls::BUFFER:    return ui::PlayControl::BUFFER;
        case PlayControls::FORCE:     return ui::PlayControl::FORCE;
    }
    return ui::PlayControl::STROKE;
}

static float &controlSetting(PlayControls pc) {
    switch (pc) {
        case PlayControls::STROKE:    return settings.stroke;
        case PlayControls::SENSATION: return settings.sensation;
        case PlayControls::DEPTH:     return settings.depth;
        case PlayControls::BUFFER:    return settings.buffer;
        case PlayControls::FORCE:     return settings.force;
    }
    return settings.stroke;
}

// The BLE task updates the selected setting immediately. Only its screen task
// repositions the physical encoder, so a remote depth write cannot select a
// pattern or a menu item when a different screen owns the knob.
static std::mutex remoteControlMutex;
static uint32_t remoteControlRevision = 0;

static bool isWindowControl(PlayControls control) {
    return control == PlayControls::STROKE || control == PlayControls::DEPTH;
}

static void setWindow(streaming::DrawnWindowEdit &edit, PlayControls control, float value) {
    edit.set(control == PlayControls::STROKE ? value : settings.stroke,
             control == PlayControls::DEPTH ? value : settings.depth);
}

void setRemoteControl(PlayControls control, float value) {
    std::optional<streaming::DrawnWindowEdit> edit;
    if (isWindowControl(control)) edit.emplace();
    std::lock_guard<std::mutex> lock(remoteControlMutex);
    session.playControl = control;
    if (edit) setWindow(*edit, control, value);
    else controlSetting(control) = value;
    ++remoteControlRevision;
}

void setRemoteForce(float value) {
    // Unlike the other settings this never moves the knob onto Force: only
    // Stroke Engine's screen can show it and click away from it again.
    std::lock_guard<std::mutex> lock(remoteControlMutex);
    settings.force = force_limit::clampPercent(value);
    ++remoteControlRevision;
}

// Everything a setting bar draws from its value: the fill height and the
// three quarter marks. Two values with the same key draw the same bar.
static int barKey(float value) {
    const float percent = value < 0 ? 0 : value > 100 ? 100 : value;
    return static_cast<int>(ceilf(percent / 2)) * 8 + (percent >= 75 ? 4 : 0) +
           (percent >= 50 ? 2 : 0) + (percent >= 25 ? 1 : 0);
}

// What the play screen last drew. The loop runs every 8 ms and redraws only
// when one of these would look different.
struct ShownPlay {
    int speed = -1, stroke = -1, depth = -1, sensation = -1, buffer = -1;
    int force = -1, control = -1, strokeCount = -1;
    bool showForce = false;
    const char *header = nullptr;
    uint32_t seconds = UINT32_MAX;

    bool operator==(const ShownPlay &other) const {
        return speed == other.speed && stroke == other.stroke && depth == other.depth &&
               sensation == other.sensation && buffer == other.buffer &&
               force == other.force && control == other.control &&
               strokeCount == other.strokeCount && showForce == other.showForce &&
               header == other.header && seconds == other.seconds;
    }
};

static void drawPlayControlsTask(void *pvParameters) {
    const uint32_t screen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(pvParameters));
    const TaskHandle_t screenTask = xTaskGetCurrentTaskHandle();
    auto isInCorrectState = [screenTask]() {
        if (screenTask != Tasks::drawPlayControlsTaskH) return false;
        return stateMachine->is("simplePenetration"_s) ||
               stateMachine->is("simplePenetration.idle"_s) ||
               stateMachine->is("strokeEngine"_s) ||
               stateMachine->is("strokeEngine.idle"_s) ||
               stateMachine->is("streaming"_s) ||
               stateMachine->is("streaming.idle"_s);
    };

    if (!isInCorrectState()) {
        vTaskDelete(nullptr);
        return;
    }

    encoder.setAcceleration(10);
    encoder.setBoundaries(0, 100, false);
    uint32_t lastRemoteControl;
    {
        std::lock_guard<std::mutex> lock(remoteControlMutex);
        encoder.setEncoderValue(controlSetting(session.playControl));
        lastRemoteControl = remoteControlRevision;
    }

    SettingPercents next = {0, 0, 0, 0, 0};
    // What the knob and BLE ask for. Reaching the force ceiling never lowers
    // it; only missing HAT readings (with a ceiling set) hold the speed at 0.
    float requestedSpeed = settings.speed;
    char forceHeader[24];

    bool isStrokeEngine = stateMachine->is("strokeEngine"_s) ||
                          stateMachine->is("strokeEngine.idle"_s);

    bool isStreaming = stateMachine->is("streaming"_s) ||
                       stateMachine->is("streaming.idle"_s);

    uint32_t lastClick = encoderClick.snapshot();

    showHeaderIcons = true;
    vTaskDelay(100);

    knob_filter::TurnDetector knobTurn;
    knobTurn.reset(settings.speedKnob, millis());
    ShownPlay shown;
    static String distStr;
    static String timeStr;
    uint32_t distanceCheckedAt = 0;
    bool distanceChanged = true;
    // The load trace under the Speed label (Stroke Engine with an OSSM HAT).
    static force_limit::Chart forceChart;
    forceChart.reset();
    forceLimit::takePeakPercent();
    bool chartChanged = false;
    bool chartShown = false;
    ScreenPacer pacer;

    while (isInCorrectState()) {
        displayStats::loop();
        const uint32_t click = encoderClick.snapshot();

#ifdef AJ_DEVELOPMENT_HARDWARE
        next.speedKnob = 0;
#else
        next.speedKnob = pollSpeedKnobPercent();
#endif
        // Turning the knob down takes the speed back from Bluetooth.
        if (knobTurn.turned(next.speedKnob, millis()) &&
            next.speedKnob < requestedSpeed) {
            ::resetLastSpeedCommandWasFromBLE();
        }

        // A Bluetooth controller that left holds the speed at zero. With the
        // knob at zero too, the knob sets the speed again.
        if (guard_logic::knobTakesSpeedBack(::hasActiveBLE(), settings.speedBLE.has_value(),
                                            settings.speedBLE.value_or(0), next.speedKnob,
                                            Config::Advanced::commandDeadZonePercentage)) {
            settings.speedBLE = std::nullopt;
            ::resetLastSpeedCommandWasFromBLE();
        }

        next.speed = next.speedKnob;
        if (settings.speedBLE.has_value()) {
            if (USE_SPEED_KNOB_AS_LIMIT) {
                next.speed = next.speedKnob * settings.speedBLE.value() / 100;
            } else if (::wasLastSpeedCommandFromBLE()) {
                next.speed = settings.speedBLE.value();
            }
        }

        requestedSpeed = next.speed;
        // 1, or 0 while a force ceiling is set and cannot be measured.
        next.speed *= forceLimit::speedScale();

        if (next.speed != settings.speed) settings.speed = next.speed;

        settings.speedKnob = next.speedKnob;

        // A click can turn the knob and transfer the encoder to another screen
        // while the speed-pot read is in progress. Restore the current setting
        // after a click, and commit the sample only while its control owns it.
        PlayControls loopControl;
        std::optional<float> windowValue;
        {
            std::lock_guard<std::mutex> lock(remoteControlMutex);
            loopControl = session.playControl;
            if (encoderClick.unchangedAndIdle(click) && isInCorrectState()) {
                float &value = controlSetting(loopControl);
                if (lastClick != click || lastRemoteControl != remoteControlRevision) {
                    encoder.setEncoderValue(value);
                    lastClick = click;
                    lastRemoteControl = remoteControlRevision;
                }
                const auto encoderValue = encoder.readEncoder();
                if (encoderClick.unchangedAndIdle(click) && isInCorrectState() &&
                    session.playControl == loopControl) {
                    if (isWindowControl(loopControl)) {
                        if (value != encoderValue) windowValue = encoderValue;
                    } else {
                        value = encoderValue;
                    }
                }
            }
        }
        if (windowValue) {
            // A BLE write or click may win while acquiring the mailbox.
            // Revalidate the sample under the knob lock in that same order.
            streaming::DrawnWindowEdit edit;
            std::lock_guard<std::mutex> lock(remoteControlMutex);
            if (remoteControlRevision == lastRemoteControl && session.playControl == loopControl &&
                encoderClick.unchangedAndIdle(click) && isInCorrectState())
                setWindow(edit, loopControl, *windowValue);
        }

        const uint32_t now = millis();
        const bool showForce = isStrokeEngine && forceLimit::available() &&
            (session.warmUp || loopControl == PlayControls::FORCE ||
             force_limit::enabled(settings.force));
        const char *headerText;
        if (showForce && loopControl == PlayControls::FORCE) {
            headerText = forceHeader;
        } else if (isStrokeEngine) {
            headerText = ui::strings::strokeEngineNames[(int)settings.pattern];
        } else if (isStreaming) {
            headerText = ui::strings::streaming;
            if (streaming::drawnPatternActive())
                headerText = "Pattern: 2x stop";
            else if (streaming::hasSavedPattern())
                headerText = "Saved: 2x play";
        } else {
            headerText = ui::strings::simplePenetration;
        }

        ShownPlay wanted;
        wanted.speed = barKey(next.speed);
        wanted.stroke = barKey(settings.stroke);
        wanted.depth = barKey(settings.depth);
        wanted.sensation = barKey(settings.sensation);
        wanted.buffer = barKey(settings.buffer);
        // The Force header also spells the value out.
        wanted.force = barKey(settings.force) * 128 + force_limit::clampPercent(settings.force);
        wanted.control = static_cast<int>(loopControl);
        wanted.strokeCount = session.strokeCount;
        wanted.showForce = showForce;
        wanted.header = headerText;
        wanted.seconds = isStreaming ? 0 : (now - session.startTime) / 1000;

        // The distance travelled changes all the time in Simple Penetration:
        // format it ten times a second and redraw when the text changes.
        if (!isStrokeEngine && !isStreaming && now - distanceCheckedAt >= 100) {
            distanceCheckedAt = now;
            String distance = formatDistance(session.distanceMeters);
            if (distance != distStr) {
                distStr = distance;
                distanceChanged = true;
            }
        }

        // One chart column every 33 ms, each the highest reading since the
        // last: the trace moves 30 times a second while the motor works.
        const bool showChart = isStrokeEngine && forceLimit::available();
        if (showChart) chartChanged |= forceChart.add(forceLimit::takePeakPercent(), now);
        chartChanged |= showChart != chartShown;

        if (wanted == shown && !distanceChanged && !chartChanged) {
            pacer.wait();
            continue;
        }

        if (xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            // A page that replaced this one owns the picture now.
            if (ownsScreen(screen)) {
                if (headerText == forceHeader) {
                    if (force_limit::enabled(settings.force))
                        snprintf(forceHeader, sizeof(forceHeader), "Force limit: %d%%",
                                 force_limit::clampPercent(settings.force));
                    else snprintf(forceHeader, sizeof(forceHeader), "Force limit: off");
                }
                if (!isStreaming && wanted.seconds != shown.seconds) {
                    timeStr = formatTime(now - session.startTime);
                }

                ui::PlayControlsData data{};
                data.speed = next.speed;
                data.stroke = settings.stroke;
                data.sensation = settings.sensation;
                data.depth = settings.depth;
                data.buffer = settings.buffer;
                data.showForce = showForce;
                data.force = settings.force;
                data.activeControl = toUiPlayControl(loopControl);
                data.strokeCount = session.strokeCount;
                data.distanceMeters = session.distanceMeters;
                data.elapsedMs = now - session.startTime;
                data.pattern = (int)settings.pattern;
                data.isStrokeEngine = isStrokeEngine;
                data.isStreaming = isStreaming;
                data.headerText = headerText;
                data.speedLabel = ui::strings::speed;
                data.strokeLabel = ui::strings::stroke;
                data.distanceStr =
                    (!isStrokeEngine && !isStreaming) ? distStr.c_str() : nullptr;
                data.timeStr = !isStreaming ? timeStr.c_str() : nullptr;
                if (showChart) {
                    data.forceTrace = forceChart.values();
                    data.forceTraceCount = forceChart.count();
                }

                ui::drawPlayControls(display.getU8g2(), data);
                flushDisplay();
                shown = wanted;
                distanceChanged = false;
                chartChanged = false;
                chartShown = showChart;
            }
            xSemaphoreGive(displayMutex);
        }

        pacer.wait();
    }

    vTaskDelete(nullptr);
};

void drawPlayControls() {
    int stackSize = 3 * configMINIMAL_STACK_SIZE;
    // Claimed here, in the state machine's own thread, so a page drawn after
    // this one always holds a later claim than this task.
    const uintptr_t screen = claimScreen();
    xTaskCreate(drawPlayControlsTask, "drawPlayControlsTask", stackSize,
                reinterpret_cast<void *>(screen), 1, &Tasks::drawPlayControlsTaskH);
}

}  // namespace play_controls
