#include "rad_ble.h"
#include "ble_pairing.h"
#include "nimble.h"
#include "leased_speed.h"
#include "pattern_modifier_upload.h"
#include <mutex>

#include <Preferences.h>
#include <WiFi.h>
#include <cmath>

#include "FirmwareProvenance.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "pattern_catalog_json.h"
#include "constants/UserConfig.h"
#include "constants/Version.h"
#include "ossm/Events.h"
#include "ossm/OSSM.h"
#include "guard_logic.h"
#include "ossm/state/actions.h"
#include "ossm/state/ble.h"
#include "ossm/streaming/saved_pattern.h"
#include "ossm/streaming/drawn_pattern.h"
#include "ossm/streaming/pattern_speed_json.h"
#include "ossm/state/calibration.h"
#include "ossm/state/motion.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "position_telemetry_logic.h"
#include "services/encoder.h"
#include "services/board.h"
#include "services/communication/remote_request.h"
#include "services/communication/nimble.h"
#include "services/led.h"
#include "services/forceLimit.h"
#include "services/motor.h"
#include "services/stepper.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/ossmHatEmergency.h"
#include "services/ossmHatMode.h"
#include "services/serialStopDiagnostics.h"
#include "services/motorSafety.h"

#ifndef FIRMWARE_BUILD_SHA
#define FIRMWARE_BUILD_SHA "unknown"
#endif

namespace {

constexpr uint16_t R = radble::RESOURCE_READABLE |
                       radble::RESOURCE_AVAILABLE;
constexpr uint16_t RW = R | radble::RESOURCE_WRITABLE |
                        radble::RESOURCE_LEASE_REQUIRED;
constexpr uint16_t RWS = RW | radble::RESOURCE_SAFETY_CRITICAL;
constexpr uint16_t RS = R | radble::RESOURCE_STREAMABLE;
constexpr uint16_t RWT = RW | radble::RESOURCE_STREAMABLE;
constexpr uint16_t RWST = RWS | radble::RESOURCE_STREAMABLE;
constexpr uint16_t RWP = RW | radble::RESOURCE_PERSISTENT;

const radble::Resource RESOURCES[] = {
    {"essential", "essential.live", "essential", "object", "", RS,
     "{\"characteristic\":\"2010\",\"changeDriven\":true,\"maxRateHz\":4}"},
    {"enter", "button.enter", "button", "bool", "", R,
     "{\"events\":[\"click\",\"double\",\"long\"]}"},
    {"encoder", "encoder.main", "encoder", "int", "ticks", RWT,
     "{\"min\":0,\"max\":100}"},
    {"ble_connections", "connectivity.bleConnections", "connectivity", "int",
     "connections", RS, "{\"min\":0}"},
    {"speed_knob", "analog.speedKnob", "analog", "int", "raw", RS, ""},
    {"speed_knob_percent", "analog.speedKnobPercent", "analog", "float",
     "percent", RS, "{\"min\":0,\"max\":100}"},
    {"motor_current", "analog.motorCurrent", "analog", "int", "raw", RS,
     ""},
    {"motor_current_filtered", "analog.motorCurrentFiltered", "analog",
     "float", "raw", RS, ""},
    {"motor_current_amps", "motor.currentAmps", "motor", "float", "A", RS, ""},
    {"motor_voltage_volts", "motor.voltageVolts", "motor", "float", "V", RS, ""},
    {"ossm_hat", "motor.hat", "motor", "object", "", RS, ""},
    {"motor_guard", "motor.guard", "motor", "object", "", RS, ""},
    {"motor_guard_control", "motor.guardControl", "motor", "object", "", RS, ""},
    {"motor_guard_fault", "motor.guardFault", "motor", "object", "", RS, ""},
    {"motor_drive_safety", "motor.driveSafety", "motor", "object", "", RS, ""},
    {"motor_drive", "motor.drive", "motor", "object", "", RS, ""},
    {"motor_serial", "motor.serial", "motor", "object", "", RS, ""},
    {"motor_serial_tx", "motor.serialTx", "motor", "object", "", RS, ""},
    {"motor_serial_probe", "motor.serialProbe", "motor", "object", "", RS, ""},
    {"motor_serial_timer_probe", "motor.serialTimerProbe", "motor", "object", "", RS, R"({"pages":3})"},
    {"motor_serial_emergency", "motor.serialEmergency", "motor", "object", "", RS, R"({"pages":5})"},
    {"guard_reviewed_reset", "target.guardReset", "target", "event", "", RWS,
     "{\"requiresReviewed\":true}"},
    {"guard_external_control", "target.guardPrepare", "target", "event", "", RWS,
     "{\"requiresReviewed\":true,\"enablesOutput\":false}"},
    {"guard_serial_probe", "target.guardProbe", "target", "event", "", RWS,
     "{\"requiresReviewed\":true,\"requiresPositiveCorridorClear\":true,\"maxTravelMm\":0.5,\"oneShot\":true}"},
    {"guard_timer_preflight", "target.guardTimerPreflight", "target", "event", "", RWS,
     "{\"requiresReviewed\":true,\"requiresCacheOffBoolean\":true,\"enablesOutput\":false}"},
    {"guard_timer_probe", "target.guardTimerProbe", "target", "event", "", RWS,
     "{\"requiresReviewed\":true,\"requiresPositiveCorridorClear\":true,\"maxTravelMm\":0.5,\"oneShot\":true,\"stopMethod\":\"uart-timer\"}"},
    {"emergency_stop", "button.emergencyStop", "button", "bool", "", RS,
     ""},
    {"limit", "button.limit", "button", "bool", "", RS, ""},
    {"gpio1", "analog.expansion1", "analog", "int", "raw", RWT, ""},
    {"gpio2", "analog.expansion2", "analog", "int", "raw", RWT, ""},
    {"gpio3", "analog.expansion3", "analog", "int", "raw", RWT, ""},
    {"gpio4", "analog.expansion4", "analog", "int", "raw", RWT, ""},
    {"position", "motion.position", "motion", "float", "mm", RWST,
     "{\"min\":0,\"max\":100}"},
    {"drawn_pattern", "pattern.play", "motion", "object", "", RWS,
     R"({"version":1,"minSamples":16,"maxSamples":128,"timeUnit":"ms"})"},
    {"pattern_speed", "pattern.speed", "motion", "object", "", R, R"({"version":2})"},
    {"pattern_library", "pattern.library", "motion", "object", "", R,
     R"({"version":1,"capacity":4,"maxNameBytes":24})"},
    {"homed", "motion.homed", "motion", "bool", "", RS, ""},
    {"speed", "motion.speed", "setting", "int", "percent", RWST,
     "{\"min\":0,\"max\":100}"},
    {"stroke", "motion.stroke", "setting", "int", "percent", RWT,
     "{\"min\":0,\"max\":100}"},
    {"depth", "motion.depth", "setting", "int", "percent", RWT,
     "{\"min\":0,\"max\":100}"},
    {"sensation", "motion.sensation", "setting", "int", "percent", RWT,
     "{\"min\":0,\"max\":100}"},
    {"buffer", "motion.buffer", "setting", "int", "percent", RWT,
     "{\"min\":0,\"max\":100}"},
    // Force Limit: 100 is off. Takes effect only with an OSSM HAT.
    {"force_limit", "motion.forceLimit", "setting", "int", "percent", RWT,
     "{\"min\":0,\"max\":100,\"off\":100}"},
    {"pattern", "motion.pattern", "setting", "int", "index", RWT,
     "{\"min\":0,\"max\":6}"},
    {"speed_ble", "motion.speedBle", "setting", "float", "percent", RW,
     "{\"min\":0,\"max\":100}"},
    {"speed_limit", "setting.speedKnobAsLimit", "setting", "bool", "", RW,
     ""},
    {"latency", "setting.latencyCompensation", "setting", "bool", "", RW,
     ""},
    {"metric", "setting.displayMetric", "setting", "bool", "", RW, ""},
    {"home_position", "setting.afterHomingPosition", "setting", "float", "mm",
     RW, "{\"min\":0,\"max\":100}"},
    {"mqtt_rate", "setting.mqttPublishFrequency", "setting", "float", "Hz",
     RW, "{\"min\":1,\"max\":100}"},
    {"device_name", "device.name", "setting", "string", "", RWP,
     "{\"maxBytes\":24,\"emptyResets\":true}"},
    {"firmware_provenance", "device.firmwareProvenance", "setting", "object",
     "", R, ""},
    {"calibration_offset", "motion.currentOffset", "motion", "float", "raw",
     R, ""},
    {"calibration_stroke", "motion.measuredStroke", "motion", "float", "steps",
     R, ""},
    {"target_position", "motion.targetPosition", "motion", "float", "percent",
     RS, ""},
    {"target_time", "motion.targetTime", "motion", "int", "ms", RS, ""},
    {"session_strokes", "session.strokeCount", "motion", "int", "strokes", RS,
     ""},
    {"session_distance", "session.distance", "motion", "float", "m", RS,
     ""},
    {"led", "indicator.status", "indicator", "object", "rgb", RW, ""},
    {"wifi", "connectivity.wifi", "connectivity", "object", "", RS, ""},
    {"menu", "target.menu", "target", "event", "", RW, ""},
    {"simple", "target.simplePenetration", "target", "event", "", RWS,
     ""},
    {"stroke_engine", "target.strokeEngine", "target", "event", "", RWS,
     ""},
    {"streaming", "target.streaming", "target", "event", "", RWS, ""},
    {"warm_up", "target.warmUp", "target", "event", "", RWS, ""},
    {"pairing", "target.pairing", "target", "event", "", RW, ""},
    {"wifi_setup", "target.wifi", "target", "event", "", RW, ""},
    {"update", "target.update", "target", "event", "", RW, ""},
    {"help", "target.help", "target", "event", "", RW, ""},
    {"restart", "target.restart", "target", "event", "", RW, ""},
    {"home", "target.home", "target", "event", "", RWS, ""},
    {"emergency", "target.emergencyStop", "target", "event", "", RWS, ""},
    {"return_to_menu", "event.returnToMenu", "event", "event", "", RW,
     ""},
    {"done", "event.done", "event", "event", "", RW, ""},
    {"error", "event.error", "event", "event", "", RW, ""},
    {"home_event", "event.home", "event", "event", "", RWS, ""},
    {"emergency_event", "event.emergencyStop", "event", "event", "", RWS,
     ""},
    {"update_unavailable", "event.updateUnavailable", "event", "event", "",
     RW, ""},
};

String currentStateName() {
    String name;
    OSSM::writeStateName(name);
    // Full telemetry also invalidates a stale physical encoder reference.
    // Preserve that observation when a client reads only the state label.
    (void)motorPositionUsesRs485();
    return name;
}

bool returnToMenuSafely() {
    if (currentStateName().startsWith("menu")) return true;
    return stateMachine->process_event(ReturnToMenu{}) &&
           currentStateName().startsWith("menu");
}

bool selectMenuTarget(Menu target) {
    if (!returnToMenuSafely()) return false;
    // A play mode entered by a RAD BLE target starts at Bluetooth speed 0
    // when the controller has said the knob is not the speed limit, like the
    // legacy go: commands (OSSM::ble_click). The flag is up only for this
    // press: the preflight guard and the mode's reset both run inside it.
    const bool playMode = target == Menu::StrokeEngine || target == Menu::WarmUp ||
                          target == Menu::SimplePenetration || target == Menu::Streaming;
    bleState.startingUnderBluetoothSpeed =
        playMode && guard_logic::startsUnderBluetoothSpeed(true, USE_SPEED_KNOB_AS_LIMIT);
    const bool entered = pressMenuEntryForRemote(target);
    bleState.startingUnderBluetoothSpeed = false;
    return entered;
}

void requestRestartTask(void*) {
    vTaskDelay(pdMS_TO_TICKS(500));
    // Also restarts from the error page, where no menu can be reached.
    if (ossm != nullptr) ossm->triggerMenuActionFromBle(Menu::Restart);
    vTaskDelete(nullptr);
}

void requestNetworkOtaTask(void*) {
    vTaskDelay(pdMS_TO_TICKS(500));
    if (stateMachine != nullptr) {
        stateMachine->process_event(ReturnToMenu{});
        vTaskDelay(pdMS_TO_TICKS(20));
        // The state was checked when the request arrived, half a second ago.
        // A press means "open the update page" only in the menu.
        if (currentStateName() == "menu.idle") {
            pressMenuEntryForRemote(Menu::UpdateOSSM);
        } else {
            Serial.println("[RAD BLE][OSSM] network OTA request dropped: not in the menu");
        }
    }
    vTaskDelete(nullptr);
}

radble::Result settingValue(const String& path) {
    JsonDocument document;
    if (path == "motion.speed")
        document["value"] = settings.speed;
    else if (path == "motion.stroke")
        document["value"] = settings.stroke;
    else if (path == "motion.depth")
        document["value"] = settings.depth;
    else if (path == "motion.sensation")
        document["value"] = settings.sensation;
    else if (path == "motion.buffer")
        document["value"] = settings.buffer;
    else if (path == "motion.forceLimit") {
        const auto force = forceLimit::status();
        document["value"] = force.percent;
        document["available"] = force.available;
        document["load"] = forceLimit::loadPercent();
        document["ceilingAmps"] = force.ceilingAmps;
        document["motorAmps"] = force.amps;
        document["speedScale"] = force.speedScale;
        document["yields"] = force.yields;
        // Enforced by the servo's own output cap (services/forceLimit.h).
        document["inMotor"] = force.inMotor;
        document["capPercent"] = force.capPercent;
        document["ownCapPercent"] = force.ownCapPercent;
        document["floorPercent"] = force.floorPercent;
        document["pressing"] = force.pressing;
        document["lagMm"] = force.lagMm;
        document["holds"] = force.holds;
        document["capWrites"] = force.capWrites;
        document["capFailures"] = force.capFailures;
    }
    else if (path == "motion.pattern")
        document["value"] = static_cast<int>(settings.pattern);
    else if (path == "motion.speedBle") {
        document["available"] = settings.speedBLE.has_value();
        if (settings.speedBLE.has_value()) document["value"] = *settings.speedBLE;
    } else if (path == "setting.speedKnobAsLimit")
        document["value"] = USE_SPEED_KNOB_AS_LIMIT;
    else if (path == "setting.latencyCompensation")
        document["value"] = USE_LATENCY_COMPENSATION;
    else if (path == "setting.displayMetric")
        document["value"] = UserConfig::displayMetric;
    else if (path == "setting.afterHomingPosition")
        document["value"] = UserConfig::afterHomingPositionMm.load();
    else if (path == "setting.mqttPublishFrequency")
        document["value"] = UserConfig::mqttPublishFrequencyHz;
    else if (path == "device.name") {
        Preferences preferences;
        preferences.begin("UserConfig", true);
        document["value"] = preferences.isKey("DeviceName")
                                ? preferences.getString("DeviceName", "OSSM")
                                : String("OSSM");
        preferences.end();
    } else if (path == "device.firmwareProvenance") {
        const auto snapshot = firmware::provenance::runningSnapshot(
            FIRMWARE_TRACK, "ossm", VERSION, FIRMWARE_BUILD_SHA);
        document["origin"] = snapshot.origin;
        document["keyId"] = snapshot.keyId;
        document["provenanceId"] = snapshot.provenanceId;
        document["imageSha256"] = snapshot.imageSha256;
        document["compactJws"] = snapshot.token;
    }
    else
        return radble::Result::failure("unknown_path", "Unknown setting path");
    document["path"] = path;
    String output;
    serializeJson(document, output);
    return radble::Result::success(output);
}

radble::Result patternLibrary(JsonObjectConst request) {
    const auto catalog = streaming::getPatternCatalog();
    JsonDocument status;
    if (!streaming::writePatternCatalog(status, request, catalog))
        return radble::Result::failure("invalid_value", "Expected an optional slot from 0 to 3");
    String output;
    serializeJson(status, output);
    return radble::Result::success(output);
}

radble::Result patternStatus() {
    JsonDocument status;
    streaming::writePatternStatus(status, streaming::drawnPatternStatus(),
                                  Pins::Remote::hasSpeedKnob, streaming::hasSavedPattern());
    String output;
    serializeJson(status, output);
    return radble::Result::success(output);
}

radble::Result tooDense() {
    return radble::Result::failure("too_dense", "Effects are closer together than this OSSM can play");
}

std::mutex uploadLock;
streaming::PatternModifierUpload modifierUpload;

void discardModifierUpload() {
    std::lock_guard<std::mutex> guard(uploadLock);
    modifierUpload.clear();
}

radble::Result handlePatternCommand(const String &operation, JsonObjectConst args, uint32_t lease) {
    using namespace streaming;
    const auto connection = radBleServer.currentRequestConnection();
    if (operation == "pattern.modifiers") {
        std::lock_guard<std::mutex> guard(uploadLock);
        bool outOfMemory = false;
        const unsigned count = modifierUpload.append(connection, lease, args, &outOfMemory);
        if (outOfMemory) return radble::Result::failure("busy", "Insufficient memory for modifier chunk");
        if (!count) return radble::Result::failure("invalid_value", "Invalid or overlapping modifier chunk");
        return radble::Result::success(String("{\"count\":") + count + "}");
    }
    if (operation == "pattern.stop") {
        requestDrawnPatternStop();
        discardModifierUpload();
        return patternStatus();
    }
    if (operation == "pattern.keepalive") {
        if (!renewBlePattern(radBleServer.currentRequestConnection()))
            return radble::Result::failure("not_playing", "Pattern playback has stopped");
        return patternStatus();
    }
    const bool modified = operation == "pattern.playModified" || operation == "pattern.saveModified";
    const bool save = operation == "pattern.save" || operation == "pattern.saveModified";
    const bool select = operation == "pattern.select";
    if (!save && !select && !modified && operation != "pattern.play")
        return radble::Result::failure("unsupported", "Unknown pattern command");
    int slot = selectedPatternSlot;
    if (args["slot"].is<JsonVariantConst>()) {
        if (!args["slot"].is<uint8_t>() || args["slot"].as<unsigned>() >= patternSlotCount)
            return radble::Result::failure("invalid_value", "Expected a slot from 0 to 3");
        slot = args["slot"].as<int>();
    }
    if (select) {
        if (slot == selectedPatternSlot || args.size() != 1)
            return radble::Result::failure("invalid_value", "Select requires a slot");
        if (!getPatternCatalog().slots[slot].periodMs)
            return radble::Result::failure("not_found", "This pattern slot is empty");
        bool written = false;
        if (!stateMachine->process_event(SelectPattern{slot, written}))
            return radble::Result::failure("invalid_state", "Return to the menu to select a pattern");
        if (!written) return radble::Result::failure("save_failed", "Could not select this pattern");
        return patternStatus();
    }
    SavedPattern value;
    std::unique_ptr<drawn_pattern::Modifiers> effects;
    if (!modified && !save && (args.size() == 0 || (args.size() == 1 && slot != selectedPatternSlot))) {
        const auto status = drawnPatternStartStatus(getMotorSafetyStatus().controlRevision);
        if (status == PatternStart::NoTravel)
            return radble::Result::failure("limits_zero", "Choose a nonzero travel range with Depth and Stroke");
        if (status == PatternStart::Busy)
            return radble::Result::failure("busy", "Stop the current motion before playing a stored pattern");
        if (status != PatternStart::Accepted)
            return radble::Result::failure("not_ready", "Enter Streaming with a homed device and a ready motor");
        effects.reset(new (std::nothrow) drawn_pattern::Modifiers);
        if (!effects) return radble::Result::failure("busy", "Insufficient memory to read the slot");
        if (!getSavedPattern(value, slot, effects.get()))
            return radble::Result::failure("not_found", "No pattern saved in this slot");
    } else {
        const bool named = slot != selectedPatternSlot;
        const size_t fieldCount = (named ? 4u : 2u) + (modified ? 2u : 0u);
        if ((named && !save) || args.size() != fieldCount || !readPatternSamples(args, value))
            return radble::Result::failure("invalid_value", "Expected samples, period and optional named destination");
    }
    if (modified) {
        std::lock_guard<std::mutex> guard(uploadLock);
        effects = modifierUpload.take(connection, lease, args);
        if (!effects)
            return radble::Result::failure("invalid_value", "Upload the complete modifier set for this pattern");
    }
    const auto &markers = effects ? *effects : drawn_pattern::noModifiers();
    if (!drawn_pattern::effectsSpaced(markers)) return tooDense();
    if (save) {
        const auto name = slot == selectedPatternSlot ? JsonString{} : args["name"].as<JsonString>();
        if (slot != selectedPatternSlot && (name.isNull() || !validPatternName(name.c_str(), name.size())))
            return radble::Result::failure("invalid_value", "Expected a 1..24 byte UTF-8 pattern name");
        bool written = false;
        if (!stateMachine->process_event(SavePattern{value, written, slot, name.c_str(), name.size(), markers}))
            return radble::Result::failure("invalid_state", "Return to the menu to save a pattern");
        if (!written)
            return radble::Result::failure("save_failed", "The OSSM could not save the pattern");
        return patternStatus();
    }
    const auto started = startBlePattern(radBleServer.currentRequestConnection(),
                                         value.samples, value.length, value.periodMs, value.format(), std::move(effects));
    if (started == PatternStart::Accepted) return patternStatus();
    if (started == PatternStart::NoTravel)
        return radble::Result::failure("limits_zero", "Choose a nonzero travel range with Depth and Stroke");
    if (started == PatternStart::Busy)
        return radble::Result::failure("busy", "Stop the current pattern before playing another");
    if (started == PatternStart::MarkerMemory)
        return radble::Result::failure("resource_exhausted", "Insufficient memory for pattern markers");
    if (started == PatternStart::PlannerMemory)
        return radble::Result::failure("resource_exhausted", "Insufficient memory for pattern planner");
    if (started == PatternStart::QueueMemory)
        return radble::Result::failure("resource_exhausted", "Insufficient memory for pattern queue");
    if (started == PatternStart::WorkerMemory)
        return radble::Result::failure("resource_exhausted", "Insufficient memory for pattern worker");
    if (started == PatternStart::TooDense) return tooDense();
    if (started == PatternStart::Invalid)
        return radble::Result::failure("invalid_value", "Invalid pattern");
    return radble::Result::failure("not_ready", "Enter Streaming with a homed device and a ready motor");
}

radble::Result handleCommandOnServerTask(JsonObjectConst request) {
    if (ossm == nullptr || stateMachine == nullptr)
        return radble::Result::failure("not_ready", "OSSM is still starting");

    const String operation = request["op"] | "";
    const String path = request["path"] | "";
    const JsonObjectConst args = request["args"].as<JsonObjectConst>();

    if (operation == "sensor.read" && path == "pattern.modifiers") {
        JsonDocument capabilities;
        streaming::addModifierCapabilities(capabilities);
        String output;
        serializeJson(capabilities, output);
        return radble::Result::success(output);
    }
    if (operation == "sensor.read" && path == "pattern.library") return patternLibrary(request);
    if (operation == "sensor.read" && path == "pattern.speed") {
        JsonDocument status;
        streaming::writePatternSpeed(status, streaming::drawnPatternStatus().speed);
        String output;
        serializeJson(status, output);
        return radble::Result::success(output);
    }
    if (operation == "sensor.read" && path == "pattern.play") return patternStatus();
    if (operation.startsWith("pattern.")) {
        if (!request["args"].is<JsonObjectConst>() && operation == "pattern.play")
            return radble::Result::failure("invalid_value", "Use an empty object to replay the saved pattern");
        return handlePatternCommand(operation, args, request["lease"] | 0U);
    }

    if (operation == "ota.start" && String(args["transport"] | "") == "wifi") {
        if (WiFi.status() != WL_CONNECTED)
            return radble::Result::failure("network_failed", "Wi-Fi is disconnected");
        JsonDocument current;
        deserializeJson(current, ossm->getCurrentState());
        const String state = current["state"] | "";
        const bool canReturnToMenu =
            state == "menu.idle" || state.startsWith("simplePenetration") ||
            state.startsWith("strokeEngine") || state.startsWith("streaming");
        if (!canReturnToMenu)
            return radble::Result::failure(
                "invalid_state", "OSSM is not ready to enter network OTA");
        if (xTaskCreate(requestNetworkOtaTask, "rad-net-ota", 2048, nullptr, 1,
                        nullptr) != pdPASS)
            return radble::Result::failure("busy", "Could not schedule network OTA");
        return radble::Result::success(R"({"transport":"wifi","requested":true})");
    }

    if (operation == "setting.read") return settingValue(path);

    if (operation == "sensor.read") {
        JsonDocument document;
        document["path"] = path;
        if (path.startsWith("analog.expansion")) {
            const int index = path.substring(strlen("analog.expansion")).toInt();
            const int pins[] = {Pins::GPIO::pin1, Pins::GPIO::pin2,
                                Pins::GPIO::pin3, Pins::GPIO::pin4};
            if (index >= 1 && index <= 4 && motor::reservesPin(pins[index - 1]))
                return radble::Result::failure("pin_reserved", "GPIO is reserved for RS485");
        }
        if (path == "analog.speedKnob")
            document["value"] = Pins::Remote::hasSpeedKnob
                                    ? analogRead(Pins::Remote::speedPotPin)
                                    : 0;
        else if (path == "analog.speedKnobPercent")
            document["value"] =
                Pins::Remote::hasSpeedKnob
                    ? analogRead(Pins::Remote::speedPotPin) * 100.0f / 4095.0f
                    : 0.0f;
        else if (path == "analog.motorCurrent")
            document["value"] = analogRead(Pins::Driver::currentSensorPin);
        else if (path == "analog.motorCurrentFiltered")
            document["value"] =
                analogRead(Pins::Driver::currentSensorPin) -
                calibration.currentSensorOffset;
        else if (path == "motor.currentAmps" || path == "motor.voltageVolts") {
            float value;
            const bool valid = path == "motor.currentAmps"
                                   ? readMotorCurrentAmps(value)
                                   : readMotorVoltageVolts(value);
            if (!valid)
                return radble::Result::failure("unavailable", "Fresh RS485 motor telemetry is unavailable");
            document["value"] = value;
            document["source"] = "rs485";
        }
        else if (path == "motor.hat") {
            document["value"] = motor::hasHat();
            document["detected"] = motor::hasHat();
            // yes / no / checking / off, as the serial `hat` record reports it.
            const auto presence = getOssmHatPresence();
            document["installed"] = ossm_hat_presence::installedName(presence.presence);
            if (const char *bus = ossm_hat_presence::busName(presence.bus))
                document["busMode"] = bus;
            document["mode"] = ossm_hat_mode::name(ossmHatBootMode());
            document["serialCapable"] = bool(OSSM_HAT_SERIAL_BACKEND);
#if OSSM_HAT_SERIAL_BACKEND
            const auto hat = getOssmHatStatus();
            document["fresh"] = hat.fresh;
            document["passive"] = hat.passive;
            document["baudRate"] = hat.baudRate;
            document["ageMs"] = hat.ageMs;
            document["sampleRateHz"] = hat.sampleRateHz;
            document["positionSource"] = motorPositionUsesRs485() ? "rs485" : "stepper";
            OssmHatTelemetry sample;
            if (readOssmHatTelemetry(sample)) {
                document["encoderCounts"] = sample.positionCounts;
                document["currentAmps"] = sample.currentAmps;
                document["voltageVolts"] = sample.voltageVolts;
                document["alarm"] = sample.alarm;
            }
#else
            const float volts = motor::getVoltage();
            document["fresh"] = motor::hasHat() && std::isfinite(volts);
            document["positionSource"] = motorPositionUsesRs485() ? "rs485" : "stepper";
            document["currentAmps"] = motor::hasHat() ? motor::getCurrent() : NAN;
            document["voltageVolts"] = volts;
            document["alarm"] = motor::getAlarm();
#endif
        }
        else if (path == "motor.guard") {
            const auto safety = getMotorSafetyStatus();
            document["required"] = safety.required;
            document["ready"] = safety.ready;
            document["armed"] = safety.armed;
            document["latched"] = safety.latched;
            document["fault"] = safety.fault;
            document["outputDisabled"] = safety.outputDisableVerified;
            document["stoppedVerified"] = safety.stoppedVerified;
            document["boundsValid"] = safety.boundsValid;
            document["activeMaster"] = safety.activeMaster;
            document["contacts"] = safety.contacts;
            document["observedHz"] = safety.observedHz;
            document["sampleAgeMs"] = safety.sampleAgeMs;
        } else if (path == "motor.guardFault") {
            const auto detail = getMotorSafetyFaultInfo();
            document["available"] = detail.available;
            if (detail.available) {
                document["decisionAtMs"] = detail.decisionAtMs;
                document["sampleAtMs"] = detail.sampleAtMs;
                document["sequence"] = detail.sequence;
                document["gapMs"] = detail.gapMs;
                document["ageMs"] = detail.ageMs;
                document["continuity"] = detail.continuity;
                document["encoderCounts"] = detail.encoderCounts;
                document["deltaCounts"] = detail.deltaCounts;
                if (detail.progressFault) {
                    document["motionExpected"] = detail.motionExpected;
                    document["dir"] = detail.direction;
                    document["progressMs"] = detail.progressMs;
                    document["graceMs"] = detail.graceMs;
                } else {
                    document["instantMmS"] = detail.instantaneousMmS;
                    document["windowMmS"] = detail.windowMmS;
                    document["windowMs"] = detail.windowMs;
                }
            }
        } else if (path == "motor.guardControl") {
            const auto safety = getMotorSafetyStatus();
            document["reason"] = motorSafetyReason();
            document["lowerStopCounts"] = safety.lowerStopCounts;
            document["upperStopCounts"] = safety.upperStopCounts;
            document["rs485StopVerified"] = getOssmHatEmergencyStopStatus().verified;
            const auto position = getOssmHatPositionStatus();
            document["prepareRequested"] = position.requested;
            document["prepareComplete"] = position.prepared || position.faulted;
            document["prepareVerified"] = position.prepared && !position.faulted;
            OssmHatControlSnapshot controls;
            if (readOssmHatControlSnapshot(controls)) {
                document["modbusEnable"] = controls.modbusEnable;
                document["serialOutputSetting"] = controls.outputEnable;
            }
        } else if (path == "motor.driveSafety") {
            const auto safety = getMotorSerialSafetyStatus();
            document["serialSelected"] = safety.selected;
            document["hardwareStopVerified"] = safety.hardwareStopVerified;
            document["gpioStopVerified"] = safety.gpioStopVerified;
            document["uartTimerStopVerified"] = safety.uartTimerStopVerified;
            document["stopMethod"] = safety.externalGuard ? "external-guard" :
                safety.uartTimerStopVerified ? "uart-timer" :
                safety.gpioStopVerified ? "gpio-ena" : "unqualified";
            document["prepared"] = safety.prepared;
            document["enabled"] = safety.enabled;
            document["preparing"] = safety.preparing;
            document["maximumSpeedRpm"] = safety.maximumSpeedRpm;
            document["accelerationRpmPerSec"] = safety.accelerationRpmPerSec;
        } else if (path == "motor.drive") {
            const auto drive = getMotorMotionStatus();
            document["backend"] = drive.serial ? "rs485-absolute" : "step-dir";
            document["frameReady"] = drive.frameReady;
            document["moving"] = drive.moving;
            document["pending"] = drive.pending;
            document["requestedStepsPerSecond"] = drive.requestedStepsPerSecond;
            document["requestedAcceleration"] = drive.requestedAcceleration;
            document["maximumSpeedRpm"] = drive.maximumSpeedRpm;
            document["accelerationRpmPerSecond"] = drive.accelerationRpmPerSecond;
            document["commandTarget"] = drive.commandTarget;
            document["followingLimitMm"] = drive.followingLimitMm;
        } else if (path == "motor.serial") {
            const auto position = getOssmHatPositionStatus();
            document["session"] = position.session;
            document["prepared"] = position.prepared;
            document["enabled"] = position.enabled;
            document["pending"] = position.pending;
            document["fault"] = static_cast<uint8_t>(position.fault);
            document["queuedId"] = position.queuedRequestId;
            document["acknowledgedId"] = position.acknowledgedRequestId;
            document["targetCounts"] = position.targetCounts;
            document["acknowledgedTargetCounts"] = position.acknowledgedTargetCounts;
            document["acknowledgedAtMs"] = position.acknowledgedAtMs;
            document["replyAvailable"] = position.vendorReplyAvailable;
            document["replyValue"] = position.vendorReplyValue;
            document["replyAtMs"] = position.vendorReplyAtMs;
        } else if (path == "motor.serialTx") {
            const auto tx = getOssmHatTxAudit();
            document["controlWrites"] = tx.controlWrites;
            document["absoluteTargets"] = tx.absoluteTargets;
            document["outputEnables"] = tx.outputEnables;
            document["outputDisables"] = tx.outputDisables;
            document["setupWrites"] = tx.setupWrites;
            document["outputCapWrites"] = tx.outputCapWrites;
            document["modeWrites"] = tx.modeWrites;
            document["lastType"] = static_cast<uint8_t>(tx.lastType);
            document["lastFunction"] = tx.lastFunction;
            document["lastRegister"] = tx.lastRegister;
            document["lastValue"] = tx.lastValue;
            document["lastAtMs"] = tx.lastAtMs;
            document["lastCompleteFrame"] = tx.lastCompleteFrame;
        } else if (path == "motor.serialProbe") {
            const auto probe = getMotorSerialInterlockProbeStatus();
            document["phase"] = static_cast<uint8_t>(probe.phase);
            document["failure"] = static_cast<uint8_t>(probe.failure);
            document["active"] = probe.active;
            document["finished"] = probe.finished;
            document["passed"] = probe.passed;
            document["gpioStopProven"] = probe.gpioStopProven;
            document["serialDisabled"] = probe.serialDisabled;
            document["finalQuiet"] = probe.finalQuiet;
            document["positiveIntervals"] = probe.positiveIntervals;
            document["gpioQuietSamples"] = probe.gpioQuietSamples;
            document["finalQuietSamples"] = probe.finalQuietSamples;
            document["originCounts"] = probe.originCounts;
            document["targetCounts"] = probe.targetCounts;
            document["lastCounts"] = probe.lastCounts;
            document["startedAtMs"] = probe.startedAtMs;
            document["gpioCutAtMs"] = probe.gpioCutAtMs;
        } else if (path == "motor.serialTimerProbe" || path == "motor.serialEmergency") {
            if (!args["page"].isNull() && !args["page"].is<int>())
                return radble::Result::failure("invalid_value", "An integer sensor page is required");
            const int page = args["page"] | 0;
            const bool valid = path == "motor.serialTimerProbe" ?
                serial_stop_diagnostics::timerProbePage(document, page, getMotorSerialTimerProbeStatus()) :
                serial_stop_diagnostics::emergencyPage(document, page, getOssmHatEmergencyStatus());
            if (!valid)
                return radble::Result::failure("invalid_value", "Unknown sensor page");
        }
        else if (path == "motion.homed")
            document["value"] = calibration.isHomed;
        else if (path == "motion.position")
            document["value"] = motor::getPositionMm();
        else if (path == "motor.voltage")
            document["value"] = motor::getVoltage();
        else if (path == "motion.currentOffset")
            document["value"] = calibration.currentSensorOffset;
        else if (path == "motion.measuredStroke")
            document["value"] = calibration.measuredStrokeSteps;
        else if (path == "motion.targetPosition")
            document["value"] = motion.targetPosition;
        else if (path == "motion.targetTime")
            document["value"] = motion.targetTime;
        else if (path == "session.strokeCount")
            document["value"] = session.strokeCount;
        else if (path == "session.distance")
            document["value"] = session.distanceMeters;
        else if (path == "button.emergencyStop")
            document["value"] = digitalRead(Pins::Driver::stopPin) == LOW;
        else if (path == "button.limit")
            document["value"] = digitalRead(Pins::Driver::limitSwitchPin) == LOW;
        else if (path == "analog.expansion1" &&
                 !motor::reservesPin(Pins::GPIO::pin1))
            document["value"] = analogRead(Pins::GPIO::pin1);
        else if (path == "analog.expansion2" &&
                 !motor::reservesPin(Pins::GPIO::pin2))
            document["value"] = analogRead(Pins::GPIO::pin2);
        else if (path == "analog.expansion3" &&
                 !motor::reservesPin(Pins::GPIO::pin3))
            document["value"] = analogRead(Pins::GPIO::pin3);
        else if (path == "analog.expansion4" &&
                 !motor::reservesPin(Pins::GPIO::pin4))
            document["value"] = analogRead(Pins::GPIO::pin4);
        else if (path == "button.enter")
            document["value"] =
                digitalRead(Pins::Remote::encoderSwitch) == LOW;
        else if (path == "encoder.main")
            document["value"] = encoder.readEncoder();
        else if (path == "connectivity.bleConnections")
            document["value"] = pServer == nullptr ? 0 : pServer->getConnectedCount();
        else if (path == "connectivity.wifi") {
            const bool connected = WiFi.status() == WL_CONNECTED;
            document["connected"] = connected;
            if (connected) {
                document["rssi"] = WiFi.RSSI();
                document["ip"] = WiFi.localIP().toString();
            }
        }
        else
            return radble::Result::failure("unknown_path", "Unknown sensor path");
        String output;
        serializeJson(document, output);
        return radble::Result::success(output);
    }

    if (operation == "setting.write") {
        if (path.startsWith("analog.expansion")) {
            const int index = path.substring(strlen("analog.expansion")).toInt();
            const int pins[] = {Pins::GPIO::pin1, Pins::GPIO::pin2,
                                Pins::GPIO::pin3, Pins::GPIO::pin4};
            if (index < 1 || index > 4)
                return radble::Result::failure("unknown_path",
                                               "Unknown expansion GPIO");
            if (motor::reservesPin(pins[index - 1]))
                return radble::Result::failure("busy",
                                               "The OSSM HAT uses this GPIO");
            const String mode = args["mode"] | "output";
            if (mode == "input") {
                pinMode(pins[index - 1], INPUT);
            } else if (mode == "inputPullup") {
                pinMode(pins[index - 1], INPUT_PULLUP);
            } else if (mode == "output") {
                if (!args["value"].is<bool>() && !args["value"].is<int>())
                    return radble::Result::failure(
                        "invalid_value", "GPIO output value must be boolean");
                pinMode(pins[index - 1], OUTPUT);
                digitalWrite(pins[index - 1], (args["value"] | 0) ? HIGH : LOW);
            } else {
                return radble::Result::failure("invalid_value",
                                               "GPIO mode is invalid");
            }
            return radble::Result::success(
                "{\"mode\":\"" + mode + "\",\"value\":" +
                String(digitalRead(pins[index - 1])) + "}");
        }
        if (path == "setting.speedKnobAsLimit") {
            if (!args["value"].is<bool>())
                return radble::Result::failure("invalid_value",
                                               "A boolean value is required");
            USE_SPEED_KNOB_AS_LIMIT = args["value"] | false;
            return settingValue(path);
        }
        if (path == "setting.latencyCompensation") {
            if (!args["value"].is<bool>())
                return radble::Result::failure("invalid_value",
                                               "A boolean value is required");
            USE_LATENCY_COMPENSATION = args["value"] | false;
            return settingValue(path);
        }
        if (path == "setting.displayMetric") {
            if (!args["value"].is<bool>())
                return radble::Result::failure("invalid_value",
                                               "A boolean value is required");
            UserConfig::displayMetric = args["value"] | true;
            return settingValue(path);
        }
        if (path == "setting.afterHomingPosition") {
            if (!args["value"].is<float>())
                return radble::Result::failure("invalid_value",
                                               "A numeric home position is required");
            const float value = args["value"] | -1.0f;
            if (!std::isfinite(value) || value < 0.0f || value > 100.0f)
                return radble::Result::failure("invalid_value",
                                               "Home position must be 0..100 mm");
            UserConfig::afterHomingPositionMm.store(value);
            return settingValue(path);
        }
        if (path == "setting.mqttPublishFrequency") {
            if (!args["value"].is<float>())
                return radble::Result::failure("invalid_value",
                                               "A numeric MQTT frequency is required");
            const float value = args["value"] | 0.0f;
            if (value < 1.0f || value > 100.0f)
                return radble::Result::failure("invalid_value",
                                               "MQTT frequency must be 1..100 Hz");
            UserConfig::mqttPublishFrequencyHz = value;
            return settingValue(path);
        }
        switch (motion_link::dispatchLeasedSpeed(path.c_str(), args["value"],
                    radBleServer.currentRequestConnection(), setLeasedBleSpeed)) {
            case motion_link::SpeedWrite::Applied: return settingValue(path);
            case motion_link::SpeedWrite::Invalid:
                return radble::Result::failure("invalid_value", "Speed must be a valid 0..100 percentage");
            case motion_link::SpeedWrite::Disconnected:
                return radble::Result::failure("disconnected", "Speed controller disconnected");
            case motion_link::SpeedWrite::Unhandled: break;
        }
        if (path == "device.name") {
            if (!args["value"].is<const char*>())
                return radble::Result::failure("invalid_value",
                                               "A device name string is required");
            String value = args["value"] | "";
            value.trim();
            if (value.isEmpty() || value.length() > 8)
                return radble::Result::failure("invalid_value",
                                               "Device name must be 1..8 characters");
            Preferences preferences;
            preferences.begin("UserConfig", false);
            const bool stored = preferences.putString("DeviceName", value) > 0;
            preferences.end();
            if (!stored)
                return radble::Result::failure("storage_failed",
                                               "Could not store device name");
            return settingValue(path);
        }
        if (!args["value"].is<int>())
            return radble::Result::failure("invalid_value", "Integer value required");
        int value = args["value"].as<int>();
        String command;
        if (path == "motion.pattern") {
            if (value < 0 || value > 6)
                return radble::Result::failure("invalid_value", "Pattern must be 0..6");
            command = "set:pattern:" + String(value);
        } else {
            if (value < 0 || value > 100)
                return radble::Result::failure("invalid_value", "Value must be 0..100");
            if (path == "motion.stroke") command = "set:stroke:" + String(value);
            else if (path == "motion.depth") command = "set:depth:" + String(value);
            else if (path == "motion.sensation") {
                if (!setLeasedBleSensation(radBleServer.currentRequestConnection(), value))
                    return radble::Result::failure("disconnected", "Sensation controller disconnected");
                return settingValue(path);
            }
            else if (path == "motion.buffer") command = "set:buffer:" + String(value);
            else if (path == "motion.forceLimit") command = "set:force:" + String(value);
            else return radble::Result::failure("unknown_path", "Unknown setting path");
        }
        noteBleMotionCommand(radBleServer.currentRequestConnection(),
                             command.c_str());
        ossm->ble_click(command);
        Serial.printf("[RAD BLE][OSSM] applied %s\n", command.c_str());
        return settingValue(path);
    }

    if (operation == "input.emit" || operation == "event.emit") {
        const String event = args["event"] | "click";
        bool handled = false;
        if (path == "button.enter") {
            if (event == "click")
                handled = stateMachine->process_event(ButtonPress{});
            else if (event == "double")
                handled = stateMachine->process_event(DoublePress{});
            else if (event == "long")
                handled = stateMachine->process_event(LongPress{});
            else
                return radble::Result::failure("invalid_value",
                                               "Unknown button event");
        } else if (operation == "event.emit" && path == "event.returnToMenu")
            handled = stateMachine->process_event(ReturnToMenu{});
        else if (operation == "event.emit" && path == "event.done")
            handled = stateMachine->process_event(Done{});
        else if (operation == "event.emit" && path == "event.error")
            handled = stateMachine->process_event(Error{});
        else if (operation == "event.emit" && path == "event.home")
            handled = stateMachine->process_event(Home{});
        else if (operation == "event.emit" && path == "event.emergencyStop")
            handled = stateMachine->process_event(EmergencyStop{});
        else if (operation == "event.emit" && path == "event.updateUnavailable")
            handled = stateMachine->process_event(UpdateUnavailable{});
        else
            return radble::Result::failure("unknown_path", "Unknown event path");
        if (!handled)
            return radble::Result::failure(
                "guard_rejected", "The current state rejected this event");
        Serial.printf("[RAD BLE][OSSM] input %s %s\n", path.c_str(), event.c_str());
        return radble::Result::success();
    }

    if (operation == "target.set") {
        const String state = currentStateName();
        bool handled = false;
        bool deferred = false;
        const std::string stateName = state.c_str();
        if (path == "target.menu") {
            // Homing ends in the menu by itself; a menu request must not
            // cancel it and leave the machine unhomed.
            if (remote_request::menuRequest(stateName) ==
                remote_request::MenuRequest::AfterHoming) {
                deferred = true;
                handled = true;
            } else {
                handled = returnToMenuSafely();
            }
        } else if (path == "target.simplePenetration" ||
                   path == "target.strokeEngine" ||
                   path == "target.streaming") {
            const Menu target = path == "target.simplePenetration"
                                    ? Menu::SimplePenetration
                                : path == "target.strokeEngine"
                                    ? Menu::StrokeEngine
                                    : Menu::Streaming;
            const String targetState = path.substring(strlen("target."));
            noteBleMotionCommand(radBleServer.currentRequestConnection(),
                                 std::string("go:") + targetState.c_str());
            if (state.startsWith(targetState)) {
                handled = true;
            } else if (remote_request::isHoming(stateName)) {
                menuState.currentOption = target;
                deferred = true;
                handled = true;
            } else {
                handled = selectMenuTarget(target);
            }
        } else if (path == "target.warmUp") {
            // Stroke Engine's states with a force ceiling. Refused without
            // an OSSM HAT. Always goes through the menu, so a running
            // Stroke Engine session restarts as Warm Up with its gentle
            // starting ceiling instead of keeping "off".
            if (!forceLimit::available())
                return radble::Result::failure("unavailable", "Warm Up Mode needs an OSSM HAT");
            noteBleMotionCommand(radBleServer.currentRequestConnection(), "go:warmUp");
            if (remote_request::isHoming(stateName)) {
                menuState.currentOption = Menu::WarmUp;
                deferred = true;
                handled = true;
            } else {
                handled = selectMenuTarget(Menu::WarmUp);
            }
        } else if (path == "target.pairing" || path == "target.wifi" ||
                   path == "target.update" || path == "target.help") {
            // Opening a menu page leaves the current one, which would
            // cancel a homing run.
            if (!remote_request::menuActionAllowed(stateName, false))
                return radble::Result::failure(
                    "invalid_state", "Not available while homing or on the error page");
            handled = selectMenuTarget(path == "target.pairing"  ? Menu::Pairing
                                       : path == "target.wifi"   ? Menu::WiFiSetup
                                       : path == "target.update" ? Menu::UpdateOSSM
                                                                 : Menu::Help);
        } else if (path == "target.restart") {
            // Restart is a recovery action and must remain available when
            // homing cannot complete because motor power is absent.
            handled = xTaskCreate(requestRestartTask, "rad-restart", 4096,
                                  nullptr, 1, nullptr) == pdPASS;
        } else if (path == "target.home") {
            handled = stateMachine->process_event(Home{});
        } else if (path == "target.guardReset") {
            if (!(args["reviewed"] | false))
                return radble::Result::failure("review_required", "Review the latched fault before resetting");
            if (!resetMotorSafetyAfterReview())
                return radble::Result::failure("not_ready", "Fresh stopped motor feedback is required");
            calibration.isHomed = false;
            stateMachine->process_event(MotorSafetyReviewed{});
            handled = true;
        } else if (path == "target.guardPrepare") {
            if (!(args["reviewed"] | false))
                return radble::Result::failure("review_required", "Explicit stopped-motor review is required");
            if (!prepareMotorSafetyExternalControlAfterReview())
                return radble::Result::failure("not_ready", "Unarmed, stationary, healthy motor feedback is required");
            return radble::Result::success(R"({"prepared":true,"enablesOutput":false,"backend":"rs485-absolute"})");
        } else if (path == "target.guardProbe") {
            if (!(args["reviewed"] | false) || !(args["positiveCorridorClear"] | false))
                return radble::Result::failure("review_required", "Review the stopped fixture and clear positive travel corridor first");
            if (!requestMotorSerialInterlockProbe(true))
                return radble::Result::failure("not_ready", "The one-shot serial stop probe requires fresh stopped feedback and an unarmed healthy guard");
            return radble::Result::success(R"({"requested":true,"maxTravelMm":0.5,"oneShot":true})");
        } else if (path == "target.guardTimerPreflight") {
            if (!(args["reviewed"] | false) || !args["cacheOff"].is<bool>())
                return radble::Result::failure("review_required", "Reviewed stopped feedback and an explicit cacheOff boolean are required");
            const bool cacheOff = args["cacheOff"].as<bool>();
            if (!requestMotorSerialTimerPreflight(true, cacheOff))
                return radble::Result::failure("not_ready", "The timer preflight requires verified output-off and physical quiet");
            return radble::Result::success(cacheOff ?
                R"({"requested":true,"cacheOff":true,"enablesOutput":false,"stopMethod":"uart-timer"})" :
                R"({"requested":true,"cacheOff":false,"enablesOutput":false,"stopMethod":"uart-timer"})");
        } else if (path == "target.guardTimerProbe") {
            if (!(args["reviewed"] | false) || !(args["positiveCorridorClear"] | false))
                return radble::Result::failure("review_required", "Review the stopped fixture and clear positive travel corridor first");
            if (!requestMotorSerialTimerProbe(true))
                return radble::Result::failure("not_ready", "Both timer preflights and fresh stopped feedback are required");
            return radble::Result::success(R"({"requested":true,"maxTravelMm":0.5,"oneShot":true,"stopMethod":"uart-timer"})");
        } else if (path == "target.emergencyStop") {
            // Always apply the stop, including when already in a menu.
            ossmEmergencyStop();
            disarmMotorSafety();
            calibration.isHomed = false;
            stateMachine->process_event(EmergencyStop{});
            // Apply the stop even if a latched error keeps its current UI.
            handled = true;
        } else if (path == "motion.position") {
            if (!args["value"].is<int>() ||
                (!args["durationMs"].isNull() &&
                 !args["durationMs"].is<int>()))
                return radble::Result::failure(
                    "invalid_value", "Position and duration must be integers");
            const int position = args["value"] | -1;
            const int duration = args["durationMs"] | 0;
            if (position < 0 || position > 100 || duration < 0 || duration > 60000)
                return radble::Result::failure("invalid_value", "Invalid position target");
            if (!state.startsWith("streaming"))
                return radble::Result::failure(
                    "invalid_state", "Position targets require streaming mode");
            noteBleMotionCommand(radBleServer.currentRequestConnection(), "stream:");
            ossm->ble_click("stream:" + String(position) + ":" + String(duration));
            handled = true;
        } else return radble::Result::failure("unknown_path", "Unknown target path");
        if (!handled)
            return radble::Result::failure(
                "guard_rejected", "The current state rejected this target");
        Serial.printf("[RAD BLE][OSSM] target %s\n", path.c_str());
        return radble::Result::success(deferred ? R"({"deferred":true})" : "{}");
    }

    if (operation == "encoder.set" || operation == "encoder.delta") {
        if (path != "encoder.main")
            return radble::Result::failure("unknown_path", "Unknown encoder path");
        if ((operation == "encoder.delta" && !args["delta"].is<int>()) ||
            (operation == "encoder.set" && !args["value"].is<int>()))
            return radble::Result::failure("invalid_value",
                                           "An integer encoder value is required");
        const int value = operation == "encoder.delta"
                              ? encoder.readEncoder() + (args["delta"] | 0)
                              : (args["value"] | -1);
        if (value < 0 || value > 100)
            return radble::Result::failure("invalid_value", "Encoder value must be 0..100");
        encoder.setEncoderValue(value);
        Serial.printf("[RAD BLE][OSSM] encoder=%d\n", value);
        return radble::Result::success("{\"value\":" + String(value) + "}");
    }

    if (operation == "indicator.set") {
        if (path != "indicator.status")
            return radble::Result::failure("unknown_path", "Unknown indicator path");
        if ((!args["r"].isNull() && !args["r"].is<int>()) ||
            (!args["g"].isNull() && !args["g"].is<int>()) ||
            (!args["b"].isNull() && !args["b"].is<int>()))
            return radble::Result::failure("invalid_value",
                                           "RGB values must be integers");
        const int red = args["r"] | 0;
        const int green = args["g"] | 0;
        const int blue = args["b"] | 0;
        if (red < 0 || red > 255 || green < 0 || green > 255 || blue < 0 ||
            blue > 255)
            return radble::Result::failure("invalid_value",
                                           "RGB values must be 0..255");
        setLEDColor(red, green, blue);
        Serial.printf("[RAD BLE][OSSM] indicator rgb(%d,%d,%d)\n", red, green, blue);
        return radble::Result::success();
    }

    return radble::Result::failure("unsupported", "Operation is not supported");
}

String snapshot(radble::Surface surface, void*) {
    if (ossm == nullptr) return R"({"state":"starting"})";
    JsonDocument document;
    switch (surface) {
        case radble::Surface::State: {
            // Keep the unsolicited state heartbeat and state.read response below
            // the smallest ATT payload observed on supported centrals. Detailed
            // motion values remain available through the motion.* resources.
            document["state"] = currentStateName();
            break;
        }
        case radble::Surface::Essential: {
            document["state"] = currentStateName();
            float volts;
            if (readMotorVoltageVolts(volts))
                document["powered"] = volts >= 20.0f;
            else if (ossmHatDetected())
                document["powered"] = nullptr;
            else
                document["powered"] = true;
            document["batteryPercent"] = nullptr;
            document["charging"] = nullptr;
            document["positionMm"] = motor::getPositionMm();
            document["sessionDistanceMeters"] = session.distanceMeters;
            document["sessionStrokeCount"] = session.strokeCount;
            // Only with an OSSM HAT, for a remote's force gauge: the live
            // reading and the Force Limit (100 = off), both 0-100 on one
            // scale.
            if (forceLimit::available()) {
                const auto force = forceLimit::status();
                document["forceLoad"] = forceLimit::loadPercent();
                document["forceLimit"] = force.percent;
            }
            break;
        }
        case radble::Surface::Button:
            document.add(JsonObject());
            document[0]["id"] = "enter";
            document[0]["pressed"] =
                digitalRead(Pins::Remote::encoderSwitch) == LOW;
            document.add(JsonObject());
            document[1]["id"] = "emergency_stop";
            document[1]["pressed"] = digitalRead(Pins::Driver::stopPin) == LOW;
            document.add(JsonObject());
            document[2]["id"] = "limit";
            document[2]["pressed"] =
                digitalRead(Pins::Driver::limitSwitchPin) == LOW;
            break;
        case radble::Surface::Encoder:
            document["id"] = "encoder";
            document["value"] = encoder.readEncoder();
            break;
        case radble::Surface::Analog:
            document["speedKnob"] = Pins::Remote::hasSpeedKnob
                                        ? analogRead(Pins::Remote::speedPotPin)
                                        : 0;
            document["speedKnobPercent"] =
                Pins::Remote::hasSpeedKnob
                    ? analogRead(Pins::Remote::speedPotPin) * 100.0f / 4095.0f
                    : 0.0f;
            document["motorCurrent"] =
                analogRead(Pins::Driver::currentSensorPin);
            document["motorCurrentFiltered"] =
                analogRead(Pins::Driver::currentSensorPin) -
                calibration.currentSensorOffset;
            if (!motor::reservesPin(Pins::GPIO::pin1))
                document["expansion1"] = analogRead(Pins::GPIO::pin1);
            else document["expansion1"] = nullptr;
            document["expansion2"] = analogRead(Pins::GPIO::pin2);
            if (!motor::reservesPin(Pins::GPIO::pin3))
                document["expansion3"] = analogRead(Pins::GPIO::pin3);
            else document["expansion3"] = nullptr;
            if (!motor::reservesPin(Pins::GPIO::pin4))
                document["expansion4"] = analogRead(Pins::GPIO::pin4);
            else document["expansion4"] = nullptr;
            {
                float value;
                if (readMotorCurrentAmps(value)) document["motorCurrentAmps"] = value;
                else document["motorCurrentAmps"] = nullptr;
                if (readMotorVoltageVolts(value)) document["motorVoltageVolts"] = value;
                else document["motorVoltageVolts"] = nullptr;
                document["hatDetected"] = motor::hasHat();
            }
            break;
        case radble::Surface::Motion: {
            const float positionMm = getMotorPositionMm();
            document["homed"] = calibration.isHomed;
            document["positionMm"] = positionMm;
            // positionMm follows the shared counter's current frame, so its
            // sign and origin change with the mode. These two do not.
            document["extensionMm"] = position_telemetry_logic::extensionMm(
                positionMm, stepperFrame == StepperFrame::StrokeEngine,
                Config::Advanced::strokeZeroOffsetMm);
            document["travelMm"] = std::fabs(calibration.measuredStrokeSteps) /
                                   Config::Driver::stepsPerMM;
            document["positionSource"] = motorPositionUsesRs485() ? "rs485" : "stepper";
            document["hat"] = motor::hasHat();
            document["motorCurrentAmps"] = motor::hasHat() ? motor::getCurrent() : NAN;
            document["motorVoltage"] = motor::getVoltage();
            document["speed"] = settings.speed;
            document["stroke"] = settings.stroke;
            document["depth"] = settings.depth;
            document["sensation"] = settings.sensation;
            document["buffer"] = settings.buffer;
            document["pattern"] = static_cast<int>(settings.pattern);
            document["targetPosition"] = motion.targetPosition;
            document["targetTimeMs"] = motion.targetTime;
            document["strokeCount"] = session.strokeCount;
            document["distanceMeters"] = session.distanceMeters;
            break;
        }
        case radble::Surface::Connectivity:
            document["wifi"] = WiFi.status() == WL_CONNECTED;
            document["rssi"] = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
            document["ip"] = WiFi.localIP().toString();
            document["ble"] = ossm->hasActiveBLE();
            break;
        case radble::Surface::Indicator:
            document["id"] = "led";
            document["r"] = leds[0].r;
            document["g"] = leds[0].g;
            document["b"] = leds[0].b;
            break;
        default:
            return "{}";
    }
    String output;
    serializeJson(document, output);
    return output;
}

// Staging and development builds route every log call through a wrapped
// log_printf (HIL observer, screen capture). Wi-Fi Setup and menu
// transitions over RAD BLE peaked at 12320 bytes on the rad-ble-v1 task on a
// staging build (Test Rig) with RAD BLE 1.2.0, just over the 12288-byte
// default. A bigger stack costs internal RAM that the staging TLS health
// check needs (14 and 16 KB both failed it). RAD BLE 1.2.1 keeps about
// 2.3 KB less of its own frames live under this handler, so the stack stays
// at the library default and these builds log each new low in the task's
// remaining stack after a request.
constexpr uint32_t kRadBleTaskStackBytes = 0;  // library default (12288)

// Each RAD BLE request queue entry holds one message (about 520 bytes of
// internal RAM), and there are two queues. With Bluetooth pairing the staging
// build on the Test Rig kept 26.1 KB of internal RAM free with MQTT up and only
// a 6.9 KB largest block while playing, under the rig's 8 KB floor; staging
// without pairing kept 30.5 KB. Eight entries each (the library default is 16)
// give back about 8 KB. The app and the Radar send one request at a time.
constexpr uint8_t kRadBleQueueDepth = 8;

// Direct OTA installs only signed releases (RAD BLE 2), and only of this
// hardware and track: V2 (16 MB) and V1 (4 MB) are published separately, and
// a production build cannot be moved to staging over Bluetooth. OSSM ALT has
// no published releases yet.
#if defined(OSSM_ALT)
constexpr const char* kOtaHardwareVariant = "alt";
#elif defined(CONFIG_ESPTOOLPY_FLASHSIZE_4MB)
constexpr const char* kOtaHardwareVariant = "v1";
#else
constexpr const char* kOtaHardwareVariant = "v2";
#endif
#if defined(VERSIONDEV)
constexpr const char* kOtaTrack = nullptr;  // either track
#else
constexpr const char* kOtaTrack = FIRMWARE_TRACK;
#endif

radble::Result handleCommand(JsonObjectConst request, void*) {
    radble::Result result = handleCommandOnServerTask(request);
#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
    static uint32_t lowest = UINT32_MAX;
    const uint32_t headroom = uxTaskGetStackHighWaterMark(nullptr);
    if (headroom < lowest) {
        lowest = headroom;
        Serial.printf("[RAD BLE][OSSM] server task stack headroom %u of %u bytes\n",
                      static_cast<unsigned>(headroom),
                      static_cast<unsigned>(radble::DEFAULT_TASK_STACK_BYTES));
    }
#endif
    return result;
}

radble::Result prepareOta(bool starting, const char*, void*) {
    if (!starting) return radble::Result::success();
    streaming::cancelDrawnPattern();
    disarmMotorSafety();
    if (stepper != nullptr) ossmEmergencyStop();
    settings.speed = 0;
    if (stateMachine != nullptr) {
        // The motor was just stopped. A homing run cannot go on, and a menu
        // request does not end one: stop it.
        if (!stateMachine->process_event(ReturnToMenu{}) &&
            remote_request::isHoming(currentStateName().c_str()))
            stateMachine->process_event(EmergencyStop{});
    }
    Serial.println("[RAD BLE][OSSM] direct OTA safety stop applied");
    return radble::Result::success();
}

void releaseDiagnosticOutputs(void*) {
    streaming::cancelRemoteDrawnPattern();
    discardModifierUpload();
    setLEDOff();
}

}  // namespace

radble::Server radBleServer;

bool initRadBle(NimBLEServer* server) {
    const radble::Config config = {
        .identity = {
            .deviceType = "OSSM",
            .deviceName = "OSSM",
            .serviceUuid = radble::OSSM_SERVICE_UUID,
            .firmwareVersion = VERSION,
            .build = FIRMWARE_BUILD_SHA,
            .partitionLayout = "ossm-ota-16mb-v1",
        },
        .capabilities = radble::CAP_BUTTON | radble::CAP_ENCODER |
                        radble::CAP_ANALOG | radble::CAP_MOTION |
                        radble::CAP_CONNECTIVITY | radble::CAP_INDICATOR |
                        radble::CAP_SENSOR_STREAM,
        .channels = radble::CHANNEL_SENSOR_STREAM |
                    radble::CHANNEL_APPLICATION_OTA,
        .resources = RESOURCES,
        .resourceCount = sizeof(RESOURCES) / sizeof(RESOURCES[0]),
        .callbacks = {
            .commandHandler = handleCommand,
            .snapshotHandler = snapshot,
            .otaDataHandler = nullptr,
            .otaSafetyHandler = prepareOta,
            .leaseReleaseHandler = releaseDiagnosticOutputs,
            .streamSafetyHandler = nullptr,
            .readSnapshotHandler = [](radble::Surface, void*) {
                return ossm == nullptr ? String(R"({"state":"starting"})")
                                       : ossm->getCurrentState();
            },
            .otaVerifyHandler = nullptr,
            .authorizeHandler = nullptr,
        },
        .context = nullptr,
        .taskStackBytes = kRadBleTaskStackBytes,
        .otaVerification = {.hardwareVariant = kOtaHardwareVariant, .track = kOtaTrack},
        .queueDepth = kRadBleQueueDepth,
        // Must begin before advertising starts: it also protects every
        // subscription (CCCD) registered when the services start.
        .security = ble_pairing::security(),
        .pairing = ble_pairing::callbacks(),
    };
    return radBleServer.begin(server, config);
}
