// State JSON contract for the BLE state characteristic and MQTT telemetry.
// The base keys must stay identical to test_mqtt_payload (dashboard schema);
// the optional keys (error, pairingCode, isPaired) are BLE hints for the RADR
// and must be absent unless set.
#include <ArduinoFake.h>
#include <ArduinoJson.h>
#include <unity.h>

#include "ossm/state_json.hpp"

void setUp() {}
void tearDown() {}

static StateJsonInput baseInput() {
    StateJsonInput in;
    in.timestamp = 12345;
    in.state = "menu.idle";
    in.speed = 10;
    in.stroke = 20;
    in.sensation = 30;
    in.depth = 40;
    in.buffer = 50;
    in.pattern = 2;
    in.position = 12.5f;
    in.sessionId = "0f1e2d3c-0000-4000-8000-000000000000";
    return in;
}

static JsonDocument parse(const String& json) {
    JsonDocument doc;
    TEST_ASSERT_TRUE(deserializeJson(doc, json.c_str()) == DeserializationError::Ok);
    return doc;
}

void test_base_payload_has_exact_keys() {
    JsonDocument doc = parse(buildStateJson(baseInput()));
    const char* expected[] = {"timestamp", "state",   "speed",    "stroke",
                              "sensation", "depth",   "buffer",   "pattern",
                              "position",  "sessionId", "firmwareProvenanceId"};
    for (const char* key : expected) {
        TEST_ASSERT_TRUE_MESSAGE(doc[key].is<JsonVariant>(), key);
    }
    TEST_ASSERT_EQUAL(11, doc.as<JsonObject>().size());
    TEST_ASSERT_FALSE(doc["error"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["pairingCode"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["isPaired"].is<JsonVariant>());
}

void test_base_values_round_trip() {
    JsonDocument doc = parse(buildStateJson(baseInput()));
    TEST_ASSERT_EQUAL(12345, doc["timestamp"].as<long>());
    TEST_ASSERT_EQUAL_STRING("menu.idle", doc["state"].as<const char*>());
    TEST_ASSERT_EQUAL(10, doc["speed"].as<int>());
    TEST_ASSERT_EQUAL(2, doc["pattern"].as<int>());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.5f, doc["position"].as<float>());
}

void test_error_is_reported_when_set() {
    StateJsonInput in = baseInput();
    in.state = "update.failed";
    in.error = "low-memory";
    JsonDocument doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("update.failed", doc["state"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("low-memory", doc["error"].as<const char*>());
    TEST_ASSERT_EQUAL(12, doc.as<JsonObject>().size());
}

void test_pairing_fields_reported_when_set() {
    StateJsonInput in = baseInput();
    in.state = "pairing.idle";
    in.pairingCode = "ABC123";
    JsonDocument doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("ABC123", doc["pairingCode"].as<const char*>());
    TEST_ASSERT_FALSE(doc["isPaired"].is<JsonVariant>());

    in.isPaired = true;
    doc = parse(buildStateJson(in));
    TEST_ASSERT_TRUE(doc["isPaired"].as<bool>());
}

void test_mqtt_payload_leaves_out_the_pairing_code() {
    // MQTT telemetry (stroke_engine.cpp) builds without the pairing code; the
    // Bluetooth state keeps it.
    StateJsonInput in = baseInput();
    in.state = "pairing.idle";
    in.pairingCode = "ABC123";
    in.isPaired = true;
    JsonDocument doc = parse(buildStateJson(in, false));
    TEST_ASSERT_FALSE(doc["pairingCode"].is<JsonVariant>());
    TEST_ASSERT_TRUE(doc["isPaired"].as<bool>());
    TEST_ASSERT_EQUAL(12, doc.as<JsonObject>().size());

    doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("ABC123", doc["pairingCode"].as<const char*>());
}

void test_target_version_reported_when_set() {
    StateJsonInput in = baseInput();
    in.state = "update.available";
    in.targetVersion = "1.0.58";
    JsonDocument doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("1.0.58", doc["targetVersion"].as<const char*>());
    in.targetVersion = "";
    doc = parse(buildStateJson(in));
    TEST_ASSERT_FALSE(doc["targetVersion"].is<JsonVariant>());
}

void test_force_limit_reported_only_with_a_hat() {
    StateJsonInput in = baseInput();
    in.force = 30;
    JsonDocument doc = parse(buildStateJson(in));
    // No HAT: the payload is exactly what it was, for every older consumer.
    TEST_ASSERT_FALSE(doc["hat"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["force"].is<JsonVariant>());

    in.hat = true;
    doc = parse(buildStateJson(in));
    TEST_ASSERT_TRUE(doc["hat"].as<bool>());
    TEST_ASSERT_EQUAL(30, doc["force"].as<int>());
}

void test_longest_payload_still_fits() {
    StateJsonInput in = baseInput();
    in.timestamp = 4294967295UL;
    in.state = "strokeEngine.preflight";
    in.speed = in.stroke = in.sensation = in.depth = in.buffer = 100;
    in.position = -1234.56f;
    in.firmwareProvenanceId = "0123456789012345678901234567890123456789012";
    in.error = "update_failed";
    in.pairingCode = "ABC123";
    in.isPaired = true;
    in.targetVersion = "10.20.300";
    in.hat = true;
    in.force = 100;
    const String json = buildStateJson(in);
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, json.c_str()));
    TEST_ASSERT_EQUAL(100, doc["force"].as<int>());
    TEST_ASSERT_EQUAL_STRING("10.20.300", doc["targetVersion"].as<const char*>());
}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_base_payload_has_exact_keys);
    RUN_TEST(test_base_values_round_trip);
    RUN_TEST(test_error_is_reported_when_set);
    RUN_TEST(test_pairing_fields_reported_when_set);
    RUN_TEST(test_mqtt_payload_leaves_out_the_pairing_code);
    RUN_TEST(test_target_version_reported_when_set);
    RUN_TEST(test_force_limit_reported_only_with_a_hat);
    RUN_TEST(test_longest_payload_still_fits);
    return UNITY_END();
}
