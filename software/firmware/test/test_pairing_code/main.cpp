#include <unity.h>

#include <ArduinoJson.h>

#include <string>

#include "pairing_logic.h"

using pairing_logic::isValidPairingCode;

void setUp() {}
void tearDown() {}

namespace {

// How pairing.cpp reads the code from the dashboard's answer.
const char *codeFromAnswer(JsonDocument &answer, const char *json) {
    answer.clear();
    TEST_ASSERT_TRUE(deserializeJson(answer, json) == DeserializationError::Ok);
    return answer["pairingCode"].as<const char *>();
}

}  // namespace

void test_accepts_dashboard_codes() {
    // Six characters of [0-9A-Z] with 0, O, 1, I and L replaced by X.
    TEST_ASSERT_TRUE(isValidPairingCode("A3F9XC"));
    TEST_ASSERT_TRUE(isValidPairingCode("XXXXXX"));
    TEST_ASSERT_TRUE(isValidPairingCode("234567"));
    TEST_ASSERT_TRUE(isValidPairingCode("BCDEFG"));
}

void test_accepts_lengths_four_to_twelve() {
    TEST_ASSERT_TRUE(isValidPairingCode("ABCD"));
    TEST_ASSERT_TRUE(isValidPairingCode("ABCDEFGH2345"));
    TEST_ASSERT_TRUE(isValidPairingCode("0O1IL9"));
}

void test_rejects_short_and_long_codes() {
    TEST_ASSERT_FALSE(isValidPairingCode(""));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABCDEFGH23456"));
    TEST_ASSERT_FALSE(isValidPairingCode(std::string(25, 'A').c_str()));
    TEST_ASSERT_FALSE(isValidPairingCode(std::string(4096, 'A').c_str()));
}

void test_rejects_other_characters() {
    TEST_ASSERT_FALSE(isValidPairingCode(nullptr));
    TEST_ASSERT_FALSE(isValidPairingCode("abc123"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC 23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC-23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC&23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC#23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC/23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC?23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC%23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC\n23"));
    TEST_ASSERT_FALSE(isValidPairingCode("ABC\xC3\x89" "23"));
    TEST_ASSERT_FALSE(isValidPairingCode("null"));
}

void test_reads_the_code_from_the_answer() {
    JsonDocument answer;
    TEST_ASSERT_TRUE(isValidPairingCode(
        codeFromAnswer(answer, R"({"pairingCode":"A3F9XC","isPaired":false})")));

    const std::string longCode =
        R"({"pairingCode":")" + std::string(25, 'A') + R"(","isPaired":false})";
    TEST_ASSERT_FALSE(isValidPairingCode(codeFromAnswer(answer, longCode.c_str())));

    // Missing, null or not a string: no code.
    TEST_ASSERT_FALSE(isValidPairingCode(codeFromAnswer(answer, R"({"isPaired":true})")));
    TEST_ASSERT_FALSE(isValidPairingCode(
        codeFromAnswer(answer, R"({"pairingCode":null,"isPaired":false})")));
    TEST_ASSERT_FALSE(isValidPairingCode(
        codeFromAnswer(answer, R"({"pairingCode":123456,"isPaired":false})")));
    TEST_ASSERT_FALSE(isValidPairingCode(
        codeFromAnswer(answer, R"({"pairingCode":["A3F9XC"],"isPaired":false})")));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_accepts_dashboard_codes);
    RUN_TEST(test_accepts_lengths_four_to_twelve);
    RUN_TEST(test_rejects_short_and_long_codes);
    RUN_TEST(test_rejects_other_characters);
    RUN_TEST(test_reads_the_code_from_the_answer);
    return UNITY_END();
}
