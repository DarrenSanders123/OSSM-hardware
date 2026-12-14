// When a Bluetooth write may change the Wi-Fi network
// (lib/OSSMLogic/src/wifi_window.h). Both write paths, `set:wifi:` and the
// pairing characteristic's `9;`, ask before they save anything.
#include <unity.h>

#include <cstring>
#include <string>

#include "services/communication/remote_request.h"
#include "wifi_window.h"

using wifi_window::decide;
using wifi_window::isSetupPage;
using wifi_window::refusal;
using wifi_window::Verdict;

void setUp() {}
void tearDown() {}

// decide(wifiConnected, isPaired, setupPageShown, motionRunning)

void test_offline_machine_takes_credentials() {
    TEST_ASSERT_TRUE(decide(false, true, false, false) == Verdict::Allow);
    TEST_ASSERT_TRUE(decide(false, false, false, false) == Verdict::Allow);
}

void test_unpaired_machine_takes_credentials_online() {
    // Not yet paired, or the dashboard's answer is not known: still setup.
    TEST_ASSERT_TRUE(decide(true, false, false, false) == Verdict::Allow);
}

void test_setup_page_opens_the_window_on_a_paired_online_machine() {
    TEST_ASSERT_TRUE(decide(true, true, true, false) == Verdict::Allow);
}

void test_paired_online_machine_refuses_without_a_setup_page() {
    TEST_ASSERT_TRUE(decide(true, true, false, false) == Verdict::LockedOnline);
}

void test_motion_refuses_even_when_offline() {
    TEST_ASSERT_TRUE(decide(false, false, false, true) == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(decide(true, false, false, true) == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(decide(true, true, true, true) == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(decide(true, true, false, true) == Verdict::BusyMotion);
}

void test_refusal_answers() {
    TEST_ASSERT_NULL(refusal(Verdict::Allow));
    TEST_ASSERT_EQUAL_STRING("fail:wifi:locked", refusal(Verdict::LockedOnline));
    TEST_ASSERT_EQUAL_STRING("fail:wifi:busy_motion", refusal(Verdict::BusyMotion));
}

void test_setup_pages_by_state_name() {
    for (const char *state : {"wifi", "wifi.idle", "pairing", "pairing.idle",
                              "pairing.wifi", "pairing.wifi.idle"}) {
        TEST_ASSERT_TRUE_MESSAGE(isSetupPage(state), state);
    }
    for (const char *state :
         {"", "idle", "menu", "menu.idle", "homing.forward", "help.idle",
          "update.idle", "error.idle", "pairing.failed", "pairing.success.idle",
          "savedPatterns.idle", "strokeEngine.idle", "streaming.idle",
          "simplePenetration.idle"}) {
        TEST_ASSERT_FALSE_MESSAGE(isSetupPage(state), state);
    }
}

// The device takes "motion running" from remote_request::isPlayMode: every
// play mode, its preflight page included, and nothing else.
void test_motion_states_from_the_state_name() {
    for (const char *state :
         {"strokeEngine", "strokeEngine.preflight", "strokeEngine.idle",
          "strokeEngine.pattern", "simplePenetration.idle",
          "simplePenetration.preflight", "streaming.idle",
          "streaming.preflight"}) {
        TEST_ASSERT_TRUE_MESSAGE(remote_request::isPlayMode(state), state);
    }
    for (const char *state : {"idle", "homing.forward", "homing.backward",
                              "menu.idle", "wifi.idle", "pairing.idle"}) {
        TEST_ASSERT_FALSE_MESSAGE(remote_request::isPlayMode(state), state);
    }
}

// The device glue (wifi_join.hpp): one state name feeds both inputs.
static Verdict forState(bool connected, bool paired, const std::string &state) {
    return decide(connected, paired, isSetupPage(state),
                  remote_request::isPlayMode(state));
}

void test_paired_online_machine_by_state() {
    TEST_ASSERT_TRUE(forState(true, true, "menu.idle") == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(forState(true, true, "homing.forward") == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(forState(true, true, "wifi.idle") == Verdict::Allow);
    TEST_ASSERT_TRUE(forState(true, true, "pairing.idle") == Verdict::Allow);
    TEST_ASSERT_TRUE(forState(true, true, "strokeEngine.idle") == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(forState(false, false, "streaming.idle") == Verdict::BusyMotion);
    // Before the state machine exists the name is empty.
    TEST_ASSERT_TRUE(forState(false, false, "") == Verdict::Allow);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_offline_machine_takes_credentials);
    RUN_TEST(test_unpaired_machine_takes_credentials_online);
    RUN_TEST(test_setup_page_opens_the_window_on_a_paired_online_machine);
    RUN_TEST(test_paired_online_machine_refuses_without_a_setup_page);
    RUN_TEST(test_motion_refuses_even_when_offline);
    RUN_TEST(test_refusal_answers);
    RUN_TEST(test_setup_pages_by_state_name);
    RUN_TEST(test_motion_states_from_the_state_name);
    RUN_TEST(test_paired_online_machine_by_state);
    return UNITY_END();
}
