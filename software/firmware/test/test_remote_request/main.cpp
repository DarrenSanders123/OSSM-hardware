#include <unity.h>

#include <string>

#include "services/communication/remote_request.h"

using remote_request::MenuRequest;
using remote_request::ModeRequest;
using remote_request::menuActionAllowed;
using remote_request::menuRequest;
using remote_request::modeRequest;

void setUp() {}
void tearDown() {}

static const char *const kHoming[] = {"idle", "homing", "homing.forward",
                                      "homing.backward"};
static const char *const kPlay[] = {
    "strokeEngine",        "strokeEngine.preflight", "strokeEngine.idle",
    "strokeEngine.pattern", "simplePenetration",     "simplePenetration.preflight",
    "simplePenetration.idle", "streaming",           "streaming.preflight",
    "streaming.idle"};
static const char *const kError[] = {"error", "error.idle", "error.help"};
static const char *const kPages[] = {
    "help.idle",        "pairing.idle",  "pairing.failed", "pairing.success.idle",
    "pairing.wifi.idle", "wifi.idle",    "update.available", "update.idle",
    "update.failed",    "savedPatterns.idle"};

// A RADR whose link drops while the OSSM boots, or that opens its own main
// menu (it sends go:menu each time), must not cancel homing: the OSSM was
// left unhomed and the next mode request ran it into the end stop again.
void test_menu_request_never_cancels_homing() {
    for (const char *state : kHoming)
        TEST_ASSERT_TRUE_MESSAGE(menuRequest(state) == MenuRequest::AfterHoming, state);
}

// Stopping what a remote drives is the point of a menu request and of the
// stop on a lost link.
void test_menu_request_leaves_play_modes_and_pages() {
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(menuRequest(state) == MenuRequest::Leave, state);
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(menuRequest(state) == MenuRequest::Leave, state);
    TEST_ASSERT_TRUE(menuRequest("menu.idle") == MenuRequest::Leave);
}

void test_mode_request_presses_only_in_the_menu() {
    TEST_ASSERT_TRUE(modeRequest("menu.idle") == ModeRequest::Press);
}

// Two presses on the error page restart the processor: a remote asking for
// its mode twice restarted an OSSM that had failed to home.
void test_mode_request_never_presses_on_the_error_page() {
    for (const char *state : kError)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::Ignore, state);
}

void test_mode_request_waits_out_homing() {
    for (const char *state : kHoming)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::Ignore, state);
}

// In a play mode a press moves the knob to the next control; it never
// switched modes.
void test_mode_request_is_not_a_press_in_a_play_mode() {
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::Ignore, state);
}

// On an offered update a bare press would start the install.
void test_mode_request_leaves_info_pages_first() {
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::LeaveThenPress, state);
}

void test_mode_request_ignored_while_restarting() {
    TEST_ASSERT_TRUE(modeRequest("restart") == ModeRequest::Ignore);
}

void test_menu_pages_refused_while_homing_or_on_the_error_page() {
    for (const char *state : kHoming)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, false), state);
    for (const char *state : kError)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, false), state);
    TEST_ASSERT_TRUE(menuActionAllowed("menu.idle", false));
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, false), state);
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, false), state);
}

// Restart is how a user recovers an OSSM that cannot home.
void test_restart_is_always_allowed() {
    for (const char *state : kHoming)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, true), state);
    for (const char *state : kError)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, true), state);
    TEST_ASSERT_TRUE(menuActionAllowed("strokeEngine.idle", true));
}

// The state machine has no menu transition out of a homing pass, so a
// restart there stops the pass first (go:restart and target.restart did
// nothing for a day in between, while the remote was told "restarting").
void test_restart_stops_a_homing_pass_first() {
    TEST_ASSERT_TRUE(remote_request::restartStopsHoming("homing.forward"));
    TEST_ASSERT_TRUE(remote_request::restartStopsHoming("homing.backward"));
    TEST_ASSERT_FALSE(remote_request::restartStopsHoming("menu.idle"));
    TEST_ASSERT_FALSE(remote_request::restartStopsHoming("error.idle"));
    TEST_ASSERT_FALSE(remote_request::restartStopsHoming("strokeEngine.idle"));
}

// The menu's task may write the highlighted entry between a remote's choice
// and its press. The press takes the remote's choice while one is held.
void test_a_press_for_a_remote_selects_the_remotes_entry() {
    remote_request::RemotePick pick;
    const int simplePenetration = 0, restart = 7;
    TEST_ASSERT_EQUAL(simplePenetration, pick.pressed(simplePenetration));
    pick.set(restart);
    // The menu wrote its own entry back in between.
    TEST_ASSERT_EQUAL(restart, pick.pressed(simplePenetration));
    pick.clear();
    TEST_ASSERT_EQUAL(simplePenetration, pick.pressed(simplePenetration));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_menu_request_never_cancels_homing);
    RUN_TEST(test_menu_request_leaves_play_modes_and_pages);
    RUN_TEST(test_mode_request_presses_only_in_the_menu);
    RUN_TEST(test_mode_request_never_presses_on_the_error_page);
    RUN_TEST(test_mode_request_waits_out_homing);
    RUN_TEST(test_mode_request_is_not_a_press_in_a_play_mode);
    RUN_TEST(test_mode_request_leaves_info_pages_first);
    RUN_TEST(test_mode_request_ignored_while_restarting);
    RUN_TEST(test_menu_pages_refused_while_homing_or_on_the_error_page);
    RUN_TEST(test_restart_is_always_allowed);
    RUN_TEST(test_restart_stops_a_homing_pass_first);
    RUN_TEST(test_a_press_for_a_remote_selects_the_remotes_entry);
    return UNITY_END();
}
