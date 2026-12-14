#include <unity.h>

#include "advertising_watch.h"
#include "tls_budget_logic.h"

using tls_budget::Verdict;

static const size_t kBlock = 8 * 1024;
static const size_t kBackground = 43 * 1024;
static const size_t kStack = 9216;

void setUp() {}
void tearDown() {}

void test_foreground_job_needs_only_the_block() {
    // The pairing page with MQTT paused: plenty in one block, little else.
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(20000, 16000, true, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::BlockTooSmall ==
                     tls_budget::check(60000, kBlock - 1, true, kBlock, kBackground));
}

void test_background_job_is_skipped_below_its_budget() {
    // Test Rig, 1.0.77, a remote connected: 16,440 B free and an 8,704 B
    // block after the worker was created. The block alone used to pass.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(16440, 8704, false, kBlock, kBackground));
    // Beside the created MQTT client and beside a connected one.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(29420, 20000, false, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(24288, 14000, false, kBlock, kBackground));
}

void test_background_job_runs_with_its_budget() {
    // No MQTT client yet, no remote connected.
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(46484, 24576, false, kBlock, kBackground));
    // What the first budget (38 KB) let through: it ended with 2 to 5 KB free.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(39992, 24576, false, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(kBackground, kBlock, false, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(kBackground - 1, kBlock, false, kBlock, kBackground));
}

void test_block_is_checked_before_the_total() {
    TEST_ASSERT_TRUE(Verdict::BlockTooSmall ==
                     tls_budget::check(1000, 500, false, kBlock, kBackground));
}

void test_worker_needs_its_stack_in_one_block_and_the_budget_after_it() {
    TEST_ASSERT_TRUE(tls_budget::workerFits(kStack + kBackground, kStack, kStack, kBackground));
    TEST_ASSERT_FALSE(tls_budget::workerFits(kStack + kBackground - 1, 30000, kStack, kBackground));
    // Enough in total, but in pieces: the stack cannot be allocated.
    TEST_ASSERT_FALSE(tls_budget::workerFits(80000, kStack - 1, kStack, kBackground));
    // Seen on the rigs with MQTT connected: the round used to retry for ever.
    TEST_ASSERT_FALSE(tls_budget::workerFits(24300, 9216, kStack, kBackground));
    TEST_ASSERT_FALSE(tls_budget::workerFits(32152, 24576, kStack, kBackground));
    // Measured before round 1 with no remote and no MQTT client yet: fits
    // without an OSSM HAT, does not fit with one.
    TEST_ASSERT_TRUE(tls_budget::workerFits(55704, 24576, kStack, kBackground));
    TEST_ASSERT_TRUE(tls_budget::workerFits(54536, 24576, kStack, kBackground));
    TEST_ASSERT_FALSE(tls_budget::workerFits(49808, 24576, kStack, kBackground));
    // Less free than the stack itself must not wrap around.
    TEST_ASSERT_FALSE(tls_budget::workerFits(1000, 900, kStack, 0));
}

// The worker asks for 1 KB less than it was let in for.
void test_a_round_that_was_let_in_is_not_skipped_for_a_small_dip() {
    const size_t inWorker = kBackground - 1024;
    // Let in with 55,704 B; 46,136 B once the worker existed; 43,980 B when
    // it looked (Test Rig, 2026-12-09). Skipped then for 52 bytes.
    TEST_ASSERT_TRUE(tls_budget::workerFits(55704, 24576, kStack, kBackground));
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(43980, 24576, false, kBlock, inWorker));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(inWorker - 1, 24576, false, kBlock, inWorker));
}

// From the check (client created) the start took 27.7 to 31.6 KB, once
// 33.7 KB with a RADR linked; a reconnect finds the client's 6 KB task
// already there.
static const size_t kBrokerAlone = 32 * 1024 + 512;
static const size_t kBrokerLinked = 38 * 1024;

void test_the_pairing_page_is_refused_where_its_handshake_cannot_fit() {
    const size_t kPage = 37 * 1024;
    const size_t kStackSaved = 15360 - 9216;
    // Test Rig Thailand, staging build with an OSSM HAT, 15 KB task stack:
    // let in on its block, failed 2 of 2 and left 996 and 1,692 bytes. With
    // the 9 KB stack it has 6 KB more and is still short.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(29424 + kStackSaved, 8704, true, kBlock, kBackground, kPage));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(30016 + kStackSaved, 8704, true, kBlock, kBackground, kPage));
    // Production builds on the same machine: completed from 34.2 and 37.5 KB
    // and left 2.1 and 2.8 KB. With the 9 KB stack they are let in, and what
    // the larger of the two costs (34.7 KB) leaves them more than 3 KB.
    const size_t kLargestCost = 37548 - 2840;
    TEST_ASSERT_TRUE(Verdict::Ok ==
                     tls_budget::check(34180 + kStackSaved, 24576, true, kBlock, kBackground, kPage));
    TEST_ASSERT_TRUE(Verdict::Ok ==
                     tls_budget::check(37548 + kStackSaved, 19456, true, kBlock, kBackground, kPage));
    TEST_ASSERT_TRUE(kPage - kLargestCost >= 3 * 1024);
    // With the old stack those two would now be refused or let in at the edge.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(34180, 24576, true, kBlock, kBackground, kPage));
    // Other foreground jobs (updates) name no floor and are judged on the block.
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(29424, 8704, true, kBlock, kBackground));
    // The floor is the foreground's: a background job keeps its own budget.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(41532, 24576, false, kBlock, kBackground, kPage));
}

void test_the_broker_connects_only_when_its_handshake_fits() {
    const size_t alone = tls_budget::brokerBudget(false, kBrokerAlone, kBrokerLinked);
    const size_t linked = tls_budget::brokerBudget(true, kBrokerAlone, kBrokerLinked);
    TEST_ASSERT_EQUAL(kBrokerAlone, alone);
    TEST_ASSERT_EQUAL(kBrokerLinked, linked);
    // Test Rig Canada, hat auto, at the start check: room either way.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(43180, 24576, alone, kBlock));
    TEST_ASSERT_TRUE(tls_budget::brokerFits(43180, 24576, linked, kBlock));
    // Test Rig Thailand, staging build with an OSSM HAT, no remote: 38.8 KB
    // after boot (a 38 KB budget missed it by 24 to 136 bytes).
    TEST_ASSERT_TRUE(tls_budget::brokerFits(38888, 24576, alone, kBlock));
    TEST_ASSERT_TRUE(tls_budget::brokerFits(38776, 24576, alone, kBlock));
    // The same machine once a RADR has played Stroke Engine and gone: a
    // 35 KB budget kept MQTT down for good.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(33856, 13824, alone, kBlock));
    TEST_ASSERT_TRUE(tls_budget::brokerFits(33896, 13824, alone, kBlock));
    // With a RADR linked the start takes 30.7 to 31.6 KB there: it waits,
    // idle in the menu or driving a pattern.
    TEST_ASSERT_FALSE(tls_budget::brokerFits(32212, 24576, linked, kBlock));
    TEST_ASSERT_FALSE(tls_budget::brokerFits(30964, 22528, linked, kBlock));
    TEST_ASSERT_FALSE(tls_budget::brokerFits(28264, 13824, linked, kBlock));
    // With the observer's stack 5 KB smaller the same machine has 37 KB with
    // a RADR linked and Stroke Engine open. A 36 KB budget let the start go
    // ahead there and it was left with 3,304 to 8,732 bytes (7 boots, Test
    // Rig Thailand, 2026-12-09): it waits now.
    TEST_ASSERT_FALSE(tls_budget::brokerFits(37052, 24576, linked, kBlock));
    TEST_ASSERT_FALSE(tls_budget::brokerFits(37100, 24576, linked, kBlock));
    // Back in the menu with the RADR still linked it has 42.5 to 43.1 KB, and
    // those starts kept 13.7 to 14.9 KB.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(42532, 24576, linked, kBlock));
    TEST_ASSERT_TRUE(tls_budget::brokerFits(43116, 24576, linked, kBlock));
    // The worst start measured with a RADR linked leaves 5 KB at the budget.
    TEST_ASSERT_TRUE(kBrokerLinked - 33700 >= 5 * 1024);
    // Enough in total, in pieces.
    TEST_ASSERT_FALSE(tls_budget::brokerFits(60000, kBlock - 1, alone, kBlock));
}

// One look found 31.4 KB a second after a RADR linked; 3.4 s later the
// handshake it let in ran out of RAM.
void test_room_for_the_broker_must_be_seen_twice_in_a_row() {
    tls_budget::Settled settled;
    TEST_ASSERT_FALSE(settled.look(true));   // first look with room
    TEST_ASSERT_TRUE(settled.look(true));    // still there: start
    // A start uses the pair up: the next start needs two looks again.
    TEST_ASSERT_FALSE(settled.look(true));
    // Room that is gone at the second look does not count.
    TEST_ASSERT_FALSE(settled.look(false));
    TEST_ASSERT_FALSE(settled.look(true));
    TEST_ASSERT_TRUE(settled.look(true));
    // A pause in between starts the count again.
    TEST_ASSERT_FALSE(settled.look(true));
    settled.forget();
    TEST_ASSERT_FALSE(settled.look(true));
    TEST_ASSERT_TRUE(settled.look(true));
}

void test_a_client_without_a_session_is_restarted_only_when_it_is_not_mid_attempt() {
    const uint32_t longest = 60000;
    // The client's task said a session or an attempt ended.
    TEST_ASSERT_TRUE(tls_budget::brokerIdle(true, false, 1000, 2000, longest));
    // Started a moment ago, no attempt yet; or 5 s into a handshake.
    TEST_ASSERT_FALSE(tls_budget::brokerIdle(false, false, 0, 2000, longest));
    TEST_ASSERT_FALSE(tls_budget::brokerIdle(false, false, 1000, 6000, longest));
    // The event was lost: no attempt lasts a minute.
    TEST_ASSERT_TRUE(tls_budget::brokerIdle(false, false, 1000, 62000, longest));
    // Held back for a drawn pattern, however long that plays.
    TEST_ASSERT_FALSE(tls_budget::brokerIdle(false, true, 1000, 500000, longest));
    // The millisecond clock wrapping does not end an attempt early.
    TEST_ASSERT_FALSE(tls_budget::brokerIdle(false, false, 0xFFFFFF00u, 0x00000100u, longest));
}

void test_a_tls_task_takes_over_the_pause_its_creator_took() {
    tls_budget::PauseHandoff pauses;
    TEST_ASSERT_FALSE(pauses.any());
    TEST_ASSERT_TRUE(pauses.offer());   // the action, before the task exists
    TEST_ASSERT_TRUE(pauses.any());
    TEST_ASSERT_TRUE(pauses.adopt());   // the task's session
    TEST_ASSERT_FALSE(pauses.adopt());  // nothing left to take over
    TEST_ASSERT_TRUE(pauses.any());
    pauses.release();
    TEST_ASSERT_FALSE(pauses.any());
}

void test_a_session_without_an_offer_takes_its_own_pause() {
    tls_budget::PauseHandoff pauses;
    TEST_ASSERT_FALSE(pauses.adopt());
    TEST_ASSERT_TRUE(pauses.own());
    TEST_ASSERT_TRUE(pauses.any());
    pauses.release();
    TEST_ASSERT_FALSE(pauses.any());
}

// The pairing page's task was still winding down when an update check
// started: with one shared flag the first to end released MQTT under the
// other's handshake.
void test_one_job_ending_does_not_release_the_other() {
    tls_budget::PauseHandoff pauses;
    TEST_ASSERT_TRUE(pauses.offer());   // pairing page
    TEST_ASSERT_TRUE(pauses.adopt());
    TEST_ASSERT_FALSE(pauses.offer());  // update check: not the first pause
    TEST_ASSERT_TRUE(pauses.adopt());
    pauses.release();                   // the pairing task ends
    TEST_ASSERT_TRUE(pauses.any());
    pauses.release();                   // the update check ends
    TEST_ASSERT_FALSE(pauses.any());
}

void test_a_task_that_was_never_created_gives_its_pause_back() {
    tls_budget::PauseHandoff pauses;
    pauses.offer();
    TEST_ASSERT_TRUE(pauses.adopt());  // resumeMqttAfterTls
    pauses.release();
    TEST_ASSERT_FALSE(pauses.any());
}

void test_advertising_is_left_alone_while_it_runs_or_a_central_is_connected() {
    advertising_watch::Watch watch(1500, 3000);
    for (uint32_t now = 0; now < 20000; now += 200) {
        TEST_ASSERT_FALSE(watch.due(0, true, now));
        TEST_ASSERT_FALSE(watch.due(1, false, now));
    }
    TEST_ASSERT_EQUAL_UINT32(0, watch.starts());
}

void test_advertising_starts_again_after_the_grace_time() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, true, 1000));
    TEST_ASSERT_FALSE(watch.due(0, false, 1200));  // first seen off
    TEST_ASSERT_FALSE(watch.due(0, false, 2600));
    TEST_ASSERT_TRUE(watch.due(0, false, 2700));   // 1.5 s later
    TEST_ASSERT_EQUAL_UINT32(1, watch.starts());
}

void test_a_start_that_did_not_help_is_repeated() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, false, 0));
    TEST_ASSERT_TRUE(watch.due(0, false, 1500));
    TEST_ASSERT_FALSE(watch.due(0, false, 1700));
    TEST_ASSERT_FALSE(watch.due(0, false, 4400));
    TEST_ASSERT_TRUE(watch.due(0, false, 4500));
    TEST_ASSERT_TRUE(watch.due(0, false, 7500));
    TEST_ASSERT_EQUAL_UINT32(3, watch.starts());
}

void test_a_connection_being_set_up_resets_the_grace_time() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, false, 0));      // radio accepted a central
    TEST_ASSERT_FALSE(watch.due(1, false, 300));    // host reports the link
    TEST_ASSERT_FALSE(watch.due(1, false, 60000));
    TEST_ASSERT_FALSE(watch.due(0, false, 60100));  // link gone, advertising not yet back
    TEST_ASSERT_FALSE(watch.due(0, true, 60200));   // the disconnect handler started it
    TEST_ASSERT_FALSE(watch.due(0, false, 90000));
    TEST_ASSERT_TRUE(watch.due(0, false, 91500));
}

void test_the_millisecond_clock_may_wrap() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, false, 0xFFFFFF00u));
    TEST_ASSERT_FALSE(watch.due(0, false, 0xFFFFFFF0u));
    TEST_ASSERT_TRUE(watch.due(0, false, 0x000004DCu));  // 1,500 ms later
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_foreground_job_needs_only_the_block);
    RUN_TEST(test_background_job_is_skipped_below_its_budget);
    RUN_TEST(test_background_job_runs_with_its_budget);
    RUN_TEST(test_block_is_checked_before_the_total);
    RUN_TEST(test_worker_needs_its_stack_in_one_block_and_the_budget_after_it);
    RUN_TEST(test_a_round_that_was_let_in_is_not_skipped_for_a_small_dip);
    RUN_TEST(test_the_pairing_page_is_refused_where_its_handshake_cannot_fit);
    RUN_TEST(test_the_broker_connects_only_when_its_handshake_fits);
    RUN_TEST(test_room_for_the_broker_must_be_seen_twice_in_a_row);
    RUN_TEST(test_a_client_without_a_session_is_restarted_only_when_it_is_not_mid_attempt);
    RUN_TEST(test_a_tls_task_takes_over_the_pause_its_creator_took);
    RUN_TEST(test_a_session_without_an_offer_takes_its_own_pause);
    RUN_TEST(test_one_job_ending_does_not_release_the_other);
    RUN_TEST(test_a_task_that_was_never_created_gives_its_pause_back);
    RUN_TEST(test_advertising_is_left_alone_while_it_runs_or_a_central_is_connected);
    RUN_TEST(test_advertising_starts_again_after_the_grace_time);
    RUN_TEST(test_a_start_that_did_not_help_is_repeated);
    RUN_TEST(test_a_connection_being_set_up_resets_the_grace_time);
    RUN_TEST(test_the_millisecond_clock_may_wrap);
    return UNITY_END();
}
