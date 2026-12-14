#include <unity.h>
#include "staging_probe_gate.h"

void setUp() {}
void tearDown() {}

void test_only_disconnected_idle_menu_can_begin_probe() {
    staging_probe::Gate gate;
    TEST_ASSERT_EQUAL_UINT32(0, gate.ticket()); // boot / homing
    gate.menuIdle(true);
    const auto idle = gate.ticket();
    TEST_ASSERT_TRUE(gate.current(idle));
    gate.bleConnected(true);
    TEST_ASSERT_TRUE(gate.menuIsIdle()); // BLE does not change the menu heartbeat
    TEST_ASSERT_FALSE(gate.current(idle));
    TEST_ASSERT_EQUAL_UINT32(0, gate.ticket());
    gate.menuIdle(false);
    gate.bleConnected(false);
    TEST_ASSERT_EQUAL_UINT32(0, gate.ticket()); // local motion
    gate.menuIdle(true);
    TEST_ASSERT_TRUE(gate.current(gate.ticket()));
    TEST_ASSERT_FALSE(gate.current(idle));
}

void test_rapid_entry_and_reconnect_cannot_send_or_credit_a_stale_probe() {
    staging_probe::Gate gate;
    gate.menuIdle(true);
    const auto started = gate.ticket();
    gate.menuIdle(false);
    gate.menuIdle(true);
    TEST_ASSERT_FALSE(gate.current(started));
    const auto next = gate.ticket();
    gate.bleConnected(true);
    gate.bleConnected(true); // second observer joins
    gate.bleConnected(true); // one remains
    TEST_ASSERT_EQUAL_UINT32(0, gate.ticket());
    gate.bleConnected(false);
    TEST_ASSERT_FALSE(gate.current(next));
    const auto idle = gate.ticket();
    gate.menuIdle(true);
    TEST_ASSERT_TRUE(gate.current(idle));
}

void test_inflight_handshake_drops_on_owner_thread_before_http_can_send() {
    staging_probe::Gate gate;
    gate.menuIdle(true);
    int opens = 0, closes = 0;
    auto ticket = gate.ticket();
    const int result = gate.connect(ticket, [&] {
        ++opens;
        gate.menuIdle(false);
        gate.menuIdle(true);
        return 1; // TLS connected successfully after the user changed mode
    }, [&] { ++closes; });
    TEST_ASSERT_EQUAL_INT(0, result);
    TEST_ASSERT_EQUAL_INT(1, opens);
    TEST_ASSERT_EQUAL_INT(1, closes);
    TEST_ASSERT_FALSE(gate.current(ticket));
    TEST_ASSERT_EQUAL_INT(0, gate.connect(ticket, [&] { return ++opens; }, [&] { ++closes; }));
    TEST_ASSERT_EQUAL_INT(1, opens);
    ticket = gate.ticket();
    TEST_ASSERT_EQUAL_INT(1, gate.connect(ticket, [] { return 1; }, [&] { ++closes; }));
    TEST_ASSERT_EQUAL_INT(1, closes);
}

void test_probe_cadence_uses_last_actual_attempt_and_survives_uptime_wrap() {
    TEST_ASSERT_TRUE(staging_probe::due(0, 5000));
    TEST_ASSERT_FALSE(staging_probe::due(100, 30099));
    TEST_ASSERT_TRUE(staging_probe::due(100, 30100));
    const uint32_t last = UINT32_MAX - 20000;
    TEST_ASSERT_FALSE(staging_probe::due(last, 9998));
    TEST_ASSERT_TRUE(staging_probe::due(last, 9999));
}
void test_probe_stands_aside_from_the_firmwares_own_tls_job() {
    staging_probe::Overlap jobs;
    uint32_t previous = jobs.mark();
    TEST_ASSERT_FALSE(staging_probe::crowded(previous, jobs.mark()));

    jobs.begin();
    jobs.begin();  // a repeated edge is the same job
    TEST_ASSERT_TRUE(staging_probe::crowded(previous, jobs.mark()));
    previous = jobs.mark();
    TEST_ASSERT_TRUE(staging_probe::crowded(previous, jobs.mark()));  // still running

    jobs.end();
    jobs.end();
    // The tick after it ended still waits; the one after that probes.
    TEST_ASSERT_TRUE(staging_probe::crowded(previous, jobs.mark()));
    previous = jobs.mark();
    TEST_ASSERT_FALSE(staging_probe::crowded(previous, jobs.mark()));

    // A whole job between two ticks is seen as well.
    jobs.begin();
    jobs.end();
    TEST_ASSERT_TRUE(staging_probe::crowded(previous, jobs.mark()));
}

void test_a_probe_that_lost_the_heap_to_a_tls_job_is_retried_not_counted() {
    using staging_probe::Verdict;
    staging_probe::Overlap jobs;
    const uint32_t mark = jobs.mark();
    TEST_ASSERT_FALSE(jobs.since(mark));
    // A plain failure is a failure.
    TEST_ASSERT_TRUE(staging_probe::verdict(false, false, jobs.since(mark)) == Verdict::Offline);
    jobs.begin();
    TEST_ASSERT_TRUE(jobs.since(mark));
    TEST_ASSERT_TRUE(staging_probe::verdict(false, false, jobs.since(mark)) == Verdict::Retry);
    jobs.end();
    TEST_ASSERT_TRUE(jobs.since(mark));  // it ran during the probe
    // A probe that verified anyway counts; a mode change still invalidates.
    TEST_ASSERT_TRUE(staging_probe::verdict(true, false, true) == Verdict::Online);
    TEST_ASSERT_TRUE(staging_probe::verdict(true, true, true) == Verdict::Offline);
    TEST_ASSERT_TRUE(staging_probe::verdict(false, true, true) == Verdict::Offline);
}

void test_a_connected_broker_is_the_evidence_and_no_probe_runs_beside_it() {
    using staging_probe::Evidence;
    TEST_ASSERT_TRUE(staging_probe::evidence(true, true, true) == Evidence::Broker);
    TEST_ASSERT_TRUE(staging_probe::evidence(true, true, false) == Evidence::Broker);
    TEST_ASSERT_TRUE(staging_probe::evidence(true, false, true) == Evidence::Probe);
    TEST_ASSERT_TRUE(staging_probe::evidence(true, false, false) == Evidence::None);
    // A broker flag left over from before Wi-Fi dropped proves nothing.
    TEST_ASSERT_TRUE(staging_probe::evidence(false, true, true) == Evidence::None);
    TEST_ASSERT_TRUE(staging_probe::evidence(false, false, true) == Evidence::None);
}

// The probe is a TLS handshake: the broker's client goes first, and it needs
// the RAM a handshake takes.
void test_the_probe_waits_for_the_broker_and_for_room() {
    const size_t minFree = 36 * 1024, minBlock = 8 * 1024;
    // Boot, before the broker's client is asked for: room.
    TEST_ASSERT_TRUE(staging_probe::room(false, 49508, 24576, minFree, minBlock));
    // The broker waits for RAM after a RADR left: 26,336 B free. The probe
    // ran there, failed and left 1,776 B.
    TEST_ASSERT_FALSE(staging_probe::room(true, 26336, 9216, minFree, minBlock));
    TEST_ASSERT_FALSE(staging_probe::room(false, 26336, 9216, minFree, minBlock));
    // Enough RAM, but the broker's client is about to handshake.
    TEST_ASSERT_FALSE(staging_probe::room(true, 49508, 24576, minFree, minBlock));
    // Enough in total, in pieces.
    TEST_ASSERT_FALSE(staging_probe::room(false, 49508, 6144, minFree, minBlock));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_probe_stands_aside_from_the_firmwares_own_tls_job);
    RUN_TEST(test_a_probe_that_lost_the_heap_to_a_tls_job_is_retried_not_counted);
    RUN_TEST(test_only_disconnected_idle_menu_can_begin_probe);
    RUN_TEST(test_rapid_entry_and_reconnect_cannot_send_or_credit_a_stale_probe);
    RUN_TEST(test_inflight_handshake_drops_on_owner_thread_before_http_can_send);
    RUN_TEST(test_probe_cadence_uses_last_actual_attempt_and_survives_uptime_wrap);
    RUN_TEST(test_a_connected_broker_is_the_evidence_and_no_probe_runs_beside_it);
    RUN_TEST(test_the_probe_waits_for_the_broker_and_for_room);
    return UNITY_END();
}
