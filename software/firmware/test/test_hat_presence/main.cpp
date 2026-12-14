#include <unity.h>

#include <cstring>
#include <initializer_list>

#include "../../src/services/ossmHatPresence.h"

void setUp() {}
void tearDown() {}

using namespace ossm_hat_presence;

void test_presence_follows_lookup_and_detection() {
    TEST_ASSERT_TRUE(classify(false, false, false) == Presence::Checking);
    TEST_ASSERT_TRUE(classify(false, true, false) == Presence::NotFound);
    // A HAT that answers after discovery first came up empty is installed.
    TEST_ASSERT_TRUE(classify(false, true, true) == Presence::Installed);
    TEST_ASSERT_TRUE(classify(false, false, true) == Presence::Installed);
    // Off wins: with `hat off` nothing is looked for, so nothing is claimed.
    TEST_ASSERT_TRUE(classify(true, true, false) == Presence::Off);
    TEST_ASSERT_TRUE(classify(true, false, false) == Presence::Off);
    TEST_ASSERT_TRUE(classify(true, true, true) == Presence::Off);
}

void test_installed_and_bus_names() {
    TEST_ASSERT_EQUAL_STRING("yes", installedName(Presence::Installed));
    TEST_ASSERT_EQUAL_STRING("no", installedName(Presence::NotFound));
    TEST_ASSERT_EQUAL_STRING("off", installedName(Presence::Off));
    TEST_ASSERT_EQUAL_STRING("checking", installedName(Presence::Checking));
    TEST_ASSERT_NULL(busName(Bus::None));
    TEST_ASSERT_EQUAL_STRING("serial", busName(Bus::Serial));
    TEST_ASSERT_EQUAL_STRING("stepdir", busName(Bus::StepDir));
    TEST_ASSERT_EQUAL_STRING("receive_only", busName(Bus::ReceiveOnly));
}

void test_readable_lines() {
    char line[128];
    Report report;
    report.presence = Presence::Installed;
    report.bus = Bus::StepDir;
    report.baudRate = 19200;
    const size_t size = formatLine(line, sizeof(line), report);
    TEST_ASSERT_EQUAL_STRING("OSSM HAT: installed (19200 baud, drive in STEP/DIR control)\n", line);
    TEST_ASSERT_EQUAL(strlen(line), size);

    report.bus = Bus::Serial;
    report.baudRate = 115200;
    formatLine(line, sizeof(line), report);
    TEST_ASSERT_EQUAL_STRING("OSSM HAT: installed (115200 baud, motion over RS-485)\n", line);

    report.bus = Bus::ReceiveOnly;
    formatLine(line, sizeof(line), report);
    TEST_ASSERT_EQUAL_STRING(
        "OSSM HAT: installed (115200 baud, receive only: another RS-485 master is on the bus)\n", line);

    report = Report{};
    report.presence = Presence::NotFound;
    formatLine(line, sizeof(line), report);
    TEST_ASSERT_EQUAL_STRING(
        "OSSM HAT: not found (no HAT, or its motor is unpowered or unplugged)\n", line);

    report.presence = Presence::Off;
    formatLine(line, sizeof(line), report);
    TEST_ASSERT_EQUAL_STRING(
        "OSSM HAT: not checked (HAT off; send \"hat auto\" and restart to look for one)\n", line);

    report.presence = Presence::Checking;
    formatLine(line, sizeof(line), report);
    TEST_ASSERT_EQUAL_STRING("OSSM HAT: checking\n", line);
}

void test_every_line_fits_the_console_buffer() {
    char line[128];
    for (auto presence : {Presence::Checking, Presence::Installed, Presence::NotFound, Presence::Off}) {
        for (auto bus : {Bus::None, Bus::Serial, Bus::StepDir, Bus::ReceiveOnly}) {
            Report report;
            report.presence = presence;
            report.bus = bus;
            report.baudRate = 4294967295u;
            const size_t size = formatLine(line, sizeof(line), report);
            TEST_ASSERT_GREATER_THAN(0, size);
            TEST_ASSERT_EQUAL('\n', line[size - 1]);
        }
    }
}

void test_a_short_buffer_writes_nothing() {
    char line[16];
    Report report;
    report.presence = Presence::NotFound;
    TEST_ASSERT_EQUAL(0, formatLine(line, sizeof(line), report));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_presence_follows_lookup_and_detection);
    RUN_TEST(test_installed_and_bus_names);
    RUN_TEST(test_readable_lines);
    RUN_TEST(test_every_line_fits_the_console_buffer);
    RUN_TEST(test_a_short_buffer_writes_nothing);
    return UNITY_END();
}
