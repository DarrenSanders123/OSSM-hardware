#include <unity.h>

#include <cstdint>
#include <cstring>
#include <string>

#include "QrCapacity.h"
#include "ui.h"

using ui::qr::byteCapacityLow;
using ui::qr::fitsLow;

namespace {

// A buffer-only U8g2 display, as the firmware's 128x64 OLED sets it up.
uint8_t noBus(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

constexpr std::size_t BUFFER_BYTES = 128 * 64 / 8;

u8g2_t display;
uint8_t drawn[BUFFER_BYTES];

void resetDisplay() {
    u8g2_Setup_ssd1306_128x64_noname_f(&display, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(&display);
    u8g2_ClearBuffer(&display);
}

bool lit(int x, int y) {
    return (u8g2_GetBufferPtr(&display)[(y / 8) * 128 + x] >> (y % 8)) & 1;
}

bool blank() {
    const uint8_t *buffer = u8g2_GetBufferPtr(&display);
    for (std::size_t i = 0; i < BUFFER_BYTES; ++i) {
        if (buffer[i] != 0) return false;
    }
    return true;
}

// Draws the page and keeps a copy of the buffer in `drawn`.
void drawPage(const ui::TextPage &page) {
    resetDisplay();
    ui::drawTextPage(&display, page);
    std::memcpy(drawn, u8g2_GetBufferPtr(&display), BUFFER_BYTES);
}

bool sameAsDrawn(const ui::TextPage &page) {
    uint8_t before[BUFFER_BYTES];
    std::memcpy(before, drawn, BUFFER_BYTES);
    drawPage(page);
    return std::memcmp(before, drawn, BUFFER_BYTES) == 0;
}

std::string text(std::size_t length) {
    const std::string pattern = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    std::string out;
    while (out.size() < length) out += pattern;
    out.resize(length);
    return out;
}

// The pairing page's URL on production builds is 45 characters before the
// code (RAD_SERVER + "?ossm=").
const std::string PAIRING_PREFIX = "https://dashboard.researchanddesire.com?ossm=";

}  // namespace

void setUp() {}
void tearDown() {}

void test_byte_capacity_at_low_matches_the_specification() {
    const std::size_t expected[] = {17, 32, 53, 78, 106, 134, 154, 192, 230, 271};
    for (uint8_t version = 1; version <= 10; ++version) {
        TEST_ASSERT_EQUAL_UINT32(expected[version - 1], byteCapacityLow(version));
    }
    TEST_ASSERT_EQUAL_UINT32(0, byteCapacityLow(0));
    TEST_ASSERT_EQUAL_UINT32(0, byteCapacityLow(11));
    TEST_ASSERT_EQUAL_UINT32(0, byteCapacityLow(40));
}

void test_fits_version_three_up_to_53_bytes() {
    TEST_ASSERT_TRUE(fitsLow(text(51).c_str(), 3));
    TEST_ASSERT_TRUE(fitsLow(text(53).c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow(text(54).c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow(text(100).c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow(text(8192).c_str(), 3));
    TEST_ASSERT_TRUE(fitsLow("", 3));
    TEST_ASSERT_TRUE(fitsLow(text(17).c_str(), 1));
    TEST_ASSERT_FALSE(fitsLow(text(18).c_str(), 1));
    TEST_ASSERT_TRUE(fitsLow(text(271).c_str(), 10));
    TEST_ASSERT_FALSE(fitsLow(text(272).c_str(), 10));
}

void test_does_not_fit_unknown_versions_or_no_text() {
    TEST_ASSERT_FALSE(fitsLow(nullptr, 3));
    TEST_ASSERT_FALSE(fitsLow("", 0));
    TEST_ASSERT_FALSE(fitsLow("A", 0));
    TEST_ASSERT_FALSE(fitsLow("A", 11));
}

void test_reads_no_further_than_one_byte_past_the_capacity() {
    // 54 bytes and no terminator: the check stops at the 54th.
    char unterminated[54];
    std::memset(unterminated, 'A', sizeof(unterminated));
    TEST_ASSERT_FALSE(fitsLow(unterminated, 3));
}

void test_the_firmware_qr_texts_fit_version_three() {
    TEST_ASSERT_TRUE(fitsLow(ui::strings::helpQr, 3));
    TEST_ASSERT_TRUE(fitsLow(ui::strings::wifiQr, 3));
    // A 6-character pairing code: 51 bytes, two to spare.
    TEST_ASSERT_EQUAL(45, PAIRING_PREFIX.size());
    TEST_ASSERT_TRUE(fitsLow((PAIRING_PREFIX + "A3F9XC").c_str(), 3));
    TEST_ASSERT_TRUE(fitsLow((PAIRING_PREFIX + "A3F9XCBD").c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow((PAIRING_PREFIX + "A3F9XCBDE").c_str(), 3));
}

void test_draw_qr_draws_text_that_fits() {
    resetDisplay();
    ui::drawQR(&display, text(53).c_str(), 0, 0);
    TEST_ASSERT_FALSE(blank());
    // The finder pattern's top-left module.
    TEST_ASSERT_TRUE(lit(0, 0));
}

void test_draw_qr_draws_nothing_for_text_that_does_not_fit() {
    resetDisplay();
    ui::drawQR(&display, text(54).c_str(), 0, 0);
    TEST_ASSERT_TRUE(blank());
    ui::drawQR(&display, text(100).c_str(), 0, 0);
    TEST_ASSERT_TRUE(blank());
    ui::drawQR(&display, text(8192).c_str(), 0, 0);
    TEST_ASSERT_TRUE(blank());
}

void test_text_page_draws_a_qr_that_fits() {
    const std::string url = text(53);
    ui::TextPage page;
    page.qrUrl = url.c_str();
    drawPage(page);
    TEST_ASSERT_FALSE(blank());
    // Version 3 at scale 2 is 58 pixels, in the bottom-right corner.
    TEST_ASSERT_TRUE(lit(128 - 58, 64 - 58));
}

void test_text_page_with_a_100_character_qr_url_draws_no_qr() {
    const std::string url = text(100);
    ui::TextPage page;
    page.qrUrl = url.c_str();
    drawPage(page);
    TEST_ASSERT_TRUE(blank());

    const std::string justOver = text(54);
    page.qrUrl = justOver.c_str();
    drawPage(page);
    TEST_ASSERT_TRUE(blank());
}

void test_pairing_page_without_room_for_the_qr_still_shows_the_code() {
    const std::string code = "A3F9XCBDE2";
    const std::string url = PAIRING_PREFIX + code;
    ui::TextPage withUrl = ui::pages::pairingPage;
    withUrl.subtitle = code.c_str();
    withUrl.qrUrl = url.c_str();
    ui::TextPage withoutUrl = ui::pages::pairingPage;
    withoutUrl.subtitle = code.c_str();

    // The page is drawn as if it had no QR code: title, code and body at
    // full width.
    drawPage(withoutUrl);
    TEST_ASSERT_FALSE(blank());
    TEST_ASSERT_TRUE(sameAsDrawn(withUrl));

    // With a 6-character code the QR code is drawn.
    const std::string fits = PAIRING_PREFIX + "A3F9XC";
    withUrl.subtitle = "A3F9XC";
    withUrl.qrUrl = fits.c_str();
    drawPage(withUrl);
    TEST_ASSERT_TRUE(lit(128 - 58, 64 - 58));
}

void test_text_page_with_a_100_character_subtitle_is_cut_short() {
    // Too wide in either font, so it is drawn on two lines. Each line is
    // wider than the screen from its 31st character on, so a 62-character
    // subtitle already fills both lines.
    const std::string filled = text(62);
    ui::TextPage page;
    page.title = "Update Available";
    page.subtitle = filled.c_str();
    page.bottomText = "Click to install";
    drawPage(page);
    TEST_ASSERT_FALSE(blank());

    for (const std::size_t length : {64u, 65u, 66u, 100u, 1000u}) {
        const std::string subtitle = text(length);
        page.subtitle = subtitle.c_str();
        TEST_ASSERT_TRUE_MESSAGE(sameAsDrawn(page), subtitle.c_str());
    }
}

void test_text_page_with_a_short_subtitle_is_unchanged() {
    // Fits in the medium font: one line, as before.
    ui::TextPage page;
    page.title = "Update Available";
    page.subtitle = "1.0.77";
    page.bottomText = "Click to install";
    drawPage(page);
    TEST_ASSERT_FALSE(blank());

    // Split in two halves, both under the buffer's size.
    const std::string twoLines = text(40);
    page.subtitle = twoLines.c_str();
    drawPage(page);
    TEST_ASSERT_FALSE(blank());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_byte_capacity_at_low_matches_the_specification);
    RUN_TEST(test_fits_version_three_up_to_53_bytes);
    RUN_TEST(test_does_not_fit_unknown_versions_or_no_text);
    RUN_TEST(test_reads_no_further_than_one_byte_past_the_capacity);
    RUN_TEST(test_the_firmware_qr_texts_fit_version_three);
    RUN_TEST(test_draw_qr_draws_text_that_fits);
    RUN_TEST(test_draw_qr_draws_nothing_for_text_that_does_not_fit);
    RUN_TEST(test_text_page_draws_a_qr_that_fits);
    RUN_TEST(test_text_page_with_a_100_character_qr_url_draws_no_qr);
    RUN_TEST(test_pairing_page_without_room_for_the_qr_still_shows_the_code);
    RUN_TEST(test_text_page_with_a_100_character_subtitle_is_cut_short);
    RUN_TEST(test_text_page_with_a_short_subtitle_is_unchanged);
    return UNITY_END();
}
