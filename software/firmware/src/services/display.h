#ifndef OSSM_SOFTWARE_DISPLAY_H
#define OSSM_SOFTWARE_DISPLAY_H
#include <U8g2lib.h>

#include "constants/Pins.h"
#include "freertos/semphr.h"
#include "utils/RecursiveMutex.h"

#pragma once
/**
 * Welcome to our display service.
 *
 * Here are some documents that might help you to start drawing with this
 * library:
 *
 * https://github.com/olikraus/u8g2/wiki/u8g2reference
 *
 * And here's a list of all U8G2 fonts:
 *
 * https://github.com/olikraus/u8g2/wiki/fntlistallplain
 */

extern U8G2_SSD1306_128X64_NONAME_F_HW_I2C display;
extern SemaphoreHandle_t displayMutex;

void initDisplay();

// How a page reaches the panel
//
// A page draws its whole picture into U8g2's buffer (every ui::draw* starts by
// clearing it) and calls flushDisplay(). The flush draws the header icons on
// top, then sends only the 8x8 tiles that differ from what the panel already
// shows (lib/OSSMLogic/src/display_diff.h), so a bar that moved costs a couple
// of milliseconds on the I2C bus instead of a 30 ms full frame. Hold
// displayMutex around the draw and the flush.
void flushDisplay();

// Older call sites: the arguments named the region to send. Every flush now
// compares the whole buffer, so they no longer matter.
void refreshPage(bool includeFooter = false, bool includeHeader = false);

// Resends one tile row of the picture, taking the rows in turn, so a panel
// that was disturbed (cable noise) is repaired within two seconds even where
// the picture has not changed. Hold displayMutex.
void scrubDisplay();

// Drawn over every page at flush time. The header bar registers its icons.
void setDisplayOverlay(void (*draw)());

// Whose page is on screen
//
// A state-machine action that puts up a new page claims the screen. A task
// still drawing the previous page compares its own claim under displayMutex
// and stops, so it can never draw over the page that replaced it.
uint32_t claimScreen();
bool ownsScreen(uint32_t claim);

// One-shot pages: claim the screen and take the display (false when it stays
// busy), draw, then endPage() to flush and release.
bool beginPage(uint32_t waitMs = 500);
void endPage();

#endif  // OSSM_SOFTWARE_DISPLAY_H
