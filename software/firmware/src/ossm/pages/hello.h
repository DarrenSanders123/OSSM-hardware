#ifndef OSSM_PAGES_HELLO_H
#define OSSM_PAGES_HELLO_H

namespace pages {

/**
 * Draw the hello/splash screen animation
 * Shows OSSM letters bouncing, then R&D logo, then Kinky Makers logo
 */
void drawHello();

/**
 * The "measuring stroke" page for a homing run after boot. At boot the
 * animation above is already showing and ends on the same page.
 */
void drawHoming();

}  // namespace pages

#endif  // OSSM_PAGES_HELLO_H
