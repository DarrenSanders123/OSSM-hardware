#ifndef OSSM_STATE_MENU_H
#define OSSM_STATE_MENU_H

#include "constants/Menu.h"
#include "services/communication/remote_request.h"

/**
 * Menu state - tracks current menu selection
 */
struct MenuState {
    Menu currentOption = Menu::SimplePenetration;
    // A remote's choice for the press it is making (pressMenuEntryForRemote).
    remote_request::RemotePick remotePick;
};

// Presses the menu's button on `option` for a remote. Use this instead of
// writing currentOption and sending ButtonPress: the menu's task can write
// currentOption in between. False when the press was not taken.
bool pressMenuEntryForRemote(Menu option);

extern MenuState menuState;

#endif  // OSSM_STATE_MENU_H
