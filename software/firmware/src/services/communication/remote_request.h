#ifndef OSSM_COMMUNICATION_REMOTE_REQUEST_H
#define OSSM_COMMUNICATION_REMOTE_REQUEST_H

#include <atomic>
#include <string>

// What a request from a Bluetooth remote (a RADR, the RAD App, the
// dashboard) may do in each state of the machine. No hardware dependencies,
// so it is tested natively.
//
// Three things went wrong before these rules (reproduced on the test rigs,
// 2026-12-09):
//  - The remote's link dropping while the OSSM homed sent the OSSM "go to
//    the menu", which cancelled homing and left it unhomed. The remote's
//    next mode request then started homing again: to the user the machine
//    "reset" and ran into its end stop a second time.
//  - A remote's own "go to the menu" (a RADR sends one each time its main
//    menu opens) did the same.
//  - A mode request is a press on the highlighted menu entry. On the error
//    page the first press opens help and the second restarts the processor,
//    so a remote that asked for a mode twice restarted an OSSM that had
//    failed to home, and did so again after every failed boot.
namespace remote_request {

inline bool startsWith(const std::string &text, const char *prefix) {
    return text.rfind(prefix, 0) == 0;
}

/// Boot ("idle") and both homing passes. The machine goes to its menu by
/// itself when homing ends.
inline bool isHoming(const std::string &state) {
    return state == "idle" || startsWith(state, "homing");
}

/// A play mode, its preflight page included.
inline bool isPlayMode(const std::string &state) {
    return startsWith(state, "strokeEngine") ||
           startsWith(state, "simplePenetration") ||
           startsWith(state, "streaming");
}

enum class MenuRequest {
    Leave,        // leave the current page or mode for the menu
    AfterHoming,  // homing is running: it ends in the menu, do not cancel it
};

/// A remote asked for the menu (go:menu, target.menu), or its link dropped.
/// Homing is the machine's own calibration and nobody's motion to stop: it
/// is cancelled only by a stop (a long press on the machine, an emergency
/// stop, target.emergencyStop), never by a menu request or a lost link.
inline MenuRequest menuRequest(const std::string &state) {
    return isHoming(state) ? MenuRequest::AfterHoming : MenuRequest::Leave;
}

enum class ModeRequest {
    Press,           // in the menu: press that mode's entry
    LeaveThenPress,  // on an info page: back to the menu first, then press
    Ignore,          // the press would mean something else here
};

/// What a remote's mode request (go:strokeEngine, go:simplePenetration,
/// go:streaming, go:warmUp) does. It is a press on that mode's menu entry,
/// and only the menu turns a press into the mode. While homing the press
/// does nothing and the remote asks again once the menu is up. On the error
/// page a press opens help and the next one restarts the processor; in a
/// play mode it switches the knob to the next control. Neither is what the
/// remote asked for.
inline ModeRequest modeRequest(const std::string &state) {
    if (state == "menu.idle") return ModeRequest::Press;
    if (isHoming(state) || isPlayMode(state) || startsWith(state, "error") ||
        startsWith(state, "restart"))
        return ModeRequest::Ignore;
    return ModeRequest::LeaveThenPress;
}

/// True when a remote may open a menu page (pairing, update, Wi-Fi, help) in
/// `state`. Getting there means leaving the current page first: that would
/// cancel homing, and on the error page the presses that leave it restart
/// the processor. Restart itself is a recovery action and stays available
/// everywhere.
/// True when a requested restart has to stop a homing run first: the state
/// machine has no menu transition out of homing, so the presses that reach
/// the Restart entry would go nowhere and the remote, already told the
/// restart is coming, would wait for nothing.
inline bool restartStopsHoming(const std::string &state) {
    return startsWith(state, "homing.");
}

// A remote's choice of a menu entry, held for the one button press that
// carries it. The menu's own task writes the highlighted entry too (when it
// starts, when the encoder turns, when an OSSM HAT appears), and it runs on
// the other core: a remote that entered the menu and pressed at once had its
// choice overwritten in between, so a restart asked for during homing
// pressed "Simple Penetration" and the machine homed again (Test Rig
// Thailand, 2026-12-09). The press reads the remote's choice from here.
class RemotePick {
   public:
    void set(int option) { pick_.store(option); }
    void clear() { pick_.store(none); }
    // The entry a press selects: the remote's while it holds one.
    int pressed(int highlighted) const {
        const int pick = pick_.load();
        return pick == none ? highlighted : pick;
    }

   private:
    static constexpr int none = -1;
    std::atomic<int> pick_{none};
};


inline bool menuActionAllowed(const std::string &state, bool isRestart) {
    if (isRestart) return true;
    return !isHoming(state) && !startsWith(state, "error");
}

}  // namespace remote_request

#endif  // OSSM_COMMUNICATION_REMOTE_REQUEST_H
