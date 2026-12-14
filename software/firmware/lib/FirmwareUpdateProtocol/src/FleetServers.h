#pragma once

// The fleet server may be known by two addresses (FLEET_SERVER and
// FLEET_SERVER_ALT, see fleet_build.py), so a device stays reachable when one
// domain lapses. Whichever answered last is used; a failed attempt tries the
// other one.
#ifdef FLEET_SERVER

#include <cstring>

#ifndef FLEET_SERVER_ALT
#define FLEET_SERVER_ALT FLEET_SERVER
#endif

namespace fleetServers {

constexpr int COUNT = 2;

inline const char *url(int index) {
    return index == 0 ? FLEET_SERVER : FLEET_SERVER_ALT;
}

inline int &chosen() {
    static int index = 0;
    return index;
}

inline bool hasAlternative() { return std::strcmp(url(0), url(1)) != 0; }

// Runs `attempt(baseUrl)` against the address in use, then against the other
// one. The address that works is kept for next time.
template <typename Attempt>
bool withFailover(Attempt attempt) {
    const int first = chosen();
    if (attempt(url(first))) return true;
    if (!hasAlternative() || !attempt(url(1 - first))) return false;
    chosen() = 1 - first;
    return true;
}

}  // namespace fleetServers

#endif
