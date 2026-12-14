#ifndef OSSM_UTILS_FIRMWARE_MD5_H
#define OSSM_UTILS_FIRMWARE_MD5_H

#include <Arduino.h>

// The running image's MD5 (pairing) and SHA-256 (boot record, MQTT), ready
// before communications start.
//
// ESP.getSketchMD5() allocates a multi-KB buffer with new[]; called later
// from the NimBLE host task (pairing characteristic read) or the pairing
// poll, that allocation fails under BLE+MQTT+Wi-Fi and the C++ runtime aborts
// the device (seen on 1.0.51, 1.0.58 and this branch, 2026-09-09). So both
// are read once in setup(), by cacheSketchMd5().
//
// Hashing 2 MB of flash twice took 3.4 s of every start-up, before homing
// could begin (MD5 2.3 s, SHA-256 1.1 s; Test Rig Thailand, 2026-12-11). An
// image never changes, so the two values are stored in NVS under the image's
// own identity (the SHA-256 of its ELF file, which the build writes into the
// app description) and hashed again only when a different image runs.
//
// The first start of a new image (after a flash or an update) used to hash it
// before homing, so the machine stood still for about 5 s. setup() now only
// reads the stored values (loadStoredImageHashes); when there are none, the
// communication task hashes the image once the boot homing run is over and
// before Bluetooth, Wi-Fi and MQTT start (main.cpp).
bool loadStoredImageHashes();
bool imageHashesReady();
void cacheSketchMd5();
const String &sketchMd5();
// 64 hex characters, or empty if the image could not be hashed.
const String &runningImageSha256Hex();

#endif  // OSSM_UTILS_FIRMWARE_MD5_H
