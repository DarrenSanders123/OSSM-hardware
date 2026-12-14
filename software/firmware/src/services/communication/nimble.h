#ifndef OSSM_NIMBLE_H
#define OSSM_NIMBLE_H

#include <NimBLEDevice.h>
#include "ossm/streaming/drawn_pattern.h"
#include <NimBLEServer.h>
#include <esp_log.h>

void bleReleaseForTls();
void bleResumeAfterTls();

#define SERVICE_UUID "522b443a-4f53-534d-0001-420badbabe69"

// **********************************************************
// SYSTEM CHARACTERISTICS
// - Range: 0002-0FFF
// **********************************************************
// Pairing characteristic: read device info, write WiFi credentials.
// Used by the dashboard BLE one-click pairing flow.
#define CHARACTERISTIC_PAIRING_UUID "522b443a-4f53-534d-0010-420badbabe69"

// **********************************************************
// Command and Configuration Characteristics
// - Range: 1000-1FFF
// - Description: These are writable and change the config of the device.
// **********************************************************
#define CHARACTERISTIC_UUID "522b443a-4f53-534d-1000-420badbabe69"
#define CHARACTERISTIC_SPEED_KNOB_CONFIG_UUID \
    "522b443a-4f53-534d-1010-420badbabe69"
#define CHARACTERISTIC_WIFI_CONFIG_UUID \
    "522b443a-4f53-534d-1020-420badbabe69"
#define CHARACTERISTIC_LATENCY_COMPENSATION_CONFIG_UUID \
    "522b443a-4f53-534d-1030-420badbabe69"
#define CHARACTERISTIC_RENAME_CONFIG_UUID \
    "522b443a-4f53-534d-1040-420badbabe69"
// **********************************************************
// State Characteristics
// - Range: 2000-2FFF
// - Description: Read and subscribe to the current state of the
// device.
// **********************************************************

// Clients should read the current state from this char.
#define CHARACTERISTIC_STATE_UUID "522b443a-4f53-534d-2000-420badbabe69"

// ************************************************
// Pattern Characteristics
// - Range: 3000-3FFF
// - Description: Read and request information about patterns on this device.
// ************************************************
#define CHARACTERISTIC_PATTERNS_UUID "522b443a-4f53-534d-3000-420badbabe69"
#define CHARACTERISTIC_GET_PATTERN_DATA_UUID \
    "522b443a-4f53-534d-3010-420badbabe69"

// ************************************************
// GPIO Characteristics
// - Range: 4000-4FFF
// - Description: Read and request information about patterns on this device.
// ************************************************
#define CHARACTERISTIC_GPIO_UUID "522b443a-4f53-534d-4000-420badbabe69"

// ************************************************
// ****************** ETC *************************
// ************************************************
#define MANUFACTURER_NAME_UUID "2A29"    // Standard UUID for manufacturer name
#define SYSTEM_ID_UUID "2A23"            // Standard UUID for system ID
#define DEVICE_INFO_SERVICE_UUID "180A"  // Device Information Service

extern NimBLEServer* pServer;

// A valid legacy command (go:/set:/stream:) or a RAD BLE motion request
// arrived on `connHandle` (0xffff when the sender is unknown). Motion
// commands make that link the motion owner and cancel a running disconnect
// ramp-down.
bool enqueueLegacyBleCommand(uint16_t connection, const std::string &command);
void noteBleMotionCommand(uint16_t connHandle, const std::string& command);

streaming::PatternStart startBlePattern(uint16_t connection, const char *samples,
                                       size_t length, uint32_t periodMs, drawn_pattern::SampleFormat format,
                                       std::unique_ptr<drawn_pattern::Modifiers> modifiers);

bool renewBlePattern(uint16_t connection);
bool setLeasedBleSensation(uint16_t connection, uint8_t value);
bool setLeasedBleSpeed(uint16_t connection, float value, bool selectBleSource);

void nimbleLoop(void* pvParameters);
void initNimble();

#endif  // OSSM_NIMBLE_H
