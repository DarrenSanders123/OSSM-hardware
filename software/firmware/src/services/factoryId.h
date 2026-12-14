#pragma once

// The factory device ID from the user eFuse (factoryIdRecord.h), read once at
// boot and kept. Serial reports print it as "factory_id" beside the MAC
// "device_id". It never replaces the MAC and takes no part in sign-in, MQTT,
// the cloud or Bluetooth.

// Reads and checks the record; later calls do nothing. Call it from setup()
// before any task that reports it starts.
void loadFactoryId();
// "1234-5678-9ABC" for a valid record; otherwise "none" (an empty region),
// "foreign" (other data) or "unreadable". Loads the record on first use.
const char* factoryIdText();
