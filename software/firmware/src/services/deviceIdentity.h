#ifndef OSSM_SERVICES_DEVICE_IDENTITY_H
#define OSSM_SERVICES_DEVICE_IDENTITY_H

#include <Arduino.h>

#include "broker_identity.h"

// This OSSM's own secret and broker login, kept in NVS namespace "identity"
// (see lib/OSSMLogic/src/broker_identity.h). Never log either value.

struct BrokerLogin {
    char username[broker_identity::kLoginChars + 1] = {};
    char password[broker_identity::kPasswordMaxChars + 1] = {};
};

// Reads what NVS holds. Call once at boot, from a task with room for an NVS
// read; the getters below read it again if nobody did.
void loadDeviceIdentity();

// The secret sent with every sign-in. Made the first time it is needed (call
// it only while Wi-Fi is up: the random generator then has the radio's
// entropy) and stored before it is ever sent. Empty when NVS could not keep
// it: a secret the OSSM cannot present again must never reach the dashboard.
String deviceSecret();

// The broker login the dashboard gave this OSSM, if any.
bool storedBrokerLogin(BrokerLogin &out);

// Calls `use` with the stored login (nullptr when there is none) under this
// module's lock, without copying it. `use` must not call back into this
// module.
void withBrokerLogin(void (*use)(const BrokerLogin *login, void *context), void *context);

// A login from a sign-in answer. Stored when it is well formed and differs
// from the one held; returns true then. A login that NVS cannot keep is not
// used either.
bool offerBrokerLogin(const char *username, const char *password);

// Changes whenever a different login is stored.
uint32_t brokerLoginGeneration();

#endif  // OSSM_SERVICES_DEVICE_IDENTITY_H
