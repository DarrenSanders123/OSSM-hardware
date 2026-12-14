#ifndef LOCKBOX_MQTT_H
#define LOCKBOX_MQTT_H

#include <WiFi.h>
#include <mqtt_client.h>

extern bool mqttConnected;
extern esp_mqtt_client_handle_t mqttClient;
extern String sessionId;

// Creates the client and starts it. False when the client could not be
// created (no internal RAM right now): ask again later.
bool initMQTT();

// Ask for MQTT to be brought up. Safe from any task, any number of times: the
// client is created once, in a short-lived task of its own, and both that and
// the client's own task are tried again every few seconds while internal RAM
// cannot hold them.
void requestMqttStart();

// A TLS job or a homing run needs the heap MQTT's session holds. Every pause
// is matched by one resume; MQTT runs only while nobody holds a pause, and a
// start asked for during a pause waits for the last resume.
void mqttPause();
void mqttResume();

// True while MQTT has been asked for and has no broker session: not created
// yet, connecting, reconnecting, or paused. Its TLS handshake can take the
// heap at any moment, so background TLS work waits for the session first.
bool mqttStartingUp();
// Told by the Bluetooth server whenever its number of links changes: the
// broker's start budget is higher while a central is linked.
void mqttCentralLinked(bool linked);

// Where this OSSM publishes its state: ossm/<login> while the client signs in
// with the OSSM's own broker login, ossm/<MAC> with the build's login.
String mqttTopic();

#endif  // LOCKBOX_MQTT_H
