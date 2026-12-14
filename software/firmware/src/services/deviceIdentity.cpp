#include "deviceIdentity.h"

#include <Preferences.h>
#include <esp_log.h>
#include <esp_system.h>

#include <atomic>
#include <cstring>
#include <mutex>

namespace {

constexpr const char *kNamespace = "identity";
constexpr const char *kSecretKey = "secret";
// "<username>:<password>" in one key, so a login is written in one piece.
constexpr const char *kLoginKey = "broker";
constexpr size_t kJoinedChars = broker_identity::kLoginChars + 1 + broker_identity::kPasswordMaxChars;

std::mutex identityLock;
bool loaded = false;        // identityLock
bool secretFailed = false;  // identityLock: NVS refused it once this boot
char secret[broker_identity::kSecretChars + 1] = {};  // identityLock
BrokerLogin login;                                     // identityLock
std::atomic<uint32_t> generation{0};

void wipe(void *data, size_t size) {
    volatile uint8_t *bytes = static_cast<volatile uint8_t *>(data);
    while (size--) *bytes++ = 0;
}

// Reads `key` into `out`, or leaves it empty.
void readKey(Preferences &prefs, const char *key, char *out, size_t size) {
    out[0] = '\0';
    if (!prefs.isKey(key)) return;
    if (prefs.getString(key, out, size) == 0) out[0] = '\0';
}

void loadLocked() {
    if (loaded) return;
    loaded = true;
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) {
        ESP_LOGE("IDENTITY", "Identity storage could not be opened");
        return;
    }
    readKey(prefs, kSecretKey, secret, sizeof secret);
    char joined[kJoinedChars + 1];
    readKey(prefs, kLoginKey, joined, sizeof joined);
    prefs.end();

    if (!broker_identity::isSecret(secret)) secret[0] = '\0';

    char *colon = strchr(joined, ':');
    if (colon != nullptr) {
        *colon = '\0';
        if (broker_identity::isLoginName(joined) && broker_identity::isLoginPassword(colon + 1)) {
            strncpy(login.username, joined, sizeof login.username - 1);
            strncpy(login.password, colon + 1, sizeof login.password - 1);
        }
    }
    wipe(joined, sizeof joined);
    ESP_LOGI("IDENTITY", "Identity: secret %s, broker login %s", secret[0] ? "held" : "none",
             login.username[0] ? "held" : "none");
}

// Writes `value` and reads it back: a value is used only once NVS gives it
// back as written.
bool storeLocked(const char *key, const char *value) {
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    const size_t length = strlen(value);
    bool stored = prefs.putString(key, value) == length;
    if (stored) {
        char back[kJoinedChars + 1];
        stored = prefs.getString(key, back, sizeof back) == length + 1 && strcmp(back, value) == 0;
        wipe(back, sizeof back);
    }
    prefs.end();
    return stored;
}

void createSecretLocked() {
    uint8_t bytes[broker_identity::kSecretBytes];
    esp_fill_random(bytes, sizeof bytes);
    char made[broker_identity::kSecretChars + 1];
    broker_identity::encodeSecret(bytes, made);
    wipe(bytes, sizeof bytes);
    if (storeLocked(kSecretKey, made)) {
        memcpy(secret, made, sizeof secret);
        ESP_LOGW("IDENTITY", "Device secret created");
    } else {
        secretFailed = true;
        ESP_LOGE("IDENTITY", "Device secret could not be stored; signing in without one");
    }
    wipe(made, sizeof made);
}

}  // namespace

void loadDeviceIdentity() {
    std::lock_guard<std::mutex> lock(identityLock);
    loadLocked();
}

String deviceSecret() {
    std::lock_guard<std::mutex> lock(identityLock);
    loadLocked();
    if (secret[0] == '\0' && !secretFailed) createSecretLocked();
    return String(secret);
}

bool storedBrokerLogin(BrokerLogin &out) {
    std::lock_guard<std::mutex> lock(identityLock);
    loadLocked();
    if (login.username[0] == '\0') return false;
    out = login;
    return true;
}

void withBrokerLogin(void (*use)(const BrokerLogin *login, void *context), void *context) {
    std::lock_guard<std::mutex> lock(identityLock);
    loadLocked();
    use(login.username[0] != '\0' ? &login : nullptr, context);
}

bool offerBrokerLogin(const char *username, const char *password) {
    if (!broker_identity::isLoginName(username) || !broker_identity::isLoginPassword(password)) {
        ESP_LOGW("IDENTITY", "Sign-in answer's broker login is not in the expected form; kept the one held");
        return false;
    }
    std::lock_guard<std::mutex> lock(identityLock);
    loadLocked();
    if (strcmp(login.username, username) == 0 && strcmp(login.password, password) == 0) {
        return false;
    }
    char joined[kJoinedChars + 1];
    snprintf(joined, sizeof joined, "%s:%s", username, password);
    const bool stored = storeLocked(kLoginKey, joined);
    wipe(joined, sizeof joined);
    if (!stored) {
        ESP_LOGE("IDENTITY", "Broker login could not be stored; kept the one held");
        return false;
    }
    const bool replaced = login.username[0] != '\0';
    wipe(&login, sizeof login);
    strncpy(login.username, username, sizeof login.username - 1);
    strncpy(login.password, password, sizeof login.password - 1);
    generation.fetch_add(1);
    ESP_LOGW("IDENTITY", "Broker login %s", replaced ? "replaced" : "stored");
    return true;
}

uint32_t brokerLoginGeneration() { return generation.load(); }
