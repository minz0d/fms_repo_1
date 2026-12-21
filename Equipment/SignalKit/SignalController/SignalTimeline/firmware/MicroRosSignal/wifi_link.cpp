#ifdef AMODE_SIGNAL_WIFI

#include "wifi_link.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <micro_ros_arduino.h>

namespace {
constexpr uint16_t kAgentPort = 8888;
constexpr char kConfigNamespace[] = "amode-signal";
constexpr char kConfigKey[] = "wifi-v1";

struct WifiConfig {
  char ssid[33];
  char password[65];
  char agent[16];
};

WifiConfig config{};
micro_ros_agent_locator locator{};
char line[224];
size_t used = 0;
bool overflow = false;
bool configured = false;

int hexDigit(char digit) {
  if (digit >= '0' && digit <= '9') return digit - '0';
  if (digit >= 'a' && digit <= 'f') return digit - 'a' + 10;
  return -1;
}

bool decodeHex(const char *input, char *output, size_t capacity) {
  if (strcmp(input, "-") == 0) return true;
  const size_t length = strlen(input);
  if (length % 2 || length / 2 >= capacity) return false;
  for (size_t index = 0; index < length; index += 2) {
    const int high = hexDigit(input[index]);
    const int low = hexDigit(input[index + 1]);
    if (high < 0 || low < 0 || (high == 0 && low == 0)) return false;
    output[index / 2] = static_cast<char>((high << 4) | low);
  }
  output[length / 2] = '\0';
  return true;
}

bool readConfig() {
  Preferences storage;
  if (!storage.begin(kConfigNamespace, true)) return false;
  const bool found = storage.getBytesLength(kConfigKey) == sizeof(config) &&
                     storage.getBytes(kConfigKey, &config, sizeof(config)) == sizeof(config);
  storage.end();
  return found && config.ssid[0] != '\0' && config.ssid[sizeof(config.ssid) - 1] == '\0' &&
         config.password[sizeof(config.password) - 1] == '\0' &&
         config.agent[sizeof(config.agent) - 1] == '\0' && locator.address.fromString(config.agent);
}

bool saveConfig(const WifiConfig &next) {
  Preferences storage;
  if (!storage.begin(kConfigNamespace, false)) return false;
  const bool saved = storage.putBytes(kConfigKey, &next, sizeof(next)) == sizeof(next);
  storage.end();
  return saved;
}

void handleProvisioning() {
  if (strcmp(line, "WIFI_STATUS") == 0) {
    Serial.printf("WIFI_STATUS config=%s joined=%s ip=%s agent=%s port=%u status=%d\n",
                  configured ? "saved" : "none", wifiTransportReady() ? "yes" : "no",
                  WiFi.localIP().toString().c_str(), configured ? config.agent : "-", kAgentPort,
                  static_cast<int>(WiFi.status()));
    return;
  }

  char address[16], ssid[65], password[129], extra[2];
  WifiConfig next{};
  IPAddress parsed;
  if (sscanf(line, "WIFI %15s %64s %128s %1s", address, ssid, password, extra) != 3 ||
      !parsed.fromString(address) || !decodeHex(ssid, next.ssid, sizeof(next.ssid)) ||
      !next.ssid[0] || !decodeHex(password, next.password, sizeof(next.password))) {
    Serial.println("ERR WIFI_BAD_CONFIG");
    return;
  }
  strcpy(next.agent, address);
  if (!saveConfig(next)) {
    Serial.println("ERR WIFI_SAVE_FAILED");
    return;
  }
  Serial.println("OK WIFI_CONFIG_SAVED");
  Serial.flush();
  ESP.restart();
}
}  // namespace

void setupWifiTransport() {
  Serial.begin(115200);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  configured = readConfig();
  if (configured) {
    locator.port = kAgentPort;
    rmw_uros_set_custom_transport(false, &locator, arduino_wifi_transport_open,
                                 arduino_wifi_transport_close, arduino_wifi_transport_write,
                                 arduino_wifi_transport_read);
    WiFi.begin(config.ssid, config.password[0] ? config.password : nullptr);
  }
}

void pollWifiProvisioning() {
  for (size_t count = 0; count < sizeof(line) && Serial.available(); ++count) {
    const char next = static_cast<char>(Serial.read());
    if (next == '\n' || next == '\r') {
      if (overflow) Serial.println("ERR WIFI_BAD_CONFIG");
      else if (used) {
        line[used] = '\0';
        handleProvisioning();
      }
      used = 0;
      overflow = false;
    } else if (used < sizeof(line) - 1) {
      line[used++] = next;
    } else {
      overflow = true;
    }
  }
}

bool wifiTransportReady() {
  return configured && WiFi.status() == WL_CONNECTED;
}

#endif
