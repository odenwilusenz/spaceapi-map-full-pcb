#include <Arduino.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <WiFiManager.h>
#include <WiFiClientSecure.h>
#include <WiFiUdp.h>
#include <NTP.h>
#include <Adafruit_NeoPixel.h>
#include <ArduinoJson.h>
#include <FS.h>
#include <SPIFFS.h>
#ifdef FEATURE_OTA
#include <ArduinoOTA.h>
#endif

#include "spacemap.h"

#ifndef WS2812_PIN
#define WS2812_PIN 0
#endif
#define WS2812_LEN (sizeof(spaces)/sizeof(char*))
#define WS2812_BS 5

// Onboard BOOT button on ESP32-C3 Super Mini (active LOW, free at runtime)
// Short press: toggle Hotspot / Config Portal
// Long press (>= 3 s): persistently toggle Demo mode (SPIFFS state cache + ODW disco when stale)
#ifndef BOOT_BUTTON_PIN
#define BOOT_BUTTON_PIN 9
#endif
#define BOOT_DEBOUNCE_MS 40UL
#define BOOT_LONG_PRESS_MS 3000UL

#define SPACEAPI_HOST "api.spaceapi.io"
#define SPACEAPI_PORT 443
#define SPACEAPI_PATH "/"

#define DEFAULT_BRIGHTNESS_THRESH_LOWER 1000
#define DEFAULT_BRIGHTNESS_THRESH_UPPER 400
#define DEFAULT_BRIGHTNESS_MIN 10
#define DEFAULT_BRIGHTNESS_MAX 25

// ESP32-C3 Super Mini RF default: 8.5 dBm (configurable via build flag or USB CLI `txpower`)
#ifndef DEFAULT_WIFI_TX_POWER
#define DEFAULT_WIFI_TX_POWER WIFI_POWER_8_5dBm
#endif
#define CONFIG_AP_SSID "spaceapimap"
#define CONFIG_AP_PASS "12345678"
#define CONFIG_AP_CHANNEL 11

// Optional passwordless fallback WiFi (disabled by default; configurable via build flag or USB CLI `fallback`)
#ifndef DEFAULT_FALLBACK_WIFI_SSID
#define DEFAULT_FALLBACK_WIFI_SSID ""
#endif

// Default modes (persisted in SPIFFS config v4 and toggleable at runtime)
#ifndef DEFAULT_DEMO_MODE
#define DEFAULT_DEMO_MODE 0
#endif
#ifndef DEFAULT_AUTO_OPEN_WIFI
#define DEFAULT_AUTO_OPEN_WIFI 1
#endif

#define SAVED_WIFI_CONNECT_TIMEOUT_MS 15000UL
#define FALLBACK_WIFI_VISIBLE_TIMEOUT_MS 12000UL
#define FALLBACK_WIFI_HIDDEN_TIMEOUT_MS 5000UL
#define OPEN_WIFI_CONNECT_TIMEOUT_MS 7000UL
#define OPEN_WIFI_MIN_RSSI (-88)
#define OPEN_WIFI_MAX_CANDIDATES 16
#define OPEN_WIFI_MAX_ATTEMPTS 4

#define UPDATE_INTERVAL_MS 300000UL
// Mark map as stale (Odenwilusenz disco) only after >2 hours without a fresh update
// (or after a short 15 s boot grace window when booted from cached flash with no live update yet)
#define STALE_AFTER_MS (2UL * 60UL * 60UL * 1000UL)
#define BOOT_GRACE_MS 15000UL


WiFiManager wifiManager;
WiFiClientSecure client;
WiFiUDP wifiUdp;
NTP ntp(wifiUdp);

Adafruit_NeoPixel pixels(WS2812_LEN, WS2812_PIN, NEO_RGB | NEO_KHZ800);
JsonDocument filter;

// Persistent WiFiManager parameters so startConfigPortal() can be triggered from loop() safely
#ifdef FEATURE_LDR
WiFiManagerParameter *wmp_brightness_thresh_lower = nullptr;
WiFiManagerParameter *wmp_brightness_thresh_upper = nullptr;
WiFiManagerParameter *wmp_brightness_min = nullptr;
#endif
WiFiManagerParameter *wmp_brightness_max = nullptr;

volatile bool wmp_needs_config_save = false;
bool portalActive = false;
bool usingFallbackWifi = false;
bool usingRandomOpenWifi = false;
String randomOpenSsid = "";
bool usbSyncMode = false;
bool hasCachedStates = false;
bool firstUpdatePending = true;
bool verboseLogs = true;
uint32_t lastUpdateMs = 0;
uint32_t lastSuccessfulUpdateMs = 0;
bool error = false;
uint16_t failcount = 0;
int16_t odenwilusenzIdx = 4;

enum DiscoMode {
  DiscoAuto,
  DiscoForceOn,
  DiscoForceOff,
};
DiscoMode discoMode = DiscoAuto;

// BOOT button state machine
bool bootBtnWasDown = false;
bool bootBtnLongTriggered = false;
uint32_t bootBtnDownMs = 0;

// USB Serial CLI line buffer
char cliBuf[256];
size_t cliLen = 0;

enum SpaceState {
  Closed,
  Open,
  Invalid,
  Outdated,
  Blank,
};


const uint8_t config_version = 4;
struct __attribute__ ((packed)) ConfigV2 {
  uint8_t version;
  uint16_t brightness_thresh_lower;
  uint16_t brightness_thresh_upper;
  uint16_t brightness_min;
  uint16_t brightness_max;
};

struct __attribute__ ((packed)) ConfigV3 {
  uint8_t version;
  uint16_t brightness_thresh_lower;
  uint16_t brightness_thresh_upper;
  uint16_t brightness_min;
  uint16_t brightness_max;
  int8_t tx_power;
  char fallback_ssid[33];
};

struct __attribute__ ((packed)) Config {
  uint8_t version;
  uint16_t brightness_thresh_lower;
  uint16_t brightness_thresh_upper;
  uint16_t brightness_min;
  uint16_t brightness_max;
  int8_t tx_power;
  char fallback_ssid[33];
  uint8_t demo_mode;
  uint8_t auto_open_wifi;
} spiffs_config;

const uint32_t LAST_STATES_MAGIC = 0x53504143UL;  // "SPAC"
const uint8_t LAST_STATES_VERSION = 1;
struct __attribute__ ((packed)) SavedStatesFile {
  uint32_t magic;
  uint8_t version;
  uint16_t count;
  uint8_t states[WS2812_LEN];
};

SpaceState states[WS2812_LEN];

// Forward declarations
void pollSerialCli();
void handleBootButton(uint32_t nowMs);
void startPortalNonBlocking();
void stopPortalNonBlocking();
bool tryConnectSavedWifi();
bool tryConnectFallbackWifi();
bool tryConnectRandomOpenWifi();
bool updateMap();
void renderLeds(uint32_t nowMs);
#ifdef FEATURE_LDR
uint16_t ambientBrightnessToPower();
#endif

void initOdenwilusenzIdx() {
  for (uint16_t i = 0; i < WS2812_LEN; ++i) {
    if (strstr(spaces[i], "odenwilusenz") != nullptr) {
      odenwilusenzIdx = (int16_t)i;
      return;
    }
  }
}

bool isDemoMode() {
  return spiffs_config.demo_mode != 0;
}

bool shouldDisplayCachedMap() {
  return isDemoMode() && hasCachedStates;
}

bool isMapUpToDate(uint32_t nowMs) {
  if (lastSuccessfulUpdateMs == 0) {
    // Brief grace window after boot before disco starts on cached boot
    return nowMs < BOOT_GRACE_MS;
  }
  if ((nowMs - lastSuccessfulUpdateMs) > STALE_AFTER_MS) {
    return false;
  }
  return true;
}

bool shouldShowOdenwilusenzDisco(uint32_t nowMs) {
  if (discoMode == DiscoForceOn) return true;
  if (discoMode == DiscoForceOff) return false;
  return !isMapUpToDate(nowMs);
}

void saveLastStates() {
  SavedStatesFile fdata;
  fdata.magic = LAST_STATES_MAGIC;
  fdata.version = LAST_STATES_VERSION;
  fdata.count = (uint16_t)WS2812_LEN;
  for (uint16_t i = 0; i < WS2812_LEN; ++i) {
    fdata.states[i] = (uint8_t)states[i];
  }
  File f = SPIFFS.open("/last_states.bin", FILE_WRITE);
  if (!f) {
    Serial.println("[cache] Failed to open SPIFFS:/last_states.bin for writing");
    return;
  }
  f.write((uint8_t*)&fdata, sizeof(fdata));
  f.close();
  hasCachedStates = true;
  Serial.println("[cache] Saved last SpaceAPI states to SPIFFS:/last_states.bin");
}

bool loadLastStates() {
  File f = SPIFFS.open("/last_states.bin", FILE_READ);
  if (!f) {
    Serial.println("[cache] No cached SpaceAPI states found in SPIFFS.");
    return false;
  }
  if (f.size() != sizeof(SavedStatesFile)) {
    f.close();
    Serial.println("[cache] Cached states file size mismatch, ignoring.");
    return false;
  }
  SavedStatesFile fdata;
  f.read((uint8_t*)&fdata, sizeof(fdata));
  f.close();
  if (fdata.magic != LAST_STATES_MAGIC || fdata.version != LAST_STATES_VERSION || fdata.count != WS2812_LEN) {
    Serial.println("[cache] Cached states header invalid, ignoring.");
    return false;
  }
  uint16_t cntOpen = 0, cntClosed = 0, cntInvalid = 0, cntOutdated = 0, cntBlank = 0;
  for (uint16_t i = 0; i < WS2812_LEN; ++i) {
    uint8_t v = fdata.states[i];
    if (v <= (uint8_t)SpaceState::Blank) {
      states[i] = (SpaceState)v;
    } else {
      states[i] = SpaceState::Blank;
    }
    if (states[i] == SpaceState::Open) ++cntOpen;
    else if (states[i] == SpaceState::Closed) ++cntClosed;
    else if (states[i] == SpaceState::Invalid) ++cntInvalid;
    else if (states[i] == SpaceState::Outdated) ++cntOutdated;
    else ++cntBlank;
  }
  hasCachedStates = true;
  Serial.printf("[cache] Restored last SpaceAPI states from SPIFFS: open=%u closed=%u invalid=%u outdated=%u blank=%u\n",
                cntOpen, cntClosed, cntInvalid, cntOutdated, cntBlank);
  return true;
}

String savedSsid = "";
String savedPass = "";
bool hasSavedWifi = false;

void loadSavedWifiFromNvs() {
  wifi_config_t conf;
  memset(&conf, 0, sizeof(conf));
  if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK && conf.sta.ssid[0] != 0) {
    char s[33] = {0};
    char p[65] = {0};
    memcpy(s, conf.sta.ssid, 32);
    memcpy(p, conf.sta.password, 64);
    savedSsid = String(s);
    savedPass = String(p);
    hasSavedWifi = true;
  } else {
    savedSsid = "";
    savedPass = "";
    hasSavedWifi = false;
  }
}

const char* wifiStatusToStr(wl_status_t st) {
  switch (st) {
    case WL_NO_SHIELD: return "AP_ONLY";
    case WL_IDLE_STATUS: return "IDLE";
    case WL_NO_SSID_AVAIL: return "NO_SSID_AVAIL";
    case WL_SCAN_COMPLETED: return "SCAN_COMPLETED";
    case WL_CONNECTED: return "CONNECTED";
    case WL_CONNECT_FAILED: return "CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION_LOST";
    case WL_DISCONNECTED: return "DISCONNECTED";
    default: return "UNKNOWN";
  }
}

const char* encTypeToStr(wifi_auth_mode_t enc) {
  switch (enc) {
    case WIFI_AUTH_OPEN: return "OPEN";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA";
    case WIFI_AUTH_WPA2_PSK: return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "802.1X";
    case WIFI_AUTH_WPA3_PSK: return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
    default: return "OTHER";
  }
}

void applyWifiTxPower(const char* context) {
  WiFi.setSleep(false);
  wifi_power_t pwr = (wifi_power_t)spiffs_config.tx_power;
  if (WiFi.setTxPower(pwr)) {
    if (verboseLogs) {
      Serial.printf("[wifi] TX power set to %.1f dBm (%s)\n", spiffs_config.tx_power * 0.25f, context);
    }
  }
}

void showSetupIndicator() {
  if (shouldDisplayCachedMap()) {
    renderLeds(millis());
    return;
  }
  pixels.clear();
  pixels.setPixelColor(0, pixels.Color(DEFAULT_BRIGHTNESS_MIN, 0, DEFAULT_BRIGHTNESS_MIN));
  pixels.show();
}

void writeConfig() {
  File f = SPIFFS.open("/spaceapi.bin", FILE_WRITE);
  if (!f) {
    Serial.println("[cfg] Failed to open SPIFFS:/spaceapi.bin for writing");
    return;
  }
  f.write((uint8_t *) &spiffs_config, sizeof(spiffs_config));
  f.close();
  Serial.println("[cfg] Wrote config to SPIFFS:/spaceapi.bin");
}

void writeDefaultConfig() {
  memset(&spiffs_config, 0, sizeof(spiffs_config));
  spiffs_config.version = config_version;
  spiffs_config.brightness_thresh_lower = DEFAULT_BRIGHTNESS_THRESH_LOWER;
  spiffs_config.brightness_thresh_upper = DEFAULT_BRIGHTNESS_THRESH_UPPER;
  spiffs_config.brightness_min = DEFAULT_BRIGHTNESS_MIN;
  spiffs_config.brightness_max = DEFAULT_BRIGHTNESS_MAX;
  spiffs_config.tx_power = (int8_t)DEFAULT_WIFI_TX_POWER;
  strncpy(spiffs_config.fallback_ssid, DEFAULT_FALLBACK_WIFI_SSID, sizeof(spiffs_config.fallback_ssid) - 1);
  spiffs_config.demo_mode = DEFAULT_DEMO_MODE ? 1 : 0;
  spiffs_config.auto_open_wifi = DEFAULT_AUTO_OPEN_WIFI ? 1 : 0;
  writeConfig();
}

void loadConfig() {
  Serial.println("[cfg] Loading config from SPIFFS:/spaceapi.bin");
  File f = SPIFFS.open("/spaceapi.bin", FILE_READ);
  if (!f) {
    writeDefaultConfig();
    f = SPIFFS.open("/spaceapi.bin", FILE_READ);
  }
  uint8_t ver = 0;
  f.read(&ver, sizeof(ver));
  if (ver == 2 && f.size() == sizeof(ConfigV2)) {
    ConfigV2 v2;
    f.seek(0);
    f.read((uint8_t *) &v2, sizeof(v2));
    f.close();
    memset(&spiffs_config, 0, sizeof(spiffs_config));
    spiffs_config.version = config_version;
    spiffs_config.brightness_thresh_lower = v2.brightness_thresh_lower;
    spiffs_config.brightness_thresh_upper = v2.brightness_thresh_upper;
    spiffs_config.brightness_min = v2.brightness_min;
    spiffs_config.brightness_max = v2.brightness_max;
    spiffs_config.tx_power = (int8_t)DEFAULT_WIFI_TX_POWER;
    strncpy(spiffs_config.fallback_ssid, DEFAULT_FALLBACK_WIFI_SSID, sizeof(spiffs_config.fallback_ssid) - 1);
    spiffs_config.demo_mode = DEFAULT_DEMO_MODE ? 1 : 0;
    spiffs_config.auto_open_wifi = DEFAULT_AUTO_OPEN_WIFI ? 1 : 0;
    writeConfig();
    Serial.println("[cfg] Migrated config v2 -> v4");
  } else if (ver == 3 && f.size() == sizeof(ConfigV3)) {
    ConfigV3 v3;
    f.seek(0);
    f.read((uint8_t *) &v3, sizeof(v3));
    f.close();
    memset(&spiffs_config, 0, sizeof(spiffs_config));
    spiffs_config.version = config_version;
    spiffs_config.brightness_thresh_lower = v3.brightness_thresh_lower;
    spiffs_config.brightness_thresh_upper = v3.brightness_thresh_upper;
    spiffs_config.brightness_min = v3.brightness_min;
    spiffs_config.brightness_max = v3.brightness_max;
    spiffs_config.tx_power = v3.tx_power;
    memcpy(spiffs_config.fallback_ssid, v3.fallback_ssid, sizeof(spiffs_config.fallback_ssid));
    spiffs_config.fallback_ssid[sizeof(spiffs_config.fallback_ssid) - 1] = '\0';
    spiffs_config.demo_mode = DEFAULT_DEMO_MODE ? 1 : 0;
    spiffs_config.auto_open_wifi = DEFAULT_AUTO_OPEN_WIFI ? 1 : 0;
    writeConfig();
    Serial.println("[cfg] Migrated config v3 -> v4");
  } else if (ver != config_version || f.size() != sizeof(spiffs_config)) {
    f.close();
    writeDefaultConfig();
  } else {
    f.seek(0);
    f.read((uint8_t *) &spiffs_config, sizeof(spiffs_config));
    f.close();
    spiffs_config.fallback_ssid[sizeof(spiffs_config.fallback_ssid) - 1] = '\0';
  }
  Serial.println("[cfg] Loaded config:");
  Serial.printf("  version: %u\n", spiffs_config.version);
  Serial.printf("  mode: %s\n", isDemoMode() ? "DEMO (persistent cache)" : "NORMAL");
  Serial.printf("  auto_open_wifi: %s\n", spiffs_config.auto_open_wifi ? "on" : "off");
  Serial.printf("  brightness_thresh_lower: %u\n", spiffs_config.brightness_thresh_lower);
  Serial.printf("  brightness_thresh_upper: %u\n", spiffs_config.brightness_thresh_upper);
  Serial.printf("  brightness_min: %u\n", spiffs_config.brightness_min);
  Serial.printf("  brightness_max: %u\n", spiffs_config.brightness_max);
  Serial.printf("  tx_power: %.1f dBm (raw=%d)\n", spiffs_config.tx_power * 0.25f, spiffs_config.tx_power);
  Serial.printf("  fallback_ssid: %s\n", spiffs_config.fallback_ssid[0] ? spiffs_config.fallback_ssid : "(disabled)");
}

void wmp_save_config_callback() {
  wmp_needs_config_save = true;
}

void refreshPortalParameterValues() {
#ifdef FEATURE_LDR
  wmp_brightness_thresh_lower->setValue(String(spiffs_config.brightness_thresh_lower).c_str(), 6);
  wmp_brightness_thresh_upper->setValue(String(spiffs_config.brightness_thresh_upper).c_str(), 6);
  wmp_brightness_min->setValue(String(spiffs_config.brightness_min).c_str(), 4);
#endif
  wmp_brightness_max->setValue(String(spiffs_config.brightness_max).c_str(), 4);
}

void savePortalParamsIfNeeded() {
  if (!wmp_needs_config_save) {
    return;
  }
  wmp_needs_config_save = false;
#ifdef FEATURE_LDR
  spiffs_config.brightness_thresh_lower = atol(wmp_brightness_thresh_lower->getValue());
  spiffs_config.brightness_thresh_upper = atol(wmp_brightness_thresh_upper->getValue());
  spiffs_config.brightness_min = atol(wmp_brightness_min->getValue());
#endif  // FEATURE_LDR
  spiffs_config.brightness_max = atol(wmp_brightness_max->getValue());
  writeConfig();
}

void setDemoMode(bool enabled, bool withVisualFeedback) {
  spiffs_config.demo_mode = enabled ? 1 : 0;
  writeConfig();
  Serial.printf("[mode] Switched to %s mode (saved to SPIFFS).\n", enabled ? "DEMO" : "NORMAL");
  if (enabled) {
    if (!hasCachedStates) {
      loadLastStates();
    }
    if (withVisualFeedback) {
      // Quick rainbow confirmation on ODW LED (#4) so user immediately sees Demo mode ON
      uint32_t t0 = millis();
      while (millis() - t0 < 700UL) {
        if (hasCachedStates) {
          renderLeds(millis());
        } else {
          pixels.clear();
        }
        if (odenwilusenzIdx >= 0 && odenwilusenzIdx < (int16_t)WS2812_LEN) {
          uint16_t hue = (uint16_t)(((millis() / 80UL) * 14000UL) & 0xFFFF);
          pixels.setPixelColor(odenwilusenzIdx, pixels.ColorHSV(hue, 255, 40));
          pixels.show();
        }
        delay(30);
      }
    }
    if (hasCachedStates) {
      renderLeds(millis());
    }
  } else {
    if (withVisualFeedback) {
      // Double purple blink on LED 0 to confirm Normal mode
      for (int i = 0; i < 2; ++i) {
        pixels.clear();
        pixels.setPixelColor(0, pixels.Color(25, 0, 25));
        pixels.show();
        delay(140);
        pixels.clear();
        pixels.show();
        delay(110);
      }
    }
    if (portalActive) {
      showSetupIndicator();
    }
  }
}

bool waitForWifiConnected(uint32_t timeoutMs) {
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && !usbSyncMode && !portalActive && (millis() - start) < timeoutMs) {
    uint32_t nowMs = millis();
    pollSerialCli();
    handleBootButton(nowMs);
    if (shouldDisplayCachedMap()) {
      renderLeds(nowMs);
    }
    delay(40);
  }
  return WiFi.status() == WL_CONNECTED;
}

void scanAndPrintWifi(const char* checkSsid, bool* outFound) {
  if (outFound) {
    *outFound = false;
  }
  WiFi.mode(portalActive ? WIFI_AP_STA : WIFI_STA);
  applyWifiTxPower("scan");

  int n = WiFi.scanNetworks(false, true);
  Serial.printf("[scan] 2.4 GHz scan found %d network(s):\n", n);
  for (int i = 0; i < n; ++i) {
    String ssid = WiFi.SSID(i);
    Serial.printf("  [%2d] rssi=%4d dBm  ch=%2d  %-9s  %s\n",
                  i, WiFi.RSSI(i), WiFi.channel(i),
                  encTypeToStr(WiFi.encryptionType(i)),
                  ssid.length() ? ssid.c_str() : "<hidden>");
    if (checkSsid && checkSsid[0] && ssid == checkSsid) {
      if (outFound) *outFound = true;
    }
  }
  WiFi.scanDelete();
}

bool connectToWifiCredentials(const char* ssid, const char* pass, bool persist, uint32_t timeoutMs) {
  if (portalActive) {
    stopPortalNonBlocking();
  }
  Serial.printf("[wifi] Connecting to '%s' (%s, persist=%s, timeout=%lu ms)...\n",
                ssid,
                (pass && pass[0]) ? "WPA/PSK" : "open/pwless",
                persist ? "yes" : "no",
                (unsigned long)timeoutMs);
  WiFi.disconnect(false);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.persistent(persist);
  applyWifiTxPower("connect");
  if (pass && pass[0]) {
    WiFi.begin(ssid, pass);
  } else {
    WiFi.begin(ssid);
  }
  if (persist) {
    savedSsid = String(ssid);
    savedPass = (pass && pass[0]) ? String(pass) : String("");
    hasSavedWifi = savedSsid.length() > 0;
  }
  bool ok = waitForWifiConnected(timeoutMs);
  WiFi.persistent(true);

  if (ok) {
    Serial.printf("[wifi] Connected! SSID='%s' IP=%s RSSI=%d dBm\n",
                  WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), WiFi.RSSI());
    usingFallbackWifi = !persist;
    usingRandomOpenWifi = false;
    usbSyncMode = false;
    firstUpdatePending = true;
    failcount = 0;
    return true;
  }
  Serial.printf("[wifi] Connection to '%s' failed (status=%s)\n", ssid, wifiStatusToStr(WiFi.status()));
  WiFi.disconnect(false);
  return false;
}

bool tryConnectSavedWifi() {
  if (!hasSavedWifi || savedSsid.length() == 0) {
    Serial.println("[wifi] No saved WiFi credentials.");
    return false;
  }
  Serial.printf("[wifi] Connecting to saved WiFi '%s'...\n", savedSsid.c_str());
  WiFi.mode(WIFI_STA);
  WiFi.persistent(true);
  applyWifiTxPower("saved-sta");
  if (savedPass.length() > 0) {
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
  } else {
    WiFi.begin(savedSsid.c_str());
  }
  if (waitForWifiConnected(SAVED_WIFI_CONNECT_TIMEOUT_MS)) {
    Serial.printf("[wifi] Connected to saved WiFi! IP=%s RSSI=%d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
    usingFallbackWifi = false;
    usingRandomOpenWifi = false;
    return true;
  }
  Serial.printf("[wifi] Saved WiFi '%s' failed (status=%s)\n", savedSsid.c_str(), wifiStatusToStr(WiFi.status()));
  WiFi.disconnect(false);
  return false;
}

bool tryConnectFallbackWifi() {
  if (!spiffs_config.fallback_ssid[0]) {
    return false;
  }
  bool fallbackVisible = false;
  scanAndPrintWifi(spiffs_config.fallback_ssid, &fallbackVisible);

  uint32_t timeoutMs = fallbackVisible ? FALLBACK_WIFI_VISIBLE_TIMEOUT_MS : FALLBACK_WIFI_HIDDEN_TIMEOUT_MS;
  Serial.printf("[wifi] Fallback '%s' %s on 2.4 GHz.\n",
                spiffs_config.fallback_ssid,
                fallbackVisible ? "seen" : "NOT seen");
  return connectToWifiCredentials(spiffs_config.fallback_ssid, nullptr, false, timeoutMs);
}

bool tryConnectRandomOpenWifi() {
  if (!spiffs_config.auto_open_wifi) {
    return false;
  }
  if (usbSyncMode || portalActive) {
    return false;
  }

  WiFi.mode(WIFI_STA);
  applyWifiTxPower("open-scan");
  int n = WiFi.scanNetworks(false, false);

  struct OpenCand {
    String ssid;
    int32_t rssi;
  };
  OpenCand cands[OPEN_WIFI_MAX_CANDIDATES];
  int candCount = 0;

  for (int i = 0; i < n && candCount < OPEN_WIFI_MAX_CANDIDATES; ++i) {
    if (WiFi.encryptionType(i) != WIFI_AUTH_OPEN) {
      continue;
    }
    String ssid = WiFi.SSID(i);
    int32_t rssi = WiFi.RSSI(i);
    if (ssid.length() == 0 || ssid == CONFIG_AP_SSID || rssi < OPEN_WIFI_MIN_RSSI) {
      continue;
    }
    // Deduplicate by SSID (keep strongest RSSI)
    bool dup = false;
    for (int j = 0; j < candCount; ++j) {
      if (cands[j].ssid == ssid) {
        if (rssi > cands[j].rssi) cands[j].rssi = rssi;
        dup = true;
        break;
      }
    }
    if (!dup) {
      cands[candCount].ssid = ssid;
      cands[candCount].rssi = rssi;
      ++candCount;
    }
  }
  WiFi.scanDelete();

  if (candCount == 0) {
    Serial.println("[openwifi] No open (passwordless) 2.4 GHz WiFi networks found.");
    return false;
  }

  // Randomly shuffle open candidates with hardware RNG
  for (int i = candCount - 1; i > 0; --i) {
    int j = (int)(esp_random() % (uint32_t)(i + 1));
    OpenCand tmp = cands[i];
    cands[i] = cands[j];
    cands[j] = tmp;
  }

  int attempts = min(candCount, OPEN_WIFI_MAX_ATTEMPTS);
  Serial.printf("[openwifi] Found %d open 2.4 GHz network(s); trying up to %d at random...\n", candCount, attempts);

  for (int i = 0; i < attempts; ++i) {
    if (usbSyncMode || portalActive) {
      return false;
    }
    Serial.printf("[openwifi] [%d/%d] Trying '%s' (rssi=%d dBm)...\n",
                  i + 1, attempts, cands[i].ssid.c_str(), (int)cands[i].rssi);

    WiFi.disconnect(false);
    delay(80);
    WiFi.mode(WIFI_STA);
    WiFi.persistent(false);
    applyWifiTxPower("open-connect");
    WiFi.begin(cands[i].ssid.c_str());

    bool ok = waitForWifiConnected(OPEN_WIFI_CONNECT_TIMEOUT_MS);
    WiFi.persistent(true);

    if (!ok) {
      Serial.printf("[openwifi] '%s' did not connect (status=%s).\n",
                    cands[i].ssid.c_str(), wifiStatusToStr(WiFi.status()));
      WiFi.disconnect(false);
      continue;
    }

    Serial.printf("[openwifi] Associated to '%s' (IP=%s). Verifying SpaceAPI internet...\n",
                  cands[i].ssid.c_str(), WiFi.localIP().toString().c_str());
    usingFallbackWifi = false;
    usingRandomOpenWifi = true;
    randomOpenSsid = cands[i].ssid;

    // Immediately verify real internet by fetching SpaceAPI (rejects dead APs / captive portals)
    if (updateMap()) {
      Serial.printf("[openwifi] Success on '%s'! Keeping connection.\n", cands[i].ssid.c_str());
      usbSyncMode = false;
      firstUpdatePending = false;
      lastUpdateMs = millis();
      error = false;
      failcount = 0;
      return true;
    }

    Serial.printf("[openwifi] '%s' has no working SpaceAPI access — moving on.\n", cands[i].ssid.c_str());
    usingRandomOpenWifi = false;
    randomOpenSsid = "";
    WiFi.disconnect(false);
  }

  Serial.println("[openwifi] No usable open WiFi found this round.");
  return false;
}

bool tryAnyWifiConnection() {
  if (tryConnectSavedWifi()) return true;
  if (usbSyncMode || portalActive) return false;
  if (tryConnectFallbackWifi()) return true;
  if (usbSyncMode || portalActive) return false;
  if (tryConnectRandomOpenWifi()) return true;
  return false;
}

void startPortalNonBlocking() {
  showSetupIndicator();
  refreshPortalParameterValues();
  wmp_needs_config_save = false;
  Serial.printf("[portal] Starting non-blocking AP '%s' (PSK: %s, ch=%d, IP: 192.168.4.1)\n",
                CONFIG_AP_SSID, CONFIG_AP_PASS, CONFIG_AP_CHANNEL);
  Serial.println("[portal] Tip: You can also configure WiFi right here via USB! Type 'help'.");
  WiFi.persistent(true);
  wifiManager.startConfigPortal(CONFIG_AP_SSID, CONFIG_AP_PASS);
  applyWifiTxPower("portal-start");
  portalActive = true;
}

void stopPortalNonBlocking() {
  if (!portalActive) {
    return;
  }
  wifiManager.stopConfigPortal();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  portalActive = false;
  Serial.println("[portal] Config portal stopped.");
}

// ---------- USB Serial CLI ----------

void printCliHelp() {
  Serial.println("\n=== spaceapimap USB CLI ===");
  Serial.println("  help                                     Show this help");
  Serial.println("  status                                   Show mode, WiFi, portal, LDR & map status");
  Serial.println("  scan                                     Scan 2.4 GHz WiFi networks");
  Serial.println("  wifi <ssid> [password]                   Save & connect WiFi (quotes OK for spaces)");
  Serial.println("  wifi clear                               Erase saved WiFi credentials");
  Serial.println("  wifi reconnect                           Reconnect saved / fallback / open WiFi");
  Serial.println("  fallback [ssid|off]                      Show or set passwordless fallback SSID");
  Serial.println("  openwifi [on|off|try]                    Auto-try random open WiFi (or hunt now)");
  Serial.println("  demo [on|off]                            Persistently toggle Demo mode (cache + ODW disco)");
  Serial.println("  disco [auto|on|off]                      Control Odenwilusenz stale-indicator disco");
  Serial.println("  txpower [dbm]                            Show/set TX power (2,5,7,8.5,11,13,15,17,19.5)");
  Serial.println("  brightness [min max [t_low t_high]]      Show/set LED brightness & LDR thresholds");
  Serial.println("  ldr                                      Show live LDR sensor reading");
  Serial.println("  portal [on|off]                          Start/stop WiFi config portal");
  Serial.println("  update                                   Force immediate SpaceAPI fetch");
  Serial.println("  setstates <83-char O/C/I/U/.>            Push live SpaceAPI states over USB");
  Serial.println("  spaces                                   List all 83 spaces & current states");
  Serial.println("  ledtest                                  Test LEDs R->G->B (checks wiring/color order)");
  Serial.println("  debug [on|off]                           Toggle verbose WiFi/WiFiManager logs");
  Serial.println("  reboot                                   Reboot ESP32-C3");
  Serial.println("===========================");
}

void printStatus() {
  uint32_t upSec = millis() / 1000UL;
  Serial.println("\n--- spaceapimap status ---");
  Serial.printf("Mode:        %s | Auto open-WiFi: %s\n",
                isDemoMode() ? "DEMO (persistent cache)" : "NORMAL",
                spiffs_config.auto_open_wifi ? "ON" : "off");
  Serial.printf("Uptime:      %lu s | Free heap: %lu B\n", (unsigned long)upSec, (unsigned long)ESP.getFreeHeap());
  Serial.printf("WiFi status: %s | Mode: %d | TX power: %.1f dBm\n",
                wifiStatusToStr(WiFi.status()), (int)WiFi.getMode(), spiffs_config.tx_power * 0.25f);
  if (WiFi.status() == WL_CONNECTED) {
    const char* src = usingRandomOpenWifi ? "random-open" : (usingFallbackWifi ? "fallback" : "saved");
    Serial.printf("Connected:   SSID='%s' (%s) | IP=%s | RSSI=%d dBm | Ch=%d\n",
                  WiFi.SSID().c_str(), src,
                  WiFi.localIP().toString().c_str(),
                  WiFi.RSSI(),
                  WiFi.channel());
  }
  Serial.printf("Saved SSID:  %s\n", hasSavedWifi ? savedSsid.c_str() : "(none)");
  Serial.printf("Fallback:    %s\n", spiffs_config.fallback_ssid[0] ? spiffs_config.fallback_ssid : "(disabled)");
  Serial.printf("MAC (STA/AP): %s / %s\n", WiFi.macAddress().c_str(), WiFi.softAPmacAddress().c_str());
  Serial.printf("Portal:      %s (AP='%s', PSK='%s', IP=%s, clients=%d)\n",
                portalActive ? "ACTIVE" : "stopped",
                CONFIG_AP_SSID, CONFIG_AP_PASS,
                WiFi.softAPIP().toString().c_str(),
                WiFi.softAPgetStationNum());
  Serial.printf("USB sync:    %s\n", usbSyncMode ? "ACTIVE (receiving SpaceAPI over USB)" : "inactive");
#ifdef FEATURE_LDR
  Serial.printf("LDR (GPIO%d): raw=%d, mV=%u | brightness=%u..%u (thresh low=%u high=%u)\n",
                FEATURE_LDR, analogRead(FEATURE_LDR), (unsigned)analogReadMilliVolts(FEATURE_LDR),
                spiffs_config.brightness_min, spiffs_config.brightness_max,
                spiffs_config.brightness_thresh_lower, spiffs_config.brightness_thresh_upper);
#else
  Serial.printf("Brightness:  %u (LDR disabled)\n", spiffs_config.brightness_max);
#endif
  uint16_t cntOpen = 0, cntClosed = 0, cntInvalid = 0, cntOutdated = 0, cntBlank = 0;
  for (uint16_t i = 0; i < WS2812_LEN; ++i) {
    if (states[i] == SpaceState::Open) ++cntOpen;
    else if (states[i] == SpaceState::Closed) ++cntClosed;
    else if (states[i] == SpaceState::Invalid) ++cntInvalid;
    else if (states[i] == SpaceState::Outdated) ++cntOutdated;
    else ++cntBlank;
  }
  Serial.printf("Map spaces:  %u total (open=%u, closed=%u, invalid=%u, outdated=%u, blank=%u)\n",
                (unsigned)WS2812_LEN, cntOpen, cntClosed, cntInvalid, cntOutdated, cntBlank);
  bool upToDate = isMapUpToDate(millis());
  bool discoNow = shouldShowOdenwilusenzDisco(millis());
  Serial.printf("Cached SPIFFS: %s | Up to date: %s | Odenwilusenz (LED #%d): %s\n",
                hasCachedStates ? "yes (/last_states.bin)" : "no",
                upToDate ? "YES" : "NO",
                odenwilusenzIdx,
                discoNow ? "DISCO!" : "normal");
  Serial.printf("Last update: %s | error=%s | failcount=%u\n",
                lastSuccessfulUpdateMs ? (String((millis() - lastSuccessfulUpdateMs) / 1000UL) + " s ago").c_str() : "never",
                error ? "yes" : "no",
                failcount);
  Serial.println("--------------------------");
}

// Parse command line with optional double/single quotes
int tokenizeArgs(char* line, char* argv[], int maxArgs) {
  int argc = 0;
  char* p = line;
  while (*p && argc < maxArgs) {
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) break;
    if (*p == '"' || *p == '\'') {
      char quote = *p++;
      argv[argc++] = p;
      while (*p && *p != quote) ++p;
      if (*p == quote) *p++ = '\0';
    } else {
      argv[argc++] = p;
      while (*p && *p != ' ' && *p != '\t') ++p;
      if (*p) *p++ = '\0';
    }
  }
  return argc;
}

bool parseTxPowerDbm(const char* s, wifi_power_t* outPower) {
  float dbm = atof(s);
  if (dbm <= 2.5f) *outPower = WIFI_POWER_2dBm;
  else if (dbm <= 5.5f) *outPower = WIFI_POWER_5dBm;
  else if (dbm <= 7.5f) *outPower = WIFI_POWER_7dBm;
  else if (dbm <= 9.5f) *outPower = WIFI_POWER_8_5dBm;
  else if (dbm <= 12.0f) *outPower = WIFI_POWER_11dBm;
  else if (dbm <= 14.0f) *outPower = WIFI_POWER_13dBm;
  else if (dbm <= 16.0f) *outPower = WIFI_POWER_15dBm;
  else if (dbm <= 17.8f) *outPower = WIFI_POWER_17dBm;
  else if (dbm <= 18.8f) *outPower = WIFI_POWER_18_5dBm;
  else if (dbm <= 19.2f) *outPower = WIFI_POWER_19dBm;
  else *outPower = WIFI_POWER_19_5dBm;
  return true;
}

void handleCliCommand(char* line) {
  char* argv[8];
  int argc = tokenizeArgs(line, argv, 8);
  if (argc == 0) {
    return;
  }

  String cmd = argv[0];
  cmd.toLowerCase();

  if (cmd == "help" || cmd == "?") {
    printCliHelp();
  } else if (cmd == "status") {
    printStatus();
  } else if (cmd == "scan") {
    scanAndPrintWifi(nullptr, nullptr);
  } else if (cmd == "wifi") {
    if (argc < 2) {
      Serial.println("Usage: wifi <ssid> [password] | wifi clear | wifi reconnect");
    } else if (argc == 2 && strcasecmp(argv[1], "clear") == 0) {
      Serial.println("[wifi] Erasing saved WiFi credentials...");
      wifiManager.resetSettings();
      savedSsid = "";
      savedPass = "";
      hasSavedWifi = false;
      usingFallbackWifi = false;
      usingRandomOpenWifi = false;
      randomOpenSsid = "";
      Serial.println("[wifi] Saved WiFi erased.");
    } else if (argc == 2 && strcasecmp(argv[1], "reconnect") == 0) {
      if (portalActive) stopPortalNonBlocking();
      usbSyncMode = false;
      if (!tryAnyWifiConnection()) {
        startPortalNonBlocking();
      }
    } else {
      const char* ssid = argv[1];
      const char* pass = (argc >= 3) ? argv[2] : "";
      if (!connectToWifiCredentials(ssid, pass, true, SAVED_WIFI_CONNECT_TIMEOUT_MS)) {
        Serial.println("[wifi] Credentials saved in NVS, but connection failed. Check SSID/password/2.4GHz.");
      }
    }
  } else if (cmd == "fallback") {
    if (argc < 2) {
      Serial.printf("[cfg] Current fallback SSID: %s\n",
                    spiffs_config.fallback_ssid[0] ? spiffs_config.fallback_ssid : "(disabled)");
    } else if (strcasecmp(argv[1], "off") == 0 || strcasecmp(argv[1], "none") == 0) {
      spiffs_config.fallback_ssid[0] = '\0';
      writeConfig();
      Serial.println("[cfg] Fallback WiFi disabled.");
    } else {
      strncpy(spiffs_config.fallback_ssid, argv[1], sizeof(spiffs_config.fallback_ssid) - 1);
      spiffs_config.fallback_ssid[sizeof(spiffs_config.fallback_ssid) - 1] = '\0';
      writeConfig();
      Serial.printf("[cfg] Fallback SSID set to '%s'\n", spiffs_config.fallback_ssid);
    }
  } else if (cmd == "openwifi") {
    if (argc < 2) {
      Serial.printf("[openwifi] auto_open_wifi=%s\n", spiffs_config.auto_open_wifi ? "on" : "off");
    } else if (strcasecmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
      spiffs_config.auto_open_wifi = 1;
      writeConfig();
      Serial.println("[openwifi] Auto random open-WiFi enabled (saved).");
    } else if (strcasecmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
      spiffs_config.auto_open_wifi = 0;
      writeConfig();
      Serial.println("[openwifi] Auto random open-WiFi disabled (saved).");
    } else if (strcasecmp(argv[1], "try") == 0) {
      bool prevAuto = spiffs_config.auto_open_wifi;
      spiffs_config.auto_open_wifi = 1;
      if (portalActive) stopPortalNonBlocking();
      usbSyncMode = false;
      bool ok = tryConnectRandomOpenWifi();
      spiffs_config.auto_open_wifi = prevAuto;
      if (!ok) {
        startPortalNonBlocking();
      }
    } else {
      Serial.println("Usage: openwifi [on|off|try]");
    }
  } else if (cmd == "demo") {
    if (argc < 2) {
      Serial.printf("[mode] Current mode: %s\n", isDemoMode() ? "DEMO (persistent cache)" : "NORMAL");
    } else if (strcasecmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
      setDemoMode(true, false);
    } else if (strcasecmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
      setDemoMode(false, false);
    } else {
      Serial.println("Usage: demo [on|off]");
    }
  } else if (cmd == "txpower") {
    if (argc < 2) {
      Serial.printf("[wifi] Current TX power: %.1f dBm (raw=%d)\n",
                    spiffs_config.tx_power * 0.25f, spiffs_config.tx_power);
    } else {
      wifi_power_t pwr;
      parseTxPowerDbm(argv[1], &pwr);
      spiffs_config.tx_power = (int8_t)pwr;
      writeConfig();
      applyWifiTxPower("cli");
      Serial.printf("[wifi] TX power updated to %.1f dBm\n", spiffs_config.tx_power * 0.25f);
    }
  } else if (cmd == "brightness") {
    if (argc == 1) {
      Serial.printf("[cfg] brightness min=%u max=%u thresh_lower=%u thresh_upper=%u\n",
                    spiffs_config.brightness_min, spiffs_config.brightness_max,
                    spiffs_config.brightness_thresh_lower, spiffs_config.brightness_thresh_upper);
    } else if (argc == 3 || argc == 5) {
      uint16_t bmin = (uint16_t)constrain(atoi(argv[1]), 0, 255);
      uint16_t bmax = (uint16_t)constrain(atoi(argv[2]), 0, 255);
      if (bmax < bmin) bmax = bmin;
      spiffs_config.brightness_min = bmin;
      spiffs_config.brightness_max = bmax;
      if (argc == 5) {
        spiffs_config.brightness_thresh_lower = (uint16_t)constrain(atoi(argv[3]), 0, 4095);
        spiffs_config.brightness_thresh_upper = (uint16_t)constrain(atoi(argv[4]), 0, 4095);
      }
      writeConfig();
      Serial.printf("[cfg] Updated brightness min=%u max=%u thresh_lower=%u thresh_upper=%u\n",
                    spiffs_config.brightness_min, spiffs_config.brightness_max,
                    spiffs_config.brightness_thresh_lower, spiffs_config.brightness_thresh_upper);
    } else {
      Serial.println("Usage: brightness [min max [thresh_lower thresh_upper]]");
    }
  } else if (cmd == "ldr") {
#ifdef FEATURE_LDR
    Serial.printf("[ldr] pin=GPIO%d raw=%d mV=%u computed_power=%u\n",
                  FEATURE_LDR, analogRead(FEATURE_LDR), (unsigned)analogReadMilliVolts(FEATURE_LDR),
                  ambientBrightnessToPower());
#else
    Serial.println("[ldr] FEATURE_LDR is disabled.");
#endif
  } else if (cmd == "portal") {
    if (argc < 2 || strcasecmp(argv[1], "on") == 0) {
      startPortalNonBlocking();
    } else if (strcasecmp(argv[1], "off") == 0) {
      stopPortalNonBlocking();
    } else {
      Serial.println("Usage: portal [on|off]");
    }
  } else if (cmd == "update") {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[map] Not connected to WiFi! Use 'wifi <ssid> [pass]', 'openwifi try', or 'usb-ctl.py sync'.");
    } else {
      usbSyncMode = false;
      firstUpdatePending = true;
      Serial.println("[map] Immediate SpaceAPI update queued.");
    }
  } else if (cmd == "setstates") {
    if (argc < 2) {
      Serial.printf("Usage: setstates <%u chars of O=open C=closed I=invalid U=outdated .=blank>\n", (unsigned)WS2812_LEN);
    } else {
      const char* s = argv[1];
      size_t len = strlen(s);
      if (portalActive) {
        stopPortalNonBlocking();
      }
      uint16_t cntOpen = 0, cntClosed = 0, cntInvalid = 0, cntOutdated = 0, cntBlank = 0;
      for (uint16_t i = 0; i < WS2812_LEN; ++i) {
        char ch = (i < len) ? s[i] : '.';
        if (ch == 'O' || ch == 'o') { states[i] = SpaceState::Open; ++cntOpen; }
        else if (ch == 'C' || ch == 'c') { states[i] = SpaceState::Closed; ++cntClosed; }
        else if (ch == 'I' || ch == 'i') { states[i] = SpaceState::Invalid; ++cntInvalid; }
        else if (ch == 'U' || ch == 'u') { states[i] = SpaceState::Outdated; ++cntOutdated; }
        else { states[i] = SpaceState::Blank; ++cntBlank; }
      }
      usbSyncMode = true;
      error = false;
      failcount = 0;
      lastSuccessfulUpdateMs = millis();
      saveLastStates();
      renderLeds(millis());
      Serial.printf("[usb] Applied %u/%u states: open=%u closed=%u invalid=%u outdated=%u blank=%u\n",
                    (unsigned)min<size_t>(len, WS2812_LEN), (unsigned)WS2812_LEN,
                    cntOpen, cntClosed, cntInvalid, cntOutdated, cntBlank);
    }
  } else if (cmd == "spaces") {
    for (uint16_t i = 0; i < WS2812_LEN; ++i) {
      const char* st = "CLOSED";
      if (states[i] == SpaceState::Open) st = "OPEN";
      else if (states[i] == SpaceState::Invalid) st = "INVALID";
      else if (states[i] == SpaceState::Outdated) st = "OUTDATED";
      else if (states[i] == SpaceState::Blank) st = "BLANK";
      Serial.printf("  [%2u] %-8s %s\n", i, st, spaces[i]);
    }
  } else if (cmd == "disco") {
    if (argc < 2) {
      const char* modeStr = (discoMode == DiscoForceOn) ? "on" : (discoMode == DiscoForceOff ? "off" : "auto");
      Serial.printf("[disco] mode=%s active=%s (Odenwilusenz LED #%d)\n",
                    modeStr, shouldShowOdenwilusenzDisco(millis()) ? "YES" : "no", odenwilusenzIdx);
    } else if (strcasecmp(argv[1], "on") == 0) {
      discoMode = DiscoForceOn;
      Serial.printf("[disco] Forced ON on Odenwilusenz LED #%d!\n", odenwilusenzIdx);
    } else if (strcasecmp(argv[1], "off") == 0) {
      discoMode = DiscoForceOff;
      Serial.println("[disco] Forced OFF.");
    } else if (strcasecmp(argv[1], "auto") == 0) {
      discoMode = DiscoAuto;
      Serial.printf("[disco] Mode set to AUTO (active=%s).\n",
                    shouldShowOdenwilusenzDisco(millis()) ? "YES" : "no");
    } else {
      Serial.println("Usage: disco [auto|on|off]");
    }
  } else if (cmd == "ledtest") {
    Serial.println("[led] Testing all LEDs at power=10: RED -> GREEN -> BLUE");
    uint8_t p = max<uint16_t>(10, min<uint16_t>(spiffs_config.brightness_max, 25));
    const uint32_t cols[3] = { pixels.Color(p, 0, 0), pixels.Color(0, p, 0), pixels.Color(0, 0, p) };
    const char* names[3] = { "RED (NEO_RGB)", "GREEN (NEO_RGB)", "BLUE (NEO_RGB)" };
    for (int c = 0; c < 3; ++c) {
      Serial.printf("[led] Showing %s...\n", names[c]);
      for (uint16_t i = 0; i < WS2812_LEN; ++i) pixels.setPixelColor(i, cols[c]);
      pixels.show();
      delay(600);
    }
    pixels.clear();
    pixels.show();
    Serial.println("[led] Test done.");
  } else if (cmd == "debug") {
    if (argc < 2) {
      Serial.printf("[cli] verboseLogs=%s\n", verboseLogs ? "on" : "off");
    } else {
      verboseLogs = (strcasecmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0);
      wifiManager.setDebugOutput(verboseLogs);
      Serial.printf("[cli] verboseLogs=%s\n", verboseLogs ? "on" : "off");
    }
  } else if (cmd == "reboot" || cmd == "restart") {
    Serial.println("[sys] Rebooting...");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else {
    Serial.printf("Unknown command: '%s'. Type 'help' for commands.\n", argv[0]);
  }
}

void pollSerialCli() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cliLen > 0) {
        cliBuf[cliLen] = '\0';
        Serial.println();
        handleCliCommand(cliBuf);
        cliLen = 0;
        Serial.print("> ");
      } else if (c == '\n') {
        Serial.print("\n> ");
      }
    } else if (c == '\b' || c == 0x7f) {
      if (cliLen > 0) {
        --cliLen;
        Serial.print("\b \b");
      }
    } else if (c >= 0x20 && c < 0x7f) {
      if (cliLen < sizeof(cliBuf) - 1) {
        cliBuf[cliLen++] = c;
        Serial.write(c);
      }
    }
  }
}


void setup() {
  delay(2000);
  Serial.begin(115200);
  Serial.println("\n=== Welcome to spaceapimap! (USB CLI ready: type 'help') ===");

  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
#ifdef FEATURE_CONFIGAP
  // Input pin for starting the config AP on request
  pinMode(FEATURE_CONFIGAP, INPUT_PULLUP);
#endif  // FEATURE_CONFIGAP
#ifdef FEATURE_CONFIGAP_GND
  // "GND" on the next pin for pulling the input pin low with a jumper or button
  pinMode(FEATURE_CONFIGAP_GND, OUTPUT);
  digitalWrite(FEATURE_CONFIGAP_GND, LOW);
#endif  // FEATURE_CONFIGAP_GND

  Serial.println("[sys] Starting SPIFFS.");
  if (!SPIFFS.begin(true)) {
    Serial.println("[sys] SPIFFS mount failed. Rebooting...");
    ESP.restart();
    while (true);
  }
  loadConfig();
  initOdenwilusenzIdx();

#ifdef FEATURE_LDR
  analogSetPinAttenuation(FEATURE_LDR, ADC_11db);
#endif  // FEATURE_LDR

  pixels.begin();
  for (uint16_t i = 0; i < WS2812_LEN; ++i) {
    states[i] = SpaceState::Blank;
  }
  loadLastStates();
  showSetupIndicator();

  // Initialize NTP & JSON filter before any open-WiFi connectivity verification
  filter[0]["url"] = true;
  filter[0]["lastSeen"] = true;
  filter[0]["data"]["state"]["open"] = true;
  filter[0]["data"]["state"]["lastchange"] = true;

  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    switch (event) {
      case ARDUINO_EVENT_WIFI_AP_START:
        applyWifiTxPower("event-AP_START");
        break;
      case ARDUINO_EVENT_WIFI_STA_START:
        applyWifiTxPower("event-STA_START");
        break;
      case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
        Serial.printf("[ap] Client connected! (total=%d)\n", WiFi.softAPgetStationNum());
        break;
      case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
        Serial.printf("[ap] Client disconnected. (total=%d)\n", WiFi.softAPgetStationNum());
        break;
      case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
        Serial.printf("[ap] Assigned DHCP IP: %s\n", IPAddress(info.wifi_ap_staipassigned.ip.addr).toString().c_str());
        break;
      case ARDUINO_EVENT_WIFI_STA_GOT_IP:
        Serial.printf("[sta] Got IP: %s\n", WiFi.localIP().toString().c_str());
        break;
      case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
        if (verboseLogs) {
          Serial.printf("[sta] Disconnected (reason=%u)\n", info.wifi_sta_disconnected.reason);
        }
        break;
      default:
        break;
    }
  });

  WiFi.setHostname("spaceapimap");
  WiFi.mode(WIFI_STA);
  loadSavedWifiFromNvs();
  applyWifiTxPower("setup-init");

  // Wait for BOOT button release if still held from boot so runtime handler starts cleanly
  bootBtnWasDown = (digitalRead(BOOT_BUTTON_PIN) == LOW);
  bootBtnLongTriggered = bootBtnWasDown;

  wifiManager.setDebugOutput(verboseLogs);
  wifiManager.setConfigPortalBlocking(false);
  wifiManager.setConnectTimeout(20);
  wifiManager.setConfigPortalTimeout(300);
  wifiManager.setWiFiAPChannel(CONFIG_AP_CHANNEL);
  wifiManager.setCaptivePortalEnable(true);
  wifiManager.setAPStaticIPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  wifiManager.setAPCallback([](WiFiManager *wm) {
    applyWifiTxPower("wm-APCallback");
  });
  wifiManager.setSaveConfigCallback(wmp_save_config_callback);
  wmp_needs_config_save = false;

#ifdef FEATURE_LDR
  wmp_brightness_thresh_lower = new WiFiManagerParameter("brightness_thresh_lower", "Min brightness at (0..2500) ", String(spiffs_config.brightness_thresh_lower).c_str(), 6);
  wifiManager.addParameter(wmp_brightness_thresh_lower);
  wmp_brightness_thresh_upper = new WiFiManagerParameter("brightness_thresh_upper", "Max brightness at (0..2500)", String(spiffs_config.brightness_thresh_upper).c_str(), 6);
  wifiManager.addParameter(wmp_brightness_thresh_upper);
  wmp_brightness_min = new WiFiManagerParameter("brightness_min", "Min brightness (0..255)", String(spiffs_config.brightness_min).c_str(), 4);
  wifiManager.addParameter(wmp_brightness_min);
  wmp_brightness_max = new WiFiManagerParameter("brightness_max", "Max brightness (0..255; WARNING: Too high might blow fuses) ", String(spiffs_config.brightness_max).c_str(), 4);
  wifiManager.addParameter(wmp_brightness_max);
#else  // FEATURE_LDR
  wmp_brightness_max = new WiFiManagerParameter("brightness_max", "Brightness (Warning: Too high might blow fuses) ", String(spiffs_config.brightness_max).c_str(), 4);
  wifiManager.addParameter(wmp_brightness_max);
#endif  // FEATURE_LDR

  ntp.begin();

  bool forcePortal = false;
#ifdef FEATURE_CONFIGAP
  forcePortal = !digitalRead(FEATURE_CONFIGAP);
#endif  // FEATURE_CONFIGAP

  bool connected = false;
  if (!forcePortal) {
    connected = tryAnyWifiConnection();
  } else {
    Serial.println("[sys] Config portal forced via D5/D6 jumper at boot.");
  }

  if (!connected && !usbSyncMode && !portalActive) {
    startPortalNonBlocking();
  }

#ifdef FEATURE_OTA
  ArduinoOTA
    .onStart([]() {
      String type;
      if (ArduinoOTA.getCommand() == U_FLASH) {
        type = "sketch";
      } else {  // U_SPIFFS
        type = "filesystem";
      }
      Serial.println("Start updating " + type);
    })
    .onEnd([]() {
      Serial.println("\nEnd");
    })
    .onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    })
    .onError([](ota_error_t error) {
      Serial.printf("Error[%u]: ", error);
      if (error == OTA_AUTH_ERROR) {
        Serial.println("Auth Failed");
      } else if (error == OTA_BEGIN_ERROR) {
        Serial.println("Begin Failed");
      } else if (error == OTA_CONNECT_ERROR) {
        Serial.println("Connect Failed");
      } else if (error == OTA_RECEIVE_ERROR) {
        Serial.println("Receive Failed");
      } else if (error == OTA_END_ERROR) {
        Serial.println("End Failed");
      }
    })
    .setHostname("spaceapimap");
  ArduinoOTA.begin();
#endif  // FEATURE_OTA

  // If random open WiFi already updated the map, don't immediately re-fetch
  firstUpdatePending = connected && !usingRandomOpenWifi && !usbSyncMode;
  lastUpdateMs = millis();
  Serial.print("> ");
}

bool updateMap() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[map] WiFi disconnected, reconnecting...");
    applyWifiTxPower("reconnect");
    if (usingRandomOpenWifi && randomOpenSsid.length() > 0) {
      WiFi.mode(WIFI_STA);
      WiFi.persistent(false);
      WiFi.begin(randomOpenSsid.c_str());
      WiFi.persistent(true);
    } else if (usingFallbackWifi && spiffs_config.fallback_ssid[0]) {
      WiFi.mode(WIFI_STA);
      WiFi.persistent(false);
      WiFi.begin(spiffs_config.fallback_ssid);
      WiFi.persistent(true);
    } else {
      WiFi.reconnect();
    }
    if (!waitForWifiConnected(15000UL)) {
      Serial.println("[map] Reconnecting failed.");
      return false;
    }
    Serial.println("[map] Reconnected!");
  }
  ntp.update();
  time_t now = ntp.epoch();
  Serial.println(ntp.formattedTime("\n[map] It is %d.%m.%Y %H:%M UTC"));
#ifdef FEATURE_LDR
  Serial.printf("[ldr] pin=GPIO%d raw=%d mV=%u\n",
                FEATURE_LDR, analogRead(FEATURE_LDR), (unsigned)analogReadMilliVolts(FEATURE_LDR));
#endif
  Serial.println("[map] Connecting to api.spaceapi.io:443...");
  client.setInsecure();
  client.setTimeout(15);
  if (!client.connect(SPACEAPI_HOST, SPACEAPI_PORT)) {
    Serial.println("[map] Connection failed!");
    return false;
  }
  Serial.println("[map] Connected! Fetching SpaceAPI...");
  client.print("GET ");
  client.print(SPACEAPI_PATH);
  client.println(" HTTP/1.0");
  client.print("Host: ");
  client.println(SPACEAPI_HOST);
  client.println("User-Agent: spaceapimap (https://git.kabelsalat.ch/s3lph/spaceapi-led-map/)");
  client.println("Connection: close");
  client.println();

  // Read HTTP status line and headers safely without hanging on disconnect/timeout
  String statusLine = client.readStringUntil('\n');
  statusLine.trim();
  Serial.print("[map] HTTP status: ");
  Serial.println(statusLine);
  if (!statusLine.startsWith("HTTP/") || statusLine.indexOf(" 200") < 0) {
    Serial.println("[map] Unexpected HTTP response!");
    client.stop();
    return false;
  }

  bool headerDone = false;
  uint32_t headerStart = millis();
  while ((client.connected() || client.available()) && (millis() - headerStart) < 15000UL) {
    String line = client.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) {
      headerDone = true;
      break;
    }
  }
  if (!headerDone) {
    Serial.println("[map] Failed to read HTTP headers!");
    client.stop();
    return false;
  }

  JsonDocument json;
  DeserializationError jerror = deserializeJson(json, client, DeserializationOption::Filter(filter));
  client.stop();
  if (jerror) {
    Serial.print("[map] deserializeJson() failed: ");
    Serial.println(jerror.f_str());
    return false;
  }
  uint16_t cntOpen = 0, cntClosed = 0, cntInvalid = 0, cntOutdated = 0;
  for (uint16_t j = 0; j < WS2812_LEN; ++j) {
    states[j] = SpaceState::Blank;
  }
  for (uint16_t i = 0; i < json.size(); ++i) {
    int16_t pi = -1;
    for (uint16_t j = 0; j < WS2812_LEN; ++j) {
      if (spaces[j] == json[i]["url"]) {
        pi = j;
        break;
      }
    }
    if (pi < 0) {
      continue;
    }
    if (verboseLogs) Serial.print(spaces[pi]);
    if (json[i]["data"] == nullptr || json[i]["data"]["state"] == nullptr || json[i]["data"]["state"]["open"] == nullptr || !json[i]["data"]["state"]["open"].is<bool>()) {
      states[pi] = SpaceState::Invalid;
      ++cntInvalid;
      if (verboseLogs) Serial.println(": invalid!");
    } else {
      time_t last = json[i]["lastSeen"].as<time_t>();
      if (now > 1700000000 && now - last > 24 * 3600) {
        states[pi] = SpaceState::Outdated;
        ++cntOutdated;
        if (verboseLogs) Serial.println(": outdated!");
      } else {
        if (json[i]["data"]["state"]["open"].as<bool>()) {
          states[pi] = SpaceState::Open;
          ++cntOpen;
          if (verboseLogs) Serial.println(": open");
        } else {
          states[pi] = SpaceState::Closed;
          ++cntClosed;
          if (verboseLogs) Serial.println(": closed");
        }
      }
    }
  }
  lastSuccessfulUpdateMs = millis();
  saveLastStates();
  Serial.printf("[map] Update OK: open=%u closed=%u invalid=%u outdated=%u\n",
                cntOpen, cntClosed, cntInvalid, cntOutdated);
  return true;
}

#ifdef FEATURE_LDR
uint16_t rolling_average_brightness[10];
uint8_t rolling_average_brightness_i = 0;
bool rolling_average_initialized = false;

uint16_t ambientBrightnessToPower() {
  uint16_t sample = analogRead(FEATURE_LDR);
  const size_t avg_len = sizeof(rolling_average_brightness) / sizeof(uint16_t);
  if (!rolling_average_initialized) {
    for (size_t i = 0; i < avg_len; ++i) {
      rolling_average_brightness[i] = sample;
    }
    rolling_average_initialized = true;
  } else {
    rolling_average_brightness[rolling_average_brightness_i] = sample;
    rolling_average_brightness_i = (rolling_average_brightness_i + 1) % avg_len;
  }

  uint32_t sum = 0;
  for (size_t i = 0; i < avg_len; ++i) {
    sum += rolling_average_brightness[i];
  }
  uint16_t brightness = sum / avg_len;

  // Never turn LEDs off when dark: dim smoothly down to brightness_min (default 10)
  uint16_t floorPower = (spiffs_config.brightness_min > 0) ? spiffs_config.brightness_min : DEFAULT_BRIGHTNESS_MIN;
  if (spiffs_config.brightness_thresh_lower <= spiffs_config.brightness_thresh_upper ||
      spiffs_config.brightness_max <= floorPower) {
    return max<uint16_t>(spiffs_config.brightness_max, floorPower);
  }
  if (brightness >= spiffs_config.brightness_thresh_lower) {
    return floorPower;
  }
  uint16_t clamped = min(max(brightness, spiffs_config.brightness_thresh_upper), spiffs_config.brightness_thresh_lower);
  float ratio = 1.0f * (spiffs_config.brightness_thresh_lower - clamped) /
                (spiffs_config.brightness_thresh_lower - spiffs_config.brightness_thresh_upper);
  uint16_t power = floorPower + (uint16_t)((spiffs_config.brightness_max - floorPower) * (ratio * ratio));
  if (power > spiffs_config.brightness_max) {
    power = spiffs_config.brightness_max;
  }
  if (power < floorPower) {
    power = floorPower;
  }
  return power;
}
#endif  // FEATURE_LDR

void handleBootButton(uint32_t nowMs) {
  bool isDown = (digitalRead(BOOT_BUTTON_PIN) == LOW);
  if (isDown && !bootBtnWasDown) {
    bootBtnWasDown = true;
    bootBtnLongTriggered = false;
    bootBtnDownMs = nowMs;
  } else if (isDown && bootBtnWasDown && !bootBtnLongTriggered) {
    if (nowMs - bootBtnDownMs >= BOOT_LONG_PRESS_MS) {
      bootBtnLongTriggered = true;
      Serial.println("[btn] BOOT long press (>=3s): toggling persistent Demo mode...");
      setDemoMode(!isDemoMode(), true);
    }
  } else if (!isDown && bootBtnWasDown) {
    uint32_t heldMs = nowMs - bootBtnDownMs;
    bootBtnWasDown = false;
    if (!bootBtnLongTriggered && heldMs >= BOOT_DEBOUNCE_MS) {
      if (portalActive) {
        Serial.println("[btn] BOOT short press: stopping Hotspot / Config Portal.");
        stopPortalNonBlocking();
      } else {
        Serial.println("[btn] BOOT short press: starting Hotspot / Config Portal...");
        pixels.setPixelColor(0, pixels.Color(25, 0, 25));
        pixels.show();
        delay(120);
        startPortalNonBlocking();
      }
    }
    bootBtnLongTriggered = false;
  }
}

void renderLeds(uint32_t nowMs) {
  uint16_t power = spiffs_config.brightness_max;
#ifdef FEATURE_LDR
  power = ambientBrightnessToPower();
#endif

  pixels.clear();
  // Set the color of each LED according to the space's state
  for (uint16_t i = 0; i < WS2812_LEN; ++i) {
    switch (states[i]) {
    case SpaceState::Closed:
      pixels.setPixelColor(i, pixels.Color(power, 0, 0));  // closed -> red
      break;
    case SpaceState::Open:
      pixels.setPixelColor(i, pixels.Color(0, power, 0));  // open -> green
      break;
    case SpaceState::Invalid:
      pixels.setPixelColor(i, pixels.Color(power, power / 2, 0));  // invalid response -> orange
      break;
    case SpaceState::Outdated:
      pixels.setPixelColor(i, pixels.Color(0, 0, power));  // unreachable -> blue
      break;
    case SpaceState::Blank:
      pixels.setPixelColor(i, pixels.Color(0, 0, 0));  // missing -> off
      break;
    default:
      break;
    }
  }

  // Odenwilusenz disco when data is stale (>2h without update or cached boot after 15s grace)
  if (power > 0 && odenwilusenzIdx >= 0 && odenwilusenzIdx < (int16_t)WS2812_LEN &&
      shouldShowOdenwilusenzDisco(nowMs)) {
    uint16_t hue = (uint16_t)(((nowMs / 140UL) * 11400UL) & 0xFFFF);
    uint8_t discoVal = (uint8_t)min<uint16_t>(max<uint16_t>(power * 2, 14), 45);
    pixels.setPixelColor(odenwilusenzIdx, pixels.ColorHSV(hue, 255, discoVal));
  }

  pixels.show();
}

void loop() {
  uint32_t nowMs = millis();
  pollSerialCli();
  handleBootButton(nowMs);

  if (portalActive) {
    wifiManager.process();
    if (WiFi.status() == WL_CONNECTED) {
      savePortalParamsIfNeeded();
      loadSavedWifiFromNvs();
      portalActive = false;
      usingFallbackWifi = false;
      usingRandomOpenWifi = false;
      randomOpenSsid = "";
      usbSyncMode = false;
      firstUpdatePending = true;
      lastUpdateMs = nowMs;
      failcount = 0;
      Serial.printf("[portal] Connected via portal! SSID='%s' IP=%s\n",
                    WiFi.SSID().c_str(), WiFi.localIP().toString().c_str());
    } else if (!wifiManager.getConfigPortalActive()) {
      portalActive = false;
      Serial.println("[portal] Portal timed out. Retrying saved / fallback / random open WiFi...");
      if (!tryAnyWifiConnection()) {
        if (!usbSyncMode && !portalActive) {
          startPortalNonBlocking();
        }
      } else {
        firstUpdatePending = !usingRandomOpenWifi;
        lastUpdateMs = millis();
        failcount = 0;
      }
    }
    if (shouldDisplayCachedMap()) {
      renderLeds(nowMs);
    }
    delay(20);
    return;
  }

  if (!usbSyncMode && (firstUpdatePending || (nowMs - lastUpdateMs >= UPDATE_INTERVAL_MS))) {
    firstUpdatePending = false;
    lastUpdateMs = nowMs;
    Serial.println("[map] Updating map...");
    error = !updateMap();
    if (error) {
      ++failcount;
    } else {
      failcount = 0;
    }
    if (failcount > 3) {
      Serial.println("[map] Too many failures; retrying WiFi / random open WiFi / portal...");
      failcount = 0;
      if (WiFi.status() != WL_CONNECTED || usingRandomOpenWifi) {
        usingRandomOpenWifi = false;
        randomOpenSsid = "";
        if (!tryAnyWifiConnection()) {
          if (!usbSyncMode && !portalActive) {
            startPortalNonBlocking();
          }
          return;
        }
      }
    }
  }

  if (shouldDisplayCachedMap() || lastSuccessfulUpdateMs > 0 || usbSyncMode) {
    renderLeds(nowMs);
  }

#ifdef FEATURE_OTA
  ArduinoOTA.handle();
#endif

  delay(20);
}
