#ifndef FACTREE_H
#define FACTREE_H

// Reports each drilled tray to the Factree server, and shows the run set for
// this machine in the Factree app. Included by main.cpp just before loop(),
// after jog.h, because it uses the machine state defined there.
//
// Threads:
//  - loop() (core 1) only ever calls factreeCycleCompleted() and factreeLoop().
//    Neither waits: the shared queue is taken with a zero timeout and a busy
//    mutex just means "try again next pass". The queue is written to flash
//    from loop() itself, and only while the machine is idle, because a flash
//    write stalls both cores and would stall a moving stepper.
//  - factreeTask (core 0) does all networking: HTTPS, NTP, retries.
//  - The web task (core 0) reads the last answer for /run and saves settings.
//
// A start is never refused because of Factree. With no run set in the app the
// server keeps the trays as unassigned.

#include <WiFiClientSecure.h>
#include <time.h>
#include <esp_random.h>

#if __has_include("secrets.h")
#include "secrets.h" // Optional, gitignored. See include/secrets.example.h
#endif

#ifndef FACTREE_DEFAULT_BASE_URL
#define FACTREE_DEFAULT_BASE_URL "https://api.factree.com.au"
#endif

const char *factreeNamespace = "factree"; // NVS namespace for everything here
const int factreeQueueMax = 200;          // Trays held while the server can't be reached
const int factreeBatchMax = 50;           // Trays per POST (server allows 200)
const uint32_t factreeStateEveryMs = 20000;
const uint32_t factreeHttpTimeoutMs = 5000;

struct FactreeConfig {
  String ssid;
  String wifiPass;
  String baseUrl;
  String deviceId;
  String key;
};

struct TrayEntry {
  uint32_t id[3];   // 96 random bits, sent as 24 hex characters
  uint32_t at;      // Unix time it finished, 0 if the clock wasn't set yet
  uint32_t doneMs;  // millis() when it finished (this boot only)
  bool fromBoot;    // Loaded from flash with no time: sent as age_ms 0
};

struct StoredTray { // What is kept in flash: 16 bytes each
  uint32_t id[3];
  uint32_t at;
};

// --- Shared between tasks: hold factreeMutex ---
SemaphoreHandle_t factreeMutex = nullptr;
FactreeConfig factreeConfig;
uint32_t factreeConfigGen = 0;      // Bumped when settings are saved
TrayEntry trayQueue[factreeQueueMax];
int trayCount = 0;
uint32_t traysDropped = 0;          // Oldest trays dropped because the queue was full
bool trayQueueDirty = false;        // Flash copy is out of date
String factreeStateJson = "";       // Last answer from the server, as it came
String factreeLastError = "Not synced yet";
uint32_t factreeLastOkMs = 0;
bool factreeEverOk = false;
time_t factreeLastOkEpoch = 0;

// --- loop() only ---
TrayEntry trayInbox[8];
volatile int trayInboxCount = 0;

// Machine status for the server, copied from loop() a few times a second
portMUX_TYPE factreeStatusMux = portMUX_INITIALIZER_UNLOCKED;
char factreeStatus[128] = "Idle";

bool factreeClockValid() {
  return time(nullptr) > 1700000000; // After Nov 2023: NTP has answered
}

// Small hand-written formatting and JSON helpers. The app partition is nearly
// full (1.25 MB, fixed on machines already in the field because OTA can't
// change the partition table): a JSON library cost 60 KB and printf/strftime
// another 10 KB, which didn't fit.

String trayUuid(const uint32_t id[3]) {
  static const char hex[] = "0123456789abcdef";
  char buf[25];
  for (int w = 0; w < 3; w++) {
    uint32_t v = id[w];
    for (int i = 7; i >= 0; i--) {
      buf[w * 8 + i] = hex[v & 15];
      v >>= 4;
    }
  }
  buf[24] = 0;
  return String(buf);
}

static void put2(char *p, int v) {
  p[0] = '0' + (v / 10) % 10;
  p[1] = '0' + v % 10;
}

// "2026-12-02T03:04:05Z"
String isoTime(time_t t) {
  struct tm tmv;
  gmtime_r(&t, &tmv);
  char b[21];
  int y = tmv.tm_year + 1900;
  put2(b, y / 100);
  put2(b + 2, y % 100);
  b[4] = '-';
  put2(b + 5, tmv.tm_mon + 1);
  b[7] = '-';
  put2(b + 8, tmv.tm_mday);
  b[10] = 'T';
  put2(b + 11, tmv.tm_hour);
  b[13] = ':';
  put2(b + 14, tmv.tm_min);
  b[16] = ':';
  put2(b + 17, tmv.tm_sec);
  b[19] = 'Z';
  b[20] = 0;
  return String(b);
}

// A JSON string literal, quotes included.
String jsonStr(const String &in) {
  static const char hex[] = "0123456789abcdef";
  String out = "\"";
  out.reserve(in.length() + 4);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if ((uint8_t)c < 0x20) {
      out += "\\u00";
      out += hex[(c >> 4) & 15];
      out += hex[c & 15];
    } else {
      out += c;
    }
  }
  out += '"';
  return out;
}

// The value of a string field such as "error":"..." in a server reply, or "".
String jsonStringField(const String &json, const char *name) {
  String pattern = String("\"") + name + "\"";
  int i = json.indexOf(pattern);
  if (i < 0) return "";
  i += pattern.length();
  int n = json.length();
  while (i < n && (json[i] == ' ' || json[i] == ':')) i++;
  if (i >= n || json[i] != '"') return "";
  String out;
  for (i++; i < n && out.length() < 200; i++) {
    char c = json[i];
    if (c == '"') break;
    if (c == '\\' && i + 1 < n) {
      c = json[++i];
      if (c == 'u') {
        i += 4;
        c = '?';
      } else if (c == 'n' || c == 't' || c == 'r') {
        c = ' ';
      }
    }
    out += c;
  }
  return out;
}

// The server's replies are JSON objects; anything else is not passed on.
bool looksLikeJsonObject(String s) {
  s.trim();
  return s.length() >= 2 && s.length() <= 4096 && s[0] == '{' && s[s.length() - 1] == '}';
}

String htmlEscape(const String &in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '&') out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else if (c == '"') out += "&quot;";
    else if (c == '\'') out += "&#39;";
    else if (c == '%') out += "&#37;"; // Never looks like a page placeholder
    else out += c;
  }
  return out;
}

// --- Settings and the saved queue (setup) ---

// Saved settings first; for anything not saved, the values compiled in from
// include/secrets.h (if present), so a machine updated over the air keeps the
// WiFi it had when the credentials were still in main.cpp.
void factreeLoadConfig() {
  Preferences prefs;
  if (prefs.begin(factreeNamespace, true)) { // Fails if nothing was ever saved
    factreeConfig.ssid = prefs.getString("ssid", "");
    factreeConfig.wifiPass = prefs.getString("wpass", "");
    factreeConfig.baseUrl = prefs.getString("base", "");
    factreeConfig.deviceId = prefs.getString("devid", "");
    factreeConfig.key = prefs.getString("key", "");
    prefs.end();
  }
#if defined(WIFI_SSID)
  if (factreeConfig.ssid.isEmpty()) {
    factreeConfig.ssid = WIFI_SSID;
#if defined(WIFI_PASSWORD)
    factreeConfig.wifiPass = WIFI_PASSWORD;
#endif
  }
#endif
#if defined(FACTREE_DEVICE_ID) && defined(FACTREE_MACHINE_KEY)
  if (factreeConfig.deviceId.isEmpty() && factreeConfig.key.isEmpty()) {
    factreeConfig.deviceId = FACTREE_DEVICE_ID;
    factreeConfig.key = FACTREE_MACHINE_KEY;
  }
#endif
  if (factreeConfig.baseUrl.isEmpty()) factreeConfig.baseUrl = FACTREE_DEFAULT_BASE_URL;
}

void factreeLoadQueue() {
  Preferences prefs;
  if (!prefs.begin(factreeNamespace, true)) return;
  size_t len = prefs.getBytesLength("trays");
  int n = len / sizeof(StoredTray);
  if (n > factreeQueueMax) n = factreeQueueMax;
  if (n > 0 && len % sizeof(StoredTray) == 0) {
    StoredTray *buf = new StoredTray[n];
    if (prefs.getBytes("trays", buf, n * sizeof(StoredTray)) == n * sizeof(StoredTray)) {
      for (int i = 0; i < n; i++) {
        TrayEntry &e = trayQueue[i];
        memcpy(e.id, buf[i].id, sizeof(e.id));
        e.at = buf[i].at;
        e.doneMs = 0;
        e.fromBoot = e.at == 0; // Its age is unknown: the server takes it as now
      }
      trayCount = n;
    }
    delete[] buf;
  }
  prefs.end();
  Serial.println("[FACTREE] " + String(trayCount) + " tray(s) waiting to send from before the restart");
}

// --- loop() side: never waits ---

// Called from loop() when a cycle finishes normally (not when a fault aborts it).
void factreeCycleCompleted() {
  if (trayInboxCount >= (int)(sizeof(trayInbox) / sizeof(trayInbox[0]))) {
    traysDropped++; // Can't happen at one tray per cycle, but never overrun
    return;
  }
  TrayEntry &e = trayInbox[trayInboxCount];
  e.id[0] = esp_random();
  e.id[1] = esp_random();
  e.id[2] = esp_random();
  e.at = factreeClockValid() ? (uint32_t)time(nullptr) : 0;
  e.doneMs = millis();
  e.fromBoot = false;
  trayInboxCount = trayInboxCount + 1;
  Serial.println("[FACTREE] Tray finished: " + trayUuid(e.id));
}

// Moves finished trays into the shared queue, if the queue is free right now.
void factreeFlushInbox() {
  if (trayInboxCount == 0) return;
  if (xSemaphoreTake(factreeMutex, 0) != pdTRUE) return; // Next pass
  for (int i = 0; i < trayInboxCount; i++) {
    if (trayCount >= factreeQueueMax) { // Keep the newest: drop the oldest
      memmove(&trayQueue[0], &trayQueue[1], sizeof(TrayEntry) * (factreeQueueMax - 1));
      trayCount--;
      traysDropped++;
    }
    trayQueue[trayCount++] = trayInbox[i];
  }
  trayInboxCount = 0;
  trayQueueDirty = true;
  xSemaphoreGive(factreeMutex);
}

// Writes the queue to flash. Only called while nothing can move.
void factreePersist() {
  static uint32_t retryAt = 0;
  static StoredTray buf[factreeQueueMax];
  if (retryAt && (int32_t)(millis() - retryAt) < 0) return;
  if (xSemaphoreTake(factreeMutex, 0) != pdTRUE) return;
  if (!trayQueueDirty) {
    xSemaphoreGive(factreeMutex);
    return;
  }
  bool clock = factreeClockValid();
  time_t now = time(nullptr);
  int n = trayCount;
  for (int i = 0; i < n; i++) {
    TrayEntry &e = trayQueue[i];
    if (e.at == 0 && !e.fromBoot && clock) e.at = now - (millis() - e.doneMs) / 1000;
    memcpy(buf[i].id, e.id, sizeof(e.id));
    buf[i].at = e.at;
  }
  trayQueueDirty = false;
  xSemaphoreGive(factreeMutex);

  bool ok = false;
  Preferences prefs;
  if (prefs.begin(factreeNamespace, false)) {
    if (n > 0) {
      ok = prefs.putBytes("trays", buf, n * sizeof(StoredTray)) == n * sizeof(StoredTray);
    } else {
      ok = !prefs.isKey("trays") || prefs.remove("trays");
    }
    prefs.end();
  }
  if (ok) {
    retryAt = 0;
  } else {
    Serial.println("[FACTREE] Could not save the tray queue to flash - retrying");
    retryAt = millis() + 5000;
    if (xSemaphoreTake(factreeMutex, 0) == pdTRUE) { // Else it is retried with the next change
      trayQueueDirty = true;
      xSemaphoreGive(factreeMutex);
    }
  }
}

// Called at the end of every loop() pass. machineIdle: nothing is moving and
// nothing is about to (no cycle, jog, start request or OTA).
void factreeLoop(bool machineIdle) {
  factreeFlushInbox();
  if (machineIdle) factreePersist();

  static uint32_t lastSnapshot = 0;
  if (millis() - lastSnapshot >= 250) {
    lastSnapshot = millis();
    portENTER_CRITICAL(&factreeStatusMux);
    strlcpy(factreeStatus, machineStatus.c_str(), sizeof(factreeStatus));
    portEXIT_CRITICAL(&factreeStatusMux);
  }
}

// --- Network task (core 0) ---

void factreeSetError(const String &error) {
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  bool changed = factreeLastError != error;
  factreeLastError = error;
  xSemaphoreGive(factreeMutex);
  if (changed && error.length()) Serial.println("[FACTREE] " + error);
}

// Returns the HTTP code, or a negative HTTPClient error.
int factreePost(const FactreeConfig &cfg, const char *path, const String &body, String &response) {
  String url = cfg.baseUrl + path;
  bool https = url.startsWith("https://");
  WiFiClientSecure secure;
  WiFiClient plain;
  if (https) {
    // FOLLOW-UP: the server certificate is NOT verified. A trusted root CA
    // (Google Trust Services, for api.factree.com.au) should be embedded with
    // secure.setCACert() so the machine key can't be read by a fake server on
    // the network. Until then the link is encrypted but not authenticated.
    secure.setInsecure();
    secure.setHandshakeTimeout(factreeHttpTimeoutMs / 1000);
  }
  HTTPClient http;
  bool begun = https ? http.begin(secure, url) : http.begin(plain, url);
  if (!begun) return HTTPC_ERROR_CONNECTION_REFUSED;
  http.setConnectTimeout(factreeHttpTimeoutMs);
  http.setTimeout(factreeHttpTimeoutMs);
  http.setAuthorization(cfg.deviceId.c_str(), cfg.key.c_str());
  http.addHeader("Content-Type", "application/json");
  int code = http.POST(body);
  if (code > 0) response = http.getString();
  http.end();
  return code;
}

String factreeErrorText(int code, const String &response) {
  if (code < 0) return "Could not reach the server (" + HTTPClient::errorToString(code) + ")";
  String detail = jsonStringField(response, "error");
  if (detail.length()) detail = ": " + detail;
  if (code == 401) return "Server refused the device id or machine key (401)" + detail;
  if (code == 403) return "The organisation has no Nursery module (403)" + detail;
  return "Server error, HTTP " + String(code) + detail;
}

// Keeps a /state or /cycles answer (the run details) for /run, as it came.
void factreeKeepState(const String &json) {
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  factreeStateJson = json;
  factreeLastError = "";
  factreeEverOk = true;
  factreeLastOkMs = millis();
  factreeLastOkEpoch = factreeClockValid() ? time(nullptr) : 0;
  xSemaphoreGive(factreeMutex);
}

// Sends one batch of waiting trays. Returns the HTTP code (200 = sent).
int factreeSendCycles(const FactreeConfig &cfg) {
  static TrayEntry batch[factreeBatchMax];
  int n = 0;
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  for (; n < trayCount && n < factreeBatchMax; n++) batch[n] = trayQueue[n];
  xSemaphoreGive(factreeMutex);
  if (n == 0) return 200;

  bool clock = factreeClockValid();
  time_t now = time(nullptr);
  String body = "{\"firmware_version\":" + jsonStr(CURRENT_FIRMWARE_VERSION) + ",\"cycles\":[";
  body.reserve(80 + n * 64);
  for (int i = 0; i < n; i++) {
    if (i) body += ',';
    body += "{\"client_uuid\":\"" + trayUuid(batch[i].id) + "\",";
    if (batch[i].at) {
      body += "\"at\":\"" + isoTime(batch[i].at) + "\"}";
    } else if (batch[i].fromBoot) {
      body += "\"age_ms\":0}"; // Finished before a restart, time unknown
    } else if (clock) {
      body += "\"at\":\"" + isoTime(now - (millis() - batch[i].doneMs) / 1000) + "\"}";
    } else {
      body += "\"age_ms\":" + String((uint32_t)(millis() - batch[i].doneMs)) + "}";
    }
  }
  body += "]}";
  String response;
  int code = factreePost(cfg, "/api/nursery-machines/device/cycles", body, response);
  if (code != 200) {
    factreeSetError("Trays not sent: " + factreeErrorText(code, response));
    return code;
  }
  int a = response.indexOf("\"accepted\"");
  int listStart = a < 0 ? -1 : response.indexOf('[', a);
  int listEnd = listStart < 0 ? -1 : response.indexOf(']', listStart);
  if (!looksLikeJsonObject(response) || listEnd < 0) {
    factreeSetError("Trays not sent: the server's reply could not be read");
    return -100;
  }
  String accepted = response.substring(listStart, listEnd + 1); // ["uuid",...]
  // Forget only what the server says it has (it also returns uuids it already had)
  int forgotten = 0;
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  for (int i = trayCount - 1; i >= 0; i--) {
    if (accepted.indexOf("\"" + trayUuid(trayQueue[i].id) + "\"") >= 0) {
      memmove(&trayQueue[i], &trayQueue[i + 1], sizeof(TrayEntry) * (trayCount - i - 1));
      trayCount--;
      forgotten++;
    }
  }
  if (forgotten) trayQueueDirty = true; // loop() saves it when the machine is idle
  xSemaphoreGive(factreeMutex);
  Serial.println("[FACTREE] Sent " + String(n) + " tray(s), " + String(forgotten) + " accepted");
  factreeKeepState(response);
  if (forgotten == 0) return -101; // Nothing accepted: don't resend in a tight loop
  return 200;
}

int factreeSendState(const FactreeConfig &cfg) {
  char status[sizeof(factreeStatus)];
  portENTER_CRITICAL(&factreeStatusMux);
  memcpy(status, factreeStatus, sizeof(status));
  portEXIT_CRITICAL(&factreeStatusMux);
  String body = "{\"firmware_version\":" + jsonStr(CURRENT_FIRMWARE_VERSION) +
                ",\"status\":" + jsonStr(status) + "}";
  String response;
  int code = factreePost(cfg, "/api/nursery-machines/device/state", body, response);
  if (code != 200) {
    factreeSetError(factreeErrorText(code, response));
    return code;
  }
  if (!looksLikeJsonObject(response)) {
    factreeSetError("The server's reply could not be read");
    return -100;
  }
  factreeKeepState(response);
  return 200;
}

void factreeTask(void *) {
  bool ntpStarted = false;
  uint32_t nextStateAt = 0;
  uint32_t retryAt = 0;
  uint32_t gen = UINT32_MAX;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    if (WiFi.status() != WL_CONNECTED) {
      factreeSetError(WiFi.getMode() == WIFI_AP ? "No WiFi: the drill is running its own setup network"
                                                : "No WiFi connection");
      continue;
    }
    if (!ntpStarted) {
      configTime(0, 0, "pool.ntp.org", "time.google.com"); // UTC
      ntpStarted = true;
    }
    FactreeConfig cfg;
    bool changed;
    xSemaphoreTake(factreeMutex, portMAX_DELAY);
    cfg = factreeConfig;
    changed = gen != factreeConfigGen;
    gen = factreeConfigGen;
    xSemaphoreGive(factreeMutex);
    if (changed) { // New settings: try straight away
      retryAt = 0;
      nextStateAt = millis();
    }
    if (cfg.deviceId.isEmpty() || cfg.key.isEmpty()) {
      factreeSetError("Not registered: enter the device id and machine key from the Factree app");
      continue;
    }
    if (retryAt && (int32_t)(millis() - retryAt) < 0) continue;
    retryAt = 0;

    int waiting;
    xSemaphoreTake(factreeMutex, portMAX_DELAY);
    waiting = trayCount;
    xSemaphoreGive(factreeMutex);
    bool sent = false;
    if (waiting > 0) {
      int code = factreeSendCycles(cfg);
      if (code != 200) {
        // A wrong key or missing module won't fix itself quickly
        retryAt = millis() + ((code == 401 || code == 403) ? 60000 : 20000);
        continue;
      }
      sent = true;
    }
    if (sent || (int32_t)(millis() - nextStateAt) >= 0) {
      int code = factreeSendState(cfg);
      nextStateAt = millis() + factreeStateEveryMs;
      if (code != 200) retryAt = millis() + ((code == 401 || code == 403) ? 60000 : 20000);
    }
  }
}

// Called from setup() before WiFi is started.
void factreeBegin() {
  factreeMutex = xSemaphoreCreateMutex();
  factreeLoadConfig();
  factreeLoadQueue();
}

// Called from setup() once WiFi is up (or the setup network is).
void factreeStartTask() {
  // Stack sized for an HTTPS request (the TLS buffers themselves are on the heap)
  if (xTaskCreatePinnedToCore(factreeTask, "factree", 10240, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("[FACTREE] Failed to start the network task - trays are kept but not sent");
  }
}

// --- Web pages (web task) ---

// GET /run: what the Factree app has set for this machine, and the sync state.
void handleRun() {
  String state, error;
  int queued;
  uint32_t dropped, okMs = 0;
  bool everOk, registered;
  time_t okEpoch;
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  state = factreeStateJson;
  error = factreeLastError;
  queued = trayCount + trayInboxCount;
  dropped = traysDropped;
  everOk = factreeEverOk;
  okMs = factreeLastOkMs;
  okEpoch = factreeLastOkEpoch;
  registered = factreeConfig.deviceId.length() && factreeConfig.key.length();
  xSemaphoreGive(factreeMutex);

  String json = "{\"registered\":" + String(registered ? "true" : "false") +
                ",\"queued\":" + String(queued) + ",\"dropped\":" + String(dropped) +
                ",\"last_ok_s_ago\":" + (everOk ? String((millis() - okMs) / 1000) : String("null")) +
                ",\"last_ok_at\":" + (okEpoch ? "\"" + isoTime(okEpoch) + "\"" : String("null")) +
                ",\"error\":" + jsonStr(error) +
                ",\"state\":" + (state.length() ? state : String("null")) + "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

// Factree placeholders on the main page. Secrets are never sent back.
void factreeFillPage(String &html) {
  FactreeConfig cfg;
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  cfg = factreeConfig;
  xSemaphoreGive(factreeMutex);
  html.replace("%FT_WIFIPASS%", cfg.wifiPass.length() ? "set" : "not set");
  html.replace("%FT_KEYSET%", cfg.key.length() ? "set" : "not set");
  // User-entered values last, escaped, so they can't form a placeholder
  html.replace("%FT_SSID%", htmlEscape(cfg.ssid));
  html.replace("%FT_BASE%", htmlEscape(cfg.baseUrl));
  html.replace("%FT_DEVICE%", htmlEscape(cfg.deviceId));
}

void sendSettingsPage(int code, const String &message, bool restarting) {
  String html = "<html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<meta http-equiv='refresh' content='" + String(restarting ? 15 : 3) + ";url=/'>";
  html += "<title>Drill settings</title></head><body style='font-family:Arial,sans-serif;padding:16px'>";
  html += "<p>" + htmlEscape(message) + "</p><p><a href='/'>Back to control panel</a></p></body></html>";
  server.send(code, "text/html", html);
}

// POST /settings. A blank WiFi password or machine key keeps the saved one.
void handleSettings() {
  String ssid = server.arg("ssid");
  String wifiPass = server.arg("wifipass");
  String base = server.arg("base");
  String device = server.arg("device");
  String key = server.arg("key");
  ssid.trim();
  base.trim();
  device.trim();
  key.trim();
  while (base.endsWith("/")) base.remove(base.length() - 1);
  if (base.isEmpty()) base = FACTREE_DEFAULT_BASE_URL;
  if (!(base.startsWith("https://") || base.startsWith("http://")) || base.length() > 200) {
    sendSettingsPage(400, "Not saved: the server address must start with https://", false);
    return;
  }
  if (ssid.length() > 32 || wifiPass.length() > 64 || device.length() > 64 || key.length() > 200) {
    sendSettingsPage(400, "Not saved: a value is too long", false);
    return;
  }

  bool busy = false;
  motionCall([&]() {
    busy = drillState != DRILL_IDLE || webStartFlag || jogIsActive() || otaActive || settingsBusy;
    if (!busy) settingsBusy = true;
  });
  if (busy) {
    sendSettingsPage(409, "Not saved: wait until the machine is Idle", false);
    return;
  }

  FactreeConfig next;
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  next = factreeConfig;
  xSemaphoreGive(factreeMutex);
  bool wifiChanged = ssid != next.ssid || (wifiPass.length() && wifiPass != next.wifiPass);
  next.ssid = ssid;
  if (wifiPass.length()) next.wifiPass = wifiPass;
  if (ssid.isEmpty()) next.wifiPass = "";
  next.baseUrl = base;
  if (device != next.deviceId) {
    next.deviceId = device;
    if (key.isEmpty()) next.key = ""; // A key belongs to one device id
  }
  if (key.length()) next.key = key;

  bool ok = false;
  Preferences prefs;
  if (prefs.begin(factreeNamespace, false)) {
    ok = prefs.putString("ssid", next.ssid) == next.ssid.length() &&
         prefs.putString("wpass", next.wifiPass) == next.wifiPass.length() &&
         prefs.putString("base", next.baseUrl) == next.baseUrl.length() &&
         prefs.putString("devid", next.deviceId) == next.deviceId.length() &&
         prefs.putString("key", next.key) == next.key.length();
    prefs.end();
  }
  if (!ok) {
    settingsBusy = false;
    sendSettingsPage(500, "NOT saved: the flash write failed", false);
    return;
  }
  xSemaphoreTake(factreeMutex, portMAX_DELAY);
  factreeConfig = next;
  factreeConfigGen++;
  factreeStateJson = ""; // May be another machine now
  xSemaphoreGive(factreeMutex);
  Serial.println("[FACTREE] Settings saved (server " + next.baseUrl + ", device " + next.deviceId +
                 (wifiChanged ? ", new WiFi: restarting)" : ")"));
  if (wifiChanged) {
    sendSettingsPage(200, "Saved. The drill is restarting to join the WiFi network \"" + next.ssid +
                              "\". If it can't, it starts its own setup network again.", true);
    delay(1000); // Let the reply go out. settingsBusy stops a start meanwhile.
    ESP.restart();
  }
  settingsBusy = false;
  sendSettingsPage(200, "Saved. Factree is being contacted with the new settings.", false);
}

#endif // FACTREE_H
