
#include <Arduino.h>
#include <AccelStepper.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <HTTPClient.h>
#include <Update.h>
#include <Preferences.h>
#include <webpage.h>
#include <debugpage.h>
#include <motion_call.h>
#include <version.h>
#include "soc/gpio_struct.h" // GPIO.out_w1tc / out_w1ts, for the E-stop ISR

String machineStatus = "Idle";

// Pin Definitions (classic ESP32 / denky32 - GPIO 6-11 are SPI flash, unusable)
#define z_axis_step 32
#define z_axis_dir 33
#define z_axis_home 5
#define drills 21
// Secondary Z stepper (dual-Z gantry). Drives the same up/down drilling axis
// as the primary, from its own driver, with its own upper limit switch so the
// axis levels itself during homing.
// STEP is on GPIO27 rather than GPIO12 on purpose: GPIO12 is the MTDI strapping
// pin and must read LOW at boot or the chip selects the wrong flash voltage and
// won't start. GPIO27 is a plain GPIO with no boot-time role.
#define z2_axis_step 27
#define z2_axis_dir 13
#define z2_axis_home 18
#define x_axis_step 25
#define x_axis_dir 26
#define x_axis_home 15
#define start_button 4
// Emergency stop: normally-closed contact between GPIO19 and GND, internal
// pull-up on. Healthy = LOW. Pressing the button OR a broken/unplugged wire
// lets the pin float HIGH, so a wiring failure stops the machine too.
#define estop_pin 19

// Set false if the drill relay board is the active-LOW opto-isolated type.
// The original machine wiring is active-HIGH: HIGH energises the drills.
const bool drillsActiveHigh = true;

void setDrills(bool on) {
  digitalWrite(drills, (on == drillsActiveHigh) ? HIGH : LOW);
}

// --- Non-blocking drill and homing state machine ---
// Declared up here (rather than next to the state machine) so the web handlers
// below can refuse requests while a cycle is running.
enum DrillState {
  DRILL_IDLE,
  DRILL_START,
  DRILL_Z_DOWN,
  DRILL_Z_RETRACT,
  DRILL_Z_HOME_START,
  DRILL_Z_HOME_RUN,
  DRILL_X_MOVE_RUN,
  DRILL_NEXT_ROW,
  DRILL_FINISH_START,
  DRILL_FINISH_X_MOVE,
  DRILL_FINISH_X_HOME,
  DRILL_DONE
};
DrillState drillState = DRILL_IDLE;

// Latched fault. Set when homing overtravels; blocks any new cycle until the
// operator acknowledges it via the Clear Fault button, so a broken limit switch
// can't be restarted into by simply pressing start again.
bool machineFault = false;
String faultMessage = "";

void raiseFault(const String &message) {
  machineFault = true;
  faultMessage = message;
  Serial.println("FAULT: " + message);
}

// --- Emergency stop ---
// Set by the interrupt, consumed by loop(). The ISR itself cuts the drill relay
// with a direct register write (safe from interrupt context, and immediate even
// if loop() is busy). The steppers only ever step from loop() (cycle and jog),
// so they stop on the very next pass, where loop() latches a fault.
volatile bool estopTripped = false;

void IRAM_ATTR estopISR() {
  if (drillsActiveHigh) {
    GPIO.out_w1tc = (1UL << drills);
  } else {
    GPIO.out_w1ts = (1UL << drills);
  }
  estopTripped = true;
}

// True while the E-stop circuit is open (button pressed or wire broken).
bool isEstopActive() {
  return digitalRead(estop_pin) == HIGH;
}

AccelStepper zAxisStepper(AccelStepper::DRIVER, z_axis_step, z_axis_dir);
AccelStepper zAxisStepper2(AccelStepper::DRIVER, z2_axis_step, z2_axis_dir);
AccelStepper xAxisStepper(AccelStepper::DRIVER, x_axis_step, x_axis_dir);

// Direction of each Z motor. Negative steps (homing) must move UP toward the
// limit switches. Flip these instead of swapping the motor coil wires. Applied
// in setup().
const bool z1InvertDir = true;
const bool z2InvertDir = true;

// --- Dual Z axis helpers ---
// The two Z motors are mechanically locked to the same axis, so every normal
// move is issued to both. Homing is the one exception: see runZHoming().
void zSetSpeedAccel(float maxSpeed, float acceleration) {
  zAxisStepper.setMaxSpeed(maxSpeed);
  zAxisStepper.setAcceleration(acceleration);
  zAxisStepper2.setMaxSpeed(maxSpeed);
  zAxisStepper2.setAcceleration(acceleration);
}

void zMoveTo(long position) {
  zAxisStepper.moveTo(position);
  zAxisStepper2.moveTo(position);
}

void zMoveBy(long steps) {
  zAxisStepper.move(steps);
  zAxisStepper2.move(steps);
}

void zRun() {
  zAxisStepper.run();
  zAxisStepper2.run();
}

bool zIsMoving() {
  return zAxisStepper.distanceToGo() != 0 || zAxisStepper2.distanceToGo() != 0;
}

// Halt in place. setCurrentPosition() zeroes the speed and clears the target,
// unlike stop(), which only schedules a deceleration ramp.
void haltAllMotion() {
  zAxisStepper.setCurrentPosition(zAxisStepper.currentPosition());
  zAxisStepper2.setCurrentPosition(zAxisStepper2.currentPosition());
  xAxisStepper.setCurrentPosition(xAxisStepper.currentPosition());
}

const int waitTime = 100;
String startButtonStatus = "<span style='color:#888;'>Not pressed</span>"; // Initial status of the start button

// Step rates. The web server used to share loop() and delayed it 1 ms per pass,
// which capped every motor at about 1000 steps/s whatever was set here. It now
// has its own core and these are the real speeds, so they are set to that old
// effective rate. Previously Z 2000/2000, X 2000/4000: raise in small steps.

// Speeds set on the main page. Homing onto the switches never goes faster than
// the fixed speeds below, so it stops in the same place.
const int speedMin = 250;
const int speedMax = 2000;
int zDownSpeed = 1000; // Drilling down
int zUpSpeed = 1000;   // Retracting up
int xSpeed = 1000;     // X moves

// Z axis parameters
int zAxisMoveDownDistance = 5000; // How far the Z axis moves down while drilling 
const int zAxisSpeedUp = 1000; // Top speed of Z axis while homing
const int zAxisAccelerationDown = 5000; // Acceleration of Z axis while drilling
const int zAxisAccelerationUp = 5000; // Acceleration of Z axis while moving up

// How far to pull the bits up before switching the drills off. Never above the
// home position, however shallow the drilling distance is.
const long zRetractDistance = 4000;

// X may start its row move while Z is still homing once both Z motors are within
// this many steps of home. The bits must be clear of the job at this height.
const long zClearForXSteps = 1000;

// Homing overtravel guard. Home is position 0, so a homing move should take
// roughly abs(currentPosition()) steps to reach the switch. If a motor travels
// that far plus this margin and its switch still hasn't closed, the switch is
// broken, unplugged or misaligned - stop rather than grind into the end stop.
const int zHomingOvertravelPercent = 10; // Extra travel allowed, in percent
const long zHomingMinAllowance = 200;    // Floor, for homing that starts near 0

// Until a motor has actually touched its switch once, position 0 means "wherever
// the axis happened to be at power-on", not home - so the step budget above is
// meaningless. The first homing of each motor gets this flat budget instead,
// which still catches a dead switch, just less tightly.
const long zHomingBootAllowance = 20000;

// // X axis parameters
const int xAxisSpeedHoming = 1000; // Top speed of X axis onto its home switch
const int xAxisAccelerationDrilling = 2000; // Acceleration of X axis while drilling
const int xAxisAccelerationHoming = 2000; // Acceleration of X axis while moving
int xAxisMoveDistance = -2820; // How far the X axis moves while drilling

// WiFi credentials, Factree server and machine key: saved on the machine from
// its own web page (Factree settings), kept in flash. See include/factree.h.
// None are written here: the repository is public.

// Fallback portal: if no WiFi is set, or it can't be joined at boot, the drill
// creates its own open network (no password) and serves the page there, where
// the WiFi can be entered.
const char* portalSsid = "98CellDrill";
DNSServer dnsServer;
bool portalActive = false;

WebServer server(80);

// Web start flag
volatile bool webStartFlag = false;



// --- Saved defaults ---
// Kept in flash (NVS), so they survive power cycles and firmware updates. Once
// saved they replace the values compiled in above. One record, so a power cut
// while saving leaves either the old settings or the new ones, never a mixture.
struct SavedSettings {
  uint32_t version;
  int32_t z;
  int32_t x;
  int32_t zDown;
  int32_t zUp;
  int32_t xSpeed;
};
struct SavedSettingsV1 { // Had one speed for everything
  uint32_t version;
  int32_t z;
  int32_t x;
  int32_t speed;
};
const uint32_t settingsVersion = 2; // Change if the struct changes
SavedSettings savedSettings = {};
bool haveSavedSettings = false;

bool speedValid(int speed) { return speed >= speedMin && speed <= speedMax; }

bool settingsValid(const SavedSettings &s) {
  return s.version == settingsVersion && s.z > 0 && s.x != 0 &&
         speedValid(s.zDown) && speedValid(s.zUp) && speedValid(s.xSpeed);
}

bool readSettings(SavedSettings &s) {
  Preferences prefs;
  if (!prefs.begin("drill", true)) return false; // Nothing saved yet
  bool ok = false;
  size_t size = prefs.getBytesLength("settings");
  if (size == sizeof(s)) {
    ok = prefs.getBytes("settings", &s, sizeof(s)) == sizeof(s);
  } else if (size == sizeof(SavedSettingsV1)) {
    SavedSettingsV1 old;
    ok = prefs.getBytes("settings", &old, sizeof(old)) == sizeof(old) && old.version == 1;
    s = {settingsVersion, old.z, old.x, old.speed, old.speed, old.speed};
  }
  prefs.end();
  return ok && settingsValid(s);
}

// Reads back what was written, so true means it is really stored.
bool writeSettings(const SavedSettings &s) {
  Preferences prefs;
  if (!prefs.begin("drill", false)) return false;
  bool ok = prefs.putBytes("settings", &s, sizeof(s)) == sizeof(s);
  prefs.end();
  SavedSettings check = {};
  return ok && readSettings(check) && memcmp(&check, &s, sizeof(s)) == 0;
}

String settingsText(const SavedSettings &s) {
  return "Z=" + String(s.z) + " X=" + String(s.x) + " Z down speed=" + String(s.zDown) +
         " Z up speed=" + String(s.zUp) + " X speed=" + String(s.xSpeed);
}

SavedSettings currentSettings() {
  return {settingsVersion, zAxisMoveDownDistance, xAxisMoveDistance, zDownSpeed, zUpSpeed, xSpeed};
}

void applySettings(const SavedSettings &s) {
  zAxisMoveDownDistance = s.z;
  xAxisMoveDistance = s.x;
  zDownSpeed = s.zDown;
  zUpSpeed = s.zUp;
  xSpeed = s.xSpeed;
}

// Called from setup(), before the web task starts.
void loadSettings() {
  haveSavedSettings = readSettings(savedSettings);
  if (haveSavedSettings) {
    applySettings(savedSettings);
  } else {
    savedSettings = currentSettings();
  }
  Serial.println(String(haveSavedSettings ? "Saved settings loaded: " : "No saved settings, using built-in: ") +
                 settingsText(currentSettings()));
}

void factreeFillPage(String &html); // Defined in factree.h

// HTML page from include/webpage.h and style.h
String getHTML() {
  String html(DRILL_CONTROL_HTML);
  html.replace("%ZDOWN%", String(zDownSpeed));
  html.replace("%ZUP%", String(zUpSpeed));
  html.replace("%XSPEED%", String(xSpeed));
  html.replace("%DEFAULTS%", settingsText(savedSettings));
  html.replace("%ZAXIS%", String(zAxisMoveDownDistance));
  html.replace("%XAXIS%", String(xAxisMoveDistance));
  html.replace("%STYLE%", String(DRILL_CONTROL_STYLE));
  html.replace("%VERSION%", String(CURRENT_FIRMWARE_VERSION));
  String startBtn;
  motionCall([&]() { startBtn = startButtonStatus; });
  html.replace("%STARTBTN%", startBtn);
  
  // Replace pin placeholders
  html.replace("%ZAXIS_STEP%", String(z_axis_step));
  html.replace("%ZAXIS_DIR%", String(z_axis_dir));
  html.replace("%ZAXIS_HOME%", String(z_axis_home));
  html.replace("%Z2AXIS_STEP%", String(z2_axis_step));
  html.replace("%Z2AXIS_DIR%", String(z2_axis_dir));
  html.replace("%Z2AXIS_HOME%", String(z2_axis_home));
  html.replace("%DRILLS%", String(drills));
  html.replace("%XAXIS_STEP%", String(x_axis_step));
  html.replace("%XAXIS_DIR%", String(x_axis_dir));
  html.replace("%XAXIS_HOME%", String(x_axis_home));
  html.replace("%START_BUTTON%", String(start_button));
  html.replace("%ESTOP%", String(estop_pin));
  factreeFillPage(html); // Last: it inserts values typed on the page

  return html;
}
// Set while an update downloads. loop() keeps running meanwhile, so this stops a
// cycle or jog starting that the reboot would cut off.
bool otaActive = false;
// Set while the Factree settings are saved, or the machine restarts for new
// WiFi: a cycle or jog may not start meanwhile (a flash write stalls the
// steppers). See handleSettings() in factree.h.
volatile bool settingsBusy = false;
bool jogIsActive(); // Defined in jog.h

// Reporting trays to the Factree server: needs the machine state above
#include <factree.h>

// Releases are published to FactreeTech production: tools/copy_firmware.py
// writes them into HHjsFrontEnd/public/firmware/98CellDrill, which goes live
// with the next production frontend deploy. A file that isn't there does not
// 404: the site's catch-all answers 200 with index.html, so both the
// version file and the image are checked before anything is flashed.
const char *otaVersionUrl = "https://tech.factree.com.au/firmware/98CellDrill/version.json";
const int otaMinImageBytes = 100000; // index.html is ~1 KB, a real image ~1.2 MB

void runOTA() {
  WiFiClientSecure otaClient;
  otaClient.setInsecure(); // As factree.h: certificate pinning is a follow-up
  HTTPClient http;
  Serial.println("Checking for firmware update...");
  http.begin(otaClient, otaVersionUrl);
  int httpCode = http.GET();
  Serial.print("HTTP code for version.json: ");
  Serial.println(httpCode);
  if (httpCode == 200) {
    String payload = http.getString();
    Serial.println("version.json: " + payload);
    payload.trim();
    if (!payload.startsWith("{") || payload.indexOf("\"version\":") < 0 ||
        payload.indexOf("\"firmware_url\":") < 0) {
      server.send(200, "text/plain", "No firmware published yet (the server sent no version file).");
      http.end();
      return;
    }
    int vIdx = payload.indexOf("\"version\":");
    int vStart = payload.indexOf('"', vIdx + 10) + 1;
    int vEnd = payload.indexOf('"', vStart);
    String remoteVersion = payload.substring(vStart, vEnd);
    Serial.println("Remote version: " + remoteVersion);
    if (String(CURRENT_FIRMWARE_VERSION) == remoteVersion) {
      server.send(200, "text/plain", "Firmware is up to date.");
      http.end();
      return;
    }
    int urlIdx = payload.indexOf("\"firmware_url\":");
    int urlStart = payload.indexOf('"', urlIdx + 15) + 1;
    int urlEnd = payload.indexOf('"', urlStart);
    String firmwareUrl = payload.substring(urlStart, urlEnd);
    Serial.println("Firmware URL: " + firmwareUrl);
    http.end();
    // Download and update firmware
    if (!firmwareUrl.startsWith("https://") || !firmwareUrl.endsWith(".bin")) {
      server.send(200, "text/plain", "version.json names no firmware image.");
      return;
    }
    http.begin(otaClient, firmwareUrl);
    int fwCode = http.GET();
    if (fwCode == 200) {
      int contentLength = http.getSize();
      if (contentLength < otaMinImageBytes) {
        Serial.println("Firmware too small: " + String(contentLength) + " bytes");
        server.send(200, "text/plain", "The server sent no firmware image (" + String(contentLength) + " bytes).");
        http.end();
        return;
      }
      bool canBegin = Update.begin(contentLength);
      if (canBegin) {
        Serial.println("Begin OTA update...");
        size_t written = Update.writeStream(http.getStream());
        if (written == contentLength) {
          Serial.println("Written : " + String(written) + " successfully");
        } else {
          Serial.println("Written only : " + String(written) + "/" + String(contentLength) + ". Retry?");
        }
        if (Update.end()) {
          if (Update.isFinished()) {
            Serial.println("Update successfully completed. Rebooting.");
            String redirectHtml = "<html><head><meta http-equiv='refresh' content='1;url=/'></head><body>Update successful. Rebooting...</body></html>";
            server.send(200, "text/html", redirectHtml);
            delay(1000);
            ESP.restart();
          } else {
            Serial.println("Update not finished. Something went wrong.");
            server.send(200, "text/plain", "Update not finished. Something went wrong.");
          }
        } else {
          Serial.println("Error Occurred. Error #: " + String(Update.getError()));
          server.send(200, "text/plain", "Update failed. Error #: " + String(Update.getError()));
        }
      } else {
        Serial.println("Not enough space to begin OTA");
        server.send(200, "text/plain", "Not enough space to begin OTA");
      }
    } else {
      Serial.println("Could not download firmware");
      server.send(200, "text/plain", "Could not download firmware");
    }
    http.end();
  } else {
    Serial.println("Could not fetch version.json");
    server.send(200, "text/plain", "Could not fetch version.json");
    http.end();
  }
}

// OTA update handler
void handleOTA() {
  // The update ends in a reboot, which would lose the Z origin and leave the
  // drill relay to chance. Only allow it from a standstill.
  bool allowed = false;
  motionCall([&]() {
    allowed = drillState == DRILL_IDLE && !webStartFlag && !jogIsActive();
    if (allowed) otaActive = true;
  });
  if (!allowed) {
    Serial.println("OTA refused: machine is busy");
    server.send(409, "text/plain",
                "Cycle in progress - wait for the machine to return to Idle before updating.");
    return;
  }
  runOTA(); // Reboots if it succeeds
  motionCall([&]() { otaActive = false; });
}

// Logs every web request, its form values and the response code.
bool logWebRequest(WebServer &srv, Middleware::Callback next) {
  String line = "[WEB] " + srv.client().remoteIP().toString() + " " +
                http_method_str(srv.method()) + " " + srv.uri().substring(0, 80);
  for (int i = 0; i < srv.args(); i++) {
    if (srv.argName(i) == "plain") continue; // Raw copy of the request body
    bool secret = srv.argName(i) == "wifipass" || srv.argName(i) == "key"; // Never logged
    line += " " + srv.argName(i).substring(0, 32) + "=" +
            (secret ? String(srv.arg(i).length() ? "***" : "") : srv.arg(i).substring(0, 32));
  }
  Serial.println(line); // Before the handler: a successful OTA never returns
  unsigned long startedAt = millis();
  bool handled = next();
  Serial.println("[WEB]   -> " + String(srv.responseCode()) + " (" +
                 String(millis() - startedAt) + " ms)");
  return handled;
}

void handleRoot() {
  server.send(200, "text/html", getHTML());
}

void handleUpdate() {
  bool hasZ = server.hasArg("z"), hasX = server.hasArg("x");
  int z = server.arg("z").toInt(), x = server.arg("x").toInt();
  if (hasZ && z <= 0) { // Also catches a blank box; negative would drive Z up
    Serial.println("[WEB] Update refused: Z must be above 0");
    server.send(400, "text/plain", "Not saved: Z must be above 0");
    return;
  }
  if (hasX && x == 0) { // Also catches a blank box; would drill every row in one place
    Serial.println("[WEB] Update refused: X must not be 0");
    server.send(400, "text/plain", "Not saved: X must not be 0");
    return;
  }
  for (const char *name : {"zdown", "zup", "xspeed"}) {
    if (server.hasArg(name) && !speedValid(server.arg(name).toInt())) {
      server.send(400, "text/plain", "Not saved: speed must be " + String(speedMin) +
                  " to " + String(speedMax));
      return;
    }
  }
  bool hasZDown = server.hasArg("zdown"), hasZUp = server.hasArg("zup"), hasXSpeed = server.hasArg("xspeed");
  int newZDown = server.arg("zdown").toInt(), newZUp = server.arg("zup").toInt();
  int newXSpeed = server.arg("xspeed").toInt();
  SavedSettings s = {};
  bool wantSave = server.hasArg("save");
  bool busy = false;
  motionCall([&]() {
    // A flash write pauses both cores, so never save while something moves
    busy = wantSave && (drillState != DRILL_IDLE || webStartFlag || jogIsActive());
    if (busy) return;
    s = currentSettings();
    if (hasZ) s.z = z;
    if (hasX) s.x = x;
    if (hasZDown) s.zDown = newZDown;
    if (hasZUp) s.zUp = newZUp;
    if (hasXSpeed) s.xSpeed = newXSpeed;
    applySettings(s); // Used from the next move
  });
  if (busy) {
    Serial.println("[WEB] Save refused: machine is busy");
    server.send(409, "text/plain", "Not saved: wait until the machine is Idle");
    return;
  }
  String values = settingsText(s);
  Serial.println("[WEB] Values now " + values);
  if (wantSave) {
    if (!settingsValid(s) || !writeSettings(s)) {
      Serial.println("[WEB] SAVE FAILED: " + values);
      server.send(500, "text/plain", "In use now, but NOT saved as defaults - flash write failed");
      return;
    }
    savedSettings = s;
    haveSavedSettings = true;
    Serial.println("[WEB] Saved as defaults: " + values);
    server.send(200, "text/plain", values);
    return;
  }
  if (server.hasArg("ajax")) { // Sent by the page's script: no reload needed
    server.send(200, "text/plain", "In use (until power off): " + values);
    return;
  }
  server.sendHeader("Location", "/");
  server.send(303);
}

String startBlockedReason(); // Defined in jog.h

void handleStart() {
  String refused, status;
  motionCall([&]() {
    status = machineStatus;
    if (machineFault) {
      refused = "Fault latched: " + faultMessage + " - clear the fault before starting.";
    } else {
      refused = startBlockedReason();
    }
    if (refused.length() == 0) webStartFlag = true;
  });
  if (refused.length()) {
    Serial.println("[WEB] Start refused: " + refused);
    server.send(409, "text/plain", refused);
    return;
  }
  Serial.println("[WEB] Start requested, machine status: " + status);
  server.sendHeader("Location", "/");
  server.send(303);
}

// Row counter
int rowCounter = 0;

// Button debounce parameters
const unsigned long debounceDelay = 50;    // Debounce time in milliseconds
unsigned long lastDebounceTime = 0;        // Last time the button state changed
int lastButtonState = HIGH;                // Previous reading from the input pin
int buttonState = HIGH;                    // Current stable state of the button

// // Limit switch debounce parameters
// const unsigned long limitSwitchDebounceDelay = 200;  // Debounce time for limit switches
// unsigned long lastZLimitDebounceTime = 0;
// unsigned long lastXLimitDebounceTime = 0;
// int lastZLimitState = HIGH;
// int lastXLimitState = HIGH;
// int zLimitState = HIGH;
// int xLimitState = HIGH;

// Function to check if button is pressed with debounce
bool isStartButtonPressed() {
  // Read the current state of the button
  int reading = digitalRead(start_button);
  static unsigned long lastPressTime = 0;
  // If the button state changed, reset the debounce timer
  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }
  // Check if enough time has passed since the last change
  if ((millis() - lastDebounceTime) > debounceDelay) {
    // If the button state has changed, update buttonState
    if (reading != buttonState) {
      buttonState = reading;
      
      // Return true only on a new LOW (pressed) state
      if (buttonState == LOW) {
        lastPressTime = millis();
        startButtonStatus = "<span style='color:green; background-color:yellow;'>Pressed</span>";
        return true;
      }
    }
  }
  // Show "Pressed" for 1 second after press
  if (millis() - lastPressTime > 1000) {
    startButtonStatus = "<span style='color:#888;'>Not pressed</span>";
  }
  // Save the current reading for the next loop
  lastButtonState = reading;
  return false;
}

// Simple check for Z axis limit switch
bool isZLimitTriggered() {
  return digitalRead(z_axis_home) == LOW;
}

// Simple check for the secondary Z axis upper limit switch
bool isZ2LimitTriggered() {
  return digitalRead(z2_axis_home) == LOW;
}

// Simple check for X axis limit switch
bool isXLimitTriggered() {
  return digitalRead(x_axis_home) == LOW;
}

// void z_axis_homing() {
//   Serial.println("Z homing started");

//   zAxisStepper.setMaxSpeed(zAxisSpeedUp);
//   zAxisStepper.setAcceleration(zAxisAccelerationUp);
//   zAxisStepper.moveTo(-1000000);  // Move up toward limit switch

//   while (!isZLimitTriggered()) {
//     zAxisStepper.run();
//   }

//   zAxisStepper.stop();
//   zAxisStepper.setCurrentPosition(0);
//   Serial.println("Z axis homed");
// }

// void x_axis_homing() {
//   Serial.println("X homing started");

//   xAxisStepper.setMaxSpeed(xAxisSpeedHoming);
//   xAxisStepper.setAcceleration(xAxisAccelerationHoming);
//   xAxisStepper.moveTo(100000);  // Move toward limit switch

//   while (!isXLimitTriggered()) {
//     xAxisStepper.run();
//   }

//   xAxisStepper.stop();
//   xAxisStepper.setCurrentPosition(0);
//   Serial.println("X axis homed");
// }


void sendDebugStatus(int code, const String &message); // Defined in jog.h
void handleDebugPage();
void handleJog();
void handleJogStop();

// Core 0: web pages and the portal's DNS. The delay lets core 0's idle task run,
// or the task watchdog would reset the chip.
void webTask(void *) {
  for (;;) {
    if (portalActive) dnsServer.processNextRequest();
    server.handleClient();
    vTaskDelay(1);
  }
}

void setup() {
  Serial.setTxBufferSize(4096); // Buffer web logging so it does not stall the steppers
  Serial.begin(115200);
  Serial.println("Starting up...");
  pinMode(start_button, INPUT_PULLUP);
  // Limit switches are wired to GND, so LOW = triggered
  pinMode(z_axis_home, INPUT_PULLUP);
  pinMode(z2_axis_home, INPUT_PULLUP);
  pinMode(x_axis_home, INPUT_PULLUP);

  // Set the pin's output level before enabling OUTPUT mode isn't possible via
  // digitalWrite() (it requires the pin already be a GPIO output), so just
  // switch it to OUTPUT and drive it off immediately.
  pinMode(drills, OUTPUT);
  setDrills(false);

  // E-stop: armed before WiFi so it is live for the whole of startup. RISING =
  // the NC circuit opening. loop() also polls the level, so an E-stop that is
  // already pressed at power-on (no edge to catch) still latches a fault.
  pinMode(estop_pin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(estop_pin), estopISR, RISING);

  zAxisStepper.setPinsInverted(z1InvertDir, false, false);
  zAxisStepper2.setPinsInverted(z2InvertDir, false, false);

  loadSettings();
  factreeBegin(); // WiFi and Factree settings, trays not yet sent

  // WiFi setup. Not persistent: the WiFi library would otherwise write its own
  // copy to flash on every begin(), and flash writes stall the steppers.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  if (factreeConfig.ssid.length()) {
    Serial.print("Connecting to WiFi: " + factreeConfig.ssid);
    WiFi.begin(factreeConfig.ssid.c_str(), factreeConfig.wifiPass.c_str());
    unsigned long startAttemptTime = millis();
    const unsigned long wifiTimeout = 8000; // 8 seconds to connect
    while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < wifiTimeout) {
      delay(500);
      Serial.print(".");
    }
    Serial.println();
  } else {
    Serial.println("No WiFi set - enter it on the drill's page over its setup network");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected! IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Failed to connect to WiFi! Starting portal...");
    WiFi.disconnect();
    WiFi.mode(WIFI_AP); // Not AP+STA: station retries would hop channels and drop the phone
    portalActive = WiFi.softAP(portalSsid);
    if (portalActive) {
      // Answer every DNS lookup with our address so phones pop the page up
      dnsServer.start(53, "*", WiFi.softAPIP());
      Serial.print("Portal network: ");
      Serial.println(portalSsid);
    } else {
      Serial.println("Failed to start portal!");
    }
  }
  delay(100);
  // Homing after WiFi connection
  // z_axis_homing(); // Call the homing function to return to home position
  // delay(100);
  // x_axis_homing(); // Call the homing function to return to home position

  // Web server routes
  server.addMiddleware(logWebRequest);
  server.on("/", handleRoot);
  server.on("/update", HTTP_POST, handleUpdate);
  server.on("/ota", HTTP_POST, handleOTA);
  server.on("/debug", handleDebugPage);
  server.on("/debugstatus", []() { sendDebugStatus(200, ""); });
  server.on("/jog", HTTP_POST, handleJog);
  server.on("/jogstop", HTTP_POST, handleJogStop);
  server.on("/start", HTTP_POST, handleStart); // <-- Add this line
  server.on("/clearfault", HTTP_POST, []() {
    String cleared;
    bool estopOpen = false;
    motionCall([&]() {
      estopOpen = isEstopActive();
      if (estopOpen) return; // The fault stays latched
      if (machineFault) {
        cleared = faultMessage;
        machineFault = false;
        faultMessage = "";
      }
    });
    if (estopOpen) {
      server.send(409, "text/plain",
                  "E-stop is still pressed (or its wiring is open) - release it before clearing the fault.");
      return;
    }
    if (cleared.length()) Serial.println("Fault cleared by operator: " + cleared);
    server.sendHeader("Location", "/");
    server.send(303);
  });
  server.on("/status", []() {
    String status;
    motionCall([&]() { status = startButtonStatus; });
    server.send(200, "text/plain", status);
  });
  server.on("/run", handleRun);           // Factree run and sync state, JSON
  server.on("/settings", HTTP_POST, handleSettings);
  server.on("/machinestatus", []() {
    String status;
    motionCall([&]() { status = machineStatus; });
    server.send(200, "text/plain", status);
  });
  server.onNotFound([]() {
    if (portalActive) {
      // Send phone connectivity checks to the drill page
      server.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/");
      server.send(302);
      return;
    }
    server.send(404, "text/plain", "Not found");
  });
  // By default handleClient() sleeps 1 ms on every call with no client waiting.
  // The web task already yields with vTaskDelay(1), so that sleep only slows
  // the page (it no longer touches the steppers, which run on the other core).
  server.enableDelay(false);
  server.begin();
  if (portalActive) {
    Serial.println("Web server started: http://" + WiFi.softAPIP().toString());
  } else if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Web server started: http://" + WiFi.localIP().toString());
  } else {
    Serial.println("Web server started, but no network - page not reachable");
  }
  motionCallBegin();
  // Stack sized for the OTA download, which runs in this task
  if (xTaskCreatePinnedToCore(webTask, "web", 16384, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Failed to start web task - page not reachable");
  }
  factreeStartTask(); // Core 0, so motion never waits on the network
}

int drillRowCounter = 0;
unsigned long drillDelayStart = 0;
const int drillDelayTime = 200; // ms
bool zHomingActive = false;
bool z2HomingActive = false;
bool xHomingActive = false;

// Where each Z motor started its homing move, and how far it may travel from
// there before we call the limit switch dead.
long zHomeStartPos = 0;
long z2HomeStartPos = 0;
long zHomeAllowance = 0;
long z2HomeAllowance = 0;

// Set once a motor has homed against its switch, which is what makes position 0
// mean "home" and the step budget below meaningful.
bool zHomeReferenceValid = false;
bool z2HomeReferenceValid = false;

long zHomingAllowanceFor(long startPos, bool referenceValid) {
  if (!referenceValid) return zHomingBootAllowance;
  long expected = labs(startPos);
  long allowance = expected + (expected * zHomingOvertravelPercent) / 100;
  return allowance < zHomingMinAllowance ? zHomingMinAllowance : allowance;
}

void startZHoming() {
  zSetSpeedAccel(min(zUpSpeed, zAxisSpeedUp), zAxisAccelerationUp);
  zHomeStartPos = zAxisStepper.currentPosition();
  z2HomeStartPos = zAxisStepper2.currentPosition();
  zHomeAllowance = zHomingAllowanceFor(zHomeStartPos, zHomeReferenceValid);
  z2HomeAllowance = zHomingAllowanceFor(z2HomeStartPos, z2HomeReferenceValid);
  zMoveTo(-1000000); // Move up toward the upper limit switches
  zHomingActive = true;
  z2HomingActive = true;
}

// This is where the two Z motors are deliberately allowed to move apart: each
// one runs until its OWN upper switch triggers, so whichever side reaches the
// top first stops and waits for the other to catch up. That squares the axis.
// Both are re-zeroed at their switch, so they are back in sync afterwards.
void runZHoming() {
  // The switch is checked before stepping, so a motor that starts homing with
  // its switch already closed stops immediately instead of driving into it.
  if (zHomingActive) {
    if (isZLimitTriggered()) {
      zAxisStepper.setCurrentPosition(0);
      zHomingActive = false;
      zHomeReferenceValid = true;
      Serial.println("Z1 hit upper limit");
    } else if (labs(zAxisStepper.currentPosition() - zHomeStartPos) > zHomeAllowance) {
      zHomingActive = false;
      raiseFault("Z1 homing overtravel - upper limit switch (GPIO" +
                 String(z_axis_home) + ") never closed after " +
                 String(zHomeAllowance) + " steps");
    } else {
      zAxisStepper.run();
    }
  }
  if (z2HomingActive) {
    if (isZ2LimitTriggered()) {
      zAxisStepper2.setCurrentPosition(0);
      z2HomingActive = false;
      z2HomeReferenceValid = true;
      Serial.println("Z2 hit upper limit");
    } else if (labs(zAxisStepper2.currentPosition() - z2HomeStartPos) > z2HomeAllowance) {
      z2HomingActive = false;
      raiseFault("Z2 homing overtravel - upper limit switch (GPIO" +
                 String(z2_axis_home) + ") never closed after " +
                 String(z2HomeAllowance) + " steps");
    } else {
      zAxisStepper2.run();
    }
  }
}

bool zHomingComplete() {
  return !zHomingActive && !z2HomingActive;
}
// Fast to just short of home, then slowly onto the switch.
const long xHomingSlowZone = 1500;
bool xHomingFast = false;

void startXHomingSlow() {
  xHomingFast = false;
  xAxisStepper.setMaxSpeed(min(xSpeed, xAxisSpeedHoming));
  xAxisStepper.moveTo(100000); // Move left toward limit switch
}

void startXHoming() {
  xAxisStepper.setAcceleration(xAxisAccelerationHoming);
  if (xAxisStepper.currentPosition() < -xHomingSlowZone) {
    xHomingFast = true;
    xAxisStepper.setMaxSpeed(xSpeed);
    xAxisStepper.moveTo(-xHomingSlowZone);
  } else {
    startXHomingSlow();
  }
  xHomingActive = true;
}

void runXHoming() {
  if (xHomingActive) {
    if (isXLimitTriggered()) {
      xAxisStepper.setCurrentPosition(0); // Also stops it
      xHomingFast = false;
      xHomingActive = false;
      return;
    }
    xAxisStepper.run();
    if (xHomingFast && xAxisStepper.distanceToGo() == 0) startXHomingSlow();
  }
}

bool xRowMoveStarted = false;

void startXRowMove() {
  xAxisStepper.setMaxSpeed(xSpeed);
  xAxisStepper.setAcceleration(xAxisAccelerationDrilling);
  xAxisStepper.moveTo((drillRowCounter + 1) * xAxisMoveDistance);
  xRowMoveStarted = true;
}

// Row 1 always waits for Z to finish: until Z has homed in this cycle its
// position can't be trusted to say how high the bits are.
bool zClearForX() {
  return drillRowCounter > 0 &&
         zAxisStepper.currentPosition() <= zClearForXSteps &&
         zAxisStepper2.currentPosition() <= zClearForXSteps;
}

#include <jog.h>

void loop() {
  // E-stop first, before anything can step: the ISR has already cut the drills;
  // latch a fault here so runJog() and the block below halt all motion and
  // abort the cycle. The fault stays latched after the button is released
  // until the operator clears it.
  if (estopTripped || isEstopActive()) {
    estopTripped = false;
    setDrills(false);
    if (!machineFault) {
      raiseFault("E-stop pressed (GPIO" + String(estop_pin) + ")");
    }
  }

  runMotionCalls(); // Requests from the web task
  updateSwitchMonitors();
  runJog(); // Stops any jog while a fault is latched

  // Start drilling if button pressed or web start
  bool startRequested = isStartButtonPressed() || webStartFlag;
  // Always consume the web request, so a Start pressed mid-cycle is dropped
  // rather than queued to launch a second cycle when this one finishes.
  webStartFlag = false;
  if (startRequested && machineFault) {
    webStartFlag = false; // Refuse until the fault is acknowledged
  } else if (startRequested && drillState == DRILL_IDLE) {
    webStartFlag = false;
    String blocked = startBlockedReason();
    if (blocked.length()) {
      Serial.println("Start refused: " + blocked);
    } else {
      drillRowCounter = 0;
      drillState = DRILL_START;
    }
  }

  // A fault raised mid-cycle drops everything: drills off, motion halted.
  if (machineFault && drillState != DRILL_IDLE) {
    setDrills(false);
    haltAllMotion();
    zHomingActive = false;
    z2HomingActive = false;
    xHomingActive = false;
    drillRowCounter = 0;
    drillState = DRILL_IDLE;
  }

  switch (drillState) {
    case DRILL_IDLE:
      machineStatus = machineFault ? ("FAULT: " + faultMessage) : "Idle";
      break;

    case DRILL_START:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Drills On";
      Serial.println("Start");
      setDrills(true);
      Serial.println("Drills On");
      zSetSpeedAccel(zDownSpeed, zAxisAccelerationDown);
      zMoveTo(zAxisMoveDownDistance);
      drillState = DRILL_Z_DOWN;
      break;

    case DRILL_Z_DOWN:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Moving Down";
      zRun();
      if (!zIsMoving()) {
        zSetSpeedAccel(zUpSpeed, zAxisAccelerationUp);
        zMoveTo(max(0L, (long)zAxisMoveDownDistance - zRetractDistance));
        drillState = DRILL_Z_RETRACT;
      }
      break;

    case DRILL_Z_RETRACT:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Moving Up";
      // Position 0 is only a guess until Z has been homed, so the switches
      // decide. Homing comes next and brings the other side up to its switch.
      if (zIsMoving() && (isZLimitTriggered() || isZ2LimitTriggered())) {
        haltAllMotion();
        Serial.println("Z limit switch reached while retracting");
      }
      zRun();
      if (!zIsMoving()) {
        setDrills(false);
        machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Drills Off";
        Serial.println("Drills Off");
        drillDelayStart = millis();
        drillState = DRILL_Z_HOME_START;
      }
      break;

    case DRILL_Z_HOME_START:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Homing Z";
      if (millis() - drillDelayStart < drillDelayTime) break; // wait
      xRowMoveStarted = false;
      startZHoming();
      drillState = DRILL_Z_HOME_RUN;
      break;

    case DRILL_Z_HOME_RUN:
      machineStatus = "Row " + String(drillRowCounter + 1) +
                      (xRowMoveStarted ? "/12 - Homing Z + Moving X" : "/12 - Homing Z");
      runZHoming();
      if (machineFault) break; // Everything is halted at the top of loop()
      if (!xRowMoveStarted && (zHomingComplete() || zClearForX())) startXRowMove();
      if (xRowMoveStarted) xAxisStepper.run();
      if (zHomingComplete()) drillState = DRILL_X_MOVE_RUN; // Finish the X move
      break;

    case DRILL_X_MOVE_RUN:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Moving X";
      xAxisStepper.run();
      if (xAxisStepper.distanceToGo() == 0) {
        drillRowCounter++;
        if (drillRowCounter < 12) {
          drillState = DRILL_START;
        } else {
          drillState = DRILL_FINISH_START;
        }
      }
      break;

    case DRILL_FINISH_START:
      machineStatus = "Returning Home";
      Serial.println("All rows drilled, returning to home position.");
      startZHoming();
      drillState = DRILL_FINISH_X_MOVE;
      break;

    case DRILL_FINISH_X_MOVE:
      machineStatus = "Homing Z";
      runZHoming();
      if (zHomingComplete()) {
        xAxisStepper.setMaxSpeed(xSpeed);
        xAxisStepper.setAcceleration(xAxisAccelerationHoming);
        xAxisStepper.moveTo(xAxisStepper.currentPosition() - 4000);
        drillState = DRILL_FINISH_X_HOME;
      }
      break;

    case DRILL_FINISH_X_HOME:
      machineStatus = "Homing X";
      xAxisStepper.run();
      if (xAxisStepper.distanceToGo() == 0) {
        startXHoming();
        drillState = DRILL_DONE;
      }
      break;

    case DRILL_DONE:
      machineStatus = "Homing X";
      runXHoming();
      if (!xHomingActive) {
        drillState = DRILL_IDLE;
        drillRowCounter = 0;
        factreeCycleCompleted(); // One tray drilled (a fault never gets here)
      }
      break;
  }

  // Report trays and save the unsent ones to flash, only when nothing moves
  factreeLoop(drillState == DRILL_IDLE && !jogActive && !webStartFlag && !otaActive &&
              !settingsBusy);
}