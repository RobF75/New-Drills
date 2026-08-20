#include <Arduino.h>
#include <AccelStepper.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Update.h>
#include <webpage.h>
#include <version.h>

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
#define z2_axis_home 14
#define x_axis_step 25
#define x_axis_dir 26
#define x_axis_home 15
#define start_button 4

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
  DRILL_X_MOVE_START,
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

AccelStepper zAxisStepper(AccelStepper::DRIVER, z_axis_step, z_axis_dir);
AccelStepper zAxisStepper2(AccelStepper::DRIVER, z2_axis_step, z2_axis_dir);
AccelStepper xAxisStepper(AccelStepper::DRIVER, x_axis_step, x_axis_dir);

// Set to true if the second Z motor is mounted mirrored and so turns the wrong
// way. Flip this instead of swapping the motor coil wires. Applied in setup().
const bool z2InvertDir = false;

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

// Z axis parameters
int zAxisMoveDownDistance = 5000; // How far the Z axis moves down while drilling 
const int zAxisSpeedDown = 2000; // Speed of Z axis while drilling
const int zAxisSpeedUp = 2000; // Speed of Z axis while moving up
const int zAxisAccelerationDown = 5000; // Acceleration of Z axis while drilling
const int zAxisAccelerationUp = 5000; // Acceleration of Z axis while moving up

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
const int xAxisSpeedDrilling = 2000; // Speed of X axis while drilling
const int xAxisSpeedHoming = 4000; // Speed of X axis while moving
const int xAxisAccelerationDrilling = 2000; // Acceleration of X axis while drilling
const int xAxisAccelerationHoming = 2000; // Acceleration of X axis while moving
int xAxisMoveDistance = -2820; // How far the X axis moves while drilling

// WiFi credentials (try two networks)
const char* ssid1 = "2400Wireless";
const char* password1 = "lindafleming";
const char* ssid2 = "FactreeOfficeV3";
const char* password2 = "Graham3139";

WebServer server(80);

// Web start flag
volatile bool webStartFlag = false;



// HTML page from include/webpage.h and style.h
String getHTML() {
  String html(DRILL_CONTROL_HTML);
  html.replace("%ZAXIS%", String(zAxisMoveDownDistance));
  html.replace("%XAXIS%", String(xAxisMoveDistance));
  html.replace("%STYLE%", String(DRILL_CONTROL_STYLE));
  html.replace("%VERSION%", String(CURRENT_FIRMWARE_VERSION));
  html.replace("%STARTBTN%", startButtonStatus);
  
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
  
  return html;
}
// OTA update handler
void handleOTA() {
  // The OTA download blocks loop() for the whole transfer and then reboots, so
  // running it mid-cycle would freeze both Z motors mid-move and lose the Z
  // origin, and the drill relay would be left in whatever state the reset
  // leaves GPIO21 in. Only allow it from a standstill.
  if (drillState != DRILL_IDLE) {
    Serial.println("OTA refused: drilling cycle in progress");
    server.send(409, "text/plain",
                "Cycle in progress - wait for the machine to return to Idle before updating.");
    return;
  }
  String versionUrl = "https://raw.githubusercontent.com/RobF75/New-Drills/main/version.json";
  HTTPClient http;
  Serial.println("Checking for firmware update...");
  http.begin(versionUrl);
  int httpCode = http.GET();
  Serial.print("HTTP code for version.json: ");
  Serial.println(httpCode);
  if (httpCode == 200) {
    String payload = http.getString();
    Serial.println("version.json: " + payload);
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
    WiFiClient client;
    http.begin(firmwareUrl);
    int fwCode = http.GET();
    if (fwCode == 200) {
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });
      int contentLength = http.getSize();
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

void handleRoot() {
  server.send(200, "text/html", getHTML());
}

void handleUpdate() {
  if (server.hasArg("z")) {
    zAxisMoveDownDistance = server.arg("z").toInt();
  }
  if (server.hasArg("x")) {
    xAxisMoveDistance = server.arg("x").toInt();
  }
  server.sendHeader("Location", "/");
  server.send(303);
}

void handleStart() {
  if (machineFault) {
    server.send(409, "text/plain",
                "Fault latched: " + faultMessage + " - clear the fault before starting.");
    return;
  }
  webStartFlag = true;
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


void setup() {
  Serial.begin(115200);
  Serial.println("Starting up...");
  pinMode(start_button, INPUT_PULLUP);
  // Limit switches are wired to GND, so LOW = triggered
  pinMode(z_axis_home, INPUT_PULLUP);
  pinMode(z2_axis_home, INPUT_PULLUP);
  pinMode(x_axis_home, INPUT_PULLUP);

  // Drills off before the pin becomes an output, so a floating pin can't kick
  // the relay on during boot.
  setDrills(false);
  pinMode(drills, OUTPUT);
  setDrills(false);

  if (z2InvertDir) {
    zAxisStepper2.setPinsInverted(true, false, false);
  }

  // WiFi setup (try two networks)
  WiFi.mode(WIFI_STA);
  Serial.print("Connecting to WiFi (Network 1): ");
  WiFi.begin(ssid1, password1);
  unsigned long startAttemptTime = millis();
  const unsigned long wifiTimeout = 8000; // 8 seconds for first network
  while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < wifiTimeout) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.print("Connected to Network 1! IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println();
    Serial.print("Network 1 failed, trying Network 2: ");
    WiFi.begin(ssid2, password2);
    startAttemptTime = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < wifiTimeout) {
      delay(500);
      Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.println();
      Serial.print("Connected to Network 2! IP address: ");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println();
      Serial.println("Failed to connect to both WiFi networks!");
    }
  }
  delay(100);
  // Homing after WiFi connection
  // z_axis_homing(); // Call the homing function to return to home position
  // delay(100);
  // x_axis_homing(); // Call the homing function to return to home position

  // Web server routes
  server.on("/", handleRoot);
  server.on("/update", HTTP_POST, handleUpdate);
  server.on("/ota", HTTP_POST, handleOTA);
  server.on("/start", HTTP_POST, handleStart); // <-- Add this line
  server.on("/clearfault", HTTP_POST, []() {
    if (machineFault) {
      Serial.println("Fault cleared by operator: " + faultMessage);
      machineFault = false;
      faultMessage = "";
    }
    server.sendHeader("Location", "/");
    server.send(303);
  });
  server.on("/status", []() {
    server.send(200, "text/plain", startButtonStatus);
  });
  server.on("/machinestatus", []() {
    server.send(200, "text/plain", machineStatus);
  });
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });
  server.begin();
  Serial.println("Web server started");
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
  zSetSpeedAccel(zAxisSpeedUp, zAxisAccelerationUp);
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
void startXHoming() {
  xAxisStepper.setMaxSpeed(xAxisSpeedHoming);
  xAxisStepper.setAcceleration(xAxisAccelerationHoming);
  xAxisStepper.moveTo(100000); // Move left toward limit switch
  xHomingActive = true;
}
void runXHoming() {
  if (xHomingActive) {
    xAxisStepper.run();
    if (isXLimitTriggered()) {
      xAxisStepper.stop();
      xAxisStepper.setCurrentPosition(0);
      xHomingActive = false;
    }
  }
}

void loop() {
  server.handleClient();

  // Start drilling if button pressed or web start
  bool startRequested = isStartButtonPressed() || webStartFlag;
  if (startRequested && machineFault) {
    webStartFlag = false; // Refuse until the fault is acknowledged
  } else if (startRequested && drillState == DRILL_IDLE) {
    webStartFlag = false;
    drillRowCounter = 0;
    drillState = DRILL_START;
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
      zSetSpeedAccel(zAxisSpeedDown, zAxisAccelerationDown);
      zMoveTo(zAxisMoveDownDistance);
      drillState = DRILL_Z_DOWN;
      break;

    case DRILL_Z_DOWN:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Moving Down";
      zRun();
      if (!zIsMoving()) {
        zMoveBy(-4000); // retract
        drillState = DRILL_Z_RETRACT;
      }
      break;

    case DRILL_Z_RETRACT:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Moving Up";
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
      startZHoming();
      drillState = DRILL_Z_HOME_RUN;
      break;

    case DRILL_Z_HOME_RUN:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Homing Z";
      runZHoming();
      if (zHomingComplete()) {
        drillState = DRILL_X_MOVE_START;
      }
      break;

    case DRILL_X_MOVE_START:
      machineStatus = "Row " + String(drillRowCounter + 1) + "/12 - Moving X";
      xAxisStepper.setMaxSpeed(xAxisSpeedDrilling);
      xAxisStepper.setAcceleration(xAxisAccelerationDrilling);
      xAxisStepper.moveTo((drillRowCounter + 1) * xAxisMoveDistance);
      drillState = DRILL_X_MOVE_RUN;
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
        xAxisStepper.setMaxSpeed(xAxisSpeedHoming);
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
      }
      break;
  }
}