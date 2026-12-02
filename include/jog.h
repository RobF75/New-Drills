#ifndef JOG_H
#define JOG_H

// Debug page: switch monitor and jogging. Included by main.cpp just before
// loop(), because it uses the steppers, switches and state defined there.
//
// Jogging is hold-to-move. The page refreshes the jog while a button is held;
// if refreshes stop arriving the motor stops by itself.
const unsigned long jogDeadmanMs = 500; // Stop if not refreshed for this long
const long jogMaxRequestAgeMs = 500;    // Ignore requests delayed in the network
const long jogSingleZMaxSteps = 200;    // One Z motor alone twists the gantry
const int jogMaxSpeed = 1000;

bool jogActive = false;
String jogAxis = "";
int jogDir = 0;
long jogStartPos = 0;
unsigned long jogLastRefresh = 0;
String jogId = "";        // Identifies one press of a jog button
String jogStoppedId = ""; // That press has ended: a late refresh can't restart it
String jogMessage = "";

// After jogging, positions no longer match what a cycle expects. A cycle may
// only start once the axis is back on its home switch(es).
bool zJogged = false;
bool xJogged = false;

struct SwitchMonitor {
  int pin;
  bool on;
  bool lastReading;
  unsigned long changedAt;
  unsigned long count;
};
SwitchMonitor monZ1 = {z_axis_home, false, false, 0, 0};
SwitchMonitor monZ2 = {z2_axis_home, false, false, 0, 0};
SwitchMonitor monX = {x_axis_home, false, false, 0, 0};
SwitchMonitor monStart = {start_button, false, false, 0, 0};

// Debounced, and counted so a press too short to see on the page still shows.
void updateSwitchMonitor(SwitchMonitor &m) {
  bool reading = digitalRead(m.pin) == LOW;
  if (reading != m.lastReading) {
    m.lastReading = reading;
    m.changedAt = millis();
  }
  if (reading != m.on && millis() - m.changedAt >= 10) {
    m.on = reading;
    if (m.on) m.count++;
    Serial.println("[SWITCH] GPIO" + String(m.pin) + (m.on ? " pressed" : " released"));
  }
}

void updateSwitchMonitors() {
  updateSwitchMonitor(monZ1);
  updateSwitchMonitor(monZ2);
  updateSwitchMonitor(monX);
  updateSwitchMonitor(monStart);
}

void stopJog(const String &reason) {
  if (!jogActive) return;
  jogActive = false;
  jogStoppedId = jogId;
  jogMessage = reason;
  haltAllMotion();
  Serial.println("[JOG] " + jogAxis + " stopped" + (reason.length() ? ": " + reason : String("")));
}

// Only the directions that have a limit switch can be protected: Z up, X home.
bool jogLimitHit(const String &axis, int dir) {
  if (axis == "x") return dir > 0 && isXLimitTriggered();
  if (dir > 0) return false;
  return (axis != "z2" && isZLimitTriggered()) || (axis != "z1" && isZ2LimitTriggered());
}

long jogPosition() {
  if (jogAxis == "x") return xAxisStepper.currentPosition();
  if (jogAxis == "z2") return zAxisStepper2.currentPosition();
  return zAxisStepper.currentPosition();
}

void runJog() {
  if (!jogActive) return;
  if (machineFault) { // E-stop or any other latched fault
    stopJog("Fault: " + faultMessage);
  } else if (drillState != DRILL_IDLE) {
    stopJog("Cycle running");
  } else if (millis() - jogLastRefresh > jogDeadmanMs) {
    stopJog("Lost contact with the page - press again");
  } else if (jogLimitHit(jogAxis, jogDir)) {
    stopJog("Limit switch reached");
  } else if ((jogAxis == "z1" || jogAxis == "z2") &&
             labs(jogPosition() - jogStartPos) >= jogSingleZMaxSteps) {
    stopJog("200 step limit for a single Z motor - press again");
  } else if (jogAxis == "x") {
    xAxisStepper.runSpeed();
  } else {
    if (jogAxis != "z2") zAxisStepper.runSpeed();
    if (jogAxis != "z1") zAxisStepper2.runSpeed();
  }
}

bool jogIsActive() { return jogActive; }

// Empty if a cycle may start. Re-zeroes a jogged axis sitting on its switch.
String startBlockedReason() {
  if (otaActive) return "Firmware update in progress.";
  if (settingsBusy) return "Saving settings - try again in a moment.";
  if (jogActive) return "Jogging - release the jog button first.";
  if (drillState != DRILL_IDLE) return "";
  if (zJogged) {
    if (!isZLimitTriggered() || !isZ2LimitTriggered()) {
      return "Z was jogged - jog Z1 and Z2 up onto their limit switches before starting.";
    }
    zAxisStepper.setCurrentPosition(0);
    zAxisStepper2.setCurrentPosition(0);
    zHomeReferenceValid = true;
    z2HomeReferenceValid = true;
    zJogged = false;
  }
  if (xJogged) {
    if (!isXLimitTriggered()) {
      return "X was jogged - jog X onto its home switch before starting.";
    }
    xAxisStepper.setCurrentPosition(0);
    xJogged = false;
  }
  return "";
}

String switchJson(const char *name, const SwitchMonitor &m) {
  return String("\"") + name + "\":{\"on\":" + (m.on ? "true" : "false") +
         ",\"count\":" + String(m.count) + "},";
}

void sendDebugStatus(int code, const String &message) {
  // Copy in the motion loop, then format here where it can't delay a step
  SwitchMonitor z1, z2, x, start;
  long z1pos, z2pos, xpos;
  String state;
  motionCall([&]() {
    z1 = monZ1;
    z2 = monZ2;
    x = monX;
    start = monStart;
    z1pos = zAxisStepper.currentPosition();
    z2pos = zAxisStepper2.currentPosition();
    xpos = xAxisStepper.currentPosition();
    state = jogActive ? "Jogging " + jogAxis : machineStatus;
  });
  String json = "{\"t\":" + String(millis()) + ",";
  json += switchJson("z1", z1) + switchJson("z2", z2) +
          switchJson("x", x) + switchJson("start", start);
  json += "\"z1pos\":" + String(z1pos) + ",\"z2pos\":" + String(z2pos) +
          ",\"xpos\":" + String(xpos);
  json += ",\"state\":\"" + state + "\",\"msg\":\"" + message + "\"}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", json);
}

void handleDebugPage() {
  String html(DRILL_DEBUG_HTML);
  html.replace("%STYLE%", String(DRILL_CONTROL_STYLE));
  server.send(200, "text/html", html);
}

// Runs in the motion loop. Returns the HTTP code and sets the message.
int requestJog(const String &axis, int dir, int speed, const String &id,
               uint32_t at, String &message) {
  int32_t age = (int32_t)((uint32_t)millis() - at);
  if (age > jogMaxRequestAgeMs || age < -jogMaxRequestAgeMs) {
    message = "Slow connection, jog ignored - press again";
    return 409;
  }
  if (id == jogStoppedId) {
    message = jogMessage;
    return 409;
  }
  if (machineFault) {
    message = "Fault latched: " + faultMessage + " - clear the fault before jogging";
    return 409;
  }
  if (otaActive) {
    message = "Firmware update in progress - jogging disabled";
    return 409;
  }
  if (settingsBusy) {
    message = "Saving settings - try again in a moment";
    return 409;
  }
  if (drillState != DRILL_IDLE || webStartFlag) {
    message = "Cycle running - jogging disabled";
    return 409;
  }
  if (jogActive) {
    if (id != jogId || axis != jogAxis || dir != jogDir) {
      message = "Already jogging";
      return 409;
    }
    jogLastRefresh = millis();
    return 200;
  }
  if (jogLimitHit(axis, dir)) {
    message = "Limit switch is pressed - cannot move that way";
    return 409;
  }
  jogAxis = axis;
  jogDir = dir;
  jogId = id;
  jogMessage = "";
  jogStartPos = jogPosition();
  if (axis == "x") {
    xJogged = true;
    xAxisStepper.setMaxSpeed(speed);
    xAxisStepper.setSpeed(speed * dir);
  } else {
    zJogged = true;
    if (axis != "z2") {
      zAxisStepper.setMaxSpeed(speed);
      zAxisStepper.setSpeed(speed * dir);
    }
    if (axis != "z1") {
      zAxisStepper2.setMaxSpeed(speed);
      zAxisStepper2.setSpeed(speed * dir);
    }
  }
  jogLastRefresh = millis();
  jogActive = true;
  Serial.println("[JOG] " + axis + " dir " + String(dir) + " speed " + String(speed));
  return 200;
}

void handleJog() {
  String axis = server.arg("axis");
  String id = server.arg("id");
  int dir = server.arg("dir").toInt();
  int speed = constrain((int)server.arg("speed").toInt(), 50, jogMaxSpeed);
  uint32_t at = strtoul(server.arg("at").c_str(), nullptr, 10);
  if ((axis != "z" && axis != "z1" && axis != "z2" && axis != "x") ||
      (dir != 1 && dir != -1) || id.length() == 0 || id.length() > 32) {
    sendDebugStatus(400, "Bad jog request");
    return;
  }
  int code = 409;
  String message;
  motionCall([&]() { code = requestJog(axis, dir, speed, id, at, message); });
  sendDebugStatus(code, message);
}

void handleJogStop() {
  String id = server.arg("id").substring(0, 32);
  // Any stop request stops motion, whichever page it came from
  motionCall([&]() {
    stopJog("");
    jogStoppedId = id;
  });
  sendDebugStatus(200, "");
}

#endif // JOG_H
