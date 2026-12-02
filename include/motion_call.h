#ifndef MOTION_CALL_H
#define MOTION_CALL_H

#include <Arduino.h>
#include <functional>

// The web server runs in its own task on core 0. Motion runs in loop() on core 1
// and is the only code that may touch the steppers or the machine state.
//
// Web handlers use motionCall() to run a short piece of code inside loop(),
// between steps, and wait for it. loop() never waits for the web side, so a slow
// phone cannot stall the motors. Keep the code passed in short: no server.send(),
// no delays.
QueueHandle_t motionQueue = nullptr;    // Pending std::function pointers
SemaphoreHandle_t motionDone = nullptr; // Given when the pending one has run

void motionCallBegin() {
  motionQueue = xQueueCreate(1, sizeof(std::function<void()> *));
  motionDone = xSemaphoreCreateBinary();
}

// Call from the web task only.
void motionCall(std::function<void()> fn) {
  std::function<void()> *p = &fn;
  xQueueSend(motionQueue, &p, portMAX_DELAY);
  xSemaphoreTake(motionDone, portMAX_DELAY); // fn must outlive the call: no timeout
}

// Call from loop() only.
void runMotionCalls() {
  std::function<void()> *p;
  if (xQueueReceive(motionQueue, &p, 0) == pdTRUE) {
    (*p)();
    xSemaphoreGive(motionDone);
  }
}

#endif // MOTION_CALL_H
