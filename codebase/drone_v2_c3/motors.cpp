#include "motors.h"
#include "config.h"

static const int pins[4] = {PIN_M1, PIN_M2, PIN_M3, PIN_M4};
static const int MAX_COUNT = (1 << PWM_BITS) - 1;
static float requested[4] = {0, 0, 0, 0};
static float applied[4] = {0, 0, 0, 0};

static void writeDuty(int i, float pct) {
  applied[i] = pct;
  ledcWrite(pins[i], (uint32_t)(pct * MAX_COUNT / 100.0f + 0.5f));
}

void motorsBegin() {
  for (int i = 0; i < 4; i++) {
    ledcAttach(pins[i], PWM_FREQ_HZ, PWM_BITS);
    writeDuty(i, 0);
  }
}

void motorsSet(int i, float pct) {
  requested[i] = constrain(pct, 0.0f, MAX_DUTY_PCT);
}

void motorsAllOff() {
  for (int i = 0; i < 4; i++) { requested[i] = 0; writeDuty(i, 0); }
}

void motorsUpdate(float dt) {
  float maxRise = RISE_PCT_PER_S * dt;
  for (int i = 0; i < 4; i++) {
    float target = requested[i];
    float next = (target > applied[i] + maxRise) ? applied[i] + maxRise : target;  // falls are instant
    writeDuty(i, next);
  }
}

float motorsDuty(int i) { return applied[i]; }
