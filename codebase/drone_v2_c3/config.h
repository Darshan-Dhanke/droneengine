// drone_v2_c3 — configuration (pins, limits, gains).
// Hardware: ESP32-C3 SuperMini, 4x AO3400A low-side MOSFETs, MPU-6050, 1S 1000 mAh LiPo.
// Design notes: knowledge/hardware/v2-design.md, power math: knowledge/hardware/power-math.md
#pragma once

// ---------------- Pins (verify against the board silkscreen on arrival) ----------------
// Motor positions match the v1 motor-names photo (front = M3/M4 side).
#define PIN_M1 3   // back-right,  CW prop
#define PIN_M2 4   // back-left,   CCW prop
#define PIN_M3 5   // front-left,  CW prop
#define PIN_M4 6   // front-right, CCW prop

#define PIN_SDA 8  // MPU-6050 (module pull-ups keep GPIO8 high at boot; the on-board LED may flicker)
#define PIN_SCL 9  // GPIO9 = BOOT strap, must stay high at boot (pull-ups do this)

#define PIN_VBAT 1     // battery through 100k/100k divider (ADC1)
#define PIN_VUSB 0     // TP4056 IN (5 V) through 100k/100k divider: "docked / charging"

// ---------------- Wi-Fi / UDP (same as v1, so the app needs no change) ----------------
#define WIFI_SSID "ESP32-Drone"
#define WIFI_PASS "qwertyuiop"
#define UDP_PORT  4210
#define TELEMETRY_HZ 10

// ---------------- Motor PWM ----------------
#define PWM_FREQ_HZ   20000    // above hearing
#define PWM_BITS      10       // duty 0..1023 (C3 LEDC allows 11 bits at 20 kHz)
#define MAX_DUTY_PCT  100.0f   // hard cap on any motor; lower it for bench tests
#define RISE_PCT_PER_S 1000.0f // duty may rise at most this fast (0->100 % in 100 ms) to soften battery current steps

// ---------------- Safety ----------------
#define LINK_TIMEOUT_MS     500    // no packet for this long -> motors off, disarm
#define ARM_GESTURE_MS      1000   // hold the arm/disarm stick gesture this long
#define THROTTLE_ACTIVE_PCT 5.0f   // below this throttle the motors stay off and the PID is reset

// Battery (volts at the battery, after undoing the 1:2 divider)
#define VBAT_DIVIDER        2.0f
#define VBAT_MIN_TO_ARM     3.60f  // at rest, before arming
#define VBAT_LAND_LOADED    3.50f  // under load; below this for VBAT_LAND_HOLD_MS -> auto-land
#define VBAT_LAND_HOLD_MS   1000
#define LAND_RAMP_MS        2500   // auto-land: throttle ramps to zero over this time
#define VUSB_PRESENT_MV     1500   // ADC mV on the 5V-sense pin (5 V / 2 = 2.5 V when docked)

// ---------------- Control loop ----------------
#define LOOP_HZ          250
#define MAX_ANGLE_DEG    20.0f     // full right-stick deflection = this tilt
#define MAX_YAW_RATE_DPS 120.0f    // full left-stick X = this yaw rate
#define COMP_ALPHA       0.98f     // complementary filter: gyro weight

// Gains — conservative starting values, tuned at build step B7 (drone held in hand).
// Outputs are in duty percent added to / subtracted from each motor.
#define ANGLE_KP   4.0f    // deg error -> deg/s rate setpoint
#define RATE_KP    0.10f   // deg/s error -> % duty
#define RATE_KI    0.05f
#define RATE_KD    0.002f
#define YAW_KP     0.15f
#define YAW_KI     0.05f
#define I_LIMIT_PCT 10.0f  // integral clamp
#define PID_OUT_LIMIT_PCT 30.0f

// Signs — flip at B6/B7 if a test shows the wrong direction.
// IMU: mounted flat, component side up, "Y" arrow pointing to the front (M3/M4).
#define IMU_ROLL_SIGN   1.0f   // + roll  = right side down
#define IMU_PITCH_SIGN  1.0f   // + pitch = nose up
#define IMU_YAW_SIGN    1.0f   // + yaw rate = nose turning right (clockwise seen from above)
#define YAW_MIX_SIGN    1.0f   // + yaw output speeds up the CCW props (M2, M4)
