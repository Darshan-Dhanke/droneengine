// Four brushed coreless motors on AO3400A low-side MOSFETs (one PWM pin each, no reverse).
#pragma once
#include <Arduino.h>

void motorsBegin();
void motorsSet(int i, float pct);   // request duty 0..100 % for motor i (0 = M1 .. 3 = M4)
void motorsAllOff();                // immediate, bypasses the rise limit
void motorsUpdate(float dt);        // applies requests, with the rise-rate limit
float motorsDuty(int i);            // duty actually applied, %
