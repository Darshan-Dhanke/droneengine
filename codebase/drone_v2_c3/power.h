// Battery voltage (GPIO1) and "docked / 5 V present" sense (GPIO0).
#pragma once
#include <Arduino.h>

void powerBegin();
void powerUpdate();      // call often; filters the readings
float powerVbat();       // volts at the battery (filtered)
bool powerDocked();      // true while 5 V is on the TP4056 input (charging cable / pad)
