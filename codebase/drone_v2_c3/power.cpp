#include "power.h"
#include "config.h"

static float vbat = 0;
static bool docked = false;
static bool primed = false;

void powerBegin() {
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);  // up to ~2.5 V on the pin (battery 4.2 V / 2 = 2.1 V)
  analogSetPinAttenuation(PIN_VUSB, ADC_11db);
  powerUpdate();
}

void powerUpdate() {
  float v = analogReadMilliVolts(PIN_VBAT) * VBAT_DIVIDER / 1000.0f;
  if (!primed) { vbat = v; primed = true; }
  vbat += 0.05f * (v - vbat);  // ~20-sample low-pass
  docked = analogReadMilliVolts(PIN_VUSB) > VUSB_PRESENT_MV;
}

float powerVbat() { return vbat; }
bool powerDocked() { return docked; }
