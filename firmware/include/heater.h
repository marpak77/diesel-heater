// Heater state decoded from the bus traffic (docs/protocol.md, docs/phase2-control.md).
// The replies are decoded the same way whoever polls: the panel, or the ESP (control.cpp).
#pragma once
#include <Arduino.h>

#include "bus.h"

struct HeaterState {
  const char *state = "unknown";  // standby, starting, running, stopping, fan_only, fault, no_reply, unknown
  const char *phase = "";         // finer step, e.g. "glow plug", "fan cooling"
  const char *mode = "";          // "auto" (panel thermostat, nibble 6) or "manual"
  int level = 0;                  // 1..6 in manual mode, 0 = unknown / not running
  float caseTempC = NAN;
  int volts = 0;                  // whole volts, 0 = unknown
  int fault = 0;                  // low bits of a 3xxx reply, 0 = none
  uint16_t status = 0;            // last 2xxx status word
  uint16_t runInfo = 0;           // last 7xxx reply (meaning unknown)
  const char *master = "none";    // who sends the commands: panel, esp, none
};

void heaterOnFrame(const BusEntry &e, bool ours);  // every bus frame; ours = echo of our own command
void heaterLoop();                      // timeouts (no traffic / no reply)
const HeaterState &heaterState();
// True once when something worth publishing changed (state, level, volts, fault,
// status word, or case temperature by >= 1 C). Clears the flag.
bool heaterTakeChange();
String heaterJson();
