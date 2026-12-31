// Phase 2 stage 2: the ESP as bus master (docs/phase2-control.md).
// Nothing is sent unless Control is on (stored in flash, default off), the bus has
// been quiet for 3 s (no panel), and every frame we send reads back on GPIO3.
#pragma once
#include <Arduino.h>

#include "bus.h"

void controlBegin();                          // load the Control setting
// Classify a decoded frame: returns true if it is the echo of our own command.
// A valid command we did not send means a panel is on the bus: we stop at once.
bool controlOnFrame(const BusEntry &e);
// roomC: AHT10 reading (NAN if failing); haSilentMs: time since the last HA heartbeat.
void controlLoop(float roomC, uint32_t haSilentMs);

void controlEnable(bool on);
bool controlEnabled();
const char *controlStatus();                  // off, waiting, panel, active, paused, tx_fault
// The radio disturbs the bus timing while it scans: no new poll cycle until released
// (8 s at most). Safe to call from another task.
void controlHold(bool on);
bool controlHeld();                           // no cycle is running now
bool controlActive();                         // we are the bus master right now
const char *controlStopReason();              // last safety stop: "", ha_silent, room_hot, room_sensor

// Commands (from HA or /cmd). They return a short result for the log.
String controlPower(bool on);                 // idempotent: B2 only if the state must change
String controlLevel(int level);               // 1..6, stepped with B3/B4 (manual mode)
String controlLevelStep(int delta);           // +1 / -1
String controlFan(bool on);                   // B8 from standby / back to standby
String controlPause(uint32_t s);              // stop polling for s seconds (test)
String controlSendRaw(uint8_t cmd);           // one raw command in the next cycle (test)
