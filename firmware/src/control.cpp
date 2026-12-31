#include "control.h"

#include <Preferences.h>

#include "heater.h"

namespace {

// ---- Timing (docs/protocol.md: what the panel does in manual mode and standby) ----
constexpr uint32_t CYCLE_MS = 1000;          // B6, BE (or BD), then a ~300 ms pause
constexpr uint32_t CYCLE_PAUSE_MS = 300;     // quiet time after the last reply of a cycle
constexpr uint32_t AUTO_GAP_MS = 650;        // panel in thermostat mode: B6 -> 7xxx, 650 ms, 70 -> 2xxx
constexpr uint32_t QUIET_BEFORE_MS = 3000;   // bus silent this long before we take over
constexpr uint32_t LINE_IDLE_US = 5000;      // line HIGH this long before each frame
constexpr uint32_t ECHO_TIMEOUT_MS = 80;     // our frame must read back within this
constexpr uint32_t REPLY_TIMEOUT_MS = 400;   // a reply takes ~222 ms
constexpr uint8_t ECHO_FAILS_MAX = 3;        // in a row -> tx_fault
constexpr uint32_t TX_FAULT_RETRY_MS = 30000;
constexpr uint32_t ACTION_WAIT_MS = 6000;    // after B2/B8/93: wait for the status to change
constexpr uint32_t STEP_WAIT_MS = 2500;      // after B3/B4
constexpr uint8_t ACTION_TRIES = 3;
constexpr uint32_t HOLD_MAX_MS = 8000;       // Wi-Fi scan: no polls this long at most (20 s is known to be safe)

// ---- Failsafes ----
constexpr uint32_t HA_SILENT_STOP_MS = 15 * 60 * 1000;  // no heartbeat from Home Assistant
constexpr uint32_t FAILSAFE_RETRY_MS = 60000;            // still heating after a safety stop: again
constexpr float ROOM_MAX_C = 30.0f;
constexpr uint32_t ROOM_BAD_STOP_MS = 2 * 60 * 1000;

enum class Mode { Off, Waiting, Panel, Active, Paused, TxFault };
Mode mode = Mode::Off;
bool enabled = false;
Preferences prefs;

uint32_t lastFrameMs = 0;        // any decoded frame (ours or not)
uint32_t modeSinceMs = 0, pauseUntilMs = 0;
volatile bool holdReq = false;    // set by the Wi-Fi link task while it scans and joins
uint32_t holdSinceMs = 0;         // 0 = no hold
uint32_t pauseReqMs = 0;  // pause asked for; it starts between two poll cycles

// Cycle runner
enum class Step { Pause, Send, WaitTx, WaitEcho, WaitReply };
Step step = Step::Pause;
uint8_t cycleMsgs[5];
uint16_t cycleDelay[5];          // wait this long after the previous message before sending
uint8_t cycleN = 0, cycleI = 0;
uint32_t lastMsgEndMs = 0;
bool lastB6Auto = false;         // last B6 reply was 7xxx: heater in thermostat ("auto") mode
uint8_t levelSteps = 0;
uint32_t cycleStartMs = 0, stepMs = 0, cycleNo = 0;
uint8_t sending = 0;
bool echoOk = false, echoBad = false, replyGot = false;
uint8_t echoFails = 0;

// Wanted state
enum class Want { None, On, Off };
Want power = Want::None, fan = Want::None;
int wantLevel = 0;               // 0 = leave as is
int rawCmd = -1;                 // one test command
uint8_t lastAction = 0, actionTries = 0;
uint32_t lastActionMs = 0;
uint8_t modeFixTries = 0;

// Failsafe bookkeeping
uint32_t haSilentMs = 0, roomBadMs = 0;
uint32_t failsafeMs = 0;       // last safety stop (0 = none in this run)
const char *stopReason = "";   // kept until the next accepted power on

const char *modeName(Mode m) {
  switch (m) {
    case Mode::Off: return "off";
    case Mode::Waiting: return "waiting";
    case Mode::Panel: return "panel";
    case Mode::Active: return "active";
    case Mode::Paused: return "paused";
    case Mode::TxFault: return "tx_fault";
  }
  return "?";
}

void setMode(Mode m, const char *why) {
  if (m == mode) return;
  mode = m;
  modeSinceMs = millis();
  pauseReqMs = 0;
  busTxEnable(m == Mode::Active || m == Mode::Paused);
  step = Step::Pause;
  cycleN = cycleI = 0;
  char note[96];
  snprintf(note, sizeof(note), "control: %s%s%s", modeName(m), why && *why ? " - " : "", why ? why : "");
  busMark(note);
}

bool heating(const HeaterState &h) {
  return !strcmp(h.state, "starting") || !strcmp(h.state, "running");
}
bool is(const HeaterState &h, const char *s) { return !strcmp(h.state, s); }

// Send an action at most once per wait period (the status must show its effect
// before we would repeat a toggle); give up after a few tries.
bool tryAction(uint8_t cmd, uint32_t waitMs, int &out) {
  if (cmd == lastAction && millis() - lastActionMs < waitMs) return false;  // still waiting
  if (cmd == lastAction && actionTries >= ACTION_TRIES) return false;
  if (cmd != lastAction) actionTries = 0;
  lastAction = cmd;
  lastActionMs = millis();
  actionTries++;
  out = cmd;
  return true;
}

void giveUpCheck(Want &w, const char *what) {
  if (actionTries >= ACTION_TRIES && millis() - lastActionMs >= ACTION_WAIT_MS) {
    char note[80];
    snprintf(note, sizeof(note), "control: %s gave up after %d tries (state %s)", what, ACTION_TRIES,
             heaterState().state);
    busMark(note);
    w = Want::None;
    actionTries = 0;
    lastAction = 0;
  }
}

// Which action (if any) goes into the next cycle.
int nextAction() {
  const HeaterState &h = heaterState();
  int out = -1;
  if (rawCmd >= 0) {
    out = rawCmd;
    rawCmd = -1;
    return out;
  }
  // Power first
  if (power == Want::On) {
    if (heating(h)) power = Want::None;
    else if (is(h, "standby") && tryAction(0xB2, ACTION_WAIT_MS, out)) return out;
    else if (is(h, "fan_only") && tryAction(0xB8, ACTION_WAIT_MS, out)) return out;
    if (power == Want::On) giveUpCheck(power, "power on");
  } else if (power == Want::Off) {
    if (is(h, "standby") || is(h, "stopping")) power = Want::None;
    else if (heating(h) && tryAction(0xB2, ACTION_WAIT_MS, out)) return out;
    else if (is(h, "fan_only") && tryAction(0xB8, ACTION_WAIT_MS, out)) return out;
    if (power == Want::Off) giveUpCheck(power, "power off");
  }
  if (power != Want::None) return -1;
  // The panel's thermostat ("auto") mode exchanges messages we don't know: use manual.
  if (is(h, "running") && !strcmp(h.mode, "auto")) {
    if (modeFixTries < ACTION_TRIES && tryAction(0x93, ACTION_WAIT_MS, out)) {
      modeFixTries++;
      return out;
    }
    return -1;
  }
  modeFixTries = 0;
  // Level (only while running in manual mode)
  if (wantLevel && is(h, "running") && h.level) {
    if (h.level == wantLevel || levelSteps >= 8) {
      if (h.level != wantLevel) busMark("control: level did not move, gave up");
      wantLevel = 0;
      levelSteps = 0;
    } else {
      uint8_t cmd = wantLevel > h.level ? 0xB3 : 0xB4;
      if (cmd != lastAction || millis() - lastActionMs >= STEP_WAIT_MS) {
        lastAction = cmd;
        lastActionMs = millis();
        actionTries = 0;
        levelSteps++;
        return cmd;
      }
    }
  }
  // Fan-only
  if (fan == Want::On) {
    if (is(h, "fan_only")) fan = Want::None;
    else if (is(h, "standby") && tryAction(0xB8, ACTION_WAIT_MS, out)) return out;
    else if (!is(h, "standby")) fan = Want::None;  // only from standby
    if (fan == Want::On) giveUpCheck(fan, "fan on");
  } else if (fan == Want::Off) {
    if (!is(h, "fan_only")) fan = Want::None;
    else if (tryAction(0xB8, ACTION_WAIT_MS, out)) return out;
    if (fan == Want::Off) giveUpCheck(fan, "fan off");
  }
  return -1;
}

void add(uint8_t cmd, uint16_t delayMs) {
  cycleMsgs[cycleN] = cmd;
  cycleDelay[cycleN] = delayMs;
  cycleN++;
}

void startCycle() {
  cycleN = 0;
  add(0xB6, 0);
  if (lastB6Auto) add(0x70, AUTO_GAP_MS);  // the status word comes with 70 in this mode
  int a = nextAction();
  if (a >= 0) add((uint8_t)a, 0);
  add((cycleNo % 10 == 5) ? 0xBD : 0xBE, 0);
  cycleNo++;
  cycleI = 0;
  cycleStartMs = millis();
  step = Step::Send;
  stepMs = millis();
}

void runCycle() {
  uint32_t now = millis();
  switch (step) {
    case Step::Pause:
      if (pauseReqMs) {  // not mid-frame: our own echo would look like a foreign command
        pauseUntilMs = now + pauseReqMs;
        setMode(Mode::Paused, "polling paused for a test");
        break;
      }
      if (!holdReq) holdSinceMs = 0;
      else if (!holdSinceMs) holdSinceMs = now | 1;
      if (holdSinceMs && now - holdSinceMs < HOLD_MAX_MS) break;
      if (now - cycleStartMs >= CYCLE_MS && now - lastMsgEndMs >= CYCLE_PAUSE_MS) startCycle();
      break;
    case Step::Send:
      if (cycleI >= cycleN) {
        step = Step::Pause;
        break;
      }
      if (now - lastMsgEndMs < cycleDelay[cycleI]) break;
      if (!busLineIdle(LINE_IDLE_US)) {
        if (now - stepMs > 1500) setMode(Mode::Panel, "line busy, another device is sending");
        break;
      }
      sending = cycleMsgs[cycleI];
      echoOk = echoBad = replyGot = false;
      if (busSend(sending)) {
        step = Step::WaitTx;
        stepMs = now;
      } else if (now - stepMs > 1500) {
        setMode(Mode::TxFault, "transmitter refuses");
      }
      break;
    case Step::WaitTx:
      if (!busTxBusy()) {
        step = Step::WaitEcho;
        stepMs = now;
      } else if (now - stepMs > 500) {  // a frame takes 126 ms
        setMode(Mode::TxFault, "transmitter stuck");
        return;
      }
      break;
    case Step::WaitEcho:
      if (echoOk) {
        echoFails = 0;
        step = Step::WaitReply;
        stepMs = now;
      } else if (echoBad || now - stepMs > ECHO_TIMEOUT_MS) {
        if (++echoFails >= ECHO_FAILS_MAX) {
          setMode(Mode::TxFault, "no echo of our frames (JP1 open?)");
          echoFails = 0;
          return;
        }
        lastMsgEndMs = now;
        cycleI++;
        step = Step::Send;
        stepMs = now;
      }
      break;
    case Step::WaitReply:
      if (replyGot || now - stepMs > REPLY_TIMEOUT_MS) {
        lastMsgEndMs = now;
        cycleI++;
        step = Step::Send;
        stepMs = now;
      }
      break;
  }
}

// Safety stops. Only a starting or running heater is stopped: fan-only and the
// cool-down are left alone. Repeated until the heater really stops.
void failsafes(float roomC) {
  uint32_t now = millis();
  bool roomBad = isnan(roomC) || roomC > ROOM_MAX_C;
  roomBadMs = roomBad ? (roomBadMs ? roomBadMs : now) : 0;
  if (!heating(heaterState())) {
    failsafeMs = 0;
    return;
  }
  if (failsafeMs && now - failsafeMs < FAILSAFE_RETRY_MS) return;
  const char *why = nullptr;
  if (haSilentMs >= HA_SILENT_STOP_MS) {
    why = "failsafe: Home Assistant silent for 15 min, stopping";
    stopReason = "ha_silent";
  } else if (roomBadMs && !isnan(roomC)) {
    why = "failsafe: room above 30 C, stopping";
    stopReason = "room_hot";
  } else if (roomBadMs && now - roomBadMs >= ROOM_BAD_STOP_MS) {
    why = "failsafe: room sensor failing for 2 min, stopping";
    stopReason = "room_sensor";
  }
  if (why) {
    busMark(why);
    power = Want::Off;
    wantLevel = 0;
    actionTries = 0;  // tries used up by the start must not block the stop
    failsafeMs = now ? now : 1;
  }
}

String needActive() { return String("ignored: control is ") + modeName(mode); }

}  // namespace

void controlBegin() {
  prefs.begin("heater", false);
  enabled = prefs.getBool("control", false);
  busTxEnable(false);
  if (enabled) setMode(Mode::Waiting, "enabled at boot");
}

bool controlOnFrame(const BusEntry &e) {
  if (!e.len || e.bits == 0) return false;  // markers, UART frames
  lastFrameMs = millis();
  if (e.bits == 8) {
    bool expecting = mode == Mode::Active && (step == Step::WaitTx || step == Step::WaitEcho);
    if (expecting && e.crc > 0 && e.data[0] == sending) {
      echoOk = true;
      return true;
    }
    if (expecting) {
      echoBad = true;  // garbled or different: a collision
      return false;
    }
    if (e.crc > 0 && (mode == Mode::Active || mode == Mode::Paused))
      setMode(Mode::Panel, "foreign command on the bus, ESP silent");
    return false;
  }
  if (mode == Mode::Active && step == Step::WaitReply && e.crc > 0 && e.len >= 2) {
    replyGot = true;
    if (sending == 0xB6) lastB6Auto = (e.data[0] >> 4) == 0x7;
  }
  return false;
}

void controlLoop(float roomC, uint32_t haSilent) {
  uint32_t now = millis();
  haSilentMs = haSilent;
  switch (mode) {
    case Mode::Off:
      return;
    case Mode::Waiting:
    case Mode::Panel:
      if (now - lastFrameMs >= QUIET_BEFORE_MS && busLineIdle(QUIET_BEFORE_MS * 1000UL)) {
        setMode(Mode::Active, "bus quiet, the ESP polls the heater");
        cycleStartMs = now - CYCLE_MS;
      } else if (mode == Mode::Waiting && now - lastFrameMs < 1000 && now - modeSinceMs > 2000) {
        setMode(Mode::Panel, "another controller polls, ESP silent");
      }
      return;
    case Mode::TxFault:
      if (now - modeSinceMs >= TX_FAULT_RETRY_MS) setMode(Mode::Waiting, "retry");
      return;
    case Mode::Paused:
      if (now >= pauseUntilMs) setMode(Mode::Active, "pause over");
      return;
    case Mode::Active:
      failsafes(roomC);
      runCycle();
      return;
  }
}

void controlHold(bool on) { holdReq = on; }
bool controlHeld() { return mode != Mode::Active || (holdSinceMs && step == Step::Pause); }

void controlEnable(bool on) {
  if (on == enabled) return;
  enabled = on;
  prefs.putBool("control", on);
  power = fan = Want::None;
  wantLevel = 0;
  setMode(on ? Mode::Waiting : Mode::Off, on ? "enabled" : "disabled, the ESP only listens");
}

bool controlEnabled() { return enabled; }
const char *controlStatus() { return modeName(mode); }
bool controlActive() { return mode == Mode::Active; }
const char *controlStopReason() { return stopReason; }

String controlPower(bool on) {
  if (mode != Mode::Active) return needActive();
  if (on && haSilentMs >= HA_SILENT_STOP_MS) return "ignored: no heartbeat from Home Assistant";
  power = on ? Want::On : Want::Off;
  if (on) fan = Want::None;
  actionTries = 0;
  lastAction = 0;
  if (on) {
    failsafeMs = 0;
    stopReason = "";
  }
  return on ? "power on requested" : "power off requested";
}

String controlLevel(int level) {
  if (mode != Mode::Active) return needActive();
  if (level < 1 || level > 6) return "ignored: level must be 1..6";
  wantLevel = level;
  levelSteps = 0;
  return "level " + String(level) + " requested";
}

String controlLevelStep(int delta) {
  if (mode != Mode::Active) return needActive();
  const HeaterState &h = heaterState();
  int base = wantLevel ? wantLevel : h.level;
  if (!base) return "ignored: level unknown (not running in manual mode)";
  return controlLevel(constrain(base + delta, 1, 6));
}

String controlFan(bool on) {
  if (mode != Mode::Active) return needActive();
  fan = on ? Want::On : Want::Off;
  actionTries = 0;
  lastAction = 0;
  return on ? "fan-only on requested" : "fan-only off requested";
}

String controlPause(uint32_t s) {
  if (mode != Mode::Active) return needActive();
  if (s < 1 || s > 300) return "ignored: pause 1..300 s";
  pauseReqMs = s * 1000;
  return "polling paused for " + String(s) + " s";
}

String controlSendRaw(uint8_t cmd) {
  if (mode != Mode::Active) return needActive();
  rawCmd = cmd;
  return "sending one raw command";
}
