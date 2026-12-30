#include "heater.h"

#include "control.h"

namespace {

constexpr uint32_t NO_TRAFFIC_MS = 10000;  // no commands for this long: nobody polls
constexpr uint32_t NO_REPLY_MS = 10000;    // commands but no valid reply for this long
constexpr float TEMP_STEP_C = 1.0f;        // publish case temperature changes of this size

HeaterState st;
uint8_t lastCmd = 0;
uint32_t lastCmdMs = 0, lastReplyMs = 0;
bool changed = true;
float publishedTemp = NAN;
const char *publishedControl = "";
uint8_t lastAction = 0;  // last command other than the routine polls
bool lastActionOurs = false;

void set(const char *&field, const char *v) {
  if (strcmp(field, v)) {
    field = v;
    changed = true;
  }
}
void set(int &field, int v) {
  if (field != v) {
    field = v;
    changed = true;
  }
}

float caseTempC(uint16_t reply) {
  int raw = reply & 0x3FF;
  if (raw <= 0 || raw >= 1023) return NAN;
  return 4055.85f / (logf(1023.0f / raw - 1.0f) + 12.0813f) - 273.15f;
}

// Status word 2xxx: bits 4..11 are flags, the low nibble is the level - 1 while
// heating, or the supply voltage in standby. Flag 0x04 = heating requested,
// 0x08 = stop / fan-only, 0x0C = stopping, 0x80 = fan, 0x10 = glow plug,
// 0x40 = fuel (combustion). Observed sequences are in docs/protocol.md.
void decodeStatus(uint16_t v) {
  if (v != st.status) changed = true;
  st.status = v;
  set(st.fault, 0);  // a status word means no fault (now)
  uint8_t f = (v >> 4) & 0xFF, n = v & 0x0F;
  const char *state, *phase = "", *mode = "";
  int level = 0;
  if (f == 0) {
    state = "standby";
    set(st.volts, n);
  } else if ((f & 0x0C) == 0x0C) {
    state = "stopping";
    phase = (f & 0x10) ? "glow plug burn-off" : (f & 0x40) ? "stop requested" : "fan cooling";
  } else if ((f & 0x0C) == 0x04) {
    bool running = (f & 0x40) && !(f & 0x10);
    state = running ? "running" : "starting";
    if (!running) phase = (f & 0x40) ? "glow plug + fuel" : (f & 0x10) ? "glow plug" : (f & 0x80) ? "fan" : "start requested";
    if (n == 6) {
      mode = "auto";
    } else {
      mode = "manual";
      level = n + 1;
    }
  } else if ((f & 0x0C) == 0x08) {
    state = "fan_only";
    phase = (f & 0x80) ? "fan running" : "fan requested";
  } else {
    state = "stopping";  // e.g. 280D: fan running down after fan-only, low nibble = volts
    phase = "fan run-on";
    set(st.volts, n);
  }
  set(st.state, state);
  set(st.phase, phase);
  set(st.mode, mode);
  set(st.level, level);
}

}  // namespace

void heaterOnFrame(const BusEntry &e, bool ours) {
  if (!e.len || e.bits == 0 || e.crc <= 0) return;  // markers, UART frames, broken frames
  if (e.bits == 8) {
    lastCmd = e.data[0];
    lastCmdMs = e.ms;
    set(st.master, ours ? "esp" : "panel");
    uint8_t c = e.data[0];
    if (c != 0xB6 && c != 0xBE && c != 0xBD && c != 0x70 && (c != lastAction || ours != lastActionOurs)) {
      lastAction = c;
      lastActionOurs = ours;
      changed = true;
    }
    return;
  }
  if (e.bits != 16 || e.len < 2) return;
  uint16_t v = (e.data[0] << 8) | e.data[1];
  lastReplyMs = e.ms;
  switch (v >> 12) {
    case 0x2:
      decodeStatus(v);
      break;
    case 0x3:
      set(st.fault, v & 0x0FFF);
      set(st.state, "fault");
      set(st.phase, "");
      break;
    case 0x7:
      st.runInfo = v;  // reply to B6 while running; the state comes from the 70 poll
      break;
    case 0x9: {
      float t = caseTempC(v);
      st.caseTempC = t;
      if (isnan(publishedTemp) != isnan(t) || fabsf(t - publishedTemp) >= TEMP_STEP_C) changed = true;
      break;
    }
    case 0xA:
      set(st.volts, v & 0xFF);
      break;
  }
}

void heaterLoop() {
  uint32_t now = millis();
  if (now - lastCmdMs > NO_TRAFFIC_MS) {
    set(st.master, "none");
    set(st.state, "unknown");
  } else if (now - lastReplyMs > NO_REPLY_MS) {
    set(st.state, "no_reply");
  }
}

const HeaterState &heaterState() { return st; }

bool heaterTakeChange() {
  if (strcmp(publishedControl, controlStatus())) changed = true;
  if (!changed) return false;
  changed = false;
  publishedControl = controlStatus();
  publishedTemp = st.caseTempC;
  return true;
}

String heaterJson() {
  char status[8], run[8], last[8];
  snprintf(last, sizeof(last), "%02X", lastAction);
  snprintf(status, sizeof(status), "%04X", st.status);
  snprintf(run, sizeof(run), "%04X", st.runInfo);
  String j = String("{\"state\":\"") + st.state + "\",\"phase\":\"" + st.phase + "\",\"mode\":\"" + st.mode +
             "\",\"level\":" + (st.level ? String(st.level) : String("null")) +
             ",\"case_temp\":" + (isnan(st.caseTempC) ? String("null") : String(st.caseTempC, 1)) +
             ",\"voltage\":" + (st.volts ? String(st.volts) : String("null")) + ",\"fault\":" + st.fault +
             ",\"status\":\"" + status + "\",\"run_info\":\"" + run + "\",\"master\":\"" + st.master +
             "\",\"control\":" + (controlEnabled() ? "true" : "false") +
             ",\"control_status\":\"" + controlStatus() + "\",\"stop_reason\":\"" + controlStopReason() + "\",\"last_cmd\":\"" + (lastAction ? last : "") +
             "\",\"last_cmd_by\":\"" + (lastAction ? (lastActionOurs ? "esp" : "panel") : "") + "\"}";
  return j;
}
