#include "bus.h"

#include <sys/time.h>
#include <time.h>

#include "pins.h"

namespace {

constexpr size_t LOG_SIZE = 1200;  // ~105 KB of RAM, about 10 min of traffic at 2 frames/s
constexpr size_t RX_MAX = 256;            // longest burst we keep as one frame
constexpr uint32_t AUTO_BAUD_RETRY_MS = 30000;

BusEntryCallback callback = nullptr;
BusStats stats;
uint32_t frameGapUs = 2000;

// Receive state
uint8_t rx[RX_MAX];
size_t rxLen = 0;
uint32_t firstByteUs = 0, lastByteUs = 0, prevFrameEndUs = 0;

// Log ring buffer
BusEntry ring[LOG_SIZE];
size_t ringHead = 0, ringCount = 0;

// Auto-baud bookkeeping (reset whenever the baud rate changes)
uint32_t bytesAtBaud = 0, framesAtBaud = 0, crcOkAtBaud = 0;
uint32_t lastAutoBaudMs = 0;
bool autoBaudDone = false;

// UART error counters, written by the UART event task
volatile uint32_t isrFramingErrors = 0, isrOverflows = 0;

void onUartError(hardwareSerial_error_t err) {
  if (err == UART_FRAME_ERROR) isrFramingErrors = isrFramingErrors + 1;
  if (err == UART_BUFFER_FULL_ERROR || err == UART_FIFO_OVF_ERROR) isrOverflows = isrOverflows + 1;
}

uint64_t nowEpochMs() {
  timeval tv;
  gettimeofday(&tv, nullptr);
  if (tv.tv_sec < 1700000000) return 0;  // not synced yet
  return (uint64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

// CRC-16/MODBUS (poly 0xA001 reflected, init 0xFFFF): the check used by these
// heaters according to the Afterburner project. Verified here on live data.
uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < n; ++i) {
    crc ^= d[i];
    for (int b = 0; b < 8; ++b) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

int8_t checkCrc(const uint8_t *d, size_t n) {
  if (n < 4) return -1;
  uint16_t c = crc16(d, n - 2);
  if (d[n - 2] == (c >> 8) && d[n - 1] == (c & 0xFF)) return 1;
  if (d[n - 2] == (c & 0xFF) && d[n - 1] == (c >> 8)) return 2;
  return 0;
}

void store(const BusEntry &e) {
  ring[(ringHead + ringCount) % LOG_SIZE] = e;
  if (ringCount < LOG_SIZE)
    ringCount++;
  else
    ringHead = (ringHead + 1) % LOG_SIZE;
  if (callback) callback(e);
}

void emitFrame(const uint8_t *d, size_t n, uint32_t gapUs) {
  BusEntry e;
  e.epochMs = nowEpochMs();
  e.ms = millis();
  e.gapUs = gapUs;
  e.len = n > BUS_FRAME_MAX ? BUS_FRAME_MAX : n;
  memcpy(e.data, d, e.len);
  e.crc = checkCrc(d, n);
  stats.frames++;
  framesAtBaud++;
  if (e.crc > 0) {
    stats.crcOk++;
    crcOkAtBaud++;
  } else if (e.crc == 0) {
    stats.crcBad++;
  }
  store(e);
  Serial.println(busEntryText(e));
}

// A burst without a gap may hold several frames back to back (for example the
// controller's request and the heater's reply). Split it when every 24-byte
// chunk carries a valid CRC; otherwise keep it whole.
void finishFrame() {
  uint32_t gap = prevFrameEndUs ? firstByteUs - prevFrameEndUs : 0;
  bool split = rxLen > 24 && rxLen % 24 == 0;
  for (size_t off = 0; split && off < rxLen; off += 24)
    if (checkCrc(rx + off, 24) <= 0) split = false;
  if (split) {
    for (size_t off = 0; off < rxLen; off += 24) emitFrame(rx + off, 24, off ? 0 : gap);
  } else {
    emitFrame(rx, rxLen, gap);
  }
  prevFrameEndUs = lastByteUs;
  rxLen = 0;
  digitalWrite(PIN_LED, LOW);  // short blink per frame
}

void uartStart() {
  Serial1.setRxBufferSize(4096);  // ~1.6 s of traffic if loop() stalls
  Serial1.onReceiveError(onUartError);
  Serial1.begin(stats.baud, SERIAL_8N1, PIN_HTR_RX, -1);  // RX only: TX is never connected
  Serial1.setRxFIFOFull(1);  // hand over every byte at once, for accurate gap timing
  rxLen = 0;
}

void resetBaudBookkeeping() {
  bytesAtBaud = framesAtBaud = crcOkAtBaud = 0;
}

// ---- Baud rate detection: time the edges on the RX pin ----
constexpr size_t MAX_WIDTHS = 4000;
uint16_t widths[MAX_WIDTHS];
volatile size_t widthCount = 0;
volatile uint32_t lastEdgeUs = 0;

void IRAM_ATTR onEdge() {
  uint32_t now = micros();
  uint32_t w = now - lastEdgeUs;
  lastEdgeUs = now;
  size_t c = widthCount;
  if (c < MAX_WIDTHS && w < 65535) {
    widths[c] = (uint16_t)w;
    widthCount = c + 1;
  }
}

// Returns the measured baud rate, or 0 if the line was too quiet.
uint32_t measureBaud(size_t &edges) {
  Serial1.end();
  pinMode(PIN_HTR_RX, INPUT);  // U3 has its own 10k pull-up
  widthCount = 0;
  lastEdgeUs = micros();
  attachInterrupt(PIN_HTR_RX, onEdge, CHANGE);
  delay(3000);
  detachInterrupt(PIN_HTR_RX);
  size_t n = edges = widthCount;
  if (n < 20) return 0;

  // Smallest width that occurs at least 5 times (within +-15 %) = one bit time.
  uint32_t best = 0;
  for (size_t i = 1; i < n; ++i) {
    uint32_t w = widths[i];
    if (w < 3 || (best && w >= best)) continue;
    size_t similar = 0;
    for (size_t j = 1; j < n; ++j)
      if (widths[j] * 100 >= w * 85 && widths[j] * 100 <= w * 115) similar++;
    if (similar >= 5) best = w;
  }
  if (!best) return 0;
  uint64_t sum = 0;
  size_t cnt = 0;
  for (size_t j = 1; j < n; ++j)
    if (widths[j] * 100 >= best * 85 && widths[j] * 100 <= best * 115) {
      sum += widths[j];
      cnt++;
    }
  float bitUs = (float)sum / cnt;
  return (uint32_t)(1e6f / bitUs / 100.0f + 0.5f) * 100;  // round to 100 baud
}

void maybeAutoBaud() {
  if (autoBaudDone || bytesAtBaud < 60 || framesAtBaud < 6 || crcOkAtBaud > 0) return;
  if (lastAutoBaudMs && millis() - lastAutoBaudMs < AUTO_BAUD_RETRY_MS) return;
  lastAutoBaudMs = millis();
  busMark("auto-baud: no valid CRC yet, measuring the line");
  busDetectBaud(true);
}

}  // namespace

void busBegin(BusEntryCallback onEntry) {
  callback = onEntry;
  stats.baud = 25000;  // community value for these heaters; checked by CRC and auto-baud
  uartStart();
  Serial.printf("Bus sniffer: GPIO%d, %lu baud 8N1, frame gap %lu us (listen only)\n", PIN_HTR_RX,
                (unsigned long)stats.baud, (unsigned long)frameGapUs);
}

void busPoll() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    uint32_t now = micros();
    if (rxLen && now - lastByteUs > frameGapUs) finishFrame();
    if (!rxLen) firstByteUs = now;
    if (rxLen < RX_MAX) rx[rxLen++] = b;
    lastByteUs = now;
    stats.bytes++;
    bytesAtBaud++;
  }
  if (rxLen && micros() - lastByteUs > frameGapUs) finishFrame();
  if (digitalRead(PIN_LED) == LOW && ringCount && millis() - ring[(ringHead + ringCount - 1) % LOG_SIZE].ms > 30)
    digitalWrite(PIN_LED, HIGH);
  maybeAutoBaud();
}

void busSetBaud(uint32_t baud) {
  if (baud < 1200 || baud > 1000000) return;
  stats.baud = baud;
  Serial1.end();
  uartStart();
  resetBaudBookkeeping();
  char note[48];
  snprintf(note, sizeof(note), "baud set to %lu", (unsigned long)baud);
  busMark(note);
}

void busSetGapMs(uint32_t ms) {
  if (ms >= 1 && ms <= 1000) frameGapUs = ms * 1000;
}

void busDetectBaud(bool apply) {
  Serial.println("Measuring the bus baud rate for 3 s...");
  size_t edges = 0;
  uint32_t measured = measureBaud(edges);
  char note[96];
  if (!measured) {
    snprintf(note, sizeof(note), "baud measure: %u edges, no result (bus quiet?)", (unsigned)edges);
    uartStart();
    busMark(note);
    return;
  }
  uint32_t diff = measured > stats.baud ? measured - stats.baud : stats.baud - measured;
  bool same = diff * 100 <= stats.baud * 3;  // within 3 %
  snprintf(note, sizeof(note), "baud measure: about %lu baud (%u edges)%s", (unsigned long)measured,
           (unsigned)edges, same ? ", matches current" : "");
  busMark(note);
  if (apply && !same) {
    busSetBaud(measured);  // restarts the UART
  } else {
    uartStart();
    if (apply) autoBaudDone = true;  // baud is right; a CRC mismatch means the format differs
  }
}

void busMark(const char *note) {
  BusEntry e;
  e.epochMs = nowEpochMs();
  e.ms = millis();
  e.len = 0;
  strlcpy((char *)e.data, note, BUS_FRAME_MAX);
  store(e);
  Serial.println(busEntryText(e));
}

void busClearLog() {
  ringHead = ringCount = 0;
}

BusStats busStats() {
  stats.framingErrors = isrFramingErrors;
  stats.overflows = isrOverflows;
  stats.lineHigh = digitalRead(PIN_HTR_RX);
  return stats;
}

size_t busLogCount() { return ringCount; }

bool busLogGet(size_t i, BusEntry &out) {
  if (i >= ringCount) return false;
  out = ring[(ringHead + i) % LOG_SIZE];
  return true;
}

namespace {
String timeText(const BusEntry &e) {
  char buf[32];
  if (e.epochMs) {
    time_t s = e.epochMs / 1000;
    tm t;
    localtime_r(&s, &t);
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d.%03u", t.tm_hour, t.tm_min, t.tm_sec,
             (unsigned)(e.epochMs % 1000));
  } else {
    snprintf(buf, sizeof(buf), "t+%lu.%03lus", (unsigned long)(e.ms / 1000), (unsigned long)(e.ms % 1000));
  }
  return buf;
}
const char *crcText(int8_t c) { return c == 1 ? "CRC ok" : c == 2 ? "CRC ok (LE)" : c == 0 ? "CRC BAD" : ""; }
}  // namespace

String busEntryHex(const BusEntry &e) {
  String s;
  char b[3];
  for (size_t i = 0; i < e.len; ++i) {
    snprintf(b, sizeof(b), "%02X", e.data[i]);
    s += b;
  }
  return s;
}

String busEntryText(const BusEntry &e) {
  if (!e.len) return timeText(e) + "  ---- " + String((const char *)e.data) + " ----";
  String s = timeText(e);
  char head[40];
  snprintf(head, sizeof(head), "  gap %8.1f ms  %2u B ", e.gapUs / 1000.0f, e.len);
  s += head;
  char b[4];
  for (size_t i = 0; i < e.len; ++i) {
    snprintf(b, sizeof(b), " %02X", e.data[i]);
    s += b;
  }
  s += "  ";
  s += crcText(e.crc);
  return s;
}

String busEntryCsv(const BusEntry &e) {
  String note = e.len ? "" : String((const char *)e.data);
  note.replace(",", ";");
  return String((unsigned long long)e.epochMs) + "," + e.ms + "," + e.gapUs + "," + e.len + "," +
         (e.len ? busEntryHex(e) : "") + "," + (e.len ? String(e.crc) : "") + "," + note;
}
