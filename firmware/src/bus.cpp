#include "bus.h"

#include <sys/time.h>
#include <time.h>

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_rom_gpio.h"
#include "pins.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_sig_map.h"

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
  // A short frame that repeats the last one (line noise, pulses that aren't UART
  // bytes) only bumps a counter, so it doesn't push real frames out of the log.
  if (e.len && e.len < 4 && ringCount) {
    BusEntry &last = ring[(ringHead + ringCount - 1) % LOG_SIZE];
    if (last.len == e.len && !memcmp(last.data, e.data, e.len) && e.ms - last.ms < 2000 &&
        last.repeat < 65535) {
      last.repeat++;
      last.ms = e.ms;
      last.epochMs = e.epochMs;
      if (callback) callback(e);
      return;
    }
  }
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

// ---- Edge timing on the RX pin (baud detection and pulse capture) ----
// Each entry: width in microseconds of the level that just ended, bit 31 = that level (1 = HIGH).
constexpr size_t MAX_EDGES = 4000;
constexpr uint32_t LEVEL_BIT = 0x80000000u;
uint32_t edgeLog[MAX_EDGES];
volatile size_t edgeCount = 0;
volatile uint32_t lastEdgeUs = 0;

void IRAM_ATTR onEdge() {
  uint32_t now = micros();
  uint32_t w = now - lastEdgeUs;
  lastEdgeUs = now;
  bool nowHigh = REG_READ(GPIO_IN_REG) & (1u << PIN_HTR_RX);
  size_t c = edgeCount;
  if (c < MAX_EDGES) {
    edgeLog[c] = (w & ~LEVEL_BIT) | (nowHigh ? 0 : LEVEL_BIT);  // the level before this edge
    edgeCount = c + 1;
  }
}

// Pause the UART and time the edges for `ms` (stops early when the buffer is full).
void receiverStop();
size_t captureEdges(uint32_t ms) {
  receiverStop();
  pinMode(PIN_HTR_RX, INPUT);  // U3 has its own 10k pull-up
  edgeCount = 0;
  lastEdgeUs = micros();
  attachInterrupt(PIN_HTR_RX, onEdge, CHANGE);
  uint32_t t0 = millis();
  while (millis() - t0 < ms && edgeCount < MAX_EDGES) delay(5);
  detachInterrupt(PIN_HTR_RX);
  return edgeCount;
}

inline uint32_t edgeWidth(size_t i) { return edgeLog[i] & ~LEVEL_BIT; }

// Returns the measured baud rate, or 0 if the line doesn't look like UART.
uint32_t measureBaud(size_t &edges) {
  size_t n = edges = captureEdges(3000);
  if (n < 20) return 0;

  // Smallest width that occurs at least 5 times (within +-15 %) = one bit time.
  // Entry 0 is the idle time before the first edge, so it's skipped.
  uint32_t best = 0;
  for (size_t i = 1; i < n; ++i) {
    uint32_t w = edgeWidth(i);
    if (w < 3 || (best && w >= best)) continue;
    size_t similar = 0;
    for (size_t j = 1; j < n; ++j)
      if (edgeWidth(j) * 100 >= w * 85 && edgeWidth(j) * 100 <= w * 115) similar++;
    if (similar >= 5) best = w;
  }
  if (!best) return 0;
  uint64_t sum = 0;
  size_t cnt = 0;
  for (size_t j = 1; j < n; ++j)
    if (edgeWidth(j) * 100 >= best * 85 && edgeWidth(j) * 100 <= best * 115) {
      sum += edgeWidth(j);
      cnt++;
    }
  float bitUs = (float)sum / cnt;

  // UART check: the LOW pulses must be whole numbers of bit times (1..9 bits).
  // Noise spikes or pulse-length coding fail this, and the baud is left alone.
  size_t lows = 0, fits = 0;
  for (size_t j = 1; j < n; ++j) {
    if (edgeLog[j] & LEVEL_BIT) continue;
    lows++;
    float bits = edgeWidth(j) / bitUs;
    int k = (int)(bits + 0.5f);
    if (k >= 1 && k <= 9 && fabsf(bits - k) <= 0.25f) fits++;
  }
  if (!lows || fits * 100 < lows * 80) return 0;
  return (uint32_t)(1e6f / bitUs / 100.0f + 0.5f) * 100;  // round to 100 baud
}

// ---- Pulse receiver ----
// A hardware timer samples the line every 100 us. An up/down counter (0..8)
// filters the samples: the level only flips after the counter runs all the way
// to the other end, so noise spikes (glow plug, fan motor) anywhere in a pulse
// are ignored and both edges get the same delay. The ISR queues the filtered
// level widths; busPoll() decodes them.
constexpr size_t PQ_SIZE = 512;
uint32_t pq[PQ_SIZE];
volatile size_t pqHead = 0, pqTail = 0;
volatile uint32_t pqDrops = 0;
volatile uint32_t pulseLastUs = 0;
bool pulseMode = true;

constexpr uint32_t SAMPLE_US = 100;
constexpr uint8_t INTEG_MAX = 8;
hw_timer_t *sampleTimer = nullptr;
volatile uint32_t lastSampleUs = 0, lastChangeUs = 0, noiseSamples = 0, filtEdges = 0;
volatile uint32_t isrGapMaxUs = 0;  // longest time between two samples: the radio can hold up interrupts

// Noise and broken-frame watch: every 10 s, work out the noise rate and, if
// frames broke, take one raw pulse snapshot (at most every 10 min) for /edges?last=1.
uint32_t watchStartMs = 0, watchNoise0 = 0, watchEdges0 = 0, watchBroken = 0, lastSnapMs = 0;
uint32_t noisePerSec = 0;
String lastSnapshot;
volatile uint8_t integ = INTEG_MAX;
volatile bool filtLevel = true;  // idle = HIGH

// ---- Transmitter (Phase 2) ----
// The RMT peripheral plays one frame on GPIO4 (open-drain, D4): LOW sync, then the
// HIGH/LOW halves of each bit. The whole frame fits in the RMT memory, so nothing the
// CPU does can change its timing. (Before 0.14 the sample timer's ISR did this, and
// the radio held it up for milliseconds without a link: enough to bend one command into another.)
constexpr uint32_t TX_HZ = 500000;       // 2 us ticks; one segment can last up to 65 ms
constexpr size_t TX_SYMBOLS = 9;         // sync + 16 halves + a short HIGH, two per symbol
bool txEnabled = false;
rmt_channel_handle_t txChan = nullptr;
rmt_encoder_handle_t txCopy = nullptr;
rmt_symbol_word_t txFrame[TX_SYMBOLS];   // must stay untouched while sending
volatile bool txOn = false;

bool ARDUINO_ISR_ATTR onTxDone(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *) {
  txOn = false;
  return false;
}

const uint32_t TX_ROUTE_REG = GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * PIN_HTR_TX;  // which signal drives the pin
uint32_t txRoute = 0;  // its value with the RMT channel connected

void txRelease() {
  REG_WRITE(GPIO_OUT_W1TS_REG, 1u << PIN_HTR_TX);
  esp_rom_gpio_connect_out_signal(PIN_HTR_TX, SIG_GPIO_OUT_IDX, false, false);  // RMT off the pin
  pinMode(PIN_HTR_TX, INPUT);  // high impedance, as in Phase 1
}

// Once, before the first use. The RMT idles LOW until its first transmission: the driver
// only latches the HIGH idle level when a frame starts. So a dummy frame (all HIGH) goes
// out with the pin disconnected. (0.14 skipped this and held the heater's line LOW.)
bool txCreate() {
  if (txChan) return true;
  rmt_copy_encoder_config_t enc = {};
  if (!txCopy && rmt_new_copy_encoder(&enc, &txCopy) != ESP_OK) return false;
  rmt_tx_channel_config_t cfg = {};
  cfg.gpio_num = (gpio_num_t)PIN_HTR_TX;
  cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz = TX_HZ;
  cfg.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
  cfg.trans_queue_depth = 1;
  cfg.flags.io_od_mode = 1;
  cfg.flags.init_level = 1;
  rmt_channel_handle_t ch = nullptr;
  esp_err_t err = rmt_new_tx_channel(&cfg, &ch);
  txRoute = REG_READ(TX_ROUTE_REG);
  txRelease();  // at once: the pin was LOW for some microseconds
  if (err != ESP_OK) return false;
  rmt_tx_event_callbacks_t cb = {};
  cb.on_trans_done = onTxDone;
  rmt_symbol_word_t high = {};
  high.level0 = high.level1 = 1;
  high.duration0 = high.duration1 = 50;
  rmt_transmit_config_t tx = {};
  tx.flags.eot_level = 1;
  if (rmt_tx_register_event_callbacks(ch, &cb, nullptr) != ESP_OK || rmt_enable(ch) != ESP_OK) {
    rmt_del_channel(ch);
    return false;
  }
  if (rmt_transmit(ch, txCopy, &high, sizeof(high), &tx) != ESP_OK || rmt_tx_wait_all_done(ch, 100) != ESP_OK) {
    rmt_disable(ch);
    rmt_del_channel(ch);
    return false;
  }
  txChan = ch;
  return true;
}

void ARDUINO_ISR_ATTR onSample() {
  bool hi = REG_READ(GPIO_IN_REG) & (1u << PIN_HTR_RX);
  uint32_t now = micros();
  if (now - lastSampleUs > isrGapMaxUs) isrGapMaxUs = now - lastSampleUs;
  lastSampleUs = now;
  if (hi != filtLevel) noiseSamples = noiseSamples + 1;  // includes real edges (8 per edge)
  uint8_t c = integ;
  if (hi) {
    if (c < INTEG_MAX) c++;
  } else if (c) {
    c--;
  }
  integ = c;
  bool lvl = filtLevel;
  if ((c == INTEG_MAX && !lvl) || (c == 0 && lvl)) {
    filtLevel = !lvl;
    filtEdges = filtEdges + 1;
    // By the clock, not by counting samples: late or missing samples in the middle of
    // a pulse must not shorten it.
    uint32_t w = (now - lastChangeUs + SAMPLE_US / 2) / SAMPLE_US * SAMPLE_US;
    lastChangeUs = now;
    pulseLastUs = now;
    size_t h = pqHead, n = (h + 1) % PQ_SIZE;
    if (n == pqTail) {
      pqDrops = pqDrops + 1;
      return;
    }
    pq[h] = w | (lvl ? 1u : 0u);  // widths are multiples of 100 us: bit 0 = level (1 = HIGH)
    pqHead = n;
  }
}

constexpr uint32_t GLITCH_US = 200;          // edge bounce at a transition
constexpr uint32_t SYNC_MIN_US = 15000, SYNC_MAX_US = 100000;
constexpr uint32_t HALF_MIN_US = 2500, HALF_MAX_US = 10000;
constexpr uint32_t CELL_US = 12000, CELL_TOL_US = 2000, LONG_HALF_US = 6000;
constexpr uint32_t PULSE_IDLE_US = 20000;    // line quiet this long: decode what we have

struct PulseMsg {
  bool active = false;
  bool ok = true;
  bool haveHigh = false;
  uint32_t highUs = 0;
  uint32_t gapUs = 0;
  uint64_t epochMs = 0;
  uint32_t ms = 0;
  uint16_t bits = 0;
  uint8_t data[BUS_FRAME_MAX];
} msg;
uint32_t pdPending = 0, pdPrev = 0;
bool pdHave = false;

void emitPulseMsg() {
  if (!msg.active) return;
  msg.active = false;
  if (msg.haveHigh) msg.ok = false;  // a HIGH half without its LOW half
  BusEntry e;
  e.epochMs = msg.epochMs;
  e.ms = msg.ms;
  e.gapUs = msg.gapUs;
  e.bits = msg.bits;
  e.len = (msg.bits + 7) / 8;
  if (!e.len) e.len = 1;  // keep it a frame (len 0 means marker)
  memcpy(e.data, msg.data, e.len);
  e.crc = (msg.ok && msg.bits && msg.bits % 8 == 0) ? 1 : 0;
  if (!e.crc) watchBroken++;
  stats.frames++;
  stats.bytes += msg.bits / 8;
  if (e.crc) stats.crcOk++;
  else stats.crcBad++;
  store(e);
  Serial.println(busEntryText(e));
  digitalWrite(PIN_LED, LOW);
}

// One clean level width (bounces already removed), with its level in bit 0.
// Only a LOW can be a sync: a quiet gap of 15-100 ms between two messages (HIGH)
// has the same length.
void pulseWidth(uint32_t raw) {
  const bool high = raw & 1u;
  const uint32_t w = raw & ~1u;
  if (!high && w >= SYNC_MIN_US && w <= SYNC_MAX_US) {
    emitPulseMsg();
    msg.active = true;
    msg.ok = true;
    msg.haveHigh = false;
    msg.bits = 0;
    memset(msg.data, 0, sizeof(msg.data));
    msg.gapUs = pdPrev;
    msg.epochMs = nowEpochMs();
    msg.ms = millis();
  } else if (msg.active && w >= HALF_MIN_US && w <= HALF_MAX_US) {
    if (!msg.haveHigh) {
      msg.highUs = w;
      msg.haveHigh = true;
    } else {
      uint32_t cell = msg.highUs + w;
      if (cell + CELL_TOL_US < CELL_US || cell > CELL_US + CELL_TOL_US) msg.ok = false;
      if (msg.bits < BUS_FRAME_MAX * 8) {
        if (msg.highUs > LONG_HALF_US) msg.data[msg.bits / 8] |= 0x80 >> (msg.bits % 8);
        msg.bits++;
      } else {
        msg.ok = false;
      }
      msg.haveHigh = false;
    }
  } else {
    emitPulseMsg();  // end-of-message HIGH, idle, or something unexpected
  }
  pdPrev = w;
}

// Raw widths from the ISR. A very short width is a bounce right at a transition
// (the GPIO interrupt can merge two quick edges into one), so it joins the
// previous level instead of splitting it.
void pulseRaw(uint32_t w) {
  if (pdHave && w < GLITCH_US) {
    pdPending += w & ~1u;  // keeps the level of the first part
    return;
  }
  if (pdHave) pulseWidth(pdPending);
  pdPending = w;
  pdHave = true;
}

void pulsePoll() {
  while (pqTail != pqHead) {
    pulseRaw(pq[pqTail]);
    pqTail = (pqTail + 1) % PQ_SIZE;
  }
  // Quiet line (sync or idle): the pending width is complete, decode it now.
  uint32_t last = pulseLastUs;
  if (pdHave && micros() - last > PULSE_IDLE_US) {
    pdHave = false;
    pulseWidth(pdPending);
    if (msg.active && msg.bits) emitPulseMsg();
  }
}

}  // namespace

bool busLineIdle(uint32_t us) {
  uint32_t last = pulseLastUs;  // before micros(): an edge in between must not look like a long idle
  return pulseMode && filtLevel && !txOn && micros() - last >= us;
}

void busTxEnable(bool on) {
  if (on == txEnabled) return;
  if (on) {
    if (!txCreate()) {
      busMark("bus: transmitter could not start");
      return;  // stays disabled: busSend() refuses
    }
    bool wasHigh = digitalRead(PIN_HTR_RX);
    REG_WRITE(GPIO_OUT_W1TS_REG, 1u << PIN_HTR_TX);
    pinMode(PIN_HTR_TX, OUTPUT_OPEN_DRAIN);
    REG_WRITE(TX_ROUTE_REG, txRoute);
    delayMicroseconds(500);
    if (wasHigh && !digitalRead(PIN_HTR_RX)) {
      txRelease();
      busMark("bus: our transmitter pulls the line LOW, released");
      return;
    }
  } else {
    txRelease();  // a frame still running in the RMT no longer reaches the pin
  }
  txEnabled = on;
}

bool busTxEnabled() { return txEnabled; }
bool busTxBusy() { return txOn; }

bool busSend(uint8_t cmd) {
  if (!txEnabled || !txChan || txOn || !pulseMode || !sampleTimer) return false;
  constexpr uint32_t MS = TX_HZ / 1000;
  constexpr uint16_t SYNC = 30 * MS, LONG = 8 * MS, SHORT = 4 * MS, END = MS / 10;
  uint16_t seg[2 * TX_SYMBOLS];  // LOW, HIGH, LOW, HIGH...
  uint8_t n = 0;
  seg[n++] = SYNC;
  for (int b = 7; b >= 0; --b) {
    bool one = cmd & (1 << b);
    seg[n++] = one ? LONG : SHORT;  // HIGH half
    seg[n++] = one ? SHORT : LONG;  // LOW half
  }
  seg[n++] = END;  // HIGH; the line stays released afterwards
  for (size_t i = 0; i < TX_SYMBOLS; ++i) {
    txFrame[i].level0 = 0;
    txFrame[i].duration0 = seg[2 * i];
    txFrame[i].level1 = 1;
    txFrame[i].duration1 = seg[2 * i + 1];
  }
  rmt_transmit_config_t tx = {};
  tx.flags.eot_level = 1;
  tx.flags.queue_nonblocking = 1;
  txOn = true;
  if (rmt_transmit(txChan, txCopy, txFrame, sizeof(txFrame), &tx) != ESP_OK) txOn = false;
  return txOn;
}

uint32_t busSampleGapMaxUs(bool reset) {
  uint32_t v = isrGapMaxUs;
  if (reset) isrGapMaxUs = 0;
  return v;
}

namespace {

void pulseStart() {
  pinMode(PIN_HTR_RX, INPUT);
  pqHead = 0;
  pqTail = 0;
  pdHave = false;
  msg.active = false;
  pulseLastUs = micros();
  integ = digitalRead(PIN_HTR_RX) ? INTEG_MAX : 0;
  filtLevel = integ != 0;
  lastSampleUs = micros();
  lastChangeUs = micros();
  if (!sampleTimer) {
    sampleTimer = timerBegin(1000000);  // 1 MHz tick
    timerAttachInterrupt(sampleTimer, onSample);
    timerAlarm(sampleTimer, SAMPLE_US, true, 0);
  } else {
    timerRestart(sampleTimer);
    timerStart(sampleTimer);
  }
}

void receiverStart() {
  if (pulseMode)
    pulseStart();
  else
    uartStart();
}

void receiverStop() {
  if (pulseMode) {
    if (sampleTimer) timerStop(sampleTimer);
  } else {
    Serial1.end();
  }
}

uint8_t autoBaudTries = 0;

void maybeAutoBaud() {
  if (autoBaudDone || autoBaudTries >= 2) return;
  if (bytesAtBaud < 60 || framesAtBaud < 6 || crcOkAtBaud > 0) return;
  if (lastAutoBaudMs && millis() - lastAutoBaudMs < AUTO_BAUD_RETRY_MS) return;
  lastAutoBaudMs = millis();
  autoBaudTries++;
  busMark("auto-baud: no valid CRC yet, measuring the line");
  busDetectBaud(true);
}

}  // namespace

void busBegin(BusEntryCallback onEntry) {
  callback = onEntry;
  stats.baud = 25000;  // UART receiver only (Afterburner-style heaters)
  receiverStart();
  Serial.printf("Bus sniffer: GPIO%d, %s receiver (listen only)\n", PIN_HTR_RX,
                pulseMode ? "pulse-length" : "UART");
}

void busPoll() {
  if (pulseMode) {
    pulsePoll();
    if (millis() - watchStartMs >= 10000) {
      uint32_t noise = noiseSamples, edges = filtEdges;
      uint32_t d = noise - watchNoise0, real = (edges - watchEdges0) * INTEG_MAX;
      noisePerSec = (d > real ? d - real : 0) * 1000 / (millis() - watchStartMs);
      watchNoise0 = noise;
      watchEdges0 = edges;
      watchStartMs = millis();
      uint32_t broken = watchBroken;
      watchBroken = 0;
      if (broken >= 3 && !txEnabled && (!lastSnapMs || millis() - lastSnapMs > 600000)) {
        lastSnapMs = millis();
        lastSnapshot = busCaptureEdges(1500);  // pauses decoding for 1.5 s
        char note[96];
        snprintf(note, sizeof(note), "noise: %lu broken frames in 10 s, raw snapshot at /edges?last=1",
                 (unsigned long)broken);
        busMark(note);
      }
    }
    if (digitalRead(PIN_LED) == LOW && ringCount && millis() - ring[(ringHead + ringCount - 1) % LOG_SIZE].ms > 30)
      digitalWrite(PIN_LED, HIGH);
    return;
  }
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
  if (baud < 1200 || baud > 1000000 || txEnabled) return;
  receiverStop();
  pulseMode = false;
  stats.baud = baud;
  uartStart();
  resetBaudBookkeeping();
  char note[48];
  snprintf(note, sizeof(note), "baud set to %lu", (unsigned long)baud);
  busMark(note);
}

void busSetPulseMode(bool on) {
  if (on == pulseMode || txEnabled) return;
  receiverStop();
  pulseMode = on;
  receiverStart();
  resetBaudBookkeeping();
  busMark(on ? "receiver: pulse-length code" : "receiver: UART");
}

void busSetGapMs(uint32_t ms) {
  if (ms >= 1 && ms <= 1000) frameGapUs = ms * 1000;
}

void busDetectBaud(bool apply) {
  if (txEnabled) return;
  Serial.println("Measuring the bus baud rate for 3 s...");
  size_t edges = 0;
  uint32_t measured = measureBaud(edges);
  char note[96];
  if (!measured) {
    snprintf(note, sizeof(note), "baud measure: %u edges, not UART-like (see /edges)", (unsigned)edges);
    receiverStart();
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
    receiverStart();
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

String busLastSnapshot() { return lastSnapshot.length() ? lastSnapshot : String("No noise snapshot yet.\n"); }

String busCaptureEdges(uint32_t ms) {
  if (txEnabled) return "Not available while the ESP controls the bus (it would stop the polling).\n";
  if (ms < 100) ms = 100;
  if (ms > 10000) ms = 10000;
  bool startHigh = digitalRead(PIN_HTR_RX);
  uint32_t t0 = millis();
  size_t n = captureEdges(ms);
  uint32_t took = millis() - t0;
  receiverStart();

  String s;
  s.reserve(12000);
  s += "Edge capture on GPIO" + String(PIN_HTR_RX) + ": " + String(n) + " edges in " + String(took) +
       " ms" + (n >= MAX_EDGES ? " (buffer full)" : "") + ", line " + (startHigh ? "HIGH" : "LOW") +
       " at start, " + (digitalRead(PIN_HTR_RX) ? "HIGH" : "LOW") + " now\n";
  if (n < 2) {
    s += "No activity: the line stayed " + String(startHigh ? "HIGH (idle, or not connected)" : "LOW") + ".\n";
    return s;
  }

  // Width histogram per level, in roughly logarithmic buckets.
  static const uint32_t edgesUs[] = {5, 10, 20, 30, 45, 60, 90, 130, 200, 300, 450, 700, 1000,
                                     1500, 2200, 3300, 5000, 7500, 11000, 16000, 25000, 40000,
                                     60000, 100000, 200000, 0xFFFFFFFF};
  constexpr size_t NB = sizeof(edgesUs) / sizeof(edgesUs[0]);
  for (int lvl = 0; lvl < 2; ++lvl) {
    uint32_t cnt[NB] = {}, mn[NB], mx[NB] = {};
    uint64_t sum[NB] = {};
    for (size_t b = 0; b < NB; ++b) mn[b] = 0xFFFFFFFF;
    size_t total = 0;
    for (size_t i = 1; i < n; ++i) {  // entry 0 is the time before the first edge
      if (((edgeLog[i] & LEVEL_BIT) != 0) != (lvl == 1)) continue;
      uint32_t w = edgeWidth(i);
      size_t b = 0;
      while (w >= edgesUs[b]) b++;
      cnt[b]++;
      sum[b] += w;
      if (w < mn[b]) mn[b] = w;
      if (w > mx[b]) mx[b] = w;
      total++;
    }
    s += String("\n") + (lvl ? "HIGH" : "LOW") + " pulses: " + total + "\n";
    s += "   width range (us)     count   min    avg    max\n";
    for (size_t b = 0; b < NB; ++b) {
      if (!cnt[b]) continue;
      char line[80];
      snprintf(line, sizeof(line), "   %7lu - %-8lu %7lu %6lu %6lu %6lu\n", b ? (unsigned long)edgesUs[b - 1] : 0UL,
               (unsigned long)(edgesUs[b] == 0xFFFFFFFF ? 999999 : edgesUs[b]), (unsigned long)cnt[b],
               (unsigned long)mn[b], (unsigned long)(sum[b] / cnt[b]), (unsigned long)mx[b]);
      s += line;
    }
  }

  // Raw sequence: level letter + width in us, in time order.
  s += "\nSequence (L/H = level, width in us), first " + String(n > 600 ? 600 : n) + ":\n";
  for (size_t i = 0; i < n && i < 600; ++i) {
    s += (edgeLog[i] & LEVEL_BIT) ? 'H' : 'L';
    s += String(edgeWidth(i));
    s += (i % 12 == 11) ? '\n' : ' ';
  }
  s += "\n";
  return s;
}

BusStats busStats() {
  stats.framingErrors = isrFramingErrors;
  stats.overflows = isrOverflows;
  stats.lineHigh = digitalRead(PIN_HTR_RX);
  stats.pulseMode = pulseMode;
  stats.pulseDrops = pqDrops;
  stats.noisePerSec = noisePerSec;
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
const char *crcText(const BusEntry &e) {
  if (e.bits) return e.crc == 1 ? "ok" : "BROKEN";
  return e.crc == 1 ? "CRC ok" : e.crc == 2 ? "CRC ok (LE)" : e.crc == 0 ? "CRC BAD" : "";
}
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
  if (e.bits)
    snprintf(head, sizeof(head), "  gap %8.1f ms  %2u bits ", e.gapUs / 1000.0f, e.bits);
  else
    snprintf(head, sizeof(head), "  gap %8.1f ms  %2u B ", e.gapUs / 1000.0f, e.len);
  s += head;
  char b[4];
  for (size_t i = 0; i < e.len; ++i) {
    snprintf(b, sizeof(b), " %02X", e.data[i]);
    s += b;
  }
  s += "  ";
  s += crcText(e);
  if (e.repeat) s += "  (x" + String(e.repeat + 1) + " in a row)";
  return s;
}

String busEntryCsv(const BusEntry &e) {
  String note = e.len ? "" : String((const char *)e.data);
  note.replace(",", ";");
  return String((unsigned long long)e.epochMs) + "," + e.ms + "," + e.gapUs + "," + e.len + "," +
         (e.len ? busEntryHex(e) : "") + "," + (e.len ? String(e.crc) : "") + "," + note + "," +
         (e.bits ? String(e.bits) : "");
}
