// ESP Diesel Heater, Phase 1 test firmware: listen only.
//
// - Reads the AHT10 (temperature, humidity).
// - Joins Wi-Fi if include/secrets.h exists (see secrets.example.h).
// - Sniffs the heater's BLUE wire on GPIO3 (UART1 RX only, TX never configured)
//   and prints every burst of bytes as hex, split by idle gaps.
//
// USB console commands (115200, end with Enter):
//   h          help
//   d          detect the bus baud rate from pulse widths (3 s)
//   b <baud>   set the sniffer baud rate (default 25000)
//   g <ms>     set the idle gap that ends a frame (default 2 ms)
//   s          print status now
//   i          I2C scan (finds the AHT10, also tries SDA/SCL swapped)

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>

#include "aht10.h"
#include "pins.h"

#if __has_include("secrets.h")
#include "secrets.h"
#define HAVE_WIFI 1
#else
#define HAVE_WIFI 0
#endif

namespace {

constexpr uint32_t STATUS_PERIOD_MS = 10000;
constexpr size_t FRAME_MAX = 256;

Aht10 aht(Wire);
float lastTemp = NAN, lastRh = NAN;

uint32_t busBaud = 25000;
uint32_t frameGapUs = 2000;

uint8_t frame[FRAME_MAX];
size_t frameLen = 0;
uint32_t lastByteUs = 0;
uint32_t lastFrameMs = 0;

uint32_t totalBytes = 0, totalFrames = 0;
uint32_t frameErrors = 0, overflowErrors = 0, breaks = 0;  // updated from the UART event task

void onBusError(hardwareSerial_error_t err) {
  switch (err) {
    case UART_FRAME_ERROR: frameErrors++; break;
    case UART_BUFFER_FULL_ERROR:
    case UART_FIFO_OVF_ERROR: overflowErrors++; break;
    case UART_BREAK_ERROR: breaks++; break;
    default: break;
  }
}

void busStart() {
  Serial1.setRxBufferSize(2048);
  Serial1.onReceiveError(onBusError);
  Serial1.begin(busBaud, SERIAL_8N1, PIN_HTR_RX, -1);  // RX only
  Serial1.setRxFIFOFull(1);  // hand over every byte at once, for accurate gap timing
  frameLen = 0;
  Serial.printf("Bus sniffer: GPIO%d, %lu baud 8N1, frame gap %lu us\n", PIN_HTR_RX,
                (unsigned long)busBaud, (unsigned long)frameGapUs);
}

void printFrame() {
  uint32_t now = millis();
  Serial.printf("RX %3u B  +%5lu ms:", (unsigned)frameLen,
                (unsigned long)(lastFrameMs ? now - lastFrameMs : 0));
  for (size_t i = 0; i < frameLen; ++i) Serial.printf(" %02X", frame[i]);
  Serial.println();
  lastFrameMs = now;
  totalFrames++;
  frameLen = 0;
  digitalWrite(PIN_LED, LOW);  // short blink per frame
}

void busPoll() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    uint32_t now = micros();
    if (frameLen && now - lastByteUs > frameGapUs) printFrame();
    if (frameLen < FRAME_MAX) frame[frameLen++] = b;
    lastByteUs = now;
    totalBytes++;
  }
  if (frameLen && micros() - lastByteUs > frameGapUs) printFrame();
  if (digitalRead(PIN_LED) == LOW && millis() - lastFrameMs > 30) digitalWrite(PIN_LED, HIGH);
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

void detectBaud() {
  Serial.println("Detecting baud rate for 3 s (the bus must be active)...");
  Serial1.end();
  pinMode(PIN_HTR_RX, INPUT);  // U3 has its own 10k pull-up
  widthCount = 0;
  lastEdgeUs = micros();
  attachInterrupt(PIN_HTR_RX, onEdge, CHANGE);
  delay(3000);
  detachInterrupt(PIN_HTR_RX);
  size_t n = widthCount;
  int idle = digitalRead(PIN_HTR_RX);

  if (n < 20) {
    Serial.printf("Only %u edges, line level %s. Bus silent or not connected.\n", (unsigned)n,
                  idle ? "HIGH" : "LOW");
  } else {
    // Smallest width that appears at least 5 times (within +-15 %) = one bit.
    uint32_t best = 0;
    for (size_t i = 1; i < n; ++i) {
      uint32_t w = widths[i];
      if (w < 3 || (best && w >= best)) continue;
      size_t similar = 0;
      for (size_t j = 1; j < n; ++j)
        if (widths[j] * 100 >= w * 85 && widths[j] * 100 <= w * 115) similar++;
      if (similar >= 5) best = w;
    }
    if (!best) {
      Serial.printf("%u edges, but no consistent bit width found.\n", (unsigned)n);
    } else {
      uint64_t sum = 0;
      size_t cnt = 0;
      for (size_t j = 1; j < n; ++j)
        if (widths[j] * 100 >= best * 85 && widths[j] * 100 <= best * 115) {
          sum += widths[j];
          cnt++;
        }
      float bitUs = (float)sum / cnt;
      Serial.printf("%u edges, bit time %.1f us -> about %.0f baud (idle %s)\n", (unsigned)n, bitUs,
                    1e6f / bitUs, idle ? "HIGH" : "LOW");
      Serial.println("Set it with:  b <baud>");
    }
  }
  busStart();
}

// ---- Wi-Fi ----
void wifiStart() {
#if HAVE_WIFI
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("diesel-heater");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Wi-Fi: connecting to \"%s\"...\n", WIFI_SSID);
#else
  Serial.println("Wi-Fi: off (no include/secrets.h)");
#endif
}

void wifiPoll() {
#if HAVE_WIFI
  static wl_status_t last = WL_IDLE_STATUS;
  wl_status_t st = WiFi.status();
  if (st == last) return;
  last = st;
  if (st == WL_CONNECTED)
    Serial.printf("Wi-Fi: connected, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(),
                  WiFi.RSSI());
  else if (st == WL_DISCONNECTED || st == WL_CONNECTION_LOST)
    Serial.println("Wi-Fi: disconnected, retrying");
  else if (st == WL_NO_SSID_AVAIL)
    Serial.println("Wi-Fi: SSID not found");
#endif
}

// ---- I2C scan (wiring check) ----
int scanBus() {
  int found = 0;
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X%s\n", a, a == 0x38 ? " (AHT10)" : "");
      found++;
    }
  }
  return found;
}

void i2cScan() {
  Serial.printf("I2C scan, SDA=GPIO%d SCL=GPIO%d:\n", PIN_I2C_SDA, PIN_I2C_SCL);
  if (scanBus()) return;
  Serial.println("  nothing. Trying with SDA and SCL swapped...");
  Wire.end();
  Wire.begin(PIN_I2C_SCL, PIN_I2C_SDA);
  if (scanBus())
    Serial.println("  -> found only with swapped pins: swap the SDA and SCL wires.");
  else
    Serial.println("  nothing either. Check AHT10 VIN (3V3) and GND, and the I2C wires.");
  Wire.end();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
}

// ---- AHT10 raw diagnostic ----
void ahtDiag() {
  auto cmd = [](std::initializer_list<uint8_t> bytes) {
    Wire.beginTransmission(0x38);
    for (uint8_t b : bytes) Wire.write(b);
    return (int)Wire.endTransmission();
  };
  auto status = []() {
    int n = Wire.requestFrom((uint8_t)0x38, (uint8_t)1);
    return n == 1 ? Wire.read() : -1;
  };
  Serial.println("AHT diag 2: measure only, poll status every 10 ms");
  Serial.printf("  status: %d\n", status());
  Serial.printf("  measure -> %d\n", cmd({0xAC, 0x33, 0x00}));
  for (int i = 0; i < 15; ++i) {
    delay(10);
    Serial.printf("  %3d ms status %d\n", 10 * (i + 1), status());
  }
  {
    int n = Wire.requestFrom((uint8_t)0x38, (uint8_t)6);
    Serial.printf("  read 6 -> got %d:", n);
    while (Wire.available()) Serial.printf(" %02X", Wire.read());
    Serial.println();
  }
  Serial.printf("AHT diag: status before: %d\n", status());
  Serial.printf("  soft reset 0xBA -> %d\n", cmd({0xBA}));
  delay(20);
  Serial.printf("  status: %d\n", status());
  Serial.printf("  init 0xE1 08 00 -> %d\n", cmd({0xE1, 0x08, 0x00}));
  delay(10);
  Serial.printf("  status: %d\n", status());
  Serial.printf("  init 0xBE 08 00 (AHT20 style) -> %d\n", cmd({0xBE, 0x08, 0x00}));
  delay(10);
  Serial.printf("  status: %d\n", status());
  Serial.printf("  measure 0xAC 33 00 -> %d\n", cmd({0xAC, 0x33, 0x00}));
  for (int i = 0; i < 8; ++i) {
    delay(30);
    int len = (i % 2) ? 7 : 6;
    int n = Wire.requestFrom((uint8_t)0x38, (uint8_t)len);
    Serial.printf("  t=%3d ms read %d -> got %d:", 30 * (i + 1), len, n);
    while (Wire.available()) Serial.printf(" %02X", Wire.read());
    Serial.println();
  }
  for (int i = 0; i < 4; ++i) Serial.printf("  status: %d\n", status());
}

// ---- Status and console ----
void printStatus() {
  if (!aht.present()) aht.begin();  // retry, e.g. after fixing a loose wire
  if (aht.present() && aht.read(lastTemp, lastRh))
    Serial.printf("AHT10: %.2f C, %.1f %%RH\n", lastTemp, lastRh);
  else
    Serial.println("AHT10: not responding (check VIN=3V3, GND, SCL=GPIO6, SDA=GPIO7)");

  Serial.printf("Bus: %lu bytes, %lu frames, framing errors %lu, overflows %lu, breaks %lu, "
                "line %s\n",
                (unsigned long)totalBytes, (unsigned long)totalFrames,
                (unsigned long)frameErrors, (unsigned long)overflowErrors, (unsigned long)breaks,
                digitalRead(PIN_HTR_RX) ? "HIGH" : "LOW");
#if HAVE_WIFI
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("Wi-Fi: %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  else
    Serial.println("Wi-Fi: not connected");
#endif
}

void printHelp() {
  Serial.println("Commands: h help | s status | i I2C scan | d detect baud | b <baud> | g <ms> frame gap");
}

void consolePoll() {
  static char line[32];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\r' && c != '\n') {
      if (len < sizeof(line) - 1) line[len++] = c;
      continue;
    }
    if (!len) continue;
    line[len] = 0;
    len = 0;
    long arg = atol(line + 1);
    switch (line[0]) {
      case 'h': printHelp(); break;
      case 'd': detectBaud(); break;
      case 's': printStatus(); break;
      case 'i': i2cScan(); break;
      case 'a': ahtDiag(); break;
      case 'b':
        if (arg >= 1200 && arg <= 1000000) {
          busBaud = arg;
          Serial1.end();
          busStart();
        } else {
          Serial.println("Usage: b <baud>, e.g. b 25000");
        }
        break;
      case 'g':
        if (arg >= 1 && arg <= 1000) {
          frameGapUs = arg * 1000;
          Serial.printf("Frame gap %ld ms\n", arg);
        } else {
          Serial.println("Usage: g <ms>, e.g. g 2");
        }
        break;
      default: printHelp(); break;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);  // wait briefly for the USB console

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);  // off
  pinMode(PIN_HTR_TX, INPUT);   // Phase 1: TX stays high-impedance

  Serial.println("\n=== ESP Diesel Heater: Phase 1, listen only ===");

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (aht.begin())
    Serial.println("AHT10: OK");
  else if (aht.present())
    Serial.println("AHT10: answers, but not calibrated");
  else
    Serial.println("AHT10: not found at 0x38");
  i2cScan();

  wifiStart();
  busStart();
  printHelp();
  printStatus();
}

void loop() {
  static uint32_t lastStatus = 0;
  busPoll();
  wifiPoll();
  consolePoll();
  if (millis() - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = millis();
    printStatus();
  }
}
