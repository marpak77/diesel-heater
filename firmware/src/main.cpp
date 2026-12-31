// ESP Diesel Heater firmware 0.14: heater state for HA, and (Phase 2) control of the heater.
//
// - Reads the AHT10 (temperature, humidity) every 30 s.
// - Sniffs the heater's BLUE wire on GPIO3 (UART1 RX only, TX never configured):
//   frames are split by idle gaps, CRC-checked, kept in a RAM log, sent to MQTT
//   and printed here. The baud rate is checked and corrected by itself (bus.cpp).
// - Wi-Fi, Home Assistant (MQTT discovery), web page and OTA updates: net.cpp.
// - Wi-Fi reconnects, in a task of its own: wifi_link.cpp.
// - heater.cpp decodes the bus into the heater state (MQTT <node>/heater, web /heater).
// - control.cpp: the ESP as bus master, only when Control is on, the panel is gone
//   and our frames read back (docs/phase2-control.md).
//
// USB console commands (115200, end with Enter):
//   h          help
//   s          status now
//   m <text>   put a marker into the frame log (e.g. "m heater on")
//   d          measure the bus baud rate (3 s) and switch to it
//   b <baud>   set the sniffer baud rate (default 25000)
//   g <ms>     set the idle gap that ends a frame (default 2 ms)
//   i          I2C scan (finds the AHT10, also tries SDA/SCL swapped)

#include <Arduino.h>
#include <Wire.h>

#include "aht10.h"
#include "bus.h"
#include "control.h"
#include "heater.h"
#include "net.h"
#include "pins.h"

namespace {

// Read the AHT10 every 30 s: the thermostat (Phase 2) works on this reading.
// Home Assistant gets the latest value once a minute (PUBLISH_PERIOD_MS in net.cpp).
constexpr uint32_t STATUS_PERIOD_MS = 30000;

Aht10 aht(Wire);
float lastTemp = NAN, lastRh = NAN;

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

// ---- Status ----
void readSensorAndReport() {
  if (!aht.present()) aht.begin();  // retry, e.g. after fixing a loose wire
  if (aht.present() && aht.read(lastTemp, lastRh))
    Serial.printf("AHT10: %.2f C, %.1f %%RH\n", lastTemp, lastRh);
  else {
    lastTemp = lastRh = NAN;  // no stale reading: the control failsafe must see the sensor fail
    Serial.println("AHT10: not responding (check VIN=3V3, GND, SCL=GPIO6, SDA=GPIO7)");
  }

  BusStats b = busStats();
  Serial.printf("Bus: %lu baud, %lu bytes, %lu frames (CRC ok %lu, bad %lu), framing errors %lu, "
                "overflows %lu, line %s\n",
                (unsigned long)b.baud, (unsigned long)b.bytes, (unsigned long)b.frames,
                (unsigned long)b.crcOk, (unsigned long)b.crcBad, (unsigned long)b.framingErrors,
                (unsigned long)b.overflows, b.lineHigh ? "HIGH" : "LOW");
  netPrintStatus();

  Telemetry t;
  t.tempC = lastTemp;
  t.rh = lastRh;
  netUpdate(t);
}

void printHelp() {
  Serial.println("Commands: h help | s status | m <text> marker | d measure baud | b <baud> | "
                 "g <ms> frame gap | e <ms> pulse timing | p 1/0 pulse/UART receiver | i I2C scan");
}

void consolePoll() {
  static char line[64];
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
    const char *rest = line + 1;
    while (*rest == ' ') rest++;
    long arg = atol(rest);
    switch (line[0]) {
      case 'h': printHelp(); break;
      case 's': readSensorAndReport(); break;
      case 'i': i2cScan(); break;
      case 'm': busMark(*rest ? rest : "mark"); break;
      case 'd': busDetectBaud(true); break;
      case 'b': busSetBaud(arg); break;
      case 'g': busSetGapMs(arg); break;
      case 'p': busSetPulseMode(arg != 0); break;
      case 'e': Serial.print(busCaptureEdges(arg ? arg : 2000)); break;
      default: printHelp(); break;
    }
  }
}

}  // namespace

void setup() {
  // Power save: 80 MHz is the lowest clock Wi-Fi supports and plenty for this job.
  // (Automatic light sleep is not compiled into the Arduino core, and would drop UART bytes anyway.)
  setCpuFrequencyMhz(80);
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);  // wait briefly for the USB console

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);  // off
  pinMode(PIN_HTR_TX, INPUT);   // high impedance until control.cpp enables the transmitter

  Serial.println("\n=== ESP Diesel Heater ===");

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (aht.begin())
    Serial.println("AHT10: OK");
  else
    Serial.println("AHT10: not found at 0x38");

  netBegin();
  controlBegin();  // TX stays off unless Control was switched on before
  busBegin([](const BusEntry &e) {
    heaterOnFrame(e, controlOnFrame(e));
    netPublishBusEntry(e);
  });
  printHelp();
  readSensorAndReport();
}

void loop() {
  static uint32_t lastStatus = 0;
  busPoll();
  heaterLoop();
  controlLoop(lastTemp, netHaSilentMs());
  netLoop();
  consolePoll();
  if (millis() - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = millis();
    readSensorAndReport();
  }
}
