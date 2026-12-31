// Heater bus receiver and (Phase 2) transmitter: receives the BLUE wire on GPIO3 and
// keeps the last frames in a RAM log. Two receivers:
//  - pulse (default): this Vevor heater's pulse-length code. 30 ms LOW sync, then
//    12 ms bit cells (HIGH 8 ms + LOW 4 ms = 1, HIGH 4 ms + LOW 8 ms = 0), MSB first.
//  - uart: 8N1 bytes split by idle gaps, CRC-16/MODBUS check (Afterburner-style
//    heaters), with automatic baud measurement.
#pragma once
#include <Arduino.h>

constexpr size_t BUS_FRAME_MAX = 64;

struct BusEntry {
  uint64_t epochMs = 0;  // wall-clock time (0 until NTP has synced)
  uint32_t ms = 0;       // millis() at the end of the frame
  uint32_t gapUs = 0;    // idle time before the first byte of this frame
  uint8_t len = 0;       // frame length; 0 for a marker
  int8_t crc = -1;       // UART: -1 not checked, 0 bad, 1 ok (CRC high byte first), 2 ok (low byte first)
                         // pulse: 1 = clean framing (all cells 12 ms, whole bytes), 0 = broken
  uint16_t repeat = 0;
  uint16_t bits = 0;     // pulse receiver: number of bits (data packed MSB first); 0 for UART frames   // short frame seen this many more times in a row (RAM log only)
  uint8_t data[BUS_FRAME_MAX];  // frame bytes, or the marker text
};

struct BusStats {
  uint32_t baud = 0;
  uint32_t bytes = 0;
  uint32_t frames = 0;
  uint32_t crcOk = 0;
  uint32_t crcBad = 0;
  uint32_t framingErrors = 0;
  uint32_t overflows = 0;
  bool lineHigh = true;
  bool pulseMode = true;
  uint32_t pulseDrops = 0;  // edges lost because the queue was full
  uint32_t noisePerSec = 0; // pulse mode: 100 us samples per second that disagreed with the filtered level
};

using BusEntryCallback = void (*)(const BusEntry &e);

void busBegin(BusEntryCallback onEntry);  // onEntry: every frame and marker (for MQTT)
void busPoll();                           // call often from loop()
void busSetPulseMode(bool on);            // true = pulse receiver, false = UART
void busSetBaud(uint32_t baud);           // also switches to the UART receiver
void busSetGapMs(uint32_t ms);
void busDetectBaud(bool apply);           // time the line edges for 3 s; apply = switch to the result
void busMark(const char *note);           // put a marker line into the log
void busClearLog();
// Time every edge on the RX pin for `ms` milliseconds (UART paused) and describe
// the pulse widths: shows whether the line carries UART bytes at all.
String busCaptureEdges(uint32_t ms);
String busLastSnapshot();                 // raw capture taken automatically when frames broke
BusStats busStats();

// Transmitter (Phase 2): plays one command byte as a pulse-length frame on GPIO4
// (open-drain). While enabled, baud/mode changes and edge captures are refused.
void busTxEnable(bool on);
bool busTxEnabled();
bool busTxBusy();
uint32_t busSampleGapMaxUs(bool reset);  // longest gap between two line samples since the last reset
bool busSend(uint8_t cmd);           // false if disabled or still sending
bool busLineIdle(uint32_t us);       // line HIGH and no edge for this long

// Log access, oldest first. Returns false past the end.
size_t busLogCount();
bool busLogGet(size_t i, BusEntry &out);
String busEntryText(const BusEntry &e);   // one human-readable line
String busEntryCsv(const BusEntry &e);    // one CSV line
String busEntryHex(const BusEntry &e);    // "7616..." (no spaces)
