// Heater bus sniffer (Phase 1, listen only): receives the BLUE wire on GPIO3,
// splits the byte stream into frames, checks CRC-16/MODBUS on 24-byte frames,
// keeps the last frames in a RAM log and finds the baud rate by itself.
#pragma once
#include <Arduino.h>

constexpr size_t BUS_FRAME_MAX = 64;

struct BusEntry {
  uint64_t epochMs = 0;  // wall-clock time (0 until NTP has synced)
  uint32_t ms = 0;       // millis() at the end of the frame
  uint32_t gapUs = 0;    // idle time before the first byte of this frame
  uint8_t len = 0;       // frame length; 0 for a marker
  int8_t crc = -1;       // -1 not checked, 0 bad, 1 ok (CRC high byte first), 2 ok (low byte first)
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
};

using BusEntryCallback = void (*)(const BusEntry &e);

void busBegin(BusEntryCallback onEntry);  // onEntry: every frame and marker (for MQTT)
void busPoll();                           // call often from loop()
void busSetBaud(uint32_t baud);
void busSetGapMs(uint32_t ms);
void busDetectBaud(bool apply);           // time the line edges for 3 s; apply = switch to the result
void busMark(const char *note);           // put a marker line into the log
void busClearLog();
BusStats busStats();

// Log access, oldest first. Returns false past the end.
size_t busLogCount();
bool busLogGet(size_t i, BusEntry &out);
String busEntryText(const BusEntry &e);   // one human-readable line
String busEntryCsv(const BusEntry &e);    // one CSV line
String busEntryHex(const BusEntry &e);    // "7616..." (no spaces)
