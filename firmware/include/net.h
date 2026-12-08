// Wi-Fi, status web page and Home Assistant (MQTT discovery).
// Settings come from include/secrets.h (git-ignored, see secrets.example.h).
#pragma once
#include <Arduino.h>

struct Telemetry {
  float tempC = NAN;
  float rh = NAN;
  uint32_t busFrames = 0;
  uint32_t busErrors = 0;
};

void netBegin();                        // start Wi-Fi, mDNS, web server, MQTT
void netLoop();                         // call often from loop()
void netUpdate(const Telemetry &t);     // new values; published to MQTT every 30 s
void netPrintStatus();                  // one line per service on the USB console
