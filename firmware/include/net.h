// Wi-Fi, web pages, OTA updates and Home Assistant (MQTT discovery + raw bus log).
// Settings come from include/secrets.h (git-ignored, see secrets.example.h).
#pragma once
#include <Arduino.h>

#include "bus.h"

struct Telemetry {
  float tempC = NAN;
  float rh = NAN;
};

void netBegin();                             // start Wi-Fi; services start once connected
void netLoop();                              // call often from loop()
void netUpdate(const Telemetry &t);          // latest sensor values (published every 60 s)
void netPublishBusEntry(const BusEntry &e);  // every bus frame and marker -> MQTT <node>/bus
void netPrintStatus();
bool netMqttConnected();                       // one line on the USB console
