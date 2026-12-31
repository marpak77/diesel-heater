// Keeps the Wi-Fi link alive in its own task, so scans, retries and driver restarts
// never stall loop() and the heater polling (docs/phase2-control.md, "Wi-Fi link").
#pragma once
#include <Arduino.h>

void linkBegin(const char *hostname);  // start Wi-Fi and the link task
bool linkUp();                         // associated and with an IP address
bool linkLoop();                       // from loop(): log marks, last-resort reboot; true once per new link
void linkMqttAlive(bool alive);        // from loop(): a live MQTT session proves the link
bool linkBrokerAnswers();              // the broker accepted a TCP connection seconds ago
String linkJson();                     // members for <node>/state, each starting with ","
String linkTest(uint32_t seconds);     // simulate an outage (standby only)
