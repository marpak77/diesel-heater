// Copy this file to secrets.h (same folder) and fill it in.
// secrets.h is git-ignored. Without it the firmware runs with Wi-Fi off.
#pragma once

// Wi-Fi: the ESP32-C3 only does 2.4 GHz.
#define WIFI_SSID "your-ssid"
#define WIFI_PASS "your-wifi-password"

// Home Assistant MQTT broker (Mosquitto add-on). Leave MQTT_HOST "" to disable MQTT.
#define MQTT_HOST "192.168.1.10"
#define MQTT_PORT 1883
#define MQTT_USER "mqtt-user"      // a Home Assistant user (Settings > People > Users)
#define MQTT_PASS "mqtt-password"
