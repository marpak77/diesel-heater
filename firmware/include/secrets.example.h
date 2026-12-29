// Copy this file to secrets.h (same folder) and fill it in.
// secrets.h is git-ignored. Without it the firmware runs with Wi-Fi off.
#pragma once

// Wi-Fi: the ESP32-C3 only does 2.4 GHz.
#define WIFI_SSID "your-ssid"
#define WIFI_PASS "your-wifi-password"

// Optional fixed IP address instead of DHCP (all four lines, or none).
// #define STATIC_IP      "192.168.1.14"
// #define STATIC_GATEWAY "192.168.1.1"
// #define STATIC_MASK    "255.255.255.0"
// #define STATIC_DNS     "192.168.1.1"

// Home Assistant MQTT broker (Mosquitto add-on). Leave MQTT_HOST "" to disable MQTT.
#define MQTT_HOST "192.168.1.10"
#define MQTT_PORT 1883
#define MQTT_USER "mqtt-user"      // a Home Assistant user (Settings > People > Users)
#define MQTT_PASS "mqtt-password"

// Optional: default target of tools/ota_upload.py (otherwise diesel-heater.local)
// #define OTA_HOST "192.168.1.14"
