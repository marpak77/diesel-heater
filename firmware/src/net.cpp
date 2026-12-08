#include "net.h"

#include <ESPmDNS.h>
#include <esp_mac.h>
#include <PubSubClient.h>
#include <WebServer.h>
#include <WiFi.h>

#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif
#ifndef MQTT_USER
#define MQTT_USER ""
#endif
#ifndef MQTT_PASS
#define MQTT_PASS ""
#endif

namespace {

constexpr const char *HOSTNAME = "diesel-heater";
constexpr const char *FW_VERSION = "0.3";
// Home Assistant update interval (power save). The sensor itself is read every 30 s
// in main.cpp, so each update carries a reading at most 30 s old.
constexpr uint32_t PUBLISH_PERIOD_MS = 60000;
constexpr uint32_t MQTT_RETRY_MS = 15000;

Telemetry current;
String nodeId;       // diesel_heater_xxxx (last MAC bytes), unique per board
String stateTopic;   // <nodeId>/state
String availTopic;   // <nodeId>/status

WebServer web(80);
WiFiClient mqttNet;
PubSubClient mqtt(mqttNet);
bool servicesStarted = false;
uint32_t lastPublish = 0, lastMqttTry = 0;

bool wifiConfigured() {
#ifdef WIFI_SSID
  return strlen(WIFI_SSID) > 0;
#else
  return false;
#endif
}

bool mqttConfigured() {
#ifdef MQTT_HOST
  return strlen(MQTT_HOST) > 0;
#else
  return false;
#endif
}

String num(float v, int decimals) { return isnan(v) ? String("null") : String(v, decimals); }

String stateJson() {
  return String("{\"temperature\":") + num(current.tempC, 2) + ",\"humidity\":" + num(current.rh, 1) +
         ",\"rssi\":" + WiFi.RSSI() + ",\"bus_frames\":" + current.busFrames +
         ",\"bus_errors\":" + current.busErrors + ",\"uptime_s\":" + millis() / 1000 + "}";
}

// ---- Web page: http://diesel-heater.local/ and /json ----
void handleRoot() {
  String s = "<!DOCTYPE html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
             "<title>Diesel Heater</title><body style='font-family:sans-serif'>"
             "<h2>Diesel Heater (Phase 1, listen only)</h2><table>";
  s += "<tr><td>Temperature</td><td>" + num(current.tempC, 2) + " &deg;C</td></tr>";
  s += "<tr><td>Humidity</td><td>" + num(current.rh, 1) + " %</td></tr>";
  s += "<tr><td>Bus frames</td><td>" + String(current.busFrames) + "</td></tr>";
  s += "<tr><td>Bus errors</td><td>" + String(current.busErrors) + "</td></tr>";
  s += "<tr><td>Wi-Fi RSSI</td><td>" + String(WiFi.RSSI()) + " dBm</td></tr>";
  s += "<tr><td>MQTT</td><td>" + String(mqtt.connected() ? "connected" : "not connected") +
       " (state " + String(mqtt.state()) + ")</td></tr>";
  s += "<tr><td>Node id</td><td>" + nodeId + "</td></tr>";
  s += "</table><p><a href=/json>JSON</a></p>";
  web.send(200, "text/html", s);
}

void startServices() {
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  web.on("/", handleRoot);
  web.on("/json", [] { web.send(200, "application/json", stateJson()); });
  web.begin();
  Serial.printf("Web: http://%s.local/ or http://%s/\n", HOSTNAME,
                WiFi.localIP().toString().c_str());
  servicesStarted = true;
}

// ---- Home Assistant MQTT discovery ----
void publishDiscovery(const char *key, const char *name, const char *unit, const char *devClass,
                      const char *stateClass, const char *valueTpl, bool diagnostic) {
  String topic = String("homeassistant/sensor/") + nodeId + "/" + key + "/config";
  String p = "{";
  p += "\"name\":\"" + String(name) + "\",";
  p += "\"unique_id\":\"" + nodeId + "_" + key + "\",";
  p += "\"state_topic\":\"" + stateTopic + "\",";
  p += "\"value_template\":\"" + String(valueTpl) + "\",";
  p += "\"availability_topic\":\"" + availTopic + "\",";
  if (unit) p += "\"unit_of_measurement\":\"" + String(unit) + "\",";
  if (devClass) p += "\"device_class\":\"" + String(devClass) + "\",";
  if (stateClass) p += "\"state_class\":\"" + String(stateClass) + "\",";
  if (diagnostic) p += "\"entity_category\":\"diagnostic\",";
  p += "\"device\":{\"identifiers\":[\"" + nodeId + "\"],\"name\":\"Diesel Heater\","
       "\"manufacturer\":\"DIY\",\"model\":\"ESP32-C3 Super Mini + Vevor heater\","
       "\"sw_version\":\"" + String(FW_VERSION) + "\","
       "\"configuration_url\":\"http://" + WiFi.localIP().toString() + "/\"}";
  p += "}";
  mqtt.publish(topic.c_str(), p.c_str(), true);
}

void publishState() {
  if (!mqtt.connected()) return;
  mqtt.publish(stateTopic.c_str(), stateJson().c_str(), true);
  lastPublish = millis();
}

void mqttConnect() {
#ifdef MQTT_HOST
  lastMqttTry = millis();
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  bool ok = strlen(MQTT_USER)
                ? mqtt.connect(nodeId.c_str(), MQTT_USER, MQTT_PASS, availTopic.c_str(), 0, true, "offline")
                : mqtt.connect(nodeId.c_str(), availTopic.c_str(), 0, true, "offline");
  if (!ok) {
    Serial.printf("MQTT: cannot connect to %s:%d (state %d), retry in %lu s\n", MQTT_HOST, MQTT_PORT,
                  mqtt.state(), (unsigned long)(MQTT_RETRY_MS / 1000));
    return;
  }
  Serial.printf("MQTT: connected to %s:%d\n", MQTT_HOST, MQTT_PORT);
  publishDiscovery("temperature", "Temperature", "°C", "temperature", "measurement",
                   "{{ value_json.temperature }}", false);
  publishDiscovery("humidity", "Humidity", "%", "humidity", "measurement",
                   "{{ value_json.humidity }}", false);
  publishDiscovery("rssi", "Wi-Fi signal", "dBm", "signal_strength", "measurement",
                   "{{ value_json.rssi }}", true);
  publishDiscovery("bus_frames", "Bus frames", nullptr, nullptr, "total_increasing",
                   "{{ value_json.bus_frames }}", true);
  publishDiscovery("bus_errors", "Bus errors", nullptr, nullptr, "total_increasing",
                   "{{ value_json.bus_errors }}", true);
  mqtt.publish(availTopic.c_str(), "online", true);
  publishState();
#endif
}

}  // namespace

void netBegin() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);  // from eFuse; WiFi.macAddress() is 0 before Wi-Fi starts
  char id[32];
  snprintf(id, sizeof(id), "diesel_heater_%02x%02x", mac[4], mac[5]);
  nodeId = id;
  stateTopic = nodeId + "/state";
  availTopic = nodeId + "/status";
  Serial.printf("Node id: %s (MQTT client id and topic prefix)\n", nodeId.c_str());

  if (!wifiConfigured()) {
    Serial.println("Wi-Fi: off (no WIFI_SSID in include/secrets.h)");
    return;
  }
#ifdef WIFI_SSID
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);

  // List the 2.4 GHz networks the ESP can see (the C3 has no 5 GHz radio).
  int n = WiFi.scanNetworks();
  Serial.printf("Wi-Fi scan: %d networks\n", n);
  for (int i = 0; i < n && i < 12; ++i)
    Serial.printf("  %-24s ch %2ld  %4ld dBm  auth %d%s\n", WiFi.SSID(i).c_str(),
                  (long)WiFi.channel(i), (long)WiFi.RSSI(i), (int)WiFi.encryptionType(i),
                  WiFi.SSID(i) == WIFI_SSID ? "  <-- ours" : "");
  WiFi.scanDelete();

  WiFi.onEvent(
      [](WiFiEvent_t, WiFiEventInfo_t info) {
        Serial.printf("Wi-Fi: disconnect reason %d\n", info.wifi_sta_disconnected.reason);
      },
      ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  // Super Mini boards have a poorly matched antenna: full TX power often fails to connect.
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  // Power save: the radio sleeps between router beacons and wakes for traffic.
  // The connection stays up, so MQTT and the web page keep working (with ~0.1-0.3 s more latency).
  WiFi.setSleep(WIFI_PS_MAX_MODEM);
  Serial.printf("Wi-Fi: connecting to \"%s\"...\n", WIFI_SSID);
#endif
  mqttNet.setConnectionTimeout(1000);  // keep loop() stalls short if the broker is unreachable
  mqtt.setBufferSize(1024);            // discovery messages are ~600 bytes
  mqtt.setSocketTimeout(2);
}

void netLoop() {
  if (!wifiConfigured()) return;

  static wl_status_t last = WL_IDLE_STATUS;
  wl_status_t st = WiFi.status();
  if (st != last) {
    last = st;
    if (st == WL_CONNECTED) {
      Serial.printf("Wi-Fi: connected, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(),
                    WiFi.RSSI());
      if (!servicesStarted) startServices();
      lastMqttTry = 0;  // try MQTT right away
    } else if (st == WL_NO_SSID_AVAIL) {
      Serial.println("Wi-Fi: SSID not found (the ESP32-C3 needs a 2.4 GHz network)");
    } else if (st == WL_CONNECT_FAILED) {
      Serial.println("Wi-Fi: connection failed (wrong password?)");
    } else if (st == WL_DISCONNECTED || st == WL_CONNECTION_LOST) {
      Serial.println("Wi-Fi: disconnected, retrying");
    }
  }
  if (st != WL_CONNECTED) return;

  web.handleClient();

  if (!mqttConfigured()) return;
  if (!mqtt.connected()) {
    if (lastMqttTry == 0 || millis() - lastMqttTry >= MQTT_RETRY_MS) mqttConnect();
    return;
  }
  mqtt.loop();
  if (millis() - lastPublish >= PUBLISH_PERIOD_MS) publishState();
}

void netUpdate(const Telemetry &t) {
  current = t;
}

void netPrintStatus() {
  if (!wifiConfigured()) return;
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("Wi-Fi: %s, RSSI %d dBm | MQTT: %s\n", WiFi.localIP().toString().c_str(),
                  WiFi.RSSI(),
                  !mqttConfigured() ? "off" : mqtt.connected() ? "connected" : "not connected");
  else
    Serial.println("Wi-Fi: not connected");
}
