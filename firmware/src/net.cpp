#include "net.h"

#include "control.h"
#include "heater.h"
#include "wifi_link.h"

#include <ESPmDNS.h>
#include <HTTPUpdateServer.h>
#include <PubSubClient.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <time.h>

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
constexpr const char *FW_VERSION = "0.15";
constexpr const char *TIMEZONE = "CET-1CEST,M3.5.0,M10.5.0/3";  // Poland
// Home Assistant update interval (power save). The sensor itself is read every 30 s
// in main.cpp, so each update carries a reading at most 30 s old.
constexpr uint32_t PUBLISH_PERIOD_MS = 60000;
constexpr uint32_t MQTT_RETRY_MS = 15000;
// Modem sleep makes incoming connections slow. Any web request switches sleep off
// for this long, so the log pages and OTA uploads are quick.
constexpr uint32_t AWAKE_AFTER_WEB_MS = 10 * 60 * 1000;

Telemetry current;
String nodeId;      // diesel_heater_xxxx (last MAC bytes), unique per board
String stateTopic;  // <nodeId>/state  sensor values, retained
String availTopic;  // <nodeId>/status online/offline, retained
String busTopic;    // <nodeId>/bus    every frame and marker (JSON), not retained
String cmdTopic;    // <nodeId>/cmd    commands: "mark <text>", "baud <n>", "detect", "clear"
String haBeatTopic; // <nodeId>/ha_heartbeat  from HA every minute, not retained (safety stop without it)
uint32_t lastHaBeatMs = 0;
String heaterTopic; // <nodeId>/heater decoded heater state (JSON), retained, on change + every 60 s
                    // <nodeId>/heater/{power,level,fan,control}/set: commands from HA

WebServer web(80);
HTTPUpdateServer updater;
WiFiClient mqttNet;
PubSubClient mqtt(mqttNet);
bool servicesStarted = false;
uint32_t lastPublish = 0, lastMqttTry = 0, lastHeaterPublish = 0;
constexpr uint32_t HEATER_MIN_GAP_MS = 1000;  // at most one heater update a second

// Frames without a valid CRC are not sent to MQTT one by one (line noise can be
// 50+ per second); a summary goes out every 10 s instead. "mqtt all" sends everything.
constexpr uint32_t SKIPPED_SUMMARY_MS = 10000;
// What goes to <node>/bus (the RAM log on the ESP always keeps everything):
//  changes (default): markers, every command except the routine polls, each reply
//    whose value changed (case temperature: by >= 2 C), plus one full cycle a minute
//  valid: every message with clean framing / CRC;  all: also the broken ones
enum class BusPublish { Changes, Valid, All };
BusPublish busPublish = BusPublish::Changes;
constexpr uint32_t FULL_CYCLE_MS = 60000;
constexpr float TEMP_DEADBAND_C = 2.0f;

// Case temperature from the 10-bit NTC value in a 9xxx reply (docs/protocol.md).
float caseTempC(uint16_t reply) {
  int raw = reply & 0x3FF;
  if (raw <= 0 || raw >= 1023) return raw >= 1023 ? 999.0f : -99.0f;
  return 4055.85f / (logf(1023.0f / raw - 1.0f) + 12.0813f) - 273.15f;
}
uint8_t lastCmd = 0;
bool lastCmdSent = true;
BusEntry lastCmdEntry;
uint16_t lastReply[256];
bool haveReply[256];
uint32_t lastFullCycleMs = 0;
bool fullCycle = false;
bool publishAllFrames = false;  // BusPublish::All
uint32_t skippedFrames = 0, skippedBytes = 0, lastSkippedSummary = 0;
String skippedLastHex;
uint32_t lastWebMs = 0;
bool sleeping = false;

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

void setPowerSave(bool on) {
  if (on == sleeping) return;
  WiFi.setSleep(on ? WIFI_PS_MAX_MODEM : WIFI_PS_NONE);
  sleeping = on;
}

String num(float v, int decimals) { return isnan(v) ? String("null") : String(v, decimals); }

String stateJson() {
  BusStats b = busStats();
  return String("{\"temperature\":") + num(current.tempC, 2) + ",\"humidity\":" + num(current.rh, 1) +
         ",\"rssi\":" + WiFi.RSSI() + ",\"bus_frames\":" + b.frames + ",\"bus_crc_ok\":" + b.crcOk +
         ",\"bus_errors\":" + (b.crcBad + b.framingErrors) + ",\"bus_baud\":" + (b.pulseMode ? 0 : b.baud) + ",\"bus_mode\":\"" + (b.pulseMode ? "pulse" : "uart") + "\",\"bus_noise\":" + b.noisePerSec +
         ",\"ha_silent_s\":" + netHaSilentMs() / 1000 + ",\"uptime_s\":" + millis() / 1000 + linkJson() + ",\"sample_gap_max_us\":" + busSampleGapMaxUs(false) + "}";
}

void runCommand(String cmd) {
  cmd.trim();
  if (cmd.startsWith("mark")) {
    String note = cmd.substring(4);
    note.trim();
    busMark(note.length() ? note.c_str() : "mark");
  } else if (cmd.startsWith("baud")) {
    busSetBaud(cmd.substring(4).toInt());
  } else if (cmd == "detect") {
    busDetectBaud(true);
  } else if (cmd == "clear") {
    busClearLog();
  } else if (cmd == "control on" || cmd == "control off") {
    controlEnable(cmd == "control on");
  } else if (cmd == "power on" || cmd == "power off") {
    busMark(("cmd: " + controlPower(cmd == "power on")).c_str());
  } else if (cmd.startsWith("level ")) {
    String a = cmd.substring(6);
    a.trim();
    a.toUpperCase();
    busMark(("cmd: " + (a == "UP" ? controlLevelStep(1) : a == "DOWN" ? controlLevelStep(-1) : controlLevel(a.toInt()))).c_str());
  } else if (cmd == "fan on" || cmd == "fan off") {
    busMark(("cmd: " + controlFan(cmd == "fan on")).c_str());
  } else if (cmd.startsWith("poll pause ")) {
    busMark(("cmd: " + controlPause(cmd.substring(11).toInt())).c_str());
  } else if (cmd.startsWith("wifi test ")) {
    busMark(("cmd: " + linkTest(cmd.substring(10).toInt())).c_str());
  } else if (cmd.startsWith("send ")) {
    long v = strtol(cmd.substring(5).c_str(), nullptr, 16);
    busMark(("cmd: " + (v > 0 && v < 256 ? controlSendRaw((uint8_t)v) : String("ignored: send <hex byte>"))).c_str());
  } else if (cmd == "mode pulse" || cmd == "mode uart") {
    busSetPulseMode(cmd == "mode pulse");
  } else if (cmd == "mqtt all" || cmd == "mqtt crc" || cmd == "mqtt valid" || cmd == "mqtt changes") {
    busPublish = cmd == "mqtt all" ? BusPublish::All : cmd == "mqtt changes" ? BusPublish::Changes : BusPublish::Valid;
    publishAllFrames = busPublish == BusPublish::All;
    memset(haveReply, 0, sizeof(haveReply));
    busMark(busPublish == BusPublish::All     ? "MQTT: every frame"
            : busPublish == BusPublish::Valid ? "MQTT: every valid frame + 10 s summary of broken ones"
                                              : "MQTT: changes + one full cycle a minute");
  }
}

// ---- Web pages ----
void handleRoot() {
  BusStats b = busStats();
  String s = "<!DOCTYPE html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
             "<title>Diesel Heater</title><body style='font-family:sans-serif;max-width:46em'>"
             "<h2>Diesel Heater</h2><table>";
  const HeaterState &h = heaterState();
  s += "<tr><td>Heater</td><td><b>" + String(h.state) + "</b> " + h.phase + " " + h.mode +
       (h.level ? " level " + String(h.level) : String("")) + ", case " + num(h.caseTempC, 1) + " &deg;C, " +
       (h.volts ? String(h.volts) + " V" : String("? V")) + (h.fault ? ", fault " + String(h.fault) : String("")) +
       " (bus master: " + h.master + ", control: " + controlStatus() + ")</td></tr>";
  s += "<tr><td>Temperature</td><td>" + num(current.tempC, 2) + " &deg;C</td></tr>";
  s += "<tr><td>Humidity</td><td>" + num(current.rh, 1) + " %</td></tr>";
  s += "<tr><td>Bus</td><td>" + (b.pulseMode ? String("pulse-length code") : String(b.baud) + " baud UART") +
       ", line " + (b.lineHigh ? "HIGH" : "LOW") + "</td></tr>";
  s += "<tr><td>Frames</td><td>" + String(b.frames) + " (valid " + b.crcOk + ", broken " + b.crcBad +
       "), framing errors " + b.framingErrors + "</td></tr>";
  s += "<tr><td>Wi-Fi</td><td>" + String(WiFi.RSSI()) + " dBm, node " + WiFi.BSSIDstr() + "</td></tr>";
  s += "<tr><td>MQTT</td><td>" + String(mqtt.connected() ? "connected" : "not connected") + "</td></tr>";
  s += "<tr><td>Firmware</td><td>" + String(FW_VERSION) + ", node " + nodeId + "</td></tr></table>";
  s += "<h3>Marker</h3><form action=/mark><input name=note size=40 placeholder='e.g. heater ON, set 20 C'>"
       " <button>Add to log</button></form>";
  s += "<p><a href=/frames>Frame log</a> &middot; <a href=/frames.csv>CSV</a> &middot; "
       "<a href=/json>JSON</a> &middot; <a href=/detect>Measure baud</a> &middot; <a href=/edges>Pulse timing</a> &middot; "
       "<a href=/update>Firmware update</a></p>";
  web.send(200, "text/html", s);
}

void sendLog(bool csv) {
  size_t n = busLogCount();
  size_t from = 0;
  if (web.hasArg("n")) {
    size_t want = web.arg("n").toInt();
    if (want < n) from = n - want;
  }
  web.setContentLength(CONTENT_LENGTH_UNKNOWN);
  web.send(200, csv ? "text/csv" : "text/plain; charset=utf-8", "");
  web.sendContent(csv ? "epoch_ms,uptime_ms,gap_us,len,hex,crc,note,bits\n"
                      : "Bus log, oldest first (UART: ok = CRC-16/MODBUS matches; pulse: ok = clean 12 ms bit cells)\n");
  BusEntry e;
  String chunk;
  for (size_t i = from; i < n && busLogGet(i, e); ++i) {
    chunk += csv ? busEntryCsv(e) : busEntryText(e);
    chunk += "\n";
    if (chunk.length() > 1400) {
      web.sendContent(chunk);
      chunk = "";
    }
  }
  if (chunk.length()) web.sendContent(chunk);
  web.sendContent("");
}

void startServices() {
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  configTzTime(TIMEZONE, "pool.ntp.org", "time.google.com");

  web.addMiddleware([](WebServer &, Middleware::Callback next) {
    lastWebMs = millis();
    setPowerSave(false);
    return next();
  });
  web.on("/", handleRoot);
  web.on("/json", [] { web.send(200, "application/json", stateJson()); });
  web.on("/heater", [] { web.send(200, "application/json", heaterJson()); });
  web.on("/frames", [] { sendLog(false); });
  web.on("/frames.csv", [] { sendLog(true); });
  web.on("/mark", [] {
    runCommand("mark " + web.arg("note"));
    web.sendHeader("Location", "/");
    web.send(303);
  });
  web.on("/detect", [] {
    busDetectBaud(true);
    web.sendHeader("Location", "/frames?n=20");
    web.send(303);
  });
  web.on("/edges", [] {
    if (web.hasArg("last")) {
      web.send(200, "text/plain; charset=utf-8", busLastSnapshot());
      return;
    }
    uint32_t ms = web.hasArg("ms") ? web.arg("ms").toInt() : 2000;
    web.send(200, "text/plain; charset=utf-8", busCaptureEdges(ms));
  });
  // Firmware upload from a browser or curl (user/password = the MQTT login).
  updater.setup(&web, "/update", MQTT_USER, MQTT_PASS);
  web.begin();
  Serial.printf("Web: http://%s/ (frames: /frames, OTA: /update)\n", WiFi.localIP().toString().c_str());
  servicesStarted = true;
}

// ---- Home Assistant MQTT discovery ----
// srcTopic: nullptr = <node>/state; extra: more JSON members, each ending with ","
void publishDiscovery(const char *key, const char *name, const char *unit, const char *devClass,
                      const char *stateClass, const char *valueTpl, bool diagnostic,
                      const String *srcTopic = nullptr, const char *extra = "") {
  String topic = String("homeassistant/sensor/") + nodeId + "/" + key + "/config";
  String p = "{";
  p += "\"name\":\"" + String(name) + "\",";
  p += "\"unique_id\":\"" + nodeId + "_" + key + "\",";
  p += "\"state_topic\":\"" + (srcTopic ? *srcTopic : stateTopic) + "\",";
  p += extra;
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

// Any HA component (switch, number, button...). body: its own members, each ending with ",".
void publishEntity(const char *component, const char *key, const char *name, const String &body,
                   const char *category = nullptr) {
  String topic = String("homeassistant/") + component + "/" + nodeId + "/" + key + "/config";
  String p = "{\"name\":\"" + String(name) + "\",\"unique_id\":\"" + nodeId + "_" + key + "\"," + body +
             "\"availability_topic\":\"" + availTopic + "\",";
  if (category) p += "\"entity_category\":\"" + String(category) + "\",";
  p += "\"device\":{\"identifiers\":[\"" + nodeId + "\"]}}";  // full device info comes with the sensors
  mqtt.publish(topic.c_str(), p.c_str(), true);
}

void publishState() {
  if (!mqtt.connected()) return;
  mqtt.publish(stateTopic.c_str(), stateJson().c_str(), true);
  lastPublish = millis();
}

void onMqttMessage(char *topic, byte *payload, unsigned int len) {
  if (haBeatTopic == topic) {  // our own clock counts, not the time in the payload
    lastHaBeatMs = millis();
    return;
  }
  String cmd;
  for (unsigned int i = 0; i < len; ++i) cmd += (char)payload[i];
  if (cmdTopic == topic) {
    runCommand(cmd);
    return;
  }
  String t = topic;
  if (!t.startsWith(heaterTopic + "/") || !t.endsWith("/set")) return;
  String what = t.substring(heaterTopic.length() + 1, t.length() - 4);
  cmd.trim();
  cmd.toUpperCase();
  bool on = cmd == "ON";
  if (what == "control") runCommand(on ? "control on" : "control off");
  else if (what == "power") runCommand(on ? "power on" : "power off");
  else if (what == "fan") runCommand(on ? "fan on" : "fan off");
  else if (what == "level") runCommand("level " + cmd);
  lastHeaterPublish = 0;  // show the result quickly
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
  publishDiscovery("bus_crc_ok", "Bus frames valid", nullptr, nullptr, "total_increasing",
                   "{{ value_json.bus_crc_ok }}", true);
  publishDiscovery("bus_errors", "Bus errors", nullptr, nullptr, "total_increasing",
                   "{{ value_json.bus_errors }}", true);
  publishDiscovery("bus_baud", "Bus baud rate", "Bd", nullptr, nullptr,
                   "{{ value_json.bus_baud }}", true);
  publishDiscovery("bus_noise", "Bus noise", "1/s", nullptr, "measurement",
                   "{{ value_json.bus_noise | default(0) }}", true);
  publishDiscovery("wifi_reconnects", "Wi-Fi reconnects", nullptr, nullptr, "total_increasing",
                   "{{ value_json.wifi_reconnects }}", true);
  publishDiscovery("wifi_last_disconnect", "Wi-Fi last disconnect", nullptr, nullptr, nullptr,
                   "{{ value_json.wifi_last_disconnect }}", true);
  publishDiscovery("wifi_last_outage", "Wi-Fi last outage", "s", "duration", nullptr,
                   "{{ value_json.wifi_last_outage_s }}", true);
  publishDiscovery("wifi_bssid", "Wi-Fi node", nullptr, nullptr, nullptr, "{{ value_json.wifi_bssid }}", true);
  publishDiscovery("reset_reason", "Reset reason", nullptr, nullptr, nullptr, "{{ value_json.reset_reason }}", true);
  publishDiscovery("uptime", "Uptime", "s", "duration", "measurement", "{{ value_json.uptime_s }}", true);
  // Heater, decoded from the bus (stage 1: listen only)
  String stateExtra = "\"options\":[\"standby\",\"starting\",\"running\",\"stopping\",\"fan_only\","
                      "\"fault\",\"no_reply\",\"unknown\"],\"json_attributes_topic\":\"" + heaterTopic + "\",";
  publishDiscovery("heater_state", "State", nullptr, "enum", nullptr, "{{ value_json.state }}", false, &heaterTopic,
                   stateExtra.c_str());
  publishDiscovery("heater_level", "Level", nullptr, nullptr, nullptr, "{{ value_json.level }}", false, &heaterTopic);
  publishDiscovery("heater_case_temp", "Case temperature", "°C", "temperature", "measurement",
                   "{{ value_json.case_temp }}", false, &heaterTopic);
  publishDiscovery("heater_voltage", "Supply voltage", "V", "voltage", "measurement", "{{ value_json.voltage }}",
                   false, &heaterTopic);
  publishDiscovery("heater_fault", "Fault", nullptr, nullptr, nullptr, "{{ value_json.fault }}", false,
                   &heaterTopic);
  publishDiscovery("heater_status_word", "Status word", nullptr, nullptr, nullptr, "{{ value_json.status }}", true,
                   &heaterTopic);
  publishDiscovery("heater_bus_master", "Bus master", nullptr, nullptr, nullptr, "{{ value_json.master }}", true,
                   &heaterTopic);
  publishDiscovery("heater_control_status", "Control status", nullptr, nullptr, nullptr,
                   "{{ value_json.control_status }}", true, &heaterTopic);
  publishDiscovery("heater_last_cmd", "Last command", nullptr, nullptr, nullptr,
                   "{{ value_json.last_cmd }}", true, &heaterTopic);
  publishDiscovery("heater_stop_reason", "Safety stop", nullptr, nullptr, nullptr,
                   "{{ value_json.stop_reason | default('none', true) }}", true, &heaterTopic);
  // Commands (stage 2). They do nothing unless Control is on and the ESP is the bus master.
  String st = "\"state_topic\":\"" + heaterTopic + "\",";
  publishEntity("switch", "heater_power", "Power",
                st + "\"command_topic\":\"" + heaterTopic + "/power/set\","
                     "\"value_template\":\"{{ 'ON' if value_json.state in ['starting','running'] else 'OFF' }}\","
                     "\"icon\":\"mdi:fire\",");
  publishEntity("number", "heater_level_setting", "Level setting",
                st + "\"command_topic\":\"" + heaterTopic + "/level/set\","
                     "\"value_template\":\"{{ value_json.level }}\",\"min\":1,\"max\":6,\"step\":1,"
                     "\"mode\":\"slider\",\"icon\":\"mdi:speedometer\",");
  publishEntity("button", "heater_level_up", "Level up",
                "\"command_topic\":\"" + heaterTopic + "/level/set\",\"payload_press\":\"UP\","
                "\"icon\":\"mdi:chevron-up\",");
  publishEntity("button", "heater_level_down", "Level down",
                "\"command_topic\":\"" + heaterTopic + "/level/set\",\"payload_press\":\"DOWN\","
                "\"icon\":\"mdi:chevron-down\",");
  publishEntity("switch", "heater_fan_only", "Fan only",
                st + "\"command_topic\":\"" + heaterTopic + "/fan/set\","
                     "\"value_template\":\"{{ 'ON' if value_json.state == 'fan_only' else 'OFF' }}\","
                     "\"icon\":\"mdi:fan\",");
  publishEntity("switch", "heater_control", "Control",
                st + "\"command_topic\":\"" + heaterTopic + "/control/set\","
                     "\"value_template\":\"{{ 'ON' if value_json.control else 'OFF' }}\","
                     "\"icon\":\"mdi:remote\",",
                "config");
  mqtt.subscribe(cmdTopic.c_str());
  mqtt.subscribe(haBeatTopic.c_str());
  mqtt.subscribe((heaterTopic + "/+/set").c_str());
  mqtt.publish(availTopic.c_str(), "online", true);
  publishState();
  lastHeaterPublish = 0;  // send the heater state right away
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
  busTopic = nodeId + "/bus";
  cmdTopic = nodeId + "/cmd";
  heaterTopic = nodeId + "/heater";
  haBeatTopic = nodeId + "/ha_heartbeat";
  Serial.printf("Node id: %s (MQTT client id and topic prefix)\n", nodeId.c_str());

  if (!wifiConfigured()) {
    Serial.println("Wi-Fi: off (no WIFI_SSID in include/secrets.h)");
    return;
  }
  linkBegin(HOSTNAME);
  mqttNet.setConnectionTimeout(1000);  // keep loop() stalls short if the broker is unreachable
  mqtt.setBufferSize(1024);            // discovery messages are ~600 bytes
  mqtt.setSocketTimeout(2);
  mqtt.setCallback(onMqttMessage);
}

void netLoop() {
  if (!wifiConfigured()) return;

  bool fresh = linkLoop();
  if (!linkUp()) {
    if (mqttNet.connected()) mqttNet.stop();  // writing to a dead socket would stall loop()
    linkMqttAlive(false);
    setPowerSave(false);  // sleeping without a link disturbs the bus timing
    return;
  }
  if (fresh) {
    Serial.printf("Wi-Fi: connected, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    if (!servicesStarted) startServices();
    lastMqttTry = 0;  // try MQTT right away
  }

  web.handleClient();
  // Power save: the radio sleeps between router beacons and wakes for traffic.
  if (!sleeping && (!lastWebMs || millis() - lastWebMs > AWAKE_AFTER_WEB_MS)) setPowerSave(true);

  if (!mqttConfigured()) return;
  bool mqttUp = mqtt.connected();
  linkMqttAlive(mqttUp);
  if (!mqttUp) {
    // The link task has just reached the broker, so connecting does not stall loop().
    if (!linkBrokerAnswers()) return;
    if (lastMqttTry == 0 || millis() - lastMqttTry >= MQTT_RETRY_MS) mqttConnect();
    return;
  }
  mqtt.loop();
  if (millis() - lastPublish >= PUBLISH_PERIOD_MS) publishState();
  if (lastHeaterPublish == 0 || millis() - lastHeaterPublish >= PUBLISH_PERIOD_MS ||
      (millis() - lastHeaterPublish >= HEATER_MIN_GAP_MS && heaterTakeChange())) {
    heaterTakeChange();
    mqtt.publish(heaterTopic.c_str(), heaterJson().c_str(), true);
    lastHeaterPublish = millis() | 1;
  }
  if (skippedFrames && millis() - lastSkippedSummary >= SKIPPED_SUMMARY_MS) {
    lastSkippedSummary = millis();
    timeval tv;
    gettimeofday(&tv, nullptr);
    uint64_t t = tv.tv_sec > 1700000000 ? (uint64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000 : 0;
    String p = String("{\"t\":") + (unsigned long long)t + ",\"up_ms\":" + millis() +
               ",\"skipped\":" + skippedFrames + ",\"skipped_bytes\":" + skippedBytes +
               ",\"last_hex\":\"" + skippedLastHex.substring(0, 64) + "\"}";
    mqtt.publish(busTopic.c_str(), p.c_str(), false);
    skippedFrames = skippedBytes = 0;
  }
}

void netUpdate(const Telemetry &t) { current = t; }

void publishBusJson(const BusEntry &e) {
  String p = String("{\"t\":") + (unsigned long long)e.epochMs + ",\"up_ms\":" + e.ms;
  if (e.len) {
    p += String(",\"gap_us\":") + e.gapUs + ",\"len\":" + e.len + ",\"hex\":\"" + busEntryHex(e) +
         "\",\"crc\":" + e.crc;
    if (e.bits) p += String(",\"bits\":") + e.bits;
  } else {
    String note = (const char *)e.data;
    note.replace("\"", "'");
    p += ",\"mark\":\"" + note + "\"";
  }
  p += "}";
  mqtt.publish(busTopic.c_str(), p.c_str(), false);
}

bool isRoutinePoll(uint8_t cmd) { return cmd == 0xB6 || cmd == 0xBE || cmd == 0xBD || cmd == 0x70; }

void netPublishBusEntry(const BusEntry &e) {
  if (!linkUp() || !mqtt.connected()) return;
  if (e.len && e.crc <= 0 && !publishAllFrames) {
    skippedFrames++;
    skippedBytes += e.len;
    skippedLastHex = busEntryHex(e);
    return;
  }
  if (busPublish != BusPublish::Changes || !e.len || e.bits == 0) {
    publishBusJson(e);  // markers, UART frames and the other modes: as before
    return;
  }
  if (e.bits == 8) {  // command
    lastCmd = e.data[0];
    if (lastCmd == 0xB6 && millis() - lastFullCycleMs >= FULL_CYCLE_MS) {
      fullCycle = true;  // until the next B6
      lastFullCycleMs = millis();
    } else if (lastCmd == 0xB6) {
      fullCycle = false;
    }
    lastCmdEntry = e;
    lastCmdSent = fullCycle || !isRoutinePoll(lastCmd);
    if (lastCmdSent) publishBusJson(e);
    return;
  }
  // reply: publish when it differs from the last one to the same command
  uint16_t v = e.len >= 2 ? (e.data[0] << 8) | e.data[1] : e.data[0];
  bool changed = !haveReply[lastCmd];
  if (!changed) {
    uint16_t old = lastReply[lastCmd];
    if ((v >> 12) == 0x9 && (old >> 12) == 0x9)
      changed = fabsf(caseTempC(v) - caseTempC(old)) >= TEMP_DEADBAND_C;
    else
      changed = v != old;
  }
  if (!(changed || fullCycle || !isRoutinePoll(lastCmd))) return;
  if (!lastCmdSent) {
    publishBusJson(lastCmdEntry);  // keep the command in front of its reply
    lastCmdSent = true;
  }
  publishBusJson(e);
  lastReply[lastCmd] = v;
  haveReply[lastCmd] = true;
}

uint32_t netHaSilentMs() { return millis() - lastHaBeatMs; }

void netPrintStatus() {
  if (!wifiConfigured()) return;
  if (linkUp())
    Serial.printf("Wi-Fi: %s, RSSI %d dBm | MQTT: %s\n", WiFi.localIP().toString().c_str(),
                  WiFi.RSSI(),
                  !mqttConfigured() ? "off" : mqtt.connected() ? "connected" : "not connected");
  else
    Serial.println("Wi-Fi: not connected");
}
