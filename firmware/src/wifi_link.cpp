#include "wifi_link.h"

#include <WiFi.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>

#include "bus.h"
#include "control.h"
#include "heater.h"

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif

namespace {

// All limits below count from the last proof that the network really answers (live MQTT
// session, or the broker or the router answering a TCP connection), not from the
// association: the driver can believe it is connected while nothing gets through.
constexpr uint32_t SILENT_LOST_MS = 2 * 60 * 1000;     // "connected", but nobody answers
constexpr uint32_t DRIVER_RESTART_MS = 5 * 60 * 1000;  // and every 5 min after that
constexpr uint32_t REBOOT_MS = 15 * 60 * 1000;         // only in standby
constexpr uint32_t REBOOT_AGAIN_MS = 60 * 60 * 1000;   // after a reboot that did not help
constexpr uint32_t STANDBY_HOLD_MS = 60 * 1000;        // standby this long before a reboot
constexpr uint32_t RETRY_MIN_MS = 5000, RETRY_MAX_MS = 60000;
constexpr uint32_t ATTEMPT_MS = 20000;                 // scan + join + DHCP
constexpr uint32_t PROOF_GRACE_MS = 30000;             // a new link gets this long to prove itself
constexpr uint32_t PROBE_MS = 5000, PROBE_TIMEOUT_MS = 1500;
constexpr uint32_t BROKER_FRESH_MS = 3 * PROBE_MS;
constexpr uint8_t REASON_NO_ANSWER = 255;              // ours: associated, but nobody answered
constexpr const char *TEST_SSID = "link-test-no-such-net";

// Survives ESP.restart(), so the cause of an outage is still known after the reboot.
struct RtcData {
  uint32_t magic, reboots, rebootsInRow;
  uint8_t lostReason;
  bool linkReboot;
};
constexpr uint32_t RTC_MAGIC = 0x4C494E4B;
RTC_NOINIT_ATTR RtcData rtc;
bool bootedByLink = false;

// Written by the link task or the Wi-Fi event task, read by loop().
volatile uint32_t lastProofMs = 0, brokerOkMs = 0;
volatile uint32_t reconnects = 0, lastOutageS = 0, outageTries = 0, driverRestarts = 0;
volatile uint32_t lostSeq = 0, backSeq = 0, restartSeq = 0;
volatile uint8_t lostReason = 0, retryReason = 0, eventReason = 0;
volatile bool attemptFailed = false, mqttAlive = false;
volatile uint32_t testUntilMs = 0;  // 0 = no simulated outage

// Read the shared time first: millis() taken before it could be the smaller one.
uint32_t since(const volatile uint32_t &t) {
  uint32_t then = t;
  return millis() - then;
}

const char *reasonName(uint8_t r) {
  if (!r) return "none";
  if (r == REASON_NO_ANSWER) return "NO_ANSWER";
  return WiFi.STA.disconnectReasonName((wifi_err_reason_t)r);
}

const char *resetReasonName() {
  if (bootedByLink) return "wifi_reboot";
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power_on";
    case ESP_RST_EXT: return "reset_pin";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_USB: return "usb";
    default: return "other";
  }
}

#ifdef WIFI_SSID

bool testing() {
  uint32_t until = testUntilMs;
  if (until && (int32_t)(millis() - until) >= 0) testUntilMs = until = 0;
  return until != 0;
}

// Does anything answer at this address? A refused connection is an answer too.
bool tcpAnswers(IPAddress ip, uint16_t port, bool &open) {
  open = false;
  int s = lwip_socket(AF_INET, SOCK_STREAM, 0);
  if (s < 0) return false;
  lwip_fcntl(s, F_SETFL, lwip_fcntl(s, F_GETFL, 0) | O_NONBLOCK);
  sockaddr_in to = {};
  to.sin_family = AF_INET;
  to.sin_port = htons(port);
  to.sin_addr.s_addr = (uint32_t)ip;
  int err = lwip_connect(s, (sockaddr *)&to, sizeof(to)) == 0 ? 0 : errno;
  if (err == EINPROGRESS) {
    fd_set w, x;
    FD_ZERO(&w);
    FD_SET(s, &w);
    x = w;
    timeval tv = {PROBE_TIMEOUT_MS / 1000, (PROBE_TIMEOUT_MS % 1000) * 1000};
    err = ETIMEDOUT;
    if (lwip_select(s + 1, nullptr, &w, &x, &tv) > 0) {
      socklen_t len = sizeof(err);
      if (lwip_getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &len) != 0) err = ETIMEDOUT;
    }
  }
  lwip_close(s);
  open = err == 0;
  return err == 0 || err == ECONNREFUSED || err == ECONNRESET;
}

bool networkAnswers() {
  bool open = false;
#ifdef MQTT_HOST
  IPAddress broker;
  if (strlen(MQTT_HOST) && WiFi.hostByName(MQTT_HOST, broker) == 1) {
    bool answers = tcpAnswers(broker, MQTT_PORT, open);
    if (open) brokerOkMs = millis() | 1;
    if (answers) return true;
  }
#endif
  // Broker down is not a Wi-Fi fault: ask the router (DNS port) before giving up the link.
  return tcpAnswers(WiFi.gatewayIP(), 53, open);
}

void attempt(bool restartDriver) {
  // Let the running poll cycle end; the next one waits until the radio is done.
  controlHold(true);
  for (uint32_t t0 = millis(); !controlHeld() && millis() - t0 < 3000;) delay(20);
  outageTries = outageTries + 1;
  WiFi.disconnect(false, false, 1000);
  delay(200);
  if (restartDriver) {
    driverRestarts = driverRestarts + 1;
    restartSeq = restartSeq + 1;
    esp_wifi_stop();
    delay(500);
    esp_wifi_start();
    WiFi.STA.waitStatusBits(ESP_NETIF_STARTED_BIT, 2000);
  }
#ifdef STATIC_IP
  {
    IPAddress ip, gw, mask, dns;
    ip.fromString(STATIC_IP);
    gw.fromString(STATIC_GATEWAY);
    mask.fromString(STATIC_MASK);
    dns.fromString(STATIC_DNS);
    WiFi.config(ip, gw, mask, dns);  // fixed address instead of DHCP
  }
#endif
  attemptFailed = false;
  // No BSSID or channel given: every attempt scans all channels and takes the strongest node.
  WiFi.begin(testing() ? TEST_SSID : WIFI_SSID, WIFI_PASS);
  // Super Mini boards have a poorly matched antenna: full TX power often fails to connect.
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  uint32_t t0 = millis();
  while (!WiFi.STA.hasIP() && !attemptFailed && millis() - t0 < ATTEMPT_MS) delay(100);
  if (!WiFi.STA.hasIP()) {
    retryReason = eventReason;
    WiFi.disconnect(false, false, 1000);  // radio idle until the next try
  }
  controlHold(false);
}

void linkTask(void *) {
  bool wasUp = false;      // link state at the last look
  bool proven = false;     // the current link has answered
  bool outage = false;     // lost after having worked
  uint32_t upSinceMs = 0, lastProbeMs = 0, lastTryMs = 0, waitMs = 0, lastDriverMs = millis();

  auto lost = [&](uint8_t reason) {
    if (proven) {
      outage = true;
      outageTries = 0;
      lostReason = reason ? reason : (uint8_t)WIFI_REASON_UNSPECIFIED;
      lostSeq = lostSeq + 1;
      waitMs = 0;  // first retry at once, then with back-off
      lastDriverMs = lastProofMs;
    }
    wasUp = proven = false;
    brokerOkMs = 0;
  };

  for (;;) {
    if (WiFi.STA.hasIP()) {
      if (!wasUp) {
        wasUp = true;
        upSinceMs = millis();
        lastProbeMs = upSinceMs - PROBE_MS;
      }
      bool answers = proven && mqttAlive;
      if (!answers && millis() - lastProbeMs >= PROBE_MS) {
        answers = networkAnswers();
        lastProbeMs = millis();
      }
      if (testing()) {
        lost(REASON_NO_ANSWER);
        WiFi.disconnect(false, false, 1000);
      } else if (answers) {
        if (!proven && outage) {
          lastOutageS = since(lastProofMs) / 1000;
          reconnects = reconnects + 1;
          backSeq = backSeq + 1;
          outage = false;
        }
        lastProofMs = millis();
        if (!proven) {
          proven = true;
          waitMs = 0;
          rtc.rebootsInRow = 0;
        }
      } else if (since(lastProofMs) >= SILENT_LOST_MS && millis() - upSinceMs >= PROOF_GRACE_MS) {
        lost(REASON_NO_ANSWER);
        WiFi.disconnect(false, false, 1000);
      }
    } else {
      if (wasUp) lost(eventReason);
      if (millis() - lastTryMs >= waitMs) {
        bool driver = since(lastProofMs) >= DRIVER_RESTART_MS && millis() - lastDriverMs >= DRIVER_RESTART_MS;
        if (driver) lastDriverMs = millis();
        attempt(driver);
        lastTryMs = millis();
        waitMs = waitMs ? min(waitMs * 2, RETRY_MAX_MS) : RETRY_MIN_MS;
      }
    }
    delay(200);
  }
}

#endif  // WIFI_SSID

}  // namespace

void linkBegin(const char *hostname) {
  if (rtc.magic != RTC_MAGIC) rtc = {RTC_MAGIC, 0, 0, 0, false};  // power-on: random contents
  bootedByLink = rtc.linkReboot && esp_reset_reason() == ESP_RST_SW;
  rtc.linkReboot = false;
  lostReason = rtc.lostReason;
  rtc.lostReason = 0;
  lastProofMs = millis();
#ifdef WIFI_SSID
  WiFi.persistent(false);         // settings come from secrets.h; no flash writes on retries
  WiFi.setAutoReconnect(false);   // the core gives up on some reasons; linkTask never does
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  // Without a link, modem sleep switches the radio off and on, which disturbs the bus.
  // net.cpp turns it on once connected.
  WiFi.setSleep(WIFI_PS_NONE);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(hostname);
  WiFi.onEvent(
      [](WiFiEvent_t, WiFiEventInfo_t info) {
        uint8_t r = info.wifi_sta_disconnected.reason;
        eventReason = r;
        if (r != WIFI_REASON_ASSOC_LEAVE) attemptFailed = true;  // that one is our own disconnect
      },
      ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  Serial.printf("Wi-Fi: connecting to \"%s\"...\n", WIFI_SSID);
  xTaskCreate(linkTask, "wifi_link", 6144, nullptr, 1, nullptr);
#endif
}

bool linkUp() { return WiFi.STA.hasIP(); }

bool linkLoop() {
  static uint32_t seenLost = 0, seenBack = 0, seenRestart = 0, standbySinceMs = 0;
  static bool wasUp = false;
  char note[96];
  if (seenLost != lostSeq) {
    seenLost = lostSeq;
    busSampleGapMaxUs(true);
    snprintf(note, sizeof(note), "wifi: link lost (%s), reconnecting", reasonName(lostReason));
    busMark(note);
  }
  if (seenRestart != restartSeq) {
    seenRestart = restartSeq;
    busMark("wifi: driver restarted");
  }
  if (seenBack != backSeq) {
    seenBack = backSeq;
    snprintf(note, sizeof(note), "wifi: back after %lu s, %lu tries, sample gap max %lu us",
             (unsigned long)lastOutageS, (unsigned long)outageTries, (unsigned long)busSampleGapMaxUs(false));
    busMark(note);
  }

  // Last resort. Never while the heater starts, burns or cools down, or its state is unknown.
  uint32_t now = millis();
  if (strcmp(heaterState().state, "standby")) standbySinceMs = 0;
  else if (!standbySinceMs) standbySinceMs = now | 1;
  uint32_t limit = rtc.rebootsInRow ? REBOOT_AGAIN_MS : REBOOT_MS;
  if (since(lastProofMs) >= limit && standbySinceMs && since(standbySinceMs) >= STANDBY_HOLD_MS) {
    busMark("wifi: no network, rebooting (heater in standby)");
    rtc.reboots++;
    rtc.rebootsInRow++;
    rtc.lostReason = lostReason;
    rtc.linkReboot = true;
    delay(100);
    ESP.restart();
  }

  bool up = linkUp();
  bool fresh = up && !wasUp;
  wasUp = up;
  return fresh;
}

void linkMqttAlive(bool alive) { mqttAlive = alive; }

bool linkBrokerAnswers() { return brokerOkMs && since(brokerOkMs) < BROKER_FRESH_MS; }

String linkJson() {
  return String(",\"wifi_reconnects\":") + reconnects + ",\"wifi_last_disconnect\":\"" + reasonName(lostReason) +
         "\",\"wifi_retry_reason\":\"" + reasonName(retryReason) + "\",\"wifi_last_outage_s\":" + lastOutageS +
         ",\"wifi_driver_restarts\":" + driverRestarts + ",\"wifi_reboots\":" + rtc.reboots + ",\"wifi_bssid\":\"" +
         WiFi.BSSIDstr() + "\",\"wifi_channel\":" + WiFi.channel() + ",\"reset_reason\":\"" + resetReasonName() + "\"";
}

String linkTest(uint32_t seconds) {
  if (strcmp(heaterState().state, "standby")) return "ignored: wifi test only in standby";
  if (seconds < 10 || seconds > 1800) return "ignored: wifi test 10..1800 s";
  testUntilMs = (millis() + seconds * 1000) | 1;
  return "simulating a Wi-Fi outage for " + String(seconds) + " s";
}
