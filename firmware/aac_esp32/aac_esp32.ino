// AI Automotive Computer: ESP32 relay box firmware.
//
// Drives a relay board wired into the car's switch circuits and serves a small
// JSON API over Wi-Fi. The MCP server (../../aac) talks to this API so that any
// AI can use the car; the built-in web panel at http://aac.local/ works too.
//
// All safety rules (start sequence, timeouts, interlocks) are in logic.h and run
// here on the box, so they hold no matter which client sends the command.
//
// Board: any ESP32 dev board (ESP32-WROOM-32). No extra libraries needed.
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "config.h"
#include "panel.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "No secrets.h: using the defaults from secrets.example.h. Copy it to secrets.h and change the token."
#include "secrets.example.h"
#endif

#define FW_VERSION "1.0.0"

static const int N_CH = sizeof(CHANNELS) / sizeof(CHANNELS[0]);

static void writeRelay(int pin, bool on) {
  digitalWrite(pin, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

CarLogic car(CHANNELS, N_CH, TIMING, writeRelay);
WebServer server(80);
static float batteryFiltered = 0;

// ---- inputs -----------------------------------------------------------------

static float readBattery() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(BATTERY_ADC_PIN);
  float pinV = mv / 8000.0f;
  return pinV * (DIVIDER_TOP_OHMS + DIVIDER_BOTTOM_OHMS) / DIVIDER_BOTTOM_OHMS * BATTERY_CAL;
}

static bool inputLow(int pin) { return pin >= 0 && digitalRead(pin) == LOW; }

// ---- HTTP -------------------------------------------------------------------

static bool authorized() {
  String h = server.header("Authorization");
  if (h == String("Bearer ") + API_TOKEN) return true;
  if (server.hasArg("token") && server.arg("token") == API_TOKEN) return true;
  server.send(401, "application/json", "{\"ok\":false,\"error\":\"missing or wrong token\"}");
  return false;
}

static String jsonEscape(const char* s) {
  String out;
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') out += '\\';
    out += *s;
  }
  return out;
}

static String statusJson() {
  uint32_t now = millis();
  String j = "{\"ok\":true,\"firmware\":\"" FW_VERSION "\"";
  j += ",\"uptime_s\":" + String(now / 1000);
  j += ",\"battery_v\":" + String(car.batteryV(), 2);
  j += ",\"engine_running\":" + String(car.engineRunning() ? "true" : "false");
  j += ",\"start_phase\":\"" + String(phaseName(car.phase())) + "\"";
  j += ",\"remote_run_seconds_left\":" + String(car.runSecondsLeft(now));
  j += ",\"inhibited\":" + String(car.inhibited() ? "true" : "false");
  j += ",\"last_event\":\"" + jsonEscape(car.lastEvent()) + "\"";
  j += ",\"wifi_rssi\":" + String(WiFi.RSSI());
  j += ",\"channels\":[";
  for (int i = 0; i < car.count(); i++) {
    const Channel& c = car.channel(i);
    if (i) j += ",";
    j += "{\"name\":\"" + jsonEscape(c.name) + "\"";
    j += ",\"kind\":\"" + String(c.kind == LATCH ? "latch" : "momentary") + "\"";
    j += ",\"role\":" + String((int)c.role);
    j += ",\"max_ms\":" + String(c.maxMs);
    j += ",\"on\":" + String(car.isOn(i) ? "true" : "false");
    j += ",\"ms_left\":" + String(car.msLeft(i, now)) + "}";
  }
  j += "]}";
  return j;
}

static void reply(const Result& r) {
  String j = String("{\"ok\":") + (r.ok ? "true" : "false") + ",\"" + (r.ok ? "message" : "error") +
             "\":\"" + jsonEscape(r.message) + "\"}";
  server.send(r.ok ? 200 : 409, "application/json", j);
}

static void setupRoutes() {
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html", PANEL_HTML); });

  server.on("/api/status", HTTP_GET, [] {
    if (!authorized()) return;
    server.send(200, "application/json", statusJson());
  });

  server.on("/api/set", HTTP_POST, [] {
    if (!authorized()) return;
    String ch = server.arg("ch");
    bool on = server.arg("on") == "1" || server.arg("on") == "true";
    reply(car.set(ch.c_str(), on, millis()));
  });

  server.on("/api/pulse", HTTP_POST, [] {
    if (!authorized()) return;
    String ch = server.arg("ch");
    long ms = server.arg("ms").toInt();
    reply(car.pulse(ch.c_str(), ms > 0 ? (uint32_t)ms : 0, millis()));
  });

  server.on("/api/start", HTTP_POST, [] { if (authorized()) reply(car.start(millis())); });
  server.on("/api/stop", HTTP_POST, [] { if (authorized()) reply(car.stop()); });
  server.on("/api/keepalive", HTTP_POST, [] { if (authorized()) reply(car.keepalive(millis())); });
  server.on("/api/estop", HTTP_POST, [] {
    if (!authorized()) return;
    car.estop();
    reply({true, "all relays off"});
  });

  server.onNotFound([] { server.send(404, "application/json", "{\"ok\":false,\"error\":\"not found\"}"); });
  const char* headers[] = {"Authorization"};
  server.collectHeaders(headers, 1);
}

// ---- Wi-Fi ------------------------------------------------------------------

static void startWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Joining Wi-Fi %s", WIFI_SSID);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print('.'); }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nConnected, IP %s\n", WiFi.localIP().toString().c_str());
  } else {
    // No network in range (parked away from home): run our own access point.
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("\nNo Wi-Fi. Own access point %s, IP %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

// ---- main -------------------------------------------------------------------

void setup() {
  // Relays first, before anything else can delay: every output off.
  for (int i = 0; i < N_CH; i++) {
    pinMode(CHANNELS[i].pin, OUTPUT);
    writeRelay(CHANNELS[i].pin, false);
  }
  if (RUN_SENSE_PIN >= 0) pinMode(RUN_SENSE_PIN, INPUT_PULLUP);
  if (INHIBIT_PIN >= 0) pinMode(INHIBIT_PIN, INPUT_PULLUP);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  Serial.begin(115200);
  Serial.println("\nAI Automotive Computer " FW_VERSION);
  car.begin(millis());
  batteryFiltered = readBattery();

  startWifi();
  setupRoutes();
  server.begin();
}

void loop() {
  static uint32_t lastSense = 0;
  uint32_t now = millis();
  if (now - lastSense >= 50) {
    lastSense = now;
    batteryFiltered += (readBattery() - batteryFiltered) * 0.2f;  // smooth out alternator ripple
    car.sense(batteryFiltered, inputLow(RUN_SENSE_PIN), inputLow(INHIBIT_PIN));
  }
  car.tick(now);
  server.handleClient();
  static uint32_t lastReconnect = 0;
  if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED && now - lastReconnect > 10000) {
    lastReconnect = now;
    WiFi.reconnect();
  }
  delay(2);
}
