// AI Automotive Computer: ESP32 relay box firmware.
//
// Drives a relay board wired into the car's switch circuits and serves a small
// JSON API over Wi-Fi. The MCP server (../../aac) talks to this API so that any
// AI can use the car; the built-in web panel at http://aac.local/ works too.
//
// All safety rules (start sequence, timeouts, interlocks) are in logic.h and run
// here on the box, so they hold no matter which client sends the command.
//
// CAN bus: the ESP32's built-in controller plus a 3.3 V transceiver. CAN rules
// (listen-only by default, allow-lists, rate limit, ISO-TP) are in can_logic.h.
//
// Board: any ESP32 dev board (ESP32-WROOM-32). No extra libraries needed.
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include "config.h"
#include "panel.h"
#include "can_bus.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "No secrets.h: using the defaults from secrets.example.h. Copy it to secrets.h and change the token."
#include "secrets.example.h"
#endif

#define FW_VERSION "1.1.0"

static const int N_CH = sizeof(CHANNELS) / sizeof(CHANNELS[0]);

static void writeRelay(int pin, bool on) {
  digitalWrite(pin, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

CarLogic car(CHANNELS, N_CH, TIMING, writeRelay);
static const CanPolicy CAN_POLICY = {CAN_TX_ENABLED, CAN_OBD_ENABLED, CAN_MAX_FRAMES_PER_SEC,
                                     CAN_RAW_TX_ALLOW, CAN_RAW_TX_ALLOW_COUNT, TIMING.movingMph};
CanCore can(CAN_ACTIONS, CAN_ACTION_COUNT, CAN_SPEED, CAN_POLICY, canbus::sendFrame);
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
  j += ",\"speed_mph\":" + (can.speedKnown(now) ? String(can.speedMph(), 1) : String("null"));
  j += ",\"can\":\"" + String(canbus::stateName()) + "\"";
  j += ",\"can_actions\":[";
  for (int i = 0; i < can.actionCount(); i++) {
    if (i) j += ",";
    j += "{\"name\":\"" + jsonEscape(can.actionAt(i).name) + "\",\"role\":" + String((int)can.actionAt(i).role) + "}";
  }
  j += "]";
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

// ---- CAN helpers ------------------------------------------------------------

static String hex2(uint8_t b) {
  const char* d = "0123456789ABCDEF";
  String s;
  s += d[b >> 4];
  s += d[b & 15];
  return s;
}

static String hexId(uint32_t id, bool ext) {
  char buf[12];
  snprintf(buf, sizeof(buf), ext ? "%08X" : "%03X", (unsigned)id);
  return String(buf);
}

static String hexData(const uint8_t* d, int n) {
  String s;
  for (int i = 0; i < n; i++) s += hex2(d[i]);
  return s;
}

static int nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// "0102AB" -> bytes. Returns the count, or -1 if malformed or longer than max.
static int parseBytes(const String& hex, uint8_t* out, int max) {
  const char* h = hex.c_str();
  int n = 0;
  for (int i = 0; h[i]; ) {
    if (h[i] == ' ') { i++; continue; }
    int a = nibble(h[i]), b = h[i + 1] ? nibble(h[i + 1]) : -1;
    if (a < 0 || b < 0 || n >= max) return -1;
    out[n++] = (a << 4) | b;
    i += 2;
  }
  return n;
}

static bool parseId(const String& hex, uint32_t& id) {
  const char* h = hex.c_str();
  if (!*h) return false;
  id = 0;
  for (; *h; h++) {
    int v = nibble(*h);
    if (v < 0) return false;
    id = (id << 4) | v;
  }
  return true;
}

static void canStatus() {
  uint32_t now = millis(), txErr, rxErr, busErr, missed;
  canbus::counters(txErr, rxErr, busErr, missed);
  String j = "{\"ok\":true,\"state\":\"" + String(canbus::stateName()) + "\"";
  j += ",\"mode\":\"" + String(CAN_TX_ENABLED ? "normal" : "listen_only") + "\"";
  j += ",\"bitrate\":" + String((long)CAN_BITRATE);
  j += ",\"obd_enabled\":" + String(CAN_TX_ENABLED && CAN_OBD_ENABLED ? "true" : "false");
  j += ",\"raw_tx_allow\":[";
  for (int i = 0; i < CAN_RAW_TX_ALLOW_COUNT; i++) {
    if (i) j += ",";
    j += "\"" + hexId(CAN_RAW_TX_ALLOW[i], CAN_RAW_TX_ALLOW[i] > 0x7FF) + "\"";
  }
  j += "],\"rx_frames\":" + String(can.rxCount()) + ",\"tx_frames\":" + String(can.txCount());
  j += ",\"last_seq\":" + String(can.lastSeq()) + ",\"unique_ids\":" + String(can.idCount());
  j += ",\"tx_errors\":" + String(txErr) + ",\"rx_errors\":" + String(rxErr);
  j += ",\"bus_errors\":" + String(busErr) + ",\"rx_missed\":" + String(missed);
  j += ",\"speed_signal\":" + String(can.hasSpeedSignal() ? "true" : "false");
  j += ",\"speed_mph\":" + (can.speedKnown(now) ? String(can.speedMph(), 1) : String("null")) + "}";
  server.send(200, "application/json", j);
}

// Frames after sequence number `since`: [[seq, ms, id, ext, data], ...]
static void canFrames() {
  uint32_t since = server.hasArg("since") ? (uint32_t)server.arg("since").toInt() : 0;
  long max = server.hasArg("max") ? server.arg("max").toInt() : 100;
  if (max < 1 || max > 200) max = 200;
  uint32_t last = can.lastSeq();
  uint32_t first = since + 1;
  if (last >= (uint32_t)CanCore::RING && first <= last - CanCore::RING) first = last - CanCore::RING + 1;
  String j = "{\"ok\":true,\"last_seq\":" + String(last);
  j += ",\"dropped\":" + String(first > since + 1 ? first - since - 1 : 0) + ",\"frames\":[";
  int n = 0;
  uint32_t s = first;
  for (; s <= last && n < max; s++) {
    const CanFrame* f = can.frameBySeq(s);
    if (!f) continue;
    if (n++) j += ",";
    j += "[" + String(f->seq) + "," + String(f->ms) + ",\"" + hexId(f->id, f->ext) + "\"," + String(f->ext ? 1 : 0) +
         ",\"" + hexData(f->data, f->len) + "\"]";
  }
  j += "],\"next\":" + String(s - 1) + "}";
  server.send(200, "application/json", j);
}

static void canIds() {
  uint32_t now = millis();
  String j = "{\"ok\":true,\"ids\":[";
  for (int i = 0; i < can.idCount(); i++) {
    const CanIdStat& s = can.idStat(i);
    if (i) j += ",";
    j += "{\"id\":\"" + hexId(s.id, s.ext) + "\",\"ext\":" + String(s.ext ? "true" : "false");
    j += ",\"data\":\"" + hexData(s.data, s.len) + "\",\"count\":" + String(s.count);
    j += ",\"period_ms\":" + String(s.periodMs) + ",\"age_ms\":" + String(now - s.lastMs);
    j += ",\"changed\":" + String(s.changed) + "}";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

static void canSend() {
  CanFrame f;
  int n = parseBytes(server.arg("data"), f.data, 8);
  if (!parseId(server.arg("id"), f.id) || n < 0) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"need id=<hex> and data=<up to 8 hex bytes>\"}");
    return;
  }
  f.len = n;
  f.ext = server.arg("ext") == "1" || f.id > 0x7FF;
  reply(can.sendRaw(f, millis()));
}

static void serviceLoop();

static void canObd() {
  uint8_t req[7];
  uint32_t tx = 0x7DF;
  if (server.hasArg("tx") && !parseId(server.arg("tx"), tx)) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"bad tx id\"}");
    return;
  }
  bool ext = server.arg("ext") == "1" || tx > 0x7FF;
  int n = parseBytes(server.arg("req"), req, 7);
  if (n < 1) {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"need req=<hex>, e.g. 010C\"}");
    return;
  }
  Result r = can.obdRequest(tx, ext, req, n, millis());
  if (!r.ok) { reply(r); return; }
  // Keep the relays, CAN and timers serviced while we wait for the answer.
  while (can.isoState() == ISO_WAIT || can.isoState() == ISO_RECV) {
    serviceLoop();
    delay(1);
  }
  if (can.isoState() != ISO_DONE) {
    reply({false, can.isoError()});
    return;
  }
  String j = "{\"ok\":true,\"ecu\":\"" + hexId(can.isoEcu(), ext) + "\",\"data\":\"" +
             hexData(can.isoData(), can.isoLength()) + "\"}";
  server.send(200, "application/json", j);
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

  server.on("/api/can/status", HTTP_GET, [] { if (authorized()) canStatus(); });
  server.on("/api/can/frames", HTTP_GET, [] { if (authorized()) canFrames(); });
  server.on("/api/can/ids", HTTP_GET, [] { if (authorized()) canIds(); });
  server.on("/api/can/ids/clear", HTTP_POST, [] {
    if (!authorized()) return;
    can.clearIds();
    reply({true, "ID table cleared"});
  });
  server.on("/api/can/send", HTTP_POST, [] { if (authorized()) canSend(); });
  server.on("/api/can/action", HTTP_POST, [] {
    if (authorized()) reply(can.action(server.arg("name").c_str(), millis()));
  });
  server.on("/api/can/obd", HTTP_POST, [] { if (authorized()) canObd(); });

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

  can.begin(millis());
  if (canbus::begin()) Serial.printf("CAN %s at %ld bit/s\n", CAN_TX_ENABLED ? "normal" : "listen-only", (long)CAN_BITRATE);

  startWifi();
  setupRoutes();
  server.begin();
}

// Everything time-critical: sensors, CAN, relay timers. Also called while waiting
// for an OBD answer, so a slow ECU never stretches a relay pulse.
static void serviceLoop() {
  static uint32_t lastSense = 0;
  uint32_t now = millis();
  canbus::poll(can, now);
  if (now - lastSense >= 50) {
    lastSense = now;
    batteryFiltered += (readBattery() - batteryFiltered) * 0.2f;  // smooth out alternator ripple
    bool inhibit = inputLow(INHIBIT_PIN);
    car.sense(batteryFiltered, inputLow(RUN_SENSE_PIN), inhibit);
    can.setInhibit(inhibit);
  }
  car.senseSpeed(can.speedKnown(now), can.speedMph());
  car.tick(now);
  can.tick(now);
}

void loop() {
  uint32_t now = millis();
  serviceLoop();
  server.handleClient();
  static uint32_t lastReconnect = 0;
  if (WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED && now - lastReconnect > 10000) {
    lastReconnect = now;
    WiFi.reconnect();
  }
  delay(2);
}
