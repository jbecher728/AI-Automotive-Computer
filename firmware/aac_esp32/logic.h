// AI Automotive Computer: the safety logic for the relay box.
//
// Pure C++ with no Arduino calls, so the same code runs on the ESP32 and in the
// host-side tests (firmware/test/test_logic.cpp). The firmware feeds it the clock,
// the battery voltage and two optional inputs; it tells the firmware which relay
// pins to switch. Every safety rule lives here, so no client (an AI, the web panel,
// a script) can get around it by talking to the box directly.
#pragma once
#include <stdint.h>
#include <string.h>

enum Kind : uint8_t { LATCH, MOMENTARY };

// What a channel does in the car. The start sequence and the interlocks look
// channels up by role, so you can name and wire them however your car needs.
enum Role : uint8_t {
  ROLE_OTHER, ROLE_IGNITION, ROLE_STARTER, ROLE_ACCESSORY,
  ROLE_LOCK, ROLE_UNLOCK, ROLE_WINDOW_UP, ROLE_WINDOW_DOWN,
  ROLE_LIGHTS, ROLE_WIPERS, ROLE_HORN, ROLE_TRUNK
};

struct Channel {
  const char* name;     // what clients call it: "lights", "lock"
  int pin;              // ESP32 GPIO driving the relay input
  Kind kind;            // LATCH stays on; MOMENTARY always turns itself off
  uint32_t maxMs;       // MOMENTARY: longest single press. LATCH: 0 = no limit
  Role role;
  const char* partner;  // channel that must never be on at the same time, or nullptr
};

struct Timing {
  uint32_t primeMs;         // ignition on before cranking (fuel pump prime)
  uint32_t crankMs;         // how long to hold the starter
  uint32_t verifyMs;        // after cranking, how long to wait before deciding it runs
  uint32_t cooldownMs;      // minimum gap between start attempts (starter motor heat)
  uint32_t runTimeoutMs;    // remote ignition switches off after this unless kept alive
  uint32_t stallMs;         // engine "running" lost for this long -> ignition off
  uint32_t deadtimeMs;      // gap between releasing one relay and engaging its partner
  float runVolts;           // battery above this = alternator charging = engine running
  float movingMph = 2.0f;   // with a known vehicle speed above this, no start / ignition on
};

struct Result {
  bool ok;
  const char* message;
};

enum Phase : uint8_t { PH_IDLE, PH_PRIME, PH_CRANK, PH_VERIFY, PH_RUNNING, PH_FAILED };

inline const char* phaseName(Phase p) {
  switch (p) {
    case PH_PRIME: return "priming";
    case PH_CRANK: return "cranking";
    case PH_VERIFY: return "verifying";
    case PH_RUNNING: return "running";
    case PH_FAILED: return "failed";
    default: return "idle";
  }
}

inline bool due(uint32_t now, uint32_t at) { return (int32_t)(now - at) >= 0; }

typedef void (*PinWriter)(int pin, bool on);

class CarLogic {
 public:
  static const int MAX_CH = 16;

  CarLogic(const Channel* channels, int count, const Timing& timing, PinWriter writer)
      : ch_(channels), n_(count > MAX_CH ? MAX_CH : count), t_(timing), write_(writer) {}

  void begin(uint32_t now) {
    for (int i = 0; i < n_; i++) { st_[i] = State(); write_(ch_[i].pin, false); }
    phase_ = PH_IDLE;
    lastStartAt_ = now - t_.cooldownMs;  // first start allowed immediately
    ignOffAt_ = 0;
    ignTimed_ = false;
    lostAt_ = 0;
    lastEvent_ = "boot";
  }

  // ---- inputs, called from the firmware loop -------------------------------
  void sense(float batteryV, bool runSense, bool inhibit) {
    batteryV_ = batteryV;
    runSense_ = runSense;
    inhibit_ = inhibit;
  }

  // Vehicle speed, when the box can see it (decoded from the CAN bus). Unknown speed
  // doesn't block anything: cars without a speed signal still work.
  void senseSpeed(bool known, float mph) {
    speedKnown_ = known;
    speedMph_ = mph;
  }

  bool engineRunning() const { return runSense_ || batteryV_ >= t_.runVolts; }
  bool moving() const { return speedKnown_ && speedMph_ > t_.movingMph; }

  // ---- commands --------------------------------------------------------------
  Result set(const char* name, bool on, uint32_t now) {
    int i = find(name);
    if (i < 0) return {false, "no such channel"};
    if (!on) { off(i); if (ch_[i].role == ROLE_IGNITION) abortStart("ignition switched off"); return {true, "off"}; }
    if (inhibit_) return {false, "inhibit input is active (service/valet switch); commands refused"};
    if (ch_[i].role == ROLE_STARTER) return {false, "the starter is only driven by the start sequence; use start"};
    if ((ch_[i].role == ROLE_IGNITION || ch_[i].role == ROLE_ACCESSORY) && moving())
      return {false, "refused: the car is moving"};
    if (ch_[i].kind == MOMENTARY) return pulse(name, ch_[i].maxMs, now);
    engage(i, 0, now);
    if (ch_[i].role == ROLE_IGNITION) armIgnitionTimer(now);
    return {true, "on"};
  }

  Result pulse(const char* name, uint32_t ms, uint32_t now) {
    int i = find(name);
    if (i < 0) return {false, "no such channel"};
    if (inhibit_) return {false, "inhibit input is active (service/valet switch); commands refused"};
    if (ch_[i].role == ROLE_STARTER) return {false, "the starter is only driven by the start sequence; use start"};
    if (ms == 0) return {false, "pulse length must be above 0 ms"};
    if ((ch_[i].role == ROLE_IGNITION || ch_[i].role == ROLE_ACCESSORY) && moving())
      return {false, "refused: the car is moving"};
    if (ch_[i].maxMs && ms > ch_[i].maxMs) ms = ch_[i].maxMs;  // clamp, never exceed
    engage(i, ms, now);
    return {true, "pulsing"};
  }

  Result start(uint32_t now) {
    if (inhibit_) return {false, "inhibit input is active (service/valet switch); commands refused"};
    int ign = byRole(ROLE_IGNITION), sta = byRole(ROLE_STARTER);
    if (ign < 0 || sta < 0) return {false, "no ignition or starter channel configured"};
    if (phase_ == PH_PRIME || phase_ == PH_CRANK || phase_ == PH_VERIFY) return {false, "a start is already in progress"};
    if (moving()) return {false, "refused: the car is moving"};
    if (engineRunning()) return {false, "engine already running"};
    if (!due(now, lastStartAt_ + t_.cooldownMs)) return {false, "starter cooling down; wait and try again"};
    lastStartAt_ = now;
    if (!st_[ign].on) { engage(ign, 0, now); armIgnitionTimer(now); }
    phase_ = PH_PRIME;
    phaseAt_ = now + t_.primeMs;
    lastEvent_ = "start requested";
    return {true, "starting"};
  }

  Result stop() {
    int sta = byRole(ROLE_STARTER), ign = byRole(ROLE_IGNITION), acc = byRole(ROLE_ACCESSORY);
    if (sta >= 0) off(sta);
    if (ign >= 0) off(ign);
    if (acc >= 0) off(acc);
    phase_ = PH_IDLE;
    ignTimed_ = false;
    lastEvent_ = "stopped";
    return {true, "engine stopped"};
  }

  Result keepalive(uint32_t now) {
    if (!ignTimed_) return {false, "ignition is not on a remote timer"};
    ignOffAt_ = now + t_.runTimeoutMs;
    return {true, "run timer extended"};
  }

  void estop() {
    for (int i = 0; i < n_; i++) off(i);
    phase_ = PH_IDLE;
    ignTimed_ = false;
    lastEvent_ = "EMERGENCY STOP";
  }

  // ---- the clock -------------------------------------------------------------
  void tick(uint32_t now) {
    for (int i = 0; i < n_; i++) {
      State& s = st_[i];
      if (s.pendingOn && due(now, s.pendingAt)) {
        s.pendingOn = false;
        s.on = true;
        write_(ch_[i].pin, true);
      }
      if ((s.on || s.pendingOn) && s.offAt && due(now, s.offAt)) off(i);
    }
    if (inhibit_ && phase_ != PH_IDLE && phase_ != PH_RUNNING && phase_ != PH_FAILED) {
      abortStart("inhibit input went active");
    }
    stepStart(now);
    int ign = byRole(ROLE_IGNITION);
    if (ign >= 0 && st_[ign].on && ignTimed_ && due(now, ignOffAt_)) {
      stop();
      lastEvent_ = "remote run time expired";
    }
  }

  // ---- reporting -------------------------------------------------------------
  int count() const { return n_; }
  const Channel& channel(int i) const { return ch_[i]; }
  bool isOn(int i) const { return st_[i].on; }
  uint32_t msLeft(int i, uint32_t now) const {
    if (!st_[i].on || !st_[i].offAt) return 0;
    return due(now, st_[i].offAt) ? 0 : st_[i].offAt - now;
  }
  Phase phase() const { return phase_; }
  float batteryV() const { return batteryV_; }
  bool inhibited() const { return inhibit_; }
  const char* lastEvent() const { return lastEvent_; }
  uint32_t runSecondsLeft(uint32_t now) const {
    if (!ignTimed_ || due(now, ignOffAt_)) return 0;
    return (ignOffAt_ - now) / 1000;
  }
  int find(const char* name) const {
    for (int i = 0; i < n_; i++) if (strcmp(ch_[i].name, name) == 0) return i;
    return -1;
  }

 private:
  struct State {
    bool on = false, pendingOn = false;
    uint32_t offAt = 0, pendingAt = 0;
  };

  int byRole(Role r) const {
    for (int i = 0; i < n_; i++) if (ch_[i].role == r) return i;
    return -1;
  }

  void off(int i) {
    st_[i].on = st_[i].pendingOn = false;
    st_[i].offAt = 0;
    write_(ch_[i].pin, false);
  }

  // Turn a channel on, first releasing its partner with a dead-time gap so the two
  // relays are never closed together (e.g. window up + down shorting the motor).
  void engage(int i, uint32_t ms, uint32_t now) {
    int p = ch_[i].partner ? find(ch_[i].partner) : -1;
    bool partnerWasOn = p >= 0 && (st_[p].on || st_[p].pendingOn);
    if (p >= 0) off(p);
    State& s = st_[i];
    uint32_t onAt = partnerWasOn ? now + t_.deadtimeMs : now;
    if (partnerWasOn) { s.pendingOn = true; s.pendingAt = onAt; s.on = false; }
    else if (!s.on) { s.on = true; write_(ch_[i].pin, true); }
    if (ms) s.offAt = onAt + ms;
    else if (ch_[i].kind == LATCH && ch_[i].maxMs) s.offAt = onAt + ch_[i].maxMs;
    else s.offAt = 0;
  }

  void armIgnitionTimer(uint32_t now) {
    ignTimed_ = true;
    ignOffAt_ = now + t_.runTimeoutMs;
  }

  void abortStart(const char* why) {
    int sta = byRole(ROLE_STARTER);
    if (sta >= 0) off(sta);
    if (phase_ != PH_IDLE && phase_ != PH_RUNNING) { phase_ = PH_IDLE; lastEvent_ = why; }
    if (phase_ == PH_RUNNING && strcmp(why, "ignition switched off") == 0) { phase_ = PH_IDLE; ignTimed_ = false; }
  }

  void stepStart(uint32_t now) {
    int ign = byRole(ROLE_IGNITION), sta = byRole(ROLE_STARTER);
    if (ign < 0 || sta < 0) return;
    switch (phase_) {
      case PH_PRIME:
        if (due(now, phaseAt_)) {
          // Crank time can never exceed the starter channel's own maxMs, and the
          // starter's off-timer releases it even if this state machine stalls.
          uint32_t crank = t_.crankMs;
          if (ch_[sta].maxMs && crank > ch_[sta].maxMs) crank = ch_[sta].maxMs;
          engage(sta, crank, now);
          phase_ = PH_CRANK;
          phaseAt_ = now + crank;
          lastEvent_ = "cranking";
        }
        break;
      case PH_CRANK:
        // A dedicated run-sense wire (tach, oil pressure light) ends cranking early.
        if (runSense_ || due(now, phaseAt_)) {
          off(sta);
          phase_ = PH_VERIFY;
          phaseAt_ = now + t_.verifyMs;
        }
        break;
      case PH_VERIFY:
        if (engineRunning()) {
          phase_ = PH_RUNNING;
          lostAt_ = 0;
          lastEvent_ = "engine started";
        } else if (due(now, phaseAt_)) {
          off(ign);
          ignTimed_ = false;
          phase_ = PH_FAILED;
          lastEvent_ = "did not start; ignition switched off";
        }
        break;
      case PH_RUNNING:
        if (!st_[ign].on) { phase_ = PH_IDLE; break; }
        if (engineRunning()) { lostAt_ = 0; break; }
        if (!lostAt_) lostAt_ = now ? now : 1;
        else if (due(now, lostAt_ + t_.stallMs)) {
          stop();
          lastEvent_ = "engine stalled; ignition switched off";
        }
        break;
      default:
        break;
    }
  }

  const Channel* ch_;
  int n_;
  Timing t_;
  PinWriter write_;
  State st_[MAX_CH];
  Phase phase_ = PH_IDLE;
  uint32_t phaseAt_ = 0, lastStartAt_ = 0, ignOffAt_ = 0, lostAt_ = 0;
  bool ignTimed_ = false;
  float batteryV_ = 0;
  bool runSense_ = false, inhibit_ = false;
  bool speedKnown_ = false;
  float speedMph_ = 0;
  const char* lastEvent_ = "boot";
};
