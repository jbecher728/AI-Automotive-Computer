// Host-side tests for firmware/aac_esp32/logic.h. No ESP32 needed:
//   g++ -std=c++17 -Wall -Wextra -I firmware/aac_esp32 firmware/test/test_logic.cpp -o /tmp/t && /tmp/t
#include <cstdio>
#include <cstdlib>
#include <map>
#include "logic.h"

static std::map<int, bool> pins;
static void writer(int pin, bool on) { pins[pin] = on; }
static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

static const Channel CH[] = {
  {"ignition", 1, LATCH, 0, ROLE_IGNITION, nullptr},
  {"starter", 2, MOMENTARY, 3000, ROLE_STARTER, nullptr},
  {"lock", 3, MOMENTARY, 600, ROLE_LOCK, "unlock"},
  {"unlock", 4, MOMENTARY, 600, ROLE_UNLOCK, "lock"},
  {"window_up", 5, MOMENTARY, 8000, ROLE_WINDOW_UP, "window_down"},
  {"window_down", 6, MOMENTARY, 8000, ROLE_WINDOW_DOWN, "window_up"},
  {"lights", 7, LATCH, 0, ROLE_LIGHTS, nullptr},
};
static const Timing T = {2000, 1500, 4000, 15000, 900000, 5000, 80, 13.2f};

static CarLogic fresh() {
  pins.clear();
  CarLogic c(CH, 7, T, writer);
  c.begin(0);
  c.sense(12.4f, false, false);
  return c;
}

static void runTo(CarLogic& c, uint32_t from, uint32_t to) {
  for (uint32_t t = from; t <= to; t += 10) c.tick(t);
}

int main() {
  {  // boot: everything off
    CarLogic c = fresh();
    (void)c;
    for (auto& p : pins) CHECK(!p.second);
  }
  {  // momentary pulses clamp to max and switch themselves off
    CarLogic c = fresh();
    CHECK(c.pulse("lock", 99999, 100).ok);
    CHECK(pins[3]);
    runTo(c, 100, 699);
    CHECK(pins[3]);
    runTo(c, 700, 720);
    CHECK(!pins[3]);
  }
  {  // set(on) on a momentary channel is a max-length pulse, never a latch
    CarLogic c = fresh();
    CHECK(c.set("window_up", true, 0).ok);
    runTo(c, 0, 8100);
    CHECK(!pins[5]);
  }
  {  // partners are never on together: release, dead time, then engage
    CarLogic c = fresh();
    c.pulse("window_up", 5000, 0);
    c.tick(10);
    CHECK(pins[5]);
    c.pulse("window_down", 2000, 20);
    CHECK(!pins[5]);
    CHECK(!pins[6]);  // dead time
    c.tick(60);
    CHECK(!pins[6]);
    c.tick(100);
    CHECK(pins[6]);
    CHECK(!pins[5]);
    runTo(c, 100, 2110);
    CHECK(!pins[6]);
  }
  {  // the starter can't be driven directly
    CarLogic c = fresh();
    CHECK(!c.set("starter", true, 0).ok);
    CHECK(!c.pulse("starter", 500, 0).ok);
    CHECK(!pins[2]);
  }
  {  // unknown channels and zero pulses are refused
    CarLogic c = fresh();
    CHECK(!c.set("rocket", true, 0).ok);
    CHECK(!c.pulse("lock", 0, 0).ok);
  }
  {  // successful start: prime, crank for crankMs, verify by voltage, running
    CarLogic c = fresh();
    CHECK(c.start(1000).ok);
    CHECK(pins[1]);
    CHECK(!pins[2]);
    runTo(c, 1000, 2990);
    CHECK(!pins[2]);  // still priming
    runTo(c, 3000, 3010);
    CHECK(pins[2]);   // cranking
    CHECK(c.phase() == PH_CRANK);
    runTo(c, 3020, 4510);
    CHECK(!pins[2]);  // released after crankMs
    c.sense(14.1f, false, false);  // alternator charging
    c.tick(4600);
    CHECK(c.phase() == PH_RUNNING);
    CHECK(pins[1]);
    CHECK(!c.start(5000).ok);  // already running
  }
  {  // failed start: ignition goes off, then cooldown blocks an immediate retry
    CarLogic c = fresh();
    c.start(0);
    runTo(c, 0, 9000);
    CHECK(c.phase() == PH_FAILED);
    CHECK(!pins[1]);
    CHECK(!pins[2]);
    CHECK(!c.start(9100).ok);
    CHECK(c.start(15100).ok);
  }
  {  // run-sense wire ends cranking early
    CarLogic c = fresh();
    c.start(0);
    runTo(c, 0, 2100);
    CHECK(pins[2]);
    c.sense(12.0f, true, false);
    c.tick(2200);
    CHECK(!pins[2]);
    c.tick(2210);
    CHECK(c.phase() == PH_RUNNING);
  }
  {  // stall: running lost for stallMs -> ignition off
    CarLogic c = fresh();
    c.start(0);
    runTo(c, 0, 3600);
    c.sense(14.0f, false, false);
    c.tick(3700);
    CHECK(c.phase() == PH_RUNNING);
    c.sense(11.9f, false, false);
    runTo(c, 3710, 8000);
    CHECK(pins[1]);
    runTo(c, 8010, 8800);
    CHECK(!pins[1]);
    CHECK(c.phase() == PH_IDLE);
  }
  {  // remote run timeout and keepalive
    CarLogic c = fresh();
    c.set("ignition", true, 0);
    CHECK(c.runSecondsLeft(0) == 900);
    c.tick(600000);
    CHECK(c.keepalive(600000).ok);
    c.tick(900000);
    CHECK(pins[1]);  // extended
    c.tick(1500000);
    CHECK(!pins[1]);
  }
  {  // inhibit refuses everything but off/stop, and aborts a start in progress
    CarLogic c = fresh();
    c.set("lights", true, 0);
    c.start(0);
    c.sense(12.4f, false, true);
    CHECK(!c.set("lock", true, 10).ok);
    CHECK(!c.start(20000).ok);
    CHECK(c.set("lights", false, 10).ok);
    c.tick(20);
    CHECK(c.phase() == PH_IDLE);
    CHECK(!pins[2]);
  }
  {  // estop: all off, start aborted
    CarLogic c = fresh();
    c.set("lights", true, 0);
    c.start(0);
    runTo(c, 0, 2100);
    CHECK(pins[2]);
    c.estop();
    for (auto& p : pins) CHECK(!p.second);
    CHECK(c.phase() == PH_IDLE);
  }
  {  // turning ignition off mid-start aborts the crank
    CarLogic c = fresh();
    c.start(0);
    runTo(c, 0, 2100);
    c.set("ignition", false, 2100);
    CHECK(!pins[2]);
    CHECK(c.phase() == PH_IDLE);
  }
  {  // millis() wraparound
    CarLogic c = fresh();
    uint32_t t = 0xFFFFFF00u;
    c.pulse("lock", 500, t);
    c.tick(t + 400);
    CHECK(pins[3]);
    c.tick(t + 600);
    CHECK(!pins[3]);
  }
  {  // crank time is capped by the starter channel's maxMs even if Timing asks for more
    pins.clear();
    Timing longCrank = T;
    longCrank.crankMs = 10000;
    CarLogic c(CH, 7, longCrank, writer);
    c.begin(0);
    c.sense(12.4f, false, false);
    c.start(0);
    runTo(c, 0, 2100);
    CHECK(pins[2]);
    runTo(c, 2110, 4990);
    CHECK(pins[2]);
    runTo(c, 5000, 5100);
    CHECK(!pins[2]);
  }
  {  // moving (known CAN speed): no start, no ignition on; off still works; unknown speed allows
    CarLogic c = fresh();
    c.senseSpeed(true, 30.0f);
    CHECK(!c.start(0).ok);
    CHECK(!c.set("ignition", true, 0).ok);
    CHECK(!pins[1]);
    CHECK(c.set("lights", true, 0).ok);
    CHECK(c.set("ignition", false, 0).ok);
    c.senseSpeed(true, 1.0f);
    CHECK(c.set("ignition", true, 0).ok);
    c.set("ignition", false, 0);
    c.senseSpeed(false, 30.0f);  // stale / unknown
    CHECK(c.start(0).ok);
  }
  if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
  std::printf("all logic tests passed\n");
  return 0;
}
