// Host-side tests for firmware/aac_esp32/can_logic.h.
//   g++ -std=c++17 -Wall -Wextra -Werror -I firmware/aac_esp32 firmware/test/test_can.cpp -o /tmp/c && /tmp/c
#include <cstdio>
#include <vector>
#include "can_logic.h"

static std::vector<CanFrame> sent;
static bool sender(const CanFrame& f) { sent.push_back(f); return true; }
static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

static const CanAction ACTIONS[] = {
  {"lock", ROLE_LOCK, 0x2A0, false, 2, {0x01, 0x00}, 3, 50},
  {"ign", ROLE_IGNITION, 0x2A1, false, 1, {0x01}, 1, 0},
  {"crank", ROLE_STARTER, 0x2A2, false, 1, {0x01}, 1, 0},
};
static const uint32_t ALLOW[] = {0x123, 0x18FEF100};
static const SpeedSignal SPEED = {0x3E9, false, 2, 2, true, 0.01f, 0.0f, true};  // km/h * 100, big-endian

static CanPolicy policy(bool tx = true, bool obd = true, uint16_t rate = 50) {
  return {tx, obd, rate, ALLOW, 2, 2.0f};
}

static CanFrame frame(uint32_t id, std::initializer_list<uint8_t> bytes, bool ext = false) {
  CanFrame f;
  f.id = id;
  f.ext = ext;
  f.len = 0;
  for (uint8_t b : bytes) f.data[f.len++] = b;
  return f;
}

static CanCore make(CanPolicy p) {
  sent.clear();
  CanCore c(ACTIONS, 3, SPEED, p, sender);
  c.begin(0);
  return c;
}

int main() {
  {  // ring buffer: sequence numbers, lookup, overwrite
    CanCore c = make(policy());
    for (int i = 0; i < 300; i++) c.onFrame(frame(0x100, {(uint8_t)i}), i);
    CHECK(c.lastSeq() == 300);
    CHECK(c.frameBySeq(300)->data[0] == (uint8_t)299);
    CHECK(c.frameBySeq(45) != nullptr);
    CHECK(c.frameBySeq(44) == nullptr);  // overwritten (256 deep)
    CHECK(c.frameBySeq(301) == nullptr);
    CHECK(c.frameBySeq(0) == nullptr);
  }
  {  // ID table: count, period, changed bytes
    CanCore c = make(policy());
    c.onFrame(frame(0x200, {1, 2, 3}), 0);
    c.onFrame(frame(0x200, {1, 9, 3}), 100);
    c.onFrame(frame(0x201, {0}), 100);
    CHECK(c.idCount() == 2);
    CHECK(c.idStat(0).count == 2);
    CHECK(c.idStat(0).periodMs == 100);
    CHECK(c.idStat(0).changed == 0x02);
    c.clearIds();
    CHECK(c.idCount() == 0);
  }
  {  // speed: decode, stale after 1 s, moving threshold
    CanCore c = make(policy());
    CHECK(!c.speedKnown(0));
    c.onFrame(frame(0x3E9, {0, 0, 0x0F, 0xA0}), 1000);  // 4000 * 0.01 = 40 km/h
    CHECK(c.speedKnown(1500));
    CHECK(c.speedMph() > 24.8f && c.speedMph() < 24.9f);
    CHECK(c.moving(1500));
    CHECK(!c.speedKnown(2100));
    CHECK(!c.moving(2100));
    c.onFrame(frame(0x3E9, {0, 0}), 3000);  // too short: ignored
    CHECK(!c.speedKnown(3000));
  }
  {  // listen-only: nothing is ever sent
    CanCore c = make(policy(false));
    CHECK(!c.sendRaw(frame(0x123, {1}), 0).ok);
    CHECK(!c.action("lock", 0).ok);
    uint8_t req[] = {0x01, 0x0C};
    CHECK(!c.obdRequest(0x7DF, false, req, 2, 0).ok);
    CHECK(sent.empty());
  }
  {  // raw frames: allow-list, range, length
    CanCore c = make(policy());
    CHECK(c.sendRaw(frame(0x123, {1, 2}), 0).ok);
    CHECK(!c.sendRaw(frame(0x124, {1}), 0).ok);
    CHECK(c.sendRaw(frame(0x18FEF100, {1}, true), 0).ok);
    CanFrame big = frame(0x123, {});
    big.len = 9;
    CHECK(!c.sendRaw(big, 0).ok);
    CHECK(sent.size() == 2);
  }
  {  // rate limit refills over time
    CanCore c = make(policy(true, true, 5));
    int ok = 0;
    for (int i = 0; i < 10; i++) ok += c.sendRaw(frame(0x123, {1}), 0).ok;
    CHECK(ok == 5);
    CHECK(!c.sendRaw(frame(0x123, {1}), 100).ok);
    CHECK(c.sendRaw(frame(0x123, {1}), 400).ok);
  }
  {  // inhibit blocks raw frames and actions, and cancels queued repeats
    CanCore c = make(policy());
    c.action("lock", 0);
    CHECK(sent.size() == 1);
    c.setInhibit(true);
    CHECK(!c.sendRaw(frame(0x123, {1}), 0).ok);
    CHECK(!c.action("lock", 0).ok);
    c.tick(100);
    c.tick(200);
    CHECK(sent.size() == 1);
    CHECK(c.pendingActions() == 0);
  }
  {  // actions: repeat at interval; starter never; ignition not while moving
    CanCore c = make(policy());
    CHECK(c.action("lock", 0).ok);
    CHECK(sent.size() == 1);
    c.tick(30);
    CHECK(sent.size() == 1);
    c.tick(50);
    c.tick(100);
    c.tick(150);
    CHECK(sent.size() == 3);
    CHECK(sent[2].id == 0x2A0 && sent[2].len == 2 && sent[2].data[0] == 1);
    CHECK(!c.action("crank", 200).ok);
    CHECK(!c.action("nope", 200).ok);
    c.onFrame(frame(0x3E9, {0, 0, 0x0F, 0xA0}), 200);
    CHECK(!c.action("ign", 300).ok);
    CHECK(c.action("lock", 300).ok);  // locking while moving is fine
  }
  {  // OBD single frame: request shape and answer
    CanCore c = make(policy());
    uint8_t req[] = {0x01, 0x0C};
    CHECK(c.obdRequest(0x7DF, false, req, 2, 0).ok);
    CHECK(sent.size() == 1 && sent[0].id == 0x7DF && sent[0].len == 8);
    CHECK(sent[0].data[0] == 2 && sent[0].data[1] == 0x01 && sent[0].data[2] == 0x0C);
    CHECK(!c.obdRequest(0x7DF, false, req, 2, 0).ok);  // busy
    c.onFrame(frame(0x123, {0x04, 0x41, 0x0C, 0x1A, 0xF8}), 10);  // not an ECU answer
    CHECK(c.isoState() == ISO_WAIT);
    c.onFrame(frame(0x7E8, {0x04, 0x41, 0x0C, 0x1A, 0xF8, 0, 0, 0}), 20);
    CHECK(c.isoState() == ISO_DONE);
    CHECK(c.isoLength() == 4 && c.isoData()[2] == 0x1A && c.isoEcu() == 0x7E8);
  }
  {  // OBD multi-frame (VIN), flow control to the answering ECU
    CanCore c = make(policy());
    uint8_t req[] = {0x09, 0x02};
    c.obdRequest(0x7DF, false, req, 2, 0);
    c.onFrame(frame(0x7E8, {0x10, 0x14, 0x49, 0x02, 0x01, '1', 'J', '4'}), 10);
    CHECK(sent.size() == 2 && sent[1].id == 0x7E0 && sent[1].data[0] == 0x30);
    CHECK(c.isoState() == ISO_RECV);
    c.onFrame(frame(0x7E9, {0x21, 'X', 'X', 'X', 'X', 'X', 'X', 'X'}), 15);  // other ECU: ignored
    c.onFrame(frame(0x7E8, {0x21, 'F', 'J', '5', '8', 'S', '0', 'R'}), 20);
    c.onFrame(frame(0x7E8, {0x22, 'C', '1', '2', '3', '4', '5', '6'}), 30);
    CHECK(c.isoState() == ISO_DONE);
    CHECK(c.isoLength() == 20);
    CHECK(c.isoData()[3] == '1' && c.isoData()[19] == '6');
  }
  {  // OBD sequence error, timeout, response-pending
    CanCore c = make(policy());
    uint8_t req[] = {0x09, 0x02};
    c.obdRequest(0x7DF, false, req, 2, 0);
    c.onFrame(frame(0x7E8, {0x10, 0x14, 0x49, 0x02, 0x01, 1, 2, 3}), 10);
    c.onFrame(frame(0x7E8, {0x23, 1, 2, 3, 4, 5, 6, 7}), 20);
    CHECK(c.isoState() == ISO_ERROR);
    uint8_t r2[] = {0x01, 0x0D};
    CHECK(c.obdRequest(0x7E0, false, r2, 2, 100).ok);
    c.onFrame(frame(0x7E8, {0x03, 0x7F, 0x01, 0x78}), 500);  // pending
    c.tick(1200);
    CHECK(c.isoState() == ISO_WAIT);
    c.tick(5600);
    CHECK(c.isoState() == ISO_TIMEOUT);
  }
  {  // physical request only accepts that ECU; 29-bit addressing
    CanCore c = make(policy());
    uint8_t req[] = {0x01, 0x0C};
    c.obdRequest(0x7E1, false, req, 2, 0);
    c.onFrame(frame(0x7E8, {0x04, 0x41, 0x0C, 0, 0}), 10);
    CHECK(c.isoState() == ISO_WAIT);
    c.onFrame(frame(0x7E9, {0x04, 0x41, 0x0C, 0, 0}), 10);
    CHECK(c.isoState() == ISO_DONE);

    CanCore d = make(policy());
    uint8_t vin[] = {0x09, 0x02};
    CHECK(d.obdRequest(0x18DB33F1, true, vin, 2, 0).ok);
    d.onFrame(frame(0x18DAF110, {0x10, 0x14, 0x49, 0x02, 0x01, 1, 2, 3}, true), 10);
    CHECK(sent.back().id == 0x18DA10F1 && sent.back().ext);
  }
  {  // OBD policy: services, addresses, disabled
    CanCore c = make(policy());
    uint8_t bad[] = {0x2E, 0xF1, 0x90};  // UDS write-data-by-identifier
    CHECK(!c.obdRequest(0x7DF, false, bad, 3, 0).ok);
    uint8_t ok[] = {0x01, 0x00};
    CHECK(!c.obdRequest(0x123, false, ok, 2, 0).ok);
    CHECK(!c.obdRequest(0x7DF, false, ok, 0, 0).ok);
    c.setInhibit(true);
    uint8_t clr[] = {0x04};
    CHECK(!c.obdRequest(0x7DF, false, clr, 1, 0).ok);
    CHECK(c.obdRequest(0x7DF, false, ok, 2, 0).ok);  // reading is allowed while inhibited
    CanCore d = make(policy(true, false));
    CHECK(!d.obdRequest(0x7DF, false, ok, 2, 0).ok);
    CHECK(sent.empty());
  }
  {  // speed: 4-byte signed fixed-point, ID mask (Holley: serial in the low 11 bits), little-endian
    SpeedSignal holley = {0x1E049000, true, 4, 4, true, 1.0f / 256, 0.0f, false};
    holley.idMask = 0xFFFFF800;
    holley.isSigned = true;
    sent.clear();
    CanCore c(ACTIONS, 3, holley, policy(), sender);
    c.begin(0);
    c.onFrame(frame(0x1E0492D0, {0, 0, 0, 0, 0x00, 0x00, 0x1E, 0x80}, true), 100);  // 7808/256 = 30.5 mph
    CHECK(c.speedKnown(100));
    CHECK(c.speedMph() > 30.49f && c.speedMph() < 30.51f);
    c.onFrame(frame(0x1E04D2D0, {0, 0, 0, 0, 0, 0, 0x50, 0}, true), 200);  // other channel: ignored
    CHECK(c.speedMph() > 30.49f && c.speedMph() < 30.51f);
    c.onFrame(frame(0x1E0492D0, {0, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0x00}, true), 300);  // -1 mph -> clamped to 0
    CHECK(c.speedMph() == 0.0f);

    SpeedSignal le = {0x201, false, 6, 1, false, 1.0f, 0.0f, true};  // rusEFI: byte 6, kph
    CanCore d(ACTIONS, 3, le, policy(), sender);
    d.begin(0);
    d.onFrame(frame(0x201, {0, 0, 0, 0, 0, 0, 100, 0}), 10);
    CHECK(d.speedMph() > 62.1f && d.speedMph() < 62.2f);

    SpeedSignal le16 = {0x300, false, 0, 2, false, 0.1f, 0.0f, true};
    CanCore e(ACTIONS, 3, le16, policy(), sender);
    e.begin(0);
    e.onFrame(frame(0x300, {0xE8, 0x03}), 10);  // 1000 * 0.1 = 100 km/h
    CHECK(e.speedMph() > 62.1f && e.speedMph() < 62.2f);
  }
  if (failures) { std::printf("%d check(s) failed\n", failures); return 1; }
  std::printf("all CAN tests passed\n");
  return 0;
}
