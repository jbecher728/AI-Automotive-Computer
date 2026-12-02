// AI Automotive Computer: the CAN bus logic.
//
// Pure C++, no ESP32 calls, so it runs in the host tests (firmware/test/test_can.cpp)
// exactly as on the box. can_bus.h feeds it received frames and hands its outgoing
// frames to the ESP32's TWAI (CAN) controller.
//
// What lives here:
//   - a ring buffer of received frames and a per-ID table (count, period, last data)
//   - vehicle speed decoded from one CAN signal, which feeds the start/ignition guard
//   - the transmit policy: nothing is ever sent unless CAN_TX_ENABLED; raw frames only
//     to allow-listed IDs; a rate limit; the inhibit input blocks all sends
//   - named actions ("lock" = this frame, sent N times), the only way to send to the car
//     without the raw allow-list
//   - ISO-TP (ISO 15765-2) so OBD-II requests over CAN get multi-frame answers (VIN, codes)
#pragma once
#include <stdint.h>
#include <string.h>
#include "logic.h"

struct CanFrame {
  uint32_t id = 0;
  bool ext = false;   // 29-bit identifier
  uint8_t len = 0;
  uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  uint32_t ms = 0;    // receive time (millis)
  uint32_t seq = 0;   // receive sequence number, 1-based
};

// A named command the AI may send: one frame, repeated `repeat` times every
// `intervalMs` (many body modules want a button "held" for a few frames).
struct CanAction {
  const char* name;
  Role role;
  uint32_t id;
  bool ext;
  uint8_t len;
  uint8_t data[8];
  uint8_t repeat;
  uint16_t intervalMs;
};

// Where vehicle speed lives on the bus (from the car's DBC file or an ECU
// connector). id 0 = none. The builder (python -m aac.build) fills this in.
struct SpeedSignal {
  uint32_t id;
  bool ext;
  uint8_t startByte;
  uint8_t nBytes;     // 1, 2 or 4
  bool bigEndian;
  float scale;
  float offset;
  bool kph;           // signal is km/h (converted to mph)
  uint32_t idMask = 0xFFFFFFFF;  // ID bits that must match (Holley puts the ECU serial in the low bits)
  bool isSigned = false;
};

struct CanPolicy {
  bool txEnabled;            // false = listen-only: the box never drives the bus
  bool obdEnabled;           // allow OBD-II diagnostic requests (needs txEnabled)
  uint16_t maxFramesPerSec;  // raw frames + actions combined
  const uint32_t* rawAllow;  // IDs raw frames may use
  int rawAllowCount;
  float movingMph;           // above this, ignition-type actions are refused
};

struct CanIdStat {
  uint32_t id;
  bool ext;
  uint8_t len;
  uint8_t data[8];
  uint32_t count;
  uint32_t lastMs;
  uint32_t periodMs;   // smoothed gap between frames
  uint8_t changed;     // bitmask of bytes that changed in the last frame
};

enum IsoState : uint8_t { ISO_IDLE, ISO_WAIT, ISO_RECV, ISO_DONE, ISO_TIMEOUT, ISO_ERROR };

inline const char* isoStateName(IsoState s) {
  switch (s) {
    case ISO_WAIT: return "waiting";
    case ISO_RECV: return "receiving";
    case ISO_DONE: return "done";
    case ISO_TIMEOUT: return "timeout";
    case ISO_ERROR: return "error";
    default: return "idle";
  }
}

typedef bool (*CanSender)(const CanFrame& f);

class CanCore {
 public:
  static const int RING = 256;
  static const int MAX_IDS = 128;
  static const int ISOTP_MAX = 256;
  static const int MAX_ACTIONS = 24;
  static const uint32_t SPEED_STALE_MS = 1000;
  static const uint32_t ISO_TIMEOUT_MS = 1000;
  static const uint32_t ISO_PENDING_MS = 5000;  // ECU answered 0x78 "response pending"

  CanCore(const CanAction* actions, int nActions, const SpeedSignal& speed, const CanPolicy& policy, CanSender send)
      : act_(actions), nAct_(nActions > MAX_ACTIONS ? MAX_ACTIONS : nActions), sp_(speed), pol_(policy), send_(send) {}

  void begin(uint32_t now) {
    seq_ = 0;
    nIds_ = 0;
    rxCount_ = txCount_ = 0;
    speedAt_ = 0;
    speedSeen_ = false;
    inhibit_ = false;
    tokens_ = pol_.maxFramesPerSec;
    tokenAt_ = now;
    for (int i = 0; i < MAX_ACTIONS; i++) pend_[i] = Pending();
    iso_ = ISO_IDLE;
    for (int i = 0; i < RING; i++) ring_[i].seq = 0;
  }

  void setInhibit(bool on) { inhibit_ = on; }
  const CanPolicy& policy() const { return pol_; }

  // ---- receive ---------------------------------------------------------------
  void onFrame(CanFrame f, uint32_t now) {
    f.ms = now;
    f.seq = ++seq_;
    if (f.len > 8) f.len = 8;
    ring_[f.seq % RING] = f;
    rxCount_++;
    noteId(f, now);
    decodeSpeed(f, now);
    isoRx(f, now);
  }

  uint32_t lastSeq() const { return seq_; }
  uint32_t rxCount() const { return rxCount_; }
  uint32_t txCount() const { return txCount_; }

  // Frame with sequence number s, or nullptr if it has been overwritten or doesn't exist.
  const CanFrame* frameBySeq(uint32_t s) const {
    if (s == 0 || s > seq_) return nullptr;
    const CanFrame& f = ring_[s % RING];
    return f.seq == s ? &f : nullptr;
  }

  int idCount() const { return nIds_; }
  const CanIdStat& idStat(int i) const { return ids_[i]; }
  void clearIds() { nIds_ = 0; }

  // ---- speed -----------------------------------------------------------------
  bool hasSpeedSignal() const { return sp_.id != 0; }
  bool speedKnown(uint32_t now) const { return speedSeen_ && !due(now, speedAt_ + SPEED_STALE_MS); }
  float speedMph() const { return speedMph_; }
  bool moving(uint32_t now) const { return speedKnown(now) && speedMph_ > pol_.movingMph; }

  // ---- transmit --------------------------------------------------------------
  Result sendRaw(const CanFrame& f, uint32_t now) {
    if (!pol_.txEnabled) return {false, "CAN transmit is off (CAN_TX_ENABLED false): the box is listen-only"};
    if (inhibit_) return {false, "inhibit input is active (service/valet switch); commands refused"};
    if (f.len > 8) return {false, "a classic CAN frame carries at most 8 bytes"};
    if (f.ext ? f.id > 0x1FFFFFFF : f.id > 0x7FF) return {false, "identifier out of range"};
    if (!rawAllowed(f.id)) return {false, "that ID is not in CAN_RAW_TX_ALLOW"};
    if (!takeToken(now)) return {false, "CAN transmit rate limit reached; slow down"};
    return transmit(f) ? Result{true, "sent"} : Result{false, "the CAN controller refused the frame (bus off?)"};
  }

  Result action(const char* name, uint32_t now) {
    int i = findAction(name);
    if (i < 0) return {false, "no such CAN action"};
    if (!pol_.txEnabled) return {false, "CAN transmit is off (CAN_TX_ENABLED false): the box is listen-only"};
    if (inhibit_) return {false, "inhibit input is active (service/valet switch); commands refused"};
    Role r = act_[i].role;
    if (r == ROLE_STARTER) return {false, "starter actions are never sent over CAN; use start"};
    if ((r == ROLE_IGNITION || r == ROLE_ACCESSORY) && moving(now)) return {false, "refused: the car is moving"};
    pend_[i].left = act_[i].repeat ? act_[i].repeat : 1;
    pend_[i].nextAt = now;
    tick(now);
    return {true, "sending"};
  }

  int actionCount() const { return nAct_; }
  const CanAction& actionAt(int i) const { return act_[i]; }
  int findAction(const char* name) const {
    for (int i = 0; i < nAct_; i++) if (strcmp(act_[i].name, name) == 0) return i;
    return -1;
  }

  // ---- OBD-II over ISO-TP ----------------------------------------------------
  // txId: 0x7DF (all ECUs), 0x7E0-0x7E7 (one ECU), 0x18DB33F1 (29-bit all), 0x18DA??F1 (29-bit one).
  Result obdRequest(uint32_t txId, bool ext, const uint8_t* req, uint8_t n, uint32_t now) {
    if (!pol_.txEnabled) return {false, "CAN transmit is off (CAN_TX_ENABLED false): the box is listen-only"};
    if (!pol_.obdEnabled) return {false, "OBD-II requests are off (CAN_OBD_ENABLED false)"};
    if (n < 1 || n > 7) return {false, "an OBD request is 1 to 7 bytes"};
    if (!obdServiceAllowed(req[0])) return {false, "only OBD-II services 01,02,03,04,06,07,09,0A are allowed"};
    if (req[0] == 0x04 && inhibit_) return {false, "inhibit input is active; clearing codes refused"};
    if (!obdAddress(txId, ext)) return {false, "not an OBD-II request address (7DF, 7E0-7E7, 18DB33F1, 18DAxxF1)"};
    if (iso_ == ISO_WAIT || iso_ == ISO_RECV) return {false, "an OBD request is already in progress"};
    CanFrame f;
    f.id = txId;
    f.ext = ext;
    f.len = 8;
    f.data[0] = n;
    for (int i = 0; i < n; i++) f.data[1 + i] = req[i];
    isoTx_ = txId;
    isoExt_ = ext;
    isoEcu_ = 0;
    isoLen_ = isoGot_ = 0;
    isoSvc_ = req[0];
    isoErr_ = "";
    if (!transmit(f)) { iso_ = ISO_ERROR; isoErr_ = "the CAN controller refused the frame (bus off?)"; return {false, isoErr_}; }
    iso_ = ISO_WAIT;
    isoDeadline_ = now + ISO_TIMEOUT_MS;
    return {true, "requested"};
  }

  IsoState isoState() const { return iso_; }
  const uint8_t* isoData() const { return isoBuf_; }
  int isoLength() const { return isoLen_; }
  uint32_t isoEcu() const { return isoEcu_; }
  const char* isoError() const { return isoErr_; }

  // ---- clock -----------------------------------------------------------------
  void tick(uint32_t now) {
    for (int i = 0; i < nAct_; i++) {
      Pending& p = pend_[i];
      if (!p.left || !due(now, p.nextAt)) continue;
      if (inhibit_) { p.left = 0; continue; }
      if (!takeToken(now)) continue;  // retry next tick
      CanFrame f;
      f.id = act_[i].id;
      f.ext = act_[i].ext;
      f.len = act_[i].len > 8 ? 8 : act_[i].len;
      memcpy(f.data, act_[i].data, 8);
      transmit(f);
      p.left--;
      p.nextAt = now + act_[i].intervalMs;
    }
    if ((iso_ == ISO_WAIT || iso_ == ISO_RECV) && due(now, isoDeadline_)) {
      iso_ = ISO_TIMEOUT;
      isoErr_ = "no answer from the car (wrong bitrate, ignition off, or this PID isn't supported)";
    }
  }

  int pendingActions() const {
    int n = 0;
    for (int i = 0; i < nAct_; i++) n += pend_[i].left;
    return n;
  }

 private:
  struct Pending {
    uint8_t left = 0;
    uint32_t nextAt = 0;
  };

  bool transmit(const CanFrame& f) {
    bool ok = send_(f);
    if (ok) txCount_++;
    return ok;
  }

  bool rawAllowed(uint32_t id) const {
    for (int i = 0; i < pol_.rawAllowCount; i++) if (pol_.rawAllow[i] == id) return true;
    return false;
  }

  static bool obdServiceAllowed(uint8_t s) {
    return s == 0x01 || s == 0x02 || s == 0x03 || s == 0x04 || s == 0x06 || s == 0x07 || s == 0x09 || s == 0x0A;
  }

  static bool obdAddress(uint32_t id, bool ext) {
    if (!ext) return id == 0x7DF || (id >= 0x7E0 && id <= 0x7E7);
    return id == 0x18DB33F1 || (id & 0xFFFF00FF) == 0x18DA00F1;
  }

  bool takeToken(uint32_t now) {
    uint32_t cap = pol_.maxFramesPerSec;
    uint32_t elapsed = now - tokenAt_;
    if (elapsed && cap) {
      uint32_t add = (uint32_t)((uint64_t)elapsed * cap / 1000);
      if (add) {
        tokens_ = tokens_ + add > cap ? cap : tokens_ + add;
        tokenAt_ = now;
      }
    }
    if (!tokens_) return false;
    tokens_--;
    return true;
  }

  void noteId(const CanFrame& f, uint32_t now) {
    for (int i = 0; i < nIds_; i++) {
      CanIdStat& s = ids_[i];
      if (s.id == f.id && s.ext == f.ext) {
        uint32_t gap = now - s.lastMs;
        s.periodMs = s.count == 1 ? gap : (s.periodMs * 7 + gap) / 8;
        uint8_t ch = 0;
        for (int b = 0; b < 8; b++) if (b < f.len && s.data[b] != f.data[b]) ch |= (1 << b);
        s.changed = ch;
        memcpy(s.data, f.data, 8);
        s.len = f.len;
        s.count++;
        s.lastMs = now;
        return;
      }
    }
    if (nIds_ >= MAX_IDS) return;
    CanIdStat& s = ids_[nIds_++];
    s.id = f.id;
    s.ext = f.ext;
    s.len = f.len;
    memcpy(s.data, f.data, 8);
    s.count = 1;
    s.lastMs = now;
    s.periodMs = 0;
    s.changed = 0;
  }

  void decodeSpeed(const CanFrame& f, uint32_t now) {
    if (!sp_.id || ((f.id ^ sp_.id) & sp_.idMask) || f.ext != sp_.ext) return;
    if (sp_.nBytes != 1 && sp_.nBytes != 2 && sp_.nBytes != 4) return;
    if (sp_.startByte + sp_.nBytes > f.len) return;
    uint32_t raw = 0;
    for (int i = 0; i < sp_.nBytes; i++) {
      uint32_t b = f.data[sp_.startByte + (sp_.bigEndian ? i : sp_.nBytes - 1 - i)];
      raw = (raw << 8) | b;
    }
    float v;
    if (sp_.isSigned) {
      int32_t s = sp_.nBytes == 4 ? (int32_t)raw : sp_.nBytes == 2 ? (int32_t)(int16_t)raw : (int32_t)(int8_t)raw;
      v = s * sp_.scale + sp_.offset;
    } else {
      v = raw * sp_.scale + sp_.offset;
    }
    if (sp_.kph) v *= 0.621371f;
    if (v < 0) v = 0;
    speedMph_ = v;
    speedAt_ = now;
    speedSeen_ = true;
  }

  // Is this frame an answer to our outstanding request?
  bool isoFromEcu(const CanFrame& f) const {
    if (f.ext != isoExt_) return false;
    if (!isoExt_) {
      if (f.id < 0x7E8 || f.id > 0x7EF) return false;
      if (isoTx_ != 0x7DF && f.id != isoTx_ + 8) return false;
    } else {
      if ((f.id & 0xFFFFFF00) != 0x18DAF100) return false;
      if (isoTx_ != 0x18DB33F1 && (f.id & 0xFF) != ((isoTx_ >> 8) & 0xFF)) return false;
    }
    return !isoEcu_ || f.id == isoEcu_;  // once an ECU starts a multi-frame answer, stick to it
  }

  uint32_t flowControlId(uint32_t ecu) const {
    return isoExt_ ? (0x18DA0000 | ((ecu & 0xFF) << 8) | 0xF1) : ecu - 8;
  }

  void isoRx(const CanFrame& f, uint32_t now) {
    if (iso_ != ISO_WAIT && iso_ != ISO_RECV) return;
    if (f.len < 1 || !isoFromEcu(f)) return;
    uint8_t pci = f.data[0] >> 4;
    if (pci == 0 && iso_ == ISO_WAIT) {  // single frame
      uint8_t n = f.data[0] & 0x0F;
      if (n < 1 || n > 7 || n + 1 > f.len) return;
      // Negative response "request received, response pending": keep waiting.
      if (n >= 3 && f.data[1] == 0x7F && f.data[3] == 0x78) { isoDeadline_ = now + ISO_PENDING_MS; return; }
      memcpy(isoBuf_, f.data + 1, n);
      isoLen_ = n;
      isoEcu_ = f.id;
      iso_ = ISO_DONE;
    } else if (pci == 1 && iso_ == ISO_WAIT) {  // first frame
      if (f.len < 8) return;
      uint16_t total = ((f.data[0] & 0x0F) << 8) | f.data[1];
      if (total < 7 || total > ISOTP_MAX) { iso_ = ISO_ERROR; isoErr_ = "answer too long"; return; }
      memcpy(isoBuf_, f.data + 2, 6);
      isoGot_ = 6;
      isoLen_ = total;
      isoSn_ = 1;
      isoEcu_ = f.id;
      CanFrame fc;
      fc.id = flowControlId(f.id);
      fc.ext = isoExt_;
      fc.len = 8;
      fc.data[0] = 0x30;  // clear to send, no block limit, no gap
      transmit(fc);
      iso_ = ISO_RECV;
      isoDeadline_ = now + ISO_TIMEOUT_MS;
    } else if (pci == 2 && iso_ == ISO_RECV) {  // consecutive frame
      if ((f.data[0] & 0x0F) != isoSn_) { iso_ = ISO_ERROR; isoErr_ = "ISO-TP frame out of sequence"; return; }
      int take = isoLen_ - isoGot_;
      if (take > 7) take = 7;
      if (take > f.len - 1) take = f.len - 1;
      memcpy(isoBuf_ + isoGot_, f.data + 1, take);
      isoGot_ += take;
      isoSn_ = (isoSn_ + 1) & 0x0F;
      isoDeadline_ = now + ISO_TIMEOUT_MS;
      if (isoGot_ >= isoLen_) iso_ = ISO_DONE;
    }
  }

  const CanAction* act_;
  int nAct_;
  SpeedSignal sp_;
  CanPolicy pol_;
  CanSender send_;

  CanFrame ring_[RING];
  uint32_t seq_ = 0, rxCount_ = 0, txCount_ = 0;
  CanIdStat ids_[MAX_IDS];
  int nIds_ = 0;

  float speedMph_ = 0;
  uint32_t speedAt_ = 0;
  bool speedSeen_ = false;
  bool inhibit_ = false;

  uint32_t tokens_ = 0, tokenAt_ = 0;
  Pending pend_[MAX_ACTIONS];

  IsoState iso_ = ISO_IDLE;
  uint32_t isoTx_ = 0, isoEcu_ = 0, isoDeadline_ = 0;
  bool isoExt_ = false;
  uint8_t isoBuf_[ISOTP_MAX];
  int isoLen_ = 0, isoGot_ = 0;
  uint8_t isoSn_ = 0, isoSvc_ = 0;
  const char* isoErr_ = "";
};
