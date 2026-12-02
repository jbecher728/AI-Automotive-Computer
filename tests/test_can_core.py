"""aac/can/core.py must behave like firmware/aac_esp32/can_logic.h.
Scenario for scenario with firmware/test/test_can.cpp."""

from aac.can.core import (ISO_DONE, ISO_ERROR, ISO_RECV, ISO_TIMEOUT, ISO_WAIT, CanAction, CanCore, CanFrame,
                          CanPolicy, SpeedSignal)

ACTIONS = [
    CanAction("lock", "lock", 0x2A0, bytes([1, 0]), repeat=3, interval_ms=50),
    CanAction("ign", "ignition", 0x2A1, bytes([1])),
    CanAction("crank", "starter", 0x2A2, bytes([1])),
]
SPEED = SpeedSignal(0x3E9, False, 2, 2, True, 0.01, 0.0, True)


def make(tx=True, obd=True, rate=50):
    sent = []
    pol = CanPolicy(tx, obd, rate, [0x123, 0x18FEF100], 2.0)
    c = CanCore(ACTIONS, SPEED, pol, lambda f: sent.append(f) or True)
    return c, sent


def F(fid, *data, ext=False):
    return CanFrame(fid, bytes(data), ext)


def test_ring():
    c, _ = make()
    for i in range(300):
        c.on_frame(F(0x100, i & 0xFF), i)
    assert c.seq == 300
    assert c.frame_by_seq(300).data[0] == 299 & 0xFF
    assert c.frame_by_seq(45) is not None
    assert c.frame_by_seq(44) is None
    assert c.frame_by_seq(301) is None and c.frame_by_seq(0) is None
    frames, nxt = c.frames_since(0, 1000)
    assert frames[0].seq == 45 and nxt == 300


def test_id_table():
    c, _ = make()
    c.on_frame(F(0x200, 1, 2, 3), 0)
    c.on_frame(F(0x200, 1, 9, 3), 100)
    c.on_frame(F(0x201, 0), 100)
    assert len(c.ids) == 2
    assert c.ids[0].count == 2 and c.ids[0].period_ms == 100 and c.ids[0].changed == 0x02
    c.clear_ids()
    assert not c.ids


def test_speed():
    c, _ = make()
    assert not c.speed_known(0)
    c.on_frame(F(0x3E9, 0, 0, 0x0F, 0xA0), 1000)
    assert c.speed_known(1500)
    assert 24.8 < c.speed_mph < 24.9
    assert c.moving(1500)
    assert not c.speed_known(2100) and not c.moving(2100)


def test_listen_only_sends_nothing():
    c, sent = make(tx=False)
    assert not c.send_raw(F(0x123, 1), 0)[0]
    assert not c.action("lock", 0)[0]
    assert not c.obd_request(0x7DF, False, bytes([1, 0x0C]), 0)[0]
    assert not sent


def test_raw_allow_list():
    c, sent = make()
    assert c.send_raw(F(0x123, 1, 2), 0)[0]
    assert not c.send_raw(F(0x124, 1), 0)[0]
    assert c.send_raw(F(0x18FEF100, 1, ext=True), 0)[0]
    assert not c.send_raw(CanFrame(0x123, bytes(9)), 0)[0]
    assert len(sent) == 2


def test_rate_limit():
    c, _ = make(rate=5)
    assert sum(c.send_raw(F(0x123, 1), 0)[0] for _ in range(10)) == 5
    assert not c.send_raw(F(0x123, 1), 100)[0]
    assert c.send_raw(F(0x123, 1), 400)[0]


def test_inhibit():
    c, sent = make()
    c.action("lock", 0)
    assert len(sent) == 1
    c.set_inhibit(True)
    assert not c.send_raw(F(0x123, 1), 0)[0]
    assert not c.action("lock", 0)[0]
    c.tick(100)
    c.tick(200)
    assert len(sent) == 1 and c.pending_actions() == 0


def test_actions():
    c, sent = make()
    assert c.action("lock", 0)[0]
    assert len(sent) == 1
    c.tick(30)
    assert len(sent) == 1
    for t in (50, 100, 150):
        c.tick(t)
    assert len(sent) == 3 and sent[2].id == 0x2A0 and sent[2].data == bytes([1, 0])
    assert not c.action("crank", 200)[0]
    assert not c.action("nope", 200)[0]
    c.on_frame(F(0x3E9, 0, 0, 0x0F, 0xA0), 200)
    assert not c.action("ign", 300)[0]
    assert c.action("lock", 300)[0]


def test_obd_single_frame():
    c, sent = make()
    assert c.obd_request(0x7DF, False, bytes([1, 0x0C]), 0)[0]
    assert sent[0].id == 0x7DF and len(sent[0].data) == 8 and sent[0].data[:3] == bytes([2, 1, 0x0C])
    assert not c.obd_request(0x7DF, False, bytes([1, 0x0C]), 0)[0]
    c.on_frame(F(0x123, 4, 0x41, 0x0C, 0x1A, 0xF8), 10)
    assert c.iso == ISO_WAIT
    c.on_frame(F(0x7E8, 4, 0x41, 0x0C, 0x1A, 0xF8, 0, 0, 0), 20)
    assert c.iso == ISO_DONE and c.iso_data() == bytes([0x41, 0x0C, 0x1A, 0xF8]) and c.iso_ecu == 0x7E8


def test_obd_multi_frame():
    c, sent = make()
    c.obd_request(0x7DF, False, bytes([9, 2]), 0)
    c.on_frame(F(0x7E8, 0x10, 0x14, 0x49, 0x02, 0x01, *b"1J4"), 10)
    assert sent[1].id == 0x7E0 and sent[1].data[0] == 0x30 and c.iso == ISO_RECV
    c.on_frame(F(0x7E9, 0x21, *b"XXXXXXX"), 15)
    c.on_frame(F(0x7E8, 0x21, *b"FJ58S0R"), 20)
    c.on_frame(F(0x7E8, 0x22, *b"C123456"), 30)
    assert c.iso == ISO_DONE and len(c.iso_data()) == 20 and c.iso_data()[3:] == b"1J4FJ58S0RC123456"


def test_obd_errors():
    c, _ = make()
    c.obd_request(0x7DF, False, bytes([9, 2]), 0)
    c.on_frame(F(0x7E8, 0x10, 0x14, 0x49, 0x02, 0x01, 1, 2, 3), 10)
    c.on_frame(F(0x7E8, 0x23, 1, 2, 3, 4, 5, 6, 7), 20)
    assert c.iso == ISO_ERROR
    assert c.obd_request(0x7E0, False, bytes([1, 0x0D]), 100)[0]
    c.on_frame(F(0x7E8, 3, 0x7F, 0x01, 0x78), 500)
    c.tick(1200)
    assert c.iso == ISO_WAIT
    c.tick(5600)
    assert c.iso == ISO_TIMEOUT


def test_obd_physical_and_29_bit():
    c, _ = make()
    c.obd_request(0x7E1, False, bytes([1, 0x0C]), 0)
    c.on_frame(F(0x7E8, 4, 0x41, 0x0C, 0, 0), 10)
    assert c.iso == ISO_WAIT
    c.on_frame(F(0x7E9, 4, 0x41, 0x0C, 0, 0), 10)
    assert c.iso == ISO_DONE
    d, sent = make()
    assert d.obd_request(0x18DB33F1, True, bytes([9, 2]), 0)[0]
    d.on_frame(F(0x18DAF110, 0x10, 0x14, 0x49, 0x02, 0x01, 1, 2, 3, ext=True), 10)
    assert sent[-1].id == 0x18DA10F1 and sent[-1].ext


def test_obd_policy():
    c, sent = make()
    assert not c.obd_request(0x7DF, False, bytes([0x2E, 0xF1, 0x90]), 0)[0]
    assert not c.obd_request(0x123, False, bytes([1, 0]), 0)[0]
    assert not c.obd_request(0x7DF, False, b"", 0)[0]
    c.set_inhibit(True)
    assert not c.obd_request(0x7DF, False, bytes([4]), 0)[0]
    assert c.obd_request(0x7DF, False, bytes([1, 0]), 0)[0]
    d, sent2 = make(obd=False)
    assert not d.obd_request(0x7DF, False, bytes([1, 0]), 0)[0]
    assert not sent2


def test_speed_4_byte_signed_masked_and_little_endian():
    holley = SpeedSignal(0x1E049000, True, 4, 4, True, 1 / 256, 0.0, False, id_mask=0xFFFFF800, signed=True)
    c = CanCore([], holley, CanPolicy(True, True, 50, [], 2.0), lambda f: True)
    c.on_frame(F(0x1E0492D0, 0, 0, 0, 0, 0x00, 0x00, 0x1E, 0x80, ext=True), 100)
    assert c.speed_known(100) and abs(c.speed_mph - 30.5) < 0.01
    c.on_frame(F(0x1E04D2D0, 0, 0, 0, 0, 0, 0, 0x50, 0, ext=True), 200)
    assert abs(c.speed_mph - 30.5) < 0.01
    c.on_frame(F(0x1E0492D0, 0, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0x00, ext=True), 300)
    assert c.speed_mph == 0.0
    d = CanCore([], SpeedSignal(0x201, False, 6, 1, False, 1.0, 0.0, True), CanPolicy(), lambda f: True)
    d.on_frame(F(0x201, 0, 0, 0, 0, 0, 0, 100, 0), 10)
    assert 62.1 < d.speed_mph < 62.2
    e = CanCore([], SpeedSignal(0x300, False, 0, 2, False, 0.1, 0.0, True), CanPolicy(), lambda f: True)
    e.on_frame(F(0x300, 0xE8, 0x03), 10)
    assert 62.1 < e.speed_mph < 62.2
