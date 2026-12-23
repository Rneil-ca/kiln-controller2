"""The controller's side of the failsafe link (lib/failsafe.py), and the
whole system: the real controller code talking to the real unit firmware
over a simulated wire."""

import importlib.util
import os
import sys
import time

import pytest
from test_failsafe_pico import tc_word

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "lib"))
import failsafe as fs  # noqa: E402

HERE = os.path.dirname(__file__)
PICO_MAIN = os.path.join(HERE, "..", "failsafe", "pico", "main.py")


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeSerial:
    def __init__(self):
        self.to_read = b""
        self.written = []
        self.closed = False
        self.fail_read = False
        self.fail_write = False

    @property
    def in_waiting(self):
        return len(self.to_read)

    def read(self, n=1):
        if self.fail_read:
            raise OSError("unplugged")
        data, self.to_read = self.to_read[:n], self.to_read[n:]
        return data

    def write(self, data):
        if self.fail_write:
            raise OSError("unplugged")
        self.written.append(data)

    def close(self):
        self.closed = True

    def frames(self):
        return [fs.parse_frame(w) for w in self.written]


def make(healthy=None, **kw):
    ser = FakeSerial()
    clock = Clock()
    link = fs.FailsafeLink(
        serial_factory=lambda: ser,
        clock=clock,
        healthy=healthy,
        reconnect_delay=5,
        **kw,
    )
    return link, ser, clock


def status(state, seq, temp="NA", why="none"):
    return fs.encode_frame("PICO", state, seq, (temp, why))


def feed(link, ser, state, seq, sender="PICO", temp="NA", why="none"):
    if sender == "PICO":
        ser.to_read += status(state, seq, temp, why)
    else:
        ser.to_read += fs.encode_frame(sender, state, seq)
    link.step()


# ---- frames ----------------------------------------------------------------


def test_checksum_matches_an_independently_computed_vector():
    # $PI,on,7*  : P^I^,^o^n^,^7 worked out by hand: 0x50^0x49=0x19 ^0x2C=0x35
    # ^0x6F=0x5A ^0x6E=0x34 ^0x2C=0x18 ^0x37=0x2F
    assert fs.encode_frame("PI", "on", 7) == b"$PI,on,7*2F\n"
    assert fs.checksum("PI,on,7") == 0x2F


def extras_for(sender):
    return ("21.50", "none") if sender == "PICO" else ()


def test_roundtrip():
    for sender in ("PI", "PICO"):
        for state in ("on", "off"):
            for seq in (0, 1, 255, 65535):
                frame = fs.encode_frame(sender, state, seq, extras_for(sender))
                assert fs.parse_frame(frame) == (sender, state, seq)


def test_a_status_without_its_reading_and_a_reply_with_one_are_rejected():
    assert fs.parse_frame(fs.encode_frame("PICO", "on", 1)) is None
    assert fs.parse_frame(fs.encode_frame("PI", "on", 1, ("1.0", "none"))) is None
    assert fs.parse_frame(fs.encode_frame("PICO", "on", 1, ("1.0",))) is None
    assert (
        fs.parse_frame(fs.encode_frame("PICO", "on", 1, ("1.0", "none", "x"))) is None
    )


@pytest.mark.parametrize(
    "line",
    [
        b"",
        b"\n",
        b"garbage",
        b"$PI,on,7*2E\n",  # bad checksum
        b"$PI,on,7*2f\n",  # lower case hex
        b"$PI,on,7*2\n",
        b"$PI,on,7*2F0\n",
        b"$PI,on,7\n",  # no checksum
        b"PI,on,7*2F\n",  # no $
        b"$PI,maybe,7*" + b"00\n",
        b"\xff\xfe\x00",
        b"$PI,on,-1*00\n",
        b"$PI,on,65536*00\n",
        b"$PI,on,\xd9\xa1*00\n",  # arabic-indic digit
    ],
)
def test_bad_frames_are_rejected_without_raising(line):
    assert fs.parse_frame(line) is None


def test_a_frame_with_valid_checksum_but_unknown_sender_or_state_is_rejected():
    for body in ("BOB,on,1", "PI,on", "PI,on,1,2", "PI,ON,1", "PI,,1"):
        line = ("$%s*%02X\n" % (body, fs.checksum(body))).encode()
        assert fs.parse_frame(line) is None


def test_pico_and_pi_frame_code_agree():
    spec = importlib.util.spec_from_file_location("pico_main_codec", PICO_MAIN)
    pico = importlib.util.module_from_spec(spec)
    time.ticks_diff = lambda a, b: a - b  # only needed to import
    spec.loader.exec_module(pico)
    for sender in ("PI", "PICO"):
        for state in ("on", "off"):
            for seq in (0, 1, 9, 1000, 65535):
                extras = extras_for(sender)
                frame = fs.encode_frame(sender, state, seq, extras)
                assert pico.encode_frame(sender, state, seq, extras) == frame
                assert pico.parse_frame(frame) == (sender, state, seq)
    for bad in (
        b"$PI,on,7*2E\n",
        b"junk",
        b"$PI,on,\xd9\xa1*00\n",
        b"$PI,on,65536*00\n",
    ):
        assert pico.parse_frame(bad) is None and fs.parse_frame(bad) is None


# ---- replies ---------------------------------------------------------------


def test_answers_every_status_with_on_and_the_same_sequence_number():
    link, ser, _ = make()
    feed(link, ser, "on", 41)
    feed(link, ser, "on", 42)
    assert ser.frames() == [("PI", "on", 41), ("PI", "on", 42)]


def test_answers_off_after_request_off_and_stays_off_until_the_unit_reports_off():
    link, ser, _ = make()
    feed(link, ser, "on", 1)
    link.request_off("firing finished")
    link.step()  # pushes an unsolicited off
    assert ser.frames()[-1] == ("PI", "off", 0)
    feed(link, ser, "on", 2)  # unit has not yet acted
    feed(link, ser, "on", 3)
    assert [f[1] for f in ser.frames()[-2:]] == ["off", "off"]
    assert link.latched() is not None
    feed(link, ser, "off", 4)  # now the unit reports it is off
    assert ser.frames()[-1] == ("PI", "off", 4)  # this one is still off
    assert link.latched() is None
    feed(link, ser, "off", 5)
    assert ser.frames()[-1] == ("PI", "on", 5)  # so the operator can press ON


def test_the_controller_never_makes_the_unit_switch_on_by_itself():
    link, ser, _ = make()
    feed(link, ser, "off", 1)
    feed(link, ser, "off", 2)
    # it answers "on" (permission), it has no command that switches on
    assert all(f[1] == "on" for f in ser.frames())
    assert all(f[2] != 0 for f in ser.frames())  # replies only, never a command


def test_unhealthy_controller_answers_off_and_it_is_sticky():
    state = {"ok": True}
    link, ser, _ = make(healthy=lambda: (state["ok"], "control loop stalled"))
    feed(link, ser, "on", 1)
    state["ok"] = False
    feed(link, ser, "on", 2)
    state["ok"] = True  # recovered, but the power was already cut
    feed(link, ser, "on", 3)
    assert [f[1] for f in ser.frames()] == ["on", "off", "off"]
    assert "stalled" in link.latched()


def test_a_health_check_that_raises_counts_as_unhealthy():
    def boom():
        raise RuntimeError("x")

    link, ser, _ = make(healthy=boom)
    feed(link, ser, "on", 1)
    assert ser.frames()[-1][1] == "off"


def test_ignores_frames_from_the_wrong_sender_or_with_bad_checksums():
    link, ser, _ = make()
    feed(link, ser, "on", 1, sender="PI")  # our own reply looped back
    ser.to_read += b"$PICO,on,2,NA,none*00\n"
    link.step()
    ser.to_read += b"\x00\x01noise\n"
    link.step()
    assert ser.written == []
    assert link.power() is None and not link.link_ok()


def test_frames_arriving_in_pieces():
    link, ser, _ = make()
    frame = status("on", 5)
    for i in range(len(frame)):
        ser.to_read += frame[i : i + 1]
        link.step()
    assert ser.frames() == [("PI", "on", 5)]


def test_noise_without_newlines_cannot_grow_the_buffer():
    link, ser, _ = make()
    for _ in range(100):
        ser.to_read += b"x" * 50
        link.step()
    assert len(link._rx) <= link.MAX_FRAME + 50
    feed(link, ser, "on", 1)  # and it recovers
    assert ser.frames()[-1] == ("PI", "on", 1)


# ---- link state ---------------------------------------------------------------


def test_link_ok_and_power_track_the_unit():
    link, ser, clock = make(link_timeout=10)
    assert not link.link_ok() and link.power() is None
    feed(link, ser, "on", 1)
    assert link.link_ok() and link.power() == "on"
    clock.t += 9.9
    assert link.link_ok()
    clock.t += 0.2
    assert not link.link_ok()
    assert link.snapshot() == {
        "link": False,
        "power": "on",
        "cutting": None,
        "why": "none",
        "tc_fault": "NA",
    }


def test_permit_needs_contact_power_on_nothing_pending_and_health():
    health = {"ok": True}
    link, ser, clock = make(healthy=lambda: (health["ok"], "unhealthy"))
    assert link.permit()[0] is False  # never heard
    feed(link, ser, "off", 1)
    ok, why = link.permit()
    assert not ok and "press ON" in why
    feed(link, ser, "on", 2)
    assert link.permit() == (True, None)
    health["ok"] = False
    assert link.permit() == (False, "unhealthy")
    health["ok"] = True
    link.request_off("test")
    assert link.permit()[0] is False
    link.release()
    assert link.permit()[0] is True
    clock.t += 11
    assert link.permit()[0] is False


def test_release_does_not_send_anything():
    link, ser, _ = make()
    feed(link, ser, "on", 1)
    n = len(ser.written)
    link.request_off("x")
    link.release()
    link.step()
    assert len(ser.written) == n


def test_request_off_flush_sends_from_the_calling_thread_and_only_once():
    link, ser, _ = make()
    feed(link, ser, "on", 1)
    link.step()
    link.request_off("stopping", flush=True)
    assert ser.frames()[-1] == ("PI", "off", 0)
    n = len(ser.written)
    link.step()
    assert len(ser.written) == n  # not sent twice


def test_request_off_before_the_port_is_open_does_not_raise():
    link = fs.FailsafeLink(
        serial_factory=lambda: (_ for _ in ()).throw(OSError("no port"))
    )
    link.request_off("x", flush=True)
    assert link.latched() == "x"


# ---- the serial port misbehaving -----------------------------------------------------


def test_cannot_open_retries_after_the_delay_and_never_raises():
    opened = []
    clock = Clock()

    def factory():
        opened.append(clock.t)
        raise OSError("no such port")

    link = fs.FailsafeLink(serial_factory=factory, clock=clock, reconnect_delay=5)
    for _ in range(10):
        link.step()
    assert len(opened) == 1
    clock.t += 5.1
    link.step()
    assert len(opened) == 2


def test_read_error_closes_and_reopens():
    sers = []

    def factory():
        sers.append(FakeSerial())
        return sers[-1]

    clock = Clock()
    link = fs.FailsafeLink(serial_factory=factory, clock=clock, reconnect_delay=5)
    link.step()
    sers[0].fail_read = True
    link.step()
    assert sers[0].closed
    link.step()
    assert len(sers) == 1  # waits
    clock.t += 5.1
    link.step()
    assert len(sers) == 2


def test_write_error_closes_and_does_not_raise():
    link, ser, _ = make()
    ser.to_read += status("on", 1)
    ser.fail_write = True
    link.step()
    assert ser.closed
    link.request_off("x", flush=True)  # port gone: still no exception


def test_the_thread_runs_and_stops():
    link, ser, _ = make()
    ser.to_read += status("on", 1)
    link.start()
    deadline = time.time() + 2
    while time.time() < deadline and not ser.written:
        time.sleep(0.01)
    link.stop()
    link.join(2)
    assert not link.is_alive()
    assert ser.frames()[0] == ("PI", "on", 1)


# ---- end to end: this code and the real firmware on a simulated wire -----------------


class Wire:
    """a duplex serial pair. the unit side looks like a MicroPython UART, the
    controller side like pyserial. a lossy flag drops everything"""

    def __init__(self):
        self.to_pico = b""
        self.to_pi = b""
        self.cut = False  # cable unplugged or controller dead

    class Pico:
        def __init__(self, wire):
            self.w = wire

        def any(self):
            return len(self.w.to_pico)

        def read(self):
            data, self.w.to_pico = self.w.to_pico, b""
            return data

        def write(self, data):
            if not self.w.cut:
                self.w.to_pi += data

    class Pi:
        def __init__(self, wire):
            self.w = wire

        @property
        def in_waiting(self):
            return len(self.w.to_pi)

        def read(self, n=1):
            data, self.w.to_pi = self.w.to_pi[:n], self.w.to_pi[n:]
            return data

        def write(self, data):
            if not self.w.cut:
                self.w.to_pico += data

        def close(self):
            pass


class System:
    def __init__(self, tc=None):
        time.ticks_diff = lambda a, b: ((a - b + 2**29) % 2**30) - 2**29
        time.ticks_add = lambda a, b: (a + b) % 2**30
        spec = importlib.util.spec_from_file_location("pico_main_e2e", PICO_MAIN)
        self.fw = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.fw)
        self.wire = Wire()
        self.ms = 5000
        self.clock = Clock(self.ms / 1000.0)
        self.health = {"ok": True}
        self.link = fs.FailsafeLink(
            serial_factory=lambda: Wire.Pi(self.wire),
            clock=self.clock,
            healthy=lambda: (self.health["ok"], "controller unhealthy"),
        )
        self.relay = []
        self.tc = tc  # what the unit's thermocouple reads, None: not fitted
        self.unit = self.fw.FailsafeUnit(
            Wire.Pico(self.wire),
            self.relay.append,
            lambda a, b: None,
            self.ms,
            tc_read=None if tc is None else (lambda: tc_word(self.tc)),
        )
        self.pi_alive = True

    def run(self, seconds, on=False, off=False):
        for _ in range(int(seconds * 1000 / 5)):
            self.ms += 5
            self.clock.t = self.ms / 1000.0
            self.unit.poll(self.ms, on, off)
            if self.pi_alive:
                self.link.step()

    def press_on(self):
        self.run(0.2, on=True)
        self.run(0.1)

    @property
    def power(self):
        return self.unit.power_on

    def power_up(self):
        self.run(3)
        self.press_on()
        assert self.power
        return self


def test_e2e_power_stays_off_until_the_button_even_when_everything_is_fine():
    s = System()
    s.run(60)
    assert not s.power
    assert s.link.link_ok() and s.link.power() == "off"


def test_e2e_button_switches_on_and_it_stays_on():
    s = System().power_up()
    s.run(120)
    assert s.power
    assert s.link.permit() == (True, None)


def test_e2e_controller_dies_the_power_is_cut_in_about_ten_seconds():
    s = System().power_up()
    s.run(5)
    s.pi_alive = False
    start = s.ms
    while s.power and s.ms - start < 30_000:
        s.run(0.1)
    assert not s.power
    assert (s.ms - start) <= 12_100
    assert s.relay[-1] is False


def test_e2e_unplugged_cable_is_the_same_as_a_dead_controller():
    s = System().power_up()
    s.wire.cut = True
    s.run(12)
    assert not s.power


def test_e2e_a_short_outage_does_not_cut_the_power():
    s = System().power_up()
    s.wire.cut = True
    s.run(6)  # 3 statuses missed
    s.wire.cut = False
    s.run(60)
    assert s.power


def test_e2e_controller_requests_off_the_power_is_cut_at_once():
    s = System().power_up()
    s.link.request_off("firing finished")
    s.run(0.3)
    assert not s.power


def test_e2e_after_a_finished_firing_the_operator_can_switch_on_again():
    s = System().power_up()
    s.link.request_off("firing finished")
    s.run(6)
    assert not s.power
    assert s.link.latched() is None  # confirmed by the unit
    assert s.link.permit()[0] is False  # power is off, a run may not start
    s.run(4)
    s.press_on()
    assert s.power
    s.run(30)
    assert s.power and s.link.permit() == (True, None)


def test_e2e_the_power_cannot_be_switched_on_while_the_controller_is_cutting():
    s = System().power_up()
    s.health["ok"] = False  # control loop stalled
    s.run(3)
    assert not s.power
    for _ in range(5):
        s.press_on()
        s.run(3)
        assert not s.power


def test_e2e_off_button_cuts_the_power_and_the_controller_notices():
    s = System().power_up()
    s.run(0.2, off=True)
    assert not s.power
    s.run(4)
    assert s.link.power() == "off"
    assert s.link.permit()[0] is False


def test_e2e_controller_restart_while_power_is_on_keeps_it_on_if_quick():
    s = System().power_up()
    s.pi_alive = False
    s.run(5)
    s.pi_alive = True  # back within the limit
    s.run(30)
    assert s.power


def test_link_does_not_shadow_threading_thread_internals():
    """FailsafeLink is a Thread: a method or attribute named like one of
    Thread's own internals breaks the thread (Python 3.13's Thread._handle
    did exactly that, and the link crashed on its first frame)"""
    import ast
    import inspect
    import threading

    base = set(dir(threading.Thread(target=lambda: None)))
    tree = ast.parse(
        inspect.getsource(fs.FailsafeLink).lstrip()
        if False
        else open(fs.__file__).read()
    )
    cls = next(
        n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "FailsafeLink"
    )
    defined = {n.name for n in cls.body if isinstance(n, ast.FunctionDef)}
    for node in ast.walk(cls):
        if isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Store):
            if isinstance(node.value, ast.Name) and node.value.id == "self":
                defined.add(node.attr)
    allowed = {"__init__", "run", "daemon"}  # deliberate overrides / public Thread API
    assert not ((defined & base) - allowed), (defined & base) - allowed


# ---- the Pico's thermocouple -----------------------------------------------------


@pytest.mark.parametrize(
    "field,expected",
    [
        ("21.50", (21.5, None)),
        ("-5.25", (-5.25, None)),
        ("1260.00", (1260.0, None)),
        ("0", (0.0, None)),
        ("OC", (None, "OC")),
        ("SCG", (None, "SCG")),
        ("SCV", (None, "SCV")),
        ("NONE", (None, "NONE")),
        ("NA", (None, "NA")),
        ("nan", (None, "ERR")),
        ("inf", (None, "ERR")),
        ("1e3", (None, "ERR")),
        ("1.2.3", (None, "ERR")),
        ("", (None, "ERR")),
        ("--5", (None, "ERR")),
        ("1801", (None, "ERR")),
        ("-101", (None, "ERR")),
        ("\u0661\u0662", (None, "ERR")),
        ("banana", (None, "ERR")),
    ],
)
def test_reading_field(field, expected):
    assert fs.parse_reading(field) == expected


def test_link_keeps_the_latest_reading_and_when_it_was_good():
    link, ser, clock = make()
    assert link.thermocouple() == (None, None, None)
    feed(link, ser, "on", 1, temp="812.25")
    assert link.thermocouple() == (812.25, None, 0.0)
    clock.t += 4
    feed(link, ser, "on", 2, temp="OC")
    temp, fault, age = link.thermocouple()
    assert (temp, fault) == (812.25, "OC") and age == pytest.approx(
        4.0
    )  # last good one
    assert link.snapshot()["tc_fault"] == "OC"


def test_a_status_with_a_bad_reading_is_still_a_status():
    link, ser, _ = make()
    feed(link, ser, "on", 1, temp="garbage")
    assert ser.frames()[-1] == ("PI", "on", 1)
    assert link.thermocouple()[1] == "ERR"


def test_reason_for_the_last_power_off_is_kept():
    link, ser, _ = make()
    feed(link, ser, "off", 1, why="hot")
    assert link.snapshot()["why"] == "hot"
    feed(link, ser, "off", 2, why="made-up")
    assert link.snapshot()["why"] is None


def test_the_thermocouple_callback_is_called_for_every_status_and_may_fail():
    link, ser, _ = make()
    calls = []

    def callback(temp, fault):
        calls.append((temp, fault))
        raise RuntimeError("bug in the callback")

    link.on_thermocouple = callback
    feed(link, ser, "on", 1, temp="100.00")
    feed(link, ser, "on", 2, temp="SCG")
    assert calls == [(100.0, None), (None, "SCG")]
    assert [f[1] for f in ser.frames()] == ["on", "on"]  # replies unaffected


def test_e2e_the_unit_thermocouple_reading_arrives_on_the_controller():
    s = System(tc=812.25)
    s.run(5)
    assert s.link.thermocouple()[0] == 812.25
    s.tc = 640.0
    s.run(5)
    assert s.link.thermocouple()[0] == 640.0


def test_e2e_over_temperature_at_the_unit_cuts_the_power_and_the_controller_sees_why():
    s = System(tc=900.0)
    s.run(3)
    s.press_on()
    assert s.power
    s.run(20)
    assert s.link.permit()[0] is True
    s.tc = 1262.0
    s.run(3)
    assert not s.power
    s.run(3)
    assert s.link.snapshot()["why"] == "hot"
    assert s.link.thermocouple()[0] == 1262.0
    assert s.link.permit()[0] is False


def test_e2e_a_broken_thermocouple_wire_is_reported_and_cuts_the_power():
    s = System(tc=900.0)
    s.run(3)
    s.press_on()
    s.tc = None  # replaced below with a fault word
    s.unit.tc_read = lambda: tc_word(0, fault=1)
    s.run(8)
    assert not s.power
    assert s.link.snapshot()["tc_fault"] == "OC"
    assert s.link.snapshot()["why"] == "tc"
