"""The failsafe unit's firmware (failsafe/pico/main.py), run on a PC.

The firmware is plain MicroPython. Here it runs under CPython with the
MicroPython `time` functions and the `machine` module faked, against a
virtual clock, so every timing claim (2 s status, 5 tries, 10 s) is
checked exactly rather than waited for.
"""

import importlib.util
import os
import random
import sys
import time
import types

import pytest

HERE = os.path.dirname(__file__)
PICO_MAIN = os.path.join(HERE, "..", "failsafe", "pico", "main.py")

WRAP = 2**30  # MicroPython ticks_ms wraps here


def _ticks_diff(a, b):
    return ((a - b + WRAP // 2) % WRAP) - WRAP // 2


@pytest.fixture
def fw(monkeypatch):
    """the firmware module, with MicroPython's time functions present"""
    monkeypatch.setattr(time, "ticks_diff", _ticks_diff, raising=False)
    monkeypatch.setattr(time, "ticks_add", lambda a, b: (a + b) % WRAP, raising=False)
    spec = importlib.util.spec_from_file_location("pico_main", PICO_MAIN)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def tc_word(temp, internal=25.0, fault=0):
    """what a MAX31855 sends: 14 bit signed thermocouple temperature in
    quarter degrees, a fault flag, 12 bit internal temperature, fault bits"""
    value = int(round(temp * 4)) & 0x3FFF
    word = (value << 18) | ((int(internal * 16) & 0xFFF) << 4)
    if fault:
        word |= 0x10000 | fault
    return word.to_bytes(4, "big")


class FakeUart:
    def __init__(self):
        self.rx = b""
        self.sent = []

    def any(self):
        return len(self.rx)

    def read(self):
        data, self.rx = self.rx, b""
        return data

    def write(self, data):
        self.sent.append(data)


class Rig:
    """a unit, a virtual clock, and a controller that answers statuses"""

    def __init__(self, fw, start=1000, answer="on", latency=20, tc=False):
        self.fw = fw
        self.tc_value = 25.0  # what the thermocouple reads; see tc_word()
        tc_read = (lambda: self.tc_bytes()) if tc else None
        self.now = start
        self.uart = FakeUart()
        self.relay_calls = []
        self.leds = (None, None)
        self.log = []
        self.unit = fw.FailsafeUnit(
            self.uart,
            self.relay_calls.append,
            lambda on, off: setattr(self, "leds", (on, off)),
            self.now,
            log=self.log.append,
            tc_read=tc_read,
        )
        self.answer = answer  # "on", "off", or None for a dead controller
        self.latency = latency
        self.pending = []  # (due, frame)
        self._seen = 0
        self.statuses = []  # (time, state, seq) of every status the unit sent
        self.last_answered_status = None

    @property
    def relay(self):
        return self.relay_calls[-1]

    def tc_bytes(self):
        value = self.tc_value
        if isinstance(value, Exception):
            raise value
        return value if isinstance(value, bytes) else tc_word(value)

    def reports(self):
        """(temp field, why field) of every status sent so far"""
        out = []
        for raw in self.uart.sent:
            fields = raw.decode().split("*")[0].split(",")
            out.append((fields[3], fields[4]))
        return out

    def _controller(self):
        while self._seen < len(self.uart.sent):
            frame = self.fw.parse_frame(self.uart.sent[self._seen])
            self._seen += 1
            assert frame is not None and frame[0] == "PICO", "unit sent a bad frame"
            self.statuses.append((self.now, frame[1], frame[2]))
            if self.answer is not None:
                self.last_answered_status = self.now
                reply = self.fw.encode_frame("PI", self.answer, frame[2])
                self.pending.append((self.now + self.latency, reply))
        for item in list(self.pending):
            if self.now >= item[0]:
                self.pending.remove(item)
                self.uart.rx += item[1]

    def run(self, ms, on=False, off=False, step=5):
        end = self.now + ms
        while self.now < end:
            self.now += step
            self._controller()
            self.unit.poll(self.now, on, off)
        return self

    def inject(self, frame):
        self.uart.rx += frame

    def press_on(self, hold=120):
        self.run(hold, on=True)
        self.run(20)  # released

    def press_off(self, hold=120):
        self.run(hold, off=True)
        self.run(20)

    def power_up(self):
        """a healthy controller, then ON"""
        self.run(100)
        self.press_on()
        assert self.unit.power_on, "setup failed: power did not come on"
        return self


# ---- boot and status ----------------------------------------------------


def test_boots_with_the_power_off(fw):
    rig = Rig(fw)
    assert rig.relay_calls == [False]  # the very first thing the unit does
    assert rig.unit.power_on is False
    assert rig.leds == (False, True)  # OFF led lit


def test_status_goes_out_immediately_then_every_two_seconds(fw):
    rig = Rig(fw)
    rig.run(10_000)
    times = [t for t, _, _ in rig.statuses]
    assert times[0] <= 1010
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert gaps and all(g == 2000 or abs(g - 2000) <= 5 for g in gaps)
    assert all(state == "off" for _, state, _ in rig.statuses)
    assert [s for _, _, s in rig.statuses] == list(range(1, len(rig.statuses) + 1))


def test_status_reports_the_relay_state(fw):
    rig = Rig(fw).power_up()
    rig.run(4000)
    assert rig.statuses[-1][1] == "on"


# ---- switching on: the button, and nothing else ---------------------------


def test_on_button_switches_on_when_the_controller_has_said_on(fw):
    rig = Rig(fw)
    rig.run(100)
    rig.press_on()
    assert rig.unit.power_on is True
    assert rig.relay is True
    assert rig.leds == (True, False)


def test_on_is_refused_before_the_controller_has_ever_answered(fw):
    rig = Rig(fw, answer=None)
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is False
    assert True not in rig.relay_calls
    assert "ON refused" in rig.log


def test_refused_on_blinks_the_off_led(fw):
    rig = Rig(fw, answer=None)
    rig.run(500)
    rig.run(120, on=True)
    seen = set()
    for _ in range(40):
        rig.run(20)
        seen.add(rig.leds[1])
    assert seen == {True, False}  # blinked
    rig.run(1500)
    assert rig.leds == (False, True)  # and went back to steady


def test_on_is_refused_while_the_controller_says_off(fw):
    rig = Rig(fw, answer="off")
    rig.run(3000)
    rig.press_on()
    assert rig.unit.power_on is False


def test_on_is_refused_when_the_last_answer_is_old(fw):
    rig = Rig(fw)
    rig.run(500)
    rig.answer = None
    rig.run(5000)  # nothing for 5 s
    rig.press_on()
    assert rig.unit.power_on is False


def test_power_never_comes_on_without_a_button_press(fw):
    rig = Rig(fw)
    rig.run(120_000)  # two minutes of a healthy controller saying "on"
    assert rig.unit.power_on is False
    assert True not in rig.relay_calls


def test_an_on_button_held_since_boot_does_not_switch_on(fw):
    rig = Rig(fw)
    rig.run(3000, on=True)  # stuck or held down from the start
    assert rig.unit.power_on is False


def test_a_stuck_on_button_does_not_switch_on_again_after_off(fw):
    rig = Rig(fw)
    rig.run(100)
    rig.run(300, on=True)
    assert rig.unit.power_on is True
    rig.run(200, on=True, off=True)  # OFF pressed, ON still stuck down
    assert rig.unit.power_on is False
    rig.run(10_000, on=True)  # OFF released, ON never released
    assert rig.unit.power_on is False


def test_a_short_glitch_on_the_on_button_is_ignored(fw):
    rig = Rig(fw)
    rig.run(100)
    rig.run(20, on=True)  # shorter than the debounce time
    rig.run(300)
    assert rig.unit.power_on is False


def test_on_with_off_pressed_does_nothing(fw):
    rig = Rig(fw)
    rig.run(100)
    rig.run(300, on=True, off=True)
    assert rig.unit.power_on is False
    assert True not in rig.relay_calls


# ---- switching off ---------------------------------------------------------


def test_off_button_switches_off_at_once(fw):
    rig = Rig(fw).power_up()
    rig.run(30, off=True, step=5)  # not even debounced: raw press is enough
    assert rig.unit.power_on is False
    assert rig.relay is False
    assert rig.leds == (False, True)


def test_off_button_held_keeps_the_power_off_whatever_else_happens(fw):
    rig = Rig(fw).power_up()
    rig.run(3000, off=True)
    rig.press_on()  # no effect, OFF is still down (press_on releases OFF, so hold it)
    rig.run(500, on=True, off=True)
    assert rig.unit.power_on is False


def test_off_tells_the_controller_straight_away(fw):
    rig = Rig(fw).power_up()
    rig.run(500)
    before = len(rig.statuses)
    rig.run(30, off=True)
    assert len(rig.statuses) == before + 1
    assert rig.statuses[-1][1] == "off"


def test_controller_answering_off_switches_off(fw):
    rig = Rig(fw).power_up()
    rig.answer = "off"
    rig.run(2500)
    assert rig.unit.power_on is False
    assert rig.relay is False


def test_controller_sending_off_unasked_switches_off_at_once(fw):
    rig = Rig(fw).power_up()
    rig.inject(fw.encode_frame("PI", "off", 0))
    rig.run(10)
    assert rig.unit.power_on is False


@pytest.mark.parametrize("seq", [0, 1, 7, 65535])
def test_an_off_command_works_with_any_sequence_number(fw, seq):
    rig = Rig(fw).power_up()
    rig.inject(fw.encode_frame("PI", "off", seq))
    rig.run(10)
    assert rig.unit.power_on is False


def test_after_off_the_power_stays_off_until_the_button(fw):
    rig = Rig(fw).power_up()
    rig.press_off()
    rig.run(60_000)
    assert rig.unit.power_on is False


def test_on_is_locked_out_for_a_moment_after_off(fw):
    rig = Rig(fw).power_up()
    rig.press_off()
    rig.press_on(hold=100)  # ~0.3 s after OFF: too soon
    assert rig.unit.power_on is False
    rig.run(3000)
    rig.press_on()
    assert rig.unit.power_on is True


def test_after_the_controller_said_off_on_needs_a_new_on_answer(fw):
    rig = Rig(fw).power_up()
    rig.answer = "off"
    rig.run(2500)
    assert rig.unit.power_on is False
    rig.run(4000)
    rig.press_on()
    assert rig.unit.power_on is False  # the controller still says off
    rig.answer = "on"
    rig.run(4000)  # the controller now says on
    rig.press_on()
    assert rig.unit.power_on is True


# ---- no answer: 5 tries, 10 seconds -----------------------------------------------


def test_five_unanswered_statuses_switch_the_power_off(fw):
    rig = Rig(fw).power_up()
    rig.run(1000)
    rig.answer = None
    base = rig.last_answered_status
    while rig.unit.power_on and rig.now - base < 20_000:
        rig.run(5)
    assert rig.unit.power_on is False
    assert rig.relay is False
    # five more statuses (2 s apart) each unanswered, the last given 0.5 s:
    # about 10 seconds after the last one that was answered
    missed = [t for t, _, _ in rig.statuses if t > base]
    assert len(missed) == 5
    assert 9_500 <= rig.now - base <= 10_700


def test_it_takes_five_misses_not_four(fw):
    rig = Rig(fw).power_up()
    rig.run(1000)
    rig.answer = None
    rig.run(7_900)  # four statuses went unanswered, a fifth is about to
    assert rig.unit.power_on is True
    rig.answer = "on"
    rig.run(4000)  # an answer arrives: the count starts again
    assert rig.unit.power_on is True
    rig.answer = None
    rig.run(7_900)
    assert rig.unit.power_on is True  # fresh count: 4 misses again


def test_four_missed_statuses_then_an_answer_keeps_the_power_on(fw):
    rig = Rig(fw).power_up()
    rig.answer = None
    rig.run(7000)
    rig.answer = "on"
    rig.run(30_000)
    assert rig.unit.power_on is True


def test_an_answer_that_is_only_late_still_counts(fw):
    rig = Rig(fw, latency=900)  # slower than the 0.5 s reply window
    rig.run(100)
    rig.press_on()
    assert rig.unit.power_on is False  # no answer yet: refused. wait for one
    rig.run(3000)
    rig.press_on()
    assert rig.unit.power_on is True
    rig.run(60_000)
    assert rig.unit.power_on is True  # every answer is late, none is missing


def test_a_wrong_sequence_number_is_not_an_answer(fw):
    rig = Rig(fw, answer=None).run(500)
    rig.inject(fw.encode_frame("PI", "on", 999))
    rig.run(3000)
    rig.press_on()
    assert rig.unit.power_on is False


def test_an_answer_with_a_bad_checksum_is_not_an_answer(fw):
    rig = Rig(fw, answer=None).run(500)
    seq = rig.statuses[-1][2]
    good = fw.encode_frame("PI", "on", seq)
    bad = good[:-3] + (b"00" if good[-3:-1] != b"00" else b"11") + b"\n"
    rig.inject(bad)
    rig.run(100)
    rig.press_on()
    assert rig.unit.power_on is False


def test_an_old_answer_cannot_be_replayed(fw):
    rig = Rig(fw).power_up()
    old = fw.encode_frame("PI", "on", rig.statuses[-1][2])
    rig.answer = None
    for _ in range(30):
        rig.inject(old)  # a stuck line repeating the last good answer
        rig.run(500)
    assert rig.unit.power_on is False


def test_tx_wired_back_to_rx_looks_like_silence(fw):
    """the unit hears its own statuses. they are not answers"""
    rig = Rig(fw).power_up()
    rig.answer = None
    for _ in range(300):
        rig.run(50)
        rig.inject(b"".join(rig.uart.sent[-3:]))
    assert rig.unit.power_on is False


def test_line_noise_is_not_an_answer_and_cannot_overflow(fw):
    rig = Rig(fw, answer=None).run(500)
    rng = random.Random(1)
    for _ in range(400):
        rig.inject(bytes(rng.randrange(256) for _ in range(40)))
        rig.run(20)
    assert len(rig.unit._buf) <= fw.MAX_LINE + 40
    rig.press_on()
    assert rig.unit.power_on is False


def test_frames_split_across_reads_are_reassembled(fw):
    rig = Rig(fw, answer=None).run(100)
    seq = rig.statuses[-1][2]
    frame = fw.encode_frame("PI", "on", seq)
    rig.inject(frame[:7])
    rig.run(10)
    rig.inject(frame[7:])
    rig.run(50)
    rig.press_on()
    assert rig.unit.power_on is True


# ---- robustness ---------------------------------------------------------------


def test_relay_is_rewritten_every_pass(fw):
    rig = Rig(fw).power_up()
    before = len(rig.relay_calls)
    rig.run(50)
    assert len(rig.relay_calls) >= before + 5
    assert set(rig.relay_calls[before:]) == {True}


def test_timers_survive_the_ticks_counter_wrapping(fw):
    rig = Rig(fw, start=WRAP - 15_000)  # wraps mid-test
    rig.run(100)
    rig.press_on()
    assert rig.unit.power_on is True
    rig.run(60_000)  # runs across the wrap with answers: stays on
    assert rig.unit.power_on is True
    gaps = [b[0] - a[0] for a, b in zip(rig.statuses, rig.statuses[1:])]
    # (the first gap is shorter: power coming on sends a status at once)
    assert len(gaps) > 20 and all(abs(g - 2000) <= 5 for g in gaps[1:])
    rig.answer = None
    base = rig.last_answered_status
    while rig.unit.power_on and rig.now - base < 20_000:
        rig.run(5)
    assert 9_500 <= rig.now - base <= 10_700


def test_random_chaos_never_switches_the_power_on_without_a_button_press(fw):
    """garbage, valid frames, silence and OFF presses, in any order: the
    relay only ever goes on in the pass where the ON button was pressed"""
    for seed in range(40):
        rng = random.Random(seed)
        rig = Rig(fw, answer=rng.choice(["on", "off", None]))
        on_edges_enabled = False
        for _ in range(600):
            action = rng.randrange(9)
            if action == 0:
                rig.inject(
                    bytes(rng.randrange(256) for _ in range(rng.randrange(1, 60)))
                )
            elif action == 1:
                rig.inject(
                    fw.encode_frame(
                        "PI", rng.choice(["on", "off"]), rng.randrange(0, 70000 % 65536)
                    )
                )
            elif action == 2:
                rig.answer = rng.choice(["on", "off", None])
            elif action == 3:
                rig.run(rng.randrange(1, 400), off=True)
            before = len(rig.relay_calls)
            was_on = rig.unit.power_on
            rig.run(rng.randrange(5, 700), on=False, off=False)
            if not was_on and rig.unit.power_on:
                pytest.fail("power came on without the ON button (seed %d)" % seed)
            assert not (rig.unit.power_on and not was_on)
            assert True not in rig.relay_calls[before:] or was_on
        assert on_edges_enabled is False


# ---- the hardware wiring in main() ---------------------------------------------------


class FakePin:
    OUT = 1
    IN = 0
    PULL_UP = 2
    instances = {}

    def __init__(self, number, mode=None, pull=None, value=None):
        self.number = number
        self.mode = mode
        self.level = 0 if value is None else value
        self.history = [] if value is None else [value]
        FakePin.instances[number] = self

    def value(self, v=None):
        if v is None:
            return self.level
        self.level = v
        self.history.append(v)


class Machine:
    resets = 0

    class UART:
        def __init__(self, *a, **k):
            self.args = (a, k)
            Machine.uart = self

        def any(self):
            return 0

        def read(self):
            return b""

        def write(self, data):
            pass

    class WDT:
        feeds = 0

        def __init__(self, timeout):
            Machine.wdt_timeout = timeout

        def feed(self):
            Machine.WDT.feeds += 1

    class SPI:
        reads = []

        def __init__(self, bus, **kwargs):
            self.bus, self.kwargs = bus, kwargs
            Machine.spi = self

        def read(self, n):
            Machine.SPI.reads.append(n)
            # the chip select must be low while the chip is read
            Machine.cs_when_read = FakePin.instances[17].level
            return Machine.spi_word

    Pin = FakePin
    spi_word = bytes(4)

    @staticmethod
    def reset():
        Machine.resets += 1


@pytest.fixture
def hw(fw, monkeypatch):
    FakePin.instances = {}
    Machine.resets = 0
    Machine.WDT.feeds = 0
    module = types.ModuleType("machine")
    for name in ("Pin", "UART", "WDT", "SPI", "reset"):
        setattr(module, name, getattr(Machine, name))
    monkeypatch.setitem(sys.modules, "machine", module)
    state = {"loops": 0, "error": RuntimeError("boom"), "limit": 50}

    def sleep_ms(ms):
        state["loops"] += 1
        if state["loops"] >= state["limit"] and not state.get("raised"):
            state["raised"] = True
            raise state["error"]

    monkeypatch.setattr(
        time, "ticks_ms", lambda: 1000 + state["loops"] * 5, raising=False
    )
    monkeypatch.setattr(time, "sleep_ms", sleep_ms, raising=False)
    return state


def test_main_sets_the_relay_off_first_and_feeds_the_watchdog(fw, hw):
    with pytest.raises(StopIteration if False else RuntimeError):
        hw["limit"] = 20
        fw.main()
    relay = FakePin.instances[fw.PIN_RELAY]
    assert relay.history[0] == 0  # created already off
    assert relay.level == 0
    assert Machine.wdt_timeout == fw.WDT_MS
    assert Machine.WDT.feeds >= 19


def test_main_an_error_switches_the_relay_off_and_resets_the_board(fw, hw):
    # the error happens while the power is on
    hw["limit"] = 30
    original = fw.FailsafeUnit.poll

    def poll_then_crash(self, now, on, off):
        self.power_on = True  # pretend it was on
        self.relay_write(True)
        original(self, now, on, off)

    fw.FailsafeUnit.poll = poll_then_crash
    try:
        with pytest.raises(RuntimeError):
            fw.main()
    finally:
        fw.FailsafeUnit.poll = original
    assert FakePin.instances[fw.PIN_RELAY].level == 0
    assert Machine.resets == 1


def test_main_ctrl_c_leaves_the_relay_off_without_resetting(fw, hw):
    hw["error"] = KeyboardInterrupt()
    hw["limit"] = 10
    with pytest.raises(KeyboardInterrupt):
        fw.main()
    assert FakePin.instances[fw.PIN_RELAY].level == 0
    assert Machine.resets == 0


def test_main_active_low_relay_is_off_when_high(fw, hw, monkeypatch):
    monkeypatch.setattr(fw, "RELAY_ACTIVE_HIGH", False)
    hw["limit"] = 10
    with pytest.raises(RuntimeError):
        fw.main()
    relay = FakePin.instances[fw.PIN_RELAY]
    assert relay.history[0] == 1 and relay.level == 1


def test_main_buttons_read_zero_when_pressed(fw, hw):
    """wired to ground: 1 = released, 0 = pressed. an ON press with no
    controller answer is refused, which blinks the OFF led"""
    hw["limit"] = 150
    original = FakePin.value

    def value(self, v=None):
        if v is None and self.number == fw.PIN_BTN_ON:
            return 0 if 40 <= hw["loops"] < 70 else 1
        if v is None and self.number == fw.PIN_BTN_OFF:
            return 1
        return original(self, v)

    FakePin.value = value
    try:
        with pytest.raises(RuntimeError):
            fw.main()
    finally:
        FakePin.value = original
    led_off = FakePin.instances[fw.PIN_LED_OFF]
    assert 0 in led_off.history  # blinked: the press was seen and refused
    assert FakePin.instances[fw.PIN_RELAY].level == 0


# ---- it is valid MicroPython ----------------------------------------------------------


def test_firmware_compiles_with_the_micropython_cross_compiler(tmp_path):
    pytest.importorskip("mpy_cross")
    import subprocess

    out = tmp_path / "main.mpy"
    result = subprocess.run(
        [sys.executable, "-m", "mpy_cross", PICO_MAIN, "-o", str(out)],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert out.stat().st_size > 0


def test_firmware_uses_only_micropython_time_and_machine_calls():
    """a guard against CPython-only habits creeping into the firmware"""
    source = open(PICO_MAIN).read()
    for forbidden in (
        "time.time(",
        "time.sleep(",
        "import typing",
        "dataclass",
        "import enum",
        ' f"',
        '(f"',
    ):
        assert forbidden not in source


# ---- the unit's own thermocouple --------------------------------------------------------


@pytest.mark.parametrize(
    "temp", [0.25, 25.0, 100.75, 1259.75, 1260.0, 1350.0, -0.25, -5.25, -100.0]
)
def test_decoding_a_reading(fw, temp):
    assert fw.decode_max31855(tc_word(temp)) == (temp, None)


@pytest.mark.parametrize(
    "raw,code",
    [
        (tc_word(0, fault=1), "OC"),
        (tc_word(0, fault=2), "SCG"),
        (tc_word(0, fault=4), "SCV"),
        (
            tc_word(500, fault=1),
            "OC",
        ),  # the fault wins over what the temperature bits say
        (
            tc_word(500, fault=0)
            and (int.from_bytes(tc_word(500), "big") | 0x10000).to_bytes(4, "big"),
            "ERR",
        ),
        (b"\x00\x00\x00\x00", "ERR"),  # a data line stuck low
        (b"\xff\xff\xff\xff", "ERR"),  # stuck high
        (
            (int.from_bytes(tc_word(500), "big") | 0x8).to_bytes(4, "big"),
            "ERR",
        ),  # reserved bit
        ((int.from_bytes(tc_word(500), "big") | 0x20000).to_bytes(4, "big"), "ERR"),
        (b"\x00\x01", "ERR"),
        (b"", "ERR"),
        (None, "ERR"),
    ],
)
def test_decoding_a_fault_or_garbage(fw, raw, code):
    assert fw.decode_max31855(raw) == (None, code)


def test_decoding_a_temperature_that_cannot_be_real(fw):
    assert fw.decode_max31855(tc_word(1900)) == (None, "ERR")  # off the 1800 C end
    assert fw.decode_max31855(tc_word(-150)) == (None, "ERR")


def test_without_a_thermocouple_the_unit_works_as_before_and_reports_na(fw):
    rig = Rig(fw).power_up()
    rig.run(3000)
    assert rig.unit.power_on
    assert {t for t, _ in rig.reports()} == {"NA"}


def test_status_carries_the_reading(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = 812.25
    rig.run(2500)
    assert rig.reports()[-1] == ("812.25", "none")


def test_status_reports_the_median_so_a_spike_does_not_get_through(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = 500.0
    rig.run(1000)
    rig.tc_value = 1100.0  # one bad read
    rig.run(250)
    rig.tc_value = 500.0
    rig.run(700)
    rig.unit.send_status(rig.now)
    rig._controller()
    assert rig.reports()[-1][0] == "500.00"


def test_status_says_why_there_is_no_reading(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = tc_word(0, fault=1)
    rig.run(2300)
    assert rig.reports()[-1][0] == "OC"
    rig.tc_value = RuntimeError("spi")
    rig.run(2300)
    assert rig.reports()[-1][0] == "ERR"


def test_an_unreadable_thermocouple_never_crashes_the_unit(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = OSError("bus")
    rig.run(20_000)
    assert rig.unit.power_on is False and rig.relay is False


def test_the_negative_reading_is_formatted_with_its_sign(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = -5.25
    rig.run(2500)
    assert rig.reports()[-1][0] == "-5.25"


# switching on needs a good reading, below the limit


def test_on_is_refused_with_no_thermocouple_reading(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = b"\x00\x00\x00\x00"  # nothing connected
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is False
    assert "ON refused" in rig.log


@pytest.mark.parametrize("fault", [1, 2, 4])
def test_on_is_refused_while_the_thermocouple_reports_a_fault(fw, fault):
    rig = Rig(fw, tc=True)
    rig.tc_value = tc_word(0, fault=fault)
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is False


def test_on_is_accepted_with_a_good_reading_below_the_limit(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = 1259.75
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is True


@pytest.mark.parametrize("temp", [1260.0, 1260.25, 1300.0])
def test_on_is_refused_at_or_over_the_limit(fw, temp):
    rig = Rig(fw, tc=True)
    rig.tc_value = temp
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is False


def test_on_works_again_once_it_has_cooled(fw):
    rig = Rig(fw, tc=True)
    rig.tc_value = 1300.0
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is False
    rig.tc_value = 1200.0
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on is True


def test_on_is_refused_when_the_last_good_reading_is_old(fw):
    rig = Rig(fw, tc=True)
    rig.run(500)
    rig.tc_value = tc_word(0, fault=1)
    rig.run(2600)  # fault for longer than a reading stays fresh
    rig.press_on()
    assert rig.unit.power_on is False


# the limit: fixed, and not the controller's to change


def power_up_with_tc(fw, temp=25.0, **kw):
    rig = Rig(fw, tc=True, **kw)
    rig.tc_value = temp
    rig.run(500)
    rig.press_on()
    assert rig.unit.power_on, "setup failed"
    return rig


def test_the_limit_is_1260_degrees(fw):
    assert fw.TC_MAX_C == 1260


def test_power_is_cut_when_the_thermocouple_reaches_the_limit(fw):
    rig = power_up_with_tc(fw, 1200.0)
    rig.run(2000)
    assert rig.unit.power_on
    rig.tc_value = 1260.0
    start = rig.now
    while rig.unit.power_on and rig.now - start < 5000:
        rig.run(5)
    assert rig.unit.power_on is False
    assert rig.relay is False
    assert rig.now - start <= 1000  # three reads, 0.25 s apart
    assert rig.reports()[-1] == ("1260.00", "hot")  # and it says so at once


def test_a_reading_just_under_the_limit_does_not_cut(fw):
    rig = power_up_with_tc(fw, 1259.75)
    rig.run(30_000)
    assert rig.unit.power_on


def test_the_cut_does_not_depend_on_the_controller(fw):
    rig = power_up_with_tc(fw, 1000.0)  # the controller keeps answering "on"
    rig.tc_value = 1300.0
    rig.run(1500)
    assert rig.unit.power_on is False
    assert rig.answer == "on"


def test_a_single_hot_read_is_ignored_but_three_in_a_row_are_not(fw):
    rig = power_up_with_tc(fw, 1000.0)
    for _ in range(10):
        rig.tc_value = 1400.0
        rig.run(250)  # one read
        rig.tc_value = 1000.0
        rig.run(500)
    assert rig.unit.power_on
    rig.tc_value = 1400.0
    rig.run(1000)
    assert rig.unit.power_on is False


def test_a_hot_reading_is_not_hidden_by_the_median(fw):
    rig = power_up_with_tc(fw, 1000.0)
    rig.tc_value = 1270.0
    rig.run(800)
    assert rig.unit.power_on is False


def test_the_unit_stays_off_while_hot_whatever_is_pressed(fw):
    rig = power_up_with_tc(fw, 1000.0)
    rig.tc_value = 1300.0
    rig.run(1500)
    for _ in range(5):
        rig.press_on()
        rig.run(3000)
        assert rig.unit.power_on is False


# a thermocouple that stops working


def test_power_is_cut_after_five_seconds_without_a_valid_reading(fw):
    rig = power_up_with_tc(fw, 800.0)
    rig.run(2000)
    rig.tc_value = tc_word(0, fault=1)  # a broken wire
    start = rig.now
    while rig.unit.power_on and rig.now - start < 10_000:
        rig.run(5)
    assert rig.unit.power_on is False
    assert 4_500 <= rig.now - start <= 5_800
    assert rig.reports()[-1][1] == "tc"


def test_a_short_gap_in_readings_does_not_cut(fw):
    rig = power_up_with_tc(fw, 800.0)
    rig.tc_value = tc_word(0, fault=1)
    rig.run(3500)
    rig.tc_value = 800.0
    rig.run(30_000)
    assert rig.unit.power_on


def test_a_data_line_that_dies_reads_as_a_dead_thermocouple(fw):
    rig = power_up_with_tc(fw, 800.0)
    rig.tc_value = b"\xff\xff\xff\xff"
    rig.run(7000)
    assert rig.unit.power_on is False


# why the power went off


def test_the_reason_is_reported(fw):
    rig = power_up_with_tc(fw, 800.0)
    assert rig.reports()[-1][1] == "none"
    rig.press_off()
    assert rig.reports()[-1][1] == "button"
    rig.run(3000)
    rig.press_on()
    assert (
        rig.unit.power_on and rig.reports()[-1][1] == "none"
    )  # cleared when switched on
    rig.answer = "off"
    rig.run(2500)
    assert rig.reports()[-1][1] == "pi"
    rig.answer = "on"
    rig.run(4000)
    rig.press_on()
    assert rig.unit.power_on
    rig.answer = None
    rig.run(12_000)
    assert rig.unit.power_on is False and rig.reports()[-1][1] == "link"


# the wiring in main()


def test_main_reads_the_thermocouple_over_spi0_with_the_chip_select(fw, hw):
    hw["limit"] = 60
    Machine.spi_word = tc_word(25.0)
    Machine.SPI.reads = []
    with pytest.raises(RuntimeError):
        fw.main()
    assert Machine.spi.bus == 0
    assert Machine.spi.kwargs["sck"].number == fw.PIN_TC_SCK == 18
    assert Machine.spi.kwargs["miso"].number == fw.PIN_TC_MISO == 16
    assert Machine.SPI.reads and set(Machine.SPI.reads) == {4}
    assert Machine.cs_when_read == 0  # selected while reading
    cs = FakePin.instances[fw.PIN_TC_CS]
    assert cs.level == 1 and cs.history[0] == 1  # idle high, from the start


def test_main_a_unit_without_a_thermocouple_does_not_touch_spi(fw, hw, monkeypatch):
    monkeypatch.setattr(fw, "TC_ENABLED", False)
    hw["limit"] = 20
    Machine.SPI.reads = []
    with pytest.raises(RuntimeError):
        fw.main()
    assert Machine.SPI.reads == [] and fw.PIN_TC_CS not in FakePin.instances


def test_the_thermocouple_pins_do_not_clash_with_the_others(fw):
    pins = [
        fw.PIN_UART_TX,
        fw.PIN_UART_RX,
        fw.PIN_BTN_ON,
        fw.PIN_BTN_OFF,
        fw.PIN_LED_ON,
        fw.PIN_LED_OFF,
        fw.PIN_RELAY,
        fw.PIN_TC_SCK,
        fw.PIN_TC_MISO,
        fw.PIN_TC_CS,
        19,
    ]
    assert len(pins) == len(set(pins))
