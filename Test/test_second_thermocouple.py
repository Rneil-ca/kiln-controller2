"""Tests for the optional second thermocouple: wiring it up on a shared
SPI bus, and the checks that stop a firing when it is unhealthy or
disagrees with the first thermocouple."""

import json
import os
import sys
import threading
import types

import pytest

import config
import lib.oven as oven_module
from lib.alerts import ALERTS, AlertManager, AlertStore
from lib.oven import Oven, OvenNotReadyError, Profile, RealBoard, TempSensorReal
from lib.temp import to_c

########################################################################
# helpers
########################################################################


class Status:
    def __init__(self):
        self.errors = 0

    def over_error_limit(self):
        return self.errors > 0

    def error_percent(self):
        return 50.0

    def duty_cycle_errors(self):
        return self.errors


class Sensor:
    def __init__(self, temp_c, ready=True):
        self.temp = temp_c
        self.ready = ready
        self.stale = 0
        self.status = Status()

    def temperature(self):
        return self.temp

    def seconds_since_good_read(self):
        return self.stale

    def has_reading(self):
        return self.ready


class Board:
    def __init__(self, t1, t2=None):
        self.temp_sensor = Sensor(t1)
        if t2 is not None:
            self.temp_sensor2 = Sensor(t2)


class Sink:
    def __init__(self):
        self.calls = []

    def deliver(self, alert_id, label, criticality, context):
        self.calls.append((alert_id, context))


def fast_profile():
    path = os.path.join(os.path.dirname(__file__), "test-fast.json")
    with open(path) as infile:
        return Profile(json.dumps(json.load(infile)))


@pytest.fixture(autouse=True)
def defaults(monkeypatch):
    monkeypatch.setattr(config, "automatic_restarts", False)
    monkeypatch.setattr(config, "thermocouple_offset", 0)
    monkeypatch.setattr(config, "temp_scale", "f")
    monkeypatch.setattr(config, "thermocouple_max_difference", 100, raising=False)
    monkeypatch.setattr(config, "ignore_tc_mismatch", False, raising=False)
    monkeypatch.setattr(config, "ignore_tc_stale_reading", False, raising=False)
    monkeypatch.setattr(config, "ignore_tc_too_many_errors", False, raising=False)


def make_oven(t1_f, t2_f=None, state="RUNNING"):
    manager = AlertManager(AlertStore(state_file="/nonexistent/alerts.json"))
    sink = Sink()
    manager.add_sink(sink)
    oven = Oven()
    oven.board = Board(to_c(t1_f), None if t2_f is None else to_c(t2_f))
    oven.set_alert_manager(manager)
    oven.state = state
    oven.profile = fast_profile()
    return oven, sink


def alert_ids(sink):
    return [c[0] for c in sink.calls]


########################################################################
# comparing the two thermocouples
########################################################################


def test_alert_is_registered_as_critical():
    entry = [a for a in ALERTS if a["id"] == "tc_mismatch"][0]
    assert entry["criticality"] == "critical"


def test_disagreement_over_the_limit_aborts_and_alerts():
    oven, sink = make_oven(1000, 1150)
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert oven.end_reasons[oven.run_sequence] == "thermocouples disagree"
    ids = alert_ids(sink)
    assert "tc_mismatch" in ids
    context = dict(sink.calls)[("tc_mismatch")]
    assert context["limit"] == 100
    assert context["difference"] == pytest.approx(150, abs=0.2)
    assert context["temperature"] == pytest.approx(1000, abs=0.2)
    assert context["temperature2"] == pytest.approx(1150, abs=0.2)


def test_the_second_one_reading_lower_also_trips():
    oven, sink = make_oven(1150, 1000)
    oven.reset_if_emergency()
    assert oven.state == "IDLE"


def test_difference_within_the_limit_keeps_firing():
    oven, sink = make_oven(1000, 1090)
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    assert "tc_mismatch" not in alert_ids(sink)


def test_limit_is_a_difference_in_display_degrees_not_a_temperature(monkeypatch):
    # 100 F of difference is 55.6 C of difference, not 37.8 C
    monkeypatch.setattr(config, "temp_scale", "f")
    oven, _ = make_oven(1000, 1000)
    oven.board.temp_sensor.temp = 500.0
    oven.board.temp_sensor2.temp = 500.0 + 50.0  # 90 F apart: fine
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    oven.board.temp_sensor2.temp = 500.0 + 60.0  # 108 F apart: trips
    oven.reset_if_emergency()
    assert oven.state == "IDLE"


def test_limit_in_celsius(monkeypatch):
    monkeypatch.setattr(config, "temp_scale", "c")
    monkeypatch.setattr(config, "thermocouple_max_difference", 40)
    oven, _ = make_oven(1000, 1000)
    oven.board.temp_sensor.temp = 500.0
    oven.board.temp_sensor2.temp = 535.0
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    oven.board.temp_sensor2.temp = 545.0
    oven.reset_if_emergency()
    assert oven.state == "IDLE"


def test_ignore_flag_alerts_but_keeps_firing(monkeypatch):
    monkeypatch.setattr(config, "ignore_tc_mismatch", True)
    oven, sink = make_oven(1000, 1500)
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    assert "tc_mismatch" in alert_ids(sink)


def test_limit_zero_only_monitors_health(monkeypatch):
    monkeypatch.setattr(config, "thermocouple_max_difference", 0)
    oven, sink = make_oven(1000, 2000)
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    assert "tc_mismatch" not in alert_ids(sink)


def test_setting_missing_from_an_old_config_is_treated_as_off(monkeypatch):
    monkeypatch.delattr(config, "thermocouple_max_difference")
    oven, _ = make_oven(1000, 2000)
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"


def test_no_second_thermocouple_changes_nothing():
    oven, sink = make_oven(1000)
    assert oven.second_sensor() is None
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    assert sink.calls == []


def test_not_compared_while_idle():
    oven, sink = make_oven(1000, 2000, state="IDLE")
    oven.reset_if_emergency()
    assert "tc_mismatch" not in alert_ids(sink)


def test_paused_firing_is_checked_too():
    oven, _ = make_oven(1000, 2000, state="PAUSED")
    oven.reset_if_emergency()
    assert oven.state == "IDLE"


########################################################################
# a second thermocouple that cannot vouch
########################################################################


def test_second_sensor_gone_stale_aborts(monkeypatch):
    oven, sink = make_oven(1000, 1000)
    oven.board.temp_sensor2.stale = 120
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert oven.end_reasons[oven.run_sequence] == "thermocouple 2 reading stale"
    assert dict(sink.calls)["tc_failure"]["sensor"] == 2


def test_second_sensor_stale_respects_the_ignore_flag(monkeypatch):
    monkeypatch.setattr(config, "ignore_tc_stale_reading", True)
    oven, sink = make_oven(1000, 1000)
    oven.board.temp_sensor2.stale = 120
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    assert "tc_failure" in alert_ids(sink)


def test_second_sensor_too_many_errors_aborts():
    oven, sink = make_oven(1000, 1000)
    oven.board.temp_sensor2.status.errors = 5
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert oven.end_reasons[oven.run_sequence] == "too many errors on thermocouple 2"


def test_second_sensor_too_many_errors_respects_the_ignore_flag(monkeypatch):
    monkeypatch.setattr(config, "ignore_tc_too_many_errors", True)
    oven, _ = make_oven(1000, 1000)
    oven.board.temp_sensor2.status.errors = 5
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"


########################################################################
# over-temperature uses the hotter sensor
########################################################################


def test_shutoff_temp_applies_to_the_hotter_thermocouple(monkeypatch):
    # mismatch ignored so this only exercises the shutoff
    monkeypatch.setattr(config, "ignore_tc_mismatch", True)
    oven, sink = make_oven(1000, config.emergency_shutoff_temp + 50)
    oven.reset_if_emergency()
    assert "emergency_shutoff" in alert_ids(sink)
    assert oven.state == "IDLE"


def test_shutoff_temp_when_the_first_is_the_hotter_one(monkeypatch):
    monkeypatch.setattr(config, "ignore_tc_mismatch", True)
    oven, sink = make_oven(config.emergency_shutoff_temp + 50, 1000)
    oven.reset_if_emergency()
    assert "emergency_shutoff" in alert_ids(sink)


def test_hottest_temp_survives_a_second_sensor_that_raises():
    oven, _ = make_oven(1000, 1000)

    def boom():
        raise OSError("gone")

    oven.board.temp_sensor2.temperature = boom
    assert oven._hottest_temp() == pytest.approx(to_c(1000))


########################################################################
# starting a run, reporting
########################################################################


def test_run_waits_for_both_sensors_to_have_a_reading():
    oven, _ = make_oven(1000, 1000, state="IDLE")
    oven.board.temp_sensor2.ready = False
    assert oven.sensor_ready() is False
    with pytest.raises(OvenNotReadyError):
        oven.run_profile(fast_profile())
    oven.board.temp_sensor2.ready = True
    oven.run_profile(fast_profile())
    assert oven.state == "RUNNING"


def test_mismatch_is_not_judged_before_the_second_sensor_reads():
    oven, sink = make_oven(1000, 2000)
    oven.board.temp_sensor2.ready = False
    oven.reset_if_emergency()
    assert "tc_mismatch" not in alert_ids(sink)


def test_state_reports_the_second_temperature_only_when_fitted():
    oven, _ = make_oven(1000, 1200, state="IDLE")
    assert oven.get_state()["temperature2"] == pytest.approx(1200, abs=0.2)
    oven, _ = make_oven(1000, state="IDLE")
    assert "temperature2" not in oven.get_state()


########################################################################
# hardware wiring (SPI bus shared, own chip select)
########################################################################


class FakePin:
    def __init__(self, pin):
        self.pin = pin


@pytest.fixture
def hardware(monkeypatch):
    monkeypatch.setattr(
        oven_module,
        "digitalio",
        types.SimpleNamespace(DigitalInOut=FakePin, Direction=types.SimpleNamespace(OUTPUT=1)),
    )
    spi_made = []

    def make_spi(*a, **k):
        spi_made.append(1)
        return "spi-bus"

    monkeypatch.setattr(oven_module, "bitbangio", types.SimpleNamespace(SPI=make_spi))
    for name, value in dict(spi_sclk=1, spi_mosi=2, spi_miso=3, spi_cs=4).items():
        monkeypatch.setattr(config, name, value, raising=False)
    monkeypatch.setattr(config, "sensor_time_wait", 2, raising=False)
    monkeypatch.setattr(config, "temperature_average_samples", 5, raising=False)
    monkeypatch.setattr(config, "max31855", 1, raising=False)
    monkeypatch.setattr(config, "max31856", 0, raising=False)
    return spi_made


class GoodTC:
    temperature_NIST = 25.0

    def __init__(self, spi, cs):
        self.spi, self.cs = spi, cs


def test_second_sensor_uses_its_own_chip_select_on_the_same_bus(monkeypatch, hardware):
    monkeypatch.setitem(sys.modules, "adafruit_max31855", types.SimpleNamespace(MAX31855=GoodTC))
    monkeypatch.setattr(config, "spi_cs2", 17, raising=False)
    first = oven_module.Max31855()
    board = RealBoard.__new__(RealBoard)
    board.temp_sensor = first
    second = board.choose_second_tempsensor()

    assert isinstance(second, oven_module.Max31855)
    assert second.cs.pin == 17 and first.cs.pin == 4
    assert second.spi is first.spi and hardware == [1]  # the bus was opened once
    assert second.bus_lock is first.bus_lock
    assert second.thermocouple.cs is second.cs
    assert second.name == "thermocouple 2" and first.name == "thermocouple"
    assert second.temptracker is not first.temptracker
    assert second.status is not first.status


def test_no_spi_cs2_means_no_second_sensor(monkeypatch, hardware):
    monkeypatch.delattr(config, "spi_cs2", raising=False)
    board = RealBoard.__new__(RealBoard)
    board.temp_sensor = object()
    assert board.choose_second_tempsensor() is None


def test_board_starts_both_sensor_threads():
    started = []

    class S:
        def __init__(self, n):
            self.n = n

        def start(self):
            started.append(self.n)

    board = RealBoard.__new__(RealBoard)
    board.name = "x"
    board.temp_sensor = S(1)
    board.temp_sensor2 = S(2)
    oven_module.Board.__init__(board)
    assert started == [1, 2]

    started.clear()
    board = RealBoard.__new__(RealBoard)
    board.name = "x"
    board.temp_sensor = S(1)
    oven_module.Board.__init__(board)  # no second sensor
    assert started == [1]


def test_max31856_second_sensor_can_use_its_own_type(monkeypatch, hardware):
    made = []

    class TC56:
        fault = {}
        temperature = 20.0
        noise_rejection = 60

        def __init__(self, spi, cs, thermocouple_type=None):
            made.append((cs.pin, thermocouple_type))

    monkeypatch.setitem(sys.modules, "adafruit_max31856", types.SimpleNamespace(MAX31856=TC56))
    monkeypatch.setattr(config, "max31855", 0, raising=False)
    monkeypatch.setattr(config, "max31856", 1, raising=False)
    monkeypatch.setattr(config, "thermocouple_type", "K", raising=False)
    monkeypatch.setattr(config, "ac_freq_50hz", False, raising=False)
    monkeypatch.setattr(config, "spi_cs2", 17, raising=False)
    monkeypatch.setattr(config, "thermocouple_type_2", "S", raising=False)
    first = oven_module.Max31856()
    board = RealBoard.__new__(RealBoard)
    board.temp_sensor = first
    board.choose_second_tempsensor()
    assert made == [(4, "K"), (17, "S")]

    monkeypatch.delattr(config, "thermocouple_type_2")
    board.choose_second_tempsensor()
    assert made[-1] == (17, "K")  # falls back to the first one's type


def test_reads_on_a_shared_bus_do_not_overlap(hardware):
    """two sensor threads must not be in a transfer at the same time"""
    lock = threading.Lock()
    inside = []
    overlaps = []

    class Probe(TempSensorReal):
        def raw_temp(self):
            if inside:
                overlaps.append(1)
            inside.append(1)
            threading.Event().wait(0.01)
            inside.pop()
            return 20.0

    a = Probe(bus_lock=lock)
    b = Probe(spi=a.spi, cs_pin=17, bus_lock=lock)
    threads = [threading.Thread(target=s.get_temperature) for s in (a, b) for _ in range(5)]
    [t.start() for t in threads]
    [t.join() for t in threads]
    assert overlaps == []


def test_read_errors_are_tagged_with_the_sensor_name(hardware, caplog):
    class Failing(TempSensorReal):
        def raw_temp(self):
            raise OSError("spi")

    first = Failing()
    second = Failing(spi=first.spi, cs_pin=17, bus_lock=first.bus_lock, name="thermocouple 2")
    with caplog.at_level("ERROR"):
        first.get_temperature()
        second.get_temperature()
    messages = [r.getMessage() for r in caplog.records]
    assert "Unexpected error reading temp" in messages
    assert "[thermocouple 2] Unexpected error reading temp" in messages


def test_each_sensor_tracks_its_own_errors(hardware):
    class Failing(TempSensorReal):
        def raw_temp(self):
            raise OSError("spi")

    class Fine(TempSensorReal):
        def raw_temp(self):
            return 20.0

    bad = Failing()
    good = Fine(spi=bad.spi, cs_pin=17, bus_lock=bad.bus_lock)
    for _ in range(3):
        bad.get_temperature()
        good.get_temperature()
    assert bad.status.duty_cycle_errors() > 0
    assert good.status.duty_cycle_errors() == 0
