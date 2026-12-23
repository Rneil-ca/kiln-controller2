"""How the oven, the tuner and the watchdog use the failsafe unit."""

import sys
import types

import pytest

import config
import lib.oven as oven_module
from lib.alerts import ALERTS, AlertManager, AlertStore
from lib.oven import (
    ControlWatchdog,
    FailsafeThermocouple,
    Oven,
    OvenNotReadyError,
    Profile,
)
from lib.temp import to_c
from lib.tuner import Tuner

import lib.failsafe as fs
from lib.temp import to_display
from test_second_thermocouple import Board, Sink, alert_ids, fast_profile


class StubFailsafe:
    def __init__(self, link=True, power="on", permit=(True, None)):
        self.link = link
        self.power = power
        self._permit = permit
        self.off_requests = []
        self.released = 0
        self.order = None

    def request_off(self, reason="requested", flush=False):
        self.off_requests.append((reason, flush))
        if self.order is not None:
            self.order.append("cut")

    def release(self):
        self.released += 1

    def permit(self):
        return self._permit

    def snapshot(self):
        return {"link": self.link, "power": self.power, "cutting": None}


@pytest.fixture(autouse=True)
def defaults(monkeypatch):
    monkeypatch.setattr(config, "automatic_restarts", False)
    monkeypatch.setattr(config, "thermocouple_offset", 0)
    monkeypatch.setattr(config, "temp_scale", "f")
    monkeypatch.setattr(config, "thermocouple_max_difference", 100, raising=False)
    monkeypatch.setattr(config, "ignore_tc_mismatch", False, raising=False)
    monkeypatch.setattr(config, "failsafe_cut_power_on_stop", True, raising=False)
    monkeypatch.setattr(config, "failsafe_thermocouple", False, raising=False)
    monkeypatch.setattr(config, "failsafe_max_temp_c", 1260, raising=False)


def make(state="RUNNING", **kw):
    manager = AlertManager(AlertStore(state_file="/nonexistent/alerts.json"))
    sink = Sink()
    manager.add_sink(sink)
    oven = Oven()
    oven.board = Board(to_c(1000))
    oven.set_alert_manager(manager)
    oven.state = state
    oven.profile = fast_profile()
    oven.failsafe = StubFailsafe(**kw)
    return oven, sink


# ---- alerts --------------------------------------------------------------


@pytest.mark.parametrize("alert_id", ["failsafe_link_lost", "failsafe_power_off"])
def test_alerts_are_registered_as_critical(alert_id):
    entry = [a for a in ALERTS if a["id"] == alert_id]
    assert len(entry) == 1 and entry[0]["criticality"] == "critical"


# ---- without a failsafe unit nothing changes -------------------------------


def test_no_failsafe_no_effect():
    oven = Oven()
    oven.board = Board(to_c(1000))
    oven.state = "RUNNING"
    oven.profile = fast_profile()
    assert oven.failsafe is None
    oven.cut_main_power("x")
    assert oven.failsafe_ready() == (True, None)
    oven.check_failsafe()
    assert oven.state == "RUNNING"
    assert "failsafe" not in oven.get_state()


# ---- cutting the power ------------------------------------------------------------


@pytest.mark.parametrize(
    "reason",
    ["completed", "temperature reading stale", "thermocouples disagree", "stopped"],
)
def test_every_way_a_firing_ends_cuts_the_main_power(reason):
    oven, _ = make()
    oven.abort_run(reason=reason)
    assert oven.state == "IDLE"
    assert [r for r, _ in oven.failsafe.off_requests] == [reason]


def test_paused_and_tuning_runs_also_cut_the_power():
    for state in ("PAUSED", "TUNING"):
        oven, _ = make(state=state)
        oven.abort_run(reason="boom")
        assert len(oven.failsafe.off_requests) == 1


def test_the_power_is_cut_before_anything_that_could_hang():
    oven, _ = make()
    order = []
    oven.failsafe.order = order
    original = oven._end_run_locked

    def end_run(reason):
        order.append("end_run")
        return original(reason)

    oven._end_run_locked = end_run
    oven.abort_run(reason="boom")
    assert order[0] == "cut"


def test_an_idle_oven_does_not_cut_anything():
    oven, _ = make(state="IDLE")
    oven.abort_run(reason="stopped")
    assert oven.failsafe.off_requests == []


def test_a_user_stop_can_be_configured_not_to_cut_the_power(monkeypatch):
    monkeypatch.setattr(config, "failsafe_cut_power_on_stop", False)
    oven, _ = make()
    oven.abort_run(reason="stopped")
    assert oven.failsafe.off_requests == []
    oven, _ = make()
    oven.abort_run(reason="thermocouples disagree")  # a failure always cuts
    assert len(oven.failsafe.off_requests) == 1


def test_a_failsafe_that_raises_does_not_stop_the_abort():
    oven, _ = make()

    def boom(*a, **k):
        raise OSError("port gone")

    oven.failsafe.request_off = boom
    oven.abort_run(reason="boom")
    assert oven.state == "IDLE"


# ---- a firing needs the power -----------------------------------------------------------


def test_the_firing_is_aborted_when_contact_is_lost():
    oven, sink = make(link=False)
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert "failsafe_link_lost" in alert_ids(sink)
    assert "failsafe unit" in oven.end_reasons[oven.run_sequence]


def test_the_firing_is_aborted_when_the_unit_reports_power_off():
    oven, sink = make(power="off")
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert "failsafe_power_off" in alert_ids(sink)


def test_a_unit_that_has_not_reported_yet_counts_as_off():
    oven, sink = make(power=None)
    oven.reset_if_emergency()
    assert oven.state == "IDLE"


def test_a_healthy_unit_leaves_the_firing_alone():
    oven, sink = make()
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"
    assert not [a for a in alert_ids(sink) if a.startswith("failsafe")]


def test_an_idle_oven_is_not_aborted_by_the_check():
    oven, sink = make(state="IDLE", link=False)
    oven.check_failsafe()
    assert alert_ids(sink) == []


# ---- starting a firing ----------------------------------------------------------------------


def test_cannot_start_while_the_power_is_off():
    oven, _ = make(state="IDLE", permit=(False, "main power is off, press ON"))
    oven.board = Board(to_c(100))
    with pytest.raises(OvenNotReadyError, match="press ON"):
        oven.run_profile(fast_profile())
    assert oven.state == "IDLE"


def test_can_start_when_the_power_is_on():
    oven, _ = make(state="IDLE")
    oven.board = Board(to_c(100))
    oven.run_profile(fast_profile())
    assert oven.state == "RUNNING"


def test_a_permit_check_that_raises_means_not_ready():
    oven, _ = make(state="IDLE")

    def boom():
        raise RuntimeError("x")

    oven.failsafe.permit = boom
    ok, why = oven.failsafe_ready()
    assert not ok and why


def test_state_for_the_page_includes_the_unit():
    oven, _ = make()
    assert oven.get_state()["failsafe"] == {
        "link": True,
        "power": "on",
        "cutting": None,
    }


# ---- the real oven ---------------------------------------------------------------------------


def real_oven(monkeypatch, enabled=True):
    from test_oven import _patch_hardware_deps

    _patch_hardware_deps(monkeypatch)
    monkeypatch.setattr(config, "failsafe_enabled", enabled, raising=False)
    monkeypatch.setattr(config, "failsafe_serial_port", "/dev/null-port", raising=False)

    class FakeSensor:
        def start(self):
            pass

        def temperature(self):
            return 100.0

    monkeypatch.setattr(oven_module, "Max31855", lambda: FakeSensor())
    monkeypatch.setitem(
        sys.modules, "board", types.SimpleNamespace(board_id="TEST_BOARD")
    )
    monkeypatch.setattr(Oven, "start", lambda self: None)
    started = []
    monkeypatch.setattr(
        oven_module.FailsafeLink, "start", lambda self: started.append(self)
    )
    oven = oven_module.RealOven()
    return oven, started


def test_real_oven_has_no_failsafe_unless_enabled(monkeypatch):
    oven, started = real_oven(monkeypatch, enabled=False)
    assert oven.failsafe is None and started == []


def test_real_oven_starts_the_link_with_the_configured_port(monkeypatch):
    monkeypatch.setattr(config, "failsafe_baud", 9600, raising=False)
    monkeypatch.setattr(config, "failsafe_link_timeout_seconds", 7, raising=False)
    oven, started = real_oven(monkeypatch)
    assert started == [oven.failsafe]
    assert (oven.failsafe.port, oven.failsafe.baud, oven.failsafe.link_timeout) == (
        "/dev/null-port",
        9600,
        7.0,
    )
    assert oven.failsafe.healthy == oven._failsafe_healthy


def test_real_oven_shutdown_cuts_the_power_now(monkeypatch):
    oven, _ = real_oven(monkeypatch)
    oven.failsafe = stub = StubFailsafe()
    oven.shutdown()
    assert stub.off_requests == [("controller stopping", True)]


def test_real_oven_rearm_releases_the_request(monkeypatch):
    oven, _ = real_oven(monkeypatch)
    oven.failsafe = stub = StubFailsafe()
    oven.rearm()
    assert stub.released == 1


def test_healthy_while_the_loop_runs_and_not_after_it_stalls(monkeypatch):
    monkeypatch.setattr(config, "control_watchdog_seconds", 20, raising=False)
    oven, _ = real_oven(monkeypatch)
    monkeypatch.setattr(oven_module.time, "monotonic", lambda: 1000.0)
    oven.control_heartbeat = 995.0
    assert oven._failsafe_healthy() == (True, None)
    oven.control_heartbeat = 970.0
    ok, why = oven._failsafe_healthy()
    assert not ok and "stalled" in why


def test_unhealthy_when_the_watchdog_has_tripped(monkeypatch):
    oven, _ = real_oven(monkeypatch)
    monkeypatch.setattr(oven_module.time, "monotonic", lambda: 1000.0)
    oven.control_heartbeat = 1000.0
    oven.output.tripped = True
    ok, why = oven._failsafe_healthy()
    assert not ok and "watchdog" in why


def test_the_watchdog_cuts_the_main_power_when_the_loop_stalls(monkeypatch):
    oven, _ = real_oven(monkeypatch)
    oven.failsafe = stub = StubFailsafe()
    monkeypatch.setattr(config, "control_watchdog_seconds", 20, raising=False)
    watchdog = ControlWatchdog(oven)
    monkeypatch.setattr(oven_module.time, "monotonic", lambda: 1000.0)
    oven.control_heartbeat = 900.0
    watchdog.check()
    assert [r for r, _ in stub.off_requests] == ["control loop stalled"]
    assert oven.output.tripped


# ---- automatic restart ------------------------------------------------------------------------


def test_automatic_restart_waits_for_the_power(monkeypatch):
    oven, _ = make(state="IDLE", permit=(False, "main power is off"))
    monkeypatch.setattr(config, "automatic_restarts", True)
    restarted = []
    oven.should_i_automatic_restart = lambda: True
    oven.automatic_restart = lambda: restarted.append(1)
    oven._run_once()
    assert restarted == []
    oven.failsafe._permit = (True, None)
    oven._run_once()
    assert restarted == [1]


# ---- the tuner ------------------------------------------------------------------------------------


class TunerOven:
    def __init__(self, permit=(True, None)):
        self.state = "IDLE"
        self.output = types.SimpleNamespace(cool=lambda secs: None)
        self.heat = 0
        self.target = 0
        self.permit = permit
        self.cuts = []

    def failsafe_ready(self):
        return self.permit

    def cut_main_power(self, reason):
        self.cuts.append(reason)


def test_tuner_will_not_start_without_the_main_power(monkeypatch):
    oven = TunerOven(permit=(False, "main power is off, press ON"))
    tuner = Tuner(oven)
    recorded = []
    monkeypatch.setattr(tuner, "_record", lambda target: recorded.append(1))
    tuner.start(100.0)
    assert tuner.state == Tuner.ERROR and "press ON" in tuner.error
    assert recorded == [] and oven.state == "IDLE"


def test_a_finished_tune_cuts_the_main_power(monkeypatch):
    oven = TunerOven()
    tuner = Tuner(oven)

    def record(target):
        oven.state = "TUNING"

    monkeypatch.setattr(tuner, "_record", record)
    monkeypatch.setattr(
        tuner,
        "_calculate",
        lambda: setattr(tuner, "pid_values", {"kp": 1, "ki": 1, "kd": 1}),
    )
    monkeypatch.setattr(tuner, "_apply_pid", lambda: None)
    tuner.start(100.0)
    assert oven.state == "IDLE"
    assert oven.cuts == ["tuning finished"]


# ---- the unit's thermocouple as thermocouple 2 ----------------------------------------------


class FakeSerial:
    def __init__(self):
        self.to_read = b""

    @property
    def in_waiting(self):
        return len(self.to_read)

    def read(self, n=1):
        data, self.to_read = self.to_read[:n], self.to_read[n:]
        return data

    def write(self, data):
        pass

    def close(self):
        pass


class Clock:
    t = 1000.0

    def __call__(self):
        return self.t


def tc_link(timeout=10):
    ser = FakeSerial()
    clock = Clock()
    link = fs.FailsafeLink(
        serial_factory=lambda: ser, clock=clock, link_timeout=timeout
    )
    sensor = FailsafeThermocouple(link)
    seq = [0]

    def status(temp, state="on", why="none"):
        seq[0] += 1
        ser.to_read += fs.encode_frame("PICO", state, seq[0], (temp, why))
        link.step()

    return link, sensor, status, clock


def test_no_reading_yet():
    link, sensor, status, clock = tc_link()
    assert sensor.has_reading() is False
    with pytest.raises(RuntimeError):
        sensor.temperature()
    clock.t += 7
    assert sensor.seconds_since_good_read() == pytest.approx(7)  # since it was created


def test_the_reading_is_the_one_the_unit_reports():
    link, sensor, status, clock = tc_link()
    status("812.25")
    assert sensor.has_reading() and sensor.temperature() == 812.25
    assert sensor.seconds_since_good_read() == 0
    clock.t += 3
    assert sensor.seconds_since_good_read() == pytest.approx(3)
    status("700.00")
    assert sensor.temperature() == 700.0


def test_a_fault_keeps_the_last_good_reading_for_now_but_counts_as_an_error():
    link, sensor, status, clock = tc_link()
    status("500.00")
    clock.t += 2
    status("OC")
    assert sensor.temperature() == 500.0
    assert sensor.seconds_since_good_read() == pytest.approx(2)
    assert sensor.status.error_percent() > 0


def test_too_many_faults_is_over_the_error_limit(monkeypatch):
    monkeypatch.setattr(config, "temperature_average_samples", 10, raising=False)
    monkeypatch.setattr(config, "tc_error_percent_limit", 30, raising=False)
    link, sensor, status, clock = tc_link()
    status("500.00")
    assert not sensor.status.over_error_limit()
    for _ in range(8):
        status("SCG")
    assert sensor.status.over_error_limit()


def test_an_old_reading_is_not_a_temperature():
    link, sensor, status, clock = tc_link(timeout=10)
    status("500.00")
    clock.t += 11
    with pytest.raises(RuntimeError, match="old"):
        sensor.temperature()
    assert sensor.has_reading()  # it did have one: not the same as no reading yet


def test_the_unit_thermocouple_is_temperature2_in_the_state(monkeypatch):
    link, sensor, status, clock = tc_link()
    oven, _ = make()
    oven.failsafe = None
    oven.board.temp_sensor2 = sensor
    assert oven.get_state()["temperature2"] is None  # nothing yet: a gap, not 0
    status("1000.00")
    assert oven.get_state()["temperature2"] == pytest.approx(to_display(1000.0))
    clock.t += 30
    assert oven.get_state()["temperature2"] is None  # went quiet: a gap again


def test_a_run_cannot_start_until_the_unit_has_reported_a_temperature():
    link, sensor, status, clock = tc_link()
    oven, _ = make(state="IDLE")
    oven.board.temp_sensor2 = sensor
    with pytest.raises(OvenNotReadyError):
        oven.run_profile(fast_profile())
    status(str(round(oven.board.temp_sensor.temperature(), 2)))
    oven.run_profile(fast_profile())
    assert oven.state == "RUNNING"


def test_disagreement_with_the_unit_thermocouple_ends_the_firing(monkeypatch):
    link, sensor, status, clock = tc_link()
    oven, sink = make()
    oven.failsafe = None
    oven.board.temp_sensor2 = sensor  # the first one reads 1000 F
    status("%.2f" % (to_c(1000) + 100))  # 180 F higher
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert "tc_mismatch" in alert_ids(sink)
    assert oven.end_reasons[oven.run_sequence] == "thermocouples disagree"


def test_agreement_with_the_unit_thermocouple_keeps_firing():
    link, sensor, status, clock = tc_link()
    oven, sink = make()
    oven.failsafe = None
    oven.board.temp_sensor2 = sensor
    status("%.2f" % (to_c(1000) + 20))
    oven.reset_if_emergency()
    assert oven.state == "RUNNING"


def test_the_unit_thermocouple_going_quiet_ends_the_firing(monkeypatch):
    monkeypatch.setattr(config, "emergency_stale_reading_seconds", 30, raising=False)
    link, sensor, status, clock = tc_link()
    oven, sink = make()
    oven.failsafe = None
    oven.board.temp_sensor2 = sensor
    status("%.2f" % to_c(1000))
    clock.t += 31
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert "tc_failure" in alert_ids(sink)
    assert "thermocouple 2" in oven.end_reasons[oven.run_sequence]


def test_the_hotter_of_the_two_counts_for_the_emergency_limit():
    link, sensor, status, clock = tc_link()
    oven, _ = make()
    oven.board.temp_sensor2 = sensor
    status("1300.00")
    assert oven._hottest_temp() == pytest.approx(1300.0)


def test_power_off_alert_says_why():
    oven, sink = make(power="off")
    oven.failsafe.snapshot = lambda: {
        "link": True,
        "power": "off",
        "cutting": None,
        "why": "hot",
    }
    oven.reset_if_emergency()
    assert dict(sink.calls)["failsafe_power_off"] == {"why": "hot"}
    assert "over-temperature" in oven.end_reasons[oven.run_sequence]


def test_power_off_with_an_unknown_reason_still_ends_the_firing():
    oven, sink = make(power="off")
    oven.failsafe.snapshot = lambda: {
        "link": True,
        "power": "off",
        "cutting": None,
        "why": None,
    }
    oven.reset_if_emergency()
    assert oven.state == "IDLE"
    assert oven.end_reasons[oven.run_sequence].endswith("failsafe unit")


def test_real_oven_uses_the_unit_thermocouple_as_the_second_one(monkeypatch):
    monkeypatch.setattr(config, "failsafe_thermocouple", True, raising=False)
    oven, started = real_oven(monkeypatch)
    sensor = oven.board.temp_sensor2
    assert isinstance(sensor, FailsafeThermocouple) and sensor.link is oven.failsafe
    assert oven.second_sensor() is sensor


def test_real_oven_without_the_setting_has_no_second_sensor(monkeypatch):
    monkeypatch.setattr(config, "failsafe_thermocouple", False, raising=False)
    oven, started = real_oven(monkeypatch)
    assert oven.board.temp_sensor2 is None


def test_real_oven_with_the_unit_thermocouple_ignores_spi_cs2(monkeypatch):
    monkeypatch.setattr(config, "failsafe_thermocouple", True, raising=False)
    monkeypatch.setattr(config, "spi_cs2", 5, raising=False)
    built = []
    monkeypatch.setattr(
        oven_module,
        "Max31855",
        lambda **kw: built.append(kw)
        or types.SimpleNamespace(
            start=lambda: None, spi="spi", bus_lock=None, temperature=lambda: 100.0
        ),
    )
    oven, started = real_oven(monkeypatch)
    assert isinstance(oven.board.temp_sensor2, FailsafeThermocouple)
    assert [kw for kw in built if kw.get("cs_pin") == 5] == []


def test_real_oven_with_the_setting_but_no_failsafe_unit_has_no_second_sensor(
    monkeypatch,
):
    monkeypatch.setattr(config, "failsafe_thermocouple", True, raising=False)
    oven, started = real_oven(monkeypatch, enabled=False)
    assert oven.board.temp_sensor2 is None


def profile_to(peak_f):
    import json

    return Profile(
        json.dumps(
            {
                "name": "t",
                "data": [[0, to_c(70)], [3600, to_c(peak_f)]],
                "type": "profile",
            }
        )
    )


def test_a_schedule_that_reaches_the_unit_limit_is_refused(monkeypatch):
    monkeypatch.setattr(config, "failsafe_thermocouple", True, raising=False)
    oven, _ = make(state="IDLE")
    oven.board = Board(to_c(100))
    with pytest.raises(OvenNotReadyError, match="switches the power off at 2300"):
        oven.run_profile(profile_to(2300))  # 1260 C
    assert oven.state == "IDLE"
    oven.run_profile(profile_to(2299))
    assert oven.state == "RUNNING"


def test_the_limit_is_not_applied_without_the_unit_thermocouple(monkeypatch):
    monkeypatch.setattr(config, "failsafe_thermocouple", False, raising=False)
    oven, _ = make(state="IDLE")
    oven.board = Board(to_c(100))
    oven.run_profile(profile_to(2400))
    assert oven.state == "RUNNING"


def test_the_limit_is_not_applied_without_a_failsafe_unit():
    oven, _ = make(state="IDLE")
    oven.failsafe = None
    oven.board = Board(to_c(100))
    oven.run_profile(profile_to(2400))
    assert oven.state == "RUNNING"
