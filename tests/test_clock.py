"""Tests for pypilot's injectable monotonic clock source."""

import os
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import boatimu
import client as client_mod
import clock as bare_clock
import rudder
import sensors
import servo
import tacking
from pypilot import clock
from values import BooleanProperty, Value


class StepClock:
    def __init__(self, start=100.0):
        self.now = float(start)

    def __call__(self):
        return self.now

    def advance(self, dt):
        self.now += dt
        return self.now


class DummyClient:
    def register(self, value):
        return value


def test_default_delegates_to_time_monotonic(monkeypatch):
    clock.reset_clock()
    assert clock.get_clock() is time.monotonic

    before = time.monotonic()
    reading = clock.monotonic()
    after = time.monotonic()
    assert before <= reading <= after

    # Dynamic delegation keeps legacy monkeypatches of time.monotonic working.
    monkeypatch.setattr(time, "monotonic", lambda: 1234.5)
    assert clock.monotonic() == 1234.5


def test_set_and_reset_clock():
    step = StepClock(50.0)
    try:
        assert clock.set_clock(step) is None
        assert clock.get_clock() is step
        assert clock.monotonic() == 50.0

        other = StepClock(75.0)
        assert clock.set_clock(other) is step
        assert clock.monotonic() == 75.0

        assert clock.set_clock(None) is other
        assert clock.get_clock() is time.monotonic
    finally:
        clock.reset_clock()


def test_non_callable_clock_rejected():
    with pytest.raises(TypeError):
        clock.set_clock(100.0)
    with pytest.raises(TypeError):
        with clock.override(100.0):
            pass


def test_override_nesting_exception_and_real_time_isolation():
    real_monotonic = time.monotonic
    outer = StepClock(10.0)
    inner = StepClock(20.0)

    with clock.override(outer) as active_outer:
        assert active_outer is outer
        assert clock.monotonic() == 10.0
        # Python's global time.monotonic must remain untouched.
        assert time.monotonic is real_monotonic

        with clock.override(inner) as active_inner:
            assert active_inner is inner
            assert clock.monotonic() == 20.0

            with clock.override(None) as fallback:
                assert fallback is time.monotonic
                assert clock.monotonic() != 20.0

            assert clock.monotonic() == 20.0

        assert clock.monotonic() == 10.0

        with pytest.raises(RuntimeError):
            with clock.override(inner):
                assert clock.monotonic() == 20.0
                raise RuntimeError("boom")

        assert clock.monotonic() == 10.0

    assert clock.get_clock() is time.monotonic


def test_override_is_isolated_per_thread():
    barrier = threading.Barrier(2)
    results = {}

    def worker(name, start):
        with clock.override(StepClock(start)) as clk:
            barrier.wait(timeout=5)
            first = clock.monotonic()
            clk.advance(5.0)
            barrier.wait(timeout=5)
            second = clock.monotonic()
            results[name] = (first, second)

    t1 = threading.Thread(target=worker, args=("a", 100.0))
    t2 = threading.Thread(target=worker, args=("b", 500.0))
    t1.start()
    t2.start()
    t1.join(timeout=5)
    t2.join(timeout=5)

    assert results == {"a": (100.0, 105.0), "b": (500.0, 505.0)}


def test_dual_import_names_share_same_module():
    assert bare_clock is clock
    with bare_clock.override(StepClock(42.0)):
        assert clock.monotonic() == 42.0

    # Verify both import orders in fresh Python interpreters.
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    pkg_dir = os.path.join(repo_root, "pypilot")
    for script in (
        "import clock; from pypilot import clock as pclock; assert clock is pclock",
        "from pypilot import clock as pclock; import clock; assert clock is pclock",
    ):
        proc = subprocess.run(
            [sys.executable, "-c", f"import sys; sys.path[:0] = [{repo_root!r}, {pkg_dir!r}]; {script}"],
            check=True,
            capture_output=True,
            text=True,
        )
        assert proc.returncode == 0


def test_rudder_and_tack_use_injected_clock():
    with clock.override(StepClock(100.0)) as clk:
        r = rudder.Rudder(DummyClient())
        assert r.update({"device": "sim", "angle": 0.0}) is False
        clk.advance(0.1)
        assert r.update({"device": "sim", "angle": 0.0}) is True
        assert r.speed.value == 0.0
        clk.advance(0.2)
        assert r.update({"device": "sim", "angle": 0.1}) is True
        assert r.speed.value == pytest.approx(5.0)

        ap = SimpleNamespace(
            client=DummyClient(),
            enabled=BooleanProperty("enabled", True),
            servo=SimpleNamespace(command=Mock()),
        )
        tack = tacking.Tack(ap)
        tack.direction.set("port")
        tack.delay.set(5)
        tack.state.set("begin")
        tack.process()
        assert tack.state.value == "waiting"
        assert tack.timeout.value == 5.0

        clk.advance(2.5)
        tack.process()
        assert tack.timeout.value == 2.5


def test_sensors_and_servo_and_boatimu_values_use_injected_clock():
    with clock.override(StepClock(200.0)) as clk:
        # Sensor timeout and APB rate-limiting
        client = DummyClient()
        apb = sensors.APB(client)
        assert apb.update({"track": 90.0, "xte": 0.0, "mode": "gps"}) is False
        clk.advance(0.6)
        assert apb.update({"track": 90.0, "xte": 0.0, "mode": "gps"}) is True

        wind = sensors.Wind(client, None)
        assert wind.write({"device": "sim", "direction": 30.0, "speed": 10.0}, "serial")
        assert wind.source.value == "serial"
        sensors_container = sensors.Sensors.__new__(sensors.Sensors)
        sensors_container.nmea = SimpleNamespace(poll=lambda: None)
        sensors_container.signalk = SimpleNamespace(poll=lambda: None)
        sensors_container.gpsd = SimpleNamespace(poll=lambda: None)
        sensors_container.rudder = SimpleNamespace(poll=lambda: None)
        sensors_container.sensors = {"wind": wind}
        clk.advance(7.5)
        sensors_container.poll()
        assert wind.source.value == "serial"
        clk.advance(1.0)
        sensors_container.poll()
        assert wind.source.value == "none"

        # Servo TimedProperty cooldown & TimeoutSensorValue 8 s timeout
        cmd = servo.TimedProperty("servo.command")
        cmd.set(0.5)
        clk.advance(0.3)
        cmd.command(-0.2)
        assert cmd.value == 0.5  # ignored during 0.8 s manual override window
        clk.advance(0.6)
        cmd.command(-0.2)
        assert cmd.value == -0.2

        temp = servo.TimeoutSensorValue("servo.motor_temp")
        temp.set(42.0)
        clk.advance(7.5)
        temp.timeout()
        assert temp.value == 42.0
        clk.advance(1.0)
        temp.timeout()
        assert temp.value is False

        # BoatIMU TimeValue & FrequencyValue
        runtime = boatimu.TimeValue("ap.runtime")
        runtime.update()
        clk.advance(3.5)
        runtime.update()
        runtime.stop()
        assert runtime.total == pytest.approx(3.5)

        freq = boatimu.FrequencyValue("imu.frequency")
        for _ in range(4):
            clk.advance(0.05)
            freq.strobe()
        assert freq.value == pytest.approx(20.0)


def test_client_periodic_watches_use_injected_clock():
    sent = []
    fake_client = SimpleNamespace(send=sent.append)

    with clock.override(StepClock(10.0)) as clk:
        cv = client_mod.ClientValues(fake_client)
        fake_client.values = cv
        val = Value("ap.heading", 0.0)
        cv.register(val)
        val.client = fake_client

        cv.values["watch"].set({"ap.heading": 1.0})
        sent.clear()

        val.set(12.0)
        cv.send_watches()
        assert sent == []

        clk.advance(0.5)
        cv.send_watches()
        assert sent == []

        clk.advance(0.5)
        cv.send_watches()
        assert sent == ["ap.heading=12.0\n"]


def test_autopilot_iteration_uses_injected_clock_without_sleeping(make_autopilot):
    with clock.override(StepClock(1000.0)) as clk:
        client = SimpleNamespace(
            server=SimpleNamespace(poll=lambda: None, process=None),
            register=lambda value: value,
            receive=lambda timeout=0: {},
        )
        ap = make_autopilot(client=client)
        ap.boatimu.rate = Value("imu.rate", 20.0)
        ap.boatimu.read.return_value = {"heading": 90.0}
        ap.boatimu.heading_off = Value("imu.heading_offset", 0.0)
        ap.last_heading_off = 0.0
        ap.boatimu.SensorValues.update(
            {
                "heading_lowpass": Value("imu.heading_lowpass", 90.0),
                "headingrate_lowpass": Value("imu.headingrate_lowpass", 0.0),
                "headingraterate_lowpass": Value("imu.headingraterate_lowpass", 0.0),
            }
        )
        ap.sensors.apb.apply_command = lambda _ap: None
        ap.servo.driver = False
        ap.heading_error_int.set(0.0)
        ap.heading_error_int_time = clk()
        ap.enabled.set(True)
        ap.heading_command.set(100.0)

        wall_start = time.monotonic()
        for _ in range(40):  # 2.0 simulated seconds at 20 Hz
            clk.advance(0.05)
            ap.iteration()
        wall_elapsed = time.monotonic() - wall_start

        assert ap.timestamp.value == pytest.approx(2.0)
        assert ap.runtime.value == pytest.approx(1.95)
        # Iteration 1 resets heading_error_int on engagement; 39 steps (1.95 s) integrate.
        assert ap.heading_error_int.value == pytest.approx((-10.0 / 50.0) * 1.95)
        # Stepped simulation must not wait in real wall-clock time.
        assert wall_elapsed < 0.5
