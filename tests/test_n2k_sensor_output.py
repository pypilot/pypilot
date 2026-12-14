"""pypilot's sensor PGNs: sent only while pypilot is heard, never from a lost
value, and the wind (130306) as pypilot steers by it."""
import asyncio
import math
import time

import pytest

pytest.importorskip('nmea2000')
from test_n2k_bridge_control import FakeGateway, make_bridge

import n2k


def bridge_with(values, **outputs):
    gateway = FakeGateway()
    bridge = make_bridge(gateway)
    for name, on in outputs.items():
        bridge.n2k_output_enable[name].value = on
    bridge.last_values.update(values)
    bridge.last_pypilot_time = time.monotonic()
    bridge.last_imu_time = 0
    return bridge, gateway


def sent(gateway, pgn):
    return [m for m in gateway.sent if m.PGN == pgn]


def field(message, name):
    return message.get_field_by_id(name).value


def test_wind_is_pypilots_apparent_wind():
    bridge, gateway = bridge_with({'wind.direction': -60.0, 'wind.speed': 9.72}, wind=True)
    asyncio.run(bridge.output_pgns())
    (message,) = sent(gateway, 130306)
    assert field(message, 'windAngle') == pytest.approx(300 * math.pi / 180)
    assert field(message, 'windSpeed') == pytest.approx(9.72 / 1.94384)
    assert field(message, 'reference') == 'Apparent'
    assert 130306 in bridge.get_transmit_pgns()


def test_wind_output_off_by_default():
    bridge, gateway = bridge_with({'wind.direction': 30.0, 'wind.speed': 10.0})
    asyncio.run(bridge.output_pgns())
    assert sent(gateway, 130306) == []
    assert 130306 not in bridge.get_transmit_pgns()


def test_a_lost_value_is_not_sent_as_zero():
    # pypilot reports a lost sensor as False, which is 0 in arithmetic
    bridge, gateway = bridge_with({'imu.heading_lowpass': False, 'imu.headingrate_lowpass': 1.0,
                                   'imu.pitch': False, 'imu.roll': 2.0,
                                   'wind.direction': False, 'wind.speed': 10.0}, wind=True)
    asyncio.run(bridge.output_pgns())
    assert sent(gateway, 127250) == []
    assert sent(gateway, 127257) == []
    assert sent(gateway, 130306) == []
    assert len(sent(gateway, 127251)) == 1


def test_nothing_from_a_silent_pypilot():
    bridge, gateway = bridge_with({'imu.heading_lowpass': 10.0, 'imu.headingrate_lowpass': 1.0,
                                   'imu.pitch': 1.0, 'imu.roll': 2.0,
                                   'wind.direction': 30.0, 'wind.speed': 10.0}, wind=True)
    bridge.last_pypilot_time = time.monotonic() - n2k.PYPILOT_SILENT_TIME - 1
    asyncio.run(bridge.output_pgns())
    assert [m.PGN for m in gateway.sent if m.PGN in (127250, 127251, 127257, 130306)] == []
    # and again once pypilot is heard
    bridge.client.received = {'imu.heading_lowpass': 11.0}
    bridge.last_values.update(bridge.client.receive())
    bridge.last_pypilot_time = time.monotonic()
    bridge.last_imu_time = 0
    asyncio.run(bridge.output_pgns())
    assert len(sent(gateway, 127250)) == 1


def test_heard_from_pypilot_when_it_sends_anything():
    bridge, _ = bridge_with({})
    bridge.last_pypilot_time = 0
    bridge.client.received = {'imu.roll': 1.0}

    async def one_poll():
        await bridge.poll(timeout=0)

    asyncio.run(one_poll())
    assert time.monotonic() - bridge.last_pypilot_time < 1


def test_no_autopilot_status_from_a_silent_pypilot():
    bridge, gateway = bridge_with({'ap.enabled': True, 'ap.mode': 'compass', 'ap.heading_command': 90.0})
    bridge.client.registered['n2k.switch.bank'].value = 3
    bridge.last_pypilot_time = time.monotonic() - n2k.PYPILOT_SILENT_TIME - 1
    asyncio.run(bridge.output_pgns())
    assert [m.PGN for m in gateway.sent if m.PGN in (127237, 127501)] == []
    # once pypilot is heard, status goes out at once
    bridge.last_pypilot_time = time.monotonic()
    asyncio.run(bridge.output_pgns())
    assert {127237, 127501} <= {m.PGN for m in gateway.sent}
