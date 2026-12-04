"""Decode wire-format wind PGNs before passing them to the production bridge."""
import asyncio
import math
import struct

import pytest

pytest.importorskip('nmea2000')
from nmea2000 import pgns
from test_n2k_bridge_control import FakeGateway, make_bridge


def wind_message(reference, speed=250, angle=15708):
    # PGN 130306: SID, speed (0.01 m/s), angle (0.0001 rad),
    # three-bit reference followed by reserved bits.
    data = struct.pack('<BHHB', 1, speed, angle, reference | 0xf8) + b'\xff\xff'
    message = pgns.decode_pgn_130306(int.from_bytes(data, 'little'), 64)
    message.source = 7
    return message


@pytest.mark.parametrize('reference', [0, 1, 5, 6, 7])
def test_unknown_or_ground_reference_does_not_publish_wind(reference):
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(wind_message(reference)))
    assert bridge.msgs == {}


@pytest.mark.parametrize('reference,name', [(2, 'wind'), (3, 'truewind'), (4, 'truewind')])
def test_supported_reference_preserves_units_and_source(reference, name):
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(wind_message(reference)))
    assert set(bridge.msgs) == {name}
    assert bridge.msgs[name]['direction'] == pytest.approx(1.5708 * 180 / math.pi)
    assert bridge.msgs[name]['speed'] == pytest.approx(2.5 * 1.94384)
    assert bridge.msgs[name]['device'] == 'N2K7'


@pytest.mark.parametrize('speed,angle', [(0xffff, 15708), (250, 0xffff)])
def test_unavailable_measurement_does_not_publish_wind(speed, angle):
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(wind_message(2, speed, angle)))
    assert bridge.msgs == {}


def test_unknown_reference_does_not_overwrite_pending_valid_wind():
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(wind_message(2)))
    original = bridge.msgs['wind'].copy()
    asyncio.run(bridge.parse_pgn(wind_message(7, speed=500)))
    assert bridge.msgs['wind'] == original
