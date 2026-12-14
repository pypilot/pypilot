"""PGN 129026 wire references must not become incorrect true GPS tracks."""
import asyncio
import math
import struct

import pytest

pytest.importorskip('nmea2000')
from nmea2000 import pgns
from test_n2k_bridge_control import FakeGateway, make_bridge


def course_message(reference, course=15708, speed=250, source=7):
    # SID; two reference bits/six reserved bits; COG (1e-4 rad);
    # SOG (0.01 m/s); reserved. 0xffff means not available.
    data = struct.pack('<BBHHH', 1, 0xfc | reference, course, speed, 0xffff)
    message = pgns.decode_pgn_129026(int.from_bytes(data, 'little'), 64)
    message.source = source
    return message


def positioned_bridge():
    bridge = make_bridge(FakeGateway())
    # The bridge publishes GPS only after a position from this same device.
    bridge.update_gps_message('N2K7', {'lat': 50.0, 'lon': -1.0})
    bridge.msgs.clear()
    return bridge


@pytest.mark.parametrize('course', [0, 15708])
def test_true_course_and_speed_are_published(course):
    bridge = positioned_bridge()
    asyncio.run(bridge.parse_pgn(course_message(0, course=course)))
    fix = bridge.msgs['gps']
    assert fix['track'] == pytest.approx(math.degrees(course * .0001))
    assert fix['speed'] == pytest.approx(2.5 * 1.94384)
    assert (fix['lat'], fix['lon'], fix['device']) == (50.0, -1.0, 'N2K7')


@pytest.mark.parametrize('reference', [1, 2, 3])
def test_non_true_reference_keeps_speed_without_inventing_true_course(reference):
    bridge = positioned_bridge()
    asyncio.run(bridge.parse_pgn(course_message(reference)))
    assert 'track' not in bridge.msgs['gps']
    assert 'track' not in bridge.gps_devices['N2K7']
    assert bridge.msgs['gps']['speed'] == pytest.approx(2.5 * 1.94384)


@pytest.mark.parametrize('reference', [1, 2, 3])
def test_non_true_reference_does_not_replace_known_true_course(reference):
    bridge = positioned_bridge()
    asyncio.run(bridge.parse_pgn(course_message(0)))
    true_course = bridge.msgs['gps']['track']
    asyncio.run(bridge.parse_pgn(course_message(reference, course=31416, speed=300)))
    assert bridge.msgs['gps']['track'] == true_course
    assert bridge.gps_devices['N2K7']['track'] == true_course
    assert bridge.msgs['gps']['speed'] == pytest.approx(3 * 1.94384)


def test_unavailable_course_still_updates_speed():
    bridge = positioned_bridge()
    asyncio.run(bridge.parse_pgn(course_message(0, course=0xffff)))
    assert 'track' not in bridge.msgs['gps']
    assert bridge.msgs['gps']['speed'] == pytest.approx(2.5 * 1.94384)


def test_unavailable_speed_still_updates_true_course():
    bridge = positioned_bridge()
    asyncio.run(bridge.parse_pgn(course_message(0, speed=0xffff)))
    assert bridge.msgs['gps']['track'] == pytest.approx(90, abs=.001)
    assert bridge.msgs['gps']['speed'] == 0


def test_other_device_course_is_not_attached_to_this_position():
    bridge = positioned_bridge()
    asyncio.run(bridge.parse_pgn(course_message(0, source=8)))
    assert 'gps' not in bridge.msgs
    assert 'track' not in bridge.gps_devices['N2K7']
