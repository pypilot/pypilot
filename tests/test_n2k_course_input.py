"""Decode wire-format 129284 Navigation Data before passing it to the production bridge."""
import asyncio
import math

import pytest

pytest.importorskip('nmea2000')
from nmea2000 import pgns
import n2k_control as nc
from test_n2k_bridge_control import FakeGateway, make_bridge


def navigation_data(reference, bearing=math.pi / 2):
    # start from a frame of "not available" fields, set the two we read,
    # then encode and decode it so the bridge sees what the wire would carry
    message = pgns.decode_pgn_129284(int.from_bytes(b'\xff' * 34, 'little'), 34 * 8)
    field = message.get_field_by_id('bearingPositionToDestinationWaypoint')
    field.value, field.raw_value = bearing, None
    field = message.get_field_by_id('courseBearingReference')
    field.value, field.raw_value = None, reference
    data = pgns.encode_pgn_129284(message)
    message = pgns.decode_pgn_129284(int.from_bytes(data, 'little'), len(data) * 8)
    message.source = 7
    return message


@pytest.mark.parametrize('reference,mode', [(nc.REFERENCE_TRUE, 'gps'),
                                            (nc.REFERENCE_MAGNETIC, 'compass')])
def test_true_or_magnetic_bearing_publishes_apb(reference, mode):
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(navigation_data(reference)))
    assert bridge.msgs['apb']['mode'] == mode
    assert bridge.msgs['apb']['track'] == pytest.approx(90, abs=1e-3)
    assert bridge.msgs['apb']['device'] == 'N2K7'


@pytest.mark.parametrize('reference', [2, 3])  # Error, not available
def test_unusable_reference_does_not_publish_apb(reference):
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(navigation_data(reference)))
    assert 'apb' not in bridge.msgs


def test_unusable_reference_does_not_overwrite_pending_bearing():
    bridge = make_bridge(FakeGateway())
    asyncio.run(bridge.parse_pgn(navigation_data(nc.REFERENCE_MAGNETIC)))
    original = dict(bridge.msgs['apb'])
    asyncio.run(bridge.parse_pgn(navigation_data(2, bearing=math.pi)))
    assert bridge.msgs['apb'] == original
