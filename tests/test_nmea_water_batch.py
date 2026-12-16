"""Water speed and leeway arrive in separate NMEA sentences."""
from types import SimpleNamespace

import pytest
from pypilot import nmea

SPEED = 'IIVHW,112.0,T,111.0,M,4.0,N,7.4,K'
LEEWAY = 'IILWY,A,-3.5'


@pytest.fixture(params=['tcp', 'serial'])
def batch(request):
    if request.param == 'tcp':
        bridge = nmea.nmeaBridge.__new__(nmea.nmeaBridge)
        bridge.last_values = {key + '.source': 'none' for key in nmea.nmea_parsers}
        bridge.msgs = {}

        def receive(line, port):
            bridge.receive_nmea(line, SimpleNamespace(uid=port, broadcast=False))
            return bridge.msgs
    else:
        reader = nmea.Nmea.__new__(nmea.Nmea)
        reader.sockets = False
        reader.devices_lastmsg = {}
        reader.sensors = SimpleNamespace(sensors={
            key: SimpleNamespace(device=None, source=SimpleNamespace(value='none'))
            for key in nmea.nmea_parsers
        })
        messages = {}

        class Device:
            pass

        def receive(line, port):
            device = Device()
            device.path = (f'tty{port}', 4800)
            device.readline = lambda: line
            reader.read_serial_device(device, messages)
            return messages

    def feed(body, port=1):
        line = f'${body}*{nmea.nmea_cksum(body):02X}'
        return receive(line, port)['water']

    return feed


@pytest.mark.parametrize('first, second', [(SPEED, LEEWAY), (LEEWAY, SPEED)])
def test_water_batch_preserves_both_fields(batch, first, second):
    batch(first)
    data = batch(second)
    assert data['speed'] == 4.0
    assert data['leeway'] == -3.5


def test_latest_valid_angle_wins_without_losing_speed(batch):
    batch(LEEWAY)
    batch(SPEED)
    batch('IILWY,A,0.0')
    data = batch('IILWY,V,8.0')
    assert data['leeway'] == 0.0
    assert data['speed'] == 4.0


def test_different_ports_stay_separate(batch):
    batch(SPEED, port=1)
    data = batch(LEEWAY, port=2)
    assert 'speed' not in data
    assert data['leeway'] == -3.5


def test_different_talkers_stay_separate(batch):
    batch(SPEED)
    data = batch('WILWY,A,-1.0')
    assert 'speed' not in data
    assert data['leeway'] == -1.0
