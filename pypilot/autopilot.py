#!/usr/bin/env python
#
#   Copyright (C) 2026 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

# autopilot base handles reading from the imu (boatimu)

import time

print('autopilot start', time.monotonic())

import io
import math
import os
import sys

# use line buffering so the log files are sensible
sys.stdout = io.TextIOWrapper(sys.stdout.detach(), line_buffering=True)
sys.stderr = io.TextIOWrapper(sys.stderr.detach(), line_buffering=True)

pypilot_dir = os.path.expanduser('~') + '/.pypilot/'
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

try:
    from pypilot import clock
except ImportError:
    import clock
import pilots
import servo
import tacking
from boatimu import *
from client import pypilotClient
from resolv import *
from sensors import Sensors
from server import pypilotServer
from values import *
from version import strversion

AUTOPILOT_MODES = ['compass', 'gps', 'nav', 'wind', 'true wind']

def exclusive_gps_nav_mode(preferred, modes):
    """GPS and NAV share one selection when only one of them is offered."""
    if preferred == 'gps' and 'gps' not in modes and 'nav' in modes:
        return 'nav'
    if preferred == 'nav' and 'nav' not in modes and 'gps' in modes:
        return 'gps'
    return preferred

class ModeValue(Value):
    def __init__(self, name):
        super().__init__(name, 'compass', persistent=True)

    def set(self, value):
        if value in AUTOPILOT_MODES:
            super().set(value)

class ModeProperty(EnumProperty):
    def __init__(self, name, preferred):
        self.preferred = preferred
        initial = 'compass'
        super().__init__(name, initial, AUTOPILOT_MODES)
        super().set(initial)
        self.pending_mode = None

    def set(self, value):
        # update the preferred mode when the mode changes from user
        if not value in self.choices:
            return
        self.preferred.update(value)
        super().set(value)
        self.pending_mode = value

    def update_internal(self, value):
        self.automatic = value != self.pending_mode
        if value != self.value:
            super().set(value)
        self.pending_mode = None

class HeadingProperty(RangeProperty):
    def __init__(self, name, mode):
        self.mode = mode
        self.pending_delta = 0
        super().__init__(name, 0, -180, 360)
        self.command_mode = None      # the current mode when the command was set
        self.last_user_command = None # (mode, accepted heading, monotonic time that mode was lost)

    def set(self, value):
        if self.internal_set(value, self.mode.pending_mode):
            self.pending_delta = 0  # An explicit heading supersedes earlier relative commands.
            self.last_user_command = self.command_mode, self.value, None

    def apply_delta(self, windmode):
        delta = self.pending_delta
        if delta:  # Positive is starboard in every mode.
            self.set(self.value - delta if windmode else self.value + delta)

    @staticmethod
    def _degrees(value, mode):
        try:
            # +-180 for wind modes 0-360 for compass and gps modes
            value = resolv(math.fmod(float(value), 360), 0 if 'wind' in mode else 180)
            return round(value*10)/10
        except (TypeError, ValueError, OverflowError):
            return None

    def _set_target(self, degrees, mode):
        super().set(degrees)
        self.command_mode = mode

    def internal_set(self, value, mode=None):
        mode = mode or self.mode.value
        degrees = self._degrees(value, mode)
        if degrees is None:
            return False
        self._set_target(degrees, mode)
        return True

    def handover(self, heading, error, t):
        mode = self.mode.value
        if self.last_user_command is not None:
            saved_mode, target, lost_at = self.last_user_command
            if mode != saved_mode and lost_at is None:
                self.last_user_command = saved_mode, target, t
            elif mode == saved_mode and lost_at is not None:
                if self.mode.automatic and t - lost_at < 30: # restore the exact command for 30 seconds after losing its mode
                    if self.command_mode != mode:
                        self._set_target(target, mode)  # Already rounded in this mode, restore it
                    self.last_user_command = saved_mode, target, None
                else:
                    self.last_user_command = None

        # A client may already have sent a heading after its mode command.
        if self.command_mode != mode:
            self.internal_set(heading + error if 'wind' in mode else heading - error)

    def adjust_compass(self, change):
        if self.command_mode == 'compass':
            # This target still belongs to compass even if a mode change is pending.
            corrected = self._degrees(self.value + change, 'compass')
            if corrected is not None:
                super().set(corrected)
        if self.last_user_command and self.last_user_command[0] == 'compass':
            mode, target, lost_at = self.last_user_command
            corrected = self._degrees(target + change, mode)
            if corrected is not None:
                self.last_user_command = mode, corrected, lost_at

class HeadingDeltaProperty(Property):
    def __init__(self, name, heading_command):
        self.heading_command = heading_command
        super().__init__(name, 0)

    def set(self, value):
        try:
            delta = float(value)
        except (TypeError, ValueError, OverflowError):
            return
        if isinstance(value, bool) or not math.isfinite(delta):
            return
        self.heading_command.pending_delta += math.fmod(delta, 360)
        super().set(delta)  # The published value is the last individual request.

class PilotProperty(EnumProperty):
    def __init__(self, name, ap):
        self.ap = ap
        initial = 'basic'
        super().__init__(name, initial, list(ap.pilots))
        super().set(initial)

    def set(self, value):
        if not value in self.choices:
            return
        self.ap.preferred_pilots.update(self.ap.mode.value, value)
            
        # could set a flag here instead and set it on update internal
        # if we dont want to publish attempted pilot changes
        super().set(value)

    def update_internal(self, value):
        if self.value != value:
            super().set(value)

class TimeStamp(SensorValue):
    def __init__(self):
        super().__init__('timestamp', 0)
        self.info['type'] = 'TimeStamp' # not a sensor value to be scoped

class TimedQueue:
  def __init__(self, length):
    self.data = []
    self.length = length

  def add(self, data):
    t = clock.monotonic()
    while self.data and self.data[0][1] < t-self.length:
      self.data = self.data[1:]
    self.data.append((data, t))

  def take(self, t):
    while self.data and self.data[0][1] < t:
        self.data = self.data[1:]
    if self.data:
      return self.data[0][0]
    return 0

class Autopilot:
    def __init__(self):
        super().__init__()
        self.watchdog_device = False

        self.server = pypilotServer()
        self.client = pypilotClient(self.server, use_udp=True)
        self.boatimu = BoatIMU(self.client)
        self.sensors = Sensors(self.client, self.boatimu)
        self.servo = servo.Servo(self.client, self.sensors)
        self.version = self.register(Value, 'version', 'pypilot' + ' ' + strversion)
        self.timestamp = self.client.register(TimeStamp())
        self.starttime = clock.monotonic()
        self.preferred_mode = self.register(ModeValue, 'preferred_mode')
        self.mode = self.register(ModeProperty, 'mode', self.preferred_mode)        
        self.modes = self.register(JSONValue, 'modes', [])
        self.modes.sensors = {}
        self.gps_and_nav_modes = self.register(BooleanProperty, 'gps_and_nav_modes', True, persistent=True)

        self.lastmode = False

        self.heading_command = self.register(HeadingProperty, 'heading_command', self.mode)
        self.heading_command_delta = self.register(HeadingDeltaProperty, 'heading_command_delta', self.heading_command)
        self.enabled = self.register(BooleanProperty, 'enabled', False)
        self.lastenabled = False

        self.last_heading = False
        self.last_heading_off = self.boatimu.heading_off.value

        self.heading = self.register(SensorValue, 'heading', directional=True)
        self.heading_error = self.register(SensorValue, 'heading_error')
        self.heading_error_int = self.register(SensorValue, 'heading_error_int')
        self.heading_error_int_time = clock.monotonic()

        # track heading command changes
        self.heading_command_rate = self.register(SensorValue, 'heading_command_rate')
        self.heading_command_rate.time = 0

        self.pilots = {}
        for pilot_type in pilots.default:
            try:
                pilot = pilot_type(self)
                self.pilots[pilot.name] = pilot

            except Exception as e:
                print(_('failed to load pilot'), pilot_type, e)

        print(_('Available Pilots') + ':', list(self.pilots))
        self.preferred_pilots = self.register(DictionaryValue, 'preferred_pilots', {}, [str], profiled='immediate')
        self.pilot = self.register(PilotProperty, 'pilot', self)

        self.tack = tacking.Tack(self)

        self.gps_compass_offset = self.register(HeadingOffset, 'gps_compass_offset')
        self.gps_speed = 0

        self.wind_compass_offset = self.register(HeadingOffset, 'wind_compass_offset')
        self.true_wind_compass_offset = self.register(HeadingOffset, 'true_wind_compass_offset')
        self.wind_offset_filter = self.register(RangeProperty, 'wind_offset_filter', 0.1, 0.01, 0.5, persistent=True)

        self.runtime = self.register(TimeValue, 'runtime') #, persistent=True)
        self.timings = self.register(SensorValue, 'timings', False)
        self.last_heading_mode = False

        '''
        device = '/dev/watchdog0'
        try:
            self.watchdog_device = open(device, 'w')
        except:
            print(_('warning: failed to open special file'), device, _('for writing'))
            print('         ' + _('cannot stroke the watchdog'))
        '''

        self.server.poll() # setup process before we switch main process to realtime
        cmd = 'sudo -n chrt -f -p 1 %d </dev/null >/dev/null 2>&1' % os.getpid()
        if os.system(cmd):
            print(_('warning: failed to make autopilot process realtime'))

        self.lasttime = clock.monotonic()

        # setup all processes to exit on any signal
        self.childprocesses = [self.boatimu.imu, self.boatimu.auto_cal,
                               self.sensors.nmea, self.sensors.gpsd, self.sensors.gps.filtered,
                               self.sensors.signalk, self.sensors.signalk.zero_conf, self.server]
        def cleanup(signal_number, frame=None):
            print('got signal', signal_number, 'cleaning up')
            if signal_number == signal.SIGCHLD:
                pid = os.waitpid(-1, os.WNOHANG)
                #print('sigchld waitpid', pid)

            if signal_number != 'atexit': # don't get this signal again
                signal.signal(signal_number, signal.SIG_IGN)

            while self.childprocesses:
                process = self.childprocesses.pop().process
                if process:
                    try:
                        pid = process.pid
                    except:
                        continue
                    print('kill', pid, process)
                    try:
                        os.kill(pid, signal.SIGTERM) # get backtrace
                    except Exception as e:
                        print('kill failed', e)
            sys.stdout.flush()
            if signal_number != 'atexit':
                raise KeyboardInterrupt # to get backtrace on all processes

        # unfortunately we occasionally get this signal,
        # some sort of timing issue where python doesn't realize the pipe
        # is broken yet, so doesn't raise an exception
        def printpipewarning(signal_number, frame):
            print('got SIGPIPE, ignoring')

        import signal
        for s in range(1, 16):
            if s == 13:
                signal.signal(s, printpipewarning)
            elif s != 9:
                signal.signal(s, cleanup)

        signal.signal(signal.SIGCHLD, cleanup)
        import atexit
        atexit.register(lambda : cleanup('atexit'))

    def __del__(self):
        print('closing autopilot')
        self.server.__del__()

        if self.watchdog_device:
            print('close watchdog')
            self.watchdog_device.write('V')
            self.watchdog_device.close()

    def register(self, _type, name, *args, **kwargs):
        return self.client.register(_type(*(['ap.' + name] + list(args)), **kwargs))

    def update_modes(self):
        sensors = self.sensors
        gps = sensors.gps.source.value != 'none'
        wind = sensors.wind.source.value != 'none'
        modes = ['compass'] # for now always offer compass mode
        if gps:
            nav = sensors.apb.source.value != 'none'
            if self.gps_and_nav_modes.value or not nav:
                modes.append('gps')
            if nav:
                modes.append('nav')
        if wind:
            modes.append('wind')

        # A synthesized source can outlive its inputs until the sensor timeout.
        source = sensors.truewind.source.value
        if source == 'gps+wind':
            truewind = gps and wind
        elif source == 'water+wind':
            truewind = wind and sensors.water.source.value != 'none'
        else:
            truewind = source != 'none'
        if truewind:
            modes.append('true wind')
        self.modes.update(modes)

    def resolve_pilot(self):
        mode = self.preferred_mode.value
        if not self.gps_and_nav_modes.value:
            mode = exclusive_gps_nav_mode(mode, self.modes.value)            
            self.preferred_mode.update(mode)

        preferred_pilots = self.preferred_pilots.value
        basic = self.pilots['basic']
        seen = set()
        while mode not in seen:
            seen.add(mode)
            pilot = self.pilots.get(preferred_pilots.get(mode), basic).best_pilot()
            mode = pilot.best_mode(mode)
        # If different pilots form a cycle, keep the pilot that offered this mode.
        self.pilot.update_internal(pilot.name)
        self.mode.update_internal(mode)
        return pilot
            
    def compute_offsets(self):
        # compute difference between compass to gps and compass to wind
        compass = self.boatimu.SensorValues['heading_lowpass'].value
        if self.sensors.gps.source.value != 'none':
            d = .002
            gps_speed = self.sensors.gps.speed.value
            self.gps_speed = (1-d)*self.gps_speed + d*gps_speed
            if gps_speed > 1: # don't update gps offset below 1 knot
                gps_track  = self.sensors.gps.track.value
                if gps_track is not False:
                    # weight gps compass offset higher with more gps speed
                    d = .005*math.log(self.gps_speed + 1)
                    self.gps_compass_offset.update(gps_track - compass, d)

        if self.sensors.wind.source.value != 'none':
            offset = resolv(self.sensors.wind.filtered_direction.value + compass, self.wind_compass_offset.value)
            self.wind_compass_offset.update(offset, self.wind_offset_filter.value)

            boat_speed = None
            if self.sensors.water.source.value != 'none':
                boat_speed = self.sensors.water.speed.value
                if self.sensors.truewind.source.value in ('none', 'gps+wind'):
                    self.sensors.truewind.source.update('water+wind')
            elif self.sensors.gps.source.value != 'none':
                boat_speed = self.gps_speed
                if self.sensors.truewind.source.value in ('none', 'water+wind'):
                    self.sensors.truewind.source.update('gps+wind')
            if boat_speed != None:
                self.sensors.truewind.update_from_apparent(boat_speed, self.sensors.wind.speed.value,
                                                           self.sensors.wind.direction.value)

        if self.sensors.truewind.source.value != 'none':
            offset = resolv(self.sensors.truewind.filtered_direction.value + compass, self.true_wind_compass_offset.value)
            self.true_wind_compass_offset.update(offset, self.wind_offset_filter.value)

    def fix_compass_calibration_change(self, data, t0):
        headingrate = self.boatimu.SensorValues['headingrate_lowpass'].value
        dt = min(t0 - self.lasttime, .25) # maximum dt of .25 seconds
        self.lasttime = t0
        #if the compass gets a new fix, or the alignment changes,
        # update the autopilot command so the course remains constant
        self.compass_change = 0
        if data:
            if 'compass_calibration_updated' in data and self.last_heading is not False:
                # with compass calibration updates, adjust the compass offset to hold the same course
                # to prevent actual course change
                last_heading = resolv(self.last_heading, data['heading'])
                self.compass_change += data['heading'] - headingrate*dt - last_heading
                #print('change', data['heading'] , headingrate*dt , last_heading, self.compass_change)
            self.last_heading = data['heading']

        # if heading offset alignment changed, keep same course
        if self.last_heading_off != self.boatimu.heading_off.value:
            last_heading_off = resolv(self.last_heading_off, self.boatimu.heading_off.value)
            self.compass_change += self.boatimu.heading_off.value - last_heading_off
            self.last_heading_off = self.boatimu.heading_off.value

        if self.compass_change:
            self.gps_compass_offset.value -= self.compass_change
            self.wind_compass_offset.value += self.compass_change
            self.true_wind_compass_offset.value += self.compass_change
            if self.enabled.value:
                self.heading_command.adjust_compass(self.compass_change)
            # reset feed-forward gain
            self.heading_command_rate.time = 0

    def compute_heading_error(self, t):
        heading = self.heading.value
        windmode = 'wind' in self.mode.value

        # keep same heading if mode changes
        if self.mode.value != self.lastmode or self.heading_command.command_mode != self.mode.value:
            self.heading_command.handover(heading, self.heading_error.value, t)
            self.lastmode = self.mode.value

        # Apply relative commands to the target in the resolved mode.
        self.heading_command.apply_delta(windmode)
        # compute heading error
        heading_command = self.heading_command.value

        # error +- 30 degrees
        err = resolv(heading - heading_command)
        if err > 30:
            err = 30
        elif err < -30:
            err = -30

        # since wind direction is where the wind is from, the sign is reversed
        if windmode:
            err = -err
        self.heading_error.set(err)

        # compute integral for I gain
        dt = t - self.heading_error_int_time
        dt = min(dt, 1) # ensure dt is less than 1
        self.heading_error_int_time = t
        # int error +- 1, from 0 to 500 deg/s
        heading_error_int = self.heading_error_int.value + (self.heading_error.value/50)*dt

        if heading_error_int > 10:
            heading_error_int = 10
        elif heading_error_int < -10:
            heading_error_int = -10

        self.heading_error_int.set(heading_error_int)
        
    def iteration(self):
        data = False
        t0 = clock.monotonic()

        self.server.poll() # needed if not multiprocessed

        # do waiting in client if not enabled to reduce lag
        period = 1/self.boatimu.rate.value
        rdt = 0 if self.enabled.value else period# dt*.8

        msgs = self.client.receive(rdt)
        for msg in msgs: # we aren't usually subscribed to anything
            print('autopilot main process received:', msg, msgs[msg])

        if not self.enabled.value: # in standby, command servo here for lower latency
            if self.lastenabled: # if autopilot is disabled clear command
                self.servo.command.command(0)
            self.servo.poll()
            
        t1 = clock.monotonic()
        if t1 - t0 > period/2 + rdt:
            print(_('server/client is running too _slowly_'), t1-t0)

        self.sensors.poll()

        t2 = clock.monotonic()
        if t2-t1 > period/2:
            print(_('sensors is running too _slowly_'), t2-t1)

        sp = 0
        for tries in range(14): # try 14 times to read from imu
            timu = clock.monotonic()
            t2 = clock.monotonic()
            data = self.boatimu.read()
            if data:
                break
            pd10 = period/10
            sp += pd10
            time.sleep(pd10)

            #if not data:
            #print('autopilot failed to read imu at time:', time.monotonic(), period)

        t3 = clock.monotonic()
        if t3-t2 > period*2/3 and data and t2-self.starttime > 15:
            print('read imu running too _slowly_', t3-t2, period)

        self.fix_compass_calibration_change(data, t0)
        self.compute_offsets()
        self.update_modes()
        pilot = self.resolve_pilot()
        self.sensors.apb.apply_command(self)
        pilot.compute_heading()
        self.compute_heading_error(t0)

        if self.enabled.value:
            self.runtime.update()
        else:
            self.runtime.stop()

        # reset filters when autopilot is enabled
        if self.enabled.value != self.lastenabled:
            self.lastenabled = self.enabled.value
            if self.enabled.value:
                # reset feed-forward gain and integral gains
                self.heading_command_rate.time = 0
                self.last_heading_mode = False

        newmode = self.last_heading_mode != self.mode.value
        self.last_heading_mode = self.mode.value
        if newmode:
            self.heading_error_int.set(0) # reset integral

        # reset feed-forward error if mode changed, or last command is older than 1 second
        if newmode or t0 - self.heading_command_rate.time > 1:
            self.last_heading_command = self.heading_command.value

        if self.enabled.value:
            # filter the heading command to compute feed-forward gain
            heading_command_diff = resolv(self.heading_command.value - self.last_heading_command)
            if 'wind' not in self.mode.value: # wind modes need opposite gain
                heading_command_diff = -heading_command_diff
            lp = .1
            command_rate = (1-lp)*self.heading_command_rate.value + lp*heading_command_diff
            self.heading_command_rate.update(command_rate)
        else:
            self.heading_command_rate.update(0)

        self.last_heading_command = self.heading_command.value
        self.heading_command_rate.time = t0

        # perform tacking or pilot specific calculation
        if not self.tack.process():
            # if disabled, only compute if a client cares
            compute = True
            if not self.enabled.value:
                for gain in pilot.gains:
                    if pilot.gains[gain]['sensor'].watch:
                        break
                else:
                    compute = False
            if compute:
                pilot.process() # implementation specific process

        # servo can only disengage under manual control
        self.servo.ap_enabled = self.enabled.value

        t4 = clock.monotonic()
        if t4-t3 > period/2:
            print(_('autopilot routine is running too _slowly_'), t4-t3)

        if self.enabled.value:
            self.servo.poll()

        if self.starttime > 30:
            # make gps position/velocity prediction from inertial sensors
            self.sensors.gps.predict(self)
            self.sensors.water.compute(self) # calculate leeway and currents

        self.boatimu.poll(not self.enabled.value) # after critical loop is done, only calibrate (avoid updating when underway)
        self.tack.poll()

        if self.heading_command_rate.value:
            # decay integral with heading command changes
            e = self.heading_error_int.value
            sign = 1 if e > 0 else -1
            new_int = max(abs(e)-abs(self.heading_command_rate.value/2), 0)
            self.heading_error_int.set(sign*new_int)

        t5 = clock.monotonic()
        if t5-t4 > period/2 and self.servo.driver:
            print(_('servo is running too _slowly_'), t5-t4)

        self.timings.set([t1-t0, t2-t1, t3-t2, t4-t3, t5-t4, t5-t0])
        self.timestamp.set(t0-self.starttime)

        #if self.watchdog_device:
        #    self.watchdog_device.write('c')

        t6 = clock.monotonic()
        if t6-t0 > period and t0-self.starttime > 5 and self.enabled.value:
            print(_('autopilot iteration running too slow'), t6-t0)

        while self.enabled.value:  # sleep remainder of period
            dt = period - (clock.monotonic() - t0) + sp
            if dt >= period or dt <= 0:
                break

            time.sleep(dt)

        #print('hz', 1/(time.monotonic() - t0))
        #print('times', t1-t0, t2-t1, t3-t2, t4-t3, t5-t4, t6-t5)

def main():
    if os.geteuid() == 0:
        print(_('WARNING: running autopilot as root!!'))
    ap = Autopilot()
    print('pypilot' + _('init complete'), time.monotonic())
    while True:
        ap.iteration()

if __name__ == '__main__':
    main()
