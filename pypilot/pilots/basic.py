#!/usr/bin/env python
#
#   Copyright (C) 2021 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

from pilot import AutopilotPilot

from pypilot import clock
from pypilot.values import *

class BasicPilot(AutopilotPilot):
  def __init__(self, ap, name='basic'):
    super().__init__(name, ap)

    # create extended pid filter
    self.PosGain('P',  .003, .03)   # position (heading error)
#    self.PosGain('I',   0, .05)       # integral
    self.PosGain('D',  .09, 0.24)    # derivative (gyro)
    self.PosGain('DD', .075, 0.24) # rate of derivative
    self.PosGain('PR', .005, .02) # position root
    self.PosGain('FF', .6, 2.4)   # feed forward

  def process(self):
    t = clock.monotonic()
    ap = self.ap

    # compute command
    headingrate = ap.boatimu.SensorValues['headingrate_lowpass'].value
    headingraterate = ap.boatimu.SensorValues['headingraterate_lowpass'].value

    gain_values = {'P': ap.heading_error.value,
#                   'I': ap.heading_error_int.value,
                   'D': headingrate,
                   'DD': headingraterate,
                   'FF': ap.heading_command_rate.value,
    }
    PR = math.sqrt(abs(gain_values['P']))
    if gain_values['P'] < 0:
        PR = -PR
    gain_values['PR'] = PR

    command = self.Compute(gain_values)

    if ap.enabled.value:
        ap.servo.command.command(command)

pilot = BasicPilot
