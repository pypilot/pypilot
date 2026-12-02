#!/usr/bin/env python
#
#   Copyright (C) 2020 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

import math
import time

import pyjson
from resolv import resolv

class Value:
    def __init__(self, name, initial, **kwargs):
        self.name = name
        self.watch = False
        self.set(initial)

        self.info = {'type': 'Value'}
        if 'profiled' in kwargs and kwargs['profiled']:
            self.info['profiled'] = kwargs['profiled']
            self.info['persistent'] = True
        # if persistent argument make the server store/load this value regularly
        if 'persistent' in kwargs and kwargs['persistent']:
            self.info['persistent'] = True

    def update(self, value):
        if self.value != value:
            self.set(value)

    def get_msg(self):
        if isinstance(self.value, str):
            return '"' + self.value + '"'
        if isinstance(self.value, bool):
            return 'true' if self.value else 'false'
        return str(self.value)

    def set(self, value):
        self.value = value
        if self.watch:
            if self.watch.period == 0: # and False:   # disable immediate
                self.client.send(self.name+'='+self.get_msg()+'\n')

            elif self.pwatch:
                t0 = time.monotonic()
                if t0 >= self.watch.time:
                    self.watch.time = t0 # watch already expired, increment time
                self.client.values.insert_watch(self.watch)
                self.pwatch = False

class JSONValue(Value):
    def __init__(self, name, initial, **kwargs):
      super().__init__(name, initial, **kwargs)

    def get_msg(self):
        return pyjson.dumps(self.value)

class DictionaryValue(JSONValue):
    def __init__(self, name, initial, types, **kwargs):
        self.types = types
        super().__init__(name, initial, **kwargs)

    def valid(self, value):
        if not isinstance(value, dict):
            print('invalid set:', self.name, 'requires dictionary')
            return False
        for name, item in value.items():
            if not isinstance(name, str) or not isinstance(item, tuple(self.types)):
                print('invalid value in dictionary for', self.name, ':', name, ',', item)
                return False
        return True
        
    def set(self, value):
        if self.valid(value):
            super().set(value)

    # modifies the existing dictionary in place
    def update(self, key, value):
        if self.value.get(key) != value:
            self.value[key] = value
            super().set(self.value)
    
def round_value(value, fmt):
    if type(value) == type([]):
        ret = '['
        if len(value):
            ret += round_value(value[0], fmt)
            for item in value[1:]:
                ret += ', ' + round_value(item, fmt)
        return ret + ']'
    elif type(value) == bool:
        if value:
            return 'true'
        return 'false'
    try:
        if math.isnan(value):
            return '"nan"'
        return fmt % value
    except Exception as e:
        return str(e)

class RoundedValue(Value):
    def __init__(self, name, initial, **kwargs):
        super().__init__(name, initial, **kwargs)

    def get_msg(self):
        return round_value(self.value, '%.4f')

class StringValue(Value):
    def __init__(self, name, initial, **kwargs):
        super().__init__(name, initial, **kwargs)

    def get_msg(self):
        if type(self.value) == bool:
            strvalue = 'true' if self.value else 'false'
        else:
            strvalue = '"' + self.value + '"'
        return strvalue

class SensorValue(Value):
    def __init__(self, name, initial=False, fmt='%.4f', **kwargs):
        super().__init__(name, initial, **kwargs)
        self.directional = 'directional' in kwargs and kwargs['directional']
        self.fmt = fmt # round to 4 places unless overridden

        self.info['type'] = 'SensorValue'
        if self.directional:
            self.info['directional'] = True

    def get_msg(self):
        value = self.value
        if type(value) == type(tuple()):
            value = list(value)
        return round_value(value, self.fmt)

class HeadingOffset(SensorValue):
    def __init__(self, name):
        super().__init__(name, 0, directional=True)

    def update(self, offset, d):
        offset = resolv(offset, self.value)
        super().update(resolv(d*offset + (1-d)*self.value))

# a value that may be modified by external clients
class Property(Value):
    def __init__(self, name, initial, **kwargs):
        super().__init__(name, initial, **kwargs)
        self.info['writable'] = True

class ResettableValue(Property):
    def __init__(self, name, initial, fmt=None, **kwargs):
        self.initial = initial
        super().__init__(name, initial, **kwargs)
        self.fmt = fmt
        self.info['type'] = 'ResettableValue'

    def get_msg(self):
        if self.fmt:
            return round_value(self.value, self.fmt)
        return str(self.value) # do not round if fmt is not set

    def set(self, value):
        if not value:
            value = self.initial # override value
        super().set(value)

class RangeProperty(Property):
    # step: values snap to min_value + a multiple of it, and clients edit
    # the value as a number rather than with a slider. An int step keeps ints.
    def __init__(self, name, initial, min_value, max_value, step=None, **kwargs):
        self.min_value = min_value
        self.max_value = max_value
        self.step = step
        if initial < min_value or initial > max_value:
            print(_('invalid initial value for range property'), name, initial)
        super().__init__(name, initial, **kwargs)

        self.info['type'] = 'RangeProperty'
        self.info['min'] = self.min_value
        self.info['max'] = self.max_value
        if step:
            self.info['step'] = step

    def get_msg(self):
        if isinstance(self.value, int):
            return str(self.value)
        return '%.4f' % self.value

    def set(self, value):
        if value is None:
            return
        try:
            value = float(value) # try to convert to number
        except ValueError:
            return # ignore invalid value
        if not math.isfinite(value):
            return
        if self.step:
            value = self.min_value + round((value - self.min_value) / self.step) * self.step
            if isinstance(self.step, int) and isinstance(self.min_value, int):
                value = int(value)
        if value >= self.min_value and value <= self.max_value:
            super().set(value)

    def set_max(self, max_value):
        self.max_value = max_value
        if self.value > max_value:
            self.set(max_value)

# a range property that is persistent and specifies the units
class RangeSetting(RangeProperty):
    def __init__(self, name, initial, min_value, max_value, units, **kwargs):
        self.units = units
        super().__init__(name, initial, min_value, max_value, persistent=True, **kwargs)

        self.info['type'] = 'RangeSetting'
        self.info['units'] = self.units

class EnumProperty(Property):
    def __init__(self, name, initial, choices, **kwargs):
        self.choices = choices
        super().__init__(name, initial, **kwargs)
        self.info['type'] = 'EnumProperty'
        self.info['choices'] = self.choices

    def set(self, value):
        for choice in self.choices:
            try: # accept floating point equivilent, 10.0 is 10
                if float(choice) != float(value):
                    continue
            except (ValueError, TypeError):
                if str(choice) != str(value):
                    continue
            super().set(value)
            return
        print(_('invalid set'), self.name, '=', value)

class BooleanValue(Value):
    def __init__(self, name, initial, **kwargs):
        super().__init__(name, initial, **kwargs)

    def get_msg(self):
        return 'true' if self.value else 'false'

class BooleanProperty(BooleanValue):
    def __init__(self, name, initial, **kwargs):
        super().__init__(name, initial, **kwargs)
        self.info['writable'] = True
        self.info['type'] = 'BooleanProperty'

    def set(self, value):
        super().set(not not value)
