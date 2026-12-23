# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
SensorSettings: the settings of a connected sensor that the user can change
while its reading thread, the only one that may send it commands, runs.
'''
import threading


class Setting:
    '''
    One of a sensor's settings, whose value is now value.
    set_value(new_value) sends the sensor a new one, or is None if it can't
    be changed.  describe(new_value)
    returns what that is doing, for an error message.
    '''
    def __init__(self, value, set_value, describe):
        self.value     = value
        self.set_value = set_value
        self.describe  = describe


class SensorSettings:
    '''
    The settings of a sensor, by name; none until its reading thread adds
    them.  change_value(), called from the GUI thread, just notes the value
    wanted, and the reading thread, which calls send_changes() between
    reads, has the setting's set_value() send it.
    '''
    def __init__(self):
        # wanted is the value wanted for each setting.  Both are shared,
        # under lock, but only the reading thread changes settings.
        self.settings = {}
        self.lock     = threading.Lock()
        self.wanted   = {}

    def add(self, name, value, set_value=None, describe=None):
        '''
        Adds a setting, called from the reading thread when the sensor
        connects.  value is what the sensor has it set to now.
        set_value(new_value) is called from the reading thread to change it,
        and describe(new_value) if that fails, to say what did, by default
        "setting <name> to <new_value>".  Without set_value, the setting is
        only for showing.
        '''
        if name in self.settings:
            raise ValueError('There is already a setting %r.' % name)
        setting = Setting(
            value, set_value,
            describe or (lambda v: 'setting %s to %s' % (name, v)))
        with self.lock:
            self.settings[name] = setting
            self.wanted[name]   = value

    def values(self):
        '''
        Returns a dictionary of the value that each setting is at, or is
        about to be.
        '''
        with self.lock:
            return dict(self.wanted)

    def change_value(self, name, value):
        '''
        Has the reading thread change a setting to value, if the sensor has
        that setting.
        '''
        with self.lock:
            if name in self.wanted:
                if self.settings[name].set_value is None:
                    raise ValueError("Setting %r can't be changed." % name)
                self.wanted[name] = value

    def send_changes(self, errors, failed):
        '''
        Sends the sensor each value that has changed, from the reading
        thread.  If that raises one of errors, the setting goes back to
        showing what it was, rather than being tried for ever, and
        failed(what, e) is called with what failed and the exception.
        '''
        for name, value in self.values().items():
            s = self.settings[name]
            if value == s.value:
                continue
            try:
                s.set_value(value)
                s.value = value
            except errors as e:
                with self.lock:
                    # Unless the user has changed it again meanwhile.
                    if self.wanted[name] == value:
                        self.wanted[name] = s.value
                failed(s.describe(value), e)
