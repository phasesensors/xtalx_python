# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's saved settings: whether each recording destination is on,
and the memory limit for the sensors' readings.  They are kept in a
QSettings, which main() makes for the application (on macOS, a file in
~/Library/Preferences).
'''
from .recorder import LOCAL_PORT, REFLECTOR_PORT


class Destination:
    '''
    A place the monitor can record to: key names it in the settings, title
    and description are shown in the Settings dialog, short_name in the
    status bar, and port is its port on this computer.  reflector says
    whether it's a tsdbreflector rather than a tsdbserver.
    '''
    def __init__(self, key, title, short_name, description, port,
                 reflector):
        self.key         = key
        self.title       = title
        self.short_name  = short_name
        self.description = description
        self.port        = port
        self.reflector   = reflector


LOCAL = Destination(
    'local', 'Record locally', 'local',
    'Keeps every reading in the simple_tsdb server on this computer.',
    LOCAL_PORT, False)
REFLECTOR = Destination(
    'reflector', 'Reflect off-site', 'off-site',
    'Sends every reading through the simple_tsdb reflector on this '
    'computer to a remote server.  The reflector keeps readings only '
    "while the remote server can't be reached.",
    REFLECTOR_PORT, True)
DESTINATIONS = (LOCAL, REFLECTOR)

# Memory sizes are in binary gigabytes, as Macs' RAM is.
GB = 2**30


def load_enabled(qs, dest):
    '''
    Returns whether recording to dest is on, as saved in the QSettings qs;
    it's off if nothing is saved.
    '''
    return qs.value('recording/%s/enabled' % dest.key, False, type=bool)


def save_enabled(qs, dest, enabled):
    '''
    Saves whether recording to dest is on in the QSettings qs.
    '''
    qs.setValue('recording/%s/enabled' % dest.key, bool(enabled))
    qs.sync()


def load_memory_limit(qs):
    '''
    Returns the memory limit for the sensors' readings saved in the
    QSettings qs, in bytes, or None if none is saved.
    '''
    limit = qs.value('memory/limit_bytes', 0, type=int)
    return limit if limit > 0 else None


def save_memory_limit(qs, limit):
    '''
    Saves the memory limit for the sensors' readings, in bytes, in the
    QSettings qs.
    '''
    qs.setValue('memory/limit_bytes', int(limit))
    qs.sync()
