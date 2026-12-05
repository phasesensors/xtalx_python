# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's saved settings: for each recording destination, whether it
is on and its host and port, and the memory limit for the sensors'
readings.  They are kept in a QSettings, which main() makes for the
application (on macOS, a file in ~/Library/Preferences).
'''
from .recorder import LOCAL_PORT, REFLECTOR_PORT


class Destination:
    '''
    A place the monitor can record to: key names it in the settings, title
    and description are shown in the Settings dialog, short_name in the
    status bar, and port is its default port.  reflector says whether it's
    a tsdbreflector rather than a tsdbserver.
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

DEFAULT_HOST = '127.0.0.1'

# Memory sizes are in binary gigabytes, as Macs' RAM is.
GB = 2**30


class DestinationSettings:
    def __init__(self, enabled=False, host=DEFAULT_HOST, port=LOCAL_PORT):
        self.enabled = enabled
        self.host    = host
        self.port    = port

    def __eq__(self, other):
        return (isinstance(other, DestinationSettings) and
                (self.enabled, self.host, self.port) ==
                (other.enabled, other.host, other.port))

    def __repr__(self):
        return 'DestinationSettings(%r, %r, %r)' % (self.enabled, self.host,
                                                    self.port)


def load(qs, dest):
    '''
    Returns dest's DestinationSettings from the QSettings qs, or the
    defaults (off, on this computer, at dest's port) for those not saved.
    '''
    prefix = 'recording/%s/' % dest.key
    return DestinationSettings(
        enabled=qs.value(prefix + 'enabled', False, type=bool),
        host=qs.value(prefix + 'host', DEFAULT_HOST, type=str),
        port=qs.value(prefix + 'port', dest.port, type=int))


def save(qs, dest, ds):
    '''
    Saves dest's DestinationSettings ds in the QSettings qs.
    '''
    prefix = 'recording/%s/' % dest.key
    qs.setValue(prefix + 'enabled', ds.enabled)
    qs.setValue(prefix + 'host', ds.host)
    qs.setValue(prefix + 'port', ds.port)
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
