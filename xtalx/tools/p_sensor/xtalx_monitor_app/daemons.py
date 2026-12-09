# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The XtalX Monitor's daemons, the simple_tsdb databases it records to (see
the recorder module), which xtalx.daemons has the system run:

    python3 -m xtalx.daemons install monitor

    monitor-local      a tsdbserver keeping every reading, in the root
                       local_stsdb;
    monitor-reflector  a tsdbreflector forwarding readings to a remote
                       server, keeping them only while it can't be
                       reached, in the root reflector_stsdb.

Both roots are in DATABASES_DIR, ~/.xtalx/xtalx_monitor_app/databases.

Set the roots up first with tsdbcli2: --init-root, the database and the
measurement the monitor records to, and reflector_stsdb's reflector.cfg.
The monitor records to ports 4000 and 4002 on this computer: 4000 is the
tsdbserver's default, and the reflector's port must be set to 4002 (4001
is the tsdbserver's info port by default).  The daemons run the
tsdbserver and tsdbreflector on the PATH.
'''
import os

from xtalx.daemons.base import (XTALX_PRIV_DIR, Daemon, DaemonError,
                                find_program)

from .recorder import (DATABASE, LOCAL_PORT, MEASUREMENT, REFLECTOR_PORT,
                       check_connection)


DATABASES_DIR = os.path.join(XTALX_PRIV_DIR, 'xtalx_monitor_app',
                             'databases')

# Ports simple_tsdb uses unless its configuration says otherwise.
DEFAULT_PORT      = 4000
DEFAULT_INFO_PORT = 4001

GROUP = 'monitor'


def read_config(path):
    '''
    Returns the "key value" lines of a simple_tsdb configuration file as a
    dict, skipping blank lines and comments, or {} if there's no file.
    '''
    try:
        with open(path, encoding='utf8') as f:
            lines = f.read().splitlines()
    except FileNotFoundError:
        return {}
    cfg = {}
    for line in lines:
        parts = line.split()
        if len(parts) >= 2 and not parts[0].startswith('#'):
            cfg.setdefault(parts[0], parts[1])
    return cfg


class RootInfo:
    '''
    What a database's root holds: its port and info_port (None for a
    reflector, which has no info socket), and whether the monitor's
    measurement exists.
    '''
    def __init__(self, port, info_port, has_measurement):
        self.port            = port
        self.info_port       = info_port
        self.has_measurement = has_measurement


class DatabaseDaemon(Daemon):
    '''
    A simple_tsdb program serving the root root_name in databases_dir:
    tsdbserver, configured by server.cfg (which it may do without), or, if
    reflector, tsdbreflector, configured by reflector.cfg.  monitor_port
    is the port the monitor records to.  others are the
    monitor's other databases, whose ports it mustn't clash with.
    '''
    def __init__(self, name, description, root_name, reflector,
                 monitor_port, databases_dir):
        super().__init__(name, GROUP, description)
        self.root_name     = root_name
        self.reflector     = reflector
        self.monitor_port  = monitor_port
        self.databases_dir = databases_dir
        self.others        = []

    @property
    def program(self):
        return 'tsdbreflector' if self.reflector else 'tsdbserver'

    @property
    def cfg_name(self):
        return 'reflector.cfg' if self.reflector else 'server.cfg'

    @property
    def root(self):
        return os.path.join(self.databases_dir, self.root_name)

    def root_info(self):
        '''
        Checks that the root exists and looks set up, and returns its
        RootInfo; raises DaemonError if it isn't.
        '''
        root = self.root
        if not os.path.isdir(root):
            raise DaemonError('%s: no database at %s; make it with tsdbcli2 '
                              '--init-root' % (self.name, root))
        for name in ('config.txt', 'databases'):
            if not os.path.exists(os.path.join(root, name)):
                raise DaemonError("%s: %s isn't a simple_tsdb root (no %s); "
                                  "make it with tsdbcli2 --init-root"
                                  % (self.name, root, name))
        cfg_path = os.path.join(root, self.cfg_name)
        if self.reflector and not os.path.isfile(cfg_path):
            raise DaemonError('%s: no %s in %s' % (self.name, self.cfg_name,
                                                   root))
        cfg = read_config(cfg_path)
        try:
            port      = int(cfg.get('port', DEFAULT_PORT))
            info_port = (None if self.reflector else
                         int(cfg.get('info_port', DEFAULT_INFO_PORT)))
        except ValueError as e:
            raise DaemonError('%s: bad port in %s: %s'
                              % (self.name, cfg_path, e)) from e
        meas = os.path.join(root, 'databases', DATABASE, MEASUREMENT)
        return RootInfo(port, info_port, os.path.isdir(meas))

    def check(self):
        '''
        Checks the root, and that its ports don't clash with those of the
        monitor's other databases that exist.  Warns if the monitor's
        measurement is missing or the port isn't the monitor's.
        '''
        infos = {self.name: self.root_info()}
        for other in self.others:
            if os.path.isdir(other.root):
                try:
                    infos[other.name] = other.root_info()
                except DaemonError:
                    pass
        check_ports(infos)

        info     = infos[self.name]
        warnings = []
        if not info.has_measurement:
            warnings.append("no %s/%s measurement yet; the monitor can't "
                            "record there until it's made"
                            % (DATABASE, MEASUREMENT))
        if info.port != self.monitor_port:
            warnings.append('the monitor records to port %d, not %d; set '
                            '"port %d" in %s'
                            % (self.monitor_port, info.port,
                               self.monitor_port, self.cfg_name))
        return warnings

    def command(self, debug=False):
        # Without debug, the server logs only errors: its debug output
        # notes every write.
        args = [find_program(self.program), '--root', self.root,
                '--unbuffered']
        if not debug:
            args.append('--no-debug')
        return args

    def working_dir(self):
        return self.root

    def health(self):
        return check_connection('127.0.0.1', self.root_info().port,
                                self.reflector)


def check_ports(infos):
    '''
    Raises DaemonError if any of the ports of the roots, a dict of
    RootInfo by daemon name, clash.
    '''
    used = {}
    for name, info in sorted(infos.items()):
        for what, port in (('port', info.port),
                           ('info_port', info.info_port)):
            if port is None:
                continue
            if port in used:
                raise DaemonError('%s %s %d is also %s; change one in its '
                                  'configuration file'
                                  % (name, what, port, used[port]))
            used[port] = '%s %s' % (name, what)


def make_daemons(databases_dir=DATABASES_DIR):
    '''
    Returns the monitor's daemons, for the roots in databases_dir.
    '''
    local = DatabaseDaemon(
        'monitor-local', 'XtalX Monitor: local simple_tsdb server',
        'local_stsdb', False, LOCAL_PORT, databases_dir)
    reflector = DatabaseDaemon(
        'monitor-reflector', 'XtalX Monitor: simple_tsdb reflector',
        'reflector_stsdb', True, REFLECTOR_PORT, databases_dir)
    local.others     = [reflector]
    reflector.others = [local]
    return [local, reflector]


DAEMONS = make_daemons()
