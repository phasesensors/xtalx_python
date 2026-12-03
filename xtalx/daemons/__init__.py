# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Daemons: programs that xtalx's tools need running in the background,
which the operating system starts when the user logs in and keeps
running.

    python3 -m xtalx.daemons list
    python3 -m xtalx.daemons install NAME...
    python3 -m xtalx.daemons uninstall NAME...
    python3 -m xtalx.daemons status [NAME...]

Each NAME is a daemon's name or a group's, a tool's daemons all sharing
a group; "list" shows them.  status shows every daemon by default.
install checks that each daemon can run before installing any of them,
and installing one again restarts it with any new settings.  The daemons'
output goes to ~/.xtalx/logs.

Each operating system runs the daemons through a Backend: on macOS,
xtalx.macos.daemons.LaunchdBackend, which makes them launchd agents.
Other systems aren't supported yet.

A tool provides daemons by listing them as DAEMONS, a list of Daemon
objects (see the base module), in a module named in DAEMON_MODULES.
'''
import argparse
import importlib
import sys

from .base import (LOGS_DIR, NOT_CHECKED, XTALX_PRIV_DIR, Backend, Daemon,
                   DaemonError, DaemonState, find_program)

__all__ = ['LOGS_DIR', 'NOT_CHECKED', 'XTALX_PRIV_DIR', 'Backend', 'Daemon',
           'DaemonError', 'DaemonState', 'find_program', 'all_daemons',
           'backend', 'main', 'select']


# Modules that provide daemons, each with a list of Daemons named DAEMONS.
DAEMON_MODULES = (
    'xtalx.tools.p_sensor.xtalx_monitor_app.daemons',
)


def backend():
    '''
    Returns the backend for this operating system.
    '''
    if sys.platform == 'darwin':
        # Imported here, as it's macOS-only.
        from xtalx.macos.daemons import (  # pylint: disable=C0415
            LaunchdBackend)
        return LaunchdBackend()
    raise DaemonError("daemons aren't supported on %s yet" % sys.platform)


def all_daemons(modules=DAEMON_MODULES):
    '''
    Returns every daemon the modules provide, checking that their names
    are unique and don't clash with groups.
    '''
    daemons = []
    for m in modules:
        daemons += importlib.import_module(m).DAEMONS
    names = [d.name for d in daemons]
    for name in set(names):
        if names.count(name) > 1:
            raise DaemonError('two daemons are named %s' % name)
    clash = set(names) & {d.group for d in daemons}
    if clash:
        raise DaemonError('%s names both a daemon and a group'
                          % ', '.join(sorted(clash)))
    return daemons


def select(daemons, names):
    '''
    Returns the daemons named by names, each a daemon's name or a group's,
    in the order they're provided.
    '''
    known   = {d.name for d in daemons} | {d.group for d in daemons}
    unknown = [n for n in names if n not in known]
    if unknown:
        raise DaemonError('no daemon or group named %s; see "list"'
                          % ', '.join(unknown))
    return [d for d in daemons if d.name in names or d.group in names]


def cmd_list(daemons, _selected, _be, _args):
    for d in daemons:
        print('%-20s %-10s %s' % (d.name, d.group, d.description))


def cmd_install(_daemons, selected, be, args):
    # Check them all before installing any.
    warnings = {d.name: d.check() for d in selected}
    for d in selected:
        where = be.install(d, args.debug)
        print('Installed %s: %s' % (d.name, ' '.join(d.command(args.debug))))
        print('  as %s' % where)
        for w in warnings[d.name]:
            print('  warning: %s' % w)


def cmd_uninstall(_daemons, selected, be, _args):
    for d in selected:
        if be.uninstall(d):
            print('Uninstalled %s.' % d.name)
        else:
            print('%s was not installed.' % d.name)


def cmd_status(_daemons, selected, be, _args):
    for d in selected:
        st   = be.state(d)
        line = '%-20s ' % d.name
        if not st.installed:
            print(line + 'not installed')
            continue
        line += 'running (pid %d)' % st.pid if st.pid else \
            'installed, not running'
        try:
            health = d.health()
        except DaemonError as e:
            health = str(e)
        if health is None:
            line += '; answers'
        elif health is not NOT_CHECKED:
            line += '; %s' % health
        print(line)


COMMANDS = {'list': cmd_list, 'install': cmd_install,
            'uninstall': cmd_uninstall, 'status': cmd_status}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=sorted(COMMANDS))
    parser.add_argument('names', nargs='*', metavar='NAME',
                        help='Daemons or groups.')
    parser.add_argument('--debug', action='store_true',
                        help='Have the daemons log more, where they can.  '
                             "Their logs aren't rotated.")
    args = parser.parse_args(argv)
    if args.command in ('install', 'uninstall') and not args.names:
        parser.error('%s needs the daemons or groups to %s'
                     % (args.command, args.command))
    return args


def main(argv=None, daemons=None, be=None):
    '''
    Runs the command line argv.  daemons and be replace every provided
    daemon and the system's backend, for tests.
    '''
    args = parse_args(argv)
    try:
        if daemons is None:
            daemons = all_daemons()
        selected = select(daemons, args.names) if args.names else daemons
        if args.command != 'list' and be is None:
            be = backend()
        COMMANDS[args.command](daemons, selected, be, args)
    except DaemonError as e:
        sys.exit('error: %s' % e)
