# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
What xtalx.daemons is made of: Daemon, which a tool subclasses to
describe a daemon it needs, and Backend, which each operating system's
support subclasses to run them.
'''
import os
import shutil


# Where xtalx keeps its private files, each tool in a directory of its
# own, and the daemons' logs.
XTALX_PRIV_DIR = os.path.expanduser('~/.xtalx')
LOGS_DIR       = os.path.join(XTALX_PRIV_DIR, 'logs')


class DaemonError(Exception):
    pass


class Daemon:
    '''
    A daemon a tool needs, described without reference to any operating
    system: name names it on the command line and to the system (so it
    must be unique, and only use letters, digits and '-'), group is a name
    shared with the tool's other daemons, and description says what it
    does.  Subclasses define command(), and may define the rest.
    '''
    def __init__(self, name, group, description):
        self.name        = name
        self.group       = group
        self.description = description

    def check(self):
        '''
        Checks that the daemon can run, raising DaemonError if it can't,
        and returns a list of warnings about things that may need
        attention.
        '''
        return []

    def command(self, debug=False):
        '''
        Returns the command that runs the daemon, the program's absolute
        path first, logging more if debug.
        '''
        raise NotImplementedError

    def working_dir(self):
        '''
        Returns the directory the daemon runs in, or None for any.
        '''
        return None

    def health(self):
        '''
        Returns None if the daemon is running and answers, a description of
        what's wrong if it doesn't, or NOT_CHECKED if it can't tell.
        '''
        return NOT_CHECKED


NOT_CHECKED = 'not checked'


def find_program(name):
    '''
    Returns the absolute path of the program name on the PATH, for a
    daemon's command(); raises DaemonError if there isn't one.
    '''
    path = shutil.which(name)
    if not path:
        raise DaemonError("can't find %s on the PATH" % name)
    return os.path.abspath(path)


class DaemonState:
    '''
    What the system knows of a daemon: whether it's installed, and its
    process id if it's running (else None).
    '''
    def __init__(self, installed, pid):
        self.installed = installed
        self.pid       = pid


class Backend:
    '''
    How an operating system runs daemons: subclasses install, uninstall
    and inspect them.  Each daemon's output goes to a log named after it
    in logs_dir.
    '''
    def __init__(self, logs_dir=LOGS_DIR):
        self.logs_dir = logs_dir

    def log_path(self, daemon):
        return os.path.join(self.logs_dir, daemon.name + '.log')

    def install(self, daemon, debug=False):
        '''
        Installs daemon, to run as daemon.command(debug), and starts it,
        restarting it if it was already installed.  Returns where its
        definition went, for the user.  Raises DaemonError if it fails.
        '''
        raise NotImplementedError

    def uninstall(self, daemon):
        '''
        Stops daemon and removes it.  Returns True if there was anything
        to remove.  Raises DaemonError if it fails.
        '''
        raise NotImplementedError

    def state(self, daemon):
        '''
        Returns daemon's DaemonState.
        '''
        raise NotImplementedError
