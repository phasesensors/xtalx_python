# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Installing, removing and inspecting launchd agents: programs launchd runs
for the user while they're logged in, each described by a property list
in ~/Library/LaunchAgents and named by its label.  launchd starts an
agent when the user logs in (or when it's installed), can restart it if
it stops, and sends it SIGTERM when the user logs out, then SIGKILL if it
hasn't exited after its ExitTimeOut (20 s by default).
'''
import os
import plistlib
import subprocess


AGENTS_DIR = os.path.expanduser('~/Library/LaunchAgents')


class LaunchctlError(Exception):
    pass


def domain():
    '''
    Returns the launchd domain of the logged-in user's agents.
    '''
    return 'gui/%d' % os.getuid()


def service(label):
    return '%s/%s' % (domain(), label)


def run(*args, check=True):
    '''
    Runs launchctl with args, and returns the CompletedProcess.  Raises
    LaunchctlError if it fails and check is set.
    '''
    r = subprocess.run(['launchctl'] + list(args), capture_output=True,
                       text=True, check=False)
    if check and r.returncode:
        raise LaunchctlError('launchctl %s failed: %s'
                             % (' '.join(args),
                                (r.stderr or r.stdout).strip()))
    return r


def plist_path(label, agents_dir=AGENTS_DIR):
    return os.path.join(agents_dir, label + '.plist')


def agent_plist(label, args, working_dir=None, log_path=None,
                keep_alive=True):
    '''
    Returns the property list of an agent that runs args (the program's
    absolute path first: launchd doesn't search the PATH) when the user
    logs in, in working_dir if given, writing its output and errors to
    log_path if given, and restarting it whenever it stops if keep_alive.
    '''
    plist = {
        'Label':            label,
        'ProgramArguments': list(args),
        'RunAtLoad':        True,
        'KeepAlive':        keep_alive,
    }
    if working_dir is not None:
        plist['WorkingDirectory'] = working_dir
    if log_path is not None:
        plist['StandardOutPath']   = log_path
        plist['StandardErrorPath'] = log_path
    return plist


def is_installed(label, agents_dir=AGENTS_DIR):
    return os.path.exists(plist_path(label, agents_dir))


def is_loaded(label):
    '''
    Returns True if launchd knows the agent, running or not.
    '''
    return run('print', service(label), check=False).returncode == 0


def pid(label):
    '''
    Returns the pid of the agent's process, or None if it isn't running
    (or isn't loaded).
    '''
    r = run('print', service(label), check=False)
    if r.returncode:
        return None
    for line in r.stdout.splitlines():
        parts = line.strip().split(' = ')
        if len(parts) == 2 and parts[0] == 'pid':
            return int(parts[1])
    return None


def install(plist, agents_dir=AGENTS_DIR):
    '''
    Writes an agent's property list, as agent_plist() returns, into
    agents_dir and starts the agent, stopping it first if it's already
    loaded.  Returns the property list's path.
    '''
    label = plist['Label']
    os.makedirs(agents_dir, exist_ok=True)
    if is_loaded(label):
        run('bootout', service(label))
    path = plist_path(label, agents_dir)
    with open(path, 'wb') as f:
        plistlib.dump(plist, f)
    # launchd refuses property lists that others can write.
    os.chmod(path, 0o644)
    # An agent disabled earlier (e.g. by launchctl disable) won't start.
    run('enable', service(label))
    run('bootstrap', domain(), path)
    return path


def uninstall(label, agents_dir=AGENTS_DIR):
    '''
    Stops the agent, if it's loaded, and removes its property list.
    Returns True if there was anything to remove.
    '''
    found = False
    if is_loaded(label):
        run('bootout', service(label))
        found = True
    path = plist_path(label, agents_dir)
    if os.path.exists(path):
        os.remove(path)
        found = True
    return found
