# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import plistlib
import shutil
import stat
import subprocess
import tempfile
import unittest
from unittest import mock

from xtalx.macos import launchctl
from xtalx.macos.launchctl import LaunchctlError


class FakeLaunchctl:
    '''
    Stands in for launchctl.run(), keeping the labels loaded (with their
    pids) and every call.
    '''
    def __init__(self):
        self.calls  = []
        self.loaded = {}

    def __call__(self, *args, check=True):
        self.calls.append(args)
        rc, out = 0, ''
        if args[0] == 'print':
            label = args[1].split('/')[-1]
            if label in self.loaded:
                out = '\tstate = running\n\tpid = %d\n' % self.loaded[label]
            else:
                rc = 113
        elif args[0] == 'bootstrap':
            with open(args[2], 'rb') as f:
                self.loaded[plistlib.load(f)['Label']] = 4321
        elif args[0] == 'bootout':
            self.loaded.pop(args[1].split('/')[-1])
        if check and rc:
            raise LaunchctlError('launchctl failed')
        return subprocess.CompletedProcess(args, rc, out, '')

    def verbs(self):
        return [c[0] for c in self.calls]


class TestPlist(unittest.TestCase):
    def test_full(self):
        p = launchctl.agent_plist('com.example.d', ['/bin/d', '-x'], '/w',
                                  '/logs/d.log')
        self.assertEqual(p, {
            'Label':             'com.example.d',
            'ProgramArguments':  ['/bin/d', '-x'],
            'RunAtLoad':         True,
            'KeepAlive':         True,
            'WorkingDirectory':  '/w',
            'StandardOutPath':   '/logs/d.log',
            'StandardErrorPath': '/logs/d.log',
        })

    def test_minimal(self):
        p = launchctl.agent_plist('com.example.d', ('/bin/d',),
                                  keep_alive=False)
        self.assertEqual(set(p), {'Label', 'ProgramArguments', 'RunAtLoad',
                                  'KeepAlive'})
        self.assertFalse(p['KeepAlive'])

    def test_names(self):
        self.assertEqual(launchctl.domain(), 'gui/%d' % os.getuid())
        self.assertEqual(launchctl.service('com.example.d'),
                         'gui/%d/com.example.d' % os.getuid())
        self.assertEqual(launchctl.plist_path('com.example.d', '/a'),
                         '/a/com.example.d.plist')


class TestRun(unittest.TestCase):
    def test_failure(self):
        r = subprocess.CompletedProcess([], 3, '', 'Boom\n')
        with mock.patch('subprocess.run', return_value=r) as run:
            with self.assertRaisesRegex(LaunchctlError,
                                        'launchctl print x failed: Boom'):
                launchctl.run('print', 'x')
            self.assertIs(launchctl.run('print', 'x', check=False), r)
        self.assertEqual(run.call_args.args[0], ['launchctl', 'print', 'x'])


class TestAgents(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir)
        self.agents = os.path.join(self.dir, 'LaunchAgents')
        self.lc     = FakeLaunchctl()
        patcher     = mock.patch.object(launchctl, 'run', self.lc)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.plist = launchctl.agent_plist('com.example.d', ['/bin/d'])

    def test_install(self):
        path = launchctl.install(self.plist, self.agents)
        self.assertEqual(path, os.path.join(self.agents,
                                            'com.example.d.plist'))
        with open(path, 'rb') as f:
            self.assertEqual(plistlib.load(f), self.plist)
        self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o644)
        self.assertEqual(self.lc.verbs(), ['print', 'enable', 'bootstrap'])
        self.assertTrue(launchctl.is_installed('com.example.d', self.agents))
        self.assertTrue(launchctl.is_loaded('com.example.d'))
        self.assertEqual(launchctl.pid('com.example.d'), 4321)

    def test_reinstall_restarts(self):
        launchctl.install(self.plist, self.agents)
        self.lc.calls.clear()
        launchctl.install(self.plist, self.agents)
        self.assertEqual(self.lc.verbs(),
                         ['print', 'bootout', 'enable', 'bootstrap'])

    def test_uninstall(self):
        launchctl.install(self.plist, self.agents)
        self.assertTrue(launchctl.uninstall('com.example.d', self.agents))
        self.assertFalse(launchctl.is_installed('com.example.d',
                                                self.agents))
        self.assertFalse(launchctl.is_loaded('com.example.d'))
        self.assertIsNone(launchctl.pid('com.example.d'))
        self.assertFalse(launchctl.uninstall('com.example.d', self.agents))

    def test_loaded_without_plist(self):
        # E.g. its property list was deleted by hand: still stopped.
        self.lc.loaded['com.example.d'] = 99
        self.assertTrue(launchctl.uninstall('com.example.d', self.agents))
        self.assertEqual(self.lc.loaded, {})
