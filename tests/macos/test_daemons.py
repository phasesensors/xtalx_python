# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import plistlib
import shutil
import tempfile
import unittest
from unittest import mock

from xtalx.daemons import DaemonError
from xtalx.macos import launchctl
from xtalx.macos.daemons import LaunchdBackend

from ..test_daemons import FakeDaemon
from .test_launchctl import FakeLaunchctl


class TestLaunchdBackend(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp)
        self.agents = os.path.join(tmp, 'LaunchAgents')
        self.logs   = os.path.join(tmp, 'logs')
        self.lc     = FakeLaunchctl()
        patcher     = mock.patch.object(launchctl, 'run', self.lc)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.be = LaunchdBackend(self.agents, self.logs)
        self.d  = FakeDaemon('a', 'g')

    def test_install(self):
        path = self.be.install(self.d, debug=True)
        self.assertEqual(path, os.path.join(self.agents,
                                            'com.phasesensors.xtalx.a.plist'))
        with open(path, 'rb') as f:
            p = plistlib.load(f)
        self.assertEqual(p['Label'], 'com.phasesensors.xtalx.a')
        self.assertEqual(p['ProgramArguments'], ['/bin/a', '--debug'])
        self.assertEqual(p['WorkingDirectory'], '/tmp')
        self.assertEqual(p['StandardOutPath'],
                         os.path.join(self.logs, 'a.log'))
        self.assertTrue(os.path.isdir(self.logs))
        st = self.be.state(self.d)
        self.assertEqual((st.installed, st.pid), (True, 4321))

    def test_uninstall(self):
        self.be.install(self.d)
        self.assertTrue(self.be.uninstall(self.d))
        st = self.be.state(self.d)
        self.assertEqual((st.installed, st.pid), (False, None))
        self.assertFalse(self.be.uninstall(self.d))

    def test_launchctl_errors(self):
        def fail(*args, **_kwargs):
            if args[0] == 'print':
                return mock.Mock(returncode=113, stdout='')
            raise launchctl.LaunchctlError('launchctl bootstrap failed: no')

        with mock.patch.object(launchctl, 'run', fail):
            with self.assertRaisesRegex(DaemonError, 'bootstrap failed'):
                self.be.install(self.d)
