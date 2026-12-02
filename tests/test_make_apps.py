# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import contextlib
import io
import os
import plistlib
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

import xtalx
from xtalx import make_apps
from xtalx.make_apps import AppSpec


SPEC = AppSpec(name='Test App', bundle_id='com.example.test-app',
               exec_name='test-app', module='some.package.app',
               icon_png='/nowhere/icon.png')

PKG_ROOT = os.path.dirname(os.path.realpath(xtalx.__path__[0]))


class TestLauncherScript(unittest.TestCase):
    def test_installed_xtalx(self):
        script = make_apps.launcher_script(SPEC, '/usr/bin/python3', None)
        self.assertTrue(script.startswith('#!/bin/sh\n'))
        self.assertNotIn('PYTHONPATH', script)
        self.assertIn('cd "$HOME"\n', script)
        self.assertTrue(script.endswith(
            'exec /usr/bin/python3 -m some.package.app "$@"\n'))

    def test_source_checkout(self):
        # Paths are quoted for the shell.
        script = make_apps.launcher_script(SPEC, '/my python/bin/python3',
                                           '/my src/xtalx_python')
        self.assertIn("export PYTHONPATH='/my src/xtalx_python'"
                      '${PYTHONPATH:+:$PYTHONPATH}\n', script)
        self.assertIn("exec '/my python/bin/python3' -m some.package.app",
                      script)


class TestXtalxRoot(unittest.TestCase):
    def run_finds(self, stdout, returncode=0):
        r = subprocess.CompletedProcess([], returncode, stdout=stdout)
        return mock.patch('subprocess.run', return_value=r)

    def test_same_copy(self):
        with self.run_finds(os.path.realpath(xtalx.__path__[0]) + '\n'):
            self.assertIsNone(make_apps.xtalx_root('/usr/bin/python3'))

    def test_other_copy(self):
        with self.run_finds('/elsewhere/site-packages/xtalx\n'):
            self.assertEqual(make_apps.xtalx_root('/usr/bin/python3'),
                             PKG_ROOT)

    def test_not_found(self):
        with self.run_finds('', returncode=1):
            self.assertEqual(make_apps.xtalx_root('/usr/bin/python3'),
                             PKG_ROOT)

    def test_this_interpreter(self):
        # Really run it: the answer depends on how xtalx is installed here,
        # but it is either None or the directory holding this xtalx.
        self.assertIn(make_apps.xtalx_root(sys.executable),
                      (None, PKG_ROOT))


class TestAppSpecs(unittest.TestCase):
    def test_monitor(self):
        specs = make_apps.app_specs()
        self.assertEqual([s.name for s in specs], ['XtalX Monitor'])
        spec = specs[0]
        self.assertEqual(spec.module,
                         'xtalx.tools.p_sensor.xtalx_monitor_app')
        self.assertTrue(os.path.isfile(spec.icon_png))


@unittest.skipUnless(sys.platform == 'darwin', 'Builds macOS bundles.')
class TestBuild(unittest.TestCase):
    def test_builds_every_app(self):
        with tempfile.TemporaryDirectory() as out:
            with contextlib.redirect_stdout(io.StringIO()):
                make_apps.main(['--out', out])
            self.assertEqual(os.listdir(out), ['XtalX Monitor.app'])

            contents = os.path.join(out, 'XtalX Monitor.app', 'Contents')
            with open(os.path.join(contents, 'Info.plist'), 'rb') as f:
                info = plistlib.load(f)
            self.assertEqual(info['CFBundleName'], 'XtalX Monitor')
            self.assertEqual(info['CFBundleIdentifier'],
                             'com.phasesensors.xtalx-monitor')
            self.assertEqual(info['CFBundleShortVersionString'],
                             make_apps.version())

            exe = os.path.join(contents, 'MacOS', info['CFBundleExecutable'])
            self.assertTrue(os.access(exe, os.X_OK))
            with open(exe, encoding='utf8') as f:
                self.assertIn('-m xtalx.tools.p_sensor.xtalx_monitor_app',
                              f.read())
            self.assertTrue(os.path.getsize(
                os.path.join(contents, 'Resources', 'AppIcon.icns')))

    @unittest.expectedFailure
    def test_prefers_arm64(self):
        # A bundle whose executable is a script has no architectures of its
        # own, so LaunchServices runs it as Intel code: under Rosetta, or
        # not at all on a Mac without Rosetta.  The launcher must ask for
        # arm64 first.
        with tempfile.TemporaryDirectory() as out:
            with contextlib.redirect_stdout(io.StringIO()):
                make_apps.main(['--out', out])
            plist = os.path.join(out, 'XtalX Monitor.app', 'Contents',
                                 'Info.plist')
            with open(plist, 'rb') as f:
                info = plistlib.load(f)
            self.assertEqual(info.get('LSArchitecturePriority'),
                             ['arm64', 'x86_64'])

    def test_replaces_older_app(self):
        with tempfile.TemporaryDirectory() as out:
            stale = os.path.join(out, 'XtalX Monitor.app', 'stale')
            os.makedirs(stale)
            with contextlib.redirect_stdout(io.StringIO()):
                make_apps.main(['--out', out])
            self.assertFalse(os.path.exists(stale))


class TestDefaultPython(unittest.TestCase):
    def test_venv_interpreter_kept(self):
        # A venv's python is a link to the base interpreter; resolving it
        # would run the app outside the venv, so the default is the path
        # it was run as.
        with tempfile.TemporaryDirectory() as venv:
            os.mkdir(os.path.join(venv, 'bin'))
            python = os.path.join(venv, 'bin', 'python')
            os.symlink(os.path.realpath(sys.executable), python)
            with mock.patch('sys.executable', python):
                args = make_apps.parse_args('test', [])
            self.assertEqual(args.python, python)
