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
from xtalx.tools.p_sensor.xtalx_monitor_app import make_app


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
        # The PDF is built from the README.md beside the module, next to
        # the icon.
        self.assertEqual(spec.readme_pdf,
                         os.path.join(os.path.dirname(spec.icon_png),
                                      'README.pdf'))
        self.assertTrue(os.path.isfile(os.path.join(
            os.path.dirname(os.path.dirname(spec.readme_pdf)),
            'README.md')))


class TestCopyReadme(unittest.TestCase):
    def spec(self, readme_pdf):
        return AppSpec(name='Test App', bundle_id='com.example.test-app',
                       exec_name='test-app', module='some.package.app',
                       icon_png='/nowhere/icon.png', readme_pdf=readme_pdf)

    def test_named_after_the_app(self):
        with tempfile.TemporaryDirectory() as tmp:
            pdf = os.path.join(tmp, 'README.pdf')
            with open(pdf, 'wb') as f:
                f.write(b'%PDF new')
            out = os.path.join(tmp, 'out')
            os.mkdir(out)
            dest = os.path.join(out, 'Test App README.pdf')
            with open(dest, 'wb') as f:
                f.write(b'%PDF older')

            self.assertEqual(make_apps.copy_readme(self.spec(pdf), out),
                             dest)
            with open(dest, 'rb') as f:
                self.assertEqual(f.read(), b'%PDF new')

    def test_none(self):
        with tempfile.TemporaryDirectory() as out:
            self.assertIsNone(make_apps.copy_readme(self.spec(None), out))
            self.assertIsNone(make_apps.copy_readme(
                self.spec(os.path.join(out, 'missing.pdf')), out))
            self.assertEqual(os.listdir(out), [])


@unittest.skipUnless(sys.platform == 'darwin', 'Builds macOS bundles.')
class TestBuild(unittest.TestCase):
    def test_builds_every_app(self):
        with tempfile.TemporaryDirectory() as tmp:
            # The real README.pdf exists only once make docs has run.
            pdf = os.path.join(tmp, 'README.pdf')
            with open(pdf, 'wb') as f:
                f.write(b'%PDF')
            out = os.path.join(tmp, 'out')
            os.mkdir(out)
            with mock.patch.object(make_app.APP, 'readme_pdf', pdf):
                with contextlib.redirect_stdout(io.StringIO()):
                    make_apps.main(['--out', out])
            self.assertEqual(sorted(os.listdir(out)),
                             ['XtalX Monitor README.pdf',
                              'XtalX Monitor.app'])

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

    def test_without_readme(self):
        # A copy of xtalx without the README PDF, such as a source checkout
        # before make docs, still builds the app, and says so.
        with tempfile.TemporaryDirectory() as out:
            missing = os.path.join(out, 'missing.pdf')
            stdout  = io.StringIO()
            with mock.patch.object(make_app.APP, 'readme_pdf', missing):
                with contextlib.redirect_stdout(stdout):
                    make_apps.main(['--out', out])
            self.assertEqual(os.listdir(out), ['XtalX Monitor.app'])
            self.assertIn('without its README', stdout.getvalue())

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
