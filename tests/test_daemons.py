# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import contextlib
import io
import os
import sys
import types
import unittest
from unittest import mock

from xtalx import daemons
from xtalx.daemons import (NOT_CHECKED, Backend, Daemon, DaemonError,
                           DaemonState)


class FakeDaemon(Daemon):
    def __init__(self, name, group, warnings=(), error=None,
                 health=NOT_CHECKED):
        super().__init__(name, group, 'The %s daemon' % name)
        self.warnings = list(warnings)
        self.error    = error
        self.answer   = health

    def check(self):
        if self.error:
            raise DaemonError(self.error)
        return self.warnings

    def command(self, debug=False):
        return ['/bin/%s' % self.name] + (['--debug'] if debug else [])

    def working_dir(self):
        return '/tmp'

    def health(self):
        return self.answer


class FakeBackend(Backend):
    def __init__(self):
        super().__init__('/logs')
        self.installed = {}

    def install(self, daemon, debug=False):
        self.installed[daemon.name] = daemon.command(debug)
        return '/agents/%s' % daemon.name

    def uninstall(self, daemon):
        return self.installed.pop(daemon.name, None) is not None

    def state(self, daemon):
        installed = daemon.name in self.installed
        return DaemonState(installed, 77 if installed else None)


def module(name, ds):
    m = types.ModuleType(name)
    m.DAEMONS = ds
    return m


class TestRegistry(unittest.TestCase):
    def provide(self, *modules):
        return mock.patch.dict(sys.modules,
                               {m.__name__: m for m in modules})

    def test_all_daemons(self):
        a, b, c = (FakeDaemon('a', 'g1'), FakeDaemon('b', 'g1'),
                   FakeDaemon('c', 'g2'))
        with self.provide(module('fake_m1', [a, b]), module('fake_m2', [c])):
            self.assertEqual(daemons.all_daemons(('fake_m1', 'fake_m2')),
                             [a, b, c])

    def test_duplicate_names(self):
        with self.provide(module('fake_m1', [FakeDaemon('a', 'g')]),
                          module('fake_m2', [FakeDaemon('a', 'h')])):
            with self.assertRaisesRegex(DaemonError, 'two daemons are named'):
                daemons.all_daemons(('fake_m1', 'fake_m2'))

    def test_name_clashes_with_group(self):
        with self.provide(module('fake_m1', [FakeDaemon('a', 'g'),
                                             FakeDaemon('g', 'h')])):
            with self.assertRaisesRegex(DaemonError,
                                        'g names both a daemon and a group'):
                daemons.all_daemons(('fake_m1',))

    def test_provided(self):
        names = [d.name for d in daemons.all_daemons()]
        self.assertEqual(names, ['monitor-local', 'monitor-reflector'])


class TestSelect(unittest.TestCase):
    def setUp(self):
        self.ds = [FakeDaemon('a', 'g1'), FakeDaemon('b', 'g1'),
                   FakeDaemon('c', 'g2')]

    def test_select(self):
        a, b, c = self.ds
        self.assertEqual(daemons.select(self.ds, ['g1']), [a, b])
        self.assertEqual(daemons.select(self.ds, ['c', 'a']), [a, c])
        self.assertEqual(daemons.select(self.ds, ['g1', 'b']), [a, b])

    def test_unknown(self):
        with self.assertRaisesRegex(DaemonError, 'no daemon or group named '
                                                 'zz'):
            daemons.select(self.ds, ['a', 'zz'])


class TestDirs(unittest.TestCase):
    def test_dirs(self):
        self.assertEqual(daemons.XTALX_PRIV_DIR,
                         os.path.expanduser('~/.xtalx'))
        self.assertEqual(daemons.LOGS_DIR, os.path.expanduser('~/.xtalx/logs'))


class TestFindProgram(unittest.TestCase):
    def test_find(self):
        with mock.patch('shutil.which', return_value='bin/x'):
            self.assertEqual(daemons.find_program('x'),
                             os.path.abspath('bin/x'))
        with mock.patch('shutil.which', return_value=None):
            with self.assertRaisesRegex(DaemonError, "can't find x"):
                daemons.find_program('x')


class TestCommands(unittest.TestCase):
    def setUp(self):
        self.ds = [FakeDaemon('a', 'g1', warnings=['check this']),
                   FakeDaemon('b', 'g1', health=None),
                   FakeDaemon('c', 'g2', health='Connection refused')]
        self.be = FakeBackend()

    def run_cmd(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            daemons.main(list(argv), self.ds, self.be)
        return out.getvalue()

    def test_list(self):
        out = self.run_cmd('list').splitlines()
        self.assertEqual(len(out), 3)
        self.assertEqual(out[0].split(), ['a', 'g1', 'The', 'a', 'daemon'])

    def test_install_group(self):
        out = self.run_cmd('install', 'g1')
        self.assertEqual(sorted(self.be.installed), ['a', 'b'])
        self.assertIn('Installed a: /bin/a\n  as /agents/a\n'
                      '  warning: check this\n', out)
        self.run_cmd('install', 'c', '--debug')
        self.assertEqual(self.be.installed['c'], ['/bin/c', '--debug'])

    def test_install_checks_all_first(self):
        self.ds[1].error = 'b: no database'
        with self.assertRaises(SystemExit) as cm:
            self.run_cmd('install', 'g1')
        self.assertEqual(str(cm.exception), 'error: b: no database')
        self.assertEqual(self.be.installed, {})

    def test_install_needs_names(self):
        with contextlib.redirect_stderr(io.StringIO()) as err:
            with self.assertRaises(SystemExit):
                self.run_cmd('install')
        self.assertIn('install needs the daemons or groups', err.getvalue())

    def test_uninstall(self):
        self.run_cmd('install', 'a')
        out = self.run_cmd('uninstall', 'g1')
        self.assertEqual(out, 'Uninstalled a.\nb was not installed.\n')
        self.assertEqual(self.be.installed, {})

    def test_status(self):
        self.run_cmd('install', 'b', 'c')
        out = self.run_cmd('status').splitlines()
        self.assertEqual(out[0].split(), ['a', 'not', 'installed'])
        self.assertTrue(out[1].endswith('running (pid 77); answers'))
        self.assertTrue(out[2].endswith(
            'running (pid 77); Connection refused'))
        self.assertEqual(len(self.run_cmd('status', 'a').splitlines()), 1)

    def test_status_health_error(self):
        self.ds[0].health = mock.Mock(side_effect=DaemonError('no root'))
        self.run_cmd('install', 'a')
        self.assertIn('; no root', self.run_cmd('status', 'a'))

    def test_unknown_name(self):
        with self.assertRaises(SystemExit) as cm:
            self.run_cmd('status', 'zz')
        self.assertIn('no daemon or group named zz', str(cm.exception))


class TestBackend(unittest.TestCase):
    def test_abstract(self):
        be, d = Backend('/logs'), FakeDaemon('a', 'g')
        self.assertEqual(be.log_path(d), '/logs/a.log')
        for call in (lambda: be.install(d), lambda: be.uninstall(d),
                     lambda: be.state(d)):
            with self.assertRaises(NotImplementedError):
                call()

    @unittest.skipUnless(sys.platform == 'darwin', 'macOS only.')
    def test_macos(self):
        # pylint: disable=import-outside-toplevel
        from xtalx.macos.daemons import LaunchdBackend
        self.assertIsInstance(daemons.backend(), LaunchdBackend)

    def test_other_systems(self):
        with mock.patch('sys.platform', 'linux'):
            with self.assertRaisesRegex(DaemonError, "aren't supported on "
                                                     "linux"):
                daemons.backend()
