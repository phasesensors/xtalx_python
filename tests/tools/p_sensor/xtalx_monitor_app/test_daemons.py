# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import shutil
import tempfile
import unittest
from unittest import mock

from xtalx.daemons import DaemonError
from xtalx.tools.p_sensor.xtalx_monitor_app import daemons
from xtalx.tools.p_sensor.xtalx_monitor_app.daemons import (RootInfo,
                                                            check_ports,
                                                            make_daemons,
                                                            read_config)


REFLECTOR_CFG = '''# Comment
port 4002
remote_host example.com
remote_user u
remote_password p

map sensor_data logger_data
'''


def make_root(d, cfg=None, measurement=True):
    '''
    Makes a stand-in simple_tsdb root for the daemon d, with its
    configuration file holding cfg (a string) if given.
    '''
    root = d.root
    os.makedirs(os.path.join(root, 'databases'))
    with open(os.path.join(root, 'config.txt'), 'w', encoding='utf8') as f:
        f.write('chunk_size 2M\n')
    if cfg is not None:
        with open(os.path.join(root, d.cfg_name), 'w', encoding='utf8') as f:
            f.write(cfg)
    if measurement:
        os.makedirs(os.path.join(root, 'databases', 'sensor_data',
                                 'xtalx_data'))
    return root


class TempDatabases(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp)
        self.local, self.reflector = make_daemons(self.tmp)


class TestDaemons(unittest.TestCase):
    def test_provided(self):
        local, reflector = daemons.DAEMONS
        self.assertEqual((local.name, local.group, local.program),
                         ('monitor-local', 'monitor', 'tsdbserver'))
        self.assertEqual((reflector.name, reflector.program),
                         ('monitor-reflector', 'tsdbreflector'))
        self.assertEqual(local.root,
                         os.path.expanduser(
                             '~/.xtalx/xtalx_monitor_app/databases/'
                             'local_stsdb'))
        self.assertEqual(reflector.root,
                         os.path.expanduser(
                             '~/.xtalx/xtalx_monitor_app/databases/'
                             'reflector_stsdb'))
        self.assertEqual(local.others, [reflector])
        self.assertEqual(reflector.others, [local])


class TestReadConfig(unittest.TestCase):
    def test_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'reflector.cfg')
            with open(path, 'w', encoding='utf8') as f:
                f.write(REFLECTOR_CFG)
            cfg = read_config(path)
            self.assertEqual(read_config(os.path.join(tmp, 'nope')), {})
        self.assertEqual(cfg['port'], '4002')
        self.assertEqual(cfg['map'], 'sensor_data')
        self.assertNotIn('#', cfg)


class TestRootInfo(TempDatabases):
    def test_missing(self):
        with self.assertRaisesRegex(DaemonError,
                                    'monitor-local: no database at'):
            self.local.root_info()

    def test_not_a_root(self):
        os.makedirs(self.local.root)
        with self.assertRaisesRegex(DaemonError, "isn't a simple_tsdb root"):
            self.local.root_info()

    def test_local_defaults(self):
        make_root(self.local)
        info = self.local.root_info()
        self.assertEqual((info.port, info.info_port, info.has_measurement),
                         (4000, 4001, True))

    def test_local_ports(self):
        make_root(self.local, 'port 4100\ninfo_port 4101\n',
                  measurement=False)
        info = self.local.root_info()
        self.assertEqual((info.port, info.info_port, info.has_measurement),
                         (4100, 4101, False))

    def test_reflector_needs_config(self):
        make_root(self.reflector)
        with self.assertRaisesRegex(DaemonError, 'no reflector.cfg'):
            self.reflector.root_info()

    def test_reflector(self):
        make_root(self.reflector, REFLECTOR_CFG)
        info = self.reflector.root_info()
        self.assertEqual((info.port, info.info_port), (4002, None))

    def test_bad_port(self):
        make_root(self.local, 'port forty\n')
        with self.assertRaisesRegex(DaemonError, 'bad port'):
            self.local.root_info()


class TestCheckPorts(unittest.TestCase):
    def test_clash(self):
        for reflector_port in (4000, 4001):
            with self.subTest(reflector_port=reflector_port):
                with self.assertRaisesRegex(DaemonError,
                                            'is also monitor-local'):
                    check_ports({'monitor-local': RootInfo(4000, 4001, True),
                                 'monitor-reflector':
                                     RootInfo(reflector_port, None, True)})

    def test_ok(self):
        check_ports({'monitor-local': RootInfo(4000, 4001, True),
                     'monitor-reflector': RootInfo(4002, None, True)})


class TestCheck(TempDatabases):
    def test_ok(self):
        make_root(self.local)
        make_root(self.reflector, REFLECTOR_CFG)
        self.assertEqual(self.local.check(), [])
        self.assertEqual(self.reflector.check(), [])

    def test_only_one_database(self):
        # The other's root needn't exist.
        make_root(self.local)
        self.assertEqual(self.local.check(), [])

    def test_clash_with_other(self):
        make_root(self.local)
        make_root(self.reflector, REFLECTOR_CFG.replace('4002', '4001'))
        for d in (self.local, self.reflector):
            with self.subTest(d=d.name):
                with self.assertRaisesRegex(
                        DaemonError, 'monitor-reflector port 4001 is also '
                                     'monitor-local info_port'):
                    d.check()

    def test_broken_other_ignored(self):
        make_root(self.local)
        os.makedirs(self.reflector.root)
        self.assertEqual(self.local.check(), [])

    def test_warnings(self):
        make_root(self.local, 'port 4100\n', measurement=False)
        warnings = self.local.check()
        self.assertEqual(len(warnings), 2)
        self.assertIn('no sensor_data/xtalx_data measurement', warnings[0])
        self.assertEqual(warnings[1], 'the monitor records to port 4000, '
                                      'not 4100; set "port 4000" in '
                                      'server.cfg')


class TestCommand(TempDatabases):
    def test_command(self):
        with mock.patch('shutil.which', return_value='/opt/bin/tsdbserver'):
            self.assertEqual(self.local.command(),
                             ['/opt/bin/tsdbserver', '--root',
                              self.local.root, '--unbuffered', '--no-debug'])
            self.assertNotIn('--no-debug', self.local.command(debug=True))
        self.assertEqual(self.local.working_dir(), self.local.root)

    def test_reflector_program(self):
        with mock.patch('shutil.which',
                        return_value='/opt/bin/tsdbreflector') as which:
            self.reflector.command()
        which.assert_called_once_with('tsdbreflector')

    def test_no_program(self):
        with mock.patch('shutil.which', return_value=None):
            with self.assertRaisesRegex(DaemonError,
                                        "can't find tsdbserver on the PATH"):
                self.local.command()


class TestHealth(TempDatabases):
    def test_health(self):
        make_root(self.local, 'port 4100\n')
        make_root(self.reflector, REFLECTOR_CFG)
        with mock.patch.object(daemons, 'check_connection',
                               return_value=None) as check:
            self.assertIsNone(self.local.health())
            self.assertIsNone(self.reflector.health())
        self.assertEqual(check.call_args_list,
                         [mock.call('127.0.0.1', 4100, False),
                          mock.call('127.0.0.1', 4002, True)])

    def test_no_root(self):
        with self.assertRaises(DaemonError):
            self.local.health()
