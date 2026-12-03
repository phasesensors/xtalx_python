# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import threading
import time
import unittest
from unittest import mock

from xtalx.tools.p_sensor.xtalx_monitor_app import recorder
from xtalx.tools.p_sensor.xtalx_monitor_app.recorder import Recorder


def wait_for(cond, timeout=5):
    deadline = time.monotonic() + timeout
    while not cond():
        if time.monotonic() > deadline:
            raise AssertionError('Timed out waiting for condition.')
        time.sleep(0.005)


class FakeServers:
    '''
    Stands in for simple_tsdb's Client, which PushQueue makes, keeping the
    points written to each (host, port) by series path.  While gate is
    clear, writes wait for it.
    '''
    def __init__(self):
        self.points  = {}
        self.clients = []
        self.lock    = threading.Lock()
        self.gate    = threading.Event()
        self.gate.set()

    def client(self, host, port, **_kwargs):
        servers = self

        class Client:
            def __init__(self):
                self.address = (host, port)

            @staticmethod
            def get_schema(_database, _measurement):
                return 'schema'

            def write_points(self, database, measurement, series, _schema,
                             points):
                servers.gate.wait()
                path = '%s/%s/%s' % (database, measurement, series)
                with servers.lock:
                    servers.points.setdefault((self.address, path),
                                              []).extend(points)

        c = Client()
        self.clients.append(c)
        return c

    def written(self, address, name):
        with self.lock:
            return list(self.points.get((address, Recorder.path(name)), []))


class TestRecorder(unittest.TestCase):
    def setUp(self):
        self.servers = FakeServers()
        patcher = mock.patch('simple_tsdb.push_queue.Client',
                             self.servers.client)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.rec = Recorder('127.0.0.1', 4000)
        self.addCleanup(self.finish)

    def finish(self):
        self.servers.gate.set()
        self.rec.close()
        wait_for(lambda: self.rec.closing() == 0)

    def test_disabled_by_default(self):
        self.rec.record('S-1', {'time_ns': 1})
        self.assertEqual(self.servers.clients, [])
        self.assertEqual(self.rec.status(), {})

    def test_path(self):
        self.assertEqual(Recorder.path('S-1'), 'sensor_data/xtalx_data/S-1')

    def test_one_connection_per_sensor(self):
        self.rec.set_enabled(True)
        for t in range(3):
            self.rec.record('S-1', {'time_ns': t})
            self.rec.record('S-2', {'time_ns': t + 10})
        addr = ('127.0.0.1', 4000)
        wait_for(lambda: len(self.servers.written(addr, 'S-1')) == 3 and
                 len(self.servers.written(addr, 'S-2')) == 3)
        self.assertEqual([p['time_ns']
                          for p in self.servers.written(addr, 'S-2')],
                         [10, 11, 12])
        self.assertEqual(len(self.servers.clients), 2)

    def test_status(self):
        self.servers.gate.clear()
        self.rec.set_enabled(True)
        self.rec.record('S-1', {'time_ns': 1})
        # The first point is being written; the next two wait behind it.
        wait_for(lambda: self.rec.status()['S-1'].queued == 0)
        self.rec.record('S-1', {'time_ns': 2})
        self.rec.record('S-1', {'time_ns': 3})
        st = self.rec.status()['S-1']
        self.assertEqual((st.queued, st.pushed, st.last_push), (2, 0, None))

        self.servers.gate.set()
        wait_for(lambda: self.rec.status()['S-1'].pushed == 3)
        st = self.rec.status()['S-1']
        self.assertEqual(st.queued, 0)
        self.assertIsNotNone(st.last_push)

    def test_disabling_keeps_sending_queued_points(self):
        self.servers.gate.clear()
        self.rec.set_enabled(True)
        self.rec.record('S-1', {'time_ns': 1})
        self.rec.record('S-1', {'time_ns': 2})
        self.rec.set_enabled(False)
        self.rec.record('S-1', {'time_ns': 3})
        self.servers.gate.set()
        addr = ('127.0.0.1', 4000)
        wait_for(lambda: len(self.servers.written(addr, 'S-1')) == 2)
        time.sleep(0.05)
        self.assertEqual([p['time_ns']
                          for p in self.servers.written(addr, 'S-1')],
                         [1, 2])

    def test_new_address(self):
        self.servers.gate.clear()
        self.rec.set_enabled(True)
        self.rec.record('S-1', {'time_ns': 1})
        self.rec.set_address('127.0.0.1', 4001)
        self.assertEqual(self.rec.closing(), 1)
        self.rec.record('S-1', {'time_ns': 2})
        self.servers.gate.set()

        # The old queue sends what it had to the old address and ends.
        wait_for(lambda: self.rec.closing() == 0)
        self.assertEqual(
            self.servers.written(('127.0.0.1', 4000), 'S-1'),
            [{'time_ns': 1}])
        wait_for(lambda: self.servers.written(('127.0.0.1', 4001), 'S-1'))
        self.assertEqual(
            self.servers.written(('127.0.0.1', 4001), 'S-1'),
            [{'time_ns': 2}])

    def test_same_address_keeps_queues(self):
        self.rec.set_enabled(True)
        self.rec.record('S-1', {'time_ns': 1})
        self.rec.set_address('127.0.0.1', 4000)
        self.assertEqual(self.rec.closing(), 0)
        self.assertEqual(list(self.rec.status()), ['S-1'])

    def test_close_sends_everything_then_ends(self):
        self.servers.gate.clear()
        self.rec.set_enabled(True)
        for t in range(5):
            self.rec.record('S-1', {'time_ns': t})
        self.rec.record('S-2', {'time_ns': 0})
        self.rec.close()
        self.assertEqual(self.rec.closing(), 2)
        self.assertEqual(self.rec.status(), {})
        self.rec.record('S-1', {'time_ns': 99})

        self.servers.gate.set()
        wait_for(lambda: self.rec.closing() == 0)
        addr = ('127.0.0.1', 4000)
        self.assertEqual(len(self.servers.written(addr, 'S-1')), 5)
        self.assertEqual(len(self.servers.written(addr, 'S-2')), 1)

    def test_close_while_idle(self):
        self.rec.set_enabled(True)
        self.rec.record('S-1', {'time_ns': 1})
        wait_for(lambda: self.rec.status()['S-1'].pushed == 1)
        self.rec.close()
        wait_for(lambda: self.rec.closing() == 0)

    def test_ports(self):
        self.assertNotEqual(recorder.LOCAL_PORT, recorder.REFLECTOR_PORT)
