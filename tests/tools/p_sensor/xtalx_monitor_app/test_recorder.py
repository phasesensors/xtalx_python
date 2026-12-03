# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import socket
import threading
import time
import unittest
from unittest import mock

from simple_tsdb.client import (ConnectionClosedException, StatusCode,
                                StatusException)

from xtalx.tools.p_sensor.xtalx_monitor_app import recorder
from xtalx.tools.p_sensor.xtalx_monitor_app.recorder import (
    CHECKING, ConnectionChecker, Recorder, check_connection, error_text)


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


class TestErrorText(unittest.TestCase):
    def test_texts(self):
        self.assertEqual(
            error_text(StatusException(StatusCode.NO_SUCH_MEASUREMENT)),
            'NO_SUCH_MEASUREMENT (-19)')
        self.assertEqual(error_text(StatusException(-999)), 'status (-999)')
        self.assertEqual(error_text(ConnectionClosedException()),
                         'Connection closed')
        self.assertEqual(error_text(socket.timeout()), 'No answer')
        self.assertEqual(error_text(ConnectionRefusedError(
            61, 'Connection refused')), '[Errno 61] Connection refused')
        self.assertEqual(error_text(ValueError()), 'ValueError')


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class TestCheckConnection(unittest.TestCase):
    def test_nothing_listening(self):
        err = check_connection('127.0.0.1', free_port(), False)
        self.assertIn('refused', err.lower())

    def test_no_answer(self):
        # Accepts the connection but never answers.
        with socket.socket() as srv:
            srv.bind(('127.0.0.1', 0))
            srv.listen()
            port = srv.getsockname()[1]
            t0   = time.monotonic()
            err  = check_connection('127.0.0.1', port, False, timeout=0.2)
        self.assertEqual(err, 'No answer')
        self.assertLess(time.monotonic() - t0, 2)

    def check_with(self, client, reflector):
        with socket.socket() as srv:
            srv.bind(('127.0.0.1', 0))
            srv.listen()
            port = srv.getsockname()[1]
            with mock.patch('simple_tsdb.Client', return_value=client):
                return check_connection('127.0.0.1', port, reflector)

    def test_server_answers(self):
        client = mock.Mock()
        self.assertIsNone(self.check_with(client, False))
        client.get_version_info.assert_called_once_with()
        client.get_schema.assert_not_called()
        client.conn.socket.settimeout.assert_called_once()
        client.close.assert_called_once_with()

    def test_reflector_answers(self):
        client = mock.Mock()
        self.assertIsNone(self.check_with(client, True))
        client.get_schema.assert_called_once_with('sensor_data',
                                                  'xtalx_data')
        client.get_version_info.assert_not_called()

    def test_reflector_without_measurement(self):
        client = mock.Mock()
        client.get_schema.side_effect = StatusException(
            StatusCode.NO_SUCH_MEASUREMENT)
        self.assertEqual(self.check_with(client, True),
                         'NO_SUCH_MEASUREMENT (-19)')
        client.close.assert_called_once_with()


class FakeClient:
    '''
    A connection to a stand-in server: answers while server.up, and counts
    the requests it gets.
    '''
    def __init__(self, server):
        self.server = server
        self.closed = False

    def _request(self, what):
        assert not self.closed
        self.server.requests.append(what)
        if not self.server.up:
            raise ConnectionClosedException()

    def get_version_info(self):
        self._request('version')

    def get_schema(self, database, measurement):
        self._request('schema %s/%s' % (database, measurement))

    def close(self):
        self.closed = True


class FakeServer:
    '''
    Stands in for open_client(): makes FakeClients while up, refuses
    connections while refuse is set, and counts connections.
    '''
    def __init__(self):
        self.up       = True
        self.refuse   = False
        self.connects = []
        self.clients  = []
        self.requests = []
        self.gate     = threading.Event()
        self.gate.set()

    def connect(self, host, port):
        self.gate.wait()
        self.connects.append((host, port))
        if self.refuse:
            raise ConnectionRefusedError(61, 'Connection refused')
        c = FakeClient(self)
        self.clients.append(c)
        return c


class TestConnectionChecker(unittest.TestCase):
    def setUp(self):
        self.rec     = Recorder('127.0.0.1', 4000)
        self.server  = FakeServer()
        self.checker = ConnectionChecker(self.rec, True,
                                         connect=self.server.connect)
        self.addCleanup(self.finish)

    def finish(self):
        self.server.gate.set()
        self.checker.close()

    def check(self):
        self.checker.start()
        self.checker.wait()
        return self.checker.result()

    def test_check(self):
        self.assertEqual(self.checker.result(), CHECKING)
        self.assertIsNone(self.checker.age())
        self.server.gate.clear()
        self.checker.start()
        self.checker.start()
        self.assertTrue(self.checker.running())
        self.server.gate.set()
        self.checker.wait()
        self.assertIsNone(self.checker.result())
        self.assertLess(self.checker.age(), 5)
        self.assertEqual(self.server.connects, [('127.0.0.1', 4000)])
        self.assertEqual(self.server.requests,
                         ['schema sensor_data/xtalx_data'])

    def test_server_asked_for_version(self):
        checker = ConnectionChecker(self.rec, False,
                                    connect=self.server.connect)
        checker.start()
        checker.close()
        self.assertEqual(self.server.requests, ['version'])

    def test_reuses_connection(self):
        for _ in range(3):
            self.assertIsNone(self.check())
        self.assertEqual(len(self.server.connects), 1)
        self.assertEqual(len(self.server.requests), 3)

    def test_reconnects_when_connection_fails(self):
        self.check()
        old = self.server.clients[0]
        # The server restarted: the old connection fails, a new one works.
        self.server.clients[0].server = FakeServer()
        self.server.clients[0].server.up = False
        self.assertIsNone(self.check())
        self.assertTrue(old.closed)
        self.assertEqual(len(self.server.connects), 2)

    def test_server_down(self):
        self.check()
        self.server.up     = False
        self.server.refuse = True
        self.assertEqual(self.check(), '[Errno 61] Connection refused')
        self.assertTrue(self.server.clients[0].closed)
        self.assertIsNone(self.checker.client)
        # Back up: a fresh connection.
        self.server.up     = True
        self.server.refuse = False
        self.assertIsNone(self.check())
        self.assertEqual(len(self.server.connects), 3)

    def test_no_answer_on_new_connection(self):
        self.server.up = False
        self.assertEqual(self.check(), 'Connection closed')
        self.assertTrue(self.server.clients[0].closed)
        self.assertIsNone(self.checker.client)

    def test_new_address(self):
        self.check()
        self.rec.set_address('127.0.0.1', 4100)
        self.assertEqual(self.checker.result(), CHECKING)
        self.assertIsNone(self.check())
        self.assertTrue(self.server.clients[0].closed)
        self.assertEqual(self.server.connects,
                         [('127.0.0.1', 4000), ('127.0.0.1', 4100)])

    def test_close(self):
        self.check()
        self.checker.close()
        self.assertTrue(self.server.clients[0].closed)
        self.assertIsNone(self.checker.client)
        self.checker.close()
