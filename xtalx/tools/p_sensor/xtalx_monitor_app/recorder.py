# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Recording sensors' readings to simple_tsdb.

The monitor can record to two destinations, each switched on or off on its
own: a local tsdbserver, which keeps the readings on this computer, and a
tsdbreflector, which forwards them to a remote server (keeping them locally
only while the remote can't be reached).  Both run on this computer, at
HOST, and take writes the same way, so each is a Recorder with a port.

A Recorder sends each sensor's readings through a PushQueue of its own,
with its own connection, as a separate logging process per sensor would:
a server's write throttle then delays each sensor's writes on their own,
and the server's info socket shows each sensor's connection.  Readings go
to the measurement MEASUREMENT in the database DATABASE, in a series named
by the sensor's serial number.
'''
import socket
import threading
import time

import simple_tsdb
from simple_tsdb.client import (ConnectionClosedException, StatusCode,
                                StatusException)


DATABASE    = 'sensor_data'
MEASUREMENT = 'xtalx_data'

# The ports the monitor records to: a local tsdbserver and a local
# tsdbreflector both listen on 4000 unless their configuration says
# otherwise, so one of them has to move, and not to 4001, the default for
# the tsdbserver's info socket.
HOST           = '127.0.0.1'
LOCAL_PORT     = 4000
REFLECTOR_PORT = 4002


# How long a connection check may take to connect, and then to get an
# answer.
CHECK_TIMEOUT = 2

STATUS_NAMES = {v: k for k, v in vars(StatusCode).items()
                if isinstance(v, int)}


def error_text(e):
    '''
    Returns a short description of an exception from simple_tsdb's client.
    '''
    if isinstance(e, StatusException):
        return '%s (%d)' % (STATUS_NAMES.get(e.status_code, 'status'),
                            e.status_code)
    if isinstance(e, ConnectionClosedException):
        return 'Connection closed'
    if isinstance(e, (socket.timeout, TimeoutError)):
        return 'No answer'
    return str(e) or type(e).__name__


def open_client(host, port, timeout=CHECK_TIMEOUT):
    '''
    Returns a simple_tsdb Client connected to host:port, giving up after
    timeout seconds to connect, and with that timeout on its socket so
    that requests give up too.  It's a connection of its own: a
    PushQueue's client can only be used from the queue's thread.
    '''
    # Client has no timeouts of its own: connect once with one, so that an
    # unreachable host fails quickly, then give its socket one.
    socket.create_connection((host, port), timeout=timeout).close()
    c = simple_tsdb.Client(host, port)
    c.connect()
    try:
        c.conn.socket.settimeout(timeout)
    except Exception:
        c.close()
        raise
    return c


def ask(client, reflector):
    '''
    Asks the simple_tsdb server (or, if reflector, the tsdbreflector) on
    client whether it's there, raising an exception if it doesn't answer.
    A server is asked for its version; a reflector doesn't answer that, so
    it's asked for the schema of the measurement the monitor records to,
    which also checks that the measurement exists.
    '''
    if reflector:
        client.get_schema(DATABASE, MEASUREMENT)
    else:
        client.get_version_info()


def check_connection(host, port, reflector, timeout=CHECK_TIMEOUT):
    '''
    Returns None if the simple_tsdb server (or, if reflector, the
    tsdbreflector) at host:port answers, on a connection of its own, or a
    description of what went wrong.  See open_client() and ask().
    '''
    try:
        c = open_client(host, port, timeout)
        try:
            ask(c, reflector)
        finally:
            c.close()
    except Exception as e:  # pylint: disable=broad-exception-caught
        return error_text(e)
    return None


CHECKING = 'Checking...'


class ConnectionChecker:
    '''
    Checks whether a Recorder's server (or reflector) answers, in a thread
    of its own so that nothing waits for it.  start() starts a check of the
    recorder's current address unless one is running; result() gives the
    last check's outcome; wait() waits for a running check to finish;
    close() closes its connection.  Called from one thread (the GUI's).

    It keeps the connection a check last got an answer on, and asks again
    on it, connecting afresh only if that fails or the address has
    changed: a server logs every connection, so a new one every few
    seconds would fill its log.  Only one check runs at a time, so the
    connection is never used by two threads at once.  connect is
    open_client(), or a stand-in for tests.
    '''
    def __init__(self, recorder, reflector, connect=open_client):
        self.recorder   = recorder
        self.reflector  = reflector
        self.connect    = connect
        self.lock       = threading.Lock()
        self.thread     = None
        self.client     = None
        self.client_at  = None
        self.address    = None
        self.error      = None
        self.checked_at = None

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self):
        if self.running():
            return
        address     = (self.recorder.host, self.recorder.port)
        self.thread = threading.Thread(target=self._run, args=address,
                                       name='ConnectionChecker')
        self.thread.start()

    def _close_client(self):
        if self.client is not None:
            try:
                self.client.close()
            except Exception:  # pylint: disable=broad-exception-caught
                pass
            self.client    = None
            self.client_at = None

    def _check(self, host, port):
        '''
        Returns None if the server at host:port answers, else what went
        wrong, keeping the connection it answered on.  Runs on the check's
        thread.
        '''
        if self.client is not None and self.client_at == (host, port):
            try:
                ask(self.client, self.reflector)
                return None
            except Exception:  # pylint: disable=broad-exception-caught
                pass
        self._close_client()
        try:
            client = self.connect(host, port)
        except Exception as e:  # pylint: disable=broad-exception-caught
            return error_text(e)
        try:
            ask(client, self.reflector)
        except Exception as e:  # pylint: disable=broad-exception-caught
            try:
                client.close()
            except Exception:  # pylint: disable=broad-exception-caught
                pass
            return error_text(e)
        self.client    = client
        self.client_at = (host, port)
        return None

    def _run(self, host, port):
        error = self._check(host, port)
        with self.lock:
            self.address    = (host, port)
            self.error      = error
            self.checked_at = time.monotonic()

    def wait(self):
        if self.thread is not None:
            self.thread.join()

    def close(self):
        '''
        Waits for any check to finish and closes the connection.
        '''
        self.wait()
        self._close_client()

    def result(self):
        '''
        Returns None if the recorder's server answered the last check of
        its current address, CHECKING if that address hasn't been checked
        yet, or else a description of what went wrong.
        '''
        with self.lock:
            if self.address != (self.recorder.host, self.recorder.port):
                return CHECKING
            return self.error

    def age(self):
        '''
        Returns the seconds since the last check finished, or None.
        '''
        with self.lock:
            if self.checked_at is None:
                return None
            return time.monotonic() - self.checked_at


class SeriesStatus:
    '''
    How a sensor's readings are getting on: queued is the number waiting to
    be sent, pushed the number sent since the queue was made, and
    last_push the time.monotonic() of the last successful write (None if
    there hasn't been one).
    '''
    def __init__(self, queued, pushed, last_push):
        self.queued    = queued
        self.pushed    = pushed
        self.last_push = last_push


class _Series:
    '''
    A sensor's PushQueue and its counts.  pushed and last_push are updated
    from the queue's thread.
    '''
    def __init__(self, queue):
        self.queue     = queue
        self.pushed    = 0
        self.last_push = None


class Recorder:
    '''
    Sends sensors' readings to the simple_tsdb server or reflector at
    host:port while enabled.  record() may be called from any thread; the
    rest from one (the GUI's).

    Each sensor's PushQueue is made, and connects, when the sensor's first
    reading arrives.  Queues outlive being disabled, so that they finish
    sending what they hold, and are closed only by set_address() and
    close().  A closed queue's thread sends what is left and then ends;
    closing() says how many are still at it.  PushQueue retries a failed
    write every 30 s and never gives up, so a queue whose server is gone
    never finishes; its thread is a daemon and doesn't keep the program
    from exiting.

    make_queue makes a PushQueue from (host, port, push_cb=...); tests
    replace it.
    '''
    def __init__(self, host=HOST, port=LOCAL_PORT,
                 make_queue=simple_tsdb.PushQueue):
        self.host       = host
        self.port       = port
        self.make_queue = make_queue
        self.enabled    = False
        self.lock       = threading.Lock()
        self.series     = {}
        self.closed     = []

    @staticmethod
    def path(name):
        return '%s/%s/%s' % (DATABASE, MEASUREMENT, name)

    def set_enabled(self, enabled):
        with self.lock:
            self.enabled = enabled

    def set_address(self, host, port):
        '''
        Sends readings to host:port from now on.  The queues for the old
        address are closed, and send what they hold there.
        '''
        with self.lock:
            if (host, port) == (self.host, self.port):
                return
            self.host, self.port = host, port
            old, self.series = self.series, {}
        self._close(old.values())

    def record(self, name, point):
        '''
        Queues a sensor's reading, a simple_tsdb point, if enabled.  name is
        the sensor's serial number.
        '''
        with self.lock:
            if not self.enabled:
                return
            s = self.series.get(name)
            if s is None:
                s = self.series[name] = self._make_series(self.host,
                                                          self.port)
            s.queue.append(point, self.path(name))

    def _make_series(self, host, port):
        s = None

        def pushed(_point, _cookie):
            s.pushed   += 1
            s.last_push = time.monotonic()

        s = _Series(self.make_queue(host, port, push_cb=pushed))
        return s

    def status(self):
        '''
        Returns a SeriesStatus for each sensor recorded since the address
        was last set, by serial number.
        '''
        with self.lock:
            series = dict(self.series)
        result = {}
        for name, s in series.items():
            q = s.queue
            with q.queue_cond:
                queued = sum(len(ps) for ps in q.queue.values())
            result[name] = SeriesStatus(queued, s.pushed, s.last_push)
        return result

    def close(self):
        '''
        Stops recording and closes every queue.
        '''
        with self.lock:
            self.enabled = False
            old, self.series = self.series, {}
        self._close(old.values())

    def _close(self, series):
        '''
        Tells each queue's thread to end once it has sent everything.
        '''
        for s in series:
            q = s.queue
            with q.queue_cond:
                q.running = False
                q.queue_cond.notify()
            self.closed.append(q)

    def closing(self):
        '''
        Returns the number of closed queues still sending.
        '''
        self.closed = [q for q in self.closed if q.thread.is_alive()]
        return len(self.closed)
