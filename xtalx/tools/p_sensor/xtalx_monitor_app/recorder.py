# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Recording sensors' readings to simple_tsdb.

The monitor can record to two destinations, each switched on or off on its
own: a local tsdbserver, which keeps the readings on this computer, and a
tsdbreflector, which forwards them to a remote server (keeping them locally
only while the remote can't be reached).  Both take writes the same way,
so each is a Recorder with a host and port.

A Recorder sends each sensor's readings through a PushQueue of its own,
with its own connection, as a separate logging process per sensor would:
a server's write throttle then delays each sensor's writes on their own,
and the server's info socket shows each sensor's connection.  Readings go
to the measurement MEASUREMENT in the database DATABASE, in a series named
by the sensor's serial number.
'''
import threading
import time

import simple_tsdb


DATABASE    = 'sensor_data'
MEASUREMENT = 'xtalx_data'

# The usual ports: a local tsdbserver and a local tsdbreflector both listen
# on 4000 unless their configuration says otherwise, so one of them has to
# move, and not to 4001, the default for the tsdbserver's info socket.
LOCAL_PORT     = 4000
REFLECTOR_PORT = 4002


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
    def __init__(self, host='127.0.0.1', port=LOCAL_PORT,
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
