# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's sensors and simulation, kept free of Qt so they can be tested
on their own.

Each sensor has an entry holding its history and its own sampling thread,
as real sensors will.  Threads hand their readings over through the entry's
pending list; the GUI drains it from the Qt main thread.
'''
import math
import random
import threading
import time

from xtalx.p_sensor import make_fake_polynomials
from xtalx.tools.simulation import (PressureController, PressureSensor,
                                    PressureVessel)


SAMPLE_PERIOD_SECS = 0.1
FULL_SCALE_PSI     = 10000

# Each new fake sensor gets errors drawn uniformly from these ranges: an
# offset and a slope (relative to ambient) giving up to about 1.5 PSI of
# error at full scale, plus a little noise.
P_OFFSET_PSI = 0.5
P_SLOPE      = 1e-4
T_OFFSET_C   = 0.1
P_NOISE_PSI  = 0.05
T_NOISE_C    = 0.005

# State of the "show all" checkbox, from the sensors' show/hide checkboxes.
SHOW_NONE = 0
SHOW_SOME = 1
SHOW_ALL  = 2


def show_all_state(visibles):
    '''
    Returns SHOW_ALL if every value in visibles is true, SHOW_NONE if none
    is (or there are none), else SHOW_SOME.
    '''
    visibles = list(visibles)
    n = sum(1 for v in visibles if v)
    if n and n == len(visibles):
        return SHOW_ALL
    return SHOW_SOME if n else SHOW_NONE


def show_all_target(state):
    '''
    Clicking the "show all" checkbox shows every sensor if none were shown,
    and otherwise hides them all.  Returns the visibility to apply.
    '''
    return state == SHOW_NONE


def _nan(v):
    return math.nan if v is None else v


class Sample:
    '''
    One row of a sensor's history.  t is in seconds since the monitor
    started; the values are NaN where the reading was out of range, and all
    of them are NaN for the gap marking a disconnection.
    '''
    __slots__ = ('t', 'pressure_psi', 'temp_c', 'pressure_freq', 'temp_freq')

    def __init__(self, t, pressure_psi, temp_c, pressure_freq, temp_freq):
        self.t             = t
        self.pressure_psi  = pressure_psi
        self.temp_c        = temp_c
        self.pressure_freq = pressure_freq
        self.temp_freq     = temp_freq

    @staticmethod
    def gap(t):
        return Sample(t, math.nan, math.nan, math.nan, math.nan)

    def is_gap(self):
        values = (self.pressure_psi, self.temp_c, self.pressure_freq,
                  self.temp_freq)
        return all(math.isnan(v) for v in values)


class SensorThread(threading.Thread):
    '''
    Samples a sensor every period seconds until stop() is called.  The first
    sample comes after a random delay of up to one period, so that sensors
    sample at different points in each period, as independent real sensors
    do.  For each sample it calls before_sample(), then posts the reading to
    the entry.
    '''
    def __init__(self, entry, before_sample, period, rng):
        super().__init__(name='Sensor %s' % entry.name)
        self.entry         = entry
        self.before_sample = before_sample
        self.period        = period
        self.phase         = rng.uniform(0, period)
        self.stop_event    = threading.Event()

    def stop(self):
        self.stop_event.set()

    def run(self):
        deadline = time.monotonic() + self.phase
        while not self.stop_event.wait(max(0, deadline - time.monotonic())):
            self.before_sample(self.entry)
            self.entry.post(self.entry.sensor.read_measurement())

            # Skip any periods we missed rather than sampling in a burst.
            deadline += self.period
            now = time.monotonic()
            if deadline < now:
                deadline += math.ceil((now - deadline) / self.period) * \
                    self.period


class SensorEntry:
    '''
    A sensor known to the monitor, connected or not.  Its history stays
    after it disconnects and resumes in the same series if it reconnects.

    history is only touched by the thread that calls drain() (the GUI);
    the sampling thread only appends to pending, under the lock.
    '''
    def __init__(self, monitor, name, sensor):
        self.monitor   = monitor
        self.name      = name
        self.sensor    = sensor
        self.visible   = True
        self.thread    = None
        self.lock      = threading.Lock()
        self.pending   = []
        self.history   = []
        self.color     = None

    @property
    def connected(self):
        return self.thread is not None

    def post(self, m):
        '''
        Queues a Measurement from the sampling thread.
        '''
        s = Sample(self.monitor.ns_to_t(m.time_ns), _nan(m.pressure_psi),
                   _nan(m.temp_c), _nan(m.pressure_freq), _nan(m.temp_freq))
        with self.lock:
            self.pending.append(s)

    def post_gap(self):
        with self.lock:
            self.pending.append(Sample.gap(self.monitor.now_t()))

    def drain(self):
        '''
        Moves the queued samples into history and returns them.
        '''
        with self.lock:
            new, self.pending = self.pending, []
        self.history.extend(new)
        return new

    def latest(self):
        '''
        Returns the newest sample in history, or None.
        '''
        return self.history[-1] if self.history else None


class Monitor:
    '''
    The fake sensors, all measuring one PressureVessel, and the simulated
    PressureController that controls it using one of them.  The first sensor
    added becomes the controller's.  The controller's sensor can't be
    disconnected or removed.

    Sensors are named FAKE-1, FAKE-2, ... in the order they are added, and
    names are never reused.

    The controller is polled from its sensor's sampling thread, just before
    that thread reads the sensor, so that one sensor is never read from two
    threads at once (FakeSensor.time_ns_increasing() isn't thread-safe).
    '''
    def __init__(self, period=SAMPLE_PERIOD_SECS, seed=None,
                 full_scale_psi=FULL_SCALE_PSI):
        self.period            = period
        self.rng               = random.Random(seed)
        self.polys             = make_fake_polynomials(full_scale_psi)
        self.t0_ns             = time.time_ns()
        self.vessel            = PressureVessel()
        self.controller        = None
        self.controller_entry  = None
        self.ctl_lock          = threading.Lock()
        self.entries           = []
        self.next_index        = 1

    def ns_to_t(self, time_ns):
        return (time_ns - self.t0_ns) / 1e9

    def now_t(self):
        return self.ns_to_t(time.time_ns())

    def add_sensor(self):
        '''
        Creates and connects a new fake sensor with random errors and
        returns its entry.
        '''
        name   = 'FAKE-%u' % self.next_index
        rng    = self.rng
        sensor = PressureSensor(
            name, *self.polys, self.vessel,
            p_error_offset_psi=rng.uniform(-P_OFFSET_PSI, P_OFFSET_PSI),
            p_error_slope=rng.uniform(-P_SLOPE, P_SLOPE),
            t_error_offset_c=rng.uniform(-T_OFFSET_C, T_OFFSET_C),
            p_noise_psi=P_NOISE_PSI, t_noise_c=T_NOISE_C,
            seed=rng.getrandbits(64))
        self.next_index += 1

        entry = SensorEntry(self, name, sensor)
        self.entries.append(entry)
        if self.controller is None:
            self.controller       = PressureController(self.vessel, sensor)
            self.controller_entry = entry
        self.connect(entry)
        return entry

    def connect(self, entry):
        '''
        Starts sampling a disconnected sensor.
        '''
        assert not entry.connected
        entry.thread = SensorThread(entry, self._before_sample, self.period,
                                    self.rng)
        entry.thread.start()

    def disconnect(self, entry):
        '''
        Stops sampling a sensor and marks a gap in its history.
        '''
        if entry is self.controller_entry:
            raise ValueError("Can't disconnect the controller's sensor.")
        if not entry.connected:
            return
        entry.thread.stop()
        entry.thread.join()
        entry.thread = None
        entry.post_gap()

    def remove(self, entry):
        '''
        Forgets a sensor entirely, disconnecting it first if needed.
        '''
        self.disconnect(entry)
        self.entries.remove(entry)

    def set_controller_entry(self, entry):
        '''
        Makes the controller use a connected sensor.
        '''
        if not entry.connected:
            raise ValueError("The controller's sensor must be connected.")
        with self.ctl_lock:
            with self.controller.lock:
                self.controller.sensor = entry.sensor
            self.controller_entry = entry

    def _before_sample(self, entry):
        with self.ctl_lock:
            if entry is self.controller_entry:
                self.controller.poll()

    def minus_action(self, entry):
        '''
        What the '-' button does with the selected entry: 'disconnect' a
        connected sensor, 'remove' a disconnected one, or None if nothing is
        selected or it is the controller's sensor.
        '''
        if entry is None or entry is self.controller_entry:
            return None
        return 'disconnect' if entry.connected else 'remove'

    @staticmethod
    def plus_action(entry):
        '''
        What the '+' button does with the selected entry: 'reconnect' a
        disconnected sensor, otherwise 'add' a new one.
        '''
        if entry is not None and not entry.connected:
            return 'reconnect'
        return 'add'

    def shutdown(self):
        '''
        Stops and joins every sampling thread.  Safe to call more than once.
        '''
        threads = [e.thread for e in self.entries if e.thread is not None]
        for t in threads:
            t.stop()
        for t in threads:
            t.join()
        for e in self.entries:
            e.thread = None
