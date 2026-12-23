# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import threading
import time
import unittest
from unittest import mock

from xtalx.p_sensor import FakeSensor
from xtalx.p_sensor.fake_sensor import AMBIENT_C, AMBIENT_PSI
from xtalx.tools.p_sensor.xtalx_monitor_app import model, tiers
from xtalx.tools.p_sensor.xtalx_monitor_app.history import (
    History, Sample, latest_reading)
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (
    SHOW_ALL, SHOW_NONE, SHOW_SOME, Monitor, SensorEntry, show_all_state,
    show_all_target)


# Sample quickly so the threaded tests don't take long.
PERIOD = 0.01


def wait_for(cond, timeout=5):
    '''
    Waits until cond() is true, failing after timeout seconds.
    '''
    deadline = time.monotonic() + timeout
    while not cond():
        if time.monotonic() > deadline:
            raise AssertionError('Timed out waiting for condition.')
        time.sleep(0.005)


class TestShowAll(unittest.TestCase):
    def test_state(self):
        self.assertEqual(show_all_state([]), SHOW_NONE)
        self.assertEqual(show_all_state([False, False]), SHOW_NONE)
        self.assertEqual(show_all_state([True, False]), SHOW_SOME)
        self.assertEqual(show_all_state([True]), SHOW_ALL)
        self.assertEqual(show_all_state(iter([True, True])), SHOW_ALL)

    def test_target(self):
        # Clicking when all or some are shown hides them all; clicking when
        # none are shown shows them all.
        self.assertFalse(show_all_target(SHOW_ALL))
        self.assertFalse(show_all_target(SHOW_SOME))
        self.assertTrue(show_all_target(SHOW_NONE))


def samples(n, t0=0):
    return [Sample(t0 + i, 100 + i, 20 + i, 5e4 + i, 2.6e5 + i)
            for i in range(n)]


class TestHistory(unittest.TestCase):
    def test_empty(self):
        h = History()
        self.assertEqual(len(h), 0)
        self.assertEqual(list(h), [])
        self.assertEqual(h, [])
        self.assertEqual(len(h.column('t')), 0)
        with self.assertRaises(IndexError):
            h[0]  # pylint: disable=W0104

    def test_extend_and_read(self):
        h = History()
        h.extend(samples(3))
        h.extend([])
        h.extend(samples(2, t0=3) + [Sample.gap(5)])
        self.assertEqual(len(h), 6)
        self.assertEqual(h[0], Sample(0, 100, 20, 5e4, 2.6e5))
        self.assertEqual(h[-1], Sample.gap(5))
        self.assertEqual(h[-2], Sample(4, 101, 21, 5e4 + 1, 2.6e5 + 1))
        self.assertEqual(list(h.column('t')), [0, 1, 2, 3, 4, 5])
        self.assertEqual(list(h.column('temp_c')[:2]), [20, 21])
        self.assertTrue(math.isnan(h.column('pressure_psi')[-1]))
        self.assertEqual(h, samples(3) + samples(2, t0=3) +
                         [Sample.gap(5)])
        for i in (6, -7):
            with self.assertRaises(IndexError):
                h[i]  # pylint: disable=W0104

    def test_grows(self):
        # Past the first capacity, a little at a time and all at once.
        h = History(capacity=4)
        for i in range(10):
            h.extend(samples(1, t0=i))
        h.extend(samples(3000, t0=10))
        self.assertEqual(len(h), 3010)
        self.assertGreaterEqual(h.data.shape[1], 3010)
        self.assertEqual(list(h.column('t')), list(range(3010)))

    def test_columns_are_views(self):
        h = History()
        h.extend(samples(3))
        self.assertIs(h.column('t').base, h.data)

    def test_from_columns(self):
        h = History.from_columns([0, 1], [10, 11], [20, 21], [30, 31],
                                 [40, 41])
        self.assertEqual(h, [Sample(0, 10, 20, 30, 40),
                             Sample(1, 11, 21, 31, 41)])
        h.extend(samples(1, t0=2))
        self.assertEqual(len(h), 3)


class FixedSensor(FakeSensor):
    '''
    Returns a fixed reading, or out-of-range values if out_of_range is set.
    '''
    out_of_range = False
    report_id    = None

    def read_measurement(self):
        if self.out_of_range:
            return self.get_perturbed_measurement(500, 1e9)
        return self.get_perturbed_measurement(22, 100)


class TestSensorEntry(unittest.TestCase):
    def setUp(self):
        self.monitor = Monitor(period=PERIOD)
        self.sensor  = FixedSensor('FIXED', *self.monitor.polys)
        self.entry   = SensorEntry(self.monitor, 'FIXED', self.sensor)

    def test_post_and_drain(self):
        m = self.sensor.read_measurement()
        self.entry.post(m)
        self.assertEqual(self.entry.history, [])
        new = self.entry.drain()
        self.assertEqual(len(new), 1)
        self.assertEqual(self.entry.history, new)
        s = new[0]
        self.assertAlmostEqual(s.t, (m.time_ns - self.monitor.t0_ns) / 1e9)
        self.assertEqual(s.pressure_psi, m.pressure_psi)
        self.assertEqual(s.temp_c, m.temp_c)
        self.assertEqual(s.pressure_freq, m.pressure_freq)
        self.assertEqual(s.temp_freq, m.temp_freq)
        self.assertFalse(s.is_gap())
        self.assertEqual(self.entry.drain(), [])
        self.assertEqual(self.entry.latest(), s)

    def test_out_of_range_is_nan(self):
        self.sensor.out_of_range = True
        self.entry.post(self.sensor.read_measurement())
        s = self.entry.drain()[0]
        self.assertTrue(s.is_gap())
        for v in (s.pressure_psi, s.temp_c, s.pressure_freq, s.temp_freq):
            self.assertTrue(math.isnan(v))

    def test_overflow_is_nan_in_history(self):
        # An overflowed or underflowed frequency, which an XTIHR gives as
        # +/-inf, is kept only in the latest reading.
        m = self.sensor.read_measurement()
        m.pressure_freq = math.inf
        m.temp_freq     = -math.inf
        m.pressure_psi  = m.temp_c = None
        self.entry.post(m)
        new = self.entry.drain()
        for s in (new[0], self.entry.latest()):
            self.assertEqual((s.pressure_freq, s.temp_freq),
                             (math.inf, -math.inf))
            # So the sensor list shows it as out of range.
            self.assertFalse(s.is_gap())
        self.assertTrue(self.entry.history[0].is_gap())

        self.entry.post_gap()
        self.entry.drain()
        self.assertTrue(self.entry.latest().is_gap())

    def test_gap(self):
        before = self.monitor.now_t()
        self.entry.post_gap()
        s = self.entry.drain()[0]
        self.assertTrue(s.is_gap())
        self.assertGreaterEqual(s.t, before)
        self.assertLessEqual(s.t, self.monitor.now_t())

    def test_latest_empty(self):
        self.assertIsNone(self.entry.latest())
        self.assertFalse(self.entry.connected)

    def test_no_adapter(self):
        # Only an XHTISS is read through an adapter.
        self.assertIsNone(self.entry.adapter)

    def test_latest_reading(self):
        a = Sample(1, 10.0, 20.0, 50000.0, 262000.0)
        b = Sample(2, math.nan, 20.0, 50000.0, 262000.0)
        self.assertIsNone(latest_reading([]))
        self.assertIsNone(latest_reading([Sample.gap(1)]))
        self.assertIs(latest_reading([a, b]), b)
        # Gaps are passed over.
        self.assertIs(latest_reading([a, Sample.gap(3)]), a)


class ListRecorder:
    def __init__(self):
        self.records = []

    def record(self, name, point):
        self.records.append((name, point))


class TestRecording(unittest.TestCase):
    def post(self, kind, **kwargs):
        rec     = ListRecorder()
        monitor = Monitor(period=PERIOD, recorders=[rec], **kwargs)
        sensor  = FixedSensor('S-1', *monitor.polys)
        entry   = SensorEntry(monitor, 'S-1', sensor, kind=kind)
        m       = sensor.read_measurement()
        entry.post(m, 1234)
        return rec, m

    def test_real_sensor(self):
        rec, m = self.post(model.KIND_XHTISS)
        self.assertEqual(rec.records,
                         [('S-1', m.to_combined_stsdb_point(1234))])

    def test_overflow_not_recorded(self):
        rec     = ListRecorder()
        monitor = Monitor(period=PERIOD, recorders=[rec])
        sensor  = FixedSensor('S-1', *monitor.polys)
        entry   = SensorEntry(monitor, 'S-1', sensor, kind=model.KIND_XTI)
        for f in (math.inf, -math.inf):
            m = sensor.read_measurement()
            m.pressure_freq = f
            m.pressure_psi  = None
            entry.post(m)
            point = rec.records[-1][1]
            self.assertIsNone(point['pressure_freq_hz'])
            self.assertIsNone(point['pressure_psi'])
            # The other crystal's readings are.
            self.assertEqual(point['temp_freq_hz'], m.temp_freq)
            self.assertEqual(point['temp_c'], m.temp_c)

    def test_fake_sensor_not_recorded(self):
        rec, _ = self.post(model.KIND_FAKE)
        self.assertEqual(rec.records, [])

    def test_fake_sensor_recorded_if_asked(self):
        rec, _ = self.post(model.KIND_FAKE, record_fakes=True)
        self.assertEqual([(n, p['time_ns']) for n, p in rec.records],
                         [('S-1', 1234)])

    def test_discarded(self):
        # Readings before discard_until are neither kept nor recorded.
        rec     = ListRecorder()
        monitor = Monitor(period=PERIOD, recorders=[rec])
        sensor  = FixedSensor('S-1', *monitor.polys)
        entry   = SensorEntry(monitor, 'S-1', sensor, kind=model.KIND_XTI)
        entry.discard_for(10)
        entry.post(sensor.read_measurement())
        self.assertEqual((rec.records, entry.drain()), ([], []))
        now = time.monotonic()
        with mock.patch.object(model.time, 'monotonic',
                               return_value=now + 10.5):
            entry.post(sensor.read_measurement())
        self.assertEqual(len(rec.records), 1)
        self.assertEqual(len(entry.drain()), 1)

    def test_every_recorder(self):
        recs    = [ListRecorder(), ListRecorder()]
        monitor = Monitor(period=PERIOD, recorders=recs)
        sensor  = FixedSensor('S-1', *monitor.polys)
        entry   = SensorEntry(monitor, 'S-1', sensor, kind=model.KIND_XTI)
        entry.post(sensor.read_measurement())
        self.assertEqual([len(r.records) for r in recs], [1, 1])


class TestOscillatorDiscard(unittest.TestCase):
    def setUp(self):
        self.rec     = ListRecorder()
        self.monitor = Monitor(period=PERIOD, recorders=[self.rec],
                               discard_secs=2, discard_osc=True)
        self.sensor  = FixedSensor('S-1', *self.monitor.polys)
        self.entry   = SensorEntry(self.monitor, 'S-1', self.sensor,
                                   kind=model.KIND_XTI)
        self.now     = time.monotonic()
        p = mock.patch.object(model.time, 'monotonic', lambda: self.now)
        p.start()
        self.addCleanup(p.stop)

    def post(self):
        '''
        Posts a reading; returns the names of the values it is without in
        the history and in the recording (None if it isn't recorded).
        '''
        self.rec.records.clear()
        self.entry.post(self.sensor.read_measurement())
        s, = self.entry.drain()
        plotted = {f for f in model.POINT_KEYS if math.isnan(getattr(s, f))}
        if not self.rec.records:
            return plotted, None
        point = self.rec.records[0][1]
        return plotted, {f for f, k in model.POINT_KEYS.items()
                         if point[k] is None}

    def test_connecting(self):
        # Everything, until the GUI has the first reading that is kept.
        e = self.entry
        self.assertFalse(e.awaiting)
        for _ in range(2):
            e.discard_for(2)
            self.assertTrue(e.awaiting)
            self.assertEqual(e.dropped_fields(), set(model.POINT_KEYS))
            self.now += 1.9
            e.post(self.sensor.read_measurement())
            self.assertEqual(e.drain(), [])
            self.now += 0.2
            # A gap from the last time it was connected isn't a reading.
            e.post_gap()
            e.drain()
            self.assertEqual(e.dropped_fields(), set(model.POINT_KEYS))
            self.assertEqual(self.post(), (set(), set()))
            self.assertFalse(e.awaiting)
            self.assertEqual(e.dropped_fields(), set())

    def test_connecting_without_discarding(self):
        self.entry.discard_for(0)
        self.assertTrue(self.entry.awaiting)
        self.assertEqual(self.entry.dropped_fields(), set())
        self.post()
        self.assertFalse(self.entry.awaiting)

    def test_each_oscillator(self):
        # A pressure in PSI needs both.
        for osc, fields in (('P', {'pressure_freq', 'pressure_psi'}),
                            ('T', {'temp_freq', 'temp_c', 'pressure_psi'})):
            with self.subTest(osc=osc):
                self.entry.osc_switched(osc, True)
                self.assertEqual(self.entry.dropped_fields(), fields)
                self.assertEqual(self.post(), (fields, fields))
                self.now += 1.9
                self.assertEqual(self.post(), (fields, fields))
                self.now += 0.2
                # Until there is a reading with them.
                self.assertEqual(self.entry.dropped_fields(), fields)
                self.assertEqual(self.post(), (set(), set()))
                self.assertEqual(self.entry.dropped_fields(), set())

    def test_both(self):
        # Nothing is left to record, and the plots get a gap.
        self.entry.osc_switched('P', True)
        self.now += 1
        self.entry.osc_switched('T', True)
        self.assertEqual(self.post(), (set(model.POINT_KEYS), None))
        # Each for its own time.
        self.now += 1.5
        fields = set(model.OSC_FIELDS['T'])
        self.assertEqual(self.post(), (fields, fields))

    def test_reconnecting(self):
        # Oscillators switched when it was last connected don't matter.
        self.entry.osc_switched('P', True)
        self.post()
        self.entry.discard_for(0)
        self.assertEqual(self.entry.dropped_fields(), set())
        self.assertEqual(self.post(), (set(), set()))

    def test_switched_off_again(self):
        self.entry.osc_switched('P', True)
        self.entry.osc_switched('P', False)
        self.assertEqual(self.post(), (set(), set()))

    def test_not_wanted(self):
        self.monitor.set_discard_osc(False)
        self.entry.osc_switched('P', True)
        self.assertEqual(self.post(), (set(), set()))
        self.monitor.set_discard_osc(True)
        self.monitor.set_discard_secs(0)
        self.entry.osc_switched('P', True)
        self.assertEqual(self.post(), (set(), set()))


class TestUncalibrated(unittest.TestCase):
    BOTH = {'pressure_psi', 'temp_c'}

    def setUp(self):
        monitor     = Monitor(period=PERIOD)
        self.sensor = FixedSensor('S-1', *monitor.polys)
        self.entry  = SensorEntry(monitor, 'S-1', self.sensor,
                                  kind=model.KIND_XTI)

    def post(self, **values):
        '''
        Posts a reading with values changed; returns the converted values
        it needs a calibration for.
        '''
        m = self.sensor.read_measurement()
        vars(m).update(values)
        self.entry.post(m)
        return self.entry.uncalibrated

    def test_calibrated(self):
        self.sensor.report_id = 3686
        self.assertEqual(self.post(), set())
        # A crystal isn't working.
        self.assertEqual(self.post(pressure_freq=-math.inf,
                                   pressure_psi=None), set())

    def test_uncalibrated(self):
        self.sensor.report_id = None
        self.assertEqual(self.post(pressure_psi=None, temp_c=None), self.BOTH)
        # Whether or not the crystals are working.
        self.assertEqual(self.post(pressure_psi=None, temp_c=None,
                                   temp_freq=-math.inf), self.BOTH)

    def test_no_report_id(self):
        # A sensor that gives the values has a calibration, ID or not.
        self.sensor.report_id = None
        self.assertEqual(self.post(), set())

    def test_connecting(self):
        # Known from the start, before any reading.
        self.sensor.report_id = None
        self.entry.discard_for(10)
        self.assertEqual(self.entry.uncalibrated, self.BOTH)
        # Even a reading that is dropped shows if it has one after all.
        self.assertEqual(self.post(), set())
        self.assertEqual(self.entry.drain(), [])

        self.sensor.report_id = 3686
        self.entry.discard_for(10)
        self.assertEqual(self.entry.uncalibrated, set())

    def test_fake_sensor(self):
        # It has no report ID to give, and may be out of range.
        self.entry.sensor = object()
        self.assertEqual(self.post(pressure_psi=None, temp_c=None), set())


class TestTimeOrder(unittest.TestCase):
    '''
    A sensor's readings must never go back in time, even across a
    reconnect after the clock was set back: the plots' sorted series and
    simple_tsdb both refuse times that go backwards.
    '''
    def setUp(self):
        self.rec     = ListRecorder()
        self.monitor = Monitor(period=PERIOD, recorders=[self.rec])
        self.sensor  = FixedSensor('S-1', *self.monitor.polys)
        self.entry   = SensorEntry(self.monitor, 'S-1', self.sensor,
                                   kind=model.KIND_XHTISS)
        self.t0      = self.monitor.t0_ns

    def post(self, dt_ns):
        self.entry.post(self.sensor.read_measurement(), self.t0 + dt_ns)

    def test_readings_never_go_back(self):
        self.post(5000)
        self.post(6000)
        # Reconnected after the clock was set back.
        self.post(4000)
        self.post(4000)
        self.post(7000)
        stamps = [p['time_ns'] for _, p in self.rec.records]
        self.assertEqual(stamps, [self.t0 + 5000, self.t0 + 6000,
                                  self.t0 + 6001, self.t0 + 6002,
                                  self.t0 + 7000])
        ts = [s.t for s in self.entry.drain()]
        self.assertEqual(ts, [self.monitor.ns_to_t(n) for n in stamps])

    def test_gaps_never_go_back(self):
        self.post(5000)
        with mock.patch('time.time_ns', return_value=self.t0 + 1000):
            self.entry.post_gap()
        self.post(5500)
        ts = [s.t for s in self.entry.drain()]
        self.assertEqual(ts, [self.monitor.ns_to_t(self.t0 + n)
                              for n in (5000, 5001, 5500)])


class TestFakeHistory(unittest.TestCase):
    def make_monitor(self, **kwargs):
        m = Monitor(period=PERIOD, seed=1, **kwargs)
        self.addCleanup(m.shutdown)
        return m

    def test_none_by_default(self):
        self.assertEqual(self.make_monitor().add_sensor().history, [])

    def test_history_limit(self):
        # Fake history is thinned to the limit too.
        for secs in (0, 1000):
            with self.subTest(secs=secs):
                m = self.make_monitor(history_secs=secs, history_limit=256)
                e = m.add_sensor()
                self.assertEqual(e.history.limit, 256)
                self.assertLessEqual(len(e.history), 256)
        self.assertIsNone(self.make_monitor().add_sensor().history.limit)

    def test_is_a_history(self):
        e = self.make_monitor(history_secs=10).add_sensor()
        self.assertIsInstance(e.history, History)
        e.history.extend(samples(1, t0=1e6))
        self.assertEqual(len(e.history), 10 * model.HISTORY_RATE_HZ + 1)

    def test_history(self):
        m   = self.make_monitor(history_secs=100)
        e   = m.add_sensor()
        now = m.now_t()
        h   = e.history
        self.assertEqual(len(h), 100 * model.HISTORY_RATE_HZ)
        ts = [s.t for s in h]
        for t0, t1 in zip(ts, ts[1:]):
            self.assertAlmostEqual(t1 - t0, 1 / model.HISTORY_RATE_HZ)
        self.assertLess(ts[-1], now)
        self.assertGreater(ts[-1], now - 1)

        # Ambient conditions, wandering a little, with the sensor's errors
        # and noise.
        for s in h:
            self.assertLess(abs(s.pressure_psi - AMBIENT_PSI), 1)
            self.assertLess(abs(s.temp_c - AMBIENT_C), 2)
            self.assertFalse(math.isnan(s.pressure_freq))
            self.assertFalse(math.isnan(s.temp_freq))
        ps = [s.pressure_psi for s in h]
        self.assertGreater(max(ps) - min(ps), 0.05)

    def test_sensors_differ(self):
        m      = self.make_monitor(history_secs=10)
        e1, e2 = m.add_sensor(), m.add_sensor()
        self.assertNotEqual([s.pressure_psi for s in e1.history],
                            [s.pressure_psi for s in e2.history])

    def test_seeded_history_is_repeatable(self):
        # The same apart from the ambient wander, which moves a little as
        # each history ends when its sensor was added.
        h1, h2 = [self.make_monitor(history_secs=10).add_sensor().history
                  for _ in range(2)]
        for s1, s2 in zip(h1, h2):
            self.assertAlmostEqual(s1.pressure_psi, s2.pressure_psi, 4)


class TestMonitor(unittest.TestCase):
    def setUp(self):
        self.monitor = Monitor(period=PERIOD, seed=1)
        self.addCleanup(self.monitor.shutdown)

    def samples(self, entry):
        entry.drain()
        return [s for s in entry.history if not s.is_gap()]

    def assert_discarded(self, e, t0):
        '''
        Checks that e's readings are dropped for about 0.3 seconds after
        t0, and come after that.
        '''
        time.sleep(0.15)
        self.assertEqual(e.drain(), [])
        wait_for(e.drain)
        self.assertGreater(e.history[-1].t, t0 + 0.25)

    def test_discard_after_connecting(self):
        # Each time a sensor connects, its readings are dropped for
        # discard_secs.  (The first sensor is the controller's, which can't
        # be disconnected.)
        m = self.monitor
        m.add_sensor()
        m.set_discard_secs(0.3)
        t0 = m.now_t()
        e  = m.add_sensor()
        self.assert_discarded(e, t0)

        m.disconnect(e)
        e.drain()
        t0 = m.now_t()
        m.connect(e)
        self.assert_discarded(e, t0)

    def test_names_never_reused(self):
        m  = self.monitor
        es = [m.add_sensor() for _ in range(3)]
        self.assertEqual([e.name for e in es], ['FAKE-1', 'FAKE-2', 'FAKE-3'])
        m.remove(es[2])
        self.assertEqual(m.add_sensor().name, 'FAKE-4')
        self.assertEqual([e.name for e in m.entries],
                         ['FAKE-1', 'FAKE-2', 'FAKE-4'])

    def test_sensors_sample_periodically(self):
        e = self.monitor.add_sensor()
        self.assertTrue(e.connected)
        wait_for(lambda: len(self.samples(e)) >= 20)
        ts = [s.t for s in self.samples(e)]
        for t0, t1 in zip(ts, ts[1:]):
            self.assertLess(t0, t1)
        # On average one sample per period; allow for a loaded machine.
        dt = (ts[19] - ts[0]) / 19
        self.assertGreater(dt, PERIOD * 0.8)
        self.assertLess(dt, PERIOD * 3)

    def test_sensors_have_different_phases(self):
        es     = [self.monitor.add_sensor() for _ in range(3)]
        phases = {e.thread.phase for e in es}
        self.assertEqual(len(phases), 3)
        for p in phases:
            self.assertGreaterEqual(p, 0)
            self.assertLessEqual(p, PERIOD)

    def test_seeded_sensors_are_repeatable(self):
        def errors(seed):
            m = Monitor(period=PERIOD, seed=seed)
            self.addCleanup(m.shutdown)
            s = m.add_sensor().sensor
            return (s.p_error_offset_psi, s.p_error_slope,
                    s.t_error_offset_c)
        self.assertEqual(errors(5), errors(5))
        self.assertNotEqual(errors(5), errors(6))
        offset, slope, t_offset = errors(5)
        self.assertLessEqual(abs(offset), model.P_OFFSET_PSI)
        self.assertLessEqual(abs(slope), model.P_SLOPE)
        self.assertLessEqual(abs(t_offset), model.T_OFFSET_C)

    def test_first_sensor_is_controllers(self):
        m  = self.monitor
        e1 = m.add_sensor()
        e2 = m.add_sensor()
        self.assertIs(m.controller_entry, e1)
        self.assertIs(m.controller.sensor, e1.sensor)
        self.assertIs(m.controller.vessel, m.vessel)
        self.assertIs(e2.sensor.vessel, m.vessel)

    def test_controller_sensor_is_protected(self):
        m = self.monitor
        e = m.add_sensor()
        self.assertIsNone(m.minus_action(e))
        with self.assertRaises(ValueError):
            m.disconnect(e)
        with self.assertRaises(ValueError):
            m.remove(e)
        self.assertTrue(e.connected)
        self.assertEqual(m.entries, [e])

    def test_disconnect_and_reconnect(self):
        m = self.monitor
        m.add_sensor()
        e = m.add_sensor()
        self.assertEqual(m.minus_action(e), 'disconnect')
        self.assertEqual(m.plus_action(e), 'add')
        wait_for(lambda: len(self.samples(e)) >= 3)

        thread = e.thread
        m.disconnect(e)
        self.assertFalse(e.connected)
        self.assertFalse(thread.is_alive())
        self.assertEqual(m.minus_action(e), 'remove')
        self.assertEqual(m.plus_action(e), 'reconnect')

        # The gap is the last sample: nothing arrives while disconnected.
        e.drain()
        self.assertTrue(e.latest().is_gap())
        n = len(e.history)
        time.sleep(PERIOD * 5)
        self.assertEqual(e.drain(), [])

        # Disconnecting again does nothing.
        m.disconnect(e)
        self.assertEqual(e.drain(), [])

        m.connect(e)
        self.assertTrue(e.connected)
        wait_for(lambda: len(self.samples(e)) >= n + 3)
        gaps = [i for i, s in enumerate(e.history) if s.is_gap()]
        self.assertEqual(gaps, [n - 1])
        self.assertLess(e.history[n - 2].t, e.history[n - 1].t)
        self.assertLess(e.history[n - 1].t, e.history[n].t)

    def test_remove(self):
        m  = self.monitor
        e1 = m.add_sensor()
        e2 = m.add_sensor()
        thread = e2.thread
        m.remove(e2)
        self.assertFalse(thread.is_alive())
        self.assertEqual(m.entries, [e1])

    def test_actions_with_nothing_selected(self):
        self.assertIsNone(self.monitor.minus_action(None))
        self.assertEqual(self.monitor.plus_action(None), 'add')

    def test_controller_controls_vessel(self):
        m = self.monitor
        m.add_sensor()
        m.add_sensor()
        m.controller.set_setpoint(1000)
        wait_for(lambda: abs(m.vessel.get_pressure() - 1000) < 5)

    def test_set_controller_entry(self):
        m  = self.monitor
        e1 = m.add_sensor()
        e2 = m.add_sensor()
        m.set_controller_entry(e2)
        self.assertIs(m.controller_entry, e2)
        self.assertIs(m.controller.sensor, e2.sensor)
        self.assertIsNone(m.minus_action(e2))
        self.assertEqual(m.minus_action(e1), 'disconnect')

        # The old controller sensor can now go, and control continues.
        m.disconnect(e1)
        m.controller.set_setpoint(2000)
        wait_for(lambda: abs(m.vessel.get_pressure() - 2000) < 5)

        with self.assertRaises(ValueError):
            m.set_controller_entry(e1)
        self.assertIs(m.controller_entry, e2)

    def test_controller_polled_from_its_sensors_thread(self):
        # Every poll comes from the controller's sensor's own thread, so
        # that sensor is never read from two threads at once.
        m       = self.monitor
        e1      = m.add_sensor()
        e2      = m.add_sensor()
        callers = []
        poll    = m.controller.poll

        def recording_poll():
            callers.append(threading.current_thread())
            return poll()

        m.controller.poll = recording_poll
        wait_for(lambda: len(callers) >= 3)
        m.set_controller_entry(e2)
        n = len(callers)
        wait_for(lambda: len(callers) >= n + 3)
        m.shutdown()
        # set_controller_entry() switches under the lock that each poll
        # holds, so every poll after it comes from the new sensor's thread.
        self.assertEqual({t.name for t in callers[:n]}, {'Sensor FAKE-1'})
        self.assertEqual({t.name for t in callers[n:]}, {'Sensor FAKE-2'})
        self.assertIsNot(e1.sensor, e2.sensor)

    def test_shutdown(self):
        m       = self.monitor
        es      = [m.add_sensor() for _ in range(3)]
        threads = [e.thread for e in es]
        m.shutdown()
        for t in threads:
            self.assertFalse(t.is_alive())
        for e in es:
            self.assertFalse(e.connected)
        m.shutdown()


class TestMemoryLimit(unittest.TestCase):
    def make_monitor(self, **kwargs):
        m = Monitor(period=PERIOD, seed=1, history_secs=1000, **kwargs)
        self.addCleanup(m.shutdown)
        return m

    def limits(self, m):
        return [e.history.limit for e in m.entries]

    def test_none_by_default(self):
        m = self.make_monitor()
        m.add_sensor()
        self.assertIsNone(m.points_per_sensor())
        self.assertEqual(self.limits(m), [None])

    def test_shared_among_sensors(self):
        # 1000 s of fake history at 4 Hz is 4000 readings each.  Adding
        # sensors shrinks every share, thinning the histories; removing one
        # grows them again.
        m = self.make_monitor(memory_limit=3000 * model.BYTES_PER_POINT)
        a = m.add_sensor()
        self.assertEqual(self.limits(m), [3000])
        self.assertLessEqual(len(a.history), 3000)
        m.add_sensor()
        c = m.add_sensor()
        self.assertEqual(self.limits(m), [1000] * 3)
        for e in m.entries:
            self.assertLessEqual(len(e.history), 1000)
        m.remove(c)
        self.assertEqual(self.limits(m), [1500] * 2)

    def test_disconnected_sensors_keep_their_share(self):
        m = self.make_monitor(memory_limit=3000 * model.BYTES_PER_POINT)
        m.add_sensor()
        b = m.add_sensor()
        m.disconnect(b)
        self.assertEqual(self.limits(m), [1500] * 2)

    def test_real_sensors_share_it_too(self):
        m = self.make_monitor(memory_limit=3000 * model.BYTES_PER_POINT)
        m.add_sensor()
        sensor = mock.Mock(serial_num='XTI-1')
        entry, is_new = m._entry_for(sensor, model.KIND_XTI)
        self.assertTrue(is_new)
        self.assertEqual(self.limits(m), [1500] * 2)
        self.assertEqual(entry.history.limit, 1500)

    def test_set_memory_limit(self):
        m = self.make_monitor()
        a = m.add_sensor()
        m.set_memory_limit(500 * model.BYTES_PER_POINT)
        self.assertEqual(self.limits(m), [500])
        self.assertLessEqual(len(a.history), 500)
        m.set_memory_limit(None)
        self.assertEqual(self.limits(m), [None])

    def test_minimum_share(self):
        m = self.make_monitor(memory_limit=1)
        m.add_sensor()
        self.assertEqual(m.points_per_sensor(), tiers.MIN_CAPACITY)

    def test_share(self):
        m = self.make_monitor()
        m.add_sensor()
        m.add_sensor()
        self.assertIsNone(m.share(None))
        self.assertEqual(m.share(4000 * model.BYTES_PER_POINT), 2000)
        self.assertEqual(m.share(4000 * model.BYTES_PER_POINT, 4), 1000)
        self.assertEqual(m.share(1), tiers.MIN_CAPACITY)

    def test_reading_rate(self):
        # Fake history comes at HISTORY_RATE_HZ; with none, that's assumed.
        m = Monitor(period=PERIOD, seed=1)
        self.addCleanup(m.shutdown)
        self.assertEqual(m.reading_rate(), model.HISTORY_RATE_HZ)
        m = self.make_monitor()
        m.add_sensor()
        self.assertAlmostEqual(m.reading_rate(), model.HISTORY_RATE_HZ,
                               places=2)

    def test_history_limit_overrides(self):
        m = self.make_monitor(memory_limit=3000 * model.BYTES_PER_POINT,
                              history_limit=256)
        m.add_sensor()
        m.add_sensor()
        self.assertEqual(self.limits(m), [256] * 2)


class TestSample(unittest.TestCase):
    def test_gap(self):
        s = Sample.gap(12.5)
        self.assertEqual(s.t, 12.5)
        self.assertTrue(s.is_gap())

    def test_partial_nan_is_not_gap(self):
        s = Sample(1, math.nan, 22, math.nan, 262000)
        self.assertFalse(s.is_gap())

    def test_equality(self):
        self.assertEqual(Sample(1, 2, 3, 4, 5), Sample(1, 2, 3, 4, 5))
        self.assertNotEqual(Sample(1, 2, 3, 4, 5), Sample(1, 2, 3, 4, 6))
        # Gaps are equal, NaN and all.
        self.assertEqual(Sample.gap(7), Sample.gap(7))
        self.assertNotEqual(Sample.gap(7), Sample.gap(8))
