# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import calendar
import math
import os
import time
import unittest
from unittest import mock

from glotlib2.sorted_x_series import SortedXSeries

from xtalx.tools.p_sensor.xtalx_monitor_app.history import History, Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import (
    FOLLOW_PAD, FOLLOW_SECS, MODE_FREQS, MODE_VALUES, MouseReadout,
    PlotPanel, _fit_limits, value_text, wall_time_text)
from xtalx.tools.p_sensor.xtalx_monitor_app.tare import TARE_SECS

from .qt_app import get_app


class Entry:
    '''
    A sensor with ten samples, one a second, at pressure psi.
    '''
    def __init__(self, name, psi):
        self.name      = name
        self.color     = None
        self.visible   = True
        self.connected = True
        self.dropped   = set()
        self.awaiting  = False
        self.uncalibrated = set()
        self.history   = History()
        self.history.extend([Sample(t, psi + t / 100, 22 + t / 1000, 50000,
                                    262000) for t in range(10)])

    def latest(self):
        return self.history[-1]

    def dropped_fields(self):
        return self.dropped


class InUTC(unittest.TestCase):
    '''
    Runs its tests with the local time zone set to UTC.
    '''
    def setUp(self):
        old = os.environ.get('TZ')
        os.environ['TZ'] = 'UTC'
        time.tzset()
        self.addCleanup(self.restore_tz, old)

    @staticmethod
    def restore_tz(old):
        if old is None:
            del os.environ['TZ']
        else:
            os.environ['TZ'] = old
        time.tzset()


# 2026-12-03 23:59:00 UTC.
T0_NS = calendar.timegm((2026, 12, 3, 23, 59, 0)) * 10**9


class TestWallTimeText(InUTC):
    def test_times(self):
        for t, text in ((0, '2026-12-03 23:59:00.0'),
                        (5.26, '2026-12-03 23:59:05.3'),
                        (59.94, '2026-12-03 23:59:59.9'),
                        (59.96, '2026-12-04 00:00:00.0'),
                        (-0.04, '2026-12-03 23:59:00.0'),
                        (-0.06, '2026-12-03 23:58:59.9'),
                        (65000, '2026-12-04 18:02:20.0')):
            with self.subTest(t=t):
                self.assertEqual(wall_time_text(T0_NS, t), text)

    def test_start_not_on_a_second(self):
        self.assertEqual(wall_time_text(T0_NS + 123456789, 0),
                         '2026-12-03 23:59:00.1')


class TestValueText(unittest.TestCase):
    def test_texts(self):
        for v, y0, text in ((50000, None, '50000.0000 Hz'),
                            (50001, 50000, '+1.0000 Hz'),
                            (math.nan, None, 'Out of range'),
                            (math.nan, 50000, 'Out of range'),
                            (math.inf, None, 'Overflow'),
                            (math.inf, 50000, 'Overflow'),
                            (-math.inf, None, 'Underflow'),
                            (-math.inf, 50000, 'Underflow')):
            with self.subTest(v=v, y0=y0):
                self.assertEqual(value_text('%.4f Hz', v, y0), text)


class TestYLabels(unittest.TestCase):
    def test_labels(self):
        labels = PlotPanel.y_labels()
        for l in ('Pressure (PSI)', 'Temperature (°C)',
                  'Tared pressure (PSI)', 'Tared temperature (Hz)'):
            self.assertIn(l, labels)


class Panel(unittest.TestCase):
    '''
    Gives each test a PlotPanel, made with kwargs.
    '''
    kwargs = {}

    def setUp(self):
        get_app()
        self.pp = PlotPanel(**self.kwargs)
        self.addCleanup(self.pp.widget.deleteLater)
        self.addCleanup(self.pp.shutdown)


class TestFollowLimits(Panel):
    def assertSpan(self, t, l, r):
        span = self.pp._follow_x_limits(t)  # pylint: disable=W0212
        self.assertAlmostEqual(span[0], l)
        self.assertAlmostEqual(span[1], r)

    def test_snap_ratio(self):
        # The same gap as glotlib2's snap, which shows 1.05 times the data.
        self.assertAlmostEqual(FOLLOW_PAD, (1.05 - 1) / 2)

    def test_until_full(self):
        self.assertEqual(self.pp.follow_secs, FOLLOW_SECS)
        for t in (-50, 0, 120, FOLLOW_SECS):
            with self.subTest(t=t):
                self.assertSpan(t, 0, 307.5)

    def test_moving(self):
        # The last follow_secs of data, then the gap.
        self.assertSpan(400, 100, 407.5)
        self.assertSpan(65000, 64700, 65007.5)

    def test_other_spans(self):
        self.pp.set_follow_secs(3600)
        self.assertSpan(100, 0, 3690)
        self.assertSpan(90000, 86400, 90090)
        self.pp.set_follow_secs(10)
        self.assertSpan(1000, 990, 1000.25)

    def test_choosing_a_span_follows(self):
        self.pp.following = False
        self.pp.set_follow_secs(600)
        self.assertTrue(self.pp.following)


class TestPlotPanel(unittest.TestCase):
    def setUp(self):
        get_app()
        self.pp = PlotPanel()
        self.a  = Entry('A', 10)
        self.b  = Entry('B', 20)
        self.pp.add_entry(self.a)
        self.pp.add_entry(self.b)
        self.top, self.bottom = self.pp.visible_plots()

    def tearDown(self):
        self.pp.shutdown()
        self.pp.widget.deleteLater()

    def assertView(self, actual, expected):
        for a, e in zip(actual, expected):
            self.assertAlmostEqual(a, e, places=9)

    def test_hiding_refits_at_once(self):
        # While following, hiding a sensor fits the plots to the others in
        # the same frame, not at the next tick: the series would otherwise
        # be drawn for a frame in bounds that no longer fit them.
        with mock.patch.object(self.top, 'set_y_lim') as set_y_lim:
            self.pp.set_visible(self.b, False)
            self.assertTrue(set_y_lim.called)
            self.assertView(set_y_lim.call_args.args, _fit_limits(10, 10.09))
            self.pp.set_visible(self.b, True)
            self.assertView(set_y_lim.call_args.args, _fit_limits(10, 20.09))

    def test_following_fits_only_shown_plots(self):
        # Fitting the hidden plots would be wasted work: they're fitted
        # when a mode switch shows them.
        top, bottom = self.pp.plots[MODE_FREQS]
        hidden      = {s for series in self.pp.series.values()
                       for p, s in series.items() if p in (top, bottom)}
        ranged      = []
        y_range     = SortedXSeries.y_range

        def spy(s, x0, x1):
            ranged.append(s)
            return y_range(s, x0, x1)

        with mock.patch.object(SortedXSeries, 'y_range', spy), \
                mock.patch.object(top, 'set_y_lim') as set_top, \
                mock.patch.object(bottom, 'set_y_lim') as set_bottom:
            self.pp.tick(9)
            self.pp.set_visible(self.b, False)
        self.assertTrue(ranged)
        self.assertFalse(hidden.intersection(ranged))
        set_top.assert_not_called()
        set_bottom.assert_not_called()

    def assertSwitchShowsFitted(self, following):
        '''
        Switches to the frequency plots, which have been hidden while
        following, still following or not, and checks that they show their
        data fitted from the first frame: 50000 and 262000 Hz.
        '''
        top, bottom = self.pp.plots[MODE_FREQS]
        with mock.patch.object(top, 'set_y_lim') as set_top, \
                mock.patch.object(bottom, 'set_y_lim') as set_bottom:
            self.pp.tick(9)
            self.pp.following = following
            self.pp.set_mode(MODE_FREQS)
        for p, set_y_lim, f in ((top, set_top, 50000),
                                (bottom, set_bottom, 262000)):
            self.assertTrue(set_y_lim.called)
            self.assertView(set_y_lim.call_args.args, _fit_limits(f, f))
            self.assertView(self.pp.views[p], _fit_limits(f, f))

    def test_switching_while_following_shows_fitted_plots(self):
        self.assertSwitchShowsFitted(True)

    def test_switching_after_following_shows_fitted_plots(self):
        # Following stopped (say, the user panned) while the frequency
        # plots were hidden.
        self.assertSwitchShowsFitted(False)

    def test_switching_keeps_bounds_left_unfollowed(self):
        # Not following, a mode's plots return to the bounds they had when
        # they were last shown, which the user may have zoomed to.
        self.pp.set_mode(MODE_FREQS)
        self.pp.tick(9)
        self.pp.following = False
        self.pp.set_mode(MODE_VALUES)
        top, bottom = self.pp.plots[MODE_FREQS]
        with mock.patch.object(top, 'set_y_lim') as set_top, \
                mock.patch.object(bottom, 'set_y_lim') as set_bottom:
            self.pp.set_mode(MODE_FREQS)
        set_top.assert_not_called()
        set_bottom.assert_not_called()

    def test_reloads_after_a_spill(self):
        # Appending while the history only grows; reloading once its older
        # readings have been thinned.
        h = self.a.history
        h.set_limit(64)
        series = self.pp.series[self.a][self.top]
        self.pp.append(self.a, [])
        self.assertEqual(series.npoints(), len(h))
        new = [Sample(t, 10, 22, 50000, 262000) for t in range(10, 12)]
        h.extend(new)
        with mock.patch.object(series, 'set_x_y_data',
                               wraps=series.set_x_y_data) as set_data:
            self.pp.append(self.a, new)
            set_data.assert_not_called()
        self.assertEqual(series.npoints(), len(h))

        new = [Sample(t, 10, 22, 50000, 262000) for t in range(12, 200)]
        gen = h.generation
        h.extend(new)
        self.assertGreater(h.generation, gen)
        self.pp.append(self.a, new)
        self.assertEqual(series.npoints(), len(h))
        self.assertEqual(list(series.vertices[:, 0]), list(h.column('t')))

    def test_overflow_is_a_gap(self):
        # An overflowed frequency is a gap in the plot, which still fits the
        # finite ones; only the readout tells it from an underflowed one.
        self.pp.set_mode(MODE_FREQS)
        top = self.pp.visible_plots()[0]
        for t, f, text in ((10, math.inf, 'Overflow'),
                           (11, -math.inf, 'Underflow')):
            s = Sample(t, math.nan, 22, f, 262000)
            self.a.history.extend([s])
            self.pp.append(self.a, [s])
            series = self.pp.series[self.a][top]
            self.assertEqual(series.vertices[-1][0], t)
            self.assertTrue(math.isnan(series.vertices[-1][1]))
            self.pp._fit_y([top], 0, 20)
            self.assertEqual(self.pp.views[top], _fit_limits(50000, 50000))
            with mock.patch.object(self.a, 'latest', return_value=s):
                self.pp.update_readout(self.a)
            self.assertEqual([l.text for l in self.pp.readout_labels],
                             [text, '262000.0000 Hz'])

    def test_filtering(self):
        self.a.dropped = {'pressure_psi', 'pressure_freq'}
        self.pp.update_readout(self.a)
        self.assertEqual([l.text for l in self.pp.readout_labels],
                         ['Filtering', '22.0090 °C'])

    def test_no_calibration(self):
        self.a.uncalibrated = {'pressure_psi', 'temp_c'}
        for dropped in (set(), {'pressure_psi', 'pressure_freq'}):
            self.a.dropped = dropped
            self.pp.update_readout(self.a)
            self.assertEqual([l.text for l in self.pp.readout_labels],
                             ['No calibration'] * 2)
        self.pp.set_mode(MODE_FREQS)
        self.pp.update_readout(self.a)
        self.assertEqual([l.text for l in self.pp.readout_labels],
                         ['Filtering', '262000.0000 Hz'])

    def test_awaiting_a_reading(self):
        # The last one, from before the sensor reconnected, isn't shown.
        self.a.awaiting = True
        self.pp.update_readout(self.a)
        self.assertEqual([l.text for l in self.pp.readout_labels], ['', ''])
        self.a.dropped = {'pressure_psi', 'temp_c'}
        self.pp.update_readout(self.a)
        self.assertEqual([l.text for l in self.pp.readout_labels],
                         ['Filtering', 'Filtering'])

    def test_unchanged_readout_does_not_redraw(self):
        # The readout is refreshed at every update, 20 times a second; with
        # no new data, that mustn't redraw every series.
        self.pp.update_readout(self.a)
        with mock.patch.object(self.pp.ctx, 'mark_dirty') as mark_dirty:
            self.pp.update_readout(self.a)
            mark_dirty.assert_not_called()

    def test_status_line(self):
        with mock.patch.object(time, 'time_ns', return_value=T0_NS):
            pp = PlotPanel()
        self.addCleanup(pp.widget.deleteLater)
        self.addCleanup(pp.shutdown)
        self.assertEqual(pp.t0_ns, T0_NS)
        given = PlotPanel(t0_ns=5)
        self.addCleanup(given.widget.deleteLater)
        self.addCleanup(given.shutdown)
        self.assertEqual(given.t0_ns, 5)

        old = os.environ.get('TZ')
        os.environ['TZ'] = 'UTC'
        time.tzset()
        self.addCleanup(InUTC.restore_tz, old)
        texts = []
        pp.mouse_data.connect(texts.append)
        top = pp.visible_plots()[0]
        with mock.patch.object(top, 'rmatrixi', 1, create=True), \
                mock.patch.object(top, 'context_to_data',
                                  return_value=(65000.04, 13.5)):
            pp.handle_mouse_moved(top, 10, 10)
        self.assertEqual(texts, [MouseReadout('2026-12-04 18:02:20.0',
                                              65000.04, 'Pressure (PSI)',
                                              13.5)])
        pp.handle_mouse_moved(None, 10, 10)
        self.assertIsNone(texts[-1])

    def test_moves_outside_plots_do_not_redraw(self):
        # Outside every plot the crosshair is already hidden, so moving the
        # mouse there mustn't redraw every series.
        self.pp.handle_mouse_moved(None, 5, 5)
        with mock.patch.object(self.pp.ctx, 'mark_dirty') as mark_dirty:
            self.pp.handle_mouse_moved(None, 6, 5)
            mark_dirty.assert_not_called()

    def test_msaa(self):
        self.assertEqual(self.pp.ctx.msaa, 4)
        pp = PlotPanel(msaa=0)
        self.addCleanup(pp.widget.deleteLater)
        self.addCleanup(pp.shutdown)
        self.assertIsNone(pp.ctx.msaa)

    def tare(self, p):
        '''
        Tares or untares plot p and runs its animation to the end.
        '''
        self.pp.toggle_tare(p)
        self.pp._animate(p, time.monotonic() + TARE_SECS * 2)
        for q in self.pp.all_plots:
            self.pp.handle_plot_view_moved(q)

    def shifts(self, p):
        return [self.pp.shifts.get(self.pp.series[e][p])
                for e in (self.a, self.b)]

    def test_tares_only_one_plot(self):
        self.tare(self.top)
        self.assertTrue(self.pp.tares[self.top].tared)
        self.assertEqual([p for p in self.pp.all_plots
                          if self.pp.tares[p].tared], [self.top])
        self.assertEqual(self.pp._y_label(self.top), 'Tared pressure (PSI)')
        self.assertEqual(self.pp._y_label(self.bottom), 'Temperature (°C)')

        # The left edge is at 0, where A reads 10 and B 20.
        self.assertEqual(self.shifts(self.top), [-10, -20])
        self.assertEqual(self.shifts(self.bottom), [None, None])

        self.tare(self.top)
        self.assertFalse(self.pp.tares[self.top].tared)
        self.assertEqual(self.shifts(self.top), [None, None])

    def test_zero_line_once_tared(self):
        line = self.pp.zero_lines[self.top]
        self.assertFalse(line.visible)
        self.pp.toggle_tare(self.top)
        self.assertFalse(line.visible)
        self.pp._animate(self.top, time.monotonic() + TARE_SECS * 2)
        self.assertTrue(line.visible)
        self.assertFalse(self.pp.zero_lines[self.bottom].visible)
        self.pp.toggle_tare(self.top)
        self.assertFalse(line.visible)

    def test_ticker_runs_while_animating(self):
        self.assertIsNone(self.pp.ctx.fps_ticker)
        self.pp.toggle_tare(self.top)
        self.pp.toggle_tare(self.bottom)
        self.assertIsNotNone(self.pp.ctx.fps_ticker)
        self.pp._animate(self.top, time.monotonic() + TARE_SECS * 2)
        self.assertIsNotNone(self.pp.ctx.fps_ticker)
        self.pp._animate(self.bottom, time.monotonic() + TARE_SECS * 2)
        self.assertIsNone(self.pp.ctx.fps_ticker)

    def test_fits_tared_data(self):
        # Both sensors rise 0.09 from where they are tared.
        self.tare(self.top)
        self.pp._fit_y([self.top])
        self.assertView(self.pp.views[self.top], _fit_limits(0, 0.09))

    def test_readout_tared_only_in_tared_plot(self):
        self.tare(self.top)
        self.pp.update_readout(self.a)
        self.assertEqual([l.text for l in self.pp.readout_labels],
                         ['+0.0900 PSI', '22.0090 °C'])

    def test_toggle_after_time_is_up_saves_end_view(self):
        # Not following, so each tare state returns to the bounds it was
        # left with.  T pressed once the animation's time is up, but before
        # its last frame has run, leaves the fully tared state: it should
        # save the tared bounds, not those of the last frame drawn,
        # halfway through.
        self.pp.following = False
        with mock.patch('time.monotonic', return_value=100):
            self.pp.toggle_tare(self.top)
        self.pp._animate(self.top, 100 + TARE_SECS / 2)
        tared = self.pp.anim_views[self.top][1]
        with mock.patch('time.monotonic', return_value=100 + TARE_SECS * 2):
            self.pp.toggle_tare(self.top)
        self.assertView(self.pp.saved_views[self.top][True], tared)


class TestReserve(unittest.TestCase):
    '''
    The series get room for exactly their history's limit plus its slack,
    once they would hold more than half of that.
    '''
    # With a limit of 2000, the series reserve room for 3024 points once
    # they hold more than 1512.
    LIMIT = 2000
    SIZE  = LIMIT + History.SLACK
    HALF  = SIZE // 2

    def setUp(self):
        get_app()
        self.pp = PlotPanel()
        self.addCleanup(self.pp.widget.deleteLater)
        self.addCleanup(self.pp.shutdown)
        self.a = Entry('A', 10)
        self.set_limit(self.LIMIT)
        self.pp.add_entry(self.a)

    def set_limit(self, limit):
        # Only the limit itself, without thinning, so that the history
        # holds as many points as each test needs.  The plots go by its
        # value and the history's length.
        self.a.history.limit = limit

    def series(self):
        return list(self.pp.series[self.a].values())

    def spy(self):
        '''
        Returns mocks of each series' reserve(), which still reserve.
        '''
        mocks = []
        for s in self.series():
            patch = mock.patch.object(s, 'reserve', wraps=s.reserve)
            mocks.append(patch.start())
            self.addCleanup(patch.stop)
        return mocks

    def grow(self, n, batch=100):
        '''
        Grows A's history to n points, appending them to the plots in
        batches.
        '''
        h = self.a.history
        while len(h) < n:
            t   = len(h)
            new = [Sample(t + i, 10, 22, 50000, 262000)
                   for i in range(min(batch, n - t))]
            h.extend(new)
            self.pp.append(self.a, new)

    def assertReserved(self, mocks, *sizes):
        for m in mocks:
            self.assertEqual(m.call_args_list,
                             [mock.call(size) for size in sizes])

    def test_not_below_half(self):
        mocks = self.spy()
        self.grow(self.HALF)
        self.assertReserved(mocks)

    def test_at_half(self):
        mocks = self.spy()
        self.grow(self.HALF)
        self.grow(self.HALF + 1)
        self.assertReserved(mocks, self.SIZE)

        # Past the power of two that doubling would have grown to (4096),
        # the series still fit, without moving.
        bufs = [s._vbuf for s in self.series()]  # pylint: disable=W0212
        self.grow(self.SIZE)
        for s, buf in zip(self.series(), bufs):
            self.assertIs(s._vbuf, buf)  # pylint: disable=W0212
            self.assertEqual(len(buf), self.SIZE)
            self.assertEqual(s.npoints(), self.SIZE)

    def test_once(self):
        mocks = self.spy()
        self.grow(self.SIZE - 24)
        self.assertReserved(mocks, self.SIZE)

        # Nor again when the series are reloaded.
        self.a.history.generation += 1
        self.pp.append(self.a, [])
        self.assertReserved(mocks, self.SIZE)

    def test_no_limit(self):
        self.set_limit(None)
        mocks = self.spy()
        self.grow(2 * self.SIZE)
        self.pp._load(self.a)  # pylint: disable=W0212
        self.assertReserved(mocks)

    def test_limit_falls(self):
        # Nothing shrinks, so a smaller limit reserves nothing.
        mocks = self.spy()
        self.grow(self.HALF + 1)
        self.set_limit(self.LIMIT // 2)
        self.grow(self.HALF + 200)
        self.a.history.generation += 1
        self.pp.append(self.a, [])
        self.assertReserved(mocks, self.SIZE)

    def test_limit_rises(self):
        mocks = self.spy()
        self.grow(self.HALF + 1)
        self.set_limit(2 * self.LIMIT)
        size = 2 * self.LIMIT + History.SLACK
        self.grow(size // 2)
        self.assertReserved(mocks, self.SIZE)
        self.grow(size // 2 + 1)
        self.assertReserved(mocks, self.SIZE, size)
        self.grow(size)
        self.assertReserved(mocks, self.SIZE, size)

    def test_before_loading(self):
        # A history already past half is reserved for before it's loaded:
        # loading it first would grow the series' level-of-detail pyramid,
        # and at the next paint their GL buffer, to 4096 points.
        b = Entry('B', 20)
        b.history.limit = self.LIMIT
        b.history.extend([Sample(t, 20, 22, 50000, 262000)
                          for t in range(10, self.SIZE - 24)])
        calls = []

        def spy(name):
            orig = getattr(SortedXSeries, name)

            def call(s, *args):
                calls.append(name)
                return orig(s, *args)
            return mock.patch.object(SortedXSeries, name, call)

        with spy('reserve'), spy('set_x_y_data'):
            self.pp.add_entry(b)
        for s in self.pp.series[b].values():
            self.assertIsInstance(s, SortedXSeries)
        self.assertEqual(calls, ['reserve'] * 4 + ['set_x_y_data'] * 4)
        self.assertEqual(self.pp.reserved[b], self.SIZE)

    def test_forgotten_on_removal(self):
        self.grow(self.HALF + 1)
        self.assertEqual(self.pp.reserved, {self.a: self.SIZE})
        self.pp.remove_entry(self.a)
        self.assertEqual(self.pp.reserved, {})
