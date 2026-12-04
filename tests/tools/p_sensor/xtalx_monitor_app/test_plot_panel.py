# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import calendar
import os
import time
import unittest
from unittest import mock

from xtalx.tools.p_sensor.xtalx_monitor_app.model import Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import (
    FOLLOW_PAD, FOLLOW_SECS, MouseReadout, PlotPanel, _fit_limits,
    wall_time_text)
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
        self.history   = [Sample(t, psi + t / 100, 22 + t / 1000, 50000,
                                 262000) for t in range(10)]

    def latest(self):
        return self.history[-1]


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


class LongEntry(Entry):
    '''
    A sensor with a reading every second for 1000 s.
    '''
    def __init__(self, name):
        super().__init__(name, 10)
        self.history = [Sample(t, 10 + t / 1000, 22, 50000, 262000)
                        for t in range(1000)]


class TestDrawnHistory(Panel):
    kwargs = {'draw_secs': 100}

    def setUp(self):
        super().setUp()
        patcher = mock.patch.object(self.pp, 'now_t', return_value=1000)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.entry = LongEntry('S-1')

    def npoints(self):
        return {s.npoints() for s in self.pp.series[self.entry].values()}

    def test_new_sensor_draws_span(self):
        self.pp.add_entry(self.entry)
        self.assertEqual(self.npoints(), {100})
        self.assertEqual(self.pp.drawn_history(self.entry)[0].t, 900)

    def test_trim(self):
        self.pp.add_entry(self.entry)
        new = [Sample(t, 11, 22, 50000, 262000) for t in range(1000, 1300)]
        self.entry.history += new
        self.pp.append(self.entry, new)
        self.assertEqual(self.npoints(), {400})
        self.pp.now_t.return_value = 1300
        self.pp.trim_history()
        self.assertEqual(self.npoints(), {100})
        # Every reading is still kept.
        self.assertEqual(len(self.entry.history), 1300)

    def test_set_draw_secs(self):
        self.pp.add_entry(self.entry)
        self.pp.set_draw_secs(500)
        self.assertEqual(self.npoints(), {500})
        self.pp.set_draw_secs(None)
        self.assertEqual(self.npoints(), {1000})
        # Nothing to trim when drawing everything.
        with mock.patch.object(self.pp, '_load') as load:
            self.pp.trim_history()
            load.assert_not_called()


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
