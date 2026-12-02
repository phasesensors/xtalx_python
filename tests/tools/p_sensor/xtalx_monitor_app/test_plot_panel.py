# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import time
import unittest
from unittest import mock

from xtalx.tools.p_sensor.xtalx_monitor_app.model import Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import (
    PlotPanel, _fit_limits)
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
