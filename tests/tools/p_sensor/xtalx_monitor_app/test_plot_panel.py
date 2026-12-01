# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest
from unittest import mock

from xtalx.tools.p_sensor.xtalx_monitor_app.model import Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import (
    PlotPanel, _fit_limits)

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
        self.top = self.pp.visible_plots()[0]

    def tearDown(self):
        self.pp.widget.deleteLater()

    def assertView(self, actual, expected):
        for a, e in zip(actual, expected):
            self.assertAlmostEqual(a, e, places=9)

    @unittest.expectedFailure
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
