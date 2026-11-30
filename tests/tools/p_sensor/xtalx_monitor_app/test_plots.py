# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import time
import unittest
from unittest import mock

import numpy as np

from xtalx.tools.p_sensor.xtalx_monitor_app.plots import y_range


def vertices(X, Y):
    return np.column_stack((np.asarray(X, dtype=np.float64),
                            np.asarray(Y, dtype=np.float64)))


class TestYRange(unittest.TestCase):
    def setUp(self):
        # y = 10 * x for x = 0..9.
        self.v = vertices(range(10), [10 * x for x in range(10)])

    def test_span_inside(self):
        self.assertEqual(y_range(self.v, 2.5, 6.5), (30, 60))

    def test_ends_are_inclusive(self):
        self.assertEqual(y_range(self.v, 3, 6), (30, 60))

    def test_span_past_the_data(self):
        self.assertEqual(y_range(self.v, -100, 100), (0, 90))
        self.assertEqual(y_range(self.v, 8, 100), (80, 90))

    def test_no_points_in_span(self):
        self.assertIsNone(y_range(self.v, 3.2, 3.8))
        self.assertIsNone(y_range(self.v, 20, 30))
        self.assertIsNone(y_range(self.v, -30, -20))
        self.assertIsNone(y_range(vertices([], []), 0, 1))

    def test_nan_and_none_ignored(self):
        v = vertices(range(6), [5, math.nan, 100, None, -100, 7])
        self.assertEqual(y_range(v, 0, 1), (5, 5))
        self.assertEqual(y_range(v, 0, 5), (-100, 100))
        self.assertIsNone(y_range(v, 1, 1))
        self.assertIsNone(y_range(v, 3, 3))

    def test_not_min_max_of_whole_series(self):
        # Outliers outside the span don't count.
        v = vertices(range(5), [1e9, 2, 3, 4, -1e9])
        self.assertEqual(y_range(v, 1, 3), (2, 4))

    def test_uses_binary_search(self):
        # With a million points, only the span is looked at: the time is
        # independent of the history length.
        n = 1000000
        v = vertices(np.arange(n), np.arange(n) % 1000)
        with mock.patch('numpy.searchsorted',
                        wraps=np.searchsorted) as ss:
            self.assertEqual(y_range(v, n - 100, n - 51), (900, 949))
        self.assertEqual(ss.call_count, 2)

        t0 = time.perf_counter()
        for _ in range(100):
            y_range(v, n - 300, n)
        dt = (time.perf_counter() - t0) / 100
        self.assertLess(dt, 0.001)
