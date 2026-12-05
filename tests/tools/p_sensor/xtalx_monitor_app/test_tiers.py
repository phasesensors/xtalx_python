# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

import numpy as np

from xtalx.tools.p_sensor.xtalx_monitor_app.model import History
from xtalx.tools.p_sensor.xtalx_monitor_app.tiers import thin


NAN = float('nan')


def columns(*points):
    '''
    Returns history columns from points, each a (t, value, ...) tuple.
    '''
    return np.array(points, dtype=np.float64).T.copy()


def rows(data):
    return [tuple(r) for r in data.T.tolist()]


class TestThin(unittest.TestCase):
    def assert_rows(self, data, expected):
        np.testing.assert_array_equal(data, columns(*expected))

    def test_empty(self):
        data = np.empty((3, 0))
        self.assertEqual(thin(data).shape, (3, 0))

    def test_groups_of_four_become_pairs(self):
        # The first group rises, so its minimum comes first; the second
        # falls, so its maximum does.  Times are each group's first and
        # last.
        data = columns((0, 1), (1, 3), (2, 2), (3, 4),
                       (4, 9), (5, 5), (6, 7), (7, 6))
        self.assert_rows(thin(data), [(0, 1), (3, 4), (4, 9), (7, 5)])

    def test_fields_order_their_extremes_separately(self):
        data = columns((0, 1, 8), (1, 2, 7), (2, 3, 6), (3, 4, 5))
        self.assert_rows(thin(data), [(0, 1, 8), (3, 4, 5)])

    def test_constant_values(self):
        data = columns((0, 5), (1, 5), (2, 5), (3, 5))
        self.assert_rows(thin(data), [(0, 5), (3, 5)])

    def test_short_last_group(self):
        # A last group of 3 becomes a pair; of 1 or 2, it is kept.
        head = [(0, 1), (1, 2), (2, 3), (3, 4)]
        pair = [(0, 1), (3, 4)]
        self.assert_rows(thin(columns(*head, (4, 7))), pair + [(4, 7)])
        self.assert_rows(thin(columns(*head, (4, 7), (5, 6))),
                         pair + [(4, 7), (5, 6)])
        self.assert_rows(thin(columns(*head, (4, 7), (5, 6), (6, 8))),
                         pair + [(4, 6), (6, 8)])

    def test_gaps_are_kept_and_restart_groups(self):
        data = columns((0, 1), (1, 2), (2, 3), (3, NAN),
                       (4, 5), (5, 4), (6, 6), (7, 3), (8, 9))
        self.assert_rows(thin(data), [(0, 1), (2, 3), (3, NAN),
                                      (4, 6), (7, 3), (8, 9)])

    def test_leading_and_consecutive_gaps(self):
        data = columns((0, NAN, NAN), (1, NAN, NAN), (2, 1, 2), (3, 3, 4),
                       (4, NAN, NAN))
        self.assert_rows(thin(data), [(0, NAN, NAN), (1, NAN, NAN),
                                      (2, 1, 2), (3, 3, 4), (4, NAN, NAN)])

    def test_only_gaps(self):
        data = columns((0, NAN), (1, NAN), (2, NAN), (3, NAN))
        self.assert_rows(thin(data), [(0, NAN), (1, NAN), (2, NAN),
                                      (3, NAN)])

    def test_out_of_range_values(self):
        # A field's NaNs are ignored within a group: here the second field
        # has one, so its extremes come from the other three readings.  A
        # field that is NaN throughout the group stays NaN.
        data = columns((0, 1, NAN, NAN), (1, 2, 5, NAN), (2, 3, NAN, NAN),
                       (3, 4, 2, NAN))
        self.assert_rows(thin(data), [(0, 1, 5, NAN), (3, 4, 2, NAN)])

    def test_keeps_input(self):
        data = columns((0, 1), (1, 3), (2, 2), (3, 4))
        copy = data.copy()
        thin(data)
        np.testing.assert_array_equal(data, copy)

    def test_halves_long_runs(self):
        n    = 1000
        data = columns(*[(i, (i * 37) % 11) for i in range(n)])
        self.assertEqual(thin(data).shape, (2, n // 2))

    def test_times_stay_in_order(self):
        rng  = np.random.default_rng(1)
        t    = np.cumsum(rng.uniform(0.1, 0.4, 999))
        v    = rng.normal(size=999)
        v[rng.integers(0, 999, 40)] = NAN
        data = np.array([t, v])
        for _ in range(5):
            data = thin(data)
            self.assertTrue(np.all(np.diff(data[0]) > 0))

    def test_spike_survives_repeated_thinning(self):
        v       = np.zeros(256)
        v[101]  = 50
        v[202]  = -30
        data    = np.array([np.arange(256.0), v])
        for _ in range(6):
            data = thin(data)
        self.assertEqual(data.shape, (2, 4))
        self.assertEqual(np.nanmax(data[1]), 50)
        self.assertEqual(np.nanmin(data[1]), -30)

    def test_history_columns(self):
        h = History.from_columns(np.arange(8.0), np.arange(8.0) * 2,
                                 np.full(8, 20.0), np.full(8, 1e6),
                                 np.full(8, 2.6e5))
        out = thin(h.data[:, :h.n])
        self.assertEqual(rows(out), [(0, 0, 20, 1e6, 2.6e5),
                                     (3, 6, 20, 1e6, 2.6e5),
                                     (4, 8, 20, 1e6, 2.6e5),
                                     (7, 14, 20, 1e6, 2.6e5)])
