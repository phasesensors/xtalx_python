# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

import numpy as np

from xtalx.tools.p_sensor.xtalx_monitor_app.history import History, Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.tiers import (
    MIN_CAPACITY, reach, spill_size, thin, tier_capacities)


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


class TestTierCapacities(unittest.TestCase):
    def test_half_then_equal_tiers(self):
        self.assertEqual(tier_capacities(1024), [512] + [64] * 8)
        self.assertEqual(tier_capacities(MIN_CAPACITY), [32] + [4] * 8)

    def test_too_small(self):
        with self.assertRaises(ValueError):
            tier_capacities(MIN_CAPACITY - 1)

    def test_reach(self):
        # Half the points at full resolution; each older tier's 1/16
        # standing for 2, 4, ... 256 readings a point.
        self.assertEqual(reach(1024), (512, 512 + 64 * 510))

    def test_spill_size(self):
        # Nothing while it fits; then the excess but at least a chunk
        # (1/16 of the tier), in whole groups of 4, and at most everything.
        self.assertEqual(spill_size(128, 128), 0)
        self.assertEqual(spill_size(129, 128), 8)
        self.assertEqual(spill_size(150, 128), 24)
        self.assertEqual(spill_size(17, 16), 4)
        self.assertEqual(spill_size(6, 4), 4)
        self.assertEqual(spill_size(5, 0), 5)


def reading(t, v=0.0):
    return Sample(t, v, 20, 5e4, 2.6e5)


class TestTieredHistory(unittest.TestCase):
    def feed(self, h, t0, n, value=lambda t: t % 7):
        for t in range(t0, t0 + n):
            h.extend([reading(t, value(t))])
            self.check(h)

    def check(self, h):
        self.assertEqual(sum(h.counts), h.n)
        if h.caps is not None:
            for count, cap in zip(h.counts, h.caps):
                self.assertLessEqual(count, cap)
        self.assertTrue(np.all(np.diff(h.column('t')) > 0))

    def test_unlimited(self):
        h = History()
        h.extend([reading(t) for t in range(5000)])
        self.assertEqual(len(h), 5000)
        self.assertEqual(h.counts[0], 5000)
        self.assertEqual(h.generation, 0)

    def test_newest_at_full_resolution(self):
        h = History(limit=256)
        self.feed(h, 0, 3000)
        newest = h.counts[0]
        self.assertGreater(newest, 128 * 15 // 16 - 4)
        self.assertEqual(list(h.column('t')[-newest:]),
                         list(range(3000 - newest, 3000)))

    def test_bounded(self):
        h = History(limit=256)
        self.feed(h, 0, 20000)
        self.assertLessEqual(len(h), 256)
        self.assertLessEqual(h.data.shape[1], 256 + History.SLACK)
        # The oldest readings have gone, and the tiers reach back most of
        # the way they could if each were full.
        ideal = reach(256)[1]
        back  = 19999 - h.column('t')[0]
        self.assertGreater(back, 0.9 * ideal)
        self.assertLessEqual(back, ideal)

    def test_generation_counts_spills(self):
        h = History(limit=256)
        self.feed(h, 0, 128)
        self.assertEqual(h.generation, 0)
        h.extend([reading(128)])
        self.assertEqual(h.generation, 1)
        # Tier 0 spilled a chunk, 8 readings, thinned to 4 points in tier 1.
        self.assertEqual(h.counts[:2], [121, 4])
        self.assertEqual(list(h.column('t')[:4]), [0, 3, 4, 7])

    def test_spikes_survive_in_older_tiers(self):
        h = History(limit=256)
        self.feed(h, 0, 4000,
                  lambda t: 50 if t == 1500 else -30 if t == 1501 else 0)
        # Both are in tier 2 or older by now.
        self.assertGreater(h.column('t')[sum(h.counts[2:])], 1501)
        p = h.column('pressure_psi')
        self.assertEqual(np.nanmax(p), 50)
        self.assertEqual(np.nanmin(p), -30)

    def test_gaps_survive_in_older_tiers(self):
        h = History(limit=256)
        self.feed(h, 0, 1000)
        h.extend([Sample.gap(1000)])
        self.feed(h, 1001, 1000)
        # The gap has left tier 0.
        self.assertGreater(h.column('t')[-h.counts[0]], 1000)
        gaps = [s.t for s in h if s.is_gap()]
        self.assertEqual(gaps, [1000])

    def test_big_batches(self):
        h = History(limit=256)
        h.extend([reading(t) for t in range(10000)])
        self.check(h)
        self.assertLessEqual(len(h), 256)
        self.assertEqual(h[-1], reading(9999))

    def test_from_columns(self):
        t = np.arange(5000.0)
        h = History.from_columns(t, t % 7, t, t, t, limit=256)
        self.check(h)
        self.assertLessEqual(len(h), 256)
        self.assertEqual(h.generation, 1)
        self.assertEqual(h[-1].t, 4999)

    def test_lowering_the_limit(self):
        h = History()
        h.extend([reading(t) for t in range(5000)])
        h.set_limit(1024)
        self.check(h)
        self.assertLessEqual(len(h), 1024)
        self.assertLessEqual(h.data.shape[1], 1024 + History.SLACK)
        self.assertEqual(h.generation, 1)

        h.set_limit(256)
        self.check(h)
        self.assertLessEqual(len(h), 256)
        self.assertEqual(h.generation, 2)

    def test_raising_the_limit(self):
        h = History(limit=256)
        self.feed(h, 0, 1000)
        before = list(h)
        gen    = h.generation
        h.set_limit(1024)
        self.assertEqual(list(h), before)
        self.assertEqual(h.generation, gen)
        self.feed(h, 1000, 1000)
        self.assertGreater(len(h), 256)

    def test_no_limit_again(self):
        h = History(limit=256)
        self.feed(h, 0, 1000)
        n = len(h)
        h.set_limit(None)
        h.extend([reading(t) for t in range(1000, 2000)])
        self.assertEqual(len(h), n + 1000)
