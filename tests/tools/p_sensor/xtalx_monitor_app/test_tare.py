# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import unittest

import numpy as np

from xtalx.tools.p_sensor.xtalx_monitor_app.tare import (
    TARE_SECS, TareAnimation, animated_shift, tare_value, view_at)


def vertices(X, Y):
    return np.column_stack((np.asarray(X, dtype=np.float64),
                            np.asarray(Y, dtype=np.float64)))


NAN = math.nan


class TestTareValue(unittest.TestCase):
    def setUp(self):
        # y = 10 * x + 5 for x = 0..9.
        self.v = vertices(range(10), [10 * x + 5 for x in range(10)])

    def test_first_point_at_or_after_left_edge(self):
        self.assertEqual(tare_value(self.v, 3), 35)
        self.assertEqual(tare_value(self.v, 2.5), 35)
        self.assertEqual(tare_value(self.v, -100), 5)

    def test_steps_past_nan(self):
        v = vertices(range(6), [1, NAN, NAN, None, 4, 5])
        self.assertEqual(tare_value(v, 1), 4)
        self.assertEqual(tare_value(v, 0.5), 4)
        self.assertEqual(tare_value(v, 0), 1)

    def test_long_gap(self):
        # The gap is longer than several of the chunks looked at.
        n = 10000
        Y = np.full(n, NAN)
        Y[0]     = 1
        Y[n - 3] = 7
        v = vertices(np.arange(n), Y)
        self.assertEqual(tare_value(v, 1), 7)
        self.assertEqual(tare_value(v, n - 3), 7)

    def test_past_the_data_holds_last_finite(self):
        self.assertEqual(tare_value(self.v, 100), 95)
        v = vertices(range(1000), [3] + [NAN] * 999)
        self.assertEqual(tare_value(v, 1), 3)
        self.assertEqual(tare_value(v, 5000), 3)

    def test_no_finite_values(self):
        self.assertIsNone(tare_value(vertices([], []), 0))
        self.assertIsNone(tare_value(vertices(range(3), [NAN] * 3), 0))
        self.assertIsNone(tare_value(vertices(range(3), [NAN] * 3), 10))


class TestAnimationGeometry(unittest.TestCase):
    UNTARED = (14.5, 15.0)
    TARED   = (-0.002, 0.003)

    def assertView(self, actual, expected):
        for a, e in zip(actual, expected):
            self.assertAlmostEqual(a, e, places=12)

    def test_view_ends(self):
        self.assertView(view_at(0, self.UNTARED, self.TARED), self.UNTARED)
        self.assertView(view_at(1, self.UNTARED, self.TARED), self.TARED)

    def test_shift_ends(self):
        # Untared in the untared view, no shift; tared in the tared view,
        # the tare point is drawn at 0.
        for y0 in (14.6, 14.85, 16):
            with self.subTest(y0=y0):
                self.assertAlmostEqual(
                    animated_shift(y0, 0, self.UNTARED, self.TARED,
                                   self.UNTARED), 0, places=12)
                self.assertAlmostEqual(
                    animated_shift(y0, 1, self.UNTARED, self.TARED,
                                   self.TARED), -y0, places=12)

    def screen(self, y, y0, s):
        '''
        Returns the height, as a fraction of the plot, at which a point at y
        in a series tared to y0 is drawn a fraction s of the way through.
        '''
        b, t  = view_at(s, self.UNTARED, self.TARED)
        shift = animated_shift(y0, s, self.UNTARED, self.TARED, (b, t))
        return (y + shift - b) / (t - b)

    def test_points_move_steadily_in_a_straight_line(self):
        for y0, y in ((14.6, 14.6), (14.6, 14.601), (14.85, 14.849)):
            with self.subTest(y0=y0, y=y):
                h = [self.screen(y, y0, s) for s in np.linspace(0, 1, 11)]
                steps = np.diff(h)
                np.testing.assert_allclose(steps, steps[0], rtol=1e-9,
                                           atol=1e-12)


class TestTareAnimation(unittest.TestCase):
    def setUp(self):
        self.a = TareAnimation()

    def test_starts_untared(self):
        self.assertFalse(self.a.tared)
        self.assertFalse(self.a.animating)
        self.assertEqual(self.a.s, 0)

    def test_tares_over_tare_secs(self):
        self.assertIs(self.a.toggle(100), False)
        self.assertTrue(self.a.tared)
        self.assertTrue(self.a.animating)
        self.assertEqual(self.a.s, 0)
        self.a.update(100 + TARE_SECS / 4)
        self.assertAlmostEqual(self.a.s, 0.25)
        self.assertTrue(self.a.animating)
        self.a.update(100 + TARE_SECS * 2)
        self.assertEqual(self.a.s, 1)
        self.assertFalse(self.a.animating)

        self.assertIs(self.a.toggle(200), True)
        self.assertFalse(self.a.tared)
        self.a.update(200 + TARE_SECS)
        self.assertEqual(self.a.s, 0)
        self.assertFalse(self.a.animating)

    def test_reverses_mid_animation(self):
        self.a.toggle(100)
        self.assertIsNone(self.a.toggle(100 + TARE_SECS * 0.75))
        self.assertFalse(self.a.tared)
        self.assertTrue(self.a.animating)
        self.assertAlmostEqual(self.a.s, 0.75)
        self.a.update(100 + TARE_SECS)
        self.assertAlmostEqual(self.a.s, 0.5)
        self.a.update(100 + TARE_SECS * 1.5)
        self.assertEqual(self.a.s, 0)
        self.assertFalse(self.a.animating)

    def test_toggle_catches_up_with_finished_animation(self):
        # The last frame hasn't run yet, but the time is up: toggling leaves
        # the tared state.
        self.a.toggle(100)
        self.assertIs(self.a.toggle(100 + TARE_SECS * 3), True)
        self.assertEqual(self.a.s, 1)
        self.assertTrue(self.a.animating)
