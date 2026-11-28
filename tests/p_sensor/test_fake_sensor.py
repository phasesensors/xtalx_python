# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor import make_fake_polynomials
from xtalx.tools.math import PolynomialFit1D, PolynomialFit2D


class TestMakeFakePolynomials(unittest.TestCase):
    def assertClose(self, actual, expected):
        self.assertAlmostEqual(actual, expected,
                               delta=1e-9 * max(1, abs(expected)))

    def test_types(self):
        t_poly, p_poly = make_fake_polynomials()
        self.assertIsInstance(t_poly, PolynomialFit1D)
        self.assertIsInstance(p_poly, PolynomialFit2D)

    def test_default_windows(self):
        t_poly, p_poly = make_fake_polynomials()
        self.assertClose(p_poly.x_domain[0], 52000 - 10000 / 3)
        self.assertClose(p_poly.x_domain[1], 52000)
        self.assertClose(p_poly.y_domain[0], 261380)
        self.assertClose(p_poly.y_domain[1], 263280)
        self.assertClose(t_poly.pf.domain[0], 261380)
        self.assertClose(t_poly.pf.domain[1], 263280)

    def test_temperature(self):
        for t_sensitivity in (0.1, 1 / 9):
            with self.subTest(t_sensitivity=t_sensitivity):
                t_poly, _ = make_fake_polynomials(
                    t_sensitivity=t_sensitivity)
                lo, hi = t_poly.pf.domain
                self.assertClose(lo, 262000 - 62 / t_sensitivity)
                self.assertClose(hi, 262000 + 128 / t_sensitivity)
                self.assertClose(t_poly(262000), 22)
                self.assertClose(t_poly(lo), -40)
                self.assertClose(t_poly(hi), 150)
                self.assertClose(t_poly(262100) - t_poly(262000),
                                 100 * t_sensitivity)

    def test_pressure_at_22c(self):
        for fs, p_sensitivity in ((100, 3), (10000, 3), (15000, 3),
                                  (10000, 2)):
            with self.subTest(full_scale_psi=fs,
                              p_sensitivity=p_sensitivity):
                _, p_poly = make_fake_polynomials(
                    full_scale_psi=fs, p_sensitivity=p_sensitivity)
                lo = 52000 - fs / p_sensitivity
                self.assertClose(p_poly.x_domain[0], lo)
                self.assertClose(p_poly(52000, 262000), 0)
                self.assertClose(p_poly(lo, 262000), fs)
                # Middle of the window: half scale plus 2% curvature.
                self.assertClose(p_poly((lo + 52000) / 2, 262000),
                                 0.52 * fs)

    def test_pressure_scales_with_full_scale(self):
        _, p10 = make_fake_polynomials(10000)
        _, p20 = make_fake_polynomials(20000)
        for df in (0, 500, 1234, 3333):
            for ft in (261380, 262000, 263280):
                self.assertClose(p20(52000 - 2 * df, ft),
                                 2 * p10(52000 - df, ft))

    def test_monotonic(self):
        t_poly, p_poly = make_fake_polynomials()
        freqs = [261380 + i * 19 for i in range(101)]
        temps = [t_poly(ft) for ft in freqs]
        for t0, t1 in zip(temps, temps[1:]):
            self.assertLess(t0, t1)
        lo = 52000 - 10000 / 3
        for ft in (261380, 262000, 263280):
            pressures = [p_poly(lo + i * (52000 - lo) / 100, ft)
                         for i in range(101)]
            for p0, p1 in zip(pressures, pressures[1:]):
                self.assertGreater(p0, p1)

    def test_temperature_dependence_is_small(self):
        _, p_poly = make_fake_polynomials()
        for fp in (48667, 50000, 52000):
            for ft in (261380, 263280):
                self.assertLess(abs(p_poly(fp, ft) - p_poly(fp, 262000)),
                                0.001 * 10000)
