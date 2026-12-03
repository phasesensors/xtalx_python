# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import types
import unittest
from unittest import mock

from xtalx.p_sensor import (FakeSensor, StaticFakeSensor,
                            make_fake_polynomials)
from xtalx.p_sensor import xti
from xtalx.p_sensor.fake_sensor import AMBIENT_C, AMBIENT_PSI, Measurement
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


# T = u**2 on the mapped window u in [-1, 1]: a temperature polynomial with
# no solution below 0 C, for testing compute_freqs() failures.
QUADRATIC_T_POLY = PolynomialFit1D.from_domain_coefs((261000, 263000),
                                                     [0, 0, 1])


class ConditionsSensor(FakeSensor):
    '''
    Minimal FakeSensor subclass: reads whatever conditions are set in its
    temp_c and pressure_psi fields.
    '''
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.temp_c       = AMBIENT_C
        self.pressure_psi = AMBIENT_PSI

    def read_measurement(self):
        return self.get_perturbed_measurement(self.temp_c, self.pressure_psi)


class FakeTime:
    '''
    Stands in for the time module inside fake_sensor, returning the given
    time_ns() values in turn.
    '''
    def __init__(self, times_ns):
        self.times_ns = list(times_ns)

    def time_ns(self):
        return self.times_ns.pop(0)


class TestStaticFakeSensor(unittest.TestCase):
    def setUp(self):
        self.polys = make_fake_polynomials(10000)

    def assertClose(self, actual, expected):
        self.assertAlmostEqual(actual, expected,
                               delta=1e-9 * max(1, abs(expected)))

    def assertConsistent(self, s, m):
        '''
        The Measurement's values are exactly its sensor's polynomials
        evaluated at its frequencies.
        '''
        self.assertEqual(s.p_poly(m.pressure_freq, m.temp_freq),
                         m.pressure_psi)
        self.assertEqual(s.t_poly(m.temp_freq), m.temp_c)

    def test_str(self):
        s = StaticFakeSensor('FAKE-1', *self.polys)
        self.assertEqual(s.serial_num, 'FAKE-1')
        self.assertEqual(str(s), 'StaticFakeSensor(FAKE-1)')

    def test_defaults_read_ambient(self):
        s = StaticFakeSensor('S', *self.polys)
        m = s.read_measurement()
        self.assertIs(m.sensor, s)
        self.assertClose(m.pressure_psi, AMBIENT_PSI)
        self.assertClose(m.temp_c, AMBIENT_C)
        self.assertClose(m.pressure_freq, s.pressure_freq_hz)
        self.assertClose(m.temp_freq, s.temp_freq_hz)
        self.assertConsistent(s, m)

    def test_constructor_conditions(self):
        s = StaticFakeSensor('S', *self.polys, pressure_psi=5000, temp_c=80)
        m = s.read_measurement()
        self.assertClose(m.pressure_psi, 5000)
        self.assertClose(m.temp_c, 80)

    def test_compute_freqs_round_trip(self):
        s = StaticFakeSensor('S', *self.polys)
        for temp_c in (-40, 0, 22, 85, 150):
            for pressure_psi in (0, 1, 13.5, 5000, 9999, 10000):
                with self.subTest(temp_c=temp_c, pressure_psi=pressure_psi):
                    ft, fp = s.compute_freqs(temp_c, pressure_psi)
                    self.assertClose(s.t_poly(ft), temp_c)
                    self.assertClose(s.p_poly(fp, ft), pressure_psi)

    def test_compute_freqs_no_solution(self):
        s        = StaticFakeSensor('S', *self.polys)
        s.t_poly = QUADRATIC_T_POLY
        with self.assertRaises(ValueError):
            s.compute_freqs(-1, AMBIENT_PSI)

    def test_set_temp_pressure(self):
        s = StaticFakeSensor('S', *self.polys)
        s.set_temp_pressure(-10, 7500)
        m = s.read_measurement()
        self.assertClose(m.pressure_psi, 7500)
        self.assertClose(m.temp_c, -10)

    def test_set_temp_pressure_failure_keeps_frequencies(self):
        s        = StaticFakeSensor('S', *self.polys)
        s.t_poly = QUADRATIC_T_POLY
        freqs    = (s.temp_freq_hz, s.pressure_freq_hz)
        with self.assertRaises(ValueError):
            s.set_temp_pressure(-1, AMBIENT_PSI)
        self.assertEqual((s.temp_freq_hz, s.pressure_freq_hz), freqs)

    def test_error_terms(self):
        s = StaticFakeSensor('S', *self.polys, p_error_offset_psi=0.5,
                             p_error_slope=1e-4, t_error_offset_c=-0.05,
                             t_error_slope=2e-3)
        m = s.read_measurement()
        self.assertClose(m.pressure_psi, AMBIENT_PSI + 0.5)
        self.assertClose(m.temp_c, AMBIENT_C - 0.05)
        self.assertConsistent(s, m)

        s.set_temp_pressure(80, 5000)
        m = s.read_measurement()
        self.assertClose(m.pressure_psi,
                         5000 + 0.5 + 1e-4 * (5000 - AMBIENT_PSI))
        self.assertClose(m.temp_c, 80 - 0.05 + 2e-3 * (80 - AMBIENT_C))
        self.assertConsistent(s, m)

    def test_noise(self):
        s  = StaticFakeSensor('S', *self.polys, p_noise_psi=1,
                              t_noise_c=0.01, seed=1)
        ms = [s.read_measurement() for _ in range(2000)]
        dp = [m.pressure_psi - AMBIENT_PSI for m in ms]
        dt = [m.temp_c - AMBIENT_C for m in ms]
        self.assertLessEqual(max(abs(x) for x in dp), 1 + 1e-9)
        self.assertLessEqual(max(abs(x) for x in dt), 0.01 + 1e-9)
        self.assertGreater(max(dp) - min(dp), 1.9)
        self.assertGreater(max(dt) - min(dt), 0.019)
        for m in ms:
            self.assertConsistent(s, m)

    def test_noise_after_error(self):
        s = StaticFakeSensor('S', *self.polys, p_error_offset_psi=10,
                             p_noise_psi=1, seed=1)
        for _ in range(200):
            m = s.read_measurement()
            self.assertLessEqual(abs(m.pressure_psi - AMBIENT_PSI - 10),
                                 1 + 1e-9)

    def test_seed(self):
        def readings(seed):
            s = StaticFakeSensor('S', *self.polys, p_noise_psi=1, seed=seed)
            return [s.read_measurement().pressure_psi for _ in range(5)]

        self.assertEqual(readings(7), readings(7))
        self.assertNotEqual(readings(7), readings(8))

    def test_out_of_range_reading(self):
        # An error that takes the reading past full scale gives an
        # out-of-range reading rather than an exception.
        s = StaticFakeSensor('S', *self.polys, pressure_psi=10000,
                             p_error_offset_psi=2000)
        m = s.read_measurement()
        self.assertIsNone(m.pressure_psi)
        self.assertIsNone(m.pressure_freq)
        self.assertClose(m.temp_c, AMBIENT_C)

    def test_time_ns_increasing(self):
        s = StaticFakeSensor('S', *self.polys)
        with mock.patch('xtalx.p_sensor.fake_sensor.time',
                        FakeTime([1000, 2000, 1500, 1500, 5000])):
            times = [s.read_measurement().time_ns for _ in range(5)]
        self.assertEqual(times, [1000, 2000, 2001, 2002, 5000])


class TestFakeSensor(unittest.TestCase):
    def setUp(self):
        self.polys = make_fake_polynomials(10000)

    def assertClose(self, actual, expected):
        self.assertAlmostEqual(actual, expected,
                               delta=1e-9 * max(1, abs(expected)))

    def assertConsistent(self, s, m):
        self.assertEqual(s.p_poly(m.pressure_freq, m.temp_freq),
                         m.pressure_psi)
        self.assertEqual(s.t_poly(m.temp_freq), m.temp_c)

    def test_abstract(self):
        with self.assertRaises(TypeError):
            FakeSensor('S', *self.polys)  # pylint: disable=E0110

    def test_str_uses_subclass_name(self):
        self.assertEqual(str(ConditionsSensor('X-1', *self.polys)),
                         'ConditionsSensor(X-1)')

    def test_no_frequency_state(self):
        s = ConditionsSensor('S', *self.polys)
        self.assertFalse(hasattr(s, 'temp_freq_hz'))
        self.assertFalse(hasattr(s, 'pressure_freq_hz'))
        self.assertFalse(hasattr(s, 'lock'))

    def test_get_perturbed_measurement(self):
        s = ConditionsSensor('S', *self.polys)
        for temp_c, pressure_psi in ((AMBIENT_C, AMBIENT_PSI), (85, 6000),
                                     (-20, 0)):
            with self.subTest(temp_c=temp_c, pressure_psi=pressure_psi):
                m = s.get_perturbed_measurement(temp_c, pressure_psi)
                self.assertIs(m.sensor, s)
                self.assertClose(m.temp_c, temp_c)
                self.assertClose(m.pressure_psi, pressure_psi)
                self.assertConsistent(s, m)

    def test_get_perturbed_measurement_errors(self):
        s = ConditionsSensor('S', *self.polys, p_error_offset_psi=0.5,
                             p_error_slope=1e-4, t_error_offset_c=-0.05,
                             t_error_slope=2e-3)
        m = s.get_perturbed_measurement(80, 5000)
        self.assertClose(m.pressure_psi,
                         5000 + 0.5 + 1e-4 * (5000 - AMBIENT_PSI))
        self.assertClose(m.temp_c, 80 - 0.05 + 2e-3 * (80 - AMBIENT_C))
        self.assertConsistent(s, m)

    def test_get_perturbed_measurement_noise(self):
        s = ConditionsSensor('S', *self.polys, p_noise_psi=1,
                             t_noise_c=0.01, seed=1)
        for _ in range(500):
            m = s.get_perturbed_measurement(50, 2000)
            self.assertLessEqual(abs(m.pressure_psi - 2000), 1 + 1e-9)
            self.assertLessEqual(abs(m.temp_c - 50), 0.01 + 1e-9)
            self.assertConsistent(s, m)

    def assertNoPressure(self, m):
        self.assertIsNone(m.pressure_psi)
        self.assertIsNone(m.pressure_freq)

    def assertNothing(self, m):
        self.assertNoPressure(m)
        self.assertIsNone(m.temp_c)
        self.assertIsNone(m.temp_freq)

    def test_temperature_no_solution(self):
        s        = ConditionsSensor('S', *self.polys)
        s.t_poly = QUADRATIC_T_POLY
        m        = s.get_perturbed_measurement(-1, AMBIENT_PSI)
        self.assertIs(m.sensor, s)
        self.assertIsNotNone(m.time_ns)
        self.assertNothing(m)

    def test_temperature_window(self):
        # The window is -40 to 150 C (1900 Hz); 10% of it is 19 C.
        s = ConditionsSensor('S', *self.polys)
        for temp_c in (-55, 165):
            with self.subTest(temp_c=temp_c):
                m = s.get_perturbed_measurement(temp_c, AMBIENT_PSI)
                self.assertClose(m.temp_c, temp_c)
                self.assertClose(m.pressure_psi, AMBIENT_PSI)
        for temp_c in (-65, 175, 250):
            with self.subTest(temp_c=temp_c):
                self.assertNothing(
                    s.get_perturbed_measurement(temp_c, AMBIENT_PSI))

    def test_pressure_no_solution(self):
        # The made-up pressure polynomial is a quadratic that peaks at about
        # 36500 PSI for a 10000 PSI sensor.
        s = ConditionsSensor('S', *self.polys)
        m = s.get_perturbed_measurement(AMBIENT_C, 50000)
        self.assertNoPressure(m)
        self.assertClose(m.temp_c, AMBIENT_C)
        self.assertIsNotNone(m.temp_freq)

    def test_pressure_window(self):
        # 10500 and -500 PSI need frequencies inside the 10% margin; 15000
        # and -1500 PSI need frequencies outside it.
        s = ConditionsSensor('S', *self.polys)
        for pressure_psi in (-500, 10500):
            with self.subTest(pressure_psi=pressure_psi):
                m = s.get_perturbed_measurement(AMBIENT_C, pressure_psi)
                self.assertClose(m.pressure_psi, pressure_psi)
                self.assertConsistent(s, m)
        for pressure_psi in (-1500, 15000):
            with self.subTest(pressure_psi=pressure_psi):
                m = s.get_perturbed_measurement(AMBIENT_C, pressure_psi)
                self.assertNoPressure(m)
                self.assertClose(m.temp_c, AMBIENT_C)

    def test_pressure_polynomial_temperature_window(self):
        # A pressure polynomial calibrated only from about 27 to 77 C
        # (262000-262500 Hz, so a 50 Hz margin): at 0 C the temperature
        # is in range but the pressure isn't.
        t_poly, p_poly = self.polys
        narrow = PolynomialFit2D(p_poly.x_domain, (262000, 262500),
                                 p_poly.coefs)
        s = ConditionsSensor('S', t_poly, narrow)
        m = s.get_perturbed_measurement(0, 5000)
        self.assertClose(m.temp_c, 0)
        self.assertNoPressure(m)
        m = s.get_perturbed_measurement(50, 5000)
        self.assertClose(m.pressure_psi, 5000)

    def test_read_measurement(self):
        s = ConditionsSensor('S', *self.polys)
        s.temp_c, s.pressure_psi = 60, 4321
        m = s.read_measurement()
        self.assertClose(m.temp_c, 60)
        self.assertClose(m.pressure_psi, 4321)


class TestStsdbPoint(unittest.TestCase):
    def test_point(self):
        m = Measurement(None, 1000, 14.5, 21.5, 50000.0, 262000.0)
        self.assertEqual(m.to_combined_stsdb_point(), {
            'time_ns'                : 1000,
            'pressure_psi'           : 14.5,
            'temp_c'                 : 21.5,
            'pressure_freq_hz'       : 50000.0,
            'temp_freq_hz'           : 262000.0,
            'lores_pressure_psi'     : None,
            'lores_temp_c'           : None,
            'lores_pressure_freq_hz' : None,
            'lores_temp_freq_hz'     : None,
        })
        self.assertEqual(m.to_combined_stsdb_point(2000)['time_ns'], 2000)

    def test_same_fields_as_real_sensors(self):
        # Recorded alongside real sensors' points, in the same measurement.
        real = types.SimpleNamespace(
            pressure_psi=1, temp_c=2, pressure_freq=3, temp_freq=4,
            lores_pressure_psi=5, lores_temp_c=6, lores_pressure_freq=7,
            lores_temp_freq=8)
        fake = Measurement(None, 1000, None, None, None, None)
        self.assertEqual(
            set(fake.to_combined_stsdb_point()),
            set(xti.Measurement.to_combined_stsdb_point(real, 1000)))
