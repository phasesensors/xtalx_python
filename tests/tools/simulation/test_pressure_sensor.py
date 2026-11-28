# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor import make_fake_polynomials
from xtalx.p_sensor.fake_sensor import AMBIENT_C, AMBIENT_PSI
from xtalx.tools.simulation import (PressureController, PressureSensor,
                                    PressureVessel)

from .fake_clock import install_fake_clock


class TestPressureSensor(unittest.TestCase):
    def setUp(self):
        self.clock  = install_fake_clock(self)
        self.vessel = PressureVessel()
        self.polys  = make_fake_polynomials(10000)

    def assertClose(self, actual, expected):
        self.assertAlmostEqual(actual, expected,
                               delta=1e-9 * max(1, abs(expected)))

    def assertConsistent(self, s, m):
        self.assertEqual(s.p_poly(m.pressure_freq, m.temp_freq),
                         m.pressure_psi)
        self.assertEqual(s.t_poly(m.temp_freq), m.temp_c)

    def test_str(self):
        s = PressureSensor('SIM-1', *self.polys, self.vessel)
        self.assertEqual(str(s), 'PressureSensor(SIM-1)')

    def test_no_frequency_state(self):
        s = PressureSensor('S', *self.polys, self.vessel)
        self.assertFalse(hasattr(s, 'temp_freq_hz'))
        self.assertFalse(hasattr(s, 'pressure_freq_hz'))
        self.assertFalse(hasattr(s, 'lock'))

    def test_reads_vessel_pressure(self):
        s = PressureSensor('S', *self.polys, self.vessel)
        m = s.read_measurement()
        self.assertIs(m.sensor, s)
        self.assertClose(m.pressure_psi, AMBIENT_PSI)
        self.assertClose(m.temp_c, AMBIENT_C)
        self.assertConsistent(s, m)

        self.vessel.step_pressure(5000)
        self.assertClose(s.read_measurement().pressure_psi,
                         AMBIENT_PSI + 5000)
        self.clock.advance(150)
        m = s.read_measurement()
        self.assertClose(m.pressure_psi, self.vessel.get_pressure())
        self.assertLess(m.pressure_psi, AMBIENT_PSI + 5000)
        self.assertConsistent(s, m)

    def test_sensors_share_a_vessel(self):
        a = PressureSensor('A', *self.polys, self.vessel,
                           p_error_offset_psi=0.5)
        b = PressureSensor('B', *self.polys, self.vessel,
                           p_error_slope=-1e-4, t_error_offset_c=0.1)
        self.vessel.step_pressure(8000)
        p = self.vessel.get_pressure()
        self.assertClose(a.read_measurement().pressure_psi, p + 0.5)
        mb = b.read_measurement()
        self.assertClose(mb.pressure_psi, p - 1e-4 * (p - AMBIENT_PSI))
        self.assertClose(mb.temp_c, AMBIENT_C + 0.1)

    def test_noise(self):
        s = PressureSensor('S', *self.polys, self.vessel, p_noise_psi=0.25,
                           seed=1)
        self.vessel.step_pressure(1000)
        p = self.vessel.get_pressure()
        for _ in range(500):
            m = s.read_measurement()
            self.assertLessEqual(abs(m.pressure_psi - p), 0.25 + 1e-9)
            self.assertConsistent(s, m)

    def test_out_of_range(self):
        # A 100 PSI sensor and a 10000 PSI sensor on the same vessel: at
        # 5000 PSI only the 10000 PSI sensor is in range.
        small = PressureSensor('SMALL', *make_fake_polynomials(100),
                               self.vessel)
        big   = PressureSensor('BIG', *self.polys, self.vessel)
        self.vessel.step_pressure(5000)
        m = small.read_measurement()
        self.assertIsNone(m.pressure_psi)
        self.assertIsNone(m.pressure_freq)
        self.assertClose(m.temp_c, AMBIENT_C)
        self.assertClose(big.read_measurement().pressure_psi,
                         AMBIENT_PSI + 5000)

    def test_with_controller(self):
        s  = PressureSensor('S', *self.polys, self.vessel)
        pc = PressureController(self.vessel, s)
        pc.set_setpoint(5000)
        # An hour of polling once a second: the sensor always reads inside
        # the control band.
        for _ in range(3600):
            self.clock.advance(1)
            pc.poll()
            m = s.read_measurement()
            self.assertLessEqual(abs(m.pressure_psi - 5000), 1)
