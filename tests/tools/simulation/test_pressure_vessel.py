# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest
from unittest import mock

from xtalx.p_sensor.fake_sensor import AMBIENT_PSI
from xtalx.tools.simulation import PressureVessel


class FakeClock:
    '''
    Stands in for the time module inside pressure_vessel, so that a test
    decides what time.monotonic() returns instead of waiting in real time.
    '''
    def __init__(self, t=1000.0):
        self.t = t

    def monotonic(self):
        return self.t

    def advance(self, dt):
        self.t += dt


class TestPressureVessel(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        patcher = mock.patch('xtalx.tools.simulation.pressure_vessel.time',
                             self.clock)
        patcher.start()
        self.addCleanup(patcher.stop)

    def assertPressure(self, actual, expected):
        self.assertAlmostEqual(actual, expected,
                               delta=1e-9 * max(1, abs(expected)))

    def test_starts_in_equilibrium(self):
        v = PressureVessel(600, pressure_psi=100)
        self.assertPressure(v.get_pressure(), 100)
        self.clock.advance(1e6)
        self.assertPressure(v.get_pressure(), 100)

    def test_default_pressure_is_ambient(self):
        v = PressureVessel()
        self.assertPressure(v.get_pressure(), AMBIENT_PSI)

    def test_step_is_immediate(self):
        v = PressureVessel(600)
        v.step_pressure(1000)
        self.assertPressure(v.get_pressure(), AMBIENT_PSI + 1000)

    def test_step_keeps_999_per_mille_at_equilibrium(self):
        v = PressureVessel(600)
        v.step_pressure(1000)
        self.clock.advance(100 * 600)
        self.assertPressure(v.get_pressure(), AMBIENT_PSI + 999)

    def test_decay_profile(self):
        # The step leaves the pressure 1 PSI above its new equilibrium.  The
        # decay is 90% done at half of decay_99_secs and 99% done at
        # decay_99_secs.
        v     = PressureVessel(600)
        v.step_pressure(1000)
        p_inf = AMBIENT_PSI + 999
        for t, remaining in ((150, 10**-0.5), (300, 0.1), (600, 0.01),
                             (1200, 0.0001)):
            self.clock.t = 1000.0 + t
            with self.subTest(t=t):
                self.assertPressure(v.get_pressure(), p_inf + remaining)

    def test_default_decay_is_five_minutes(self):
        v = PressureVessel()
        v.step_pressure(1000)
        self.clock.advance(300)
        self.assertPressure(v.get_pressure(), AMBIENT_PSI + 999 + 0.01)

    def test_downward_step(self):
        # Dissolved air comes back out of the fluid, so after a downward step
        # the pressure rises towards its new equilibrium.
        v = PressureVessel(600, pressure_psi=5000)
        v.step_pressure(-1000)
        self.assertPressure(v.get_pressure(), 4000)
        self.clock.advance(600)
        self.assertPressure(v.get_pressure(), 4001 - 0.01)
        self.clock.advance(100 * 600)
        self.assertPressure(v.get_pressure(), 4001)

    def test_step_during_decay(self):
        v = PressureVessel(600)
        v.step_pressure(1000)
        self.clock.advance(100)
        p = v.get_pressure()
        v.step_pressure(500)
        self.assertPressure(v.get_pressure(), p + 500)
        self.clock.advance(100 * 600)
        self.assertPressure(v.get_pressure(), AMBIENT_PSI + 0.999 * 1500)

    def test_lab_round_trip(self):
        # A step from ambient to 10000 PSI settles at about 9990 PSI;
        # stepping back to ambient then settles at about 23.5 PSI.
        v = PressureVessel(600)
        v.step_pressure(10000 - AMBIENT_PSI)
        self.assertPressure(v.get_pressure(), 10000)
        self.clock.advance(100 * 600)
        p_high = AMBIENT_PSI + 0.999 * (10000 - AMBIENT_PSI)
        self.assertPressure(v.get_pressure(), p_high)
        self.assertAlmostEqual(p_high, 9990, delta=0.1)

        v.step_pressure(AMBIENT_PSI - v.get_pressure())
        self.assertPressure(v.get_pressure(), AMBIENT_PSI)
        self.clock.advance(100 * 600)
        p_low = p_high + 0.999 * (AMBIENT_PSI - p_high)
        self.assertPressure(v.get_pressure(), p_low)
        self.assertAlmostEqual(p_low, 23.5, delta=0.1)
