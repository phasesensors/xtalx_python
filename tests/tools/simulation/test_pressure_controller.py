# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor import make_fake_polynomials
from xtalx.p_sensor.fake_sensor import AMBIENT_PSI
from xtalx.tools.simulation import (PressureController, PressureSensor,
                                    PressureVessel)

from .fake_clock import install_fake_clock


POLYS = make_fake_polynomials(10000)


def make_controller(vessel, control_width_psi=1.0, **sensor_kwargs):
    '''
    Returns a PressureController for vessel, measuring it with a 10000 PSI
    PressureSensor made with sensor_kwargs.  With no error or noise terms
    the sensor reads the vessel's pressure exactly, to within rounding.
    '''
    sensor = PressureSensor('CTL', *POLYS, vessel, **sensor_kwargs)
    return PressureController(vessel, sensor,
                              control_width_psi=control_width_psi)


class TestPressureController(unittest.TestCase):
    def setUp(self):
        self.clock  = install_fake_clock(self)
        self.vessel = PressureVessel()
        self.pc     = make_controller(self.vessel)

    def assertPressure(self, actual, expected):
        self.assertAlmostEqual(actual, expected,
                               delta=1e-9 * max(1, abs(expected)))

    def run_for(self, secs, dt=0.1):
        '''
        Polls the controller every dt seconds for secs seconds and returns
        the times at which it stepped the pressure.
        '''
        kicks = []
        for _ in range(round(secs / dt)):
            self.clock.advance(dt)
            if self.pc.poll():
                kicks.append(self.clock.t)
        return kicks

    def assertSettles(self, setpoint_psi):
        '''
        Controls to setpoint_psi, checking that the controller kicks the
        pressure less and less often until the vessel's equilibrium is inside
        the control band, within 5 minutes, and then leaves it alone for an
        hour.  The hour is polled only every 2 seconds, since each poll
        inverts the sensor's polynomials.
        '''
        self.pc.set_setpoint(setpoint_psi)
        kicks = self.run_for(300)
        self.assertGreaterEqual(len(kicks), 5)
        gaps = [b - a for a, b in zip(kicks, kicks[1:])]
        for g0, g1 in zip(gaps, gaps[1:]):
            self.assertLess(g0, g1)
        self.assertLessEqual(abs(self.vessel.p_inf - setpoint_psi), 1)

        self.assertEqual(self.run_for(3600, dt=2), [])
        self.assertLessEqual(
            abs(self.vessel.get_pressure() - setpoint_psi), 1)

    def test_starts_controlling_at_ambient(self):
        self.assertTrue(self.pc.control_mode)
        self.assertEqual(self.pc.setpoint_psi, AMBIENT_PSI)
        self.assertFalse(self.pc.poll())
        self.assertPressure(self.vessel.get_pressure(), AMBIENT_PSI)

    def test_no_kick_inside_band(self):
        for setpoint_psi in (AMBIENT_PSI + 0.999, AMBIENT_PSI - 0.999):
            with self.subTest(setpoint_psi=setpoint_psi):
                self.pc.set_setpoint(setpoint_psi)
                self.assertFalse(self.pc.poll())
                self.assertPressure(self.vessel.get_pressure(), AMBIENT_PSI)

    def test_kick_outside_band(self):
        for setpoint_psi in (AMBIENT_PSI + 1.001, AMBIENT_PSI - 1.001):
            with self.subTest(setpoint_psi=setpoint_psi):
                self.vessel = PressureVessel()
                self.pc     = make_controller(self.vessel)
                self.pc.set_setpoint(setpoint_psi)
                self.assertTrue(self.pc.poll())
                self.assertPressure(self.vessel.get_pressure(), setpoint_psi)

    def test_control_width(self):
        self.pc = make_controller(self.vessel, control_width_psi=5)
        self.pc.set_setpoint(AMBIENT_PSI + 4.9)
        self.assertFalse(self.pc.poll())
        self.pc.set_setpoint(AMBIENT_PSI + 5.1)
        self.assertTrue(self.pc.poll())
        self.assertPressure(self.vessel.get_pressure(), AMBIENT_PSI + 5.1)

    def test_measure_mode_lets_pressure_float(self):
        self.pc.enter_measure_mode()
        self.pc.set_setpoint(10000)
        self.assertFalse(self.pc.poll())
        self.vessel.step_pressure(100)
        self.assertEqual(self.run_for(600), [])
        # Two 99% decay times: 0.01**2 of the 0.1 PSI decay remains.
        self.assertPressure(self.vessel.get_pressure(),
                            AMBIENT_PSI + 99.9 + 0.1 * 0.01**2)

        self.pc.enter_control_mode()
        self.assertTrue(self.pc.poll())
        self.assertPressure(self.vessel.get_pressure(), 10000)

    def test_settles_after_step_up(self):
        self.assertSettles(10000)

    def test_settles_after_step_down(self):
        self.assertSettles(10000)
        self.assertSettles(AMBIENT_PSI)
