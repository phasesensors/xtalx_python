# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import threading

from xtalx.p_sensor.fake_sensor import AMBIENT_PSI


class PressureController:
    '''
    Simulates a simple pressure controller attached to a PressureVessel.

    The controller is either in control mode or in measure mode.  In
    control mode, whenever the vessel's pressure is found outside the
    control band, setpoint_psi +/- control_width_psi, the controller steps
    the vessel's pressure back to exactly the setpoint.  Each step leaves
    the vessel's equilibrium a little closer to the setpoint, so the
    controller kicks the pressure often at first, then less and less often,
    and stops once the equilibrium lies inside the control band.  In
    measure mode the controller leaves the pressure alone, though the
    setpoint can still be changed for when control mode resumes.

    The controller has no thread of its own: it checks the pressure, and
    steps it if needed, each time poll() is called, so the caller should
    call poll() regularly (e.g. several times per second).

    The controller starts in control mode with its setpoint at AMBIENT_PSI.
    '''
    def __init__(self, vessel, control_width_psi=1.0):
        self.vessel            = vessel
        self.control_width_psi = control_width_psi
        self.lock              = threading.Lock()
        self.setpoint_psi      = AMBIENT_PSI
        self.control_mode      = True

    def set_setpoint(self, setpoint_psi):
        '''
        Sets the setpoint, in PSI, in either mode.
        '''
        with self.lock:
            self.setpoint_psi = setpoint_psi

    def enter_control_mode(self):
        '''
        Starts controlling the pressure from the next poll().
        '''
        with self.lock:
            self.control_mode = True

    def enter_measure_mode(self):
        '''
        Stops controlling the pressure, letting it float.
        '''
        with self.lock:
            self.control_mode = False

    def poll(self):
        '''
        In control mode, steps the vessel's pressure to the setpoint if it is
        outside the control band.  Returns True if the pressure was stepped.
        '''
        with self.lock:
            if not self.control_mode:
                return False

            p = self.vessel.get_pressure()
            if abs(p - self.setpoint_psi) <= self.control_width_psi:
                return False

            self.vessel.step_pressure(self.setpoint_psi - p)
            return True
