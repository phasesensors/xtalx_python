# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import threading

from xtalx.p_sensor.fake_sensor import AMBIENT_PSI


class PressureController:
    '''
    Simulates a simple pressure controller attached to a PressureVessel.

    Like a real controller, it measures the pressure with its own sensor,
    normally a PressureSensor connected to the same vessel, so the sensor's
    simulated error and noise affect how it controls.  The caller creates
    the sensor, so it can choose the sensor's parameters and read the
    sensor itself too, e.g. for display.

    The controller is either in control mode or in measure mode.  In
    control mode, whenever the measured pressure is outside the control
    band, setpoint_psi +/- control_width_psi, the controller steps the
    vessel's pressure by the difference between the setpoint and the
    measured pressure, bringing the measured pressure back to the setpoint.
    Each step leaves the vessel's equilibrium a little closer to the
    setpoint, so the controller kicks the pressure often at first, then less
    and less often, and stops once the equilibrium lies inside the control
    band.  Setting the setpoint always kicks the pressure to it, even if the
    measured pressure is already inside the new control band.  If the
    sensor's reading is out of range, the controller can't tell where the
    pressure is and leaves it alone.  In measure mode the controller leaves
    the pressure alone, though the setpoint can still be changed for when
    control mode resumes.

    The controller has no thread of its own: it reads its sensor, and steps
    the pressure if needed, each time poll() is called, so the caller should
    call poll() regularly (e.g. several times per second).  The kick for a
    new setpoint also happens in the next poll(), so the sensor is only read
    from the thread that polls.

    The controller starts in control mode with its setpoint at AMBIENT_PSI.
    '''
    def __init__(self, vessel, sensor, control_width_psi=1.0):
        self.vessel            = vessel
        self.sensor            = sensor
        self.control_width_psi = control_width_psi
        self.lock              = threading.Lock()
        self.setpoint_psi      = AMBIENT_PSI
        self.control_mode      = True
        self.kick_pending      = False

    def set_setpoint(self, setpoint_psi):
        '''
        Sets the setpoint, in PSI, in either mode.  The next poll() in
        control mode kicks the pressure to it, wherever the pressure is.
        '''
        with self.lock:
            self.setpoint_psi = setpoint_psi
            self.kick_pending = True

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
        In control mode, reads the sensor and, if the measured pressure is
        outside the control band or the setpoint has been set since the
        last kick, steps the vessel's pressure so that the measured pressure
        returns to the setpoint.  Returns True if the pressure was stepped.
        '''
        with self.lock:
            if not self.control_mode:
                return False

            p = self.sensor.read_measurement().pressure_psi
            if p is None:
                return False
            if (not self.kick_pending and
                    abs(p - self.setpoint_psi) <= self.control_width_psi):
                return False

            self.vessel.step_pressure(self.setpoint_psi - p)
            self.kick_pending = False
            return True
