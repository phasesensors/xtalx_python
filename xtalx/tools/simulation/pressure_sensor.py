# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
from xtalx.p_sensor.fake_sensor import AMBIENT_C, FakeSensor


class PressureSensor(FakeSensor):
    '''
    Simulated pressure sensor connected to a PressureVessel.  Each
    measurement reads the vessel's current pressure, at AMBIENT_C for now,
    and adds the sensor's simulated error and noise; readings beyond the
    sensor's calibration are reported as out of range (see FakeSensor and
    Measurement).  Several sensors can share one vessel.

    Unlike StaticFakeSensor, it keeps no crystal frequencies of its own and
    needs no lock, since PressureVessel is already safe to read from any
    thread.  The other arguments are as for FakeSensor.
    '''
    def __init__(self, serial_num, t_poly, p_poly, vessel, **kwargs):
        super().__init__(serial_num, t_poly, p_poly, **kwargs)
        self.vessel = vessel

    def read_measurement(self):
        return self.get_perturbed_measurement(AMBIENT_C,
                                              self.vessel.get_pressure())
