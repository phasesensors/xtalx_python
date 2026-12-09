# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import threading
import time

from xtalx.p_sensor.fake_sensor import AMBIENT_PSI


class PressureVessel:
    '''
    Simulates a fluid-filled pressure vessel, such as sensors connected to a
    pressure-control system with high-pressure tubing full of fill oil.

    The fill oil is mostly incompressible, but a little air is always trapped
    in the system.  After a pressure rise the air slowly dissolves into the
    oil, taking up less volume, so the pressure falls; after a pressure drop
    dissolved air slowly comes back out of the oil, so the pressure rises.
    Either way the pressure decays exponentially from p0, its value at time
    t0 just after the step, towards an equilibrium pressure p_inf:

        p(t) = p_inf + (p0 - p_inf) * exp(-k * (t - t0))

    where k is chosen so that the pressure has covered 99% of the way from
    p0 to p_inf after decay_99_secs seconds (default 5 minutes, shorter than
    a real system takes, so realtime simulations show the effect quickly).
    Times come from the monotonic clock, so wall-clock adjustments (NTP and
    so on) don't distort the decay.  Thermal effects are ignored.

    The vessel starts in equilibrium at pressure_psi.  See step_pressure()
    for how a pressure step moves p0 and p_inf.
    '''
    # Fraction of a pressure step that remains once the vessel reaches
    # equilibrium again.
    STEP_EQUILIBRIUM_FRACTION = 0.999

    def __init__(self, decay_99_secs=300, pressure_psi=AMBIENT_PSI):
        self.k     = math.log(100) / decay_99_secs
        self.lock  = threading.Lock()
        self.p0    = pressure_psi
        self.p_inf = pressure_psi
        self.t0    = time.monotonic()

    def _pressure_at(self, t):
        return self.p_inf + (self.p0 - self.p_inf) * math.exp(
            -self.k * (t - self.t0))

    def get_pressure(self):
        '''
        Returns the vessel's current pressure in PSI.
        '''
        with self.lock:
            return self._pressure_at(time.monotonic())

    def step_pressure(self, delta_psi):
        '''
        Steps the pressure by delta_psi PSI, as a pressure controller would.
        The pressure changes by delta_psi at once, then decays towards an
        equilibrium that has moved by only STEP_EQUILIBRIUM_FRACTION of the
        step.  For example, stepping from 13.5 PSI in equilibrium to 10000
        PSI moves the equilibrium to about 9990 PSI; once the vessel has
        settled there, stepping back down to 13.5 PSI moves it to about
        23.5 PSI.
        '''
        with self.lock:
            t           = time.monotonic()
            self.p0     = self._pressure_at(t) + delta_psi
            self.p_inf += delta_psi * self.STEP_EQUILIBRIUM_FRACTION
            self.t0     = t
