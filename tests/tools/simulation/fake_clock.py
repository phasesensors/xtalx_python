# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
from unittest import mock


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


def install_fake_clock(testcase, t=1000.0):
    '''
    Patches a FakeClock starting at time t into pressure_vessel for the rest
    of the test and returns it.
    '''
    clock   = FakeClock(t)
    patcher = mock.patch('xtalx.tools.simulation.pressure_vessel.time',
                         clock)
    patcher.start()
    testcase.addCleanup(patcher.stop)
    return clock
