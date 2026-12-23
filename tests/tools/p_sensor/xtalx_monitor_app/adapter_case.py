# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from .test_model import wait_for


class AdapterTestCase(unittest.TestCase):
    '''
    What the tests of sensors on each kind of adapter share.  setUp() in a
    subclass makes the Monitor, as monitor.
    '''
    monitor = None

    def start(self):
        '''
        Scans and starts the threads of the adapters found; returns them.
        '''
        self.monitor.scan_usb()
        self.assertEqual(self.monitor.attach_found(), [])
        return list(self.monitor.adapters.values())

    def start_one(self):
        '''
        Scans and starts the one adapter found; returns its thread.
        '''
        threads = self.start()
        self.assertEqual(len(threads), 1)
        return threads[0]

    def wait_event(self, kind):
        '''
        Waits for an adapter event of the given kind and returns it.
        '''
        events = []

        def got():
            events.extend(self.monitor.poll_adapter_events())
            return any(e[0] == kind for e in events)
        wait_for(got)
        return next(e for e in events if e[0] == kind)

    def samples(self, entry):
        entry.drain()
        return [s for s in entry.history if not s.is_gap()]
