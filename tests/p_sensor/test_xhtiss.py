# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest
from unittest import mock

import usb.core

from xtalx.p_sensor import xhtiss, xhtiss_091, xhtiss_092
from xtalx.p_sensor.xhtiss import XHTISSProber


NOP       = b'\x34\x00\x00' + bytes([xhtiss_092.crc8(b'\x34\x00\x00')])
STICKY    = b'\x00\x00'
DEAD      = b'????'
RSP_091   = b'\xAA\xBB??'
RSP_092   = b'\xAA\x00\x34' + bytes([xhtiss_092.crc8(b'\xAA\x00\x34')])
EMPTY     = b'\xFF\xFF\xFF\xFF'
OK_STATUS = b'\xAA\x00'


class ScriptedBus:
    '''
    A bus that answers each transaction with the next of a list of
    responses (raising it instead, if it is an exception) and records what
    was sent.
    '''
    def __init__(self, *responses):
        self.responses = list(responses)
        self.sent      = []

    def transact(self, data):
        self.sent.append(bytes(data))
        rsp = self.responses.pop(0)
        if isinstance(rsp, Exception):
            raise rsp
        return rsp


class FakeComms092:
    '''
    Stands in for xhtiss_092.Comms, whose constructor synchronizes with the
    sensor over the bus.
    '''
    def __init__(self, bus):
        self.bus = bus


def use_fake_comms_092(test):
    p = mock.patch.object(xhtiss_092, 'Comms', FakeComms092)
    p.start()
    test.addCleanup(p.stop)


class TestXHTISSProber(unittest.TestCase):
    def setUp(self):
        use_fake_comms_092(self)

    def probe(self, *responses):
        '''
        Probes once on a bus answering with responses, which the probe must
        use up exactly; returns the probe's result and the bus.
        '''
        bus = ScriptedBus(*responses)
        comms = XHTISSProber(bus).probe()
        self.assertEqual(bus.responses, [])
        return comms, bus

    def test_finds_092_firmware(self):
        comms, bus = self.probe(RSP_092, OK_STATUS)
        self.assertIsInstance(comms, FakeComms092)
        self.assertIs(comms.bus, bus)
        self.assertEqual(bus.sent, [NOP, STICKY])

    def test_finds_091_firmware(self):
        comms, bus = self.probe(RSP_091)
        self.assertIsInstance(comms, xhtiss_091.Comms)
        self.assertIs(comms.bus, bus)
        self.assertEqual(bus.sent, [NOP])

    def test_092_comms_failure_gives_none(self):
        # Noise can make the 0.9.2 comms' startup handshake fail in many
        # ways, even with a USB error (which the next probe will see again
        # if the SPIA has gone); the probe then logs it and finds nothing.
        for e in (xhtiss_092.ProtocolError(b'', b''),
                  xhtiss_092.RXChecksumError(b'', b'', 0),
                  AssertionError(), Exception('Unexpected'),
                  usb.core.USBError('Pipe error', -9, None)):
            with self.subTest(e=e):
                with mock.patch.object(xhtiss_092, 'Comms', side_effect=e):
                    with self.assertLogs(level='INFO'):
                        comms, _ = self.probe(RSP_092, OK_STATUS)
                self.assertIsNone(comms)

    def test_bad_responses_give_none(self):
        bad_csum = RSP_092[:3] + bytes([RSP_092[3] ^ 1])
        for responses in ((EMPTY,), (bytes(4),), (bad_csum,),
                          (RSP_092, b'\xAA\x01'), (RSP_092, b'\xFF\xFF')):
            with self.subTest(responses=responses):
                with self.assertLogs(level='INFO'):
                    comms, _ = self.probe(*responses)
                self.assertIsNone(comms)

    def test_one_dead_response_gives_none(self):
        with self.assertNoLogs(level='INFO'):
            comms, _ = self.probe(DEAD)
        self.assertIsNone(comms)

    def test_usb_errors_raised(self):
        e = usb.core.USBError('Pipe error', -9, None)
        for responses in ((e,), (RSP_092, e)):
            with self.subTest(responses=responses):
                with self.assertRaises(usb.core.USBError):
                    self.probe(*responses)

    def probe_dead(self, prober, n):
        '''
        Queues n '????' responses and makes all but the last of the n probes,
        checking that each returns None and counts up dead_fw_attempts.  The
        caller makes the last probe.
        '''
        prober.bus.responses.extend([DEAD] * n)
        for _ in range(n - 1):
            n0 = prober.dead_fw_attempts
            self.assertIsNone(prober.probe())
            self.assertEqual(prober.dead_fw_attempts, n0 + 1)

    def test_dead_firmware_raises_every_ten_logs_once(self):
        prober = XHTISSProber(ScriptedBus())
        self.probe_dead(prober, 10)
        with self.assertLogs(level='INFO') as cm:
            with self.assertRaises(xhtiss_091.DeadFirmwareException):
                prober.probe()
        self.assertEqual(len(cm.output), 1)
        self.assertIn('0.9.1 firmware likely dead', cm.output[0])
        self.assertEqual(prober.dead_fw_attempts, 10)

        for count in (20, 30):
            self.probe_dead(prober, 10)
            with self.assertNoLogs(level='INFO'):
                with self.assertRaises(xhtiss_091.DeadFirmwareException):
                    prober.probe()
            self.assertEqual(prober.dead_fw_attempts, count)

    def test_other_response_resets_dead_count(self):
        # Any other response ends a run of '????'; the next run of ten
        # raises and logs again.
        prober = XHTISSProber(ScriptedBus())
        self.probe_dead(prober, 10)
        with self.assertRaises(xhtiss_091.DeadFirmwareException):
            prober.probe()

        for rsp in (EMPTY, RSP_091):
            with self.subTest(rsp=rsp):
                prober.bus.responses.extend([DEAD] * 6 + [rsp])
                for _ in range(6):
                    self.assertIsNone(prober.probe())
                self.assertGreater(prober.dead_fw_attempts, 0)
                with mock.patch.object(xhtiss.logging, 'info'):
                    prober.probe()
                self.assertEqual(prober.dead_fw_attempts, 0)

        self.probe_dead(prober, 10)
        with self.assertLogs(level='INFO') as cm:
            with self.assertRaises(xhtiss_091.DeadFirmwareException):
                prober.probe()
        self.assertIn('0.9.1 firmware likely dead', cm.output[0])


def unstarted_comms_092(bus):
    '''
    Returns an xhtiss_092.Comms on bus, without starting it.
    '''
    comms = xhtiss_092.Comms.__new__(xhtiss_092.Comms)
    comms.bus = bus
    return comms


class TestComms092Synchronize(unittest.TestCase):
    def synchronize(self, *responses):
        '''
        Synchronizes with a bus answering with responses, which it must use
        up exactly; returns the bus.
        '''
        bus = ScriptedBus(*responses)
        unstarted_comms_092(bus)._synchronize()
        self.assertEqual(bus.responses, [])
        return bus

    def test_synchronizes(self):
        bus = self.synchronize(RSP_092, OK_STATUS)
        self.assertEqual(bus.sent, [NOP, STICKY])

    def test_synchronizes_on_third_attempt(self):
        bus = self.synchronize(EMPTY, RSP_092, b'\xAA\x01', RSP_092,
                               OK_STATUS)
        self.assertEqual(bus.sent, [NOP, NOP, STICKY, NOP, STICKY])

    def test_older_firmware_unsupported(self):
        bus = ScriptedBus(EMPTY, RSP_091)
        with self.assertRaises(xhtiss_092.UnsupportedFirmwareException):
            unstarted_comms_092(bus)._synchronize()
        self.assertEqual(bus.sent, [NOP, NOP])

    def test_gives_up_after_three_attempts(self):
        # A fourth attempt would succeed, but isn't made.
        bad_csum = RSP_092[:3] + bytes([RSP_092[3] ^ 1])
        for responses in ([EMPTY] * 3,
                          [RSP_092, b'\xAA\x01'] * 3,
                          [bad_csum, EMPTY, RSP_092, b'\xFF\xFF']):
            with self.subTest(responses=responses):
                bus = ScriptedBus(*responses, RSP_092, OK_STATUS)
                with self.assertRaises(
                        xhtiss_092.SynchronizeFailedException):
                    unstarted_comms_092(bus)._synchronize()
                self.assertEqual(bus.responses, [RSP_092, OK_STATUS])


class TestComms092Start(unittest.TestCase):
    # Starting the comms synchronizes, then sends a NOP with a bad checksum,
    # which the sensor should flag in its sticky status, then a good NOP,
    # which should clear it.
    NOP_BAD_CSUM = NOP[:3] + bytes([NOP[3] + 1])
    BAD_CSUM     = b'\xAA\x02'
    SYNCHRONIZE  = (RSP_092, OK_STATUS)

    def start(self, *responses):
        '''
        Starts comms on a bus answering with responses, which they must use
        up exactly; returns the comms.
        '''
        bus = ScriptedBus(*responses)
        comms = xhtiss_092.Comms(bus)
        self.assertEqual(bus.responses, [])
        return comms

    def test_starts(self):
        comms = self.start(*self.SYNCHRONIZE, RSP_092, self.BAD_CSUM,
                           RSP_092, OK_STATUS)
        self.assertEqual(comms.bus.sent, [NOP, STICKY, self.NOP_BAD_CSUM,
                                          STICKY, NOP, STICKY])

    def test_checksum_test_failures(self):
        for responses, cause in (
                ((RSP_092, OK_STATUS), None),
                ((RSP_092, self.BAD_CSUM, EMPTY), xhtiss_092.ProtocolError),
                ((RSP_092, self.BAD_CSUM, RSP_092, self.BAD_CSUM), None)):
            with self.subTest(responses=responses):
                with self.assertRaises(
                        xhtiss_092.ChecksumTestFailedException) as cm:
                    self.start(*self.SYNCHRONIZE, *responses)
                if cause is None:
                    self.assertIsNone(cm.exception.__cause__)
                else:
                    self.assertIsInstance(cm.exception.__cause__, cause)


class TestProbeBus(unittest.TestCase):
    def setUp(self):
        use_fake_comms_092(self)
        sleep = mock.patch.object(xhtiss.time, 'sleep')
        self.sleep = sleep.start()
        self.addCleanup(sleep.stop)
        # The XHTISS that probe_bus() opens would read its IDs and
        # calibration from the sensor, so its constructor is a stand-in.
        init = mock.patch.object(xhtiss.XHTISS, '__init__', autospec=True,
                                 return_value=None)
        self.init = init.start()
        self.addCleanup(init.stop)

    def assertOpened(self, x, bus, comms_type):
        '''
        Checks that x is the XHTISS that probe_bus() opened, on bus with
        comms of comms_type.
        '''
        self.assertIsInstance(x, xhtiss.XHTISS)
        (opened, opened_bus, comms), _ = self.init.call_args
        self.assertIs(opened, x)
        self.assertIs(opened_bus, bus)
        self.assertIsInstance(comms, comms_type)

    def test_waits_between_failed_probes(self):
        bus = ScriptedBus(EMPTY, EMPTY, RSP_092, OK_STATUS)
        with self.assertLogs(level='INFO'):
            x = xhtiss.XHTISS.probe_bus(bus, retry_interval_secs=0.5)
        self.assertEqual(self.sleep.call_args_list, [mock.call(0.5)] * 2)
        self.assertOpened(x, bus, FakeComms092)

    def test_retries_dead_responses_at_once(self):
        bus = ScriptedBus(EMPTY, DEAD, DEAD, RSP_091)
        with self.assertLogs(level='INFO'):
            x = xhtiss.XHTISS.probe_bus(bus)
        self.assertEqual(self.sleep.call_args_list, [mock.call(1)])
        self.assertOpened(x, bus, xhtiss_091.Comms)

    def test_dead_firmware_raises(self):
        bus = ScriptedBus(*[DEAD] * 10)
        with self.assertLogs(level='INFO'):
            with self.assertRaises(xhtiss_091.DeadFirmwareException):
                xhtiss.XHTISS.probe_bus(bus)
        self.sleep.assert_not_called()
        self.assertEqual(len(bus.sent), 10)
        self.init.assert_not_called()

    @unittest.expectedFailure
    def test_opens_the_class_called_on(self):
        # Called through a subclass, probe_bus() should open that subclass,
        # so that what it returns has the subclass's methods.
        class SubXHTISS(xhtiss.XHTISS):
            pass

        bus = ScriptedBus(RSP_091)
        x = SubXHTISS.probe_bus(bus)
        self.assertIsInstance(x, SubXHTISS)
        self.assertOpened(x, bus, xhtiss_091.Comms)
