# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import struct
import time
from unittest import mock

import usb.core

from xtalx.p_sensor.cal_page import CalPage
from xtalx.tools.modbus import (BadCRCException, Bus,
                                ResponseTimeoutException)
from xtalx.tools.p_sensor.xtalx_monitor_app import readers
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (KIND_XHTISM,
                                                          Monitor)
from xtalx.tools.p_sensor.xtalx_monitor_app.readers import SensorStalled
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_extensions import (
    FILTER_COEFS, XhtismExtension)
from xtalx.tools.p_sensor.xtalx_monitor_app.usb_devices import (USB_MBA,
                                                                usb_kind)

from .adapter_case import AdapterTestCase
from .test_model import ListRecorder, wait_for
from .test_xti import FakeUsbDev, LevelExtension, quiet


POLL_SECS  = 0.02
STALL_SECS = 0.3

SLAVE_ADDR = 0x80
SHA1       = b'798af430' * 5


class FakeSensor:
    '''
    The registers of an XHTIS-2 with no calibration, for the real driver to
    read.  Each read of the frequencies gives a pressure frequency 1 Hz
    higher.  The test can make the next noise transactions fail with a bad
    CRC, or make it silent, answering nothing.
    '''
    def __init__(self, serial='XHTIS-2-1'):
        self.serial = serial
        self.noise  = 0
        self.silent = False
        self.reads  = 0
        self.no_coefs = False

    def answer(self, data):
        if self.silent:
            raise ResponseTimeoutException(b'')
        if self.noise:
            self.noise -= 1
            raise BadCRCException(b'', None)
        if data[0] == 0x2B:
            objs = (b'Phase', self.serial.encode(), b'0.9.7')
            return data[:3] + bytes([1, 0, 0, len(objs)]) + b''.join(
                bytes([i, len(v)]) + v for i, v in enumerate(objs))
        assert data[0] == 0x03
        address, nregs = struct.unpack('>HH', data[1:])
        return bytes([0x03, 2 * nregs]) + self.registers(address, 2 * nregs)

    def registers(self, address, n):
        if address == 0x0000:
            self.reads += 1
            return struct.pack('<dd', 262000, 50000 + self.reads)
        if address == 0x1000:
            return SHA1.ljust(n)
        if address == 0x1002:
            if self.no_coefs:
                raise BadCRCException(b'', None)
            return bytes([9, 10])
        offset = 2 * (address - 0x2000)
        return CalPage().pack()[offset:offset + n]


class FakeMba(Bus):
    '''
    Stands in for an MBA with sensor, a FakeSensor or None, on its
    terminals.  Records VEXT changes, and when each transaction was made,
    and fails with a USB error once failed is set.
    '''
    def __init__(self, usb_dev, sensor):
        super().__init__()
        self.usb_dev    = usb_dev
        self.serial_num = usb_dev.serial_number
        self.sensor     = sensor
        self.vext       = []
        self.xacts      = []
        self.failed     = False

    def check(self):
        if self.failed:
            raise usb.core.USBError('Other error', -99, None)

    def set_vext(self, enabled):
        self.check()
        self.vext.append(enabled)

    def transact(self, addr, data, response_time_ms, nbytes=None):
        self.check()
        assert addr == SLAVE_ADDR
        self.xacts.append(time.monotonic())
        if self.sensor is None or not self.vext or not self.vext[-1]:
            raise ResponseTimeoutException(b'')
        return bytes([addr]) + self.sensor.answer(data) + bytes(2)


class TestMba(AdapterTestCase):
    def setUp(self):
        for name, value in (('VEXT_SETTLE_SECS', 0.01),
                            ('SENSOR_RETRY_SECS', 0.02),
                            ('XHTISM_POLL_SECS', POLL_SECS),
                            ('XHTISM_STALL_SECS', STALL_SECS)):
            p = mock.patch.object(readers, name, value)
            p.start()
            self.addCleanup(p.stop)

        self.bus      = []
        self.sensor   = FakeSensor()
        self.disposed = []
        self.recorder = ListRecorder()
        self.monitor  = Monitor(
            find_usb=lambda: list(self.bus),
            make_mba=lambda dev: FakeMba(dev, self.sensor),
            claim=lambda dev: None, dispose=self.disposed.append,
            recorders=[self.recorder], extensions=[XhtismExtension()])
        self.addCleanup(self.monitor.shutdown)

    def plug_mba(self, address=5):
        dev = FakeUsbDev('MBA-2-1', address, bDeviceSubClass=0x0C)
        self.bus.append(dev)
        return dev

    def attach(self):
        self.plug_mba()
        self.start()
        _, entry, is_new = self.wait_event('attached')
        self.assertTrue(is_new)
        wait_for(lambda: len(self.samples(entry)) >= 3)
        return entry

    def test_identified_without_strings(self):
        dev = FakeUsbDev('MBA-2-1', 5, bDeviceSubClass=0x0C)
        self.assertEqual(usb_kind(dev), USB_MBA)
        self.assertEqual(dev.string_reads, 0)

    def test_attached_and_read(self):
        entry = self.attach()
        t     = entry.thread
        self.assertEqual((entry.name, entry.kind, entry.adapter),
                         ('XHTIS-2-1', KIND_XHTISM, 'MBA-2-1'))
        self.assertIs(t, self.monitor.adapters['MBA-2-1'])
        self.assertEqual(t.adapter.vext, [True])
        self.assertEqual(entry.sensor.git_sha1, SHA1.decode())
        self.assertEqual(entry.setting_values(), {FILTER_COEFS: (9, 10)})
        ss = self.samples(entry)
        self.assertEqual([s.pressure_freq for s in ss],
                         [50001 + i for i in range(len(ss))])
        self.assertEqual(ss[0].temp_freq, 262000)

        # It has no calibration.
        self.assertEqual(entry.uncalibrated, {'pressure_psi', 'temp_c'})

    def test_recorded(self):
        self.attach()
        name, point = self.recorder.records[0]
        self.assertEqual(name, 'XHTIS-2-1')
        self.assertEqual(
            {k: v for k, v in point.items() if v is not None},
            {'time_ns': point['time_ns'], 'pressure_freq_hz': 50001,
             'temp_freq_hz': 262000})

    def test_poll_rate(self):
        entry = self.attach()
        xacts = entry.thread.adapter.xacts
        n     = len(xacts)
        wait_for(lambda: len(xacts) >= n + 21)
        period = (xacts[n + 20] - xacts[n]) / 20
        self.assertGreater(period, POLL_SECS * 0.95)
        self.assertLess(period, POLL_SECS * 1.5)

    def test_extra_settings(self):
        ext   = LevelExtension()
        self.monitor.extensions.append(ext)
        entry = self.attach()
        self.assertEqual(entry.setting_values()['level'], 1)
        entry.change_value('level', 2)
        wait_for(lambda: ext.sent)
        self.assertEqual(ext.sent, [('XHTIS-2-1', 2, entry.thread)])

        # An error changing one doesn't lose the sensor.
        ext.error = BadCRCException(b'', None)
        with quiet() as err:
            entry.change_value('level', 3)
            wait_for(lambda: entry.setting_values()['level'] == 2)
            wait_for(err.getvalue)
        self.assertIn('setting level to 3 failed', err.getvalue())
        self.assertTrue(entry.connected)

    def test_discard_after_attaching(self):
        self.monitor.set_discard_secs(5)
        self.plug_mba()
        self.start()
        _, entry, _ = self.wait_event('attached')
        self.assertGreater(entry.discard_until, time.monotonic() + 4)

    def test_noise_tolerated(self):
        entry = self.attach()
        n     = len(self.samples(entry))
        self.sensor.noise = 5
        wait_for(lambda: len(self.samples(entry)) >= n + 3)
        self.assertEqual(entry.thread.noise_errors, 5)
        self.assertTrue(entry.connected)
        self.assertEqual(self.monitor.poll_adapter_events(), [])

    def test_read_without_filter_coefs(self):
        self.sensor.no_coefs = True
        with quiet() as err:
            entry = self.attach()
        self.assertEqual(entry.setting_values(), {})
        self.assertIn('XHTIS-2-1: reading its settings failed: ',
                      err.getvalue())

    def test_no_sensor_retried(self):
        # Quietly, until one is wired up.
        sensor, self.sensor = self.sensor, None
        self.plug_mba()
        with quiet() as err:
            t = self.start_one()
            wait_for(lambda: len(t.adapter.xacts) >= 3)
            self.assertEqual(self.monitor.poll_adapter_events(), [])
        self.assertEqual(err.getvalue(), '')
        t.adapter.sensor = sensor
        _, entry, _ = self.wait_event('attached')
        self.assertEqual(entry.name, 'XHTIS-2-1')

    def test_open_errors_reported_once_and_retried(self):
        self.sensor.noise = 3
        self.plug_mba()
        with quiet() as err:
            self.start()
            self.wait_event('attached')
        self.assertEqual(len(err.getvalue().splitlines()), 1)
        self.assertTrue(err.getvalue().startswith('MBA-2-1: no sensor: '))

    def test_silent_sensor_lost_then_reconnects(self):
        entry = self.attach()
        t     = entry.thread
        with quiet() as err:
            self.sensor.silent = True
            _, lost = self.wait_event('lost')
        self.assertIs(lost, entry)
        self.assertIsInstance(entry.error, SensorStalled)
        self.assertEqual(err.getvalue(), 'XHTIS-2-1 lost: No reading for 0.3 '
                                         'seconds.\n')
        self.assertFalse(entry.connected)
        entry.drain()
        self.assertTrue(entry.latest().is_gap())
        self.sensor.silent = False
        self.assertEqual(self.wait_event('attached')[1:], (entry, False))
        self.assertIs(entry.thread, t)

    def test_mba_departs(self):
        entry = self.attach()
        t     = entry.thread
        dev   = t.adapter.usb_dev
        with quiet() as err:
            t.adapter.failed = True
            wait_for(lambda: not t.is_alive())
        self.assertEqual(err.getvalue(),
                         'MBA-2-1 departed: [Errno None] Other error\n')
        self.assertEqual(self.monitor.poll_departures(), [entry])
        self.assertFalse(entry.connected)
        self.assertEqual(self.monitor.claimed, {})
        self.assertEqual(self.disposed, [dev])

        # It comes back, with the same sensor.
        self.bus.remove(dev)
        self.plug_mba(address=9)
        self.start()
        self.assertEqual(self.wait_event('attached')[1:], (entry, False))

    def test_running_sensor_cannot_be_disconnected(self):
        entry = self.attach()
        self.assertIsNone(self.monitor.minus_action(entry))
        with self.assertRaises(ValueError):
            self.monitor.disconnect(entry)

    def test_shutdown_while_reading(self):
        entry = self.attach()
        t     = entry.thread
        self.monitor.shutdown()
        self.assertFalse(t.is_alive())
        self.assertIsNone(t.error)
        self.assertFalse(entry.connected)
