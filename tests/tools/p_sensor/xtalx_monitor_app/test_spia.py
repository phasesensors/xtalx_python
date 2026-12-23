# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import errno
import time
from unittest import mock

import usb.core

from xtalx.p_sensor import xhtiss_091, xhtiss_092
from xtalx.p_sensor.exception import XtalXException
from xtalx.p_sensor.xhtiss_092 import RXChecksumError
from xtalx.tools.p_sensor.xtalx_monitor_app import readers
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (KIND_XHTISS,
                                                          Monitor)
from xtalx.tools.p_sensor.xtalx_monitor_app.readers import SensorStalled
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_extensions import (
    FILTER_COEFS, XhtissExtension)
from xtalx.tools.p_sensor.xtalx_monitor_app.usb_devices import (USB_SPIA,
                                                                usb_kind)

from .adapter_case import AdapterTestCase
from .test_model import wait_for
from .test_xti import FakeUsbDev, LevelExtension, quiet


SAMPLE_MS = 40

# The probe an XHTISSProber sends, and the answers a fake SPIA gives it:
# from empty terminals, from crashed 0.9.1 firmware, and from a working
# sensor (as 0.9.1 firmware, whose comms need no handshake).
PROBE     = b'\x34\x00\x00' + bytes([xhtiss_092.crc8(b'\x34\x00\x00')])
NO_SENSOR = b'\xFF\xFF\xFF\xFF'
DEAD_FW   = b'????'
SENSOR    = b'\xAA\xBB??'


class Wiring:
    '''
    What is wired to a fake SPIA's terminals: an XHTISS with serial number
    serial (or nothing, if None) taking a reading every sample_ms.  The test
    can make opening it fail, make reads fail, inject noise errors, or make
    it stall (keep returning its last reading as it ages).  A sensor with
    dead set has crashed and answers probes with '????'; if revives is set
    too, switching off its power restarts it.  probes counts the probes
    made for it, and opened the times it has been opened.
    '''
    def __init__(self, serial='XHTISS-2-1', sample_ms=SAMPLE_MS):
        self.serial     = serial
        self.sample_ms  = sample_ms
        self.open_error = None
        self.read_error = None
        self.noise      = 0
        self.stall      = False
        self.dead       = False
        self.revives    = False
        self.frozen     = None
        self.t0         = time.monotonic()
        self.probes     = 0
        self.opened     = 0

    def reading(self):
        '''
        Returns (index, age_ms) of the sensor's latest reading.
        '''
        period  = self.sample_ms / 1000
        elapsed = time.monotonic() - self.t0
        n       = int(elapsed // period)
        if self.stall:
            if self.frozen is None:
                self.frozen = n
            n = self.frozen
        else:
            self.frozen = None
        return n, int((elapsed - n * period) * 1000)


class FakeSpia:
    '''
    Stands in for a SPIA with wiring on its terminals: records VEXT changes
    (and how many probes had been made at each), answers probes as the
    wiring says and other transactions with zeros, and fails with a USB
    error once failed is set.
    '''
    def __init__(self, usb_dev, wiring):
        self.usb_dev     = usb_dev
        self.serial_num  = usb_dev.serial_number
        self.wiring      = wiring
        self.vext        = []
        self.vext_probes = []
        self.failed      = False
        self.xacts       = 0

    def check(self):
        if self.failed:
            raise usb.core.USBError('Other error', -99, None)

    def set_vext(self, enabled):
        self.check()
        self.vext.append(enabled)
        self.vext_probes.append(self.wiring.probes)
        if not enabled and self.wiring.revives:
            self.wiring.dead = False

    def transact(self, data):
        self.check()
        self.xacts += 1
        w = self.wiring
        if data != PROBE:
            return bytes(len(data))
        w.probes += 1
        if w.dead:
            return DEAD_FW
        if w.serial is None:
            return NO_SENSOR
        return SENSOR


class FakeMeasurement:
    def __init__(self, n, age_ms):
        self.pressure_psi  = 100 + n
        self.temp_c        = 22
        self.pressure_freq = 50000 + n
        self.temp_freq     = 262000
        self._age_ms       = age_ms


class FakeXhtiss:
    '''
    Stands in for an XHTISS opened on a fake SPIA with the comms a probe
    found, behaving as the SPIA's Wiring says.
    '''
    def __init__(self, bus, comms):
        assert isinstance(comms, xhtiss_091.Comms)
        assert comms.bus is bus
        wiring = bus.wiring
        bus.transact(bytes(24))
        if wiring.open_error is not None:
            raise wiring.open_error
        self.bus        = bus
        self.wiring     = wiring
        self.serial_num = wiring.serial
        wiring.opened += 1

    def get_flash_params(self):
        return 9, 10, self.wiring.sample_ms

    def read_measurement(self):
        self.bus.transact(bytes(35))
        w = self.wiring
        if w.read_error is not None:
            raise w.read_error
        if w.noise:
            w.noise -= 1
            raise RXChecksumError(b'', b'', 0)
        return FakeMeasurement(*w.reading())


class FakeXhtissExtension(XhtissExtension):
    sensor_class = FakeXhtiss


class SpiaTestCase(AdapterTestCase):
    def setUp(self):
        patches = [mock.patch.object(readers, 'VEXT_SETTLE_SECS', 0.01),
                   mock.patch.object(readers, 'SENSOR_RETRY_SECS', 0.02),
                   mock.patch.object(readers, 'POWER_CYCLE_SECS', 0.05),
                   mock.patch.object(readers, 'XHTISS_STALL_SECS', 0.3),
                   mock.patch.object(readers, 'POLL_EARLY_SECS', 0.005)]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)

        self.bus      = []
        self.wirings  = {}
        self.spias    = []
        self.disposed = []
        self.monitor  = Monitor(find_usb=lambda: list(self.bus),
                                make_spia=self.make_spia,
                                make_xhtiss=FakeXhtiss,
                                claim=lambda dev: None,
                                dispose=self.disposed.append,
                                extensions=[FakeXhtissExtension()])
        self.addCleanup(self.monitor.shutdown)

    def make_spia(self, dev):
        spia = FakeSpia(dev, self.wirings[dev.serial_number])
        self.spias.append(spia)
        return spia

    def plug_spia(self, serial='XSPI-2-1', address=5, wiring=None):
        self.wirings.setdefault(serial, wiring or Wiring())
        dev = FakeUsbDev(serial, address, product='SPI Adapter',
                         bDeviceSubClass=0x0D)
        self.bus.append(dev)
        return dev

    def attach(self):
        '''
        Plugs in a SPIA with a sensor, starts it and returns the sensor's
        entry once it is reading.
        '''
        self.plug_spia()
        self.start()
        _, entry, is_new = self.wait_event('attached')
        self.assertTrue(is_new)
        wait_for(lambda: len(self.samples(entry)) >= 3)
        return entry


class TestSpiaScanning(SpiaTestCase):
    def test_spia_identified_without_strings(self):
        dev = FakeUsbDev('XSPI-2-1', 5, bDeviceSubClass=0x0D)
        self.assertEqual(usb_kind(dev), USB_SPIA)
        self.assertEqual(dev.product_reads, 0)

    def test_spia_runs_a_thread_and_powers_its_sensor(self):
        dev = self.plug_spia()
        t = self.start_one()
        self.assertTrue(t.is_alive())
        self.assertIs(t.adapter.usb_dev, dev)
        self.assertEqual(self.monitor.claimed, {'XSPI-2-1': (1, 5)})
        self.assertEqual(self.monitor.entries, [])
        wait_for(lambda: t.adapter.vext)
        self.assertEqual(t.adapter.vext, [True])

    def test_owned_spia_left_untouched(self):
        dev = self.plug_spia()
        self.start()
        reads = dev.string_reads
        self.monitor.scan_usb()
        self.assertEqual(self.monitor.attach_found(), [])
        self.assertEqual(dev.string_reads, reads)
        self.assertEqual(len(self.spias), 1)


class TestXhtissReading(SpiaTestCase):
    def test_sensor_attached_and_read(self):
        entry = self.attach()
        self.assertEqual(entry.name, 'XHTISS-2-1')
        self.assertEqual(entry.kind, KIND_XHTISS)
        self.assertTrue(entry.connected)
        self.assertTrue(entry.is_real)
        self.assertIs(entry.thread, self.monitor.adapters['XSPI-2-1'])
        self.assertEqual(entry.setting_values(), {FILTER_COEFS: (9, 10)})

    def test_extra_settings(self):
        ext   = LevelExtension()
        self.monitor.extensions.append(ext)
        entry = self.attach()
        self.assertEqual(entry.setting_values()['level'], 1)
        entry.change_value('level', 2)
        wait_for(lambda: ext.sent)
        self.assertEqual(ext.sent, [('XHTISS-2-1', 2, entry.thread)])

        # An error changing one doesn't lose the sensor.
        ext.error = RXChecksumError(b'', b'', 0)
        with quiet() as err:
            entry.change_value('level', 3)
            wait_for(lambda: entry.setting_values()['level'] == 2)
            wait_for(err.getvalue)
        self.assertIn('setting level to 3 failed', err.getvalue())
        self.assertTrue(entry.connected)

    def test_discard_after_attaching(self):
        self.monitor.set_discard_secs(5)
        self.plug_spia()
        self.start()
        _, entry, _ = self.wait_event('attached')
        self.assertGreater(entry.discard_until, time.monotonic() + 4)

    def test_adapter_remembered(self):
        # The SPIA's serial number, kept after the sensor is lost.
        entry = self.attach()
        self.assertEqual(entry.adapter, 'XSPI-2-1')
        with quiet():
            self.wirings['XSPI-2-1'].read_error = XtalXException('Unwired')
            self.wait_event('lost')
        self.assertFalse(entry.connected)
        self.assertEqual(entry.adapter, 'XSPI-2-1')

    def test_each_reading_posted_once_when_taken(self):
        entry = self.attach()
        wait_for(lambda: len(self.samples(entry)) >= 8)
        ss = self.samples(entry)
        ns = [round(s.pressure_psi - 100) for s in ss]
        # Every reading once, in order, with none missed.
        self.assertEqual(ns, list(range(ns[0], ns[0] + len(ns))))
        # Stamped with when they were taken: one sample period apart.
        for s0, s1 in zip(ss, ss[1:]):
            self.assertAlmostEqual(s1.t - s0.t, SAMPLE_MS / 1000,
                                   delta=0.006)

    def test_polls_sparingly(self):
        # The reader sleeps until just before each reading is due, so it
        # polls only a few times per reading.
        entry = self.attach()
        spia  = self.spias[0]
        n0, x0 = len(self.samples(entry)), spia.xacts
        wait_for(lambda: len(self.samples(entry)) >= n0 + 10)
        per_reading = (spia.xacts - x0) / (len(self.samples(entry)) - n0)
        self.assertLess(per_reading, 20)

    def test_noise_tolerated(self):
        entry = self.attach()
        t = entry.thread
        self.wirings['XSPI-2-1'].noise = 5
        n = len(self.samples(entry))
        wait_for(lambda: len(self.samples(entry)) >= n + 3)
        self.assertEqual(t.noise_errors, 5)
        self.assertTrue(entry.connected)
        self.assertEqual(self.monitor.poll_adapter_events(), [])

    def test_no_sensor_retried(self):
        # Nothing on the terminals: the SPIA quietly probes once every
        # SENSOR_RETRY_SECS, and attaches the sensor as soon as one is wired
        # up.
        wiring = Wiring(serial=None)
        self.plug_spia(wiring=wiring)
        with quiet() as err:
            t = self.start_one()
            time.sleep(0.2)
            self.assertEqual(self.monitor.poll_adapter_events(), [])
        self.assertEqual(err.getvalue(), '')
        self.assertTrue(t.is_alive())
        self.assertGreaterEqual(wiring.probes, 3)
        self.assertLessEqual(wiring.probes, 11)
        self.wirings['XSPI-2-1'].serial = 'XHTISS-2-7'
        _, entry, _ = self.wait_event('attached')
        self.assertEqual(entry.name, 'XHTISS-2-7')

    def test_open_errors_reported_once_and_retried(self):
        wiring = Wiring()
        wiring.open_error = XtalXException('Invalid ID response')
        self.plug_spia(wiring=wiring)
        with quiet() as err:
            self.start()
            time.sleep(0.15)
            self.assertEqual(self.monitor.poll_adapter_events(), [])
        self.assertEqual(err.getvalue(), 'XSPI-2-1: no sensor: Invalid ID '
                                         'response\n')
        wiring.open_error = None
        self.wait_event('attached')

    def dead_wiring(self, revives=False):
        '''
        Plugs in a SPIA whose sensor's firmware has crashed, waiting
        SENSOR_RETRY_SECS between ordinary probes so long that only probes
        made at once can find it dead; returns its wiring.
        '''
        p = mock.patch.object(readers, 'SENSOR_RETRY_SECS', 10)
        p.start()
        self.addCleanup(p.stop)
        wiring = Wiring()
        wiring.dead    = True
        wiring.revives = revives
        self.plug_spia(wiring=wiring)
        return wiring

    def test_dead_firmware_power_cycled(self):
        # Ten '????' in a row, probed at once, make the prober declare the
        # firmware dead; the sensor's power is switched off and on, and it
        # is probed again, every ten probes.  This is reported only once.
        wiring = self.dead_wiring()
        with quiet() as err:
            t = self.start_one()
            wait_for(lambda: len(t.adapter.vext) >= 5)
            self.assertEqual(self.monitor.poll_adapter_events(), [])
        self.assertEqual(t.adapter.vext[:5], [True, False, True, False, True])
        self.assertEqual(t.adapter.vext_probes[:5], [0, 10, 10, 20, 20])
        self.assertEqual(err.getvalue(), 'XSPI-2-1: no sensor: '
                                         'DeadFirmwareException()\n')
        self.assertEqual(wiring.opened, 0)

    def test_power_cycle_revives_sensor(self):
        wiring = self.dead_wiring(revives=True)
        with quiet() as err:
            t = self.start_one()
            _, entry, _ = self.wait_event('attached')
        self.assertEqual(entry.name, 'XHTISS-2-1')
        self.assertEqual(t.adapter.vext, [True, False, True])
        self.assertEqual(wiring.probes, 11)
        self.assertEqual(err.getvalue(), 'XSPI-2-1: no sensor: '
                                         'DeadFirmwareException()\n')
        wait_for(lambda: len(self.samples(entry)) >= 3)

    def test_sensor_error_loses_sensor_then_retries(self):
        entry  = self.attach()
        t      = entry.thread
        wiring = self.wirings['XSPI-2-1']
        with quiet() as err:
            wiring.read_error = XtalXException('Sensor broke')
            _, lost = self.wait_event('lost')
        self.assertIs(lost, entry)
        self.assertEqual(err.getvalue(), 'XHTISS-2-1 lost: Sensor broke\n')
        self.assertFalse(entry.connected)
        self.assertEqual(str(entry.error), 'Sensor broke')
        entry.drain()
        self.assertTrue(entry.latest().is_gap())
        self.assertTrue(t.is_alive())
        self.assertEqual(self.monitor.minus_action(entry), 'remove')

        # Once the sensor works again, it reconnects to the same entry.
        n = len(entry.history)
        wiring.read_error = None
        _, again, is_new = self.wait_event('attached')
        self.assertIs(again, entry)
        self.assertFalse(is_new)
        self.assertIs(entry.thread, t)
        wait_for(lambda: len(self.samples(entry)) >= n + 2)
        self.assertEqual(wiring.opened, 2)

    def test_stall_loses_sensor(self):
        entry = self.attach()
        with quiet() as err:
            self.wirings['XSPI-2-1'].stall = True
            self.wait_event('lost')
        self.assertIsInstance(entry.error, SensorStalled)
        self.assertEqual(err.getvalue(), 'XHTISS-2-1 lost: No new reading '
                                         'for 0.3 seconds.\n')

    def test_swapped_sensor_gets_its_own_entry(self):
        entry  = self.attach()
        wiring = self.wirings['XSPI-2-1']
        with quiet():
            wiring.read_error = XtalXException('Unwired')
            self.wait_event('lost')
        wiring.serial     = 'XHTISS-2-9'
        wiring.read_error = None
        _, other, is_new = self.wait_event('attached')
        self.assertTrue(is_new)
        self.assertEqual(other.name, 'XHTISS-2-9')
        self.assertFalse(entry.connected)
        self.assertEqual(self.monitor.entries, [entry, other])

    def test_running_sensor_cannot_be_disconnected(self):
        entry = self.attach()
        self.assertIsNone(self.monitor.minus_action(entry))
        with self.assertRaises(ValueError):
            self.monitor.disconnect(entry)
        self.assertTrue(entry.connected)


class TestSpiaDeparture(SpiaTestCase):
    def test_usb_error_departs_spia_and_sensor(self):
        entry = self.attach()
        t     = entry.thread
        dev   = t.adapter.usb_dev
        with quiet() as err:
            t.adapter.failed = True
            wait_for(lambda: not t.is_alive())
        self.assertEqual(err.getvalue(),
                         'XSPI-2-1 departed: [Errno None] Other error\n')
        self.assertEqual(self.monitor.poll_departures(), [entry])
        self.assertFalse(entry.connected)
        self.assertIsInstance(entry.error, usb.core.USBError)
        entry.drain()
        self.assertTrue(entry.latest().is_gap())
        self.assertEqual(self.monitor.adapters, {})
        self.assertEqual(self.monitor.claimed, {})
        self.assertIn(dev, self.disposed)

        # The SPIA comes back: a new thread, the same sensor entry.
        self.bus.remove(dev)
        self.plug_spia(address=9)
        self.start()
        _, again, is_new = self.wait_event('attached')
        self.assertIs(again, entry)
        self.assertFalse(is_new)

    def test_spia_departs_without_sensor(self):
        self.plug_spia(wiring=Wiring(serial=None))
        t = self.start_one()
        with quiet():
            t.adapter.failed = True
            wait_for(lambda: not t.is_alive())
        self.assertEqual(self.monitor.poll_departures(), [])
        self.assertEqual(self.monitor.adapters, {})
        self.assertEqual(self.monitor.claimed, {})

    def test_shutdown_while_probing(self):
        # A SPIA with no sensor waits between probes; shutting down ends the
        # wait at once.
        wiring = Wiring(serial=None)
        self.plug_spia(wiring=wiring)
        with mock.patch.object(readers, 'SENSOR_RETRY_SECS', 10):
            t = self.start_one()
            wait_for(lambda: wiring.probes)
            time.sleep(0.05)
            t0 = time.monotonic()
            self.monitor.shutdown()
            self.assertFalse(t.is_alive())
            self.assertLess(time.monotonic() - t0, 0.5)
        self.assertEqual(wiring.probes, 1)
        self.assertEqual(self.monitor.adapters, {})
        self.assertIn(t.adapter.usb_dev, self.disposed)

    def test_shutdown_while_power_cycling(self):
        # Shutting down ends the wait with the sensor's power off at once.
        wiring = Wiring()
        wiring.dead = True
        self.plug_spia(wiring=wiring)
        with mock.patch.object(readers, 'POWER_CYCLE_SECS', 10), quiet():
            t = self.start_one()
            wait_for(lambda: False in t.adapter.vext)
            t0 = time.monotonic()
            self.monitor.shutdown()
            self.assertFalse(t.is_alive())
            self.assertLess(time.monotonic() - t0, 0.5)
        self.assertEqual(t.adapter.vext, [True, False])
        self.assertIsNone(t.error)

    def test_shutdown_while_reading(self):
        entry = self.attach()
        t     = entry.thread
        self.monitor.shutdown()
        self.assertFalse(t.is_alive())
        self.assertFalse(entry.connected)
        self.assertIsNone(t.error)


class TestHeldSpia(SpiaTestCase):
    def test_claim_failure_skips_spia(self):
        def claim(dev):
            raise usb.core.USBError('Access denied (insufficient '
                                    'permissions)', -3, errno.EACCES)
        self.monitor.claim = claim
        self.plug_spia()
        with quiet() as err:
            self.monitor.scan_usb()
        self.assertEqual(self.monitor.attach_found(), [])
        self.assertEqual(self.monitor.adapters, {})
        self.assertIn('Access denied', err.getvalue())
