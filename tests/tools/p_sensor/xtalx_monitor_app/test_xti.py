# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import errno
import io
import math
import threading
import time
import unittest
from unittest import mock

import usb.core

from xtalx.p_sensor.xtihr import (
    XF_P_POWER_CONTROL, XF_T_POWER_CONTROL, XPS_LHP_ENABLED, XPS_P_ENABLED,
    XPS_T_ENABLED, Measurement, TelemetryPacket)
from xtalx.usbcmd import CommandException
from xtalx.usbcmd.usbcmd import ResponseShort, Status
from xtalx.tools.p_sensor.xtalx_monitor_app import readers
from xtalx.tools.p_sensor.xtalx_monitor_app.extension import Extension
from xtalx.tools.p_sensor.xtalx_monitor_app.history import Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.model import KIND_XTI, Monitor
from xtalx.tools.p_sensor.xtalx_monitor_app.readers import SensorStalled
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_extensions import (
    FILTER_COEFS, OSC_SETTINGS, XtihrExtension)

from .test_model import wait_for


def quiet():
    '''
    Captures stderr, where the monitor reports departures and failures.
    '''
    return mock.patch('sys.stderr', new_callable=io.StringIO)


class LevelExtension(Extension):
    '''
    Adds a setting, level, 1 to start with, to every sensor.  Reading or
    changing it raises error if that is set.
    '''
    def __init__(self):
        self.error = None
        self.sent  = []

    def add_settings(self, entry, settings):
        if self.error is not None:
            raise self.error
        settings.add('level', 1, lambda level: self.set_level(entry, level))

    def set_level(self, entry, level):
        self.sent.append((entry.name, level, threading.current_thread()))
        if self.error is not None:
            raise self.error


# The stand-in XTI sends a measurement this often.
UPDATE_SECS = 0.01


class FakeUsbDev:
    '''
    Stands in for a pyusb Device: a USB address and device class, plus the
    strings the scanner reads, counting how often they are read.  By
    default it is an XTI with the shared sub-class, 0x00, like the lo-res
    firmware XTIs ship with.
    '''
    def __init__(self, serial_number, address, product='XtalX', bus=1,
                 bDeviceClass=0xFF, bDeviceSubClass=0x00, gone=False):
        self.gone            = gone
        self.bus             = bus
        self.address         = address
        self.bDeviceClass    = bDeviceClass
        self.bDeviceSubClass = bDeviceSubClass
        self._product        = product
        self._serial_number  = serial_number
        self.string_reads    = 0
        self.product_reads   = 0

    def _string(self, value):
        # A device macOS still lists after it was unplugged has no strings.
        if self.gone:
            raise ValueError('The device has no langid (permission issue, '
                             'no string descriptors supported or device '
                             'error)')
        return value

    @property
    def product(self):
        self.string_reads  += 1
        self.product_reads += 1
        return self._string(self._product)

    @property
    def serial_number(self):
        self.string_reads += 1
        return self._serial_number


# The pressure of the out-of-date measurement left in the telemetry
# endpoint before the monitor started reading.
STALE_PSI = -999


class FakeMeasurement:
    '''
    The nth measurement, or the stale one if n is None.
    '''
    def __init__(self, n):
        stale = n is None
        self.pressure_psi  = STALE_PSI if stale else 100 + n
        self.temp_c        = 22
        self.pressure_freq = STALE_PSI if stale else 50000 + n
        self.temp_freq     = None


class FakeXti:
    '''
    Stands in for an XTI: sends a measurement every UPDATE_SECS until told
    to fail (a USB error, as when unplugged) or to stall (sending nothing,
    so reads time out).  Like a real XTI's double-buffered telemetry
    endpoint, it holds an out-of-date measurement, which the first read
    returns at once; the next read gets the newest measurement.
    '''
    def __init__(self, usb_dev):
        self.usb_dev      = usb_dev
        self.serial_num   = usb_dev.serial_number
        self.configured   = False
        self.fail         = threading.Event()
        self.stall        = threading.Event()
        self.bug          = threading.Event()
        self.n            = 0
        self.reads        = 0
        self.stale        = True
        self.last_time_ns = 0
        self.reader       = None

    def _set_measurement_config(self):
        self.configured = True

    def read_measurement(self, timeout):
        self.reader = threading.current_thread()
        if self.fail.is_set():
            raise usb.core.USBError('No such device', -4, errno.ENODEV)
        if self.bug.is_set():
            raise RuntimeError('Reader bug')
        if self.stall.is_set():
            time.sleep(timeout / 1000)
            raise usb.core.USBTimeoutError('Operation timed out', -7,
                                           errno.ETIMEDOUT)
        self.reads += 1
        if self.stale:
            self.stale = False
            return FakeMeasurement(None)
        time.sleep(UPDATE_SECS)
        self.n += 1
        return FakeMeasurement(self.n)

    def time_ns_increasing(self):
        self.last_time_ns = t = max(time.time_ns(), self.last_time_ns + 1)
        return t


class FakeXtihr(FakeXti):
    '''
    Stands in for an XTIHR, which has no measurement configuration to set
    but says how often it samples.
    '''
    _set_measurement_config = None

    def __init__(self, usb_dev, interval_ms=10, features=0, power_state=0):
        super().__init__(usb_dev)
        self.interval_ms = interval_ms
        self.features    = features
        self.power_state = power_state
        self.refuse      = False
        self.commands    = []
        self.commander   = None

    def _osc_power(self, osc, on):
        self.commander = threading.current_thread()
        self.commands.append((osc, on))
        if self.refuse:
            raise CommandException(
                ResponseShort(opcode=0x300, tag=0, data_len=0,
                              status=Status.BAD_OPCODE, params=[0]*6), None)

    def set_t_oscillator_power(self, on):
        self._osc_power('T', on)

    def set_p_oscillator_power(self, on):
        self._osc_power('P', on)

    def get_power_state(self):
        return self.power_state

    def get_iir_alpha_shift(self):
        return 11, 9

    def get_sample_interval_ms(self):
        return self.interval_ms


class FakeXtihrExtension(XtihrExtension):
    sensor_class = FakeXtihr


def osc_power(entry):
    '''
    Returns whether each oscillator that entry's sensor can switch is on.
    '''
    values = entry.setting_values()
    return {osc: values[name] for osc, name in OSC_SETTINGS.items()
            if name in values}


def set_osc_power(entry, osc, on):
    entry.change_value(OSC_SETTINGS[osc], on)


class XtiTestCase(unittest.TestCase):
    def setUp(self):
        self.bus      = []
        self.made     = []
        self.disposed = []
        self.make_error = None
        self.held     = set()
        self.interval_ms = 10
        self.features    = XF_T_POWER_CONTROL | XF_P_POWER_CONTROL
        self.power_state = XPS_T_ENABLED | XPS_P_ENABLED
        self.claims   = []
        self.monitor  = Monitor(find_usb=lambda: list(self.bus),
                                make_xti=self.make_xti,
                                make_xtihr=self.make_xtihr,
                                claim=self.claim,
                                dispose=self.disposed.append,
                                extensions=[FakeXtihrExtension()])
        self.addCleanup(self.monitor.shutdown)

    def claim(self, dev):
        '''
        Claims dev, failing as libusb does if another program holds it.
        '''
        if dev in self.held:
            raise usb.core.USBError('Access denied (insufficient '
                                    'permissions)', -3, errno.EACCES)
        self.claims.append(dev)

    def make_xti(self, dev):
        if self.make_error:
            raise self.make_error
        xti = FakeXti(dev)
        self.made.append(xti)
        return xti

    def make_xtihr(self, dev):
        xtihr = FakeXtihr(dev, self.interval_ms, self.features,
                          self.power_state)
        self.made.append(xtihr)
        return xtihr

    def plug(self, serial_number, address, **kwargs):
        dev = FakeUsbDev(serial_number, address, **kwargs)
        self.bus.append(dev)
        return dev

    def unplug(self, dev):
        self.bus.remove(dev)
        for xti in self.made:
            if xti.usb_dev is dev:
                xti.fail.set()

    def scan_and_attach(self):
        self.monitor.scan_usb()
        return self.monitor.attach_found()

    def attach_one(self):
        '''
        Scans and attaches, expecting exactly one sensor; returns its entry
        and whether it is new.
        '''
        attached = self.scan_and_attach()
        self.assertEqual(len(attached), 1)
        return attached[0]

    def samples(self, entry):
        entry.drain()
        return [s for s in entry.history if not s.is_gap()]

    def wait_departed(self, entry):
        departed = []

        def done():
            departed.extend(self.monitor.poll_departures())
            return entry in departed
        wait_for(done)
        self.assertEqual(departed, [entry])


class TestScanning(XtiTestCase):
    def test_claims_new_xtis(self):
        self.plug('XTI-10-1', 5)
        self.plug('XTI-10-2', 6)
        attached = self.scan_and_attach()
        self.assertEqual([(e.name, new) for e, new in attached],
                         [('XTI-10-1', True), ('XTI-10-2', True)])
        for e, _ in attached:
            self.assertEqual(e.kind, KIND_XTI)
            self.assertTrue(e.is_real)
            self.assertTrue(e.connected)
            self.assertTrue(e.sensor.configured)
        self.assertEqual(self.monitor.entries, [e for e, _ in attached])

    def test_discard_after_attaching(self):
        self.monitor.set_discard_secs(5)
        self.plug('XTI-10-1', 5)
        attached = self.scan_and_attach()
        self.assertEqual(len(attached), 1)
        self.assertGreater(attached[0][0].discard_until,
                           time.monotonic() + 4)

    def test_found_waits_for_attach(self):
        self.plug('XTI-10-1', 5)
        self.monitor.scan_usb()
        self.assertEqual(self.monitor.entries, [])
        self.assertEqual(len(self.monitor.attach_found()), 1)
        self.assertEqual(self.monitor.attach_found(), [])

    def test_owned_devices_left_untouched(self):
        dev = self.plug('XTI-10-1', 5)
        self.scan_and_attach()
        reads = dev.string_reads
        for _ in range(3):
            self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(dev.string_reads, reads)
        self.assertEqual(len(self.made), 1)

    def test_xtis_claimed_before_queueing(self):
        devs = [self.plug('XTI-10-1', 5), self.plug('XTI-10-2', 6)]
        self.monitor.scan_usb()
        self.assertEqual(self.claims, devs)

    def test_held_xti_skipped(self):
        # A sensor another program holds gets no entry and no reader, is
        # reported once, and is claimed as soon as it is free.
        dev = self.plug('XTI-10-1', 5)
        self.held.add(dev)
        with quiet() as err:
            for _ in range(3):
                self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(err.getvalue(),
                         'Skipping XtalX USB device at bus 1 address 5: '
                         '[Errno 13] Access denied (insufficient '
                         'permissions)\n')
        self.assertEqual(self.monitor.entries, [])
        self.assertEqual(self.monitor.claimed, {})
        self.assertEqual(self.disposed, [dev] * 3)

        self.held.clear()
        e, is_new = self.attach_one()
        self.assertTrue(is_new)
        self.assertEqual(e.name, 'XTI-10-1')
        self.assertEqual(self.claims, [dev])

    def test_shared_subclass_xti_identified_by_product(self):
        dev = self.plug('XTI-10-1', 5)
        e, _ = self.attach_one()
        self.assertEqual(e.name, 'XTI-10-1')
        self.assertEqual(dev.product_reads, 1)

    def test_xti_subclass_skips_product_string(self):
        dev = self.plug('XTI-10-1', 5, bDeviceSubClass=0x0E)
        e, _ = self.attach_one()
        self.assertEqual(e.name, 'XTI-10-1')
        self.assertEqual(dev.product_reads, 0)

    def test_shared_subclass_other_products_skipped(self):
        dev = self.plug('OTHER-1', 5, product='Something else')
        self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(self.made, [])
        self.assertEqual(self.disposed, [dev])

    def test_other_subclasses_skipped_unread(self):
        # Another product with a sub-class of its own, and a device that isn't
        # vendor-specific, are skipped without reading any string.
        devs = [self.plug('OTHER-1', 5, bDeviceSubClass=0x05),
                self.plug('OTHER-2', 6, bDeviceClass=0x00,
                          bDeviceSubClass=0x0E)]
        self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(self.made, [])
        self.assertEqual(self.disposed, devs)
        self.assertEqual([d.string_reads for d in devs], [0, 0])

    def test_open_failure_retried(self):
        dev = self.plug('XTI-10-1', 5)
        self.make_error = usb.core.USBError('Access denied', -3,
                                            errno.EACCES)
        with quiet() as err:
            for _ in range(3):
                self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(err.getvalue(),
                         'Skipping XtalX USB device at bus 1 address 5: '
                         '[Errno 13] Access denied\n')
        self.assertEqual(self.disposed, [dev] * 3)
        self.assertEqual(self.monitor.claimed, {})

        self.make_error = None
        self.assertEqual(len(self.scan_and_attach()), 1)
        self.assertEqual(self.monitor.scan_failed, set())

    def test_stale_listing_reported_once(self):
        # macOS may list an unplugged device for a while, without strings.
        dev = self.plug('XTI-10-1', 5, gone=True)
        with quiet() as err:
            for _ in range(3):
                self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(len(err.getvalue().splitlines()), 1)
        self.assertIn('bus 1 address 5: The device has no langid',
                      err.getvalue())
        self.assertNotIn('Traceback', err.getvalue())
        self.assertEqual(self.made, [])

        # Once it has gone, a new failing device at the same address is
        # reported again.
        self.bus.remove(dev)
        self.scan_and_attach()
        self.plug('XTI-10-1', 5, gone=True)
        with quiet() as err:
            self.scan_and_attach()
        self.assertEqual(len(err.getvalue().splitlines()), 1)

    def test_unexpected_scan_error_traceback_once(self):
        self.plug('XTI-10-1', 5)
        self.make_error = RuntimeError('Scanner bug')
        with quiet() as err:
            for _ in range(3):
                self.assertEqual(self.scan_and_attach(), [])
        out = err.getvalue()
        self.assertEqual(out.count('Traceback'), 1)
        self.assertIn('RuntimeError: Scanner bug', out)

    def test_stale_measurement_discarded(self):
        self.plug('XTI-10-1', 5)
        e, _ = self.attach_one()
        wait_for(lambda: len(self.samples(e)) >= 5)
        e.thread.stop()
        e.thread.join()
        ss = self.samples(e)
        self.assertNotIn(STALE_PSI, [s.pressure_psi for s in ss])
        self.assertEqual(ss[0].pressure_psi, 101)
        self.assertEqual(len(ss), e.sensor.reads - 1)

    def test_readings_stamped_on_arrival(self):
        self.plug('XTI-10-1', 5)
        e, _ = self.attach_one()
        before = self.monitor.now_t()
        wait_for(lambda: len(self.samples(e)) >= 5)
        ss = self.samples(e)
        self.assertEqual([s.pressure_psi for s in ss[:3]], [101, 102, 103])
        self.assertTrue(all(math.isnan(s.temp_freq) for s in ss))
        for s0, s1 in zip(ss, ss[1:]):
            self.assertLess(s0.t, s1.t)
        self.assertGreaterEqual(ss[1].t, before)
        self.assertIs(e.sensor.reader, e.thread)


class TestDeparture(XtiTestCase):
    def setUp(self):
        super().setUp()
        self.dev = self.plug('XTI-10-1', 5)
        self.entry, _ = self.attach_one()
        wait_for(lambda: len(self.samples(self.entry)) >= 3)

    def depart(self):
        with quiet() as err:
            self.unplug(self.dev)
            self.wait_departed(self.entry)
        self.assertEqual(err.getvalue(),
                         'XTI-10-1 departed: [Errno 19] No such device\n')

    def test_running_xti_cannot_be_removed(self):
        m = self.monitor
        self.assertIsNone(m.minus_action(self.entry))
        self.assertEqual(m.plus_action(self.entry), 'add')

    def test_xti_cannot_control(self):
        m = self.monitor
        m.add_sensor()
        with self.assertRaises(ValueError):
            m.set_controller_entry(self.entry)

    def test_error_departs(self):
        m      = self.monitor
        thread = self.entry.thread
        self.depart()
        self.assertFalse(self.entry.connected)
        self.assertFalse(thread.is_alive())
        self.assertIsInstance(self.entry.error, usb.core.USBError)
        self.entry.drain()
        self.assertTrue(self.entry.latest().is_gap())
        self.assertEqual(self.disposed, [self.dev])
        self.assertEqual(m.claimed, {})
        self.assertEqual(m.minus_action(self.entry), 'remove')
        self.assertEqual(m.plus_action(self.entry), 'add')
        self.assertEqual(m.poll_departures(), [])

    def test_reconnects_to_same_entry(self):
        self.depart()
        self.entry.drain()
        n = len(self.entry.history)
        self.plug('XTI-10-1', 9)
        attached = self.scan_and_attach()
        self.assertEqual(attached, [(self.entry, False)])
        self.assertTrue(self.entry.connected)
        self.assertIsNone(self.entry.error)
        self.assertIsNot(self.entry.sensor, self.made[0])
        self.assertEqual(self.monitor.entries, [self.entry])

        wait_for(lambda: len(self.samples(self.entry)) >= n + 3)
        gaps = [i for i, s in enumerate(self.entry.history) if s.is_gap()]
        self.assertEqual(gaps, [n - 1])
        # The reconnected sensor's stale measurement is discarded too.
        self.assertNotIn(STALE_PSI,
                         [s.pressure_psi for s in self.entry.history])
        self.assertEqual(self.entry.history[n].pressure_psi, 101)

    def test_not_reclaimed_before_departure_handled(self):
        # Until the GUI has handled the departure, the serial number stays
        # claimed and the scanner leaves the sensor alone.
        with quiet():
            self.unplug(self.dev)
            wait_for(lambda: not self.entry.thread.is_alive())
        self.plug('XTI-10-1', 9)
        self.assertEqual(self.scan_and_attach(), [])
        self.assertEqual(self.monitor.poll_departures(), [self.entry])
        self.assertEqual(self.scan_and_attach(), [(self.entry, False)])

    def test_removed_xti_comes_back_as_new_entry(self):
        self.depart()
        self.monitor.remove(self.entry)
        self.assertEqual(self.monitor.entries, [])
        self.plug('XTI-10-1', 9)
        e, is_new = self.attach_one()
        self.assertTrue(is_new)
        self.assertIsNot(e, self.entry)

    def test_timeouts_tolerated_until_stall(self):
        with mock.patch.object(readers, 'STALL_SECS', 0.3), quiet() as err:
            self.entry.sensor.stall.set()
            time.sleep(0.15)
            self.assertEqual(self.monitor.poll_departures(), [])
            self.assertTrue(self.entry.connected)
            self.wait_departed(self.entry)
        self.assertIsInstance(self.entry.error, SensorStalled)
        self.assertEqual(err.getvalue(), 'XTI-10-1 departed: No measurement '
                                         'for 0.3 seconds.\n')

    def test_unexpected_departure_traceback(self):
        with quiet() as err:
            self.entry.sensor.bug.set()
            self.wait_departed(self.entry)
        out = err.getvalue()
        self.assertTrue(out.startswith('XTI-10-1 departed:\nTraceback'))
        self.assertIn('RuntimeError: Reader bug', out)
        self.assertIsInstance(self.entry.error, RuntimeError)

    def test_stall_recovers(self):
        with mock.patch.object(readers, 'STALL_SECS', 0.5):
            self.entry.sensor.stall.set()
            time.sleep(0.25)
            self.entry.sensor.stall.clear()
            n = len(self.samples(self.entry))
            wait_for(lambda: len(self.samples(self.entry)) >= n + 3)
        self.assertEqual(self.monitor.poll_departures(), [])


class TestXtihr(XtiTestCase):
    '''
    What differs between an XTIHR and an XTI.
    '''
    def plug_xtihr(self, address=5):
        return self.plug('XTI-16-1', address, product='XtalX Hi-Res',
                         bDeviceSubClass=0x13)

    def test_attached(self):
        dev = self.plug_xtihr()
        e, is_new = self.attach_one()
        self.assertTrue(is_new)
        self.assertEqual((e.name, e.kind), ('XTI-16-1', KIND_XTI))
        self.assertIsInstance(e.sensor, FakeXtihr)
        wait_for(
            lambda: e.setting_values().get(FILTER_COEFS) == (11, 9))
        self.assertEqual(dev.product_reads, 0)
        self.assertEqual(self.claims, [dev])

    def test_stall_limit_follows_the_sample_interval(self):
        self.interval_ms = 100
        with mock.patch.object(readers, 'STALL_SECS', 0.1), quiet() as err:
            self.plug_xtihr()
            e, _ = self.attach_one()
            wait_for(lambda: self.samples(e))
            e.sensor.stall.set()
            self.wait_departed(e)
        self.assertIsInstance(e.error, SensorStalled)
        self.assertEqual(err.getvalue(), 'XTI-16-1 departed: No measurement '
                                         'for 0.3 seconds.\n')

    def test_short_interval_uses_stall_secs(self):
        self.plug_xtihr()
        e, _ = self.attach_one()
        self.assertEqual(e.thread.stall_secs(), readers.STALL_SECS)

    def test_failed_crystal(self):
        # The sensor's own packet for an overflowed pressure crystal: its
        # converted pressure is -inf, meaning there is none.
        self.plug_xtihr()
        e, _   = self.attach_one()
        packet = TelemetryPacket(
            seq_num=1, flags=0, temp_hz=262000, temp_c=22,
            pressure_hz=math.inf, pressure_psi=-math.inf, lhp_power=0,
            lhp_cP=0, lhp_cI=0, lhp_cD=0, rsrv1=0).pack()
        e.thread.stop()
        e.thread.join()
        e.drain()
        e.post(Measurement._from_packet(e.sensor, packet))
        e.drain()
        for s, freq in ((e.latest(), math.inf), (e.history[-1], math.nan)):
            self.assertEqual(s, Sample(s.t, math.nan, 22, freq, 262000))

    def test_departs_and_reconnects(self):
        dev  = self.plug_xtihr()
        e, _ = self.attach_one()
        wait_for(lambda: self.samples(e))
        with quiet():
            self.unplug(dev)
            self.wait_departed(e)
        self.assertEqual(self.monitor.claimed, {})
        self.assertEqual(self.disposed, [dev])
        self.plug_xtihr(9)
        self.assertEqual(self.scan_and_attach(), [(e, False)])

    def test_firmware_change_keeps_entry(self):
        # An XTI that comes back with the hi-res firmware is the same sensor.
        dev  = self.plug('XTI-16-1', 5)
        e, _ = self.attach_one()
        with quiet():
            self.unplug(dev)
            self.wait_departed(e)
        self.assertNotIn(FILTER_COEFS, e.setting_values())
        self.plug_xtihr(9)
        self.assertEqual(self.scan_and_attach(), [(e, False)])
        self.assertIsInstance(e.sensor, FakeXtihr)


class TestOscillatorPower(XtiTestCase):
    def attach(self, address=5):
        self.plug('XTI-16-1', address, bDeviceSubClass=0x13)
        e, _ = self.attach_one()
        wait_for(lambda: e.sensor.reads)
        return e

    def wait_commands(self, e, commands):
        wait_for(lambda: len(e.sensor.commands) >= len(commands))
        self.assertEqual(e.sensor.commands, commands)

    def test_state_when_connecting(self):
        # Shown as the sensor says it is, and left like that.
        for address, on in enumerate((XPS_T_ENABLED | XPS_P_ENABLED,
                                      XPS_T_ENABLED, XPS_P_ENABLED,
                                      XPS_LHP_ENABLED)):
            with self.subTest(on=on), quiet():
                self.power_state = on
                e = self.attach(address)
                self.assertEqual(osc_power(e),
                                 {'T': bool(on & XPS_T_ENABLED),
                                  'P': bool(on & XPS_P_ENABLED)})
                wait_for(lambda e=e: e.sensor.reads >= 3)
                self.assertEqual(e.sensor.commands, [])
                e.sensor.fail.set()
                self.wait_departed(e)
                self.bus.clear()

    def test_switching(self):
        e = self.attach()
        set_osc_power(e, 'P', False)
        self.assertEqual(osc_power(e), {'T': True, 'P': False})
        set_osc_power(e, 'T', True)
        self.wait_commands(e, [('P', False)])
        set_osc_power(e, 'P', True)
        self.wait_commands(e, [('P', False), ('P', True)])
        # From the reading thread, which must be the only one to send any.
        self.assertIs(e.sensor.commander, e.thread)
        self.assertTrue(e.connected)

    def test_discard_only_after_switching_on(self):
        # One that is on when the sensor connects has been running.
        self.monitor.set_discard_osc(True)
        self.monitor.set_discard_secs(30)
        self.power_state = XPS_T_ENABLED
        e = self.attach()

        def discarding():
            now = time.monotonic()
            return {osc for osc, until in e.osc_until.items() if now < until}
        self.assertEqual(discarding(), set())
        set_osc_power(e, 'P', True)
        wait_for(discarding)
        self.assertEqual(discarding(), {'P'})
        set_osc_power(e, 'P', False)
        wait_for(lambda: not discarding())

    def test_only_with_the_feature(self):
        for address, (features, osc, other) in enumerate((
                (XF_T_POWER_CONTROL, 'T', 'P'),
                (XF_P_POWER_CONTROL, 'P', 'T'))):
            with self.subTest(osc=osc), quiet():
                self.features = features
                e = self.attach(address)
                self.assertEqual(osc_power(e), {osc: True})
                set_osc_power(e, other, False)
                set_osc_power(e, osc, False)
                self.wait_commands(e, [(osc, False)])
                e.sensor.fail.set()
                self.wait_departed(e)
                self.bus.clear()

    def test_without_the_features(self):
        self.features = 0
        e = self.attach()
        self.assertEqual(osc_power(e), {})
        set_osc_power(e, 'T', False)
        wait_for(lambda: e.sensor.reads >= 3)
        self.assertEqual(e.sensor.commands, [])

        # Nor can an XTI without the hi-res firmware.
        self.plug('XTI-10-1', 6)
        e, _ = self.attach_one()
        self.assertEqual(osc_power(e), {})

    def test_refused(self):
        # Reported once and not retried, showing the state it is still in.
        e = self.attach()
        with quiet() as err:
            e.sensor.refuse = True
            set_osc_power(e, 'T', False)
            wait_for(lambda: osc_power(e)['T'])
            reads = e.sensor.reads
            wait_for(lambda: e.sensor.reads >= reads + 3)
        self.assertEqual(e.sensor.commands, [('T', False)])
        self.assertEqual(len(err.getvalue().splitlines()), 1)
        self.assertIn('XTI-16-1: switching the T oscillator off failed: '
                      'Command exception: BAD_OPCODE', err.getvalue())
        self.assertTrue(e.connected)

    def test_disconnected(self):
        e = self.attach()
        with quiet():
            e.sensor.fail.set()
            self.wait_departed(e)
        self.assertEqual(osc_power(e), {})
        set_osc_power(e, 'T', False)


class TestExtraSettings(XtiTestCase):
    def setUp(self):
        super().setUp()
        self.ext = LevelExtension()
        self.monitor.extensions.append(self.ext)

    def attach(self, subclass=0x13):
        self.plug('XTI-16-1', 5, bDeviceSubClass=subclass)
        e, _ = self.attach_one()
        wait_for(lambda: e.sensor.reads)
        return e

    def test_changed_by_reading_thread(self):
        # For either firmware's sensors, and beside the monitor's own.
        for subclass, n in ((0x00, 1), (0x13, 4)):
            with self.subTest(subclass=subclass), quiet():
                e = self.attach(subclass)
                self.assertEqual(len(e.setting_values()), n)
                self.assertEqual(e.setting_values()['level'], 1)
                self.assertEqual(self.ext.sent, [])
                e.change_value('level', 2)
                wait_for(lambda: self.ext.sent)
                self.assertEqual(self.ext.sent.pop(),
                                 ('XTI-16-1', 2, e.thread))

                # Not while it is disconnected, and afresh when it is back.
                e.sensor.fail.set()
                self.wait_departed(e)
                self.assertEqual(e.setting_values(), {})
                e.change_value('level', 3)
                self.bus.clear()
        e = self.attach()
        self.assertEqual(e.setting_values()['level'], 1)

    def test_only_for_its_class(self):
        self.ext.sensor_class = FakeXtihr
        with quiet():
            for subclass, names in ((0x00, set()), (0x13, {'level'})):
                e = self.attach(subclass)
                self.assertEqual({'level'} & set(e.setting_values()), names)
                e.sensor.fail.set()
                self.wait_departed(e)
                self.bus.clear()

    def test_error_leaves_the_others(self):
        self.ext.error = CommandException(
            ResponseShort(opcode=0x1000, tag=0, data_len=0,
                          status=Status.BAD_PARAM, params=[0]*6), None)
        self.monitor.extensions.append(LevelExtension())
        with quiet():
            e = self.attach()
        self.assertEqual(e.setting_values()['level'], 1)

    def test_errors(self):
        # Neither ends the reading.
        self.ext.error = error = CommandException(
            ResponseShort(opcode=0x1000, tag=0, data_len=0,
                          status=Status.BAD_PARAM, params=[0]*6), None)
        with quiet() as err:
            e = self.attach()
            self.assertEqual(osc_power(e), {'T': True, 'P': True})
            self.assertNotIn('level', e.setting_values())
            self.assertIn('XTI-16-1: reading its settings failed: ',
                          err.getvalue())
            e.sensor.fail.set()
            self.wait_departed(e)
            self.bus.clear()

            self.ext.error = None
            e = self.attach()
            self.ext.error = error
            e.change_value('level', 2)
            wait_for(lambda: e.setting_values()['level'] == 1)
            wait_for(lambda: 'failed' in err.getvalue().splitlines()[-1])
        self.assertIn('XTI-16-1: setting level to 2 failed: ',
                      err.getvalue())
        self.assertTrue(e.connected)


class TestScannerThread(XtiTestCase):
    def test_scanner_finds_sensors(self):
        self.monitor.start_scanning(period=0.02)
        attached = []
        self.plug('XTI-10-1', 5)

        def found(n):
            attached.extend(self.monitor.attach_found())
            return len(attached) >= n
        wait_for(lambda: found(1))
        self.plug('XTI-10-2', 6)
        wait_for(lambda: found(2))
        self.assertEqual([e.name for e, _ in attached],
                         ['XTI-10-1', 'XTI-10-2'])

    def test_shutdown_stops_everything(self):
        self.plug('XTI-10-1', 5)
        self.monitor.start_scanning(period=0.02)
        wait_for(self.monitor.attach_found)
        dev2 = self.plug('XTI-10-2', 6)
        wait_for(lambda: self.monitor.found)

        scanner = self.monitor.scanner
        threads = [e.thread for e in self.monitor.entries]
        self.monitor.shutdown()
        self.assertFalse(scanner.is_alive())
        for t in threads:
            self.assertFalse(t.is_alive())
        self.assertIsNone(self.monitor.scanner)
        self.assertEqual(self.monitor.found, [])
        self.assertEqual(self.monitor.claimed, {})
        # The attached sensor and the found-but-unattached one are both
        # released.
        self.assertEqual(sorted(d.address for d in self.disposed), [5, 6])
        self.assertIn(dev2, self.disposed)
        self.monitor.shutdown()
