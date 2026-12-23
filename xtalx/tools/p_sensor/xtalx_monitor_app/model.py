# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's sensors and simulation, kept free of Qt so they can be tested
on their own.

Each sensor, simulated or real, has an entry holding its history and its
own reading thread.  Threads hand their readings over through the entry's
pending list; the GUI drains it from the Qt main thread.

Real sensors are XTIs, connected directly to USB, and XHTISSs and
XHTIS-2s, connected through adapters: SPIAs (USB-to-SPI) and MBAs
(USB-to-Modbus) respectively.  An XTI running the hi-res firmware, an
XTIHR, has a driver and a reader thread of its own, but is otherwise an XTI
like any other.

A scanner thread claims every XTI and adapter on the USB bus greedily and
hands it to the GUI thread.  An XTI is attached to its entry (a new one, or
the existing entry for its serial number if it was seen before) and gets a
reader thread; a reader that hits any error marks its sensor as departed,
and the next scan that finds it again reconnects it.  Each adapter gets a
thread of its own, which powers its sensor, looks for it, and reads it while
it is there.  The reader threads are in the readers module.
'''
import math
import random
import threading
import time

import numpy as np
import usb.core
import usb.util

import xtalx.modbus_adapter
import xtalx.p_sensor
import xtalx.spi_adapter
import xtalx.tools.usb
from xtalx.p_sensor import make_fake_polynomials
from xtalx.p_sensor.fake_sensor import AMBIENT_C, AMBIENT_PSI
from xtalx.p_sensor.exception import XtalXException
from xtalx.tools.simulation import (PressureController, PressureSensor,
                                    PressureVessel)

from . import tiers
from .history import History, Sample
from .readers import (OSC_SETTINGS, AdapterThread, MbaThread, SensorThread,
                      SpiaThread, UsbScanner, XtiHiResThread, XtiThread,
                      report_error)
from .sensor_settings import SensorSettings
from .usb_devices import (USB_MBA, USB_SPIA, USB_XTI, USB_XTIHR,
                          XTALX_USB_IDS, claim_interfaces, usb_kind)


SAMPLE_PERIOD_SECS = 0.1
FULL_SCALE_PSI     = 10000

# The USB bus is scanned for real sensors every SCAN_PERIOD_SECS.
SCAN_PERIOD_SECS   = 1

# The values of a reading that depend on each oscillator, as Sample's fields
# and as a simple_tsdb point's.  The pressure in PSI is compensated for
# temperature, so it depends on both.
OSC_FIELDS = {'T': ('temp_freq', 'temp_c', 'pressure_psi'),
              'P': ('pressure_freq', 'pressure_psi')}
POINT_KEYS = {'pressure_psi':  'pressure_psi',
              'temp_c':        'temp_c',
              'pressure_freq': 'pressure_freq_hz',
              'temp_freq':     'temp_freq_hz'}

# What a SensorEntry is.
KIND_FAKE   = 'fake'
KIND_XTI    = 'xti'
KIND_XHTISS = 'xhtiss'
KIND_XHTISM = 'xhtism'

# The adapters that sensors can be wired to, by what usb_kind() says they
# are, with the thread that runs one and the kind of its sensors.
ADAPTERS = {USB_SPIA: (SpiaThread, KIND_XHTISS),
            USB_MBA:  (MbaThread, KIND_XHTISM)}

# Each new fake sensor gets errors drawn uniformly from these ranges: an
# offset and a slope (relative to ambient) giving up to about 1.5 PSI of
# error at full scale, plus a little noise.
P_OFFSET_PSI = 0.5
P_SLOPE      = 1e-4
T_OFFSET_C   = 0.1
P_NOISE_PSI  = 0.05
T_NOISE_C    = 0.005

# Fake history, for testing the plots with a long recording: a new fake
# sensor can start with readings going back some time before it was added,
# at an XHTISS's rate, of a lab at ambient conditions that wander slowly
# (shared by all sensors), with the sensor's own errors and noise.  Each
# wander is the sum of sinusoids with these periods (seconds), amplitudes
# and phases.
HISTORY_RATE_HZ = 4
P_WANDER        = ((86400, 0.10, 0.3), (7200, 0.03, 2.0), (1500, 0.01, 4.1))
T_WANDER        = ((86400, 1.00, 1.2), (5400, 0.30, 5.0), (1200, 0.05, 0.7))

# The memory a point in a sensor's history takes, all told: its columns
# there, and its vertices, level-of-detail pyramid and GL buffer in each of
# the four plots.  Measured on an M1 Max at 120-250 bytes held steady, and
# 400-530 bytes per reading while appending; 400 until the laptop's figures
# settle it.
BYTES_PER_POINT = 400

# State of the "show all" checkbox, from the sensors' show/hide checkboxes.
SHOW_NONE = 0
SHOW_SOME = 1
SHOW_ALL  = 2


def show_all_state(visibles):
    '''
    Returns SHOW_ALL if every value in visibles is true, SHOW_NONE if none
    is (or there are none), else SHOW_SOME.
    '''
    visibles = list(visibles)
    n = sum(1 for v in visibles if v)
    if n and n == len(visibles):
        return SHOW_ALL
    return SHOW_SOME if n else SHOW_NONE


def show_all_target(state):
    '''
    Clicking the "show all" checkbox shows every sensor if none were shown,
    and otherwise hides them all.  Returns the visibility to apply.
    '''
    return state == SHOW_NONE


def _nan(v):
    return math.nan if v is None else v


def finite_point(point):
    '''
    Returns point, a simple_tsdb point, with None for any infinite value: a
    frequency that overflowed or underflowed (see Sample) isn't a
    measurement, so it isn't recorded.
    '''
    return {k: None if isinstance(v, float) and math.isinf(v) else v
            for k, v in point.items()}


# Errors from identifying, opening or claiming a USB device that is being
# unplugged (macOS can list one for a moment after it has gone), still
# enumerating, or held by another program.
SCAN_ERRORS = (usb.core.USBError, ValueError, XtalXException)


def _wander(t, waves):
    return sum(a * np.sin(2 * np.pi * t / period + phase)
               for period, a, phase in waves)


def fake_history(sensor, t_end, secs, rng):
    '''
    Returns secs seconds of readings from the fake sensor, as a History at
    HISTORY_RATE_HZ ending just before t_end, of ambient conditions
    wandering by P_WANDER and T_WANDER.  The errors and noise are the
    sensor's, as in FakeSensor.get_perturbed_measurement(), but the
    frequencies are left at the sensor's ambient ones: computing them for
    every reading would take far too long.  rng is a numpy Generator.
    '''
    n  = int(secs * HISTORY_RATE_HZ)
    t  = t_end - np.arange(n, 0, -1) / HISTORY_RATE_HZ
    p  = AMBIENT_PSI + _wander(t, P_WANDER)
    tc = AMBIENT_C + _wander(t, T_WANDER)
    p  = (p + sensor.p_error_offset_psi +
          sensor.p_error_slope * (p - AMBIENT_PSI) +
          rng.uniform(-sensor.p_noise_psi, sensor.p_noise_psi, n))
    tc = (tc + sensor.t_error_offset_c +
          sensor.t_error_slope * (tc - AMBIENT_C) +
          rng.uniform(-sensor.t_noise_c, sensor.t_noise_c, n))
    m  = sensor.get_perturbed_measurement(AMBIENT_C, AMBIENT_PSI)
    return History.from_columns(t, p, tc, np.full(n, m.pressure_freq),
                                np.full(n, m.temp_freq))


class SensorEntry:
    '''
    A sensor known to the monitor, connected or not.  Its history stays
    after it disconnects and resumes in the same series if it reconnects.
    kind is one of the KIND_ constants.  error is the exception that made
    the sensor depart, if it did.  adapter is the serial number of the
    adapter the sensor was last read through, or None.  filter_coefs is the
    coefficients (T, P) of the sensor's filters for its two frequencies,
    set by the reading thread when the sensor connects, or None if it
    doesn't give them (or hasn't yet).  settings is the SensorSettings of
    the sensor since it last connected, to use through setting_values() and
    change_value().

    Readings posted before discard_until (a time.monotonic() time) are
    dropped: not kept, plotted or recorded.  A sensor just powered on gives
    nonsense until its crystals oscillate, so the monitor sets it each
    time the sensor connects (see discard_for()).  Likewise, when one of its
    oscillators is switched back on, the values that depend on it (see
    OSC_FIELDS) are dropped until osc_until[osc], leaving a gap in just
    those.

    awaiting is True from when the sensor connects until the GUI has its
    first reading.  uncalibrated is the set of the converted values, as
    Sample's fields, that the sensor can't give for want of a calibration;
    see _uncalibrated().

    history is only touched by the thread that calls drain() (the GUI);
    the reading thread only appends to pending, under the lock.

    Its readings and gaps never go back in time: each is stamped at least
    1 ns after the one before (last_ns), however its reader stamped it.  A
    reader keeps its own stamps increasing, but a sensor that reconnects
    gets a new reader, and the clock may have been set back meanwhile; the
    plots' series and simple_tsdb both refuse times that go backwards.
    '''
    def __init__(self, monitor, name, sensor, kind=KIND_FAKE):
        self.monitor   = monitor
        self.name      = name
        self.sensor    = sensor
        self.kind      = kind
        self.visible   = True
        self.thread    = None
        self.error     = None
        self.lock      = threading.Lock()
        self.pending   = []
        self.history   = History()
        self.newest    = None
        self.color     = None
        self.last_ns   = 0
        self.adapter   = None
        self.filter_coefs  = None
        self.settings      = SensorSettings()
        self.discard_until = 0
        self.osc_until     = {}
        self.last_dropped   = set()
        self.newest_dropped = set()
        self.awaiting      = False
        self.posted        = False
        self.filtered      = False
        self.uncalibrated  = frozenset()

    @property
    def is_real(self):
        return self.kind != KIND_FAKE

    @property
    def connected(self):
        return self.thread is not None

    def setting_values(self):
        '''
        Returns a dictionary of the values of the sensor's settings, by
        name, as they are or are about to be: none if it isn't connected.
        '''
        return self.settings.values() if self.connected else {}

    def change_value(self, setting, value):
        '''
        Changes one of the settings in setting_values() to value, as soon as
        the sensor's reading thread gets to it.  Does nothing if it isn't
        there: the sensor may have just disconnected.
        '''
        if self.connected:
            self.settings.change_value(setting, value)

    def osc_power(self):
        '''
        Returns whether each oscillator that the sensor can switch is on:
        none if it isn't connected.
        '''
        values = self.setting_values()
        return {osc: values[name] for osc, name in OSC_SETTINGS.items()
                if name in values}

    def set_osc_power(self, osc, on):
        '''
        Switches one of the sensor's oscillators on or off, if it is in
        osc_power().
        '''
        self.change_value(OSC_SETTINGS[osc], on)

    def _stamp(self, time_ns):
        '''
        Returns time_ns, moved past the last stamp if needed.  Called under
        the lock.
        '''
        self.last_ns = max(time_ns, self.last_ns + 1)
        return self.last_ns

    def discard_for(self, secs):
        '''
        Called when the sensor connects: drops the readings posted for the
        next secs seconds.
        '''
        with self.lock:
            self.discard_until = time.monotonic() + secs
            self.osc_until.clear()
            self.last_dropped = self.newest_dropped = set()
            self.awaiting      = True
            self.posted        = False
            self.filtered      = secs > 0
            self.uncalibrated  = self._uncalibrated()

    def osc_switched(self, osc, on):
        '''
        Called from the reading thread when it has switched an oscillator on
        or off.  If on, drops the values that depend on it for as long as
        the monitor says to.
        '''
        secs = self.monitor.osc_discard_secs() if on else 0
        with self.lock:
            self.osc_until[osc] = time.monotonic() + secs

    def dropped_fields(self):
        '''
        Returns the set of Sample's fields being dropped just now: all of
        them from when the sensor connects, if any readings are dropped
        then, until its first reading after that, and those that depend on
        an oscillator while it starts, or that were dropped from the newest
        sample, so that they count as dropped until there is a sample with
        them.
        '''
        now = time.monotonic()
        with self.lock:
            if self.awaiting and self.filtered:
                return set(POINT_KEYS)
            return self._dropped_fields(now) | self.newest_dropped

    def _dropped_fields(self, now):
        return {f for osc, until in self.osc_until.items() if now < until
                for f in OSC_FIELDS[osc]}

    def _uncalibrated(self, m=None):
        '''
        Returns the converted values that are missing from Measurement m for
        want of a calibration: any that are, if the sensor gives no
        calibration report ID.  Before there is a measurement, it is taken
        to be without both.  (Only XTI firmware before 1.0.3, from 2020,
        can't give an ID.)  A fake sensor needs no calibration.
        '''
        if getattr(self.sensor, 'report_id', '') is not None:
            return frozenset()
        return frozenset(f for f in ('pressure_psi', 'temp_c')
                         if m is None or math.isnan(_nan(getattr(m, f))))

    def post(self, m, time_ns=None):
        '''
        Queues a Measurement from the reading thread, taken at time_ns
        (by default m.time_ns), and hands it to the monitor's recorders,
        stamped no earlier than the last reading.  Drops it instead before
        discard_until, or just some of its values while an oscillator
        starts.
        '''
        if time_ns is None:
            time_ns = m.time_ns
        with self.lock:
            now = time.monotonic()
            self.uncalibrated = self._uncalibrated(m)
            if now < self.discard_until:
                return
            self.posted = True
            dropped = self._dropped_fields(now)
            self.last_dropped = dropped
            time_ns = self._stamp(time_ns)
            s       = Sample(self.monitor.ns_to_t(time_ns),
                             _nan(m.pressure_psi), _nan(m.temp_c),
                             _nan(m.pressure_freq), _nan(m.temp_freq))
            for f in dropped:
                setattr(s, f, math.nan)
            self.pending.append(s)
            # Under the lock, so the recorders get readings in order too.
            self.monitor.record(self, m, time_ns, dropped)

    def post_gap(self):
        with self.lock:
            time_ns = self._stamp(time.time_ns())
            self.pending.append(Sample.gap(self.monitor.ns_to_t(time_ns)))

    def drain(self):
        '''
        Moves the queued samples into history and returns them, as they
        were posted.
        '''
        with self.lock:
            new, self.pending = self.pending, []
            self.newest_dropped = self.last_dropped
            if self.posted:
                self.awaiting = False
        if new:
            self.newest = new[-1]
        self.history.extend(new)
        return new

    def latest(self):
        '''
        Returns the newest sample, or None.  Unlike in history, a frequency
        that overflowed or underflowed is infinite, as it was posted.
        '''
        if self.newest is not None:
            return self.newest
        return self.history[-1] if len(self.history) else None


class Monitor:
    '''
    The monitor's sensors.

    Fake sensors all measure one PressureVessel, whose pressure the
    simulated PressureController controls using one of them.  The first
    fake sensor added becomes the controller's, and the controller's sensor
    can't be disconnected or removed.  Fake sensors are named FAKE-1,
    FAKE-2, ... in the order they are added, and names are never reused.
    Each starts with history_secs of fake history (see fake_history()).
    Each sensor's readings are dropped for discard_secs after it connects
    or reconnects, while its crystals start oscillating.  If discard_osc,
    the values that depend on an oscillator are dropped for as long after
    the user switches it back on.
    Every sensor's history keeps at most about history_limit points if
    given, else an equal share of memory_limit bytes (see
    points_per_sensor()), else all of them (see History).
    Every reading of a real sensor goes to each of recorders (see the
    recorder module), and of a fake one too if record_fakes.
    The controller is polled from its sensor's thread, just before that
    thread reads the sensor, so that one sensor is never read from two
    threads at once (FakeSensor.time_ns_increasing() isn't thread-safe).

    Real sensors are XTIs, XHTISSs and XHTIS-2s, named by their serial
    numbers.  After start_scanning(), a scanner thread claims every XTI and
    adapter (SPIA or MBA) it finds that the monitor isn't already using and
    queues it.  The GUI thread calls:
      - attach_found(), to start reading the queued XTIs and running the
        queued adapters;
      - poll_adapter_events(), to attach the sensors that adapter threads
        have found to their entries, and to mark the ones they have lost;
      - poll_departures(), to finish off the threads that have failed.
    A real sensor can't be disconnected by the user while it is running.
    extensions, a list of Extensions, may add settings to each when it
    connects.

    find_usb, make_xti, make_xtihr, make_spia, make_mba, make_prober,
    make_xhtiss, make_xhtism, claim and dispose are the functions used to
    find candidate USB devices, open one as an XTI, an XTIHR, a SPIA or an
    MBA, make a prober for XHTISSs on a SPIA, open the XHTISS a probe found,
    open the XHTIS-2 on an MBA, claim a device's interfaces and release a
    USB device; tests replace them.  scan_usb() is called from the scanner
    thread, post_adapter_event(), make_prober(), make_xhtiss() and
    make_xhtism() from adapter threads, and everything else from one thread
    (the GUI's).
    '''
    def __init__(self, period=SAMPLE_PERIOD_SECS, seed=None,
                 full_scale_psi=FULL_SCALE_PSI, history_secs=0,
                 find_usb=None, make_xti=xtalx.p_sensor.XTI,
                 make_xtihr=xtalx.p_sensor.XTIHR,
                 make_spia=xtalx.spi_adapter.SPIA,
                 make_mba=xtalx.modbus_adapter.MBA,
                 make_prober=xtalx.p_sensor.XHTISSProber,
                 make_xhtiss=xtalx.p_sensor.XHTISS,
                 make_xhtism=xtalx.p_sensor.XHTISM, claim=claim_interfaces,
                 dispose=usb.util.dispose_resources, recorders=(),
                 record_fakes=False, history_limit=None,
                 memory_limit=None, discard_secs=0, discard_osc=False,
                 extensions=()):
        self.period            = period
        self.discard_secs      = discard_secs
        self.discard_osc       = discard_osc
        self.extensions        = list(extensions)
        self.rng               = random.Random(seed)
        self.history_secs      = history_secs
        self.history_limit     = history_limit
        self.memory_limit      = memory_limit
        self.recorders         = list(recorders)
        self.record_fakes      = record_fakes
        self.polys             = make_fake_polynomials(full_scale_psi)
        self.t0_ns             = time.time_ns()
        self.vessel            = PressureVessel()
        self.controller        = None
        self.controller_entry  = None
        self.ctl_lock          = threading.Lock()
        self.entries           = []
        self.next_index        = 1

        self.find_usb    = find_usb or (
            lambda: xtalx.tools.usb.find(find_all=True, **XTALX_USB_IDS))
        self.make_xti    = make_xti
        self.make_xtihr  = make_xtihr
        self.make_spia   = make_spia
        self.make_mba    = make_mba
        self.make_prober = make_prober
        self.make_xhtiss = make_xhtiss
        self.make_xhtism = make_xhtism
        self.claim       = claim
        self.dispose     = dispose
        self.scanner     = None
        self.adapters    = {}

        # claimed maps the serial number of each XTI or adapter that is
        # queued or in use to its USB (bus, address); found holds the (kind,
        # device) pairs the scanner has opened for the GUI thread to start
        # using, and adapter_events the events adapter threads have posted
        # for it.  All are shared with other threads, under usb_lock.
        self.usb_lock       = threading.Lock()
        self.claimed        = {}
        self.found          = []
        self.adapter_events = []

        # USB addresses the scanner failed to identify or open, so that each
        # failure is reported only once.  Only the scanner thread uses it.
        self.scan_failed = set()

    def record(self, entry, m, time_ns, dropped=()):
        '''
        Hands a sensor's Measurement, taken at time_ns, to the recorders,
        without the values of the Sample fields in dropped; if that is all
        of them, there is nothing to record.  Called from the sensor's
        reading thread.
        '''
        if len(dropped) == len(POINT_KEYS):
            return
        if not self.recorders or not (entry.is_real or self.record_fakes):
            return
        point = finite_point(m.to_combined_stsdb_point(time_ns))
        for f in dropped:
            point[POINT_KEYS[f]] = None
        for r in self.recorders:
            r.record(entry.name, point)

    def ns_to_t(self, time_ns):
        return (time_ns - self.t0_ns) / 1e9

    def now_t(self):
        return self.ns_to_t(time.time_ns())

    # Fake sensors.
    def add_sensor(self):
        '''
        Creates and connects a new fake sensor with random errors, and
        history_secs of fake history, and returns its entry.
        '''
        name   = 'FAKE-%u' % self.next_index
        rng    = self.rng
        sensor = PressureSensor(
            name, *self.polys, self.vessel,
            p_error_offset_psi=rng.uniform(-P_OFFSET_PSI, P_OFFSET_PSI),
            p_error_slope=rng.uniform(-P_SLOPE, P_SLOPE),
            t_error_offset_c=rng.uniform(-T_OFFSET_C, T_OFFSET_C),
            p_noise_psi=P_NOISE_PSI, t_noise_c=T_NOISE_C,
            seed=rng.getrandbits(64))
        self.next_index += 1

        entry = SensorEntry(self, name, sensor)
        if self.history_secs:
            entry.history = fake_history(
                sensor, self.now_t(), self.history_secs,
                np.random.default_rng(rng.getrandbits(64)))
        self.entries.append(entry)
        self._apply_limits()
        if self.controller is None:
            self.controller       = PressureController(self.vessel, sensor)
            self.controller_entry = entry
        self.connect(entry)
        return entry

    def connect(self, entry):
        '''
        Starts sampling a disconnected fake sensor.
        '''
        assert not entry.connected and not entry.is_real
        entry.error  = None
        entry.discard_for(self.discard_secs)
        entry.thread = SensorThread(entry, self._before_sample, self.period,
                                    self.rng)
        entry.thread.start()

    def set_controller_entry(self, entry):
        '''
        Makes the controller use a connected fake sensor.
        '''
        if entry.is_real or not entry.connected:
            raise ValueError("The controller's sensor must be a connected "
                             "fake sensor.")
        with self.ctl_lock:
            with self.controller.lock:
                self.controller.sensor = entry.sensor
            self.controller_entry = entry

    def _before_sample(self, entry):
        with self.ctl_lock:
            if entry is self.controller_entry:
                self.controller.poll()

    # Real sensors.
    def start_scanning(self, period=SCAN_PERIOD_SECS):
        '''
        Starts looking for XTIs and adapters every period seconds.
        '''
        assert self.scanner is None
        self.scanner = UsbScanner(self, period)
        self.scanner.start()

    def scan_usb(self, stop_event=None):
        '''
        Opens and claims every XTI and adapter on the bus that isn't already
        queued or in use, and queues it for attach_found().  Devices the
        monitor already owns are recognised by their USB address and left
        untouched.  A device that can't be identified, opened or claimed
        (e.g. because another program is using it) is skipped, reported
        only the first time, and tried again on the next scan.  Called from
        the scanner thread.
        '''
        present = set()
        for dev in self.find_usb():
            if stop_event is not None and stop_event.is_set():
                break
            addr = (dev.bus, dev.address)
            present.add(addr)
            with self.usb_lock:
                if addr in self.claimed.values():
                    continue

            try:
                kind = usb_kind(dev)
                if kind is None:
                    self.dispose(dev)
                    continue
                sn = dev.serial_number
                with self.usb_lock:
                    if sn in self.claimed:
                        self.dispose(dev)
                        continue
                    self.claimed[sn] = addr
            except Exception as e:
                self._scan_failed(addr, e)
                self.dispose(dev)
                continue

            try:
                if kind == USB_XTI:
                    obj = self.make_xti(dev)
                    obj._set_measurement_config()
                elif kind == USB_XTIHR:
                    obj = self.make_xtihr(dev)
                elif kind == USB_SPIA:
                    obj = self.make_spia(dev)
                else:
                    obj = self.make_mba(dev)
                self.claim(dev)
            except Exception as e:
                self._scan_failed(addr, e)
                with self.usb_lock:
                    del self.claimed[sn]
                self.dispose(dev)
                continue

            self.scan_failed.discard(addr)
            with self.usb_lock:
                self.found.append((kind, obj))

        # Forget failures at addresses that have gone, so a new device there
        # is reported.
        self.scan_failed &= present

    def _scan_failed(self, addr, e):
        '''
        Reports a failure to identify, open or claim the device at USB
        address addr the first time it happens there: in one line for the
        usual errors, with a traceback for anything else.
        '''
        if addr in self.scan_failed:
            return
        self.scan_failed.add(addr)
        report_error('Skipping XtalX USB device at bus %u address %u' % addr,
                     e, SCAN_ERRORS)

    def attach_found(self):
        '''
        Starts using the devices the scanner has queued: reading each XTI,
        and running each adapter in its thread.  An XTI seen before
        reconnects to its existing entry; otherwise a new entry is added.
        Returns a list of (entry, is_new) pairs for the XTIs.
        '''
        with self.usb_lock:
            found, self.found = self.found, []

        attached = []
        for kind, obj in found:
            if kind in ADAPTERS:
                adapter_class, sensor_kind = ADAPTERS[kind]
                t = adapter_class(self, obj, sensor_kind)
                self.adapters[obj.serial_num] = t
                t.start()
                continue

            entry, is_new = self._entry_for(obj, KIND_XTI)
            entry.discard_for(self.discard_secs)
            thread_class  = (XtiHiResThread if kind == USB_XTIHR else
                             XtiThread)
            entry.thread  = thread_class(entry, self.dispose)
            entry.thread.start()
            attached.append((entry, is_new))
        return attached

    def _entry_for(self, sensor, kind):
        '''
        Returns (entry, is_new): the entry for a real sensor, by its serial
        number, made ready to connect, or a new one.
        '''
        entry  = self.find_entry(sensor.serial_num, kind)
        is_new = entry is None
        if is_new:
            entry = SensorEntry(self, sensor.serial_num, sensor, kind)
            self.entries.append(entry)
            self._apply_limits()
        else:
            entry.sensor = sensor
        entry.error        = None
        entry.filter_coefs = None
        entry.settings     = SensorSettings()
        return entry, is_new

    def find_entry(self, name, kind):
        for e in self.entries:
            if e.name == name and e.kind == kind:
                return e
        return None

    def post_adapter_event(self, event):
        '''
        Queues an event from an adapter thread for poll_adapter_events().
        '''
        with self.usb_lock:
            self.adapter_events.append(event)

    def poll_adapter_events(self):
        '''
        Handles the events adapter threads have posted: attaches each sensor
        they have found to its entry (a new one, or the existing entry for
        its serial number), and marks the entries of the sensors they have
        lost as disconnected.  Returns a list of ('attached', entry, is_new)
        and ('lost', entry) tuples.
        '''
        with self.usb_lock:
            events, self.adapter_events = self.adapter_events, []

        results = []
        for event in events:
            if event[0] == 'attach':
                _, t, sensor = event
                entry, is_new = self._entry_for(sensor, t.sensor_kind)
                entry.thread  = t
                entry.adapter = t.adapter.serial_num
                entry.discard_for(self.discard_secs)
                t.entry       = entry
                t.attached.set()
                results.append(('attached', entry, is_new))
            else:
                _, t, entry, error = event
                if entry.thread is t:
                    entry.thread = None
                entry.error = error
                results.append(('lost', entry))
        return results

    def poll_departures(self):
        '''
        Finishes off the reading and adapter threads that have ended by
        themselves, recording why in entry.error for the sensors they were
        reading.  Returns the entries that departed.
        '''
        departed = []
        for e in self.entries:
            t = e.thread
            if t is not None and not t.is_alive():
                t.join()
                e.thread = None
                e.error  = t.error
                self._release(e)
                departed.append(e)
        for sn, t in list(self.adapters.items()):
            if not t.is_alive():
                t.join()
                del self.adapters[sn]
                with self.usb_lock:
                    self.claimed.pop(sn, None)
        return departed

    def _release(self, entry):
        '''
        Lets the scanner claim an XTI's serial number again.  (An
        adapter's is released when its thread ends.)
        '''
        if entry.kind == KIND_XTI:
            with self.usb_lock:
                self.claimed.pop(entry.name, None)

    # Both kinds.
    def disconnect(self, entry):
        '''
        Stops reading a sensor and marks a gap in its history.  A sensor
        on an adapter can't be disconnected while the adapter is reading it.
        '''
        if entry is self.controller_entry:
            raise ValueError("Can't disconnect the controller's sensor.")
        t = entry.thread
        if t is None:
            return
        if isinstance(t, AdapterThread):
            raise ValueError("Can't disconnect a sensor on an adapter while "
                             "it is running.")
        t.stop()
        t.join()
        entry.thread = None
        if t.error is None:
            # A thread that failed has posted its own gap.
            entry.post_gap()
        self._release(entry)

    def remove(self, entry):
        '''
        Forgets a sensor entirely, disconnecting it first if needed.
        '''
        self.disconnect(entry)
        self.entries.remove(entry)
        self._apply_limits()

    # Limiting the sensors' histories.
    def points_per_sensor(self):
        '''
        Returns the most points each sensor's history may hold: history_limit
        if given, else an equal share of memory_limit among every sensor
        known, connected or not (but at least tiers.MIN_CAPACITY), else
        None, for no limit.
        '''
        if self.history_limit is not None:
            return self.history_limit
        return self.share(self.memory_limit)

    def share(self, memory_limit, nsensors=None):
        '''
        Returns each sensor's share, in points, of memory_limit bytes
        among nsensors sensors (by default, every sensor known), or None
        if memory_limit is None.
        '''
        if memory_limit is None:
            return None
        if nsensors is None:
            nsensors = len(self.entries)
        share = memory_limit // BYTES_PER_POINT // max(1, nsensors)
        return max(tiers.MIN_CAPACITY, share)

    def reading_rate(self):
        '''
        Returns the sensors' typical reading rate, in readings a second:
        the median of each one's rate over its full-resolution readings,
        or HISTORY_RATE_HZ (an XHTISS's) if none has enough to tell.
        '''
        rates = []
        for e in self.entries:
            h = e.history
            n = h.counts[0]
            if n < 2:
                continue
            t    = h.column('t')
            span = t[-1] - t[-n]
            if span > 0:
                rates.append((n - 1) / span)
        if not rates:
            return HISTORY_RATE_HZ
        return float(np.median(rates))

    def set_discard_secs(self, secs):
        '''
        Drops each sensor's readings for secs seconds after it next
        connects.
        '''
        self.discard_secs = secs

    def set_discard_osc(self, discard_osc):
        '''
        Sets whether to drop the values that depend on an oscillator after
        the user next switches it back on.
        '''
        self.discard_osc = discard_osc

    def osc_discard_secs(self):
        '''
        Returns how long to drop the values that depend on an oscillator
        for after it is switched back on, in seconds.
        '''
        return self.discard_secs if self.discard_osc else 0

    def set_memory_limit(self, memory_limit):
        '''
        Shares memory_limit bytes, or None for no limit, among the sensors'
        histories, thinning them to fit if needed.
        '''
        self.memory_limit = memory_limit
        self._apply_limits()

    def _apply_limits(self):
        '''
        Fits every sensor's history to its share, after the limit or the
        number of sensors changes.  Shares shrink as sensors are added.
        '''
        limit = self.points_per_sensor()
        for e in self.entries:
            e.history.set_limit(limit)

    def minus_action(self, entry):
        '''
        What the '-' button does with the selected entry: 'disconnect' a
        connected fake sensor, 'remove' a disconnected or departed one, or
        None if nothing is selected, it is the controller's sensor or it is
        a real sensor that is running.
        '''
        if entry is None or entry is self.controller_entry:
            return None
        if entry.connected:
            return None if entry.is_real else 'disconnect'
        return 'remove'

    @staticmethod
    def plus_action(entry):
        '''
        What the '+' button does with the selected entry: 'reconnect' a
        disconnected fake sensor, otherwise 'add' a new fake sensor.  A
        departed real sensor reconnects by itself when it is found again.
        '''
        if (entry is not None and not entry.connected and
                not entry.is_real):
            return 'reconnect'
        return 'add'

    def shutdown(self):
        '''
        Stops and joins the scanner, then every reading and adapter thread,
        and releases any devices that were found but not used.  Safe to call
        more than once.
        '''
        # The scanner sends commands while opening devices, so it stops
        # first.
        if self.scanner is not None:
            self.scanner.stop()
            self.scanner.join()
            self.scanner = None

        threads = [e.thread for e in self.entries if e.thread is not None]
        threads += [t for t in self.adapters.values() if t not in threads]
        for t in threads:
            t.stop()
        for t in threads:
            t.join()
        for e in self.entries:
            e.thread = None
        self.adapters.clear()

        with self.usb_lock:
            found, self.found = self.found, []
            self.claimed.clear()
            self.adapter_events.clear()
        for _, obj in found:
            try:
                self.dispose(obj.usb_dev)
            except Exception:
                pass
