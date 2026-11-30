# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's sensors and simulation, kept free of Qt so they can be tested
on their own.

Each sensor, simulated or real, has an entry holding its history and its
own reading thread.  Threads hand their readings over through the entry's
pending list; the GUI drains it from the Qt main thread.

Real sensors are XTIs, found on the USB bus by a scanner thread and claimed
greedily: every XTI that isn't already being read is opened and handed to
the GUI, which attaches it to its entry (a new one, or the existing entry
for its serial number if it was seen before) and starts its reader.  A
reader that hits any error marks its sensor as departed; the next scan
that finds the sensor again reconnects it.
'''
import math
import random
import sys
import threading
import time
import traceback

import usb.core
import usb.util

import xtalx.p_sensor
import xtalx.tools.usb
from xtalx.p_sensor import make_fake_polynomials
from xtalx.p_sensor.exception import XtalXException
from xtalx.tools.simulation import (PressureController, PressureSensor,
                                    PressureVessel)


SAMPLE_PERIOD_SECS = 0.1
FULL_SCALE_PSI     = 10000

# Real sensors.  All XtalX products share one USB vendor and product ID,
# so usb_kind() tells them apart; see there.  The bus is scanned every
# SCAN_PERIOD_SECS.  Readers use short USB timeouts so they
# notice a stop request promptly, and treat a sensor that sends nothing for
# STALL_SECS as departed.
XTALX_USB_IDS      = {'idVendor': 0x0483, 'idProduct': 0xA34E}
XTALX_DEVICE_CLASS = 0xFF
LEGACY_SUBCLASS    = 0x00
XTI_SUBCLASS       = 0x0E
XTI_PRODUCT        = 'XtalX'
SCAN_PERIOD_SECS   = 1
READ_TIMEOUT_MS    = 100
STALL_SECS         = 2

# An XTI posts each measurement to its telemetry endpoint whether or not the
# host is reading, and the endpoint has no queue to flush.  The endpoint is
# double-buffered: while nobody reads, one buffer holds the first
# measurement posted, which may be long out of date, and the other keeps
# being replaced by the newest.  So a reader discards the first measurement
# it reads; the second is current.
STALE_READS        = 1

KIND_FAKE = 'fake'
KIND_XTI  = 'xti'

# Each new fake sensor gets errors drawn uniformly from these ranges: an
# offset and a slope (relative to ambient) giving up to about 1.5 PSI of
# error at full scale, plus a little noise.
P_OFFSET_PSI = 0.5
P_SLOPE      = 1e-4
T_OFFSET_C   = 0.1
P_NOISE_PSI  = 0.05
T_NOISE_C    = 0.005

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


def usb_kind(dev):
    '''
    Returns KIND_XTI if dev, a USB device with the XtalX vendor and product
    ID, is an XTI, else None.  All XtalX devices are vendor-specific (class
    0xFF).  Current firmware gives each product its own device sub-class,
    0x0E for XTIs, so no string needs reading.  Older firmware for several
    products used sub-class 0x00, and only the product string ("XtalX" for
    an XTI) tells them apart; reading it costs USB traffic, so it is read
    only then.
    '''
    if dev.bDeviceClass != XTALX_DEVICE_CLASS:
        return None
    if dev.bDeviceSubClass == XTI_SUBCLASS:
        return KIND_XTI
    if dev.bDeviceSubClass == LEGACY_SUBCLASS:
        return KIND_XTI if dev.product == XTI_PRODUCT else None
    return None


def claim_interfaces(dev):
    '''
    Claims every interface of dev's active configuration, so that this
    program has the device to itself.  Raises a USBError (access denied)
    if another program has already claimed one.
    '''
    for intf in dev.get_active_configuration():
        usb.util.claim_interface(dev, intf.bInterfaceNumber)


def _nan(v):
    return math.nan if v is None else v


class Sample:
    '''
    One row of a sensor's history.  t is in seconds since the monitor
    started; the values are NaN where the reading was out of range, and all
    of them are NaN for the gap marking a disconnection.
    '''
    __slots__ = ('t', 'pressure_psi', 'temp_c', 'pressure_freq', 'temp_freq')

    def __init__(self, t, pressure_psi, temp_c, pressure_freq, temp_freq):
        self.t             = t
        self.pressure_psi  = pressure_psi
        self.temp_c        = temp_c
        self.pressure_freq = pressure_freq
        self.temp_freq     = temp_freq

    @staticmethod
    def gap(t):
        return Sample(t, math.nan, math.nan, math.nan, math.nan)

    def is_gap(self):
        values = (self.pressure_psi, self.temp_c, self.pressure_freq,
                  self.temp_freq)
        return all(math.isnan(v) for v in values)


class SensorStalled(Exception):
    pass


# Errors that unplugging a sensor, or a failing one, produce.  A reader that
# hits one reports its departure in one line; any other exception is a bug
# and gets a traceback.
DEPARTURE_ERRORS = (usb.core.USBError, SensorStalled)

# Errors from identifying, opening or claiming a USB device that is being
# unplugged (macOS can list one for a moment after it has gone), still
# enumerating, or held by another program.
SCAN_ERRORS = (usb.core.USBError, ValueError, XtalXException)


class ReaderThread(threading.Thread):
    '''
    Reads a sensor until stop() is called or reading fails.  Any exception
    from read_loop() ends the thread with error set and a gap posted to the
    entry: the sensor has departed.  The thread is not a daemon, so it must
    be stopped and joined before the program exits.
    '''
    def __init__(self, entry):
        super().__init__(name='Sensor %s' % entry.name)
        self.entry      = entry
        self.stop_event = threading.Event()
        self.error      = None

    def stop(self):
        self.stop_event.set()

    def run(self):
        try:
            self.read_loop()
        except Exception as e:
            self.error = e
            if isinstance(e, DEPARTURE_ERRORS):
                print('%s departed: %s' % (self.entry.name, e),
                      file=sys.stderr)
            else:
                print('%s departed:' % self.entry.name, file=sys.stderr)
                traceback.print_exception(e, file=sys.stderr)
            self.entry.post_gap()
        finally:
            self.cleanup()

    def read_loop(self):
        raise NotImplementedError

    def cleanup(self):
        pass


class SensorThread(ReaderThread):
    '''
    Samples a fake sensor every period seconds.  The first sample comes after
    a random delay of up to one period, so that sensors sample at different
    points in each period, as independent real sensors do.  For each sample
    it calls before_sample(), then posts the reading to the entry.
    '''
    def __init__(self, entry, before_sample, period, rng):
        super().__init__(entry)
        self.before_sample = before_sample
        self.period        = period
        self.phase         = rng.uniform(0, period)

    def read_loop(self):
        deadline = time.monotonic() + self.phase
        while not self.stop_event.wait(max(0, deadline - time.monotonic())):
            self.before_sample(self.entry)
            self.entry.post(self.entry.sensor.read_measurement())

            # Skip any periods we missed rather than sampling in a burst.
            deadline += self.period
            now = time.monotonic()
            if deadline < now:
                deadline += math.ceil((now - deadline) / self.period) * \
                    self.period


class XtiThread(ReaderThread):
    '''
    Reads an XTI's measurements as the sensor sends them, at its own update
    rate, stamping each with the time it arrived.  Reads time out after
    READ_TIMEOUT_MS so the thread can notice stop(); a sensor that sends
    nothing for STALL_SECS has departed, as has one whose read fails.  The
    USB device is released when the thread ends.

    The first STALE_READS measurements read may have been posted long
    before, so they are discarded.
    '''
    def __init__(self, entry, dispose):
        super().__init__(entry)
        self.dispose = dispose

    def read_loop(self):
        xti   = self.entry.sensor
        last  = time.monotonic()
        stale = STALE_READS
        while not self.stop_event.is_set():
            try:
                m = xti.read_measurement(timeout=READ_TIMEOUT_MS)
            except usb.core.USBTimeoutError as e:
                if time.monotonic() - last >= STALL_SECS:
                    raise SensorStalled('No measurement for %g seconds.'
                                        % STALL_SECS) from e
                continue
            last = time.monotonic()
            if stale:
                stale -= 1
                continue
            self.entry.post(m, xti.time_ns_increasing())

    def cleanup(self):
        try:
            self.dispose(self.entry.sensor.usb_dev)
        except Exception:
            pass


class UsbScanner(threading.Thread):
    '''
    Calls monitor.scan_usb() every period seconds until stopped.
    '''
    def __init__(self, monitor, period):
        super().__init__(name='USB scanner')
        self.monitor    = monitor
        self.period     = period
        self.stop_event = threading.Event()

    def stop(self):
        self.stop_event.set()

    def run(self):
        while True:
            try:
                self.monitor.scan_usb(self.stop_event)
            except Exception:
                traceback.print_exc()
            if self.stop_event.wait(self.period):
                return


class SensorEntry:
    '''
    A sensor known to the monitor, connected or not.  Its history stays
    after it disconnects and resumes in the same series if it reconnects.
    kind is KIND_FAKE or KIND_XTI.  error is the exception that made the
    sensor depart, if it did.

    history is only touched by the thread that calls drain() (the GUI);
    the reading thread only appends to pending, under the lock.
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
        self.history   = []
        self.color     = None

    @property
    def is_real(self):
        return self.kind != KIND_FAKE

    @property
    def connected(self):
        return self.thread is not None

    def post(self, m, time_ns=None):
        '''
        Queues a Measurement from the reading thread, taken at time_ns
        (by default m.time_ns).
        '''
        if time_ns is None:
            time_ns = m.time_ns
        s = Sample(self.monitor.ns_to_t(time_ns), _nan(m.pressure_psi),
                   _nan(m.temp_c), _nan(m.pressure_freq), _nan(m.temp_freq))
        with self.lock:
            self.pending.append(s)

    def post_gap(self):
        with self.lock:
            self.pending.append(Sample.gap(self.monitor.now_t()))

    def drain(self):
        '''
        Moves the queued samples into history and returns them.
        '''
        with self.lock:
            new, self.pending = self.pending, []
        self.history.extend(new)
        return new

    def latest(self):
        '''
        Returns the newest sample in history, or None.
        '''
        return self.history[-1] if self.history else None


class Monitor:
    '''
    The monitor's sensors.

    Fake sensors all measure one PressureVessel, whose pressure the
    simulated PressureController controls using one of them.  The first
    fake sensor added becomes the controller's, and the controller's sensor
    can't be disconnected or removed.  Fake sensors are named FAKE-1,
    FAKE-2, ... in the order they are added, and names are never reused.
    The controller is polled from its sensor's thread, just before that
    thread reads the sensor, so that one sensor is never read from two
    threads at once (FakeSensor.time_ns_increasing() isn't thread-safe).

    Real sensors are XTIs, named by their serial numbers.  After
    start_scanning(), a scanner thread claims every XTI it finds that the
    monitor isn't already reading and queues it; the GUI thread calls
    attach_found() to start reading the queued ones and poll_departures()
    to finish off readers that have failed.  A real sensor can't be
    disconnected by the user while it is running.

    find_usb, make_xti, claim and dispose are the functions used to find
    candidate USB devices, open one as an XTI, claim its interfaces and
    release a USB device; tests replace them.  All methods except
    scan_usb() are called from one thread (the GUI's).
    '''
    def __init__(self, period=SAMPLE_PERIOD_SECS, seed=None,
                 full_scale_psi=FULL_SCALE_PSI, find_usb=None,
                 make_xti=xtalx.p_sensor.XTI, claim=claim_interfaces,
                 dispose=usb.util.dispose_resources):
        self.period            = period
        self.rng               = random.Random(seed)
        self.polys             = make_fake_polynomials(full_scale_psi)
        self.t0_ns             = time.time_ns()
        self.vessel            = PressureVessel()
        self.controller        = None
        self.controller_entry  = None
        self.ctl_lock          = threading.Lock()
        self.entries           = []
        self.next_index        = 1

        self.find_usb = find_usb or (
            lambda: xtalx.tools.usb.find(find_all=True, **XTALX_USB_IDS))
        self.make_xti = make_xti
        self.claim    = claim
        self.dispose  = dispose
        self.scanner  = None

        # claimed maps the serial number of each XTI that is queued or being
        # read to its USB (bus, address); found holds the XTIs the scanner
        # has opened for the GUI to attach.  Both are shared with the
        # scanner thread, under usb_lock.
        self.usb_lock = threading.Lock()
        self.claimed  = {}
        self.found    = []

        # USB addresses the scanner failed to identify or open, so that each
        # failure is reported only once.  Only the scanner thread uses it.
        self.scan_failed = set()

    def ns_to_t(self, time_ns):
        return (time_ns - self.t0_ns) / 1e9

    def now_t(self):
        return self.ns_to_t(time.time_ns())

    # Fake sensors.
    def add_sensor(self):
        '''
        Creates and connects a new fake sensor with random errors and
        returns its entry.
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
        self.entries.append(entry)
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
        Starts looking for XTIs every period seconds.
        '''
        assert self.scanner is None
        self.scanner = UsbScanner(self, period)
        self.scanner.start()

    def scan_usb(self, stop_event=None):
        '''
        Opens and claims every XTI on the bus that isn't already queued or
        being read, and queues it for attach_found().  Devices the monitor
        already owns are recognised by their USB address and left untouched.
        A device that can't be identified, opened or claimed (e.g. because
        another program is using it) is skipped, reported only the first
        time, and tried again on the next scan.  Called from the scanner
        thread.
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
                if usb_kind(dev) is None:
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
                xti = self.make_xti(dev)
                xti._set_measurement_config()
                self.claim(dev)
            except Exception as e:
                self._scan_failed(addr, e)
                with self.usb_lock:
                    del self.claimed[sn]
                self.dispose(dev)
                continue

            self.scan_failed.discard(addr)
            with self.usb_lock:
                self.found.append(xti)

        # Forget failures at addresses that have gone, so a new device there
        # is reported.
        self.scan_failed &= present

    def _scan_failed(self, addr, e):
        '''
        Reports a failure to identify or open the device at USB address addr
        the first time it happens there: in one line for the usual errors,
        with a traceback for anything else.
        '''
        if addr in self.scan_failed:
            return
        self.scan_failed.add(addr)
        if isinstance(e, SCAN_ERRORS):
            print('Skipping XtalX USB device at bus %u address %u: %s'
                  % (addr[0], addr[1], e), file=sys.stderr)
        else:
            print('Skipping XtalX USB device at bus %u address %u:'
                  % addr, file=sys.stderr)
            traceback.print_exception(e, file=sys.stderr)

    def attach_found(self):
        '''
        Starts reading the XTIs the scanner has queued.  An XTI seen before
        reconnects to its existing entry; otherwise a new entry is added.
        Returns a list of (entry, is_new) pairs.
        '''
        with self.usb_lock:
            found, self.found = self.found, []

        attached = []
        for xti in found:
            entry = self.find_entry(xti.serial_num, KIND_XTI)
            is_new = entry is None
            if is_new:
                entry = SensorEntry(self, xti.serial_num, xti, KIND_XTI)
                self.entries.append(entry)
            else:
                entry.sensor = xti
            entry.error  = None
            entry.thread = XtiThread(entry, self.dispose)
            entry.thread.start()
            attached.append((entry, is_new))
        return attached

    def find_entry(self, name, kind):
        for e in self.entries:
            if e.name == name and e.kind == kind:
                return e
        return None

    def poll_departures(self):
        '''
        Finishes off the reading threads that have ended by themselves,
        recording why in entry.error.  Returns the entries that departed.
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
        return departed

    def _release(self, entry):
        '''
        Lets the scanner claim a real sensor's serial number again.
        '''
        if entry.is_real:
            with self.usb_lock:
                self.claimed.pop(entry.name, None)

    # Both kinds.
    def disconnect(self, entry):
        '''
        Stops reading a sensor and marks a gap in its history.
        '''
        if entry is self.controller_entry:
            raise ValueError("Can't disconnect the controller's sensor.")
        t = entry.thread
        if t is None:
            return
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
        Stops and joins the scanner, then every reading thread, and releases
        any XTIs that were found but not attached.  Safe to call more than
        once.
        '''
        # The scanner sends commands while opening XTIs, so it stops first.
        if self.scanner is not None:
            self.scanner.stop()
            self.scanner.join()
            self.scanner = None

        threads = [e.thread for e in self.entries if e.thread is not None]
        for t in threads:
            t.stop()
        for t in threads:
            t.join()
        for e in self.entries:
            e.thread = None

        with self.usb_lock:
            found, self.found = self.found, []
            self.claimed.clear()
        for xti in found:
            try:
                self.dispose(xti.usb_dev)
            except Exception:
                pass
