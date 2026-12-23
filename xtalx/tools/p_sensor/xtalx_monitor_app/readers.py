# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The threads that read the monitor's sensors: a SensorThread for each fake
sensor, an XtiThread for each XTI (an XtiHiResThread if it runs the hi-res
firmware), and a SpiaThread or an MbaThread for each SPIA or MBA, which
finds and reads the XHTISS or XHTIS-2 wired to it; plus the UsbScanner
thread, which looks for new XTIs, SPIAs and MBAs.  Each reports to its
entry, or to the Monitor, which runs them all.
'''
import math
import sys
import threading
import time
import traceback

import usb.core

from xtalx.p_sensor.exception import XtalXException
from xtalx.p_sensor.xhtiss_091 import DeadFirmwareException
from xtalx.p_sensor.xhtiss_092 import (OpcodeMismatchError, ProtocolError,
                                       RXChecksumError)
from xtalx.p_sensor.xtihr import (XF_P_POWER_CONTROL, XF_T_POWER_CONTROL,
                                  XPS_P_ENABLED, XPS_T_ENABLED)
from xtalx.tools.modbus import ModbusException, ResponseTimeoutException
from xtalx.usbcmd import CommandException


# XTI readers use short USB timeouts so they notice a stop request
# promptly, and treat a sensor that sends nothing for STALL_SECS as
# departed.
READ_TIMEOUT_MS    = 100
STALL_SECS         = 2

# An XTI posts each measurement to its telemetry endpoint whether or not the
# host is reading, and the endpoint has no queue to flush.  The endpoint is
# double-buffered: while nobody reads, one buffer holds the first
# measurement posted, which may be long out of date, and the other keeps
# being replaced by the newest.  So a reader discards the first measurement
# it reads; the second is current.
STALE_READS        = 1

# An XTIHR sends a measurement every sample interval, a parameter the user
# can set (see xtihr_param_tool) with no upper limit.  One that sends
# nothing for STALL_SECS or STALL_INTERVALS sample intervals, whichever is
# longer, has departed.
STALL_INTERVALS    = 3

# The oscillators of a sensor, temperature and pressure; the features flag
# that says an XTIHR's hardware can switch each on and off; and the power
# state flag that says it is on.
OSCILLATORS        = ('T', 'P')
OSC_FEATURES       = {'T': XF_T_POWER_CONTROL, 'P': XF_P_POWER_CONTROL}
OSC_STATES         = {'T': XPS_T_ENABLED, 'P': XPS_P_ENABLED}

# Sensors on adapters.  A sensor needs VEXT_SETTLE_SECS after its power is
# switched on before it answers.  An adapter with no working sensor tries
# again every SENSOR_RETRY_SECS.
VEXT_SETTLE_SECS   = 0.1
SENSOR_RETRY_SECS  = 1

# XHTISS sensors on SPIAs.  A SPIA whose sensor has crashed (0.9.1 firmware
# answering '????') switches its power off for POWER_CYCLE_SECS to restart
# it.  A sensor that gives no new reading for XHTISS_STALL_SECS is lost.
# An XHTISS takes a reading every sample_ms (in its flash parameters,
# normally 250 ms); its reader sleeps until POLL_EARLY_SECS before the next
# reading is due, then polls every POLL_INTERVAL_SECS (plus the time a poll
# takes, about 8 ms) until it arrives.
POWER_CYCLE_SECS   = 5
XHTISS_STALL_SECS  = 2
DEFAULT_SAMPLE_MS  = 250
POLL_EARLY_SECS    = 0.02
POLL_INTERVAL_SECS = 0.002

# XHTIS-2 sensors on MBAs.  An XHTIS-2 has no sample period: each time it is
# asked, it gives the frequencies as they are then.  It is polled every
# XHTISM_POLL_SECS, and one that gives no reading for XHTISM_STALL_SECS is
# lost.
XHTISM_POLL_SECS   = 0.1
XHTISM_STALL_SECS  = 2


class SensorStalled(Exception):
    pass


class Stopping(Exception):
    '''
    Raised inside an adapter's thread to unwind it when it has been told to
    stop.
    '''


# Errors that unplugging a sensor, or a failing one, produce.  A reader that
# hits one reports its departure in one line; any other exception is a bug
# and gets a traceback.
DEPARTURE_ERRORS = (usb.core.USBError, SensorStalled)

# Errors that noise on the SPI lines causes in an XHTISS transaction; the
# reader just tries again.
NOISE_ERRORS = (OpcodeMismatchError, RXChecksumError, ProtocolError)


def report_error(what, e, expected):
    '''
    Reports an error on stderr: in one line, "what: e", if e is one of the
    expected exception types, otherwise with a traceback.
    '''
    if isinstance(e, expected):
        print('%s: %s' % (what, e), file=sys.stderr)
    else:
        print('%s:' % what, file=sys.stderr)
        traceback.print_exception(e, file=sys.stderr)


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
            report_error('%s departed' % self.entry.name, e,
                         DEPARTURE_ERRORS)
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

    def stall_secs(self):
        '''
        Returns how long the sensor may send nothing before it has departed.
        '''
        return STALL_SECS

    def send_commands(self):
        '''
        Called before each read, to send the sensor any commands.
        '''

    def read_loop(self):
        xti   = self.entry.sensor
        last  = time.monotonic()
        stale = STALE_READS
        while not self.stop_event.is_set():
            self.send_commands()
            try:
                m = xti.read_measurement(timeout=READ_TIMEOUT_MS)
            except usb.core.USBTimeoutError as e:
                stall_secs = self.stall_secs()
                if time.monotonic() - last >= stall_secs:
                    raise SensorStalled('No measurement for %g seconds.'
                                        % stall_secs) from e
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


class XtiHiResThread(XtiThread):
    '''
    Reads an XTIHR, an XTI running the hi-res firmware, as XtiThread does,
    but allowing for its sample interval before deciding that it has
    departed (see STALL_INTERVALS).

    It also switches the oscillators' power, on a sensor that can (see
    OSC_FEATURES).  Only this thread sends the sensor commands, so
    set_osc_power(), called from the GUI thread, just notes what is wanted,
    and send_commands() sends it between reads.  The thread starts by asking
    the sensor which of its oscillators are on, and leaves them as they are.
    '''
    def __init__(self, entry, dispose):
        super().__init__(entry, dispose)
        self.interval_secs = 0

        # Whether each oscillator that the sensor can switch is on, and
        # whether it should be; empty until the thread has asked the sensor.
        # osc_wanted is shared, under osc_lock.
        self.osc_lock   = threading.Lock()
        self.osc_on     = {}
        self.osc_wanted = {}

    def osc_power(self):
        '''
        Returns a dictionary of whether each of OSCILLATORS that the sensor
        can switch is on (or is about to be).
        '''
        with self.osc_lock:
            return dict(self.osc_wanted)

    def set_osc_power(self, osc, on):
        '''
        Has the thread switch osc, one of those in osc_power(), on or off.
        '''
        with self.osc_lock:
            self.osc_wanted[osc] = on

    def read_osc_power(self):
        '''
        Asks the sensor which of the oscillators it can switch are on.
        '''
        xtihr = self.entry.sensor
        oscs  = [osc for osc in OSCILLATORS
                 if xtihr.features & OSC_FEATURES[osc]]
        if oscs:
            state       = xtihr.get_power_state()
            self.osc_on = {osc: bool(state & OSC_STATES[osc]) for osc in oscs}
            with self.osc_lock:
                self.osc_wanted = dict(self.osc_on)

    def send_commands(self):
        xtihr   = self.entry.sensor
        setters = {'T': xtihr.set_t_oscillator_power,
                   'P': xtihr.set_p_oscillator_power}
        for osc, on in self.osc_power().items():
            if on == self.osc_on[osc]:
                continue
            try:
                setters[osc](on)
                self.osc_on[osc] = on
                self.entry.osc_switched(osc, on)
            except CommandException as e:
                # Go back to showing what it was, rather than try for ever.
                report_error('%s: switching the %s oscillator %s failed' %
                             (self.entry.name, osc, 'on' if on else 'off'),
                             e, CommandException)
                self.set_osc_power(osc, self.osc_on[osc])

    def stall_secs(self):
        return max(STALL_SECS, STALL_INTERVALS * self.interval_secs)

    def read_loop(self):
        self.interval_secs = (self.entry.sensor.get_sample_interval_ms() /
                              1000)
        self.entry.filter_coefs = self.entry.sensor.get_iir_alpha_shift()
        self.read_osc_power()
        super().read_loop()


class AdapterThread(threading.Thread):
    '''
    Runs an adapter, a USB device with a sensor wired to its terminals:
    switches on the power (VEXT) to the sensor, then repeatedly looks for
    one there and reads it while it lasts.  A subclass for each kind of
    adapter knows how to find its sensors and read them.  sensor_kind is
    the kind of entry they get.

    When a sensor is found, the thread asks the GUI thread to attach it to
    its entry (through monitor.post_adapter_event()) and waits until it has.
    It then reads the sensor until read_sensor() raises an error, which
    loses the sensor: its history gets a gap, the GUI thread is told, and
    the thread starts looking for a sensor again.

    Only a USB error, from the adapter itself, ends the thread: the adapter
    has departed, error is set, and its USB device is released.  stop() ends
    the thread's waits at once; only a sensor operation already under way
    finishes first.  The longest is opening a sensor, which reads its
    calibration in about half a second.
    '''
    # The errors that lose a sensor and are reported in one line.
    LOST_ERRORS = (SensorStalled, XtalXException)

    def __init__(self, monitor, adapter, sensor_kind):
        super().__init__(name='Adapter %s' % adapter.serial_num)
        self.monitor      = monitor
        self.adapter      = adapter
        self.sensor_kind  = sensor_kind
        self.stop_event   = threading.Event()
        self.attached     = threading.Event()
        self.error        = None
        self.entry        = None
        self.problem      = None
        self.noise_errors = 0
        self.last_time_ns = 0

    def stop(self):
        self.stop_event.set()

    def wait(self, secs):
        if self.stop_event.wait(secs):
            raise Stopping()

    def run(self):
        try:
            self.adapter.set_vext(True)
            self.wait(VEXT_SETTLE_SECS)
            while True:
                sensor = self.find_sensor()
                self.attach(sensor)
                try:
                    self.read_sensor(sensor)
                except (usb.core.USBError, Stopping):
                    raise
                except Exception as e:
                    self.lose(e)
                self.wait(SENSOR_RETRY_SECS)
        except Stopping:
            pass
        except Exception as e:
            self.error = e
            report_error('%s departed' % self.adapter.serial_num, e,
                         DEPARTURE_ERRORS)
            if self.entry is not None:
                self.entry.post_gap()
        finally:
            try:
                self.monitor.dispose(self.adapter.usb_dev)
            except Exception:
                pass

    def find_sensor(self):
        '''
        Returns a sensor on the adapter's terminals, opened, looking for one
        until there is one.
        '''
        raise NotImplementedError

    def read_sensor(self, sensor):
        '''
        Posts sensor's readings to its entry until something goes wrong.
        '''
        raise NotImplementedError

    def report_problem(self, e, expected):
        '''
        Reports error e, met looking for a sensor, unless it is the same as
        the last one.
        '''
        problem = '%s: %s' % (type(e).__name__, e)
        if problem != self.problem:
            self.problem = problem
            report_error('%s: no sensor' % self.adapter.serial_num, e,
                         expected)

    def attach(self, sensor):
        '''
        Has the GUI thread attach sensor to its entry, and waits until it
        has.
        '''
        self.problem = None
        self.attached.clear()
        self.monitor.post_adapter_event(('attach', self, sensor))
        while not self.attached.wait(0.05):
            if self.stop_event.is_set():
                raise Stopping()

    def stamp(self, time_ns):
        '''
        Returns time_ns, nudged if needed so stamps always increase.
        '''
        self.last_time_ns = max(time_ns, self.last_time_ns + 1)
        return self.last_time_ns

    def lose(self, e):
        '''
        Gives up on the current sensor after error e.
        '''
        entry      = self.entry
        self.entry = None
        entry.post_gap()
        report_error('%s lost' % entry.name, e, self.LOST_ERRORS)
        self.monitor.post_adapter_event(('lost', self, entry, e))


class SpiaThread(AdapterThread):
    '''
    Runs one SPIA, and the XHTISS wired to it.

    There may be no sensor, or no working one, on the SPIA's terminals: then
    the thread probes again every SENSOR_RETRY_SECS, reporting each new kind
    of problem once (no answer to a probe is not a problem).  It probes
    again at once after a '????', though, until the prober decides whether
    the sensor's (0.9.1) firmware has crashed; if it has, the thread
    switches the sensor's power off for POWER_CYCLE_SECS and back on, which
    may restart it, and keeps probing.

    Errors caused by noise on the SPI lines while reading the sensor are
    retried.  Any other error from it, or no new reading for
    XHTISS_STALL_SECS, loses it.
    '''
    def power_cycle(self):
        '''
        Switches off the sensor's power for POWER_CYCLE_SECS, then on again
        and waits for the sensor to start.
        '''
        self.adapter.set_vext(False)
        self.wait(POWER_CYCLE_SECS)
        self.adapter.set_vext(True)
        self.wait(VEXT_SETTLE_SECS)

    def find_sensor(self):
        '''
        Returns an XHTISS on the SPIA's terminals, probing for one until one
        answers and opens.
        '''
        prober = self.monitor.make_prober(self.adapter)
        while True:
            dead = False
            try:
                comms = prober.probe()
                if comms is not None:
                    return self.monitor.make_xhtiss(self.adapter, comms)
            except usb.core.USBError:
                raise
            except Exception as e:
                dead = isinstance(e, DeadFirmwareException)
                self.report_problem(e, XtalXException)
            if dead:
                self.power_cycle()
            elif prober.dead_fw_attempts:
                self.wait(0)
            else:
                self.wait(SENSOR_RETRY_SECS)

    def read_sensor(self, sensor):
        '''
        Posts each new reading of the XHTISS to its entry until something
        goes wrong.  A reading is new if it was taken (its arrival time less
        its age) more than half a sample period after the last one; each is
        stamped with the time it was taken.
        '''
        try:
            t_c, p_c, sample_ms = sensor.get_flash_params()
            self.entry.filter_coefs = (t_c, p_c)
        except NOISE_ERRORS:
            sample_ms = 0
        period   = (sample_ms or DEFAULT_SAMPLE_MS) / 1000
        last_new = time.monotonic()
        taken    = None
        while True:
            if time.monotonic() - last_new >= XHTISS_STALL_SECS:
                raise SensorStalled('No new reading for %g seconds.'
                                    % XHTISS_STALL_SECS)
            try:
                m = sensor.read_measurement()
            except NOISE_ERRORS:
                self.noise_errors += 1
                self.wait(POLL_INTERVAL_SECS)
                continue
            now     = time.monotonic()
            now_ns  = time.time_ns()
            age     = m._age_ms / 1000
            m_taken = now - age
            if taken is not None and m_taken - taken <= period / 2:
                self.wait(POLL_INTERVAL_SECS)
                continue

            taken    = m_taken
            last_new = now
            self.entry.post(m, self.stamp(now_ns - m._age_ms * 1000000))
            self.wait(max(0, period - age - POLL_EARLY_SECS))


class MbaThread(AdapterThread):
    '''
    Runs one MBA (USB-to-Modbus adapter), and the XHTIS-2 wired to it.

    The XHTIS-2 is expected to have the Modbus settings it is shipped with.
    If none answers, the thread tries again every SENSOR_RETRY_SECS,
    reporting each new kind of problem once (no answer is not a problem).
    Modbus errors while reading the sensor are retried at the next poll.
    Any other error from it, or no reading for XHTISM_STALL_SECS, loses it.
    '''
    LOST_ERRORS = AdapterThread.LOST_ERRORS + (ModbusException,)

    def find_sensor(self):
        while True:
            try:
                return self.monitor.make_xhtism(self.adapter)
            except usb.core.USBError:
                raise
            except ResponseTimeoutException:
                pass
            except Exception as e:
                self.report_problem(e, self.LOST_ERRORS)
            self.wait(SENSOR_RETRY_SECS)

    def read_sensor(self, sensor):
        '''
        Posts a reading of the XHTIS-2 to its entry every XHTISM_POLL_SECS
        until something goes wrong.
        '''
        try:
            self.entry.filter_coefs = sensor.get_coefficients()
        except ModbusException:
            self.noise_errors += 1
        due = last = time.monotonic()
        while True:
            try:
                m    = sensor.read_measurement()
                last = time.monotonic()
                self.entry.post(m, self.stamp(time.time_ns()))
            except ModbusException:
                self.noise_errors += 1
            now = time.monotonic()
            if now - last >= XHTISM_STALL_SECS:
                raise SensorStalled('No reading for %g seconds.'
                                    % XHTISM_STALL_SECS)
            # Skip any polls we missed rather than polling in a burst.
            due = max(due + XHTISM_POLL_SECS, now)
            self.wait(due - now)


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
