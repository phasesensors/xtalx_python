# Copyright (c) 2025 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import time
import logging

from . import xhtiss_091
from . import xhtiss_092
from .xti import Measurement
from .cal_page import CalPage


class XHTISSProber:
    def __init__(self, bus):
        self.bus = bus
        self.dead_fw_attempts = 0

    def probe(self):
        '''
        Probes the specified bus to see if there might be an XHTISS sensor
        connected there.  If a sensor is connected, an appropriate XHTISS comms
        object will be returned.  If no sensor is connected, None will be
        returned.  This method does not loop, retry or wait for a sensor to be
        attached.  If a communication failure such as a failed checksum or
        invalid response occurs, None will be returned rather than raising an
        exception.  The only exception is that an
        xhtiss_091.DeadFirmwareException can be raised if the sensor returns
        '????' ten times in a row which is the signature we expect from an
        0.9.1 firmware that has crashed hard, and of course any USB-based
        exception can be thrown if the SPI adapter we are talking to has a
        failure of some kind.

        This class does track repeated connection attempts and will log info-
        level messages if things go poorly.
        '''

        # Send a NOP command.  This will be interpreted as an unsupported
        # command by 0.9.1 firmware.
        tx_cmd = b'\x34\x00\x00'
        tx_cmd = tx_cmd + bytes([xhtiss_092.crc8(tx_cmd)])
        rsp = self.bus.transact(tx_cmd)
        if rsp == b'????':
            self.dead_fw_attempts += 1
            if self.dead_fw_attempts % 10 == 0:
                if self.dead_fw_attempts == 10:
                    logging.info('Repeated probe rsp: %s, 0.9.1 firmware '
                                 'likely dead', rsp)
                raise xhtiss_091.DeadFirmwareException()
            return None
        self.dead_fw_attempts = 0

        if rsp == b'\xAA\xBB??':
            return xhtiss_091.Comms(self.bus)

        # The response didn't look like 0.9.1 firmware, analyze it.
        if rsp[:3] != b'\xAA\x00\x34':
            logging.info('Response prefix mismatch probing comms, '
                         'expected: %s rsp: %s', b'\xAA\x00\x34', rsp)
            return None
        csum = xhtiss_092.crc8(rsp[0:3])
        if rsp[3] != csum:
            logging.info('Response checksum error probing comms, '
                         'expected: 0x%02X rsp: %s', csum, rsp)
            return None

        # The response was good for an 0.9.2 or higher firmware; we can
        # double-check the sticky status code.
        rsp = self.bus.transact(b'\x00\x00')
        if rsp[:2] != b'\xAA\x00':
            logging.info('Response prefix mismatch probing sticky status, '
                         'expected: %s rsp: %s', b'\xAA\x00', rsp)
            return None

        # Starting the comms synchronizes with the sensor and tests its
        # checksum handling, which noise can make fail in many ways.  Even a
        # USB error can be left to the next probe, which will see it again if
        # the SPI adapter has failed.
        try:
            return xhtiss_092.Comms(self.bus)
        except Exception as e:
            logging.info('Starting 0.9.2 comms failed: %s: %s',
                         type(e).__name__, e)
            return None


class XHTISS:
    '''
    This is a driver for the high-temperature XHTISS sensor with an SPI
    interface.
    '''
    def __init__(self, bus, comms):
        self.bus               = bus
        self.comms             = comms
        self._halt_yield       = True
        self.last_time_ns      = 0
        self.poll_interval_sec = 0

        (self.serial_num,
         self.fw_version_str,
         self.fw_version,
         self.git_sha1) = self._read_ids()

        self.cal_page = self.read_valid_calibration_page()

        self.report_id = None
        self.poly_psi  = None
        self.poly_temp = None
        if self.cal_page is not None:
            self.report_id = self.cal_page.get_report_id()
            self.poly_psi, self.poly_temp = self.cal_page.get_polynomials()

    def __str__(self):
        return 'XHTISS(%s)' % self.serial_num

    @classmethod
    def probe_bus(cls, bus, retry_interval_secs=1):
        '''
        Instantiates an XHTISSProber and continually probes the bus until an
        XHTISS device is detected.  Returns a new instance of the class this
        is called on (XHTISS or a subclass) that can be used to talk to the
        device.
        '''
        prober = XHTISSProber(bus)
        while True:
            comms = prober.probe()
            if comms:
                return cls(bus, comms)

            # If we are seeing the dead firmware signature, retry immediately.
            if prober.dead_fw_attempts == 0:
                time.sleep(retry_interval_secs)

    def _read_ids(self):
        data = self.comms._get_nvstore(0xCA01, 24)
        if data[0] == 0xFF or data[0] == 0x00:
            raise Exception('Invalid ID response from sensor, may not be '
                            'connected or powered.')
        serial_number = data.decode().strip('\x00')

        data = self.comms._get_nvstore(0xCA02, 10)
        fw_version_str = data.decode().strip('\x00')
        parts          = fw_version_str.split('.')
        fw_version = ((int(parts[0]) << 8) |
                      (int(parts[1]) << 4) |
                      (int(parts[2]) << 0))

        data = self.comms._get_nvstore(0xCA03, 48)
        git_sha1 = data.decode().strip('\x00')

        return serial_number, fw_version_str, fw_version, git_sha1

    def get_flash_params(self):
        data = self.comms._get_nvstore(0xC0EF, 4)
        t_c = data[0]
        p_c = data[1]
        sample_ms = (data[3] << 8) | (data[2] << 0)
        return t_c, p_c, sample_ms

    def set_flash_params(self, t_c, p_c, sample_ms):
        data = bytes([t_c, p_c, sample_ms & 0xFF, (sample_ms >> 8) & 0xFF])
        self.comms._set_nvstore(0xC0EF, data)

    def _read_cal_page_unit(self, offset):
        '''
        Reads the 4 bytes at offset in the calibration page.  Past the short
        part, which the firmware may not hold, it also checks the read's
        status, which the SPI protocol reports only afterwards, and raises
        PrevCommandUnrecognizedError if the sensor failed it.
        '''
        data = self.comms._get_nvstore(0x2000 + offset, 4)
        if offset >= CalPage.get_short_size():
            err = self.comms._read_err()
            if err != xhtiss_092.SPIErrorCode.OK:
                raise xhtiss_092.PrevCommandUnrecognizedError(err)
        return data

    def read_calibration_pages_raw(self):
        '''
        Returns the raw data bytes for the single calibration page stored in
        flash: the short part, and up to the page's len if that is longer,
        with 0xFF past what was read.
        '''
        return (CalPage.read_raw(
                self._read_cal_page_unit, 4,
                (xhtiss_092.PrevCommandUnrecognizedError,)),)

    def read_calibration_pages(self):
        '''
        Returns a CalPage struct for the single calibration page in sensor
        flash, even if the page is missing or corrupt.
        '''
        (cp_data,) = self.read_calibration_pages_raw()
        cp = CalPage.unpack(cp_data)
        return (cp,)

    def read_valid_calibration_page(self):
        '''
        Returns CalPage struct from the sensor flash.  Returns None if the
        calibration is not present or corrupted.
        '''
        (cp,) = self.read_calibration_pages()
        return cp if cp.is_valid() else None

    def read_measurement(self):
        '''
        Reads a single measurement from the sensor.  Returns a standard
        xti.Measurement object, with some extra attributes specific only to
        XHTISS sensors.  The _age_ms attribute, which is always present, tells
        us how long ago (from the sensor's perspective) the measurement was
        taken.  For firmware versions 0.9.2 and above, the _status attribute
        encodes the status of the P and T oscillators.  If the adapter through
        which we are talking to the sensor supports current monitoring, a
        _current_amps attribute will be added to the returned Measurement.
        '''
        rsp = self.comms.read_full()

        m = Measurement(self, None, rsp.pressure_psi, rsp.temperature_c,
                        rsp.pressure_hz, rsp.temperature_hz, None, None, None,
                        None, None, None, None, None, None)
        m._age_ms = rsp.age_ms
        if self.fw_version >= 0x092:
            m._status = rsp.status
        if self.bus.supports_measure_current():
            m._current_amps = self.bus.measure_current()
        return m

    def yield_measurements(self, poll_interval_sec=None, **_kwargs):
        if poll_interval_sec is None:
            poll_interval_sec = self.poll_interval_sec

        self._halt_yield = False
        while not self._halt_yield:
            try:
                m = self.read_measurement()
            except xhtiss_092.OpcodeMismatchError as e:
                logging.info('%s: Opcode mismatch: tx_cmd "%s" data "%s"',
                             self, e.tx_cmd.hex(), e.data.hex())
                continue
            except xhtiss_092.RXChecksumError as e:
                logging.info('%s: RX checksum error: tx_cmd "%s" data "%s" '
                             'exp 0x%02X', self, e.tx_cmd.hex(), e.data.hex(),
                             e.exp_csum)
                continue
            except Exception as e:
                logging.info('%s: Exception: %s', self, e)
                raise
            if m._age_ms > 25:
                continue

            yield m
            time.sleep(poll_interval_sec)

    def halt_yield(self):
        self._halt_yield = True

    def time_ns_increasing(self):
        '''
        Returns a time value in nanoseconds that is guaranteed to increase
        after every single call.  This function is not thread-safe.
        '''
        self.last_time_ns = t = max(time.time_ns(), self.last_time_ns + 1)
        return t
