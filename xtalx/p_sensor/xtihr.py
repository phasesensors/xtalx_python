# Copyright (c) 2026 by Phase Advanced Sensor Systems Corp.
from enum import IntEnum
import errno
import math

import btype
import usb

import xtalx.usbcmd
from .cal_page_hr import CalPageHiRes


CMD_EP       = 0x01
RSP_EP       = 0x81
TELEMETRY_EP = 0x82

# Feature flags.
XF_T_POWER_CONTROL  = (1 << 0)
XF_P_POWER_CONTROL  = (1 << 1)

# Power states.
XPS_T_ENABLED       = (1 << 0)
XPS_P_ENABLED       = (1 << 1)
XPS_LHP_ENABLED     = (1 << 2)


class Opcode(IntEnum):
    # Getters and setters for flash parameters.  These return whatever is in
    # the RAM copy of the parameters; the setters update only the RAM copy, but
    # take effect immediately.
    SET_SAMPLE_INTERVAL_MS  = 0x100
    GET_SAMPLE_INTERVAL_MS  = 0x101
    SET_IIR_ALPHA_SHIFT     = 0x102
    GET_IIR_ALPHA_SHIFT     = 0x103
    SET_LHP_PID_PARAMS      = 0x104
    GET_LHP_PID_PARAMS      = 0x105
    GET_FEATURES            = 0x106

    # Commands to erase the flash parameters or RAM parameters, and to save the
    # RAM parameters into flash.  Issuing a SAVE_PARAMS does not require you to
    # erase the flash params first.
    ERASE_FLASH_PARAMS      = 0x200
    ERASE_RAM_PARAMS        = 0x201
    SAVE_PARAMS             = 0x202

    # Enable or disable power to the P and T oscillators, when power control is
    # available.  No-op otherwise.  Power is on by default.
    SET_P_POWER             = 0x300
    SET_T_POWER             = 0x301
    GET_POWER_STATE         = 0x302

    # Returns information from the sensor's calibration page stored in flash.
    GET_CALIBRATION_PAGE    = 0x400


class Status(IntEnum):
    FLASH_ERASE_FAILED      = 100
    FLASH_WRITE_FAILED      = 101

    @staticmethod
    def rsp_to_status_str(rsp):
        try:
            s = '%s' % Status(rsp.status).name
        except ValueError:
            s = '%u' % rsp.status
        return s


class CommandException(xtalx.usbcmd.CommandException):
    def __init__(self, rsp, *args, **kwargs):
        msg = 'Command exception: %s (%s)' % (
                Status.rsp_to_status_str(rsp), rsp)
        super().__init__(rsp, *args, msg=msg, **kwargs)


class FlashEraseError(CommandException):
    pass


class FlashWriteError(CommandException):
    pass


# For a B-spline fit, the pressure or temperature is outside of the calibrated
# range.
TP_FLAG_OUT_OF_BOUNDS   = (1 << 0)

# Whether or not LHP telemetry is valid.
TP_FLAG_LHP_VALID       = (1 << 1)

# Whether or not the LHP PID loop is faulted due to temperature oscillator
# problems.
TP_FLAG_LHP_FAULTED     = (1 << 2)


class TelemetryPacket(btype.Struct, endian='<'):
    seq_num         = btype.uint32_t()
    flags           = btype.uint32_t()
    temp_hz         = btype.float64_t()
    temp_c          = btype.float64_t()
    pressure_hz     = btype.float64_t()
    pressure_psi    = btype.float64_t()
    lhp_power       = btype.float32_t()
    lhp_cP          = btype.float32_t()
    lhp_cI          = btype.float32_t()
    lhp_cD          = btype.float32_t()
    rsrv1           = btype.uint32_t()
    _EXPECTED_SIZE  = 60


class LHPPIDType(IntEnum):
    PID_RELATIVE    = 0
    PID_ABSOLUTE    = 1


class LHPPIDParams(btype.Struct, endian='<'):
    lhp_setpoint_hz = btype.float64_t()
    lhp_pid_kp      = btype.float64_t()
    lhp_pid_ki      = btype.float64_t()
    lhp_pid_kd      = btype.float64_t()
    lhp_pid_type    = btype.uint32_t()
    rsrv            = btype.uint32_t()
    _EXPECTED_SIZE  = 40


class Measurement:
    '''
    Object encapsulating the results of an XTI sensor measurement.  The
    following fields are defined:

        sensor - Reference to the XTI that generated the Measurement.
        temp_freq - Measured temperature crystal frequency.
        temp_c - Temperature measured in degrees Celsius.
        pressure_freq - Measured pressure crystal frequency.
        pressure_psi - Temperature-compensated pressure measured in PSI.
        flags - A set of validity and error flags.

    If a frequency is in underflow or overflow, its value will be -inf or +inf,
    respectively.  For a converted pressure or temperature, if any required
    frequency is in underflow or overflow, or if there is no calibration
    present, then the corresponding value will be None.
    '''
    def __init__(self, sensor, seq_num, flags, temp_freq, temp_c,
                 pressure_freq, pressure_psi, lhp_power, lhp_cP, lhp_cI, lhp_cD,
                 time_ns=None):
        # Sensor reports out-of-range frequencies or a missing calibration with
        # -inf in the converted value fields.
        if temp_c == -math.inf:
            temp_c = None
        if pressure_psi == -math.inf:
            pressure_psi = None

        self.sensor             = sensor
        self.seq_num            = seq_num
        self.flags              = flags
        self.temp_freq          = temp_freq
        self.temp_c             = temp_c
        self.pressure_freq      = pressure_freq
        self.pressure_psi       = pressure_psi
        self.lhp_power          = lhp_power
        self.lhp_cP             = lhp_cP
        self.lhp_cI             = lhp_cI
        self.lhp_cD             = lhp_cD
        self.time_ns            = time_ns or sensor.time_ns_increasing()

    @staticmethod
    def _from_packet(sensor, packet):
        tp = TelemetryPacket.unpack(packet)
        return Measurement(sensor, tp.seq_num, tp.flags, tp.temp_hz, tp.temp_c,
                           tp.pressure_hz, tp.pressure_psi, tp.lhp_power,
                           tp.lhp_cP, tp.lhp_cI, tp.lhp_cD)

    def tostring(self, verbose=False):
        s = '%s: ' % self.sensor
        if verbose:
            s += ('F 0x%04X tf %s t %s pf %s p %s' %
                  (self.flags, self.temp_freq, self.temp_c, self.pressure_freq,
                   self.pressure_psi))
        else:
            s += '%s PSI, %s C' % (self.pressure_psi, self.temp_c)

        return s

    def to_combined_stsdb_point(self, time_ns=None):
        time_ns = time_ns or self.time_ns
        p = {
            'time_ns'                   : time_ns,
            'pressure_psi'              : self.pressure_psi,
            'temp_c'                    : self.temp_c,
            'pressure_freq_hz'          : self.pressure_freq,
            'temp_freq_hz'              : self.temp_freq,
            'lores_pressure_psi'        : None,
            'lores_temp_c'              : None,
            'lores_pressure_freq_hz'    : None,
            'lores_temp_freq_hz'        : None,
        }
        return p

    def to_lhp2_stsdb_point(self, time_ns=None):
        time_ns = time_ns or self.time_ns
        return {
            'time_ns'   : time_ns,
            'cP'        : self.lhp_cP,
            'cI'        : self.lhp_cI,
            'cD'        : self.lhp_cD,
            'power'     : self.lhp_power,
        }


class XTIHR(xtalx.usbcmd.Device):
    def __init__(self, usb_dev):
        super().__init__(usb_dev, CMD_EP, RSP_EP, 2048, 256, git_sha1_index=6,
                         default_configuration=0x68)

        self._halt_yield = True

        self.features = self.get_features()

        cp = self.read_valid_calibration_page()
        if cp is not None:
            self.report_id = cp.get_report_id()
        else:
            self.report_id = None

    def __str__(self):
        return 'XTIHR(%s)' % self.serial_num

    def _exec_command(self, *args, **kwargs):
        try:
            return super()._exec_command(*args, **kwargs)
        except xtalx.usbcmd.CommandException as e:
            if e.rsp.status == Status.FLASH_ERASE_FAILED:
                raise FlashEraseError(e.rsp, e.rx_data) from e
            if e.rsp.status == Status.FLASH_WRITE_FAILED:
                raise FlashWriteError(e.rsp, e.rx_data) from e
            raise

    def get_features(self):
        '''
        Returns the set of features supported by the sensor.
        '''
        rsp, _ = self._exec_command(Opcode.GET_FEATURES)
        return rsp.params[0]

    def set_sample_interval_ms(self, ms):
        '''
        Sets the telemetry sample interval in milliseconds.  This is how
        frequently a new telemetry packet will be generated.  The new value is
        only stored in the RAM parameter copy.
        '''
        self._exec_command(Opcode.SET_SAMPLE_INTERVAL_MS, [ms])

    def get_sample_interval_ms(self):
        '''
        Returns the sample interval in millseconds, as stored in the RAM copy.
        '''
        rsp, _ = self._exec_command(Opcode.GET_SAMPLE_INTERVAL_MS)
        return rsp.params[0]

    def set_iir_alpha_shift(self, t_iir_alpha_shift, p_iir_alpha_shift):
        '''
        Sets the shift values for the T and P IIR filters.  The alpha value for
        the filter is equal to:

            alpha = 2 ** (-alpha_shift)

        That is, the shift values are a right-shift amount for the IIR filter
        fixed-point representation.  The default values are 11 for the T filter
        and 9 for the P filter.

        The new values are only stored in the RAM parameter copy.
        '''
        shift = (p_iir_alpha_shift << 8) | (t_iir_alpha_shift)
        self._exec_command(Opcode.SET_IIR_ALPHA_SHIFT, [shift])

    def get_iir_alpha_shift(self):
        '''
        Return (T, P), the alpha shift values for the T and P IIR filters, as
        stored in the RAM copy.
        '''
        rsp, _ = self._exec_command(Opcode.GET_IIR_ALPHA_SHIFT)
        p_alpha = (rsp.params[0] >> 8) & 0xFF
        t_alpha = (rsp.params[0] >> 0) & 0xFF
        return t_alpha, p_alpha

    def set_lhp_pid_params(self, setpoint_hz, pid_type, kP, kI, kD):
        '''
        Sets the target LHP frequency in Hz, the PID type (relative or absolute)
        and sets the coefficients for the PID loop.  The new values are only
        stored in the RAM parameter copy.
        '''
        params = LHPPIDParams(
                lhp_setpoint_hz=setpoint_hz,
                lhp_pid_kp=kP,
                lhp_pid_ki=kI,
                lhp_pid_kd=kD,
                lhp_pid_type=pid_type,
                rsrv=0)
        self._exec_command(Opcode.SET_LHP_PID_PARAMS, data=params.pack())

    def get_lhp_pid_params(self):
        '''
        Returns the LHP PID parameters from the RAM parameters.
        '''
        _, data = self._exec_command(Opcode.GET_LHP_PID_PARAMS)
        return LHPPIDParams.unpack(data)

    def erase_flash_params(self):
        '''
        Erases the parameters stored in flash by clearing the flash log.  This
        does not affect the RAM copy of flash parameters which is what the
        sensor uses for all of its runtime operations.  The next time the
        sensor is power-cycled, it will detect the blank flash parameters and
        use default values.
        '''
        self._exec_command(Opcode.ERASE_FLASH_PARAMS, [0xC0CAC01A])

    def erase_ram_params(self):
        '''
        Resets the RAM copy of the sensor parameters to the defaults.  This
        resets the filter IIR alpha values, disables LHP support and resets the
        telemetry sample interval.  The LHP heater is turned off.
        '''
        self._exec_command(Opcode.ERASE_RAM_PARAMS, [0xC1E0D0D0])

    def save_params(self):
        '''
        Burns the RAM copy of the sensor parameters into flash so that they will
        be used automatically if/when the sensor is power-cycled.
        '''
        self._exec_command(Opcode.SAVE_PARAMS, [0xCDEDBDBE])

    def set_p_oscillator_power(self, enabled):
        '''
        Enables or disables power to the P oscillator, on sensors that support
        oscillator power control; a no-op otherwise.
        '''
        self._exec_command(Opcode.SET_P_POWER, [int(enabled)])

    def set_t_oscillator_power(self, enabled):
        '''
        Enables or disables power to the T oscillator, on sensors that support
        oscillator power control; a no-op otherwise.
        '''
        self._exec_command(Opcode.SET_T_POWER, [int(enabled)])

    def get_power_state(self):
        '''
        Returns the power state of the sensor.
        '''
        rsp, _ = self._exec_command(Opcode.GET_POWER_STATE)
        return rsp.params[0]

    def read_valid_calibration_page(self):
        '''
        Returns CalPageHiRes struct from the sensor flash.  Returns None if the
        calibration is not present or corrupted.
        '''
        _, data = self._exec_command(Opcode.GET_CALIBRATION_PAGE)
        if data is None:
            return None

        # Sensor should never return an invalid cal page.  TODO: Log this
        # somewhere?
        cp = CalPageHiRes.unpack(data)
        if not cp.is_valid():
            return None

        return cp

    def read_measurement(self, timeout=2000):
        '''
        Synchronously read a single measurement from the sensor, blocking if no
        measurement is currently available.
        '''
        p = self.usb_dev.read(TELEMETRY_EP, 64, timeout=timeout)
        return Measurement._from_packet(self, p)

    def _yield_measurements(self, _do_reset, timeout):
        # Always discard the first measurement.
        while True:
            try:
                self.read_measurement(timeout=timeout)
                break
            except usb.core.USBError as e:
                if e.errno != errno.ETIMEDOUT:
                    raise

        while not self._halt_yield:
            try:
                yield self.read_measurement(timeout=timeout)
            except usb.core.USBError as e:
                if e.errno != errno.ETIMEDOUT:
                    raise

    def yield_measurements(self, do_reset=True, timeout=2000):
        '''
        Yields Measurement objects synchronously in the current thread,
        blocking while waiting for new measurements to be acquired.
        '''
        self._halt_yield = False
        yield from self._yield_measurements(do_reset, timeout=timeout)

    def halt_yield(self):
        '''
        Halts an ongoing yield_measurements() call, causing it to eventually
        terminate the generator loop.
        '''
        self._halt_yield = True
