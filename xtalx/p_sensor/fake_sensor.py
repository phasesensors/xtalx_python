# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import abc
import random
import threading
import time

import numpy
from numpy.polynomial import polynomial, polyutils

from xtalx.tools.math import PolynomialFit1D, PolynomialFit2D


# Ambient conditions: the default readings, and the point where the
# simulated measurement error is just its offset.
AMBIENT_PSI = 13.5
AMBIENT_C   = 22

# How far a crystal frequency may stray outside its polynomial's calibration
# window, as a fraction of the window's width, before a simulated sensor
# reports it as out of range.  The margin allows for readings near the
# ends of the window.
WINDOW_MARGIN = 0.1


class Measurement:
    '''
    Object encapsulating a single FakeSensor measurement.  The following
    fields are defined:

        sensor - Reference to the FakeSensor that generated the Measurement.
        time_ns - Time of the measurement in nanoseconds since the epoch.
        pressure_psi - Pressure computed from the crystal frequencies using
            the sensor's pressure polynomial, plus the sensor's simulated
            pressure error and noise.
        temp_c - Temperature computed from the temperature crystal frequency
            using the sensor's temperature polynomial, plus the sensor's
            simulated temperature error and noise.
        pressure_freq - Pressure crystal frequency in Hz.
        temp_freq - Temperature crystal frequency in Hz.

    The frequencies are the ones that give pressure_psi and temp_c through the
    sensor's polynomials, so they include the simulated errors and noise as
    well.

    Like a real sensor's, a reading can be out of range: then the affected
    frequency and the values computed from it are None.  An out-of-range
    temperature makes all four None, since a simulated sensor needs the
    temperature frequency to find the pressure frequency; an out-of-range
    pressure makes only pressure_freq and pressure_psi None.
    '''
    def __init__(self, sensor, time_ns, pressure_psi, temp_c, pressure_freq,
                 temp_freq):
        self.sensor        = sensor
        self.time_ns       = time_ns
        self.pressure_psi  = pressure_psi
        self.temp_c        = temp_c
        self.pressure_freq = pressure_freq
        self.temp_freq     = temp_freq

    def to_combined_stsdb_point(self, time_ns=None):
        '''
        Returns the Measurement as a simple_tsdb point, in the same form as
        a real sensor's xti.Measurement.to_combined_stsdb_point(), taken at
        time_ns (by default the Measurement's time).  A simulated sensor has
        no low-resolution readings, so those fields are None, as are any
        out-of-range values.
        '''
        return {
            'time_ns'                : time_ns or self.time_ns,
            'pressure_psi'           : self.pressure_psi,
            'temp_c'                 : self.temp_c,
            'pressure_freq_hz'       : self.pressure_freq,
            'temp_freq_hz'           : self.temp_freq,
            'lores_pressure_psi'     : None,
            'lores_temp_c'           : None,
            'lores_pressure_freq_hz' : None,
            'lores_temp_freq_hz'     : None,
        }


def _invert_poly(coefs, value, domain, window=(-1, 1)):
    '''
    Solves p(x) = value for x, where p is the polynomial with the given
    coefficients evaluated after mapping x linearly from domain onto window,
    as numpy.polynomial.Polynomial(coefs, domain, window) does.  If there are
    several real solutions, returns the one nearest the middle of the domain.
    Raises ValueError if there is no real solution.
    '''
    c     = numpy.array(coefs, dtype=float)
    c[0] -= value
    mid   = (window[0] + window[1]) / 2
    roots = sorted(polynomial.polyroots(c), key=lambda r: abs(r - mid))
    for r in roots:
        if abs(r.imag) <= 1e-6:
            u = r.real
            break
    else:
        raise ValueError('No real solution for %s.' % value)

    # Refine the root with a few Newton-Raphson iterations.
    dc = polynomial.polyder(c)
    for _ in range(3):
        d = polynomial.polyval(u, dc)
        if d == 0:
            break
        u -= polynomial.polyval(u, c) / d

    return float(polyutils.mapdomain(u, window, domain))


def _in_window(f, window):
    '''
    Returns True if frequency f is inside the calibration window, widened on
    each side by WINDOW_MARGIN of its width.
    '''
    lo, hi = window
    margin = WINDOW_MARGIN * (hi - lo)
    return lo - margin <= f <= hi + margin


def make_fake_polynomials(full_scale_psi=10000, p_sensitivity=3,
                          t_sensitivity=0.1):
    '''
    Returns made-up calibration polynomials (t_poly, p_poly), in the form
    FakeSensor takes, for a sensor reading 0 to full_scale_psi PSI and -40
    to 150 degrees C.  They don't describe any real sensor, but they use
    plausible crystal frequencies and sensitivities:

      - The pressure crystal runs at 52 kHz at 0 PSI and its frequency falls
        by about 1 Hz per p_sensitivity PSI, so the pressure window is
        52000 - full_scale_psi / p_sensitivity to 52000 Hz.
      - The temperature crystal runs at 262 kHz at 22 C and its frequency
        rises by 1 Hz per t_sensitivity degrees C, so the temperature window
        spans -40 to 150 C around that.

    At 22 C the ends of the pressure window are exactly 0 PSI and full
    scale.  The polynomials are meant for tests and for simulated sensors
    when no real sensor's calibration is at hand.
    '''
    fs       = full_scale_psi
    p_window = (52000 - fs / p_sensitivity, 52000)
    t_window = (262000 + (-40 - 22) / t_sensitivity,
                262000 + (150 - 22) / t_sensitivity)

    # With y the temperature frequency mapped onto [-1, 1], the temperature
    # is linear: T(y) = 55 + 95*y, from -40 C at y = -1 to 150 C at y = 1.
    t_poly = PolynomialFit1D.from_domain_coefs(t_window, [55, 95])

    # With x the pressure frequency mapped onto [-1, 1]:
    #     P(x, y) = fs/2*(1 - x) + c*(1 - x**2) + d*(T(y) - 22)/100
    # which at 22 C is full scale at x = -1 and 0 PSI at x = 1, with a
    # little curvature (c) and temperature dependence (d per 100 C).  Here
    # T(y) - 22 = 33 + 95*y.
    c      = 0.02 * fs
    d      = 0.0005 * fs
    coefs  = [fs / 2 + c + d * 0.33, d * 0.95, 0,
              -fs / 2,               0,        0,
              -c,                    0,        0]
    p_poly = PolynomialFit2D.from_domain_coefs(p_window, t_window, coefs)

    return t_poly, p_poly


class FakeSensor(abc.ABC):
    '''
    Abstract base class for simulated pressure sensors, for testing tools
    without hardware.  Subclasses decide what pressure and temperature the
    sensor is exposed to by implementing read_measurement(), which passes
    them to get_perturbed_measurement().

    serial_num is the sensor's serial number string.  t_poly and p_poly are
    calibration polynomials in the same form as those used by
    CalPage.poly_psi and CalPage.poly_temp: t_poly(Ft) gives the
    temperature in degrees C and p_poly(Fp, Ft) gives the pressure in PSI,
    where Fp and Ft are the pressure and temperature crystal frequencies in
    Hz.

    To make sensors that measure the same conditions disagree the way real
    ones do, each measurement can include a simulated error that varies
    linearly with the reading, relative to ambient conditions (AMBIENT_PSI
    and AMBIENT_C):

        pressure error = p_error_offset_psi +
                         p_error_slope * (pressure - AMBIENT_PSI)
        temperature error = t_error_offset_c +
                            t_error_slope * (temperature - AMBIENT_C)

    where pressure and temperature are the conditions the sensor is exposed
    to.  For example, p_error_slope=1e-4 gives an error of about 1.5 PSI at
    15000 PSI.  All of the error terms default to 0.

    Each measurement can also include noise, drawn uniformly from
    [-p_noise_psi, +p_noise_psi] for pressure and [-t_noise_c, +t_noise_c]
    for temperature and added after the error.  Both default to 0.  seed
    seeds the sensor's own random number generator, for repeatable noise.
    '''
    def __init__(self, serial_num, t_poly, p_poly, *, p_error_offset_psi=0,
                 p_error_slope=0, t_error_offset_c=0, t_error_slope=0,
                 p_noise_psi=0, t_noise_c=0, seed=None):
        self.serial_num         = serial_num
        self.t_poly             = t_poly
        self.p_poly             = p_poly
        self.p_error_offset_psi = p_error_offset_psi
        self.p_error_slope      = p_error_slope
        self.t_error_offset_c   = t_error_offset_c
        self.t_error_slope      = t_error_slope
        self.p_noise_psi        = p_noise_psi
        self.t_noise_c          = t_noise_c
        self.rng                = random.Random(seed)
        self.last_time_ns       = 0

    def __str__(self):
        return '%s(%s)' % (type(self).__name__, self.serial_num)

    @abc.abstractmethod
    def read_measurement(self):
        '''
        Returns a Measurement of the conditions the sensor is exposed to,
        normally by passing them to get_perturbed_measurement().
        '''

    def get_perturbed_measurement(self, temp_c, pressure_psi):
        '''
        Returns a Measurement for a sensor exposed to temp_c and
        pressure_psi, including the simulated errors and noise.  The
        perturbed pressure and temperature are converted to crystal
        frequencies by inverting the polynomials, as compute_freqs() does,
        and the Measurement's pressure and temperature are then evaluated
        from those frequencies, so the two match exactly, as they do on a
        real sensor.

        A perturbed value is out of range if the polynomial can't be
        inverted for it, or if its frequency is outside the polynomial's
        calibration window by more than WINDOW_MARGIN of the window's width;
        the pressure is also out of range if the temperature frequency is
        outside the pressure polynomial's temperature window by that much.
        Out-of-range values are reported as None; see Measurement.
        '''
        p  = pressure_psi
        t  = temp_c
        p += self.p_error_offset_psi + self.p_error_slope * (p - AMBIENT_PSI)
        t += self.t_error_offset_c + self.t_error_slope * (t - AMBIENT_C)
        p += self.rng.uniform(-self.p_noise_psi, self.p_noise_psi)
        t += self.rng.uniform(-self.t_noise_c, self.t_noise_c)

        try:
            ft = self._temp_freq(t)
        except ValueError:
            ft = None
        if ft is None or not _in_window(ft, self.t_poly.pf.domain):
            return Measurement(self, self.time_ns_increasing(), None, None,
                               None, None)

        try:
            fp = self._pressure_freq(ft, p)
        except ValueError:
            fp = None
        if (fp is None or not _in_window(fp, self.p_poly.x_domain) or
                not _in_window(ft, self.p_poly.y_domain)):
            return Measurement(self, self.time_ns_increasing(), None,
                               self.t_poly(ft), None, ft)

        return Measurement(self, self.time_ns_increasing(),
                           self.p_poly(fp, ft), self.t_poly(ft), fp, ft)

    def compute_freqs(self, temp_c, pressure_psi):
        '''
        Inverts the calibration polynomials, returning the crystal
        frequencies (temp_freq, pressure_freq) in Hz for which t_poly gives
        temp_c and p_poly gives pressure_psi.  The temperature frequency is
        found first, then the pressure frequency at that temperature
        frequency.  Where a polynomial has several real solutions, the one
        nearest the middle of its calibration window is used.  Raises
        ValueError if there is no real solution.

        This relies on the internals of xtalx's PolynomialFit1D (a numpy
        Polynomial in pf) and PolynomialFit2D (x_domain, y_domain and a
        coefs matrix with coefs[i][j] the coefficient of x**i * y**j on the
        mapped [-1, 1] range).
        '''
        ft = self._temp_freq(temp_c)
        return ft, self._pressure_freq(ft, pressure_psi)

    def _temp_freq(self, temp_c):
        pf = self.t_poly.pf
        return _invert_poly(pf.coef, temp_c, pf.domain, pf.window)

    def _pressure_freq(self, temp_freq, pressure_psi):
        C = numpy.asarray(self.p_poly.coefs)
        v = polyutils.mapdomain(temp_freq, self.p_poly.y_domain, (-1, 1))
        return _invert_poly(C @ v**numpy.arange(C.shape[1]), pressure_psi,
                            self.p_poly.x_domain)

    def time_ns_increasing(self):
        '''
        Returns a time value in nanoseconds that is guaranteed to increase
        after every single call.  This function is not thread-safe.
        '''
        self.last_time_ns = t = max(time.time_ns(), self.last_time_ns + 1)
        return t


class StaticFakeSensor(FakeSensor):
    '''
    Simulated pressure sensor whose pressure and temperature are set
    directly.

    The sensor's crystal frequencies are kept in the pressure_freq_hz and
    temp_freq_hz fields, which the constructor computes from pressure_psi
    and temp_c with compute_freqs().  To simulate a change in pressure or
    temperature, call set_temp_pressure(), which may be called from another
    thread while measurements are being read, or set the fields directly.
    The other arguments are as for FakeSensor.
    '''
    def __init__(self, serial_num, t_poly, p_poly, pressure_psi=AMBIENT_PSI,
                 temp_c=AMBIENT_C, **kwargs):
        super().__init__(serial_num, t_poly, p_poly, **kwargs)
        self.lock             = threading.Lock()
        self.temp_freq_hz     = None
        self.pressure_freq_hz = None

        self.set_temp_pressure(temp_c, pressure_psi)

    def read_measurement(self):
        '''
        Returns a Measurement taken at the current crystal frequencies,
        including the simulated errors and noise.
        '''
        with self.lock:
            fp = self.pressure_freq_hz
            ft = self.temp_freq_hz
        return self.get_perturbed_measurement(self.t_poly(ft),
                                              self.p_poly(fp, ft))

    def set_temp_pressure(self, temp_c, pressure_psi):
        '''
        Sets the crystal frequencies so that the sensor reads temp_c and
        pressure_psi, before any simulated errors and noise.  Both
        frequencies change together, so a measurement read from another
        thread never pairs a new frequency with an old one.  Raises
        ValueError, leaving the frequencies unchanged, if compute_freqs()
        finds no solution.
        '''
        ft, fp = self.compute_freqs(temp_c, pressure_psi)
        with self.lock:
            self.temp_freq_hz     = ft
            self.pressure_freq_hz = fp
