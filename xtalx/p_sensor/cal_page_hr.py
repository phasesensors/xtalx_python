# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import struct

import btype

from xtalx.tools.math.polynomial_fit import (
    make_poly_efficient_bstruct_double, PolynomialFit1D, PolynomialFit2D)


XCF_REPORT_ID       = (1 << 0)
XCF_OSC_STARTUP_MS  = (1 << 1)
XCF_T_POLY          = (1 << 2)
XCF_P_POLY          = (1 << 3)

XCF_FEATURES = {
    XCF_REPORT_ID      : 'XtalxDB Calibration Report ID',
    XCF_OSC_STARTUP_MS : 'Oscillator startup period in ms',
    XCF_T_POLY         : 'Temperature polynomial',
    XCF_P_POLY         : 'PSI polynomial',
}

XCF_FIELDS = {
    XCF_REPORT_ID      : 'report_id',
    XCF_OSC_STARTUP_MS : 'osc_startup_time_ms',
    XCF_T_POLY         : 't_poly',
    XCF_P_POLY         : 'p_poly',
}

CAL_SIG = 0x4C435248


def checksum_xor32(mem):
    assert (len(mem) % 4) == 0
    checksum = 0
    for offset in range(0, len(mem), 4):
        checksum ^= struct.unpack_from('<L', mem, offset)[0]
    return checksum


PolyTemp = make_poly_efficient_bstruct_double(1, 5)
PolyPSI  = make_poly_efficient_bstruct_double(2, 81)


class CalPageHiRes(btype.Struct, endian='<'):
    sig                 = btype.uint32_t()
    len                 = btype.uint32_t()
    checksum_xor32      = btype.uint32_t()
    last_write_date     = btype.uint32_t()

    features            = btype.uint64_t()
    calibration_date    = btype.uint32_t()
    report_id           = btype.uint32_t()
    osc_startup_time_ms = btype.uint32_t()

    rsrv1               = btype.Array(btype.uint8_t(), 92)

    t_poly              = PolyTemp()
    pad1                = btype.Array(btype.uint8_t(), 64)
    p_poly              = PolyPSI()

    rsrv2               = btype.Array(btype.uint8_t(), 1104)

    _EXPECTED_SIZE = 2048

    @staticmethod
    def get_short_size():
        return CalPageHiRes._EXPECTED_SIZE - CalPageHiRes._TYPE_MAP['rsrv2']._N

    @staticmethod
    def get_field_end(name):
        '''
        Returns the offset just past the named field.
        '''
        end = 0
        for f in CalPageHiRes._FIELDS:
            end += struct.calcsize('<' + f.typ._get_struct_format())
            if f.name == name:
                return end
        raise KeyError(name)

    def is_valid(self):
        '''
        Returns True if the page has the right signature and a checksum
        that is right over its len.  The len must be a multiple of 4, cover
        at least the features and at most the whole page, and cover the
        field of every feature the page claims.
        '''
        if self.sig != CAL_SIG:
            return False
        if self.len % 4 != 0:
            return False
        if not (CalPageHiRes.get_field_end('features') <= self.len <=
                CalPageHiRes._EXPECTED_SIZE):
            return False
        for bit, name in XCF_FIELDS.items():
            if (self.features & bit and
                    CalPageHiRes.get_field_end(name) > self.len):
                return False

        data = self.pack()
        if checksum_xor32(data[:self.len]) != 0:
            return False

        return True

    def is_short_same(self, other):
        '''
        Returns True if the two pages match in the part that matters: at
        least the first get_short_size() bytes, which are always written
        to a sensor, and up to either page's len if that is longer, so
        that fields from a newer page format that we don't recognize
        still count.  Pages with different lens differ there anyway,
        since len lies within the first get_short_size() bytes.
        '''
        n = min(max(CalPageHiRes.get_short_size(), self.len, other.len),
                CalPageHiRes._EXPECTED_SIZE)
        return self.pack()[:n] == other.pack()[:n]

    def is_long_same(self, other):
        '''
        Returns True if the two pages match in all _EXPECTED_SIZE bytes,
        including any junk after the part compared by is_short_same().
        '''
        return self.pack() == other.pack()

    def get_report_id(self):
        if self.features & XCF_REPORT_ID:
            return self.report_id
        return None

    def get_osc_startup_time_ms(self):
        if self.features & XCF_OSC_STARTUP_MS:
            return self.osc_startup_time_ms
        return None

    def get_polynomials(self):
        if self.features & XCF_P_POLY:
            p_poly = PolynomialFit2D.from_poly_efficient_bstruct_double(
                    self.p_poly)
        else:
            p_poly = None

        if self.features & XCF_T_POLY:
            t_poly = PolynomialFit1D.from_poly_efficient_bstruct_double(
                    self.t_poly)
        else:
            t_poly = None

        return p_poly, t_poly
