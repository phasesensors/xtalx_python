# Copyright (c) 2022 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import struct

import btype

from xtalx.tools.math import (PolynomialFit1D, PolynomialFit2D,
                              make_poly_bstruct)


CAL_F0_REFCLK           = (1 << 0)
CAL_F0_POLY_PSI         = (1 << 1)
CAL_F0_POLY_TEMP        = (1 << 2)
CAL_F0_COMP_STANDARD    = (1 << 3)
CAL_F0_REPORT_ID        = (1 << 4)
CAL_F0_OSC_STARTUP_MS   = (1 << 5)

CAL_FEATURES = [{CAL_F0_REFCLK         : 'MCU refclk',
                 CAL_F0_POLY_PSI       : 'PSI polynomial',
                 CAL_F0_POLY_TEMP      : 'Temperature polynomial',
                 CAL_F0_COMP_STANDARD  : 'Standard Comparators',
                 CAL_F0_REPORT_ID      : 'XtalxDB Calibration Report ID',
                 CAL_F0_OSC_STARTUP_MS : 'Oscillator startup period in ms',
                 },
                {},
                {},
                {},
                {},
                ]

# The field that each bit in features[0] says is present.
# CAL_F0_COMP_STANDARD has no field.
CAL_F0_FIELDS = {CAL_F0_REFCLK         : 'refclk_x10',
                 CAL_F0_POLY_PSI       : 'poly_psi',
                 CAL_F0_POLY_TEMP      : 'poly_temp',
                 CAL_F0_REPORT_ID      : 'report_id',
                 CAL_F0_OSC_STARTUP_MS : 'osc_startup_time_ms',
                 }

CAL_SIG = 0x4C414358


def checksum_xor32(mem):
    assert (len(mem) % 4) == 0
    checksum = 0
    for offset in range(0, len(mem), 4):
        checksum ^= struct.unpack_from('<L', mem, offset)[0]
    return checksum


PolyPSI  = make_poly_bstruct(2, 25)
PolyTemp = make_poly_bstruct(1, 5)


class CalPage(btype.Struct, endian='<'):
    # Ensure this section is a multiple of 8 bytes.
    sig                 = btype.uint32_t(0xFFFFFFFF)
    checksum_xor32      = btype.uint32_t(0xFFFFFFFF)
    len                 = btype.uint32_t(0xFFFFFFFF)
    features            = btype.Array(btype.uint32_t(0xFFFFFFFF), 5)
    refclk_x10          = btype.uint32_t(0xFFFFFFFF)
    report_id           = btype.uint32_t(0xFFFFFFFF)
    poly_psi            = PolyPSI()
    poly_temp           = PolyTemp()
    osc_startup_time_ms = btype.uint32_t(0xFFFFFFFF)
    pad                 = btype.Array(btype.uint32_t(0xFFFFFFFF), 1)

    # Reserved area, should also be a multiple of 8 bytes.
    rsrv2               = btype.Array(btype.uint32_t(0xFFFFFFFF), 424)
    _EXPECTED_SIZE      = 2048

    @staticmethod
    def get_short_size():
        return CalPage._EXPECTED_SIZE - CalPage._TYPE_MAP['rsrv2']._N * 4

    @staticmethod
    def get_transfer_size(length, unit):
        '''
        Returns how many bytes of a page whose len is length to read from or
        write to a sensor that transfers unit bytes at a time: the short
        part, or up to length if that is longer (a page from a newer
        format), rounded up to a whole unit.  A length past the whole page
        is clearly wrong, and gets just the short part.
        '''
        assert CalPage._EXPECTED_SIZE % unit == 0
        n = CalPage.get_short_size()
        if n < length <= CalPage._EXPECTED_SIZE:
            n = length
        return -(-n // unit) * unit

    @staticmethod
    def read_raw(read_unit, unit, errors=()):
        '''
        Reads a page from a sensor, where read_unit(offset) returns the unit
        bytes at that offset in the page.  Reads the short part, and then
        the rest of the page's len if that is longer.  Returns the whole
        page's bytes, with 0xFF past what was read.

        A sensor whose firmware holds only the short part fails a read past
        it with one of errors.  The page is then returned as if only the
        short part had been read, so with its longer len it fails
        is_valid() and reads as no page at all, unless the bytes that
        couldn't be read were all 0xFF anyway.
        '''
        short = CalPage.get_short_size()
        pad   = b'\xff' * (CalPage._EXPECTED_SIZE - short)
        data  = b''.join(read_unit(o) for o in range(0, short, unit))
        n     = CalPage.get_transfer_size(CalPage.unpack(data + pad).len,
                                          unit)
        try:
            data += b''.join(read_unit(o) for o in range(short, n, unit))
        except errors:
            data = data[:short]
        return data + b'\xff' * (CalPage._EXPECTED_SIZE - len(data))

    @staticmethod
    def get_field_end(name):
        '''
        Returns the offset just past the named field.
        '''
        end = 0
        for f in CalPage._FIELDS:
            end += struct.calcsize('<' + f.typ._get_struct_format())
            if f.name == name:
                return end
        raise KeyError(name)

    def is_valid(self):
        '''
        Returns True if the page has the right signature and a checksum
        that is right over its len.  The len must be a multiple of 4, cover
        at least the features and at most the whole page, and cover the
        field of every feature the page claims.  Older pages are shorter
        (344 bytes before the oscillator startup time) and newer ones may
        be longer.
        '''
        if self.sig != CAL_SIG:
            return False
        if self.len % 4 != 0:
            return False
        if not (CalPage.get_field_end('features') <= self.len <=
                CalPage._EXPECTED_SIZE):
            return False
        for bit, name in CAL_F0_FIELDS.items():
            if (self.features[0] & bit and
                    CalPage.get_field_end(name) > self.len):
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
        n = min(max(CalPage.get_short_size(), self.len, other.len),
                CalPage._EXPECTED_SIZE)
        return self.pack()[:n] == other.pack()[:n]

    def is_long_same(self, other):
        '''
        Returns True if the two pages match in all _EXPECTED_SIZE bytes,
        including any junk after the part compared by is_short_same().
        '''
        return self.pack() == other.pack()

    def get_refclk_x10(self):
        if self.features[0] & CAL_F0_REFCLK:
            return self.refclk_x10
        return None

    def get_report_id(self):
        if self.features[0] & CAL_F0_REPORT_ID:
            return self.report_id
        return None

    def get_osc_startup_time_ms(self):
        if self.features[0] & CAL_F0_OSC_STARTUP_MS:
            return self.osc_startup_time_ms
        return None

    def get_polynomials(self):
        if self.features[0] & CAL_F0_POLY_PSI:
            poly_psi = PolynomialFit2D.from_poly_bstruct(self.poly_psi)
        else:
            poly_psi = None

        if self.features[0] & CAL_F0_POLY_TEMP:
            poly_temp = PolynomialFit1D.from_poly_bstruct(self.poly_temp)
        else:
            poly_temp = None

        return poly_psi, poly_temp
