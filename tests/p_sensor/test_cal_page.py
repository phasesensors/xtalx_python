# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor.cal_page import (CalPage, CAL_SIG, CAL_F0_REFCLK,
                                     CAL_F0_POLY_PSI, CAL_F0_POLY_TEMP,
                                     CAL_F0_REPORT_ID,
                                     CAL_F0_OSC_STARTUP_MS, checksum_xor32)


def make_page(length, features0):
    '''
    Returns a page with the given len and features[0] and a checksum that
    is right over that len.
    '''
    cp                = CalPage()
    cp.sig            = CAL_SIG
    cp.len            = length
    cp.features       = [features0, 0, 0, 0, 0]
    cp.refclk_x10     = 480000000
    cp.report_id      = 1234
    cp.checksum_xor32 = 0
    cp.checksum_xor32 = checksum_xor32(cp.pack()[:length - length % 4])
    return cp


class TestCalPage(unittest.TestCase):
    def test_little_endian(self):
        '''
        Calibration pages are stored on sensors, so they must pack
        little-endian whatever the host's byte order.
        '''
        self.assertEqual(CalPage._STRUCT.format[0], '<')

    def test_same(self):
        short = CalPage.get_short_size()
        a     = CalPage()
        b     = CalPage()
        a.len = b.len = short - 4
        self.assertTrue(a.is_short_same(b))
        self.assertTrue(a.is_long_same(b))

        # The pad word is the last word of the short part.
        b.pad[0] = 0
        self.assertEqual(b.pack().index(b'\x00\x00\x00\x00'), short - 4)
        self.assertFalse(a.is_short_same(b))
        self.assertFalse(a.is_long_same(b))

        # The reserved area follows it.
        b.pad[0]   = 0xFFFFFFFF
        b.rsrv2[0] = 0
        self.assertEqual(b.pack().index(b'\x00\x00\x00\x00'), short)
        self.assertTrue(a.is_short_same(b))
        self.assertFalse(a.is_long_same(b))

    def test_same_extended(self):
        '''
        A page whose len covers more than the short part, e.g. one from a
        newer format, is compared up to its len.
        '''
        short = CalPage.get_short_size()
        a     = CalPage()
        b     = CalPage()
        a.len = b.len = short + 8
        b.rsrv2[1] = 0
        self.assertFalse(a.is_short_same(b))
        self.assertFalse(b.is_short_same(a))

        b.rsrv2[1] = 0xFFFFFFFF
        b.rsrv2[2] = 0
        self.assertTrue(a.is_short_same(b))
        self.assertFalse(a.is_long_same(b))

    def test_valid_lengths(self):
        '''
        Page lengths that have shipped: 344 (before the oscillator startup
        time, 2020-2021) and 348; and any longer len up to the whole page,
        for newer formats.
        '''
        f0_344 = (CAL_F0_REFCLK | CAL_F0_POLY_PSI | CAL_F0_POLY_TEMP |
                  CAL_F0_REPORT_ID)
        for length, f0 in ((344, f0_344),
                           (348, f0_344 | CAL_F0_OSC_STARTUP_MS),
                           (CalPage.get_short_size(), 0),
                           (CalPage._EXPECTED_SIZE, 0)):
            with self.subTest(length=length):
                self.assertTrue(make_page(length, f0).is_valid())

        self.assertFalse(make_page(CalPage._EXPECTED_SIZE + 4, 0).is_valid())

    @unittest.expectedFailure
    def test_too_short(self):
        '''
        A len that doesn't cover the features can't be valid, even though
        the XOR over no bytes at all is 0.
        '''
        for length in (0, 12, 28):
            with self.subTest(length=length):
                self.assertFalse(make_page(length, 0).is_valid())

    @unittest.expectedFailure
    def test_unaligned(self):
        '''
        The checksum is a XOR of 32-bit words, so len must be a multiple
        of 4.
        '''
        self.assertFalse(make_page(350, 0).is_valid())

    @unittest.expectedFailure
    def test_feature_past_len(self):
        '''
        A page can't claim a feature whose field lies past its len.
        '''
        self.assertFalse(make_page(344, CAL_F0_OSC_STARTUP_MS).is_valid())


if __name__ == '__main__':
    unittest.main()
