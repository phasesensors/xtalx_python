# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor.cal_page import CalPage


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


if __name__ == '__main__':
    unittest.main()
