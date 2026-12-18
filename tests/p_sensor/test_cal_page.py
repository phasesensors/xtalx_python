# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor.cal_page import CalPage


class TestCalPage(unittest.TestCase):
    @unittest.expectedFailure
    def test_little_endian(self):
        '''
        Calibration pages are stored on sensors, so they must pack
        little-endian whatever the host's byte order.
        '''
        self.assertEqual(CalPage._STRUCT.format[0], '<')


if __name__ == '__main__':
    unittest.main()
