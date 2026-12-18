# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.p_sensor import XHTIS, XHTISM, XHTISS
from xtalx.p_sensor.cal_page import (CalPage, CAL_SIG, CAL_F0_COMP_STANDARD,
                                     checksum_xor32)
from xtalx.p_sensor.xhtis import XHTISCommandException
from xtalx.tools.modbus import ExceptionResponseException


# The sensors' firmware holds only the short part of the page.
LIMIT = CalPage.get_short_size()

# Any SPI status other than OK.
SPI_ERROR = 0x55


def make_image(length):
    '''
    Returns the bytes of a valid page whose len is length, with the
    reserved words up to length set, as a newer page format might.
    '''
    cp             = CalPage()
    cp.sig         = CAL_SIG
    cp.len         = length
    cp.features    = [CAL_F0_COMP_STANDARD, 0, 0, 0, 0]
    cp.pad         = [0x50415044]
    short          = CalPage.get_short_size()
    for i in range((length - short) // 4):
        cp.rsrv2[i] = 0x11111111 * (i + 1)
    cp.checksum_xor32 = 0
    cp.checksum_xor32 = checksum_xor32(cp.pack()[:length])
    return cp.pack()


class FakeNvstore:
    '''
    Stands in for an XHTISS's comms: the page is at nvstore 0x2000.  A
    read at or past limit returns zeros and sets an error that the next
    _read_err() returns, as the SPI protocol reports a command's status
    only afterwards.
    '''
    def __init__(self, image, limit=None):
        self.image   = image
        self.limit   = limit
        self.err     = 0
        self.offsets = []

    def _get_nvstore(self, address, n):
        assert n == 4
        offset = address - 0x2000
        self.offsets.append(offset)
        if self.limit is not None and offset >= self.limit:
            self.err = SPI_ERROR
            return bytes(n)
        self.err = 0
        return self.image[offset:offset + n]

    def _read_err(self):
        return self.err


class FakeModbus:
    '''
    Stands in for an XHTIS-2's bus: page byte N is in holding register
    0x2000 + N/2.
    '''
    def __init__(self, image, limit=None):
        self.image   = image
        self.limit   = limit
        self.offsets = []

    def read_holding_registers_binary(self, _slave_addr, address, nregs):
        assert nregs == 4
        offset = (address - 0x2000) * 2
        self.offsets.append(offset)
        if self.limit is not None and offset >= self.limit:
            raise ExceptionResponseException(b'\x80\x83\x02', 2)
        return self.image[offset:offset + 2*nregs]


class FakeCalPageRAM:
    '''
    Stands in for an XHTIS's RCPR command, which reads 16 bytes of the
    page's RAM copy.
    '''
    def __init__(self, image, limit=None):
        self.image   = image
        self.limit   = limit
        self.offsets = []

    def read(self, offset):
        self.offsets.append(offset)
        if self.limit is not None and offset >= self.limit:
            raise XHTISCommandException(b'E: bad offset\r\n')
        return self.image[offset:offset + 16]


def make_xhtiss(image, limit=None):
    s       = XHTISS.__new__(XHTISS)
    s.comms = FakeNvstore(image, limit)
    return s, s.comms, 4


def make_xhtism(image, limit=None):
    s            = XHTISM.__new__(XHTISM)
    s.bus        = FakeModbus(image, limit)
    s.slave_addr = 0x80
    return s, s.bus, 8


def make_xhtis(image, limit=None):
    s                    = XHTIS.__new__(XHTIS)
    ram                  = FakeCalPageRAM(image, limit)
    s._read_cal_page_ram = ram.read
    return s, ram, 16


MAKERS = (make_xhtiss, make_xhtism, make_xhtis)


class TestCalPageReaders(unittest.TestCase):
    def test_current_page(self):
        '''
        Today's 348-byte pages are read in the short part, as always.
        '''
        short = CalPage.get_short_size()
        image = make_image(348)
        for make in MAKERS:
            with self.subTest(sensor=make.__name__):
                s, fake, unit = make(image)
                self.assertIsNotNone(s.read_valid_calibration_page())
                self.assertEqual(fake.offsets, list(range(0, short, unit)))

    def test_erased_page(self):
        '''
        An erased page's len is clearly wrong, so only the short part is
        read.
        '''
        short = CalPage.get_short_size()
        image = b'\xff' * CalPage._EXPECTED_SIZE
        for make in MAKERS:
            with self.subTest(sensor=make.__name__):
                s, fake, unit = make(image)
                self.assertIsNone(s.read_valid_calibration_page())
                self.assertEqual(fake.offsets, list(range(0, short, unit)))

    @unittest.expectedFailure
    def test_longer_page(self):
        '''
        A page from a newer format, with a longer len, is read up to its
        len so that its checksum can be checked.
        '''
        short = CalPage.get_short_size()
        image = make_image(short + 8)
        for make in MAKERS:
            with self.subTest(sensor=make.__name__):
                s, fake, unit = make(image)
                (data,) = s.read_calibration_pages_raw()
                n = -(-(short + 8) // unit) * unit
                self.assertEqual(data[:n], image[:n])
                self.assertEqual(fake.offsets, list(range(0, n, unit)))
                self.assertIsNotNone(s.read_valid_calibration_page())

    def test_longer_page_not_held(self):
        '''
        A longer len on a sensor whose firmware holds only the short part:
        the read past it fails, and the page reads as missing.
        '''
        short = CalPage.get_short_size()
        image = make_image(short + 8)
        for make in MAKERS:
            with self.subTest(sensor=make.__name__):
                s, _, _ = make(image, LIMIT)
                (data,) = s.read_calibration_pages_raw()
                self.assertEqual(data, image[:short] +
                                 b'\xff' * (len(image) - short))
                self.assertIsNone(s.read_valid_calibration_page())


if __name__ == '__main__':
    unittest.main()
