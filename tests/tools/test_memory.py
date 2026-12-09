# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import ctypes
import subprocess
import sys
import unittest
from unittest import mock

from xtalx.tools.memory import physical_memory

GB = 2**30


class FakeKernel32:
    '''
    Windows' kernel32, reporting total physical memory, or failing.
    '''
    def __init__(self, total, ok=True):
        self.total = total
        self.ok    = ok

    def GlobalMemoryStatusEx(self, ref):  # pylint: disable=C0103
        status = ref._obj  # pylint: disable=W0212
        assert status.dwLength == ctypes.sizeof(status)
        status.ullTotalPhys = self.total
        return self.ok


def on_windows(kernel32):
    windll = mock.Mock(kernel32=kernel32)
    return (mock.patch.object(sys, 'platform', 'win32'),
            mock.patch.object(ctypes, 'windll', windll, create=True))


class TestPhysicalMemory(unittest.TestCase):
    @unittest.skipUnless(sys.platform == 'darwin', 'macOS only')
    def test_matches_sysctl(self):
        memsize = int(subprocess.run(['sysctl', '-n', 'hw.memsize'],
                                     capture_output=True, text=True,
                                     check=True).stdout)
        self.assertEqual(physical_memory(), memsize)

    def test_posix(self):
        pages = {'SC_PAGE_SIZE': 16384, 'SC_PHYS_PAGES': 524288}
        with (mock.patch.object(sys, 'platform', 'linux'),
              mock.patch('os.sysconf', side_effect=pages.__getitem__)):
            self.assertEqual(physical_memory(), 8 * GB)

    def test_posix_unknown(self):
        for error in (ValueError, OSError):
            with (self.subTest(error=error),
                  mock.patch('os.sysconf', side_effect=error)):
                self.assertIsNone(physical_memory())
        with mock.patch('os.sysconf', return_value=-1):
            self.assertIsNone(physical_memory())

    def test_windows(self):
        platform, windll = on_windows(FakeKernel32(16 * GB))
        with platform, windll:
            self.assertEqual(physical_memory(), 16 * GB)

    def test_windows_failure(self):
        platform, windll = on_windows(FakeKernel32(16 * GB, ok=False))
        with platform, windll:
            self.assertIsNone(physical_memory())

    def test_no_windll(self):
        # As on a Python without ctypes.windll.
        with (mock.patch.object(sys, 'platform', 'win32'),
              mock.patch.object(ctypes, 'windll', None, create=True)):
            self.assertIsNone(physical_memory())
