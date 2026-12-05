# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The computer's memory, for sizing in-memory buffers.

Resource limits (getrlimit()) are ignored on purpose: macOS doesn't enforce
its memory limits, and Linux's RLIMIT_AS caps virtual address space, which
GL drivers, Qt and Python reserve far more of than they use, so neither
says how much physical memory a program may hold.
'''
import ctypes
import os
import sys


class _MemoryStatusEx(ctypes.Structure):
    '''
    Windows' MEMORYSTATUSEX.
    '''
    # pylint: disable=C0103
    _fields_ = [('dwLength', ctypes.c_uint32),
                ('dwMemoryLoad', ctypes.c_uint32),
                ('ullTotalPhys', ctypes.c_uint64),
                ('ullAvailPhys', ctypes.c_uint64),
                ('ullTotalPageFile', ctypes.c_uint64),
                ('ullAvailPageFile', ctypes.c_uint64),
                ('ullTotalVirtual', ctypes.c_uint64),
                ('ullAvailVirtual', ctypes.c_uint64),
                ('ullAvailExtendedVirtual', ctypes.c_uint64)]


def _windows_memory():
    try:
        kernel32 = ctypes.windll.kernel32
    except AttributeError:
        return None
    status = _MemoryStatusEx(dwLength=ctypes.sizeof(_MemoryStatusEx))
    if not kernel32.GlobalMemoryStatusEx(ctypes.byref(status)):
        return None
    return status.ullTotalPhys or None


def _posix_memory():
    try:
        page_size = os.sysconf('SC_PAGE_SIZE')
        pages     = os.sysconf('SC_PHYS_PAGES')
    except (AttributeError, ValueError, OSError):
        return None
    # sysconf() gives -1 for a value it doesn't know.
    if page_size <= 0 or pages <= 0:
        return None
    return page_size * pages


def physical_memory():
    '''
    Returns the computer's physical memory in bytes, or None if it can't be
    found out.  Works on macOS and Linux (sysconf()) and Windows
    (GlobalMemoryStatusEx()).
    '''
    if sys.platform == 'win32':
        return _windows_memory()
    return _posix_memory()
