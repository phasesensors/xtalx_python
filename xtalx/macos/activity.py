# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Keeping macOS from sleeping or napping a process that is busy, such as an
app that is recording.
'''
import ctypes
import sys


FOUNDATION_PATH = '/System/Library/Frameworks/Foundation.framework/Foundation'
OBJC_PATH       = '/usr/lib/libobjc.A.dylib'

# NSActivityUserInitiated: keeps App Nap from slowing the process down and
# the system from going to sleep when idle (the display may still sleep).
ACTIVITY_USER_INITIATED = 0x00FFFFFF


def _objc():
    '''
    Returns the Objective-C runtime and a function that sends a message,
    msg(obj, selector, *(type, value)), returning a pointer.
    '''
    ctypes.CDLL(FOUNDATION_PATH)
    objc = ctypes.CDLL(OBJC_PATH)
    p    = ctypes.c_void_p
    objc.objc_getClass.restype    = p
    objc.objc_getClass.argtypes   = [ctypes.c_char_p]
    objc.sel_registerName.restype  = p
    objc.sel_registerName.argtypes = [ctypes.c_char_p]
    send = objc.objc_msgSend

    def msg(obj, selector, *args):
        send.restype  = p
        send.argtypes = [p, p] + [t for t, _ in args]
        return send(obj, objc.sel_registerName(selector.encode()),
                    *[v for _, v in args])

    return objc, msg


class Activity:
    '''
    While it's held, macOS doesn't put the system to sleep when it's idle,
    or slow this process down with App Nap when its windows are hidden, as
    for an app that is recording.  reason is shown by
    `pmset -g assertions`.  Does nothing off macOS.
    '''
    def __init__(self, reason):
        self.reason = reason
        self.token  = None

    @property
    def held(self):
        return self.token is not None

    def begin(self):
        if self.token is not None or sys.platform != 'darwin':
            return
        objc, msg = _objc()
        info   = msg(objc.objc_getClass(b'NSProcessInfo'), 'processInfo')
        reason = msg(objc.objc_getClass(b'NSString'), 'stringWithUTF8String:',
                     (ctypes.c_char_p, self.reason.encode()))
        token  = msg(info, 'beginActivityWithOptions:reason:',
                     (ctypes.c_uint64, ACTIVITY_USER_INITIATED),
                     (ctypes.c_void_p, reason))
        # The token is autoreleased; the activity lasts while it's alive.
        self.token = msg(token, 'retain')

    def end(self):
        if self.token is None:
            return
        objc, msg = _objc()
        info = msg(objc.objc_getClass(b'NSProcessInfo'), 'processInfo')
        msg(info, 'endActivity:', (ctypes.c_void_p, self.token))
        msg(self.token, 'release')
        self.token = None
