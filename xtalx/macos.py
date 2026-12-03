# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
macOS helpers for xtalx's GUI apps.
'''
import ctypes
import sys


CF_PATH = '/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation'
UTF8    = 0x08000100    # kCFStringEncodingUTF8
NAME    = 'CFBundleName'


def _cf():
    '''
    Returns the CoreFoundation library, with the functions used here
    declared.
    '''
    cf = ctypes.CDLL(CF_PATH)
    p = ctypes.c_void_p
    for fn, restype, argtypes in (
            ('CFBundleGetMainBundle',         p, []),
            ('CFBundleGetInfoDictionary',     p, [p]),
            ('CFDictionaryGetValue',          p, [p, p]),
            ('CFDictionarySetValue',          None, [p, p, p]),
            ('CFStringCreateWithCString',     p, [p, ctypes.c_char_p,
                                                  ctypes.c_uint32]),
            ('CFStringGetCString',            ctypes.c_bool,
             [p, ctypes.c_char_p, ctypes.c_long, ctypes.c_uint32]),
            ('CFRelease',                     None, [p])):
        f = getattr(cf, fn)
        f.restype  = restype
        f.argtypes = argtypes
    return cf


def _info_dict(cf):
    '''
    Returns the main bundle's Info.plist dictionary, or None.
    '''
    bundle = cf.CFBundleGetMainBundle()
    return cf.CFBundleGetInfoDictionary(bundle) if bundle else None


def _cfstr(cf, s):
    return cf.CFStringCreateWithCString(None, s.encode(), UTF8)


def bundle_name():
    '''
    Returns the name of the bundle this process runs from, as macOS shows it
    in the menu bar, or None if it has none (or isn't on macOS).
    '''
    if sys.platform != 'darwin':
        return None
    cf  = _cf()
    key = _cfstr(cf, NAME)
    try:
        d = _info_dict(cf)
        v = cf.CFDictionaryGetValue(d, key) if d else None
        buf = ctypes.create_string_buffer(1024)
        if v and cf.CFStringGetCString(v, buf, len(buf), UTF8):
            return buf.value.decode()
        return None
    finally:
        cf.CFRelease(key)


def set_bundle_name(name):
    '''
    Sets the name macOS shows for this app in the menu bar and its
    application menu ("About", "Hide" and "Quit"), if this process runs
    from a bundle with a name.  Call it before creating the QApplication.

    Some Pythons, such as python.org's, are framework builds: the
    interpreter runs from inside their own Python.app, so macOS would show
    "Python" there even when the app is started from its own launcher.  This
    renames the bundle in the running process only, not on disk.  A plain
    interpreter has no bundle, and macOS takes the name from the launcher,
    so there's nothing to do.  Returns True if it set the name.
    '''
    if sys.platform != 'darwin':
        return False
    cf  = _cf()
    key = _cfstr(cf, NAME)
    val = _cfstr(cf, name)
    try:
        # Only a bundle's own Info.plist, loaded into a mutable dictionary,
        # has a name; a plain interpreter's is empty.
        d = _info_dict(cf)
        if not d or not cf.CFDictionaryGetValue(d, key):
            return False
        cf.CFDictionarySetValue(d, key, val)
        return True
    finally:
        cf.CFRelease(val)
        cf.CFRelease(key)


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
