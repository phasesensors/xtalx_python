# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The name macOS shows for an app run by a Python interpreter.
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
