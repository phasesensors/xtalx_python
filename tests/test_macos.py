# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import plistlib
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from xtalx import macos


# Run in a copy of the interpreter: loads xtalx/macos.py on its own (the
# copy has no site-packages), renames the bundle and prints the names
# before and after.
SCRIPT = '''
import importlib.util, sys
spec = importlib.util.spec_from_file_location('macos', sys.argv[1])
macos = importlib.util.module_from_spec(spec)
spec.loader.exec_module(macos)
before = macos.bundle_name()
print(before, macos.set_bundle_name('Test App'), macos.bundle_name())
'''


def interpreter():
    '''
    Returns the interpreter's own executable: inside Python.app for a
    framework build, whose bin/python3 is only a stub that starts it.
    '''
    app = os.path.join(sys.base_prefix, 'Resources', 'Python.app',
                       'Contents', 'MacOS', 'Python')
    return app if os.path.exists(app) else os.path.realpath(sys.executable)


@unittest.skipUnless(sys.platform == 'darwin', 'Uses CoreFoundation.')
class TestBundleName(unittest.TestCase):
    def run_in_bundle(self, info):
        '''
        Runs SCRIPT in a copy of the interpreter inside an app bundle with
        the Info.plist info, as a framework build's Python.app.  Returns its
        output and the Info.plist as it is on disk afterwards.
        '''
        with tempfile.TemporaryDirectory() as tmp:
            contents = os.path.join(tmp, 'Python.app', 'Contents')
            os.makedirs(os.path.join(contents, 'MacOS'))
            exe = os.path.join(contents, 'MacOS', 'Python')
            shutil.copy2(interpreter(), exe)
            plist = os.path.join(contents, 'Info.plist')
            with open(plist, 'wb') as f:
                plistlib.dump(info, f)

            r = subprocess.run([exe, '-c', SCRIPT, macos.__file__],
                               capture_output=True, text=True, check=True,
                               cwd=tmp,
                               env={'PYTHONHOME': sys.base_prefix,
                                    'PATH': os.environ.get('PATH', '')})
            with open(plist, 'rb') as f:
                return r.stdout.strip(), plistlib.load(f)

    def test_framework_bundle(self):
        info = {'CFBundleName': 'Python', 'CFBundleExecutable': 'Python',
                'CFBundleIdentifier': 'org.python.python',
                'CFBundlePackageType': 'APPL'}
        out, on_disk = self.run_in_bundle(info)
        self.assertEqual(out, 'Python True Test App')
        # Only the running process's copy changes.
        self.assertEqual(on_disk, info)

    def test_unnamed_bundle(self):
        info = {'CFBundleExecutable': 'Python',
                'CFBundlePackageType': 'APPL'}
        out, on_disk = self.run_in_bundle(info)
        self.assertEqual(out, 'None False None')
        self.assertEqual(on_disk, info)


class TestOtherPlatforms(unittest.TestCase):
    def test_does_nothing(self):
        with mock.patch('sys.platform', 'linux'):
            self.assertIsNone(macos.bundle_name())
            self.assertFalse(macos.set_bundle_name('Test App'))


# Run in a subprocess, so the assertion is easy to find by its pid.
ACTIVITY_SCRIPT = '''
import os, subprocess, sys
sys.path.insert(0, sys.argv[1])
from xtalx.macos import Activity

def held():
    out = subprocess.run(['pmset', '-g', 'assertions'], capture_output=True,
                         text=True, check=True).stdout
    return any('pid %d(' % os.getpid() in l and 'Test activity' in l
               for l in out.splitlines())

a = Activity('Test activity')
before = held()
a.begin()
a.begin()
during = held() and a.held
a.end()
a.end()
print(before, during, held(), a.held)
'''


@unittest.skipUnless(sys.platform == 'darwin', 'Uses NSProcessInfo.')
class TestActivity(unittest.TestCase):
    def test_holds_sleep_assertion(self):
        root = os.path.dirname(os.path.dirname(macos.__file__))
        r = subprocess.run([sys.executable, '-c', ACTIVITY_SCRIPT, root],
                           capture_output=True, text=True, check=True)
        self.assertEqual(r.stdout.split(), ['False', 'True', 'False',
                                            'False'])


class TestActivityOtherPlatforms(unittest.TestCase):
    def test_does_nothing(self):
        with mock.patch('sys.platform', 'linux'):
            a = macos.Activity('Test activity')
            a.begin()
            self.assertFalse(a.held)
            a.end()
