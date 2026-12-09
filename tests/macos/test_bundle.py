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

from xtalx.macos import bundle


# Run in a copy of the interpreter: loads xtalx/macos/bundle.py on its own
# (the copy has no site-packages), renames the bundle and prints the names
# before and after.
SCRIPT = '''
import importlib.util, sys
spec = importlib.util.spec_from_file_location('bundle', sys.argv[1])
bundle = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bundle)
before = bundle.bundle_name()
print(before, bundle.set_bundle_name('Test App'), bundle.bundle_name())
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

            r = subprocess.run([exe, '-c', SCRIPT, bundle.__file__],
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
            self.assertIsNone(bundle.bundle_name())
            self.assertFalse(bundle.set_bundle_name('Test App'))
