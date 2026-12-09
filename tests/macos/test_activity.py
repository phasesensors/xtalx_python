# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import subprocess
import sys
import unittest
from unittest import mock

from xtalx.macos import activity


# Run in a subprocess, so the assertion is easy to find by its pid.
ACTIVITY_SCRIPT = '''
import os, subprocess, sys
sys.path.insert(0, sys.argv[1])
from xtalx.macos.activity import Activity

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
        root = os.path.dirname(os.path.dirname(
            os.path.dirname(activity.__file__)))
        r = subprocess.run([sys.executable, '-c', ACTIVITY_SCRIPT, root],
                           capture_output=True, text=True, check=True)
        self.assertEqual(r.stdout.split(), ['False', 'True', 'False',
                                            'False'])


class TestActivityOtherPlatforms(unittest.TestCase):
    def test_does_nothing(self):
        with mock.patch('sys.platform', 'linux'):
            a = activity.Activity('Test activity')
            a.begin()
            self.assertFalse(a.held)
            a.end()
