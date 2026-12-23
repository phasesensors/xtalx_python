# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_settings import \
    SensorSettings


class TestSensorSettings(unittest.TestCase):
    def setUp(self):
        self.sent     = []
        self.failures = []
        self.error    = None
        self.settings = SensorSettings()
        self.settings.add('level', 1, self.set_level)

    def set_level(self, value):
        self.sent.append(value)
        if self.error is not None:
            raise self.error

    def send(self):
        self.settings.send_changes(
            KeyError, lambda what, e: self.failures.append((what, e)))

    def test_only_changes_sent(self):
        self.send()
        self.assertEqual(self.sent, [])
        self.settings.change_value('level', 2)
        self.assertEqual(self.settings.values(), {'level': 2})
        self.assertEqual(self.sent, [])
        self.send()
        self.send()
        self.assertEqual(self.sent, [2])

        # Nor one that is changed back before it is sent.
        self.settings.change_value('level', 3)
        self.settings.change_value('level', 2)
        self.send()
        self.assertEqual(self.sent, [2])

    def test_unknown_setting_ignored(self):
        self.settings.change_value('other', 2)
        self.assertEqual(self.settings.values(), {'level': 1})
        self.send()

    def test_name_taken(self):
        with self.assertRaises(ValueError):
            self.settings.add('level', 5, None)

    def test_read_only(self):
        self.settings.add('coefs', (1, 2))
        self.assertEqual(self.settings.values()['coefs'], (1, 2))
        with self.assertRaises(ValueError):
            self.settings.change_value('coefs', (3, 4))
        self.send()
        self.assertEqual(self.settings.values()['coefs'], (1, 2))

    def test_failure(self):
        # Reported once, and back to the value it still has.
        self.settings.change_value('level', 2)
        self.error = KeyError()
        self.send()
        self.send()
        self.assertEqual(self.sent, [2])
        self.assertEqual(self.failures,
                         [('setting level to 2', self.error)])
        self.assertEqual(self.settings.values(), {'level': 1})

    def test_describe(self):
        self.settings.add('mode', 0, self.set_level,
                          lambda v: 'choosing mode %u' % v)
        self.settings.change_value('mode', 4)
        self.error = KeyError()
        self.send()
        self.assertEqual(self.failures[0][0], 'choosing mode 4')

    def test_changed_again_while_failing(self):
        # The newer value is still wanted.
        def set_value(value):
            if value == 1:
                self.settings.change_value('other', 2)
                raise KeyError()
            self.sent.append(value)
        self.settings.add('other', 0, set_value)
        self.settings.change_value('other', 1)
        self.send()
        self.assertEqual(self.settings.values()['other'], 2)
        self.send()
        self.assertEqual(self.sent, [2])

    def test_other_errors_raised(self):
        self.settings.change_value('level', 2)
        self.error = OSError()
        with self.assertRaises(OSError):
            self.send()
