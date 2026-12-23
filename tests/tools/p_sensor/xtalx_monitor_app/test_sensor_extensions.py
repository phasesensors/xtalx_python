# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest
from unittest import mock

from PySide6.QtCore import Qt

from xtalx.p_sensor import XHTISM, XHTISS, XTI, XTIHR
from xtalx.p_sensor.xtihr import (XF_P_POWER_CONTROL, XF_T_POWER_CONTROL,
                                  XPS_P_ENABLED, XPS_T_ENABLED)
from xtalx.tools.p_sensor.xtalx_monitor_app.extension import extensions_for
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (KIND_XTI, Monitor,
                                                          SensorEntry)
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_extensions import (
    FILTER_COEFS, OSC_SETTINGS, XhtismExtension, XhtissExtension,
    XtihrExtension, default_extensions)
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_info import SensorInfoPanel

from .qt_app import get_app


BOTH_OSCS = XF_T_POWER_CONTROL | XF_P_POWER_CONTROL
BOTH_ON   = XPS_T_ENABLED | XPS_P_ENABLED


def make_sensor(driver, features=BOTH_OSCS, power_state=BOTH_ON):
    '''
    Returns a stand-in for a sensor that driver made.  An XTIHR has the
    given features and power state.
    '''
    sensor = mock.create_autospec(driver, instance=True)
    sensor.fw_version_str = '0.9.5'
    sensor.git_sha1       = '9a8b7c6'
    sensor.report_id      = 1536
    if driver is XTIHR:
        sensor.features = features
        sensor.get_iir_alpha_shift.return_value = (11, 9)
        sensor.get_power_state.return_value     = power_state
    elif driver is XHTISS:
        sensor.get_flash_params.return_value = (9, 10, 250)
    elif driver is XHTISM:
        sensor.get_coefficients.return_value = (0, 9)
    return sensor


class ExtensionTestCase(unittest.TestCase):
    '''
    Shows sensors in a panel with the monitor's own extensions.
    '''
    def setUp(self):
        self.app        = get_app()
        self.extensions = default_extensions()
        self.monitor    = Monitor(extensions=self.extensions)
        self.panel      = SensorInfoPanel(extensions=self.extensions)
        self.panel.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
        self.panel.show()
        self.addCleanup(self.panel.deleteLater)
        self.addCleanup(self.panel.close)

    def make_entry(self, sensor):
        '''
        Returns the SensorEntry of sensor, just connected.
        '''
        e = SensorEntry(self.monitor, 'SENSOR-1', sensor, KIND_XTI)
        e.thread = mock.Mock()
        return e

    def read_settings(self, e):
        '''
        Does what e's reading thread does first.
        '''
        for ext in extensions_for(self.extensions, e.sensor):
            ext.add_settings(e, e.settings)
        self.panel.refresh()

    def show(self, sensor):
        '''
        Selects sensor; returns its entry.
        '''
        e = self.make_entry(sensor)
        self.panel.set_entry(e)
        self.read_settings(e)
        return e


class TestDefaults(ExtensionTestCase):
    def test_types(self):
        for driver, types in ((XTIHR, [XtihrExtension]),
                              (XHTISS, [XhtissExtension]),
                              (XHTISM, [XhtismExtension]), (XTI, [])):
            exts = extensions_for(self.extensions, make_sensor(driver))
            self.assertEqual([type(e) for e in exts], types)

    def test_same_height(self):
        h = self.panel.sizeHint().height()
        for driver in (XTIHR, XHTISS, XHTISM, XTI):
            e = self.show(make_sensor(driver))
            e.adapter = 'XSPI-2-1'
            self.panel.refresh()
            self.app.processEvents()
            self.assertEqual(self.panel.sizeHint().height(), h)
            self.assertGreaterEqual(
                h, self.panel.layout().totalSizeHint().height())


class TestFilters(ExtensionTestCase):
    def shown(self):
        '''
        Returns the text of each filter line shown.
        '''
        return [ext.filters.text() for ext in self.extensions
                if ext.filters.isVisible()]

    def test_each_type(self):
        for driver, text in ((XTIHR, 'T 11, P 9'), (XHTISS, 'T 9, P 10'),
                             (XHTISM, 'T 0, P 9')):
            text = 'Filter coefficients: ' + text
            self.show(make_sensor(driver))
            self.assertEqual(self.shown(), [text])
            self.assertTrue(self.panel.details().endswith('\n' + text))
        self.show(make_sensor(XTI))
        self.assertEqual(self.shown(), [])
        self.panel.set_entry(None)
        self.assertEqual(self.shown(), [])

    def test_read_later(self):
        # As they are, just after the sensor connects.
        e = self.make_entry(make_sensor(XHTISS))
        self.panel.set_entry(e)
        self.assertEqual(self.shown(), [])
        self.assertNotIn('Filter', self.panel.details())
        self.read_settings(e)
        self.assertEqual(len(self.shown()), 1)

    def test_kept_when_disconnected(self):
        # Like the rest of what is known about the sensor.
        e = self.show(make_sensor(XHTISS))
        e.thread = None
        self.panel.refresh()
        self.assertEqual(self.shown(), ['Filter coefficients: T 9, P 10'])

    def test_not_changeable(self):
        e = self.show(make_sensor(XTIHR))
        with self.assertRaises(ValueError):
            e.change_value(FILTER_COEFS, (1, 1))


class TestOscillators(ExtensionTestCase):
    def setUp(self):
        super().setUp()
        self.row = self.extensions[0].oscillators

    def checked(self):
        return {osc: b.isChecked() for osc, b in self.row.boxes.items()
                if b.isVisible()}

    def test_only_if_switchable(self):
        for sensor in (make_sensor(XHTISS), make_sensor(XTI),
                       make_sensor(XTIHR, features=0)):
            self.show(sensor)
            self.assertFalse(self.row.isVisible())
        self.show(make_sensor(XTIHR, power_state=XPS_T_ENABLED))
        self.assertEqual(self.checked(), {'T': True, 'P': False})

        # Only those the sensor can switch.
        e = self.show(make_sensor(XTIHR, features=XF_P_POWER_CONTROL))
        self.assertEqual(self.checked(), {'P': True})

        # Not once it has disconnected.
        e.thread = None
        self.panel.refresh()
        self.assertFalse(self.row.isVisible())

    def test_same_height_without(self):
        h = self.panel.sizeHint().height()
        self.show(make_sensor(XTIHR, features=0))
        self.assertEqual(self.panel.sizeHint().height(), h)

    def test_switching(self):
        e = self.show(make_sensor(XTIHR))
        self.row.boxes['T'].click()
        self.assertEqual(e.setting_values()[OSC_SETTINGS['T']], False)
        self.assertEqual(e.setting_values()[OSC_SETTINGS['P']], True)
        e.settings.send_changes((), None)
        e.sensor.set_t_oscillator_power.assert_called_once_with(False)
        e.sensor.set_p_oscillator_power.assert_not_called()

        # A change from elsewhere shows, and isn't taken for a click.
        e.change_value(OSC_SETTINGS['T'], True)
        with mock.patch.object(e, 'change_value') as change:
            self.panel.refresh()
        self.assertEqual(self.checked(), {'T': True, 'P': True})
        change.assert_not_called()
