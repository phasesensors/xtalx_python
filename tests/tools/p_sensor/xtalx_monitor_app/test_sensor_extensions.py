# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest
from unittest import mock

from PySide6.QtCore import Qt

from xtalx.p_sensor import XHTISM, XHTISS, XTI, XTIHR
from xtalx.tools.p_sensor.xtalx_monitor_app.extension import extensions_for
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (KIND_XTI, Monitor,
                                                          SensorEntry)
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_extensions import (
    FILTER_COEFS, XhtismExtension, XhtissExtension, XtihrExtension,
    default_extensions)
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_info import SensorInfoPanel

from .qt_app import get_app


def make_sensor(driver):
    '''
    Returns a stand-in for a sensor that driver made.
    '''
    sensor = mock.create_autospec(driver, instance=True)
    sensor.fw_version_str = '0.9.5'
    sensor.git_sha1       = '9a8b7c6'
    sensor.report_id      = 1536
    if driver is XTIHR:
        sensor.get_iir_alpha_shift.return_value = (11, 9)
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
