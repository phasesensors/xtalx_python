# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import types
import unittest
from unittest import mock

from PySide6.QtCore import QEvent, QPoint, Qt
from PySide6.QtGui import QHelpEvent

from xtalx.tools.p_sensor.xtalx_monitor_app import sensor_info
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_info import (
    GAP, NO_SENSOR, SMALLER_PTS, ElidedLabel, SensorInfoPanel, info_texts)

from .qt_app import get_app


SHA1 = '3f2a9c1d8e7b6a5f4e3d2c1b0a9f8e7d6c5b4a39'


def xhtiss_entry():
    sensor = types.SimpleNamespace(fw_version_str='0.9.5', git_sha1=SHA1,
                                   report_id=1536)
    return types.SimpleNamespace(name='XHTISS-2-1000516', sensor=sensor,
                                 adapter='XSPI-2-3020026')


def xti_entry():
    sensor = types.SimpleNamespace(fw_version_str='1.1.3', git_sha1='9a8b7c6',
                                   report_id=None)
    return types.SimpleNamespace(name='XTI-7-1000035', sensor=sensor,
                                 adapter=None)


def fake_entry():
    return types.SimpleNamespace(name='FAKE-1', sensor=object(), adapter=None)


class TestInfoTexts(unittest.TestCase):
    def test_xhtiss(self):
        self.assertEqual(info_texts(xhtiss_entry()),
                         ('XHTISS-2-1000516', 'via XSPI-2-3020026',
                          '0.9.5 (%s)' % SHA1, 'Calibration ID 1536'))

    def test_xti(self):
        # No adapter, and no report ID from older firmware.
        self.assertEqual(info_texts(xti_entry()),
                         ('XTI-7-1000035', None, '1.1.3 (9a8b7c6)',
                          'Calibration ID \N{EN DASH}'))

    def test_fake(self):
        self.assertEqual(info_texts(fake_entry()),
                         ('FAKE-1', None, '\N{EN DASH}',
                          'Calibration ID \N{EN DASH}'))

    def test_no_sha1(self):
        e = xti_entry()
        for sha1 in ('', None):
            e.sensor.git_sha1 = sha1
            self.assertEqual(info_texts(e)[2], '1.1.3')


class TestSensorInfoPanel(unittest.TestCase):
    def setUp(self):
        self.app   = get_app()
        self.panel = SensorInfoPanel()
        self.panel.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
        self.panel.resize(400, self.panel.sizeHint().height())
        self.panel.show()
        self.addCleanup(self.panel.deleteLater)
        self.addCleanup(self.panel.close)

    def shown(self):
        self.app.processEvents()
        return [l.text() for l in self.panel.labels if l.isVisible()]

    def test_section(self):
        self.assertEqual(self.panel.title(), 'Sensor')

    def test_entries(self):
        self.assertEqual(self.shown(), [NO_SENSOR, '', ''])
        self.assertFalse(self.panel.name.isEnabled())

        self.panel.set_entry(xhtiss_entry())
        self.assertEqual(self.shown(), list(info_texts(xhtiss_entry())))
        self.assertTrue(self.panel.name.isEnabled())

        # The "via" line is left out for an XTI.
        self.panel.set_entry(xti_entry())
        texts = info_texts(xti_entry())
        self.assertEqual(self.shown(), [texts[0]] + list(texts[2:]))

        self.panel.set_entry(None)
        self.assertEqual(self.shown(), [NO_SENSOR, '', ''])

    def test_gap(self):
        # A gap after the "via" line, or the name if there's none, and
        # none between the lines below it.
        p = self.panel
        for e, above in ((xhtiss_entry(), p.via), (xti_entry(), p.name)):
            p.set_entry(e)
            self.app.processEvents()
            self.assertGreaterEqual(p.firmware.geometry().top() -
                                    above.geometry().bottom() - 1, GAP)
            self.assertLess(p.calibration.geometry().top() -
                            p.firmware.geometry().bottom() - 1, GAP)

    def test_copy(self):
        # Every line shown, in full.
        self.assertFalse(self.panel.copy_action.isEnabled())
        self.panel.set_entry(xhtiss_entry())
        self.assertTrue(self.panel.copy_action.isEnabled())
        self.assertIn(self.panel.copy_action, self.panel.actions())
        clipboard = mock.Mock()
        with mock.patch.object(sensor_info.QApplication, 'clipboard',
                               return_value=clipboard):
            self.panel.copy_action.trigger()
        clipboard.setText.assert_called_once_with(
            'XHTISS-2-1000516\nvia XSPI-2-3020026\n0.9.5 (%s)\n'
            'Calibration ID 1536' % SHA1)

        self.panel.set_entry(xti_entry())
        self.assertEqual(self.panel.details,
                         'XTI-7-1000035\n1.1.3 (9a8b7c6)\n'
                         'Calibration ID \N{EN DASH}')
        self.panel.set_entry(None)
        self.assertFalse(self.panel.copy_action.isEnabled())

    def test_same_height(self):
        # As high as with a "via" line, whatever is shown.
        self.panel.set_entry(xhtiss_entry())
        h = self.panel.sizeHint().height()
        for e in (xti_entry(), None, fake_entry()):
            self.panel.set_entry(e)
            self.assertEqual(self.panel.sizeHint().height(), h)
            self.assertEqual(self.panel.minimumSizeHint().height(), h)

    def test_via_smaller(self):
        self.assertEqual(self.panel.via.font().pointSizeF(),
                         self.panel.name.font().pointSizeF() - SMALLER_PTS)

    def test_long_values_dont_widen(self):
        # A long SHA-1 is elided, rather than widening the sidebar.
        w = self.panel.sizeHint().width()
        m = self.panel.minimumSizeHint().width()
        self.panel.set_entry(xhtiss_entry())
        self.assertEqual(self.panel.sizeHint().width(), w)
        self.assertEqual(self.panel.minimumSizeHint().width(), m)


class TestElidedLabel(unittest.TestCase):
    def setUp(self):
        self.app   = get_app()
        self.label = ElidedLabel()
        self.label.setText('SHA1: ' + SHA1)
        self.label.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
        self.label.show()
        self.addCleanup(self.label.deleteLater)
        self.addCleanup(self.label.close)

    def tooltip(self):
        event = QHelpEvent(QEvent.Type.ToolTip, QPoint(5, 5), QPoint(50, 50))
        with mock.patch.object(sensor_info.QToolTip, 'showText') as show:
            self.label.event(event)
        return show

    def test_elided(self):
        full = self.label.fontMetrics().horizontalAdvance(self.label.text())
        self.label.resize(full // 2, self.label.height())
        self.app.processEvents()
        shown = self.label.shown_text()
        self.assertTrue(shown.startswith('SHA1: '))
        self.assertTrue(shown.endswith('\N{HORIZONTAL ELLIPSIS}'))
        self.tooltip().assert_called_once_with(QPoint(50, 50),
                                               self.label.text(), self.label)

    def test_not_elided(self):
        full = self.label.fontMetrics().horizontalAdvance(self.label.text())
        self.label.resize(full + 20, self.label.height())
        self.app.processEvents()
        self.assertEqual(self.label.shown_text(), self.label.text())
        self.tooltip().assert_not_called()
