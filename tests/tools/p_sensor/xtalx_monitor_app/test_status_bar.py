# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from PySide6.QtCore import QEvent
from PySide6.QtGui import QFont, QFontMetricsF
from PySide6.QtWidgets import QApplication

from xtalx.tools.p_sensor.xtalx_monitor_app.app import MainWindow
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import (MouseReadout,
                                                          PlotPanel)
from xtalx.tools.p_sensor.xtalx_monitor_app.status_bar import (MouseStatus,
                                                               tabular)

from .qt_app import get_app


class TestTabular(unittest.TestCase):
    def test_digits_same_width(self):
        get_app()
        fm = QFontMetricsF(tabular(QApplication.font()))
        self.assertEqual(fm.horizontalAdvance('1111111111'),
                         fm.horizontalAdvance('0000000000'))
        self.assertEqual(
            tabular(QApplication.font()).featureValue(QFont.Tag('tnum')), 1)


class TestMouseStatus(unittest.TestCase):
    def setUp(self):
        get_app()
        self.ms = MouseStatus(PlotPanel.y_labels())
        self.addCleanup(self.ms.deleteLater)
        self.fields = (self.ms.time, self.ms.elapsed, self.ms.name,
                       self.ms.value)

    def texts(self):
        return [f.text() for f in self.fields]

    def test_readout(self):
        self.ms.set_readout(MouseReadout('2026-12-03 17:49:13.3', 167.74,
                                         'Pressure (PSI)', 13.58844))
        self.assertEqual(self.texts(),
                         ['2026-12-03 17:49:13.3', '167.7 s',
                          'Pressure (PSI) =', '13.5884'])
        # Leaving the plots keeps the last readout, so crossing the gap
        # between plots doesn't flicker.
        self.ms.set_readout(None)
        self.assertEqual(self.texts(),
                         ['2026-12-03 17:49:13.3', '167.7 s',
                          'Pressure (PSI) =', '13.5884'])

    def test_empty_at_start(self):
        self.assertEqual(self.texts(), ['', '', '', ''])

    def test_fixed_widths(self):
        # Every field is fixed, wide enough for its widest text.
        widths = [f.width() for f in self.fields]
        for f in self.fields:
            self.assertEqual(f.minimumWidth(), f.maximumWidth())
        longest = max(PlotPanel.y_labels(), key=len)
        for readout in (MouseReadout('2026-12-31 23:59:59.9', -1234567.8,
                                     longest, -262999.1234),
                        MouseReadout('2026-01-01 00:00:00.0', 0.0,
                                     'Pressure (PSI)', 1.0)):
            self.ms.set_readout(readout)
            self.assertEqual([f.width() for f in self.fields], widths)
            for f in self.fields:
                fm = QFontMetricsF(f.font())
                self.assertLessEqual(fm.horizontalAdvance(f.text()),
                                     f.width())


class TestMainWindowStatusBar(unittest.TestCase):
    def test_mouse_and_messages(self):
        get_app()
        w = MainWindow(scan_usb=False)
        try:
            w.show()
            ms = w.mouse_status
            w.plots.mouse_data.emit(MouseReadout('2026-12-03 17:49:13.3',
                                                 1.0, 'Pressure (PSI)', 2.0))
            self.assertEqual(ms.value.text(), '2.0000')
            self.assertFalse(ms.isHidden())

            # A temporary message takes the whole bar, then gives it back.
            sbar = w.statusBar()
            sbar.showMessage('FAKE-1 connected.')
            self.assertTrue(ms.isHidden())
            sbar.clearMessage()
            self.assertFalse(ms.isHidden())
            self.assertEqual(ms.value.text(), '2.0000')

            # Moving the mouse outside the plots leaves a message alone; over
            # a plot, the readout replaces it.
            sbar.showMessage('FAKE-1 departed: unplugged', 10000)
            w.plots.mouse_data.emit(None)
            self.assertEqual(sbar.currentMessage(),
                             'FAKE-1 departed: unplugged')
            self.assertTrue(ms.isHidden())
            w.plots.mouse_data.emit(MouseReadout('2026-12-03 17:49:14.0',
                                                 1.7, 'Pressure (PSI)', 3.0))
            self.assertEqual(sbar.currentMessage(), '')
            self.assertFalse(ms.isHidden())
            self.assertEqual(ms.value.text(), '3.0000')
        finally:
            w.shutdown()
            w.hide()
            w.deleteLater()
            QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
