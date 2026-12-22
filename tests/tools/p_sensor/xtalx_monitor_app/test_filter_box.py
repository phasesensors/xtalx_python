# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication

from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import MainWindow
from xtalx.tools.p_sensor.xtalx_monitor_app.model import Monitor
from xtalx.tools.p_sensor.xtalx_monitor_app.settings import (
    DEFAULT_DISCARD_OSC, DEFAULT_DISCARD_SECS, MAX_DISCARD_SECS)
from xtalx.tools.p_sensor.xtalx_monitor_app.settings_dialog import (
    FilterBox, discard_text)

from .qt_app import get_app
from .test_settings import temp_settings


class TestSaved(unittest.TestCase):
    def test_round_trip(self):
        qs = temp_settings(self)
        self.assertEqual(settings.load_discard_secs(qs), DEFAULT_DISCARD_SECS)
        self.assertEqual(DEFAULT_DISCARD_SECS, 3)
        for secs in (0, 0.3, 4.7, 5):
            settings.save_discard_secs(qs, secs)
            self.assertEqual(settings.load_discard_secs(qs), secs)

    def test_osc_round_trip(self):
        qs = temp_settings(self)
        self.assertIs(settings.load_discard_osc(qs), DEFAULT_DISCARD_OSC)
        for v in (False, True):
            settings.save_discard_osc(qs, v)
            self.assertIs(settings.load_discard_osc(qs), v)

    def test_kept_in_range(self):
        qs = temp_settings(self)
        for saved, loaded in ((-1, 0), (9, MAX_DISCARD_SECS), (1.26, 1.3),
                              ('junk', DEFAULT_DISCARD_SECS),
                              ('nan', DEFAULT_DISCARD_SECS)):
            qs.setValue('filtering/discard_secs', saved)
            self.assertEqual(settings.load_discard_secs(qs), loaded)


class TestFilterBox(unittest.TestCase):
    def setUp(self):
        get_app()
        self.monitor = Monitor(discard_secs=2.0)
        self.box     = FilterBox(self.monitor)
        self.addCleanup(self.box.deleteLater)
        self.changes = []
        self.box.changed.connect(self.changes.append)
        self.osc_changes = []
        self.box.osc_changed.connect(self.osc_changes.append)

    def test_discard_text(self):
        self.assertEqual(discard_text(2), '2.0 seconds')
        self.assertEqual(discard_text(0.3), '0.3 seconds')
        self.assertEqual(discard_text(0), 'Off')

    def test_slider(self):
        # 0 to 5 seconds in tenths, with ticks every second.
        s = self.box.slider
        self.assertEqual((s.minimum(), s.maximum()), (0, 50))
        self.assertEqual((s.singleStep(), s.tickInterval()), (1, 10))
        self.assertEqual(s.value(), 20)
        self.assertEqual(self.box.value.text(), '2.0 seconds')
        self.assertEqual([e.text() for e in self.box.ends], ['0 s', '5 s'])

    def test_keyboard_applies_at_once(self):
        self.box.slider.setValue(7)
        self.assertEqual(self.monitor.discard_secs, 0.7)
        self.assertEqual(self.changes, [0.7])
        self.assertEqual(self.box.value.text(), '0.7 seconds')
        self.box.slider.setValue(0)
        self.assertEqual(self.changes, [0.7, 0])
        self.assertEqual(self.box.value.text(), 'Off')

    def test_dragging_applies_when_let_go(self):
        s = self.box.slider
        s.setSliderDown(True)
        s.setValue(35)
        self.assertEqual(self.box.value.text(), '3.5 seconds')
        self.assertEqual(self.monitor.discard_secs, 2.0)
        self.assertEqual(self.changes, [])
        s.setSliderDown(False)
        self.assertEqual(self.monitor.discard_secs, 3.5)
        self.assertEqual(self.changes, [3.5])

    def test_osc(self):
        self.assertFalse(self.box.osc.isChecked())
        self.box.osc.click()
        self.assertTrue(self.monitor.discard_osc)
        self.box.osc.click()
        self.assertFalse(self.monitor.discard_osc)
        self.assertEqual(self.osc_changes, [True, False])
        self.assertEqual(self.changes, [])

    def test_osc_disabled_when_off(self):
        # It keeps its state meanwhile.
        self.box.osc.click()
        self.assertTrue(self.box.osc.isEnabled())
        self.box.slider.setValue(0)
        self.assertFalse(self.box.osc.isEnabled())
        self.box.slider.setValue(1)
        self.assertTrue(self.box.osc.isEnabled())
        self.assertTrue(self.box.osc.isChecked())


class TestMainWindowDiscard(unittest.TestCase):
    def setUp(self):
        get_app()

    def make_window(self, qs=None):
        w = MainWindow(scan_usb=False, qsettings=qs)
        self.addCleanup(self.destroy, w)
        return w

    @staticmethod
    def destroy(w):
        w.shutdown()
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def test_default(self):
        self.assertEqual(self.make_window().monitor.discard_secs,
                         DEFAULT_DISCARD_SECS)

    def test_saved(self):
        qs = temp_settings(self)
        settings.save_discard_secs(qs, 0.5)
        self.assertEqual(self.make_window(qs).monitor.discard_secs, 0.5)

    def test_osc_saved(self):
        self.assertIs(self.make_window().monitor.discard_osc,
                      DEFAULT_DISCARD_OSC)
        qs = temp_settings(self)
        settings.save_discard_osc(qs, False)
        self.assertIs(self.make_window(qs).monitor.discard_osc, False)

    def test_settings_dialog(self):
        # Beside the Memory section, a third of the width, and changes are
        # applied and saved.
        qs = temp_settings(self)
        w  = self.make_window(qs)
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        mem, filt = dialog.memory, dialog.filtering
        self.assertEqual(mem.geometry().top(), filt.geometry().top())
        self.assertLess(mem.geometry().right(), filt.geometry().left())
        self.assertAlmostEqual(filt.width() / (mem.width() + filt.width()),
                               1 / 3, delta=0.05)
        filt.slider.setValue(12)
        self.assertEqual(w.monitor.discard_secs, 1.2)
        self.assertEqual(settings.load_discard_secs(qs), 1.2)
        filt.osc.click()
        self.assertIs(settings.load_discard_osc(qs), False)
        # The value is on the same line as its name, at the right.
        self.assertGreater(filt.value.geometry().left(), filt.width() / 2)
