# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication

from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import MainWindow
from xtalx.tools.p_sensor.xtalx_monitor_app.settings import (
    DEFAULT_DISCARD_SECS, MAX_DISCARD_SECS)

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

    def test_kept_in_range(self):
        qs = temp_settings(self)
        for saved, loaded in ((-1, 0), (9, MAX_DISCARD_SECS), (1.26, 1.3),
                              ('junk', DEFAULT_DISCARD_SECS),
                              ('nan', DEFAULT_DISCARD_SECS)):
            qs.setValue('filtering/discard_secs', saved)
            self.assertEqual(settings.load_discard_secs(qs), loaded)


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
