# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import contextlib
import io
import unittest

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication

from xtalx.tools.p_sensor.xtalx_monitor_app.app import MainWindow, parse_args

from .qt_app import get_app


class TestParseArgs(unittest.TestCase):
    def test_defaults(self):
        args, qt_args = parse_args([])
        self.assertFalse(args.enable_fake_support)
        self.assertEqual(args.sensors, 1)
        self.assertIsNone(args.seed)
        self.assertEqual(qt_args, [])

    def test_fake_support(self):
        args, _ = parse_args(['--enable-fake-support', '--sensors', '3',
                              '--seed', '7'])
        self.assertTrue(args.enable_fake_support)
        self.assertEqual(args.sensors, 3)
        self.assertEqual(args.seed, 7)

    def test_fake_options_need_fake_support(self):
        for argv in (['--sensors', '3'], ['--seed', '7']):
            with self.subTest(argv=argv):
                stderr = io.StringIO()
                with (contextlib.redirect_stderr(stderr),
                      self.assertRaises(SystemExit)):
                    parse_args(argv)
                self.assertIn('needs --enable-fake-support',
                              stderr.getvalue())


class TestMainWindow(unittest.TestCase):
    '''
    Builds the window without showing it or scanning USB.
    '''
    def setUp(self):
        get_app()

    def make_window(self, **kwargs):
        w = MainWindow(scan_usb=False, **kwargs)
        self.addCleanup(self.destroy, w)
        return w

    @staticmethod
    def destroy(w):
        w.shutdown()
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def test_no_fake_support_by_default(self):
        w = self.make_window(nsensors=3)
        self.assertIsNone(w.ctl)
        self.assertIsNone(w.sensors.plus)
        self.assertIsNotNone(w.sensors.minus)
        self.assertEqual(w.monitor.entries, [])
        self.assertIsNone(w.monitor.controller)

    def test_fake_support(self):
        w = self.make_window(nsensors=2, fake_support=True)
        self.assertIsNotNone(w.ctl)
        self.assertIsNotNone(w.sensors.plus)
        self.assertEqual([e.name for e in w.monitor.entries],
                         ['FAKE-1', 'FAKE-2'])
        self.assertIs(w.monitor.controller_entry, w.monitor.entries[0])
        self.assertEqual(w.ctl.combo.count(), 2)
