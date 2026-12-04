# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import contextlib
import io
import unittest
from unittest import mock

from PySide6.QtCore import QEvent, QTimer
from PySide6.QtWidgets import QApplication

from xtalx.tools.p_sensor.xtalx_monitor_app import app as app_module
from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import (
    APP_NAME, MainWindow, parse_args, wait_for_recorders)
from xtalx.tools.p_sensor.xtalx_monitor_app.model import HISTORY_RATE_HZ
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import MSAA

from .qt_app import get_app
from .test_settings import temp_settings


class TestParseArgs(unittest.TestCase):
    def test_defaults(self):
        args, qt_args = parse_args([])
        self.assertFalse(args.enable_fake_support)
        self.assertEqual(args.sensors, 1)
        self.assertIsNone(args.seed)
        self.assertEqual(args.history, 0)
        self.assertEqual(args.msaa, MSAA)
        self.assertEqual(qt_args, [])

    def test_msaa(self):
        self.assertEqual(parse_args(['--msaa', '0'])[0].msaa, 0)
        self.assertEqual(parse_args(['--msaa', '8'])[0].msaa, 8)
        stderr = io.StringIO()
        with (contextlib.redirect_stderr(stderr),
              self.assertRaises(SystemExit)):
            parse_args(['--msaa', '-1'])
        self.assertIn('--msaa must be 0 or more', stderr.getvalue())

    def test_fake_support(self):
        args, _ = parse_args(['--enable-fake-support', '--sensors', '3',
                              '--seed', '7', '--history', '65000'])
        self.assertTrue(args.enable_fake_support)
        self.assertEqual(args.sensors, 3)
        self.assertEqual(args.seed, 7)
        self.assertEqual(args.history, 65000)

    def test_fake_options_need_fake_support(self):
        for argv in (['--sensors', '3'], ['--seed', '7'],
                     ['--history', '100']):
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

    def test_fake_history(self):
        w = self.make_window(nsensors=2, fake_support=True, history_secs=10)
        for e in w.monitor.entries:
            self.assertEqual(len(e.history), 10 * HISTORY_RATE_HZ)
            for s in w.plots.series[e].values():
                self.assertEqual(s.npoints(), len(e.history))


class TestMain(unittest.TestCase):
    def test_names_bundle_first(self):
        # A framework-build Python (such as python.org's) runs from its own
        # Python.app, so macOS would name the app "Python" unless main()
        # renames the bundle before the QApplication is created.
        calls = mock.Mock()
        patches = (
            mock.patch('xtalx.macos.bundle.set_bundle_name',
                       calls.set_bundle_name),
            mock.patch.object(app_module, 'QApplication',
                              calls.QApplication),
            mock.patch.object(app_module, 'MainWindow', calls.MainWindow),
            mock.patch.object(app_module, 'QIcon'),
            mock.patch('glotlib2.pyside6.init_backend',
                       calls.init_backend),
        )
        calls.QApplication.return_value.exec.return_value = 0
        calls.MainWindow.return_value.reachable_recorders.return_value = []
        with contextlib.ExitStack() as stack:
            for p in patches:
                stack.enter_context(p)
            self.assertEqual(app_module.main([]), 0)

        names = [c[0] for c in calls.mock_calls]
        self.assertIn('set_bundle_name', names)
        self.assertEqual(calls.set_bundle_name.call_args,
                         mock.call(APP_NAME))
        self.assertLess(names.index('set_bundle_name'),
                        names.index('QApplication'))

    def run_main(self, argv):
        '''
        Runs main(argv) with nothing created, and returns the mocks it used.
        '''
        calls = mock.Mock()
        calls.QApplication.return_value.exec.return_value = 0
        calls.MainWindow.return_value.reachable_recorders.return_value = []
        with contextlib.ExitStack() as stack:
            for target in ('QApplication', 'MainWindow', 'QIcon'):
                stack.enter_context(mock.patch.object(
                    app_module, target, getattr(calls, target)))
            stack.enter_context(mock.patch('glotlib2.pyside6.init_backend',
                                           calls.init_backend))
            stack.enter_context(
                mock.patch('xtalx.macos.bundle.set_bundle_name'))
            self.assertEqual(app_module.main(argv), 0)
        return calls

    def test_msaa(self):
        calls = self.run_main([])
        calls.init_backend.assert_called_once_with(msaa=MSAA)
        self.assertEqual(calls.MainWindow.call_args.kwargs['msaa'], MSAA)

    def test_no_msaa(self):
        calls = self.run_main(['--msaa', '0'])
        calls.init_backend.assert_called_once_with(msaa=None)
        self.assertEqual(calls.MainWindow.call_args.kwargs['msaa'], 0)


class ClosingRecorder:
    '''
    A recorder whose closed queues finish one per closing() call after the
    first `delay` calls.
    '''
    def __init__(self, n, delay=0):
        self.n     = n
        self.delay = delay

    def closing(self):
        if self.delay:
            self.delay -= 1
        elif self.n:
            self.n -= 1
        return self.n


class TestWaitForRecorders(unittest.TestCase):
    def setUp(self):
        get_app()

    def test_nothing_to_wait_for(self):
        with mock.patch.object(app_module, 'QProgressDialog') as dialog:
            self.assertTrue(wait_for_recorders([ClosingRecorder(0)]))
            dialog.assert_not_called()

    def test_waits_until_sent(self):
        recs = [ClosingRecorder(2, delay=3), ClosingRecorder(1)]
        self.assertTrue(wait_for_recorders(recs, poll_ms=1, offscreen=True))
        self.assertEqual([r.n for r in recs], [0, 0])

    def test_quit_without_saving(self):
        rec = ClosingRecorder(1, delay=10 ** 9)

        def cancel():
            for w in QApplication.topLevelWidgets():
                if isinstance(w, app_module.QProgressDialog):
                    w.cancel()

        QTimer.singleShot(50, cancel)
        self.assertFalse(wait_for_recorders([rec], poll_ms=5,
                                            offscreen=True))

    def test_shutdown_closes_recorders(self):
        w = MainWindow(scan_usb=False)
        w._recording_changed(settings.LOCAL,
                             settings.DestinationSettings(True))
        w.recorders['local'].set_enabled(True)
        w.shutdown()
        self.assertFalse(w.recorders['local'].enabled)
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)


class TestSpans(unittest.TestCase):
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

    def test_presets(self):
        w = self.make_window()
        follow = [w.follow_combo.itemText(i)
                  for i in range(w.follow_combo.count())]
        self.assertEqual(follow[0], 'Last 10 seconds')
        self.assertEqual(follow[-1], 'Last 24 hours')
        self.assertEqual(len(follow), 14)
        draw = [w.draw_combo.itemText(i) for i in range(w.draw_combo.count())]
        self.assertEqual(draw[0], 'Last 30 minutes')
        self.assertEqual(draw[-2:], ['Last week', 'All'])
        self.assertEqual(len(draw), 12)
        # The defaults: what the monitor did before there was a choice.
        self.assertEqual(w.follow_combo.currentText(), 'Last 5 minutes')
        self.assertEqual(w.draw_combo.currentText(), 'All')
        self.assertEqual((w.plots.follow_secs, w.plots.draw_secs),
                         (300, None))

    def test_changes_apply_and_are_saved(self):
        qs = temp_settings(self)
        w  = self.make_window(qs)
        w.plots.following = False
        w.follow_combo.setCurrentText('Last hour')
        self.assertEqual(w.plots.follow_secs, 3600)
        self.assertTrue(w.plots.following)
        w.draw_combo.setCurrentText('Last 6 hours')
        self.assertEqual(w.plots.draw_secs, 6 * 3600)
        self.assertEqual(qs.value('plots/follow_secs', type=int), 3600)
        self.assertEqual(qs.value('plots/draw_secs', type=int), 6 * 3600)
        w.draw_combo.setCurrentText('All')
        self.assertEqual(qs.value('plots/draw_secs', type=int), 0)

        # A new window starts with them.
        w2 = self.make_window(qs)
        self.assertEqual(w2.follow_combo.currentText(), 'Last hour')
        self.assertEqual(w2.draw_combo.currentText(), 'All')
        self.assertIsNone(w2.plots.draw_secs)

    def test_unknown_saved_spans(self):
        qs = temp_settings(self)
        qs.setValue('plots/follow_secs', 123)
        qs.setValue('plots/draw_secs', 456)
        w = self.make_window(qs)
        self.assertEqual(w.follow_combo.currentText(), 'Last 5 minutes')
        self.assertEqual(w.draw_combo.currentText(), 'All')

    def test_trim_timer(self):
        w = self.make_window()
        self.assertTrue(w.trim_timer.isActive())
        self.assertEqual(w.trim_timer.interval(), 30 * 60 * 1000)
        w.shutdown()
        self.assertFalse(w.trim_timer.isActive())
