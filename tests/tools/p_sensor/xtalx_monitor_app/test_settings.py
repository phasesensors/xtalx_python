# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import shutil
import sys
import tempfile
import unittest
from unittest import mock

from PySide6.QtCore import QEvent, QPoint, QSettings, Qt
from PySide6.QtGui import QAction, QFontMetricsF, QKeySequence
from PySide6.QtWidgets import QApplication, QPushButton

from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import MainWindow
from xtalx.tools.p_sensor.xtalx_monitor_app.recorder import (
    CHECKING, HOST, REFLECTOR_PORT, Recorder, SeriesStatus)
from xtalx.tools.p_sensor.xtalx_monitor_app.settings import LOCAL, REFLECTOR
from xtalx.tools.p_sensor.xtalx_monitor_app.settings_dialog import (
    CHECK_PERIOD_SECS, CHECKING_COLOR, CONNECTED_COLOR, ERROR_COLOR,
    STALL_SECS, TABLE_ROWS, DestinationBox, connection_status, ink_center,
    rows_height, summary)

from .qt_app import get_app


def temp_settings(test):
    '''
    Returns a QSettings in a file of its own, removed after the test.
    '''
    d = tempfile.mkdtemp()
    test.addCleanup(shutil.rmtree, d)
    return QSettings(os.path.join(d, 'settings.ini'),
                     QSettings.Format.IniFormat)


class TestSettings(unittest.TestCase):
    def test_defaults(self):
        qs = temp_settings(self)
        self.assertFalse(settings.load_enabled(qs, LOCAL))
        self.assertFalse(settings.load_enabled(qs, REFLECTOR))

    def test_round_trip(self):
        qs = temp_settings(self)
        settings.save_enabled(qs, REFLECTOR, True)
        again = QSettings(qs.fileName(), QSettings.Format.IniFormat)
        self.assertTrue(settings.load_enabled(again, REFLECTOR))
        self.assertFalse(settings.load_enabled(again, LOCAL))
        settings.save_enabled(qs, REFLECTOR, False)
        again = QSettings(qs.fileName(), QSettings.Format.IniFormat)
        self.assertFalse(settings.load_enabled(again, REFLECTOR))


class TestSummary(unittest.TestCase):
    NOW = 1000.0

    def test_off(self):
        self.assertEqual(summary(False, {}, self.NOW, None), 'Off.')
        self.assertEqual(
            summary(False, {'S-1': SeriesStatus(3, 1, self.NOW - 1)},
                    self.NOW, None),
            'Off; still sending 3 readings.')

    def test_on(self):
        self.assertEqual(summary(True, {}, self.NOW, self.NOW),
                         'On; waiting for readings.')
        sts = {'S-1': SeriesStatus(1, 10, self.NOW - 5),
               'S-2': SeriesStatus(0, 10, self.NOW - 5)}
        self.assertEqual(summary(True, sts, self.NOW, self.NOW - 60),
                         'On: 2 sensors, 1 reading waiting.')

    def test_stuck_after_writing(self):
        sts = {'S-1': SeriesStatus(5, 10, self.NOW - STALL_SECS - 1),
               'S-2': SeriesStatus(0, 10, self.NOW - STALL_SECS - 1)}
        self.assertEqual(summary(True, sts, self.NOW, self.NOW - 500),
                         'Not writing (S-1): is the server running?')

    def test_stuck_before_first_write(self):
        sts = {'S-1': SeriesStatus(5, 0, None)}
        self.assertEqual(summary(True, sts, self.NOW, self.NOW - 10),
                         'On: 1 sensor, 5 readings waiting.')
        self.assertEqual(
            summary(True, sts, self.NOW, self.NOW - STALL_SECS - 1),
            'Not writing (S-1): is the server running?')


class StubRecorder:
    def __init__(self):
        self.enabled  = False
        self.statuses = {}

    def set_enabled(self, enabled):
        self.enabled = enabled

    def status(self):
        return self.statuses


class StubChecker:
    def __init__(self):
        self.outcome  = CHECKING
        self.starts   = 0
        self.busy     = False
        self.last_age = None

    def start(self):
        self.starts += 1

    def running(self):
        return self.busy

    def age(self):
        return self.last_age

    def result(self):
        return self.outcome


class TestConnectionStatus(unittest.TestCase):
    def test_statuses(self):
        self.assertEqual(connection_status(None),
                         (CONNECTED_COLOR, 'Connected'))
        self.assertEqual(connection_status(CHECKING),
                         (CHECKING_COLOR, 'Checking...'))
        self.assertEqual(connection_status('[Errno 61] Connection refused'),
                         (ERROR_COLOR, '[Errno 61] Connection refused'))


class TestInkCenter(unittest.TestCase):
    def test_capital_middle(self):
        get_app()
        font = QApplication.font()
        fm   = QFontMetricsF(font)
        for scale in (1, 2):
            # Half-way up the capitals, give or take a device pixel.
            self.assertAlmostEqual(ink_center(font, 'C', scale),
                                   fm.ascent() - fm.capHeight() / 2,
                                   delta=1)
        self.assertEqual(ink_center(font, ' ', 2), fm.ascent() / 2)


class TestDestinationBox(unittest.TestCase):
    def setUp(self):
        get_app()
        self.rec     = StubRecorder()
        self.checker = StubChecker()
        self.box     = DestinationBox(LOCAL, False, self.rec, self.checker)
        self.addCleanup(self.box.deleteLater)
        self.changes = []
        self.box.changed.connect(self.changes.append)

    def test_toggle(self):
        self.assertEqual(self.box.button.text(), 'Start recording')
        self.box.button.click()
        self.assertTrue(self.rec.enabled)
        self.assertEqual(self.box.button.text(), 'Stop recording')
        self.assertEqual(self.changes, [True])
        self.box.button.click()
        self.assertFalse(self.rec.enabled)
        self.assertEqual(self.box.status.text(), 'Off.')
        self.assertEqual(self.changes, [True, False])

    def test_connection_status(self):
        self.assertEqual(self.box.connection.text(), 'Checking...')
        self.assertEqual(self.box.dot.color, CHECKING_COLOR)
        self.checker.outcome = None
        self.box.refresh()
        self.assertEqual(self.box.connection.text(), 'Connected')
        self.assertEqual(self.box.dot.color, CONNECTED_COLOR)
        self.checker.outcome = 'No answer'
        self.box.refresh()
        self.assertEqual(self.box.connection.text(), 'No answer')
        self.assertEqual(self.box.dot.color, ERROR_COLOR)

    def test_checks_periodically(self):
        self.box.check()
        self.assertEqual(self.checker.starts, 1)
        # Not while one is running, nor until the last is old enough.
        self.checker.busy = True
        self.box.check()
        self.checker.busy     = False
        self.checker.last_age = CHECK_PERIOD_SECS / 2
        self.box.check()
        self.assertEqual(self.checker.starts, 1)
        self.checker.last_age = CHECK_PERIOD_SECS
        self.box.check()
        self.assertEqual(self.checker.starts, 2)

    def test_table(self):
        self.rec.statuses = {'S-2': SeriesStatus(0, 7, None),
                             'S-1': SeriesStatus(3, 12, None)}
        self.box.refresh()
        t = self.box.table
        self.assertEqual(t.rowCount(), 2)
        self.assertEqual([t.item(0, c).text() for c in range(4)],
                         ['S-1', '3', '12', 'never'])
        self.assertEqual(t.item(1, 0).text(), 'S-2')


class TestMainWindowRecording(unittest.TestCase):
    def setUp(self):
        get_app()

    def make_window(self, **kwargs):
        w = MainWindow(scan_usb=False, **kwargs)
        self.addCleanup(self.destroy, w)
        return w

    @staticmethod
    def destroy(w):
        w.shutdown()
        for rec in w.recorders.values():
            rec.close()
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def test_off_without_settings(self):
        w = self.make_window()
        self.assertFalse(any(r.enabled for r in w.recorders.values()))
        self.assertEqual(w.recording_status(), ('Not recording', False))
        self.assertFalse(w.monitor.record_fakes)
        self.assertEqual(set(w.monitor.recorders),
                         set(w.recorders.values()))

    def test_fakes_recorded_with_fake_support(self):
        w = self.make_window(fake_support=True)
        self.assertTrue(w.monitor.record_fakes)

    def test_restores_and_saves_settings(self):
        qs = temp_settings(self)
        settings.save_enabled(qs, REFLECTOR, True)
        w = self.make_window(qsettings=qs)
        rec = w.recorders['reflector']
        self.assertTrue(rec.enabled)
        self.assertEqual((rec.host, rec.port), (HOST, REFLECTOR_PORT))
        self.assertFalse(w.recorders['local'].enabled)
        self.assertEqual(w.recording_status(), ('Recording: off-site', False))

        w._recording_changed(LOCAL, True)
        self.assertTrue(settings.load_enabled(qs, LOCAL))
        self.assertEqual(w.recording_status(),
                         ('Recording: local, off-site', False))

    @unittest.skipUnless(sys.platform == 'darwin',
                         'Activity only holds on macOS.')
    def test_activity_while_recording(self):
        w = self.make_window()
        self.assertFalse(w.activity.held)
        w._recording_changed(REFLECTOR, True)
        self.assertTrue(w.activity.held)
        w._recording_changed(REFLECTOR, False)
        self.assertFalse(w.activity.held)
        w._recording_changed(LOCAL, True)
        w.shutdown()
        self.assertFalse(w.activity.held)

    def test_stuck_status(self):
        w = self.make_window()
        w._recording_changed(LOCAL, True)
        stuck = {'S-1': SeriesStatus(5, 1, -1e9)}
        with mock.patch.object(Recorder, 'status', return_value=stuck):
            self.assertEqual(w.recording_status(),
                             ('Recording: local (not writing!)', True))

    def test_settings_dialog(self):
        w = self.make_window()
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        box = dialog.boxes[0]
        self.assertIs(box.dest, LOCAL)
        box.button.click()
        self.assertTrue(w.recorders['local'].enabled)
        self.assertEqual(w.recording_status(), ('Recording: local', False))
        w._show_settings()
        self.assertIs(w.settings_dialog, dialog)

    def test_layout(self):
        # Each table shows TABLE_ROWS sensors, the boxes side by side line
        # up, and the dialog fits a MacBook's 753-point-high screen, less
        # the menu bar, Dock and title bar.
        w = self.make_window()
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        QApplication.processEvents()
        self.assertLessEqual(dialog.height(), 650)
        for box in dialog.boxes:
            self.assertGreaterEqual(box.table.height(),
                                    rows_height(box.table, TABLE_ROWS))
        tops = {box.table.mapTo(dialog, QPoint(0, 0)).y()
                for box in dialog.boxes}
        self.assertEqual(len(tops), 1)

    def test_narrow_window_keeps_tables(self):
        # Narrower, the descriptions wrap onto more lines, and the dialog
        # may get no shorter than the bottoms of its tables; wider again,
        # it may.
        w = self.make_window()
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        # The Filtering section's check box can't wrap its text, which would
        # keep the dialog too wide for the descriptions to wrap any more.
        dialog.filtering.osc.setText('')
        QApplication.processEvents()
        wide = dialog.minimumHeight()
        for width in (700, 300, 960):
            dialog.resize(width, 100)
            for _ in range(3):
                QApplication.processEvents()
            with self.subTest(width=width):
                for box in dialog.boxes:
                    bottom = box.table.mapTo(
                        dialog, QPoint(0, box.table.height())).y()
                    self.assertLessEqual(bottom, dialog.height())
                if width < 960:
                    self.assertGreater(dialog.minimumHeight(), wide)
        self.assertEqual(dialog.minimumHeight(), wide)

    def test_reachable_recorders(self):
        w = self.make_window()
        client = mock.Mock()

        def refuse(_host, _port):
            raise ConnectionRefusedError(61, 'Connection refused')

        w.checkers['local'].connect     = lambda _host, _port: client
        w.checkers['reflector'].connect = refuse
        with mock.patch.object(Recorder, 'closing', return_value=1):
            self.assertEqual(w.reachable_recorders(), [w.recorders['local']])
        # The connections the checks made are closed.
        client.close.assert_called_once_with()
        self.assertIsNone(w.checkers['local'].client)
        with mock.patch.object(Recorder, 'closing', return_value=0):
            self.assertEqual(w.reachable_recorders(), [])

    def close_action(self, w):
        acts = [a for a in w.findChildren(QAction)
                if a.text() == 'Close Window']
        self.assertEqual(len(acts), 1)
        return acts[0]

    def test_close_window_action(self):
        w   = self.make_window()
        act = self.close_action(w)
        self.assertEqual(act.shortcut(),
                         QKeySequence(QKeySequence.StandardKey.Close))
        self.assertEqual(act.shortcutContext(),
                         Qt.ShortcutContext.ApplicationShortcut)

    def test_menus(self):
        # No Edit menu: on macOS, AppKit would fill it with items of its
        # own and Qt would show it.
        w = self.make_window()
        menus = {a.text(): a.menu() for a in w.menuBar().actions()}
        self.assertEqual(list(menus), ['&File', '&Help'])
        self.assertEqual([a.text() for a in menus['&File'].actions()],
                         ['Settings...', 'Close Window'])

    def test_close_closes_front_window(self):
        w = self.make_window()
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        act = self.close_action(w)
        with mock.patch.object(QApplication, 'activeWindow',
                               return_value=dialog):
            act.trigger()
        self.assertFalse(dialog.isVisible())
        self.assertTrue(w.timer.isActive())

        # The main window: closing it shuts the monitor down.
        with mock.patch.object(QApplication, 'activeWindow', return_value=w):
            act.trigger()
        self.assertFalse(w.timer.isActive())

    def test_close_with_no_window(self):
        w = self.make_window()
        with mock.patch.object(QApplication, 'activeWindow',
                               return_value=None):
            self.close_action(w).trigger()
        self.assertTrue(w.timer.isActive())

    def test_no_default_or_close_button(self):
        w = self.make_window()
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        buttons = dialog.findChildren(QPushButton)
        self.assertEqual(sorted(b.text() for b in buttons),
                         ['Start recording', 'Start recording'])
        for b in buttons:
            self.assertFalse(b.isCheckable())
            self.assertFalse(b.autoDefault())
            self.assertFalse(b.isDefault())
