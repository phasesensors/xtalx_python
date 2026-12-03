# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import os
import shutil
import tempfile
import unittest
from unittest import mock

from PySide6.QtCore import QEvent, QSettings
from PySide6.QtWidgets import QApplication, QPushButton

from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import MainWindow
from xtalx.tools.p_sensor.xtalx_monitor_app.recorder import (
    LOCAL_PORT, REFLECTOR_PORT, Recorder, SeriesStatus)
from xtalx.tools.p_sensor.xtalx_monitor_app.settings import (
    LOCAL, REFLECTOR, DestinationSettings)
from xtalx.tools.p_sensor.xtalx_monitor_app.settings_dialog import (
    STALL_SECS, DestinationBox, summary)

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
        self.assertEqual(settings.load(qs, LOCAL),
                         DestinationSettings(False, '127.0.0.1', LOCAL_PORT))
        self.assertEqual(settings.load(qs, REFLECTOR),
                         DestinationSettings(False, '127.0.0.1',
                                             REFLECTOR_PORT))

    def test_round_trip(self):
        qs = temp_settings(self)
        settings.save(qs, REFLECTOR, DestinationSettings(True, 'logger', 4100))
        again = QSettings(qs.fileName(), QSettings.Format.IniFormat)
        self.assertEqual(settings.load(again, REFLECTOR),
                         DestinationSettings(True, 'logger', 4100))
        self.assertEqual(settings.load(again, LOCAL),
                         DestinationSettings(False, '127.0.0.1', LOCAL_PORT))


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
        self.host, self.port = '127.0.0.1', LOCAL_PORT
        self.enabled  = False
        self.statuses = {}

    def set_enabled(self, enabled):
        self.enabled = enabled

    def set_address(self, host, port):
        self.host, self.port = host, port

    def status(self):
        return self.statuses


class TestDestinationBox(unittest.TestCase):
    def setUp(self):
        get_app()
        self.rec = StubRecorder()
        self.box = DestinationBox(LOCAL, DestinationSettings(), self.rec)
        self.addCleanup(self.box.deleteLater)
        self.changes = []
        self.box.changed.connect(self.changes.append)

    def test_toggle(self):
        self.assertEqual(self.box.button.text(), 'Start recording')
        self.box.button.click()
        self.assertTrue(self.rec.enabled)
        self.assertEqual(self.box.button.text(), 'Stop recording')
        self.assertEqual(self.changes, [DestinationSettings(True)])
        self.box.button.click()
        self.assertFalse(self.rec.enabled)
        self.assertEqual(self.box.status.text(), 'Off.')

    def test_address(self):
        self.box.host.setText('logger')
        self.box.port.setValue(4100)
        self.box._address_changed()
        self.assertEqual((self.rec.host, self.rec.port), ('logger', 4100))
        self.assertEqual(self.changes,
                         [DestinationSettings(False, 'logger', 4100)])
        # Unchanged: nothing to do.
        self.box._address_changed()
        self.assertEqual(len(self.changes), 1)

    def test_empty_host_restored(self):
        self.box.host.setText('  ')
        self.box._address_changed()
        self.assertEqual(self.box.host.text(), '127.0.0.1')
        self.assertEqual(self.changes, [])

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
        settings.save(qs, REFLECTOR, DestinationSettings(True, 'logger', 4100))
        w = self.make_window(qsettings=qs)
        rec = w.recorders['reflector']
        self.assertTrue(rec.enabled)
        self.assertEqual((rec.host, rec.port), ('logger', 4100))
        self.assertFalse(w.recorders['local'].enabled)
        self.assertEqual(w.recording_status(), ('Recording: off-site', False))

        w._recording_changed(LOCAL, DestinationSettings(True))
        self.assertEqual(settings.load(qs, LOCAL), DestinationSettings(True))
        self.assertEqual(w.recording_status(),
                         ('Recording: local, off-site', False))

    def test_stuck_status(self):
        w = self.make_window()
        w._recording_changed(LOCAL, DestinationSettings(True))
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
