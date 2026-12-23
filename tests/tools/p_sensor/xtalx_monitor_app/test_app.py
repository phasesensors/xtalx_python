# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import contextlib
import io
import math
import os
import sys
import types
import unittest
from unittest import mock

from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtWidgets import QApplication, QComboBox, QSplitter

from xtalx.tools.p_sensor.xtalx_monitor_app import app as app_module
from xtalx.tools.p_sensor.xtalx_monitor_app import make_app
from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import (
    APP_NAME, BUNDLE_ID, COMBO_MIN_CHARS, GB, SELECT_HOLD_SECS,
    MainWindow, default_memory_limit, default_memory_text, memory_limit_bytes,
    open_settings, parse_args, wait_for_recorders)
from xtalx.tools.p_sensor.xtalx_monitor_app.extension import Extension
from xtalx.tools.p_sensor.xtalx_monitor_app.history import Sample
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (HISTORY_RATE_HZ,
                                                          KIND_XTI)
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_extensions import \
    default_extensions
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_info import NO_SENSOR
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_list import (
    PRESSURE_ROLE, WIDEST_NAME)
from xtalx.tools.p_sensor.xtalx_monitor_app.plots import (MODE_FREQS,
                                                          MODE_VALUES, MSAA)

from .qt_app import get_app
from .test_settings import temp_settings


class TestOpenSettings(unittest.TestCase):
    def test_launcher_bundle_id(self):
        self.assertEqual(BUNDLE_ID, 'com.phasesensors.xtalx-monitor')
        self.assertEqual(make_app.APP.bundle_id, BUNDLE_ID)

    @unittest.skipUnless(sys.platform == 'darwin', 'macOS only')
    def test_named_after_bundle_id(self):
        # Not after the application name, which has a space.
        self.assertEqual(os.path.basename(open_settings().fileName()),
                         BUNDLE_ID + '.plist')


class TestParseArgs(unittest.TestCase):
    def test_defaults(self):
        args, qt_args = parse_args([])
        self.assertFalse(args.enable_fake_support)
        self.assertEqual(args.sensors, 1)
        self.assertIsNone(args.seed)
        self.assertEqual(args.history, 0)
        self.assertEqual(args.msaa, MSAA)
        self.assertIsNone(args.history_limit)
        self.assertIsNone(args.memory_limit)
        self.assertEqual(qt_args, [])

    def test_memory_limit(self):
        args, _ = parse_args(['--memory-limit', '1.5'])
        self.assertEqual(memory_limit_bytes(args.memory_limit), 1.5 * GB)
        self.assertEqual(memory_limit_bytes(None), default_memory_limit())
        for gb in ('0', '-1'):
            stderr = io.StringIO()
            with (contextlib.redirect_stderr(stderr),
                  self.assertRaises(SystemExit)):
                parse_args(['--memory-limit', gb])
            self.assertIn('--memory-limit must be more than 0',
                          stderr.getvalue())

    def test_default_memory_limit(self):
        # A quarter of physical memory, or no limit if that's unknown.
        with mock.patch.object(app_module, 'physical_memory',
                               return_value=8 * GB):
            self.assertEqual(default_memory_limit(), 2 * GB)
            self.assertIn('2.0 GB here', default_memory_text())
        with mock.patch.object(app_module, 'physical_memory',
                               return_value=None):
            self.assertIsNone(default_memory_limit())
            self.assertIsNone(memory_limit_bytes(None))
            self.assertIn('none', default_memory_text())
            # The help text is built without a size too.
            parse_args([])

    def test_history_limit(self):
        args, _ = parse_args(['--history-limit', '512'])
        self.assertEqual(args.history_limit, 512)
        stderr = io.StringIO()
        with (contextlib.redirect_stderr(stderr),
              self.assertRaises(SystemExit)):
            parse_args(['--history-limit', '63'])
        self.assertIn('--history-limit must be at least 64',
                      stderr.getvalue())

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

    def test_sidebar_width(self):
        # Exactly wide enough for the longest name beside the widest
        # pressure.
        w       = self.make_window(nsensors=2, fake_support=True)
        sidebar = w.findChild(QSplitter).widget(0)
        m       = sidebar.layout().contentsMargins()
        self.assertEqual(w.findChild(QSplitter).sizes()[0],
                         w.sensors.list_width(WIDEST_NAME) + m.left() +
                         m.right())

    def test_plots_have_focus_at_first(self):
        # Still, once a sensor has been found and selected.
        w = self.make_window()
        self.assertIs(w.focusWidget(), w.plots.widget)
        self.plug(w, 'XTI-7-1')
        self.assertIs(w.focusWidget(), w.plots.widget)

    def test_sensor_info(self):
        # The selected sensor's details, updated as it changes.
        w = self.make_window(nsensors=2, fake_support=True)
        self.assertEqual(w.info.name.text(), NO_SENSOR)
        e = w.monitor.entries[1]
        w.sensors.list.setCurrentRow(1)
        self.assertEqual(w.info.name.text(), e.name)
        self.assertEqual(w.info.calibration.text(),
                         'Calibration ID: \N{EN DASH}')
        e.sensor.report_id = 1536
        w._sensors_changed()
        self.assertEqual(w.info.calibration.text(), 'Calibration ID: 1536')
        w.sensors.list.clearSelection()
        self.assertEqual(w.info.name.text(), NO_SENSOR)

    def plug(self, w, *names, report_id=1536):
        '''
        Connects real sensors, new ones or ones seen before, all found by
        the same update of the window.  Returns their entries.
        '''
        m     = w.monitor
        found = []
        for name in names:
            sensor = types.SimpleNamespace(serial_num=name,
                                           report_id=report_id)
            entry, is_new = m._entry_for(sensor, KIND_XTI)
            entry.discard_for(0)
            entry.thread = mock.Mock(error=None)
            found.append((entry, is_new))
        with mock.patch.object(m, 'attach_found', return_value=found):
            w._update()
        return [e for e, _ in found]

    @staticmethod
    def unplug(w, entry):
        entry.thread.is_alive.return_value = False
        w._update()

    def test_connecting_selects(self):
        w = self.make_window()

        # The first one found stays selected as the others appear.
        a, _ = self.plug(w, 'XTI-7-1', 'XTI-7-2')
        self.plug(w, 'XTI-7-3')
        self.assertIs(w.sensors.selected_entry(), a)
        self.assertEqual(w.info.name.text(), 'XTI-7-1')

        # Later on, one that connects is selected, whether new or not.
        w.selected_at -= SELECT_HOLD_SECS
        d, = self.plug(w, 'XTI-7-4')
        self.assertIs(w.sensors.selected_entry(), d)
        self.assertEqual(w.info.name.text(), 'XTI-7-4')
        self.unplug(w, a)
        self.assertIs(w.sensors.selected_entry(), d)
        w.selected_at -= SELECT_HOLD_SECS
        self.plug(w, 'XTI-7-1')
        self.assertIs(w.sensors.selected_entry(), a)

        # One that connects while selected holds the selection too.
        w.selected_at -= SELECT_HOLD_SECS
        self.unplug(w, a)
        self.plug(w, 'XTI-7-1', 'XTI-7-5')
        self.assertIs(w.sensors.selected_entry(), a)

    def test_connecting_leaves_users_selection(self):
        w = self.make_window()
        _, b = self.plug(w, 'XTI-7-1', 'XTI-7-2')
        w.selected_at -= SELECT_HOLD_SECS
        w.sensors.list.setCurrentItem(w.sensors.items[b])
        self.plug(w, 'XTI-7-3')
        self.assertIs(w.sensors.selected_entry(), b)

        # Nor while the mouse is over its details, however long.
        w.selected_at -= SELECT_HOLD_SECS
        with mock.patch.object(w.info, 'underMouse', return_value=True):
            self.plug(w, 'XTI-7-4')
        self.assertIs(w.sensors.selected_entry(), b)

    def test_uncalibrated_shows_frequencies(self):
        w = self.make_window()

        # Not for a calibrated sensor, nor an uncalibrated one beside it.
        a, = self.plug(w, 'XTI-7-1')
        self.assertEqual(w.plots.mode, MODE_VALUES)
        b, = self.plug(w, 'XTI-7-2', report_id=None)
        self.assertEqual(w.plots.mode, MODE_VALUES)

        # A disconnected sensor doesn't count.
        self.unplug(w, a)
        self.unplug(w, b)
        self.assertEqual(w.plots.mode, MODE_VALUES)
        self.plug(w, 'XTI-7-2', report_id=None)
        self.assertEqual(w.plots.mode, MODE_FREQS)
        self.assertEqual(w.mode_combo.currentData(), MODE_FREQS)

        # The user can switch back.
        w.mode_combo.setCurrentIndex(w.mode_combo.findData(MODE_VALUES))
        w._update()
        self.assertEqual(w.plots.mode, MODE_VALUES)

    def test_two_uncalibrated_together(self):
        w = self.make_window()
        self.plug(w, 'XTI-7-1', 'XTI-7-2', report_id=None)
        self.assertEqual(w.plots.mode, MODE_VALUES)

    def test_extension(self):
        ext = mock.create_autospec(Extension, instance=True)
        ext.sensor_class = object
        ext.drivers = {'make_xtihr': 'driver'}
        ext.in_use.return_value = False
        w = self.make_window(extensions=[ext])
        self.assertEqual(w.monitor.make_xtihr, 'driver')
        self.assertIn(ext, w.monitor.extensions)
        ext.add_rows.assert_called_once()

        # Beside the monitor's own, which come first.
        self.assertEqual([type(e) for e in w.monitor.extensions[:-1]],
                         [type(e) for e in default_extensions()])

        # Another sensor isn't selected while one of its controls is in use.
        a, = self.plug(w, 'XTI-7-1')
        w.selected_at -= SELECT_HOLD_SECS
        ext.in_use.return_value = True
        self.plug(w, 'XTI-7-2')
        self.assertIs(w.sensors.selected_entry(), a)

    def test_mode_combo(self):
        w = self.make_window()
        c = w.mode_combo
        self.assertEqual([c.itemText(i) for i in range(c.count())],
                         ['PSI and \N{DEGREE SIGN}C', 'Frequencies'])
        self.assertEqual(c.itemData(0, Qt.ItemDataRole.ToolTipRole),
                         'Pressure and temperature')

    def test_sidebar_minimum_width(self):
        # Never narrower than the sensor list needs, and the combo boxes
        # may narrow to COMBO_MIN_CHARS, whatever their choices.
        w       = self.make_window(nsensors=2, fake_support=True)
        sidebar = w.findChild(QSplitter).widget(0)
        m       = sidebar.layout().contentsMargins()
        self.assertGreaterEqual(sidebar.minimumSizeHint().width(),
                                w.sensors.minimumSizeHint().width() +
                                m.left() + m.right())
        P = QComboBox.SizeAdjustPolicy
        for combo in (w.mode_combo, w.follow_combo):
            self.assertEqual(combo.sizeAdjustPolicy(),
                             P.AdjustToMinimumContentsLengthWithIcon)
            self.assertEqual(combo.minimumContentsLength(), COMBO_MIN_CHARS)

    def test_pressures_reach_sensor_list(self):
        w = self.make_window(nsensors=3, fake_support=True)
        # No more readings but the test's own.
        w.monitor.shutdown()
        w._update()
        entries = w.monitor.entries

        def pressures():
            return [w.sensors.items[e].data(PRESSURE_ROLE) for e in entries]

        for e in entries:
            e.pending.clear()
        w._update()
        before = pressures()
        entries[1].pending += [Sample(1, 100.0, 20.0, 5e4, 2.6e5),
                               Sample(2, 101.0, 20.0, 5e4, 2.6e5)]
        w._update()
        self.assertEqual(pressures(),
                         [before[0], '101.0000', before[2]])

        # A gap leaves the last pressure; an out-of-range one is a dash.
        entries[1].pending.append(Sample.gap(3))
        entries[2].pending.append(Sample(3, math.nan, 20.0, 5e4, 2.6e5))
        w._update()
        self.assertEqual(pressures(),
                         [before[0], '101.0000', '\N{EN DASH}'])

    def test_pressures_repainted_before_plots(self):
        # The sensor list's pressures are repainted before the plots ask
        # for a paint, so the two aren't repainted together.
        w     = self.make_window(nsensors=2, fake_support=True)
        calls = mock.Mock()
        with mock.patch.object(w.plots, 'append', calls.append), \
                mock.patch.object(w.plots, 'update_readout',
                                  calls.update_readout), \
                mock.patch.object(w.plots, 'tick', calls.tick), \
                mock.patch.object(w.sensors, 'repaint_pressures',
                                  calls.repaint_pressures):
            w._update()
        self.assertEqual([c[0] for c in calls.mock_calls],
                         ['append', 'append', 'repaint_pressures',
                          'update_readout', 'tick'])

    def test_diagnostics_summary(self):
        w = self.make_window(nsensors=2, fake_support=True, history_secs=10,
                             memory_limit=GB)
        lines = w.diagnostics_summary()
        self.assertEqual(lines[0], 'memory limit: 1.00 GB')
        self.assertTrue(lines[2].startswith(
            'sensor FAKE-1 (fake, connected): %d points of '
            % (10 * HISTORY_RATE_HZ)))
        self.assertIn(' generation 0', lines[2])
        self.assertIn(' plots reserved None,', lines[2])
        self.assertTrue(lines[3].startswith('sensor FAKE-2 '))

        # Once a sensor's series are reserved, the size.
        w.plots.reserved[w.monitor.entries[1]] = 3024
        self.assertIn(' plots reserved 3024,', w.diagnostics_summary()[3])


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

    def run_main(self, argv, **kwargs):
        '''
        Runs main() with nothing created, and returns the mocks it used.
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
            self.assertEqual(app_module.main(argv, **kwargs), 0)
        return calls

    def test_msaa(self):
        calls = self.run_main([])
        calls.init_backend.assert_called_once_with(msaa=MSAA)
        self.assertEqual(calls.MainWindow.call_args.kwargs['msaa'], MSAA)

    def test_extension(self):
        exts  = [Extension()]
        calls = self.run_main([], extensions=exts)
        self.assertIs(calls.MainWindow.call_args.kwargs['extensions'], exts)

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
        w._recording_changed(settings.LOCAL, True)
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
        # The defaults: what the monitor did before there was a choice.
        self.assertEqual(w.follow_combo.currentText(), 'Last 5 minutes')
        self.assertEqual(w.plots.follow_secs, 300)

    def test_changes_apply_and_are_saved(self):
        qs = temp_settings(self)
        w  = self.make_window(qs)
        w.plots.following = False
        w.follow_combo.setCurrentText('Last hour')
        self.assertEqual(w.plots.follow_secs, 3600)
        self.assertTrue(w.plots.following)
        self.assertEqual(qs.value('plots/follow_secs', type=int), 3600)

        # A new window starts with them.
        w2 = self.make_window(qs)
        self.assertEqual(w2.follow_combo.currentText(), 'Last hour')

    def test_unknown_saved_spans(self):
        qs = temp_settings(self)
        qs.setValue('plots/follow_secs', 123)
        w = self.make_window(qs)
        self.assertEqual(w.follow_combo.currentText(), 'Last 5 minutes')
