# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Monitors several XtalX pressure sensors at once: every XTI on the USB bus
(XTIHRs too), every XHTISS on a SPIA (USB-to-SPI adapter) and every XHTIS-2
on an MBA (USB-to-Modbus adapter), claimed as they appear.

For testing, --enable-fake-support adds any number of simulated sensors
measuring one simulated vessel whose pressure is set by a simulated
pressure controller, with a '+' button to add sensors and a panel to
control the pressure.
'''
import argparse
import importlib.metadata
import sys
import time

from PySide6.QtCore import QEvent, QSettings, Qt, QTimer
from PySide6.QtGui import QAction, QIcon, QKeySequence
from PySide6.QtWidgets import (QApplication, QComboBox, QFormLayout,
                               QLabel, QMainWindow, QMessageBox,
                               QProgressDialog, QSplitter, QVBoxLayout,
                               QWidget)

import glotlib2.pyside6

from xtalx.macos import activity, bundle
from xtalx.tools.memory import physical_memory

from . import diagnostics, model, settings, tiers
from .extension import merge_drivers
from .controller_panel import ControllerPanel
from .history import latest_reading
from .make_icon import ICON_PNG
from .plots import MODE_FREQS, MODE_VALUES, MSAA, PlotPanel
from .recorder import ConnectionChecker, Recorder
from .sensor_extensions import default_extensions
from .sensor_info import SensorInfoPanel
from .sensor_list import SensorListPanel
from .status_bar import MouseStatus
from .settings import GB
from .settings_dialog import SettingsDialog, slider_max, stalled


APP_NAME          = 'XtalX Monitor'
ORG_NAME          = 'Phase Sensors'
ORG_DOMAIN        = 'phasesensors.com'
# The launcher's bundle identifier (see make_app), which also names the
# settings: on macOS, ~/Library/Preferences/<BUNDLE_ID>.plist, as is the
# convention.  QSettings() would name them after APP_NAME, space and all.
SETTINGS_NAME     = 'xtalx-monitor'
BUNDLE_ID         = 'com.phasesensors.' + SETTINGS_NAME
UPDATE_PERIOD_MS  = 50
STATUS_PERIOD_MS  = 1000
SAVE_POLL_MS      = 200
ABOUT_ICON_SIZE   = 64
# The fewest characters the sidebar's combo boxes show.
COMBO_MIN_CHARS   = 8
# A sensor that connects is selected by itself only if the selection hasn't
# changed for this long, so that at startup the first sensor found stays
# selected while the rest appear.
SELECT_HOLD_SECS  = 10

MINUTE = 60
HOUR   = 60 * MINUTE
DAY    = 24 * HOUR

# How much the plots show while following.
FOLLOW_SPANS = (
    ('Last 10 seconds', 10), ('Last 30 seconds', 30),
    ('Last minute', MINUTE), ('Last 2 minutes', 2 * MINUTE),
    ('Last 5 minutes', 5 * MINUTE), ('Last 10 minutes', 10 * MINUTE),
    ('Last 15 minutes', 15 * MINUTE), ('Last 30 minutes', 30 * MINUTE),
    ('Last hour', HOUR), ('Last 2 hours', 2 * HOUR),
    ('Last 3 hours', 3 * HOUR), ('Last 6 hours', 6 * HOUR),
    ('Last 12 hours', 12 * HOUR), ('Last 24 hours', DAY),
)
DEFAULT_FOLLOW_SECS = 5 * MINUTE


def version():
    '''
    Returns the installed xtalx package's version, which is the monitor's.
    '''
    try:
        return importlib.metadata.version('xtalx')
    except importlib.metadata.PackageNotFoundError:
        return 'unknown'


class MainWindow(QMainWindow):
    '''
    The monitor's window.  With fake_support, it starts with nsensors fake
    sensors (at least one, for the controller), seeded with seed, and shows
    the '+' button and the controller's panel; without it, the fake
    sensors, vessel and controller don't appear at all, and ctl is None.
    extensions, besides the monitor's own, are as for main().
    '''
    def __init__(self, nsensors=1, seed=None, scan_usb=True,
                 fake_support=False, history_secs=0, msaa=MSAA,
                 qsettings=None, history_limit=None, memory_limit=None,
                 extensions=()):
        super().__init__()
        extensions = default_extensions() + list(extensions)
        self.setWindowTitle(APP_NAME)
        self.resize(1300, 850)

        # On macOS, Qt moves actions with the About and Preferences roles
        # into the application menu, as "About XtalX Monitor" and
        # "Settings...", and hides the menus they leave empty.
        about = QAction('About %s' % APP_NAME, self)
        about.setMenuRole(QAction.MenuRole.AboutRole)
        about.triggered.connect(self._about)
        prefs = QAction('Settings...', self)
        prefs.setMenuRole(QAction.MenuRole.PreferencesRole)
        prefs.setShortcut(QKeySequence.StandardKey.Preferences)
        prefs.triggered.connect(self._show_settings)
        # The platform's Close key (Command-W on macOS, Ctrl+W elsewhere)
        # closes whichever window is in front, the Settings dialog or this
        # one; closing this one quits, as for any single-window app.  One
        # application-wide action does both: on macOS the menu bar is
        # shared by every window, so a shortcut of the dialog's own would
        # clash with it.
        close = QAction('Close Window', self)
        close.setShortcut(QKeySequence.StandardKey.Close)
        close.setShortcutContext(Qt.ShortcutContext.ApplicationShortcut)
        close.triggered.connect(self._close_window)
        # Settings... goes in the File menu, not an Edit menu of its own:
        # once Qt has moved it out on macOS, AppKit fills any menu titled
        # Edit with its own items (Emoji & Symbols, AutoFill, Dictation),
        # and Qt shows the menu again the next time it rebuilds the menu
        # bar, e.g. when the Settings dialog closes.
        file_menu = self.menuBar().addMenu('&File')
        file_menu.addAction(prefs)
        file_menu.addAction(close)
        self.menuBar().addMenu('&Help').addAction(about)

        # Recording, as last saved in qsettings (if None, nothing is saved
        # and recording starts off).
        self.qsettings    = qsettings
        self.recorders    = {}
        self.checkers     = {}
        self.rec_enabled  = {}
        for dest in settings.DESTINATIONS:
            enabled = (qsettings is not None and
                       settings.load_enabled(qsettings, dest))
            rec = Recorder(port=dest.port)
            rec.set_enabled(enabled)
            self.recorders[dest.key]    = rec
            self.checkers[dest.key]     = ConnectionChecker(rec,
                                                            dest.reflector)
            self.rec_enabled[dest.key]  = enabled
        self.rec_since = {k: time.monotonic() for k, enabled in
                          self.rec_enabled.items() if enabled}
        self.settings_dialog = None
        # While recording, macOS mustn't sleep or nap the monitor.
        self.activity = activity.Activity('Recording sensor readings')

        discard_secs = (settings.DEFAULT_DISCARD_SECS if qsettings is None
                        else settings.load_discard_secs(qsettings))
        discard_osc  = (settings.DEFAULT_DISCARD_OSC if qsettings is None
                        else settings.load_discard_osc(qsettings))
        self.monitor = model.Monitor(seed=seed, history_secs=history_secs,
                                     recorders=self.recorders.values(),
                                     record_fakes=fake_support,
                                     history_limit=history_limit,
                                     memory_limit=memory_limit,
                                     discard_secs=discard_secs,
                                     discard_osc=discard_osc,
                                     extensions=extensions,
                                     **merge_drivers(extensions))
        follow_secs  = self._load_follow_secs()
        self.plots   = PlotPanel(msaa=msaa, t0_ns=self.monitor.t0_ns,
                                 follow_secs=follow_secs)
        self.sensors = SensorListPanel(can_add=fake_support)
        self.info    = SensorInfoPanel(extensions=extensions)
        # When the sensor list's selection last changed.
        self.selected_at = time.monotonic()
        self.ctl     = ControllerPanel() if fake_support else None

        # Sidebar: the view selector above the sensor list, and the selected
        # sensor's details below it.
        sidebar = QWidget()
        sl      = QVBoxLayout(sidebar)
        sl.setContentsMargins(6, 6, 0, 6)
        self.mode_combo = QComboBox()
        self.mode_combo.addItem('PSI and °C', MODE_VALUES)
        self.mode_combo.addItem('Frequencies', MODE_FREQS)
        self.mode_combo.setItemData(0, 'Pressure and temperature',
                                    Qt.ItemDataRole.ToolTipRole)
        self.mode_combo.setItemData(1, 'Pressure and temperature '
                                    'frequencies', Qt.ItemDataRole.ToolTipRole)
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        self.follow_combo = self._span_combo(FOLLOW_SPANS, follow_secs)
        self.follow_combo.setToolTip('How much the plots show while they '
                                     'follow the newest data')
        self.follow_combo.currentIndexChanged.connect(self._follow_changed)
        rows = QFormLayout()
        rows.setContentsMargins(0, 0, 0, 0)
        # macOS keeps form fields at their natural width otherwise.
        rows.setFieldGrowthPolicy(
            QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        # The combo boxes may narrow, eliding their text, so that the sensor
        # list sets how narrow the sidebar can be.
        P = QComboBox.SizeAdjustPolicy
        for combo in (self.mode_combo, self.follow_combo):
            combo.setSizeAdjustPolicy(P.AdjustToMinimumContentsLengthWithIcon)
            combo.setMinimumContentsLength(COMBO_MIN_CHARS)
        rows.addRow('Show:', self.mode_combo)
        rows.addRow('Follow:', self.follow_combo)
        sl.addLayout(rows)
        sl.addSpacing(6)
        sl.addWidget(self.sensors, 1)
        sl.addSpacing(6)
        sl.addWidget(self.info)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.addWidget(sidebar)
        splitter.addWidget(self.plots.widget)
        splitter.setStretchFactor(1, 1)
        # Wide enough for the sensor list's names and pressures.
        sidebar_width = sidebar.sizeHint().width()
        splitter.setSizes([sidebar_width, self.width() - sidebar_width])

        central = QWidget()
        cl      = QVBoxLayout(central)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.addWidget(splitter, 1)
        if self.ctl is not None:
            cl.addWidget(self.ctl)
        self.setCentralWidget(central)
        # The plots' keys work as soon as the window opens; by default the
        # sensor list would get the keyboard focus.
        self.plots.widget.setFocus()

        # What's under the mouse, in fixed fields; sensors connecting and
        # leaving are shown as temporary messages, which cover it until
        # the mouse moves over a plot.
        self.mouse_status = MouseStatus(self.plots.y_labels())
        self.statusBar().addWidget(self.mouse_status)
        self.plots.mouse_data.connect(self._mouse_moved)
        self.sensors.visibility_changed.connect(self._visibility_changed)
        self.sensors.selection_changed.connect(self._update_buttons)
        self.sensors.selection_changed.connect(self._update_info)
        self.sensors.selection_changed.connect(self._selection_changed)
        self.sensors.plus_clicked.connect(self._plus)
        self.sensors.minus_clicked.connect(self._minus)
        if self.ctl is not None:
            self.ctl.sensor_chosen.connect(self._controller_sensor_chosen)
            self.ctl.setpoint_changed.connect(self._setpoint_changed)
            for _ in range(max(nsensors, 1)):
                self._add_sensor()
        if scan_usb:
            self.monitor.start_scanning()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update)
        self.timer.start(UPDATE_PERIOD_MS)

        self.rec_label = QLabel()
        self.statusBar().addPermanentWidget(self.rec_label)
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self._update_recording_status)
        self.status_timer.start(STATUS_PERIOD_MS)
        self._update_recording_status()
        self._update_activity()

    def _mouse_moved(self, readout):
        '''
        Shows what's under the mouse.  Over a plot, that's what the user
        wants to see, so any message (a sensor connecting or leaving, which
        the sensor list shows too) gives way to it.
        '''
        if readout is not None and self.statusBar().currentMessage():
            self.statusBar().clearMessage()
        self.mouse_status.set_readout(readout)

    def _close_window(self):
        w = QApplication.activeWindow()
        if w is not None:
            w.close()

    # Recording.
    def _show_settings(self):
        if self.settings_dialog is None:
            self.settings_dialog = SettingsDialog(
                [(dest, self.rec_enabled[dest.key], self.recorders[dest.key],
                  self.checkers[dest.key])
                 for dest in settings.DESTINATIONS],
                (self.monitor, slider_max(physical_memory())), self.monitor,
                self)
            self.settings_dialog.changed.connect(self._recording_changed)
            self.settings_dialog.memory_changed.connect(
                self._memory_changed)
            self.settings_dialog.discard_changed.connect(
                self._discard_changed)
            self.settings_dialog.discard_osc_changed.connect(
                self._discard_osc_changed)
        self.settings_dialog.show()
        self.settings_dialog.raise_()
        self.settings_dialog.activateWindow()

    def _memory_changed(self, limit):
        if self.qsettings is not None:
            settings.save_memory_limit(self.qsettings, limit)

    def _discard_changed(self, secs):
        if self.qsettings is not None:
            settings.save_discard_secs(self.qsettings, secs)

    def _discard_osc_changed(self, discard_osc):
        if self.qsettings is not None:
            settings.save_discard_osc(self.qsettings, discard_osc)

    def _recording_changed(self, dest, enabled):
        if enabled and not self.rec_enabled[dest.key]:
            self.rec_since[dest.key] = time.monotonic()
        elif not enabled:
            self.rec_since.pop(dest.key, None)
        self.rec_enabled[dest.key] = enabled
        if self.qsettings is not None:
            settings.save_enabled(self.qsettings, dest, enabled)
        self._update_recording_status()
        self._update_activity()

    def _update_activity(self):
        if any(self.rec_enabled.values()):
            self.activity.begin()
        else:
            self.activity.end()

    def recording_status(self):
        '''
        Returns the status bar's recording text, and whether any destination
        is stuck, for the destinations that are on.
        '''
        now   = time.monotonic()
        names = []
        stuck = False
        for dest in settings.DESTINATIONS:
            if not self.rec_enabled[dest.key]:
                continue
            since = self.rec_since.get(dest.key)
            if any(stalled(st, now, since) for st in
                   self.recorders[dest.key].status().values()):
                names.append('%s (not writing!)' % dest.short_name)
                stuck = True
            else:
                names.append(dest.short_name)
        if not names:
            return 'Not recording', False
        return 'Recording: %s' % ', '.join(names), stuck

    def _update_recording_status(self):
        text, stuck = self.recording_status()
        self.rec_label.setText(text)
        self.rec_label.setStyleSheet('color: red;' if stuck else '')

    # Sensors.
    def _add_sensor(self):
        entry = self.monitor.add_sensor()
        self.plots.add_entry(entry)
        self.sensors.add_entry(entry)
        self._sensors_changed()

    def _sensors_changed(self):
        m = self.monitor
        if self.ctl is not None:
            self.ctl.set_entries(
                [e for e in m.entries if e.connected and not e.is_real],
                m.controller_entry)
        self._update_buttons()
        self._update_info()
        self._update_readout()

    def _update_buttons(self):
        m     = self.monitor
        entry = self.sensors.selected_entry()
        if m.plus_action(entry) == 'reconnect':
            plus_tip = 'Reconnect %s' % entry.name
        else:
            plus_tip = 'Add a fake sensor'
        action = m.minus_action(entry)
        if action == 'disconnect':
            minus_tip = 'Disconnect %s' % entry.name
        elif action == 'remove':
            minus_tip = 'Remove %s and its data' % entry.name
        else:
            minus_tip = None
        self.sensors.set_button_tips(plus_tip, minus_tip)

    def _selection_changed(self):
        self.selected_at = time.monotonic()

    def _select_connected(self, entry):
        '''
        Selects a real sensor that has just connected, to show its details.
        Leaves another one selected if it was selected in the last
        SELECT_HOLD_SECS, by the user or by connecting, or if its details
        are in use: the user may be about to click there.
        '''
        now = time.monotonic()
        if self.sensors.selected_entry() not in (None, entry):
            if (now - self.selected_at < SELECT_HOLD_SECS or
                    self.info.in_use()):
                return
        self.sensors.select_entry(entry)
        self.selected_at = now

    def _update_info(self):
        '''
        Shows the selected sensor's details, which change when it
        reconnects (on another adapter, or with new firmware).
        '''
        self.info.set_entry(self.sensors.selected_entry())

    def _plus(self):
        entry = self.sensors.selected_entry()
        if self.monitor.plus_action(entry) == 'reconnect':
            self.monitor.connect(entry)
            self.sensors.set_connected(entry, True)
            self._sensors_changed()
        else:
            self._add_sensor()

    def _minus(self):
        entry  = self.sensors.selected_entry()
        action = self.monitor.minus_action(entry)
        if action == 'disconnect':
            self.monitor.disconnect(entry)
            self._drain(entry)
            self.sensors.set_connected(entry, False)
        elif action == 'remove':
            self.monitor.remove(entry)
            self.sensors.remove_entry(entry)
            self.plots.remove_entry(entry)
        else:
            return
        self._sensors_changed()

    def _visibility_changed(self, entry, visible):
        entry.visible = visible
        self.plots.set_visible(entry, visible)
        self._update_readout()

    def _update_readout(self):
        '''
        Shows the large readout if exactly one sensor is visible.
        '''
        visible = [e for e in self.monitor.entries if e.visible]
        self.plots.update_readout(visible[0] if len(visible) == 1 else None)

    def _about(self):
        # The macOS style shows a message box's text in bold, so the name
        # goes there and the rest in the informative text.
        box = QMessageBox(self)
        box.setWindowTitle('About %s' % APP_NAME)
        box.setIconPixmap(
            QApplication.windowIcon().pixmap(ABOUT_ICON_SIZE))
        box.setText(APP_NAME)
        box.setInformativeText(
            '<p>Version %s</p>'
            '<p>Monitors XtalX pressure sensors: XTIs and XTIHRs on USB, '
            'XHTISSs on SPI adapters, and XHTIS-2s on Modbus adapters.</p>'
            '<p>Copyright © 2026 Phase Advanced Sensor Systems, Inc.</p>'
            % version())
        box.exec()

    # Controller.
    def _controller_sensor_chosen(self, entry):
        self.monitor.set_controller_entry(entry)
        self._update_buttons()

    def _setpoint_changed(self, psi):
        self.monitor.controller.set_setpoint(psi)

    # View.
    def _mode_changed(self, _index):
        self.plots.set_mode(self.mode_combo.currentData())

    # The follow span, saved in qsettings as seconds.
    def _load_follow_secs(self):
        if self.qsettings is None:
            return DEFAULT_FOLLOW_SECS
        follow = self.qsettings.value('plots/follow_secs',
                                      DEFAULT_FOLLOW_SECS, type=int)
        if follow not in [secs for _, secs in FOLLOW_SPANS]:
            follow = DEFAULT_FOLLOW_SECS
        return follow

    def _save_span(self, key, secs):
        if self.qsettings is not None:
            self.qsettings.setValue(key, secs)
            self.qsettings.sync()

    @staticmethod
    def _span_combo(spans, secs):
        combo = QComboBox()
        for text, value in spans:
            combo.addItem(text, value)
        combo.setCurrentIndex([v for _, v in spans].index(secs))
        return combo

    def _follow_changed(self, _index):
        secs = self.follow_combo.currentData()
        self.plots.set_follow_secs(secs)
        self.plots.tick(self.monitor.now_t())
        self._save_span('plots/follow_secs', secs)

    # Periodic update.
    def _drain(self, entry):
        '''
        Moves the sensor's new readings into its plots, and shows the
        newest one's pressure in the sensor list.  A gap (the sensor
        disconnecting) leaves the last pressure there.
        '''
        new = entry.drain()
        self.plots.append(entry, new)
        s = latest_reading(new)
        if s is not None:
            self.sensors.set_pressure(entry, s.pressure_psi)

    def _update_real_sensors(self):
        '''
        Starts using the XTIs and adapters the scanner has found, shows the
        sensors the adapters have found, and greys out the sensors that have
        been lost or have departed.
        '''
        m       = self.monitor
        changed = False
        found   = m.attach_found()
        lost    = []
        for event in m.poll_adapter_events():
            if event[0] == 'attached':
                found.append(event[1:])
            else:
                lost.append(event[1])
        for entry, is_new in found:
            if is_new:
                self.plots.add_entry(entry)
                self.sensors.add_entry(entry)
            else:
                self.sensors.set_connected(entry, True)
            self._select_connected(entry)
            self.statusBar().showMessage('%s connected.' % entry.name, 5000)
            changed = True
        for entry in lost:
            self.sensors.set_connected(entry, False)
            self.statusBar().showMessage('%s lost: %s'
                                         % (entry.name, entry.error), 10000)
            changed = True
        for entry in m.poll_departures():
            self.sensors.set_connected(entry, False)
            self.statusBar().showMessage('%s departed: %s'
                                         % (entry.name, entry.error), 10000)
            changed = True
        if found:
            self._show_uncalibrated([entry for entry, _ in found])
        if changed:
            self._sensors_changed()

    def _show_uncalibrated(self, found):
        '''
        Shows the frequencies if the only sensor connected is one of found,
        those that have just connected, and has no calibration, as it has
        nothing else to show.
        '''
        connected = [e for e in self.monitor.entries if e.connected]
        if (len(connected) == 1 and connected[0] in found and
                connected[0].uncalibrated):
            self.mode_combo.setCurrentIndex(
                self.mode_combo.findData(MODE_FREQS))

    def _update(self):
        self._update_real_sensors()
        for entry in self.monitor.entries:
            self._drain(entry)
        self.info.refresh()
        # Before the plots' paint, which glotlib2 asks for through the
        # event loop, so the two aren't repainted together (see
        # SensorListPanel.repaint_pressures()).
        self.sensors.repaint_pressures()
        self.plots.update_readout(self.plots.readout)
        self.plots.tick(self.monitor.now_t())

    def diagnostics_summary(self):
        '''
        Returns lines describing the monitor's state, for a diagnostics
        dump: its limits, and each sensor's history, the room reserved in
        its plots' series (see PlotPanel._reserve()), and its recording.
        '''
        m     = self.monitor
        limit = m.memory_limit
        lines = ['memory limit: %s' %
                 ('none' if limit is None else '%.2f GB' % (limit / GB)),
                 'history limit: %s' % m.history_limit]
        for e in m.entries:
            h = e.history
            lines.append('sensor %s (%s, %s): %d points of %d capacity, '
                         'limit %s, plots reserved %s, tiers %s, '
                         'generation %d' %
                         (e.name, e.kind,
                          'connected' if e.connected else 'disconnected',
                          len(h), h.data.shape[1], h.limit,
                          self.plots.reserved.get(e), h.counts,
                          h.generation))
        for key, rec in self.recorders.items():
            for name, st in sorted(rec.status().items()):
                lines.append('recording %s %s: %d waiting, %d sent' %
                             (key, name, st.queued, st.pushed))
        return lines

    # Shutdown.
    def shutdown(self):
        '''
        Stops the updates and the tare animation, then the scanner and every
        sensor thread, and closes the recorders, which go on sending what
        they hold (see wait_for_recorders()).  Safe to call more than once.
        '''
        self.timer.stop()
        self.status_timer.stop()
        self.plots.shutdown()
        self.monitor.shutdown()
        for rec in self.recorders.values():
            rec.close()
        for checker in self.checkers.values():
            checker.close()
        self.activity.end()

    def reachable_recorders(self):
        '''
        After shutdown(), checks each destination that still has readings
        to send, and returns the recorders whose server answered: waiting
        for the others would be waiting forever, as PushQueue never gives
        up on a server.
        '''
        pending = [k for k, rec in self.recorders.items() if rec.closing()]
        for k in pending:
            self.checkers[k].start()
        for k in pending:
            self.checkers[k].close()
        return [self.recorders[k] for k in pending
                if self.checkers[k].result() is None]

    def closeEvent(self, event):
        self.shutdown()
        event.accept()


def wait_for_recorders(recorders, poll_ms=SAVE_POLL_MS, offscreen=False):
    '''
    Once the recorders are closed, waits while they send the readings they
    hold, in a window saying so, unless they have nothing left to send.  A
    server's write throttle can make this take as long as the throttle
    period, and a server that's gone would never finish, so the user can
    quit without waiting.  Returns True if every reading was sent.
    offscreen keeps the window off the screen, for tests.
    '''
    def left():
        return sum(r.closing() for r in recorders)

    if not left():
        return True

    dialog = QProgressDialog('', 'Quit Without Saving', 0, 0)
    dialog.setWindowTitle(APP_NAME)
    dialog.setMinimumDuration(0)
    if offscreen:
        dialog.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)

    def show(n):
        dialog.setLabelText('Saving recorded readings from %u sensor%s...'
                            % (n, '' if n == 1 else 's'))

    def poll():
        n = left()
        if n:
            show(n)
        else:
            dialog.done(1)

    show(left())
    timer = QTimer(dialog)
    timer.timeout.connect(poll)
    timer.start(poll_ms)
    dialog.exec()
    timer.stop()
    return not left()


def open_settings():
    '''
    Returns the QSettings the monitor saves its settings in.
    '''
    return QSettings(ORG_DOMAIN, SETTINGS_NAME)


def default_memory_limit():
    '''
    Returns the default memory for the sensors' readings, in bytes: a
    quarter of physical memory, or None (no limit) if its size is unknown.
    '''
    size = physical_memory()
    return None if size is None else size // 4


def default_memory_text():
    limit = default_memory_limit()
    if limit is None:
        return "none, as this computer's memory size is unknown"
    return 'a quarter of physical memory, %.1f GB here' % (limit / GB)


def memory_limit_bytes(gb, qs=None):
    '''
    Returns the memory limit in bytes: --memory-limit GB if given, else the
    one saved in the QSettings qs, else the default.
    '''
    if gb is not None:
        return int(gb * GB)
    saved = None if qs is None else settings.load_memory_limit(qs)
    return default_memory_limit() if saved is None else saved


def parse_args(argv=None):
    '''
    Returns the parsed arguments and the ones left for Qt.
    '''
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--enable-fake-support', action='store_true',
                        help='Show simulated sensors, measuring a simulated '
                             'vessel whose pressure a simulated controller '
                             'sets, for testing.')
    parser.add_argument('--sensors', type=int,
                        help='Number of fake sensors to start with '
                             '(default 1); needs --enable-fake-support.')
    parser.add_argument('--seed', type=int,
                        help="Seed for the fake sensors' errors and noise; "
                             "needs --enable-fake-support.")
    parser.add_argument('--history', type=float, metavar='SECS',
                        help='Start each fake sensor with SECS seconds of '
                             'readings at %g Hz, to test the plots with a '
                             'long recording; needs --enable-fake-support.'
                             % model.HISTORY_RATE_HZ)
    parser.add_argument('--history-limit', type=int, metavar='POINTS',
                        help="Keep at most about POINTS points of each "
                             "sensor's readings, thinning older ones and "
                             "dropping the oldest (at least %d), to test "
                             "the history's tiers; overrides "
                             "--memory-limit." % tiers.MIN_CAPACITY)
    parser.add_argument('--memory-limit', type=float, metavar='GB',
                        help="Memory for the sensors' readings, shared "
                             "equally among them; older readings are "
                             "thinned, and the oldest dropped, to fit "
                             "(default: as last set in Settings, else %s)."
                             % default_memory_text())
    parser.add_argument('--msaa', type=int, default=MSAA, metavar='N',
                        help='Antialiasing samples per pixel (default %d); '
                             '0 turns it off, which draws long, noisy '
                             'recordings much faster but more roughly.'
                             % MSAA)
    parser.add_argument('--no-usb', action='store_true',
                        help="Don't look for real sensors (XTIs, XTIHRs, "
                             "XHTISSs on SPIAs, and XHTIS-2s on MBAs) on "
                             "USB.")
    args, qt_args = parser.parse_known_args(argv)
    if not args.enable_fake_support:
        for name in ('sensors', 'seed', 'history'):
            if getattr(args, name) is not None:
                parser.error('--%s needs --enable-fake-support' % name)
    if args.msaa < 0:
        parser.error('--msaa must be 0 or more')
    if args.memory_limit is not None and args.memory_limit <= 0:
        parser.error('--memory-limit must be more than 0')
    if (args.history_limit is not None and
            args.history_limit < tiers.MIN_CAPACITY):
        parser.error('--history-limit must be at least %d'
                     % tiers.MIN_CAPACITY)
    if args.sensors is None:
        args.sensors = 1
    if args.history is None:
        args.history = 0
    return args, qt_args


def main(argv=None, extensions=()):
    '''
    Runs the monitor.  A program built on it can pass Extensions of its own,
    to add settings to its sensors and rows for them to their details.
    '''
    args, qt_args = parse_args(argv)

    # Sets the samples for every GL context, so before the QApplication.
    glotlib2.pyside6.init_backend(msaa=args.msaa or None)
    # The application name drives the macOS application menu ("About/Hide/
    # Quit XtalX Monitor"); Qt otherwise takes it from argv[0].  The bold
    # menu-bar title and the Command-Tab name come from the launcher .app
    # (make_app.py); started from a terminal, they show the interpreter's.
    # A framework-build Python (python.org's) runs from its own Python.app,
    # whose name would win in the menu bar, so rename that first.
    bundle.set_bundle_name(APP_NAME)
    QApplication.setApplicationName(APP_NAME)
    QApplication.setApplicationVersion(version())
    QApplication.setOrganizationName(ORG_NAME)
    QApplication.setOrganizationDomain(ORG_DOMAIN)
    app = QApplication([APP_NAME] + qt_args)
    # The Dock and window icon.
    app.setWindowIcon(QIcon(ICON_PNG))
    qs  = open_settings()
    w   = MainWindow(nsensors=args.sensors, seed=args.seed,
                     scan_usb=not args.no_usb,
                     fake_support=args.enable_fake_support,
                     history_secs=args.history, msaa=args.msaa,
                     qsettings=qs, history_limit=args.history_limit,
                     memory_limit=memory_limit_bytes(args.memory_limit, qs),
                     extensions=extensions)
    # SIGUSR1 writes a diagnostics dump; see the diagnostics module.
    diag = diagnostics.DumpOnSignal(w.diagnostics_summary,
                                    lambda f: QTimer.singleShot(0, f))
    try:
        w.show()
        rc = app.exec()
    finally:
        diag.shutdown()
        # Quitting doesn't always close the window first.  No sensor thread
        # may still be running when the interpreter shuts down (the threads
        # aren't daemons, so it would hang), and the window must be
        # destroyed while the QApplication still exists.  The recorders'
        # threads are PushQueue's daemons, which would just be cut off, so
        # give them the chance to finish.
        w.shutdown()
        wait_for_recorders(w.reachable_recorders())
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    return rc


def _main():
    sys.exit(main())
