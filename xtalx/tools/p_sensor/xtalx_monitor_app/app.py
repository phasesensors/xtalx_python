# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Monitors several XtalX pressure sensors at once: every XTI on the USB bus
and every XHTISS on a SPIA (USB-to-SPI adapter), claimed as they appear,
and any number of simulated sensors measuring one simulated vessel whose
pressure is set by a simulated pressure controller.
'''
import argparse
import sys

from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtWidgets import (QApplication, QComboBox, QHBoxLayout,
                               QLabel, QMainWindow, QSplitter, QVBoxLayout,
                               QWidget)

import glotlib2.pyside6

from . import model
from .controller_panel import ControllerPanel
from .plots import MODE_FREQS, MODE_VALUES, MSAA, PlotPanel
from .sensor_list import SensorListPanel


APP_NAME          = 'XtalX Monitor'
UPDATE_PERIOD_MS  = 50


class MainWindow(QMainWindow):
    def __init__(self, nsensors=1, seed=None, scan_usb=True):
        super().__init__()
        self.setWindowTitle(APP_NAME)
        self.resize(1300, 850)

        self.monitor = model.Monitor(seed=seed)
        self.plots   = PlotPanel()
        self.sensors = SensorListPanel()
        self.ctl     = ControllerPanel()

        # Sidebar: the view selector above the sensor list.
        sidebar = QWidget()
        sl      = QVBoxLayout(sidebar)
        sl.setContentsMargins(6, 6, 0, 6)
        view    = QHBoxLayout()
        view.addWidget(QLabel('Show:'))
        self.mode_combo = QComboBox()
        self.mode_combo.addItem('Pressure and temperature', MODE_VALUES)
        self.mode_combo.addItem('Frequencies', MODE_FREQS)
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        view.addWidget(self.mode_combo, 1)
        sl.addLayout(view)
        sl.addSpacing(6)
        sl.addWidget(self.sensors, 1)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.addWidget(sidebar)
        splitter.addWidget(self.plots.widget)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([240, 1060])

        central = QWidget()
        cl      = QVBoxLayout(central)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.addWidget(splitter, 1)
        cl.addWidget(self.ctl)
        self.setCentralWidget(central)

        self.plots.mouse_data.connect(self.statusBar().showMessage)
        self.sensors.visibility_changed.connect(self._visibility_changed)
        self.sensors.selection_changed.connect(self._update_buttons)
        self.sensors.plus_clicked.connect(self._plus)
        self.sensors.minus_clicked.connect(self._minus)
        self.ctl.sensor_chosen.connect(self._controller_sensor_chosen)
        self.ctl.setpoint_changed.connect(self._setpoint_changed)

        for _ in range(max(nsensors, 1)):
            self._add_sensor()
        if scan_usb:
            self.monitor.start_scanning()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update)
        self.timer.start(UPDATE_PERIOD_MS)

    # Sensors.
    def _add_sensor(self):
        entry = self.monitor.add_sensor()
        self.plots.add_entry(entry)
        self.sensors.add_entry(entry)
        self._sensors_changed()

    def _sensors_changed(self):
        m = self.monitor
        self.ctl.set_entries(
            [e for e in m.entries if e.connected and not e.is_real],
            m.controller_entry)
        self._update_buttons()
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

    # Controller.
    def _controller_sensor_chosen(self, entry):
        self.monitor.set_controller_entry(entry)
        self._update_buttons()

    def _setpoint_changed(self, psi):
        self.monitor.controller.set_setpoint(psi)

    # View.
    def _mode_changed(self, _index):
        self.plots.set_mode(self.mode_combo.currentData())

    # Periodic update.
    def _drain(self, entry):
        self.plots.append(entry, entry.drain())

    def _update_real_sensors(self):
        '''
        Starts using the XTIs and SPIAs the scanner has found, shows the
        XHTISSs the SPIAs have found, and greys out the sensors that have
        been lost or have departed.
        '''
        m       = self.monitor
        changed = False
        found   = m.attach_found()
        lost    = []
        for event in m.poll_spia_events():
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
        if changed:
            self._sensors_changed()

    def _update(self):
        self._update_real_sensors()
        for entry in self.monitor.entries:
            self._drain(entry)
        self.plots.update_readout(self.plots.readout)
        self.plots.tick(self.monitor.now_t())

    # Shutdown.
    def shutdown(self):
        '''
        Stops the updates and the tare animation, then the scanner and every
        sensor thread.  Safe to call more than once.
        '''
        self.timer.stop()
        self.plots.shutdown()
        self.monitor.shutdown()

    def closeEvent(self, event):
        self.shutdown()
        event.accept()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensors', type=int, default=1,
                        help='Number of fake sensors to start with.')
    parser.add_argument('--seed', type=int,
                        help="Seed for the fake sensors' errors and noise.")
    parser.add_argument('--no-usb', action='store_true',
                        help="Don't look for real sensors (XTIs, and XHTISSs "
                             "on SPIAs) on USB.")
    args, qt_args = parser.parse_known_args(argv)

    glotlib2.pyside6.init_backend(msaa=MSAA)
    QApplication.setApplicationName(APP_NAME)
    app = QApplication([APP_NAME] + qt_args)
    w   = MainWindow(nsensors=args.sensors, seed=args.seed,
                     scan_usb=not args.no_usb)
    try:
        w.show()
        rc = app.exec()
    finally:
        # Quitting doesn't always close the window first.  No sensor thread
        # may still be running when the interpreter shuts down (the threads
        # aren't daemons, so it would hang), and the window must be
        # destroyed while the QApplication still exists.
        w.shutdown()
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
    return rc


def _main():
    sys.exit(main())
