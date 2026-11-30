# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The simulated pressure controller's panel: which fake sensor it measures
with, and controls for the pressure setpoint and the temperature.
'''
from PySide6.QtCore import QObject, Qt, Signal
from PySide6.QtWidgets import (QComboBox, QDoubleSpinBox, QGridLayout,
                               QLabel, QSlider, QVBoxLayout, QWidget)

from xtalx.p_sensor.fake_sensor import AMBIENT_C, AMBIENT_PSI


# How far, in points, the macOS style draws a slider's track above the
# middle of the widget.
MACOS_SLIDER_RAISE = 2


class SliderSpinBox(QObject):
    '''
    A slider for coarse changes linked to a spin box for fine ones.  Both
    move in steps of step, with decimals places shown; the slider's page
    step is 100 steps.  Emits changed(value) when the user changes either.
    '''
    changed = Signal(float)

    def __init__(self, lo, hi, step, decimals, value, suffix, parent=None):
        super().__init__(parent)
        self.scale = round(1 / step)

        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setRange(round(lo * self.scale), round(hi * self.scale))
        self.slider.setSingleStep(1)
        self.slider.setPageStep(100)

        self.spin = QDoubleSpinBox()
        self.spin.setRange(lo, hi)
        self.spin.setDecimals(decimals)
        self.spin.setSingleStep(step)
        self.spin.setSuffix(suffix)
        self.spin.setAlignment(Qt.AlignmentFlag.AlignRight)
        # Typing only takes effect on Return or leaving the box, not on
        # every keystroke.
        self.spin.setKeyboardTracking(False)

        self.set_value(value)
        self.slider.valueChanged.connect(self._slider_moved)
        self.spin.valueChanged.connect(self._spin_changed)

    def value(self):
        return self.spin.value()

    def set_value(self, value):
        '''
        Sets both controls without emitting changed.
        '''
        for w in (self.slider, self.spin):
            w.blockSignals(True)
        self.spin.setValue(value)
        self.slider.setValue(round(value * self.scale))
        for w in (self.slider, self.spin):
            w.blockSignals(False)

    def setToolTip(self, tip):
        self.slider.setToolTip(tip)
        self.spin.setToolTip(tip)

    def _slider_moved(self, ticks):
        self.spin.blockSignals(True)
        self.spin.setValue(ticks / self.scale)
        self.spin.blockSignals(False)
        self.changed.emit(self.spin.value())

    def _spin_changed(self, value):
        self.slider.blockSignals(True)
        self.slider.setValue(round(value * self.scale))
        self.slider.blockSignals(False)
        self.changed.emit(value)


class ControllerPanel(QWidget):
    sensor_chosen    = Signal(object)
    setpoint_changed = Signal(float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.entries = []

        grid = QGridLayout(self)

        menu = QVBoxLayout()
        menu.addWidget(QLabel('Controller sensor:'))
        self.combo = QComboBox()
        self.combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToContents)
        self.combo.activated.connect(self._combo_activated)
        menu.addWidget(self.combo)
        grid.addLayout(menu, 0, 0, 2, 1, Qt.AlignmentFlag.AlignVCenter)
        grid.setColumnMinimumWidth(1, 12)

        self.pressure = SliderSpinBox(0, 10000, 0.1, 1, AMBIENT_PSI, ' PSI',
                                      parent=self)
        self.pressure.changed.connect(self.setpoint_changed)
        self.temp = SliderSpinBox(-40, 150, 0.01, 2, AMBIENT_C, ' °C',
                                  parent=self)
        self.temp.setToolTip('Not simulated yet: the fake sensors are '
                             'always at %g °C.' % AMBIENT_C)
        for row, (name, ss) in enumerate((('Pressure', self.pressure),
                                          ('Temperature', self.temp))):
            label = QLabel(name)
            label.setAlignment(Qt.AlignmentFlag.AlignRight |
                               Qt.AlignmentFlag.AlignVCenter)
            if self.style().name() == 'macos':
                # The macOS style draws the slider's track above the middle
                # of the widget (it reports the whole widget as the groove),
                # so raise the label to match.
                label.setContentsMargins(0, 0, 0, MACOS_SLIDER_RAISE * 2)
            grid.addWidget(label, row, 2)
            grid.addWidget(ss.slider, row, 3, Qt.AlignmentFlag.AlignVCenter)
            grid.addWidget(ss.spin, row, 4)
        grid.setColumnStretch(3, 1)

    def set_entries(self, entries, current):
        '''
        Lists the sensors the controller can use, selecting current.
        '''
        self.entries = list(entries)
        self.combo.clear()
        for e in self.entries:
            self.combo.addItem(e.name)
        self.combo.setCurrentIndex(self.entries.index(current))

    def _combo_activated(self, index):
        self.sensor_chosen.emit(self.entries[index])
