# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's own extensions, one for each type of sensor that has more to
show than every sensor does.
'''
import functools

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QCheckBox, QHBoxLayout, QLabel, QWidget

from xtalx.p_sensor import XHTISM, XHTISS, XTIHR
from xtalx.p_sensor.xtihr import (XF_P_POWER_CONTROL, XF_T_POWER_CONTROL,
                                  XPS_P_ENABLED, XPS_T_ENABLED)

from .extension import Extension
from .sensor_info import ElidedLabel


# The setting for the coefficients (T, P) of a sensor's filters for its two
# frequencies.
FILTER_COEFS = 'filter_coefs'

# The oscillators of a sensor, temperature and pressure; the features flag
# that says an XTIHR's hardware can switch each on and off; the power state
# flag that says it is on; the name of the setting for its power; and what
# it is for.
OSCILLATORS  = ('T', 'P')
OSC_FEATURES = {'T': XF_T_POWER_CONTROL, 'P': XF_P_POWER_CONTROL}
OSC_STATES   = {'T': XPS_T_ENABLED, 'P': XPS_P_ENABLED}
OSC_SETTINGS = {'T': 't_oscillator', 'P': 'p_oscillator'}
OSC_NAMES    = {'T': 'temperature', 'P': 'pressure'}


class FilterExtension(Extension):
    '''
    Shows the coefficients of a sensor's filters.  A subclass for each type
    of sensor knows how to read them.
    '''
    def __init__(self):
        self.filters = None

    def read_filter_coefs(self, sensor):
        '''
        Returns the coefficients (T, P).  Called from the sensor's reading
        thread.
        '''
        raise NotImplementedError

    def add_settings(self, entry, settings):
        settings.add(FILTER_COEFS, self.read_filter_coefs(entry.sensor))

    def add_rows(self, panel, layout):
        self.filters = ElidedLabel()
        layout.addWidget(self.filters)

    def refresh(self, entry):
        text = '\n'.join(self.details(entry))
        self.filters.setVisible(bool(text))
        if text != self.filters.text():
            self.filters.setText(text)

    def details(self, entry):
        coefs = entry.settings.values().get(FILTER_COEFS)
        return ([] if coefs is None else
                ['Filter coefficients: T %u, P %u' % coefs])


class OscillatorRow(QWidget):
    '''
    A check box for each oscillator that a sensor can switch, checked if it
    is on.  switched(osc, on) is emitted when the user clicks one, for one
    of OSCILLATORS.
    '''
    switched = Signal(str, bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(QLabel('Oscillators:'))
        self.boxes = {}
        for osc in OSCILLATORS:
            box = QCheckBox(osc)
            box.setToolTip('Power the %s oscillator' % OSC_NAMES[osc])
            # Clicking one leaves the keyboard focus on the plots, so that
            # the Space key can't switch an oscillator by accident.
            box.setFocusPolicy(Qt.FocusPolicy.TabFocus)
            box.clicked.connect(
                lambda on, osc=osc: self.switched.emit(osc, on))
            self.boxes[osc] = box
            layout.addWidget(box)
        layout.addStretch(1)

    def set_power(self, power):
        '''
        Shows power, a dictionary of whether each oscillator that the sensor
        can switch is on, with only the check boxes of those in it.  If
        there are none, hides the row, but not the boxes, so that its height
        stays the same.
        '''
        # Setting what is already set does nothing, so repaints nothing.
        self.setVisible(bool(power))
        if power:
            for osc, box in self.boxes.items():
                box.setVisible(osc in power)
                box.setChecked(power.get(osc, False))


class XtihrExtension(FilterExtension):
    '''
    Also adds a setting for the power of each oscillator that the sensor can
    switch (see OSC_FEATURES), and an OscillatorRow to change them.
    '''
    sensor_class = XTIHR

    def __init__(self):
        super().__init__()
        self.oscillators = None

    def read_filter_coefs(self, sensor):
        return sensor.get_iir_alpha_shift()

    def add_settings(self, entry, settings):
        super().add_settings(entry, settings)
        xtihr   = entry.sensor
        setters = {'T': xtihr.set_t_oscillator_power,
                   'P': xtihr.set_p_oscillator_power}
        oscs    = [osc for osc in OSCILLATORS
                   if xtihr.features & OSC_FEATURES[osc]]
        if not oscs:
            return
        state = xtihr.get_power_state()
        for osc in oscs:
            settings.add(
                OSC_SETTINGS[osc], bool(state & OSC_STATES[osc]),
                functools.partial(self.switch_osc, entry, osc, setters[osc]),
                functools.partial(self.describe_osc, osc))

    @staticmethod
    def switch_osc(entry, osc, setter, on):
        setter(on)
        entry.osc_switched(osc, on)

    @staticmethod
    def describe_osc(osc, on):
        return 'switching the %s oscillator %s' % (osc, 'on' if on else 'off')

    def add_rows(self, panel, layout):
        super().add_rows(panel, layout)
        self.oscillators = OscillatorRow()
        self.oscillators.switched.connect(
            lambda osc, on: panel.entry.change_value(OSC_SETTINGS[osc], on))
        layout.addWidget(self.oscillators)

    def refresh(self, entry):
        super().refresh(entry)
        values = entry.setting_values()
        self.oscillators.set_power({osc: values[name]
                                    for osc, name in OSC_SETTINGS.items()
                                    if name in values})


class XhtissExtension(FilterExtension):
    sensor_class = XHTISS

    def read_filter_coefs(self, sensor):
        t_c, p_c, _ = sensor.get_flash_params()
        return t_c, p_c


class XhtismExtension(FilterExtension):
    sensor_class = XHTISM

    def read_filter_coefs(self, sensor):
        return sensor.get_coefficients()


def default_extensions():
    '''
    Returns new ones of the monitor's own extensions.
    '''
    return [XtihrExtension(), XhtissExtension(), XhtismExtension()]
