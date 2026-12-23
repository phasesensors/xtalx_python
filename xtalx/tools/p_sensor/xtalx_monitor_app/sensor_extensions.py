# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The monitor's own extensions, one for each type of sensor that has more to
show than every sensor does.
'''
from xtalx.p_sensor import XHTISM, XHTISS, XTIHR

from .extension import Extension
from .sensor_info import ElidedLabel


# The setting for the coefficients (T, P) of a sensor's filters for its two
# frequencies.
FILTER_COEFS = 'filter_coefs'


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


class XtihrExtension(FilterExtension):
    sensor_class = XTIHR

    def read_filter_coefs(self, sensor):
        return sensor.get_iir_alpha_shift()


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
