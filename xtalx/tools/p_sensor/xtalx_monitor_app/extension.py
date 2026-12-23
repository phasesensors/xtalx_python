# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Extension: what the monitor does for one type of sensor beyond what it does
for them all.  A program built on the monitor can pass more to app.main().
'''


class Extension:
    '''
    Adds settings to the sensors whose driver is sensor_class, or a subclass
    of it, and rows for them to the sensor details.  This one adds nothing;
    subclass it and override what is needed.  A sensor may have several.  For
    example, for a setting with a check box:

        class TurboExtension(Extension):
            sensor_class = XTIHR

            def add_settings(self, entry, settings):
                s = entry.sensor
                settings.add('turbo', s.get_turbo(), s.set_turbo)

            def add_rows(self, panel, layout):
                self.box = QCheckBox('Turbo')
                self.box.clicked.connect(
                    lambda on: panel.entry.change_value('turbo', on))
                layout.addWidget(self.box)

            def refresh(self, entry):
                values = entry.setting_values()
                self.box.setVisible('turbo' in values)
                self.box.setChecked(values.get('turbo', False))

    drivers replaces the monitor's drivers for sensors and adapters with
    other, compatible ones: a dictionary of any of Monitor's make_
    arguments, such as {'make_xtihr': XTIHR}.

    add_settings() is called from the sensor's reading thread, as are the
    settings' callbacks, since only that thread may send the sensor
    commands.  Everything else is called from the GUI thread, which must
    not.
    '''
    sensor_class = object
    drivers      = {}

    def add_settings(self, entry, settings):
        '''
        Called each time a sensor connects, with its SensorEntry, whose
        sensor is what its driver made, and its SensorSettings, to add() any
        settings to.  An error that a command to the sensor may give is
        reported, and leaves the sensor without the settings that this
        extension hasn't yet added.
        '''

    def add_rows(self, panel, layout):
        '''
        Called once, with the SensorInfoPanel, when it has been made: add
        any widgets to layout, a QVBoxLayout for this extension's rows,
        which are shown only while the selected sensor is a sensor_class.
        A control changes a setting with panel.entry.change_value(name,
        value), panel.entry being the selected sensor's SensorEntry.
        '''

    def refresh(self, entry):
        '''
        Called regularly while the selected sensor, whose SensorEntry is
        entry, is a sensor_class, and as soon as it is selected, to bring
        the rows up to date with its settings.  Hide any that isn't for it.
        Once it has disconnected, entry.setting_values() is empty, for
        controls, but entry.settings.values() still has what they last
        were.
        '''

    def details(self, entry):  # pylint: disable=unused-argument
        '''
        Returns a list of the lines to add to the sensor's details when the
        user copies them.
        '''
        return []

    def in_use(self):
        '''
        Returns whether the user is using a control where the mouse may be
        outside the panel, such as an open menu, so that another sensor
        connecting isn't selected meanwhile.
        '''
        return False


def extensions_for(extensions, sensor):
    '''
    Returns those of extensions that are for sensor.
    '''
    return [ext for ext in extensions if isinstance(sensor, ext.sensor_class)]


def merge_drivers(extensions):
    '''
    Returns the drivers of all of extensions.  Only one may replace each.
    '''
    drivers = {}
    for ext in extensions:
        for name, make in ext.drivers.items():
            if name in drivers:
                raise ValueError('More than one extension has a %r driver.' %
                                 name)
            drivers[name] = make
    return drivers
