# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The sidebar's details of the selected sensor, in a "Sensor" section below
the sensor list, for the user to report: its name, the adapter it is read
through, if any, its firmware's version and git SHA-1, its calibration
report's ID, and its filter coefficients.  For a sensor that can switch its
oscillators on and off, it also has check boxes to do that, and the
monitor's Extensions may add rows of their own.
'''
from PySide6.QtCore import QEvent, QSize, Qt, Signal
from PySide6.QtGui import QAction, QPainter
from PySide6.QtWidgets import (QApplication, QCheckBox, QGroupBox,
                               QHBoxLayout, QLabel, QSizePolicy, QToolTip,
                               QVBoxLayout, QWidget)

from .extension import extensions_for
from .readers import OSCILLATORS


# Shown for a value the sensor doesn't give.
UNKNOWN = '\N{EN DASH}'

# How much smaller the "via" line is than the rest, in points.
SMALLER_PTS = 2

# The space between the name and "via" lines and the rest, in pixels.
GAP = 6

NO_SENSOR = 'No sensor selected'

OSC_NAMES = {'T': 'temperature', 'P': 'pressure'}


def _value(v):
    return UNKNOWN if v is None or v == '' else str(v)


def info_texts(entry):
    '''
    Returns (name, via, firmware, calibration, filters): the lines
    describing entry's sensor.  via is None unless it is read through an
    adapter, and filters unless it gives its filter coefficients.  firmware
    is the firmware's version and, if known, its git SHA-1, as in
    "0.9.5 (01463f66...)".  A value the sensor doesn't give (a fake sensor
    gives none) is a dash.
    '''
    s        = entry.sensor
    via      = None if entry.adapter is None else 'via %s' % entry.adapter
    firmware = _value(getattr(s, 'fw_version_str', None))
    sha1     = getattr(s, 'git_sha1', None)
    if sha1:
        firmware += ' (%s)' % sha1
    return (entry.name, via, firmware,
            'Calibration ID: %s' % _value(getattr(s, 'report_id', None)),
            None if entry.filter_coefs is None else
            'Filter coefficients: T %u, P %u' % entry.filter_coefs)


class ElidedLabel(QLabel):
    '''
    A one-line label that elides its text to fit, rather than asking for
    its width, and shows the whole text as its tooltip when elided.  It is
    one line high even when empty.
    '''
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Policy.Ignored,
                           QSizePolicy.Policy.Fixed)

    def line_height(self):
        m = self.contentsMargins()
        return self.fontMetrics().height() + m.top() + m.bottom()

    def sizeHint(self):
        return QSize(self.fontMetrics().horizontalAdvance(self.text()),
                     self.line_height())

    def minimumSizeHint(self):
        return QSize(0, self.line_height())

    def shown_text(self):
        return self.fontMetrics().elidedText(
            self.text(), Qt.TextElideMode.ElideRight,
            self.contentsRect().width())

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setPen(self.palette().color(self.foregroundRole()))
        painter.drawText(self.contentsRect(),
                         Qt.AlignmentFlag.AlignLeft |
                         Qt.AlignmentFlag.AlignVCenter, self.shown_text())

    def event(self, event):
        if event.type() == QEvent.Type.ToolTip:
            if self.shown_text() != self.text():
                QToolTip.showText(event.globalPos(), self.text(), self)
            else:
                QToolTip.hideText()
                event.ignore()
            return True
        return super().event(event)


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
        Shows power, as SensorEntry.osc_power() gives it, with only the
        check boxes of the oscillators in it.  If there are none, hides the
        row, but not the boxes, so that its height stays the same.
        '''
        # Setting what is already set does nothing, so repaints nothing.
        self.setVisible(bool(power))
        if power:
            for osc, box in self.boxes.items():
                box.setVisible(osc in power)
                box.setChecked(power.get(osc, False))


class SensorInfoPanel(QGroupBox):
    '''
    The selected sensor's details, in a section titled "Sensor", one per
    line, each elided to fit the sidebar, with a gap after the name and
    "via" lines.  Below them is an OscillatorRow, only for a connected
    sensor that can switch its oscillators, then the rows of each of
    extensions, a list of Extensions, that is for the sensor, in order.
    Call refresh() regularly to keep them up to date.  The panel is always
    as high as the most it can show for any type of sensor, so that the
    sensor list above it doesn't move as the selection changes.  Its
    context menu copies the details in full, for pasting into a report.
    '''
    def __init__(self, parent=None, extensions=()):
        super().__init__('Sensor', parent)
        layout = QVBoxLayout(self)
        layout.setSpacing(1)
        self.name        = ElidedLabel()
        self.via         = ElidedLabel()
        self.firmware    = ElidedLabel()
        self.calibration = ElidedLabel()
        self.filters     = ElidedLabel()
        font = self.via.font()
        font.setPointSizeF(font.pointSizeF() - SMALLER_PTS)
        self.via.setFont(font)
        self.labels = (self.name, self.via, self.firmware, self.calibration,
                       self.filters)
        layout.addWidget(self.name)
        layout.addWidget(self.via)
        layout.addSpacing(GAP)
        layout.addWidget(self.firmware)
        layout.addWidget(self.calibration)
        layout.addWidget(self.filters)
        self.oscillators = OscillatorRow()
        self.oscillators.switched.connect(self._osc_switched)
        layout.addWidget(self.oscillators)
        self.base = [self.name, self.via, self.firmware, self.calibration,
                     self.filters, self.oscillators]
        # Each extension's rows, in a widget of their own.
        self.areas = {}
        for ext in extensions:
            area = QWidget()
            rows = QVBoxLayout(area)
            rows.setContentsMargins(0, 0, 0, 0)
            rows.setSpacing(layout.spacing())
            layout.addWidget(area)
            self.areas[ext] = area
        layout.addStretch(1)
        self.entry = None
        self.setSizePolicy(QSizePolicy.Policy.Preferred,
                           QSizePolicy.Policy.Fixed)

        self.copy_action = QAction('Copy Sensor Details', self)
        self.copy_action.triggered.connect(self.copy)
        self.addAction(self.copy_action)
        self.setContextMenuPolicy(Qt.ContextMenuPolicy.ActionsContextMenu)
        self.texts   = None
        for ext, area in self.areas.items():
            ext.add_rows(self, area.layout())
        self.set_entry(None)

    def add_row(self, widget):
        '''
        Adds a widget below the others.  It may be hidden while it isn't for
        the sensor shown; the panel keeps room for it.
        '''
        # Above the stretch at the end.
        self.layout().insertWidget(self.layout().count() - 1, widget)

    def set_entry(self, entry):
        '''
        Shows entry's sensor's details, or says no sensor is selected if
        entry is None.
        '''
        self.entry = entry
        self.refresh()

    def refresh(self):
        '''
        Brings what is shown up to date with the sensor: its details, some
        of which are read only after it connects, whether its oscillators
        are on, if it can switch them, and the extensions' rows.
        '''
        entry = self.entry
        if entry is None:
            texts = (NO_SENSOR, None, '', '', None)
        else:
            texts = info_texts(entry)
        if texts != self.texts:
            self.texts = texts
            self._show_texts(texts)
        self.oscillators.set_power({} if entry is None else entry.osc_power())
        exts = self.shown_extensions()
        for ext in exts:
            ext.refresh(entry)
        for ext, area in self.areas.items():
            area.setVisible(ext in exts)

    def shown_extensions(self):
        '''
        Returns the extensions for the selected sensor.
        '''
        return ([] if self.entry is None else
                extensions_for(self.areas, self.entry.sensor))

    def in_use(self):
        '''
        Returns whether the user may be about to click something here: the
        mouse is over the panel, or one of an extension's controls is in
        use.
        '''
        return self.underMouse() or any(ext.in_use() for ext in self.areas)

    def _show_texts(self, texts):
        self.copy_action.setEnabled(self.entry is not None)
        for label, text in zip(self.labels, texts):
            label.setVisible(text is not None)
            label.setText(text or '')
        # The placeholder in the grey of disabled text.
        self.name.setEnabled(self.entry is not None)

    def _osc_switched(self, osc, on):
        self.entry.set_osc_power(osc, on)

    def _rows_height(self, layout):
        '''
        Returns the height of everything in an extension's layout, hidden or
        not, with the spacing above each.
        '''
        items = [layout.itemAt(i) for i in range(layout.count())]
        return sum((item.widget() or item).sizeHint().height() +
                   self.layout().spacing() for item in items)

    def _extensions_height(self):
        '''
        Returns the most height that the extensions' rows take for any type
        of sensor: those of an extension are shown with those of each other
        one that is for the same class or for a base class of it.
        '''
        heights = {ext: self._rows_height(area.layout())
                   for ext, area in self.areas.items()}
        return max((sum(h for e, h in heights.items()
                        if issubclass(ext.sensor_class, e.sensor_class))
                    for ext in heights), default=0)

    def _full_height(self, size):
        '''
        Returns size, made as high as the panel ever needs to be.
        '''
        layout  = self.layout()
        margins = (self.contentsMargins(), layout.contentsMargins())
        size.setHeight(sum(m.top() + m.bottom() for m in margins) + GAP +
                       sum(w.sizeHint().height() for w in self.base) +
                       layout.spacing() * (len(self.base) - 1) +
                       self._extensions_height())
        return size

    def sizeHint(self):
        return self._full_height(super().sizeHint())

    def minimumSizeHint(self):
        return self._full_height(super().minimumSizeHint())

    def details(self):
        '''
        Returns the details, one per line and not elided.
        '''
        if self.entry is None:
            return ''
        lines = [t for t in self.texts if t is not None]
        for ext in self.shown_extensions():
            lines += ext.details(self.entry)
        return '\n'.join(lines)

    def copy(self):
        '''
        Puts the details on the clipboard.
        '''
        QApplication.clipboard().setText(self.details())
