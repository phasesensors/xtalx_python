# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The sidebar's details of the selected sensor, in a "Sensor" section below
the sensor list, for the user to report: its name, the SPIA an XHTISS is
read through, its firmware's version and git SHA-1, and its calibration
report's ID.
'''
from PySide6.QtCore import QEvent, QSize, Qt
from PySide6.QtGui import QAction, QPainter
from PySide6.QtWidgets import (QApplication, QGroupBox, QLabel, QSizePolicy,
                               QToolTip, QVBoxLayout)


# Shown for a value the sensor doesn't give.
UNKNOWN = '\N{EN DASH}'

# How much smaller the "via" line is than the rest, in points.
SMALLER_PTS = 2

# The space between the name and "via" lines and the rest, in pixels.
GAP = 6

NO_SENSOR = 'No sensor selected'


def _value(v):
    return UNKNOWN if v is None or v == '' else str(v)


def info_texts(entry):
    '''
    Returns (name, via, firmware, calibration): the lines describing
    entry's sensor.  via is None unless it is read through a SPIA.
    firmware is the firmware's version and, if known, its git SHA-1, as in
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
            'Calibration ID %s' % _value(getattr(s, 'report_id', None)))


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


class SensorInfoPanel(QGroupBox):
    '''
    The selected sensor's details, in a section titled "Sensor", one per
    line, each elided to fit the sidebar, with a gap after the name and
    "via" lines.  It is always as high as it is with a "via" line, so
    that the sensor list above it doesn't move as the selection changes.
    Its context menu copies the details in full, for pasting into a report.
    '''
    def __init__(self, parent=None):
        super().__init__('Sensor', parent)
        layout = QVBoxLayout(self)
        layout.setSpacing(1)
        self.name        = ElidedLabel()
        self.via         = ElidedLabel()
        self.firmware    = ElidedLabel()
        self.calibration = ElidedLabel()
        font = self.via.font()
        font.setPointSizeF(font.pointSizeF() - SMALLER_PTS)
        self.via.setFont(font)
        self.labels = (self.name, self.via, self.firmware, self.calibration)
        layout.addWidget(self.name)
        layout.addWidget(self.via)
        layout.addSpacing(GAP)
        layout.addWidget(self.firmware)
        layout.addWidget(self.calibration)
        layout.addStretch(1)
        self.setSizePolicy(QSizePolicy.Policy.Preferred,
                           QSizePolicy.Policy.Fixed)

        self.copy_action = QAction('Copy Sensor Details', self)
        self.copy_action.triggered.connect(self.copy)
        self.addAction(self.copy_action)
        self.setContextMenuPolicy(Qt.ContextMenuPolicy.ActionsContextMenu)
        self.details = ''
        self.set_entry(None)

    def set_entry(self, entry):
        '''
        Shows entry's sensor's details, or says no sensor is selected if
        entry is None.
        '''
        if entry is None:
            texts = (NO_SENSOR, None, '', '')
        else:
            texts = info_texts(entry)
        self.details = ('' if entry is None else
                        '\n'.join(t for t in texts if t is not None))
        self.copy_action.setEnabled(entry is not None)
        for label, text in zip(self.labels, texts):
            label.setVisible(text is not None)
            label.setText(text or '')
        # The placeholder in the grey of disabled text.
        self.name.setEnabled(entry is not None)

    def _with_via(self, size):
        '''
        Returns size, made as high as it would be with the "via" line.
        '''
        if self.via.isHidden():
            size.setHeight(size.height() + self.via.line_height() +
                           self.layout().spacing())
        return size

    def sizeHint(self):
        return self._with_via(super().sizeHint())

    def minimumSizeHint(self):
        return self._with_via(super().minimumSizeHint())

    def copy(self):
        '''
        Puts the details, one per line and not elided, on the clipboard.
        '''
        QApplication.clipboard().setText(self.details)
