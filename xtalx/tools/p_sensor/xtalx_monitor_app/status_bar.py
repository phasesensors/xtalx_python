# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The status bar's readout of what's under the mouse: the date and time, the
seconds since the monitor started, and the plot's quantity and value.

Each field has a fixed width, as wide as its widest text, and the digits
are tabular (all the same width), so nothing moves sideways as the mouse
does.  When the mouse leaves the plots, the readout keeps what it last
showed, so it doesn't flicker as the mouse crosses the gap between plots.
The readout is a normal status bar widget, so a temporary message
(QStatusBar.showMessage(), as for a sensor connecting) takes the whole bar
while it's shown, and the readout comes back when it goes.
'''
import math

from PySide6.QtCore import Qt
from PySide6.QtGui import QFont, QFontMetricsF
from PySide6.QtWidgets import QHBoxLayout, QLabel, QWidget


# The widest text each field shows.  Seconds since the start can be
# negative (fake history) and run to months; values reach six digits
# (frequencies) and can be negative (tared).
TIME_TEMPLATE    = '0000-00-00 00:00:00.0'
ELAPSED_TEMPLATE = '-0000000.0 s'
VALUE_TEMPLATE   = '-000000.0000'

# Space between the fields, in pixels.
FIELD_SPACING = 16


def tabular(font):
    '''
    Returns font with tabular figures, so every digit is the same width.
    '''
    f = QFont(font)
    f.setFeature(QFont.Tag('tnum'), 1)
    return f


class MouseStatus(QWidget):
    '''
    The mouse readout, for plots whose quantities are named by labels (see
    PlotPanel.y_labels()).  set_readout() shows a MouseReadout; for None,
    when the mouse has left the plots, it keeps the last one.
    '''
    def __init__(self, labels, parent=None):
        super().__init__(parent)
        self.time    = self._field([TIME_TEMPLATE], Qt.AlignmentFlag.AlignLeft)
        self.elapsed = self._field([ELAPSED_TEMPLATE],
                                   Qt.AlignmentFlag.AlignRight)
        self.name    = self._field([l + ' =' for l in labels],
                                   Qt.AlignmentFlag.AlignRight)
        self.value   = self._field([VALUE_TEMPLATE],
                                   Qt.AlignmentFlag.AlignRight)

        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(FIELD_SPACING)
        for w in (self.time, self.elapsed, self.name):
            layout.addWidget(w)
        # The name and its value read as one field.
        layout.addSpacing(-FIELD_SPACING + 4)
        layout.addWidget(self.value)

    @staticmethod
    def _field(templates, align):
        '''
        Returns a label as wide as the widest of templates, in tabular
        figures.
        '''
        label = QLabel()
        label.setFont(tabular(label.font()))
        fm    = QFontMetricsF(label.font())
        label.setFixedWidth(math.ceil(max(fm.horizontalAdvance(t)
                                          for t in templates)) + 2)
        label.setAlignment(align | Qt.AlignmentFlag.AlignVCenter)
        return label

    def set_readout(self, readout):
        if readout is None:
            return
        texts = (readout.wall_time, '%.1f s' % readout.t,
                 readout.label + ' =', '%.4f' % readout.value)
        for label, text in zip((self.time, self.elapsed, self.name,
                                self.value), texts):
            label.setText(text)
