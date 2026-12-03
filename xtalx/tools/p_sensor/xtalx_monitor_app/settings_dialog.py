# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The Settings dialog: for each recording destination, whether its server
answers, a button that turns recording on or off, the server's host and
port, and how each sensor's readings are getting on.
'''
import math
import time

from PySide6.QtCore import QPointF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (QColor, QFontMetricsF, QImage, QPainter,
                           QPalette)
from PySide6.QtWidgets import (QAbstractItemView, QDialog, QFormLayout,
                               QGroupBox, QHBoxLayout, QHeaderView, QLabel,
                               QLineEdit, QPushButton, QSizePolicy, QSpinBox,
                               QTableWidget, QTableWidgetItem, QVBoxLayout,
                               QWidget)

from .recorder import CHECKING
from .settings import DestinationSettings


REFRESH_MS = 1000

# How often the dialog checks that each server answers, while it's open.
CHECK_PERIOD_SECS = 2

# A sensor whose readings have waited this long without a write is stuck:
# longer than a server's write throttle plus PushQueue's 30 s retry.
STALL_SECS = 90

COLUMNS = ('Sensor', 'Waiting', 'Written', 'Last write')

# The connection status dot's colours, macOS's system green, red and grey,
# its diameter and the gap between it and its text.
CONNECTED_COLOR = QColor('#34c759')
ERROR_COLOR     = QColor('#ff3b30')
CHECKING_COLOR  = QColor('#8e8e93')
DOT_SIZE        = 10
DOT_SPACING     = 5


def age_text(last_push, now):
    if last_push is None:
        return 'never'
    return '%.0f s ago' % max(now - last_push, 0)


def stalled(st, now, since):
    '''
    Returns True if a sensor's readings have been waiting too long: some
    are queued and nothing has been written for STALL_SECS.  Before the
    first write, a sensor counts from since, the time recording was turned
    on (None if it's off).
    '''
    last = st.last_push if st.last_push is not None else since
    return st.queued > 0 and last is not None and now - last > STALL_SECS


def connection_status(result):
    '''
    Returns the dot's colour and the text for a ConnectionChecker's
    result(): green and "Connected" if the server answered, red and what
    went wrong if it didn't, grey while it's being checked.
    '''
    if result is None:
        return CONNECTED_COLOR, 'Connected'
    if result is CHECKING:
        return CHECKING_COLOR, 'Checking...'
    return ERROR_COLOR, result


def ink_center(font, text, scale):
    '''
    Returns how far below the top of a line in font the middle of text's
    ink lies, as drawn at scale device pixels per point: half-way between
    the top and bottom of its rows that are at least half covered.  The
    font's metrics (e.g. QFontMetricsF.tightBoundingRect()) can be half a
    point out from how a glyph is drawn at a given scale.
    '''
    fm  = QFontMetricsF(font)
    img = QImage(math.ceil(fm.horizontalAdvance(text) + 4) * scale,
                 math.ceil(fm.height() + 2) * scale,
                 QImage.Format.Format_ARGB32_Premultiplied)
    img.setDevicePixelRatio(scale)
    img.fill(Qt.GlobalColor.transparent)
    p = QPainter(img)
    p.setFont(font)
    p.setPen(Qt.GlobalColor.black)
    p.drawText(QPointF(2, fm.ascent()), text)
    p.end()
    rows = [y for y in range(img.height())
            if any(QColor.fromRgba(img.pixel(x, y)).alpha() >= 128
                   for x in range(img.width()))]
    if not rows:
        return fm.ascent() / 2
    return (rows[0] + rows[-1] + 1) / 2 / scale


class StatusDot(QWidget):
    '''
    A small filled circle, as in macOS's Wi-Fi settings, beside the first
    line of a label in font: as tall as that line, with the circle centred
    on the font's capital C, so that the tops and bottoms of the two line
    up.  The line's own centre is too high, as it leaves room for accents
    above and descenders below.
    '''
    def __init__(self, font, parent=None):
        super().__init__(parent)
        self.color   = CHECKING_COLOR
        self.font_   = font
        self.fm      = QFontMetricsF(font)
        self.centers = {}
        self.setSizePolicy(QSizePolicy.Policy.Fixed,
                           QSizePolicy.Policy.Fixed)

    def sizeHint(self):
        return QSize(DOT_SIZE, math.ceil(self.fm.height()))

    def center_y(self):
        '''
        Returns the height of the middle of a C in the label's font, as
        drawn at this widget's scale.
        '''
        scale = self.devicePixelRatioF()
        if scale not in self.centers:
            self.centers[scale] = ink_center(self.font_, 'C', scale)
        return self.centers[scale]

    def set_color(self, color):
        if color != self.color:
            self.color = color
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(self.color)
        p.drawEllipse(QPointF(DOT_SIZE / 2, self.center_y()), DOT_SIZE / 2,
                      DOT_SIZE / 2)
        p.end()


def summary(enabled, statuses, now, since):
    '''
    Returns a line describing a destination: whether it's on, and whether
    its readings are being written.  statuses maps each sensor's serial
    number to its SeriesStatus; since is when recording was turned on.
    '''
    stuck = [name for name, st in statuses.items()
             if stalled(st, now, since)]
    if stuck:
        return ("Not writing (%s): is the server running?"
                % ', '.join(sorted(stuck)))
    if not enabled:
        waiting = sum(st.queued for st in statuses.values())
        if waiting:
            return 'Off; still sending %u readings.' % waiting
        return 'Off.'
    if not statuses:
        return 'On; waiting for readings.'
    waiting = sum(st.queued for st in statuses.values())
    return 'On: %u sensor%s, %u reading%s waiting.' % (
        len(statuses), '' if len(statuses) == 1 else 's', waiting,
        '' if waiting == 1 else 's')


class DestinationBox(QGroupBox):
    '''
    One destination's controls.  changed is emitted with the destination's
    new DestinationSettings whenever the user changes them.  checker is the
    destination's ConnectionChecker.
    '''
    changed = Signal(object)

    def __init__(self, dest, ds, recorder, checker, parent=None):
        super().__init__(dest.title, parent)
        self.dest     = dest
        self.recorder = recorder
        self.checker  = checker
        self.since    = time.monotonic() if ds.enabled else None

        about = QLabel(dest.description)
        about.setWordWrap(True)

        # Whether the server answers, in macOS's secondary label colour:
        # the text colour at half opacity.
        self.connection = QLabel()
        self.connection.setWordWrap(True)
        self.connection.setAlignment(Qt.AlignmentFlag.AlignLeft |
                                     Qt.AlignmentFlag.AlignTop)
        self.dot        = StatusDot(self.connection.font())
        pal       = self.connection.palette()
        secondary = pal.color(QPalette.ColorRole.WindowText)
        secondary.setAlphaF(0.5)
        pal.setColor(QPalette.ColorRole.WindowText, secondary)
        self.connection.setPalette(pal)
        conn = QHBoxLayout()
        conn.setSpacing(DOT_SPACING)
        conn.addWidget(self.dot, 0, Qt.AlignmentFlag.AlignTop)
        conn.addWidget(self.connection, 1)

        # A plain button whose text says what it will do: a checkable one
        # is drawn highlighted while checked.  A dialog's push buttons are
        # also default buttons (drawn highlighted, pressed by Return) unless
        # told otherwise; this isn't.
        self.enabled = ds.enabled
        self.button  = QPushButton()
        self.button.setAutoDefault(False)
        self.button.clicked.connect(lambda: self._toggled(not self.enabled))
        self.status = QLabel()
        self.status.setWordWrap(True)
        top = QHBoxLayout()
        top.addWidget(self.button)
        top.addWidget(self.status, 1)

        self.host = QLineEdit(ds.host)
        self.host.editingFinished.connect(self._address_changed)
        self.port = QSpinBox()
        self.port.setRange(1, 65535)
        self.port.setValue(ds.port)
        self.port.editingFinished.connect(self._address_changed)
        form = QFormLayout()
        form.addRow('Host:', self.host)
        form.addRow('Port:', self.port)

        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(
            QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(
            QAbstractItemView.SelectionMode.NoSelection)
        self.table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.Stretch)

        layout = QVBoxLayout(self)
        layout.addWidget(about)
        layout.addLayout(conn)
        layout.addLayout(top)
        layout.addLayout(form)
        layout.addWidget(self.table)
        self._update_button()
        self.refresh()

    def settings(self):
        return DestinationSettings(self.enabled,
                                   self.host.text().strip(),
                                   self.port.value())

    def _toggled(self, enabled):
        self.enabled = enabled
        self.since   = time.monotonic() if enabled else None
        self.recorder.set_enabled(enabled)
        self._update_button()
        self.refresh()
        self.changed.emit(self.settings())

    def _address_changed(self):
        ds = self.settings()
        if not ds.host:
            self.host.setText(self.recorder.host)
            return
        if (ds.host, ds.port) == (self.recorder.host, self.recorder.port):
            return
        self.recorder.set_address(ds.host, ds.port)
        self.checker.start()
        self.refresh()
        self.changed.emit(ds)

    def _update_button(self):
        self.button.setText('Stop recording' if self.enabled
                            else 'Start recording')

    def check(self):
        '''
        Starts a connection check if none is running and the last one is
        more than CHECK_PERIOD_SECS old.
        '''
        age = self.checker.age()
        if not self.checker.running() and (age is None or
                                           age >= CHECK_PERIOD_SECS):
            self.checker.start()

    def refresh(self):
        color, text = connection_status(self.checker.result())
        self.dot.set_color(color)
        self.connection.setText(text)
        now      = time.monotonic()
        statuses = self.recorder.status()
        self.status.setText(summary(self.enabled, statuses, now,
                                    self.since))
        self.table.setRowCount(len(statuses))
        for row, name in enumerate(sorted(statuses)):
            st    = statuses[name]
            cells = (name, str(st.queued), str(st.pushed),
                     age_text(st.last_push, now))
            for col, text in enumerate(cells):
                item = QTableWidgetItem(text)
                if col:
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight |
                                          Qt.AlignmentFlag.AlignVCenter)
                self.table.setItem(row, col, item)


class SettingsDialog(QDialog):
    '''
    The Settings dialog, for the destinations in boxes: (Destination,
    DestinationSettings, Recorder, ConnectionChecker) tuples.  While it's
    shown, it checks that each destination's server answers.  changed is
    emitted with (Destination, DestinationSettings) when the user changes
    one.  It isn't modal, so it can stay open to watch the recording, and
    has no buttons of its own: it's closed like any window.
    '''
    changed = Signal(object, object)

    def __init__(self, boxes, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Settings')
        self.boxes = []
        layout     = QVBoxLayout(self)
        for dest, ds, rec, checker in boxes:
            box = DestinationBox(dest, ds, rec, checker)
            box.changed.connect(
                lambda ds, dest=dest: self.changed.emit(dest, ds))
            layout.addWidget(box)
            self.boxes.append(box)
        self.resize(560, 600)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)

    def refresh(self):
        for box in self.boxes:
            box.check()
            box.refresh()

    def showEvent(self, event):
        self.refresh()
        self.timer.start(REFRESH_MS)
        super().showEvent(event)

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)
