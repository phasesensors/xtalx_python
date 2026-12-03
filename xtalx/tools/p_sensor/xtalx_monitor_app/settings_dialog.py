# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The Settings dialog: for each recording destination, a button that turns
recording on or off, its server's host and port, and how each sensor's
readings are getting on.
'''
import time

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (QAbstractItemView, QDialog, QFormLayout,
                               QGroupBox, QHBoxLayout, QHeaderView, QLabel,
                               QLineEdit, QPushButton, QSpinBox, QTableWidget,
                               QTableWidgetItem, QVBoxLayout)

from .settings import DestinationSettings


REFRESH_MS = 1000

# A sensor whose readings have waited this long without a write is stuck:
# longer than a server's write throttle plus PushQueue's 30 s retry.
STALL_SECS = 90

COLUMNS = ('Sensor', 'Waiting', 'Written', 'Last write')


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
    new DestinationSettings whenever the user changes them.
    '''
    changed = Signal(object)

    def __init__(self, dest, ds, recorder, parent=None):
        super().__init__(dest.title, parent)
        self.dest     = dest
        self.recorder = recorder
        self.since    = time.monotonic() if ds.enabled else None

        about = QLabel(dest.description)
        about.setWordWrap(True)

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
        self.refresh()
        self.changed.emit(ds)

    def _update_button(self):
        self.button.setText('Stop recording' if self.enabled
                            else 'Start recording')

    def refresh(self):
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
    DestinationSettings, Recorder) triples.  changed is emitted with
    (Destination, DestinationSettings) when the user changes one.  It isn't
    modal, so it can stay open to watch the recording, and has no buttons
    of its own: it's closed like any window.
    '''
    changed = Signal(object, object)

    def __init__(self, boxes, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Settings')
        self.boxes = []
        layout     = QVBoxLayout(self)
        for dest, ds, rec in boxes:
            box = DestinationBox(dest, ds, rec)
            box.changed.connect(
                lambda ds, dest=dest: self.changed.emit(dest, ds))
            layout.addWidget(box)
            self.boxes.append(box)
        self.resize(560, 600)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)

    def refresh(self):
        for box in self.boxes:
            box.refresh()

    def showEvent(self, event):
        self.refresh()
        self.timer.start(REFRESH_MS)
        super().showEvent(event)

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)
