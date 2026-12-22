# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The Settings dialog: the memory limit for the sensors' readings; how long
to drop a sensor's readings for after it connects; and for each recording
destination, whether its server answers, a button that turns recording on
or off, and how each sensor's readings are getting on.
'''
import math
import time
from collections import Counter

from PySide6.QtCore import QPoint, QPointF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (QColor, QFontMetricsF, QImage, QPainter,
                           QPalette, QRegion)
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QDialog,
                               QGroupBox, QHBoxLayout, QHeaderView, QLabel,
                               QPushButton, QSizePolicy, QSlider, QStyle,
                               QStyleOptionSlider, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QWidget)

from . import tiers
from .recorder import CHECKING
from .settings import DISCARD_STEP_SECS, GB, MAX_DISCARD_SECS


REFRESH_MS = 1000

# How often the dialog checks that each server answers, while it's open.
CHECK_PERIOD_SECS = 2

# A sensor whose readings have waited this long without a write is stuck:
# longer than a server's write throttle plus PushQueue's 30 s retry.
STALL_SECS = 90

COLUMNS = ('Sensor', 'Waiting', 'Written', 'Last write')

# Each destination's table shows TABLE_ROWS sensors without scrolling.
# The destinations sit side by side, so that the dialog fits a 13-inch
# laptop's screen.
TABLE_ROWS   = 5
DIALOG_WIDTH = 960

# The connection status dot's colours, macOS's system green, red and grey,
# its diameter and the gap between it and its text.
CONNECTED_COLOR = QColor('#34c759')
ERROR_COLOR     = QColor('#ff3b30')
CHECKING_COLOR  = QColor('#8e8e93')
DOT_SIZE        = 10
DOT_SPACING     = 5


# The memory limit's slider: steps of MEMORY_STEP bytes, up to three
# quarters of physical memory (or NO_SIZE_MAX if that's unknown), with
# evenly spaced ticks at whole GB, at most MAX_TICKS of them.
MB          = 2**20
MEMORY_STEP = GB // 4
NO_SIZE_MAX = 32 * GB
MAX_TICKS   = 16

# The Memory and Filtering sections share the top of the dialog in these
# proportions.
MEMORY_STRETCH    = 2
FILTERING_STRETCH = 1


def set_secondary_color(widget):
    '''
    Draws widget's text in macOS's secondary label colour: the text colour
    at half opacity.
    '''
    pal   = widget.palette()
    color = pal.color(QPalette.ColorRole.WindowText)
    color.setAlphaF(0.5)
    pal.setColor(QPalette.ColorRole.WindowText, color)
    widget.setPalette(pal)


def secondary_label(text=''):
    '''
    Returns a word-wrapped label in macOS's secondary label colour.
    '''
    label = QLabel(text)
    label.setWordWrap(True)
    set_secondary_color(label)
    return label


def slider_max(physical):
    '''
    Returns the most the memory limit can be set to, in bytes, for a
    computer with physical bytes of memory (None if unknown): three
    quarters of it, in whole steps, leaving the rest for the system and
    the app itself.
    '''
    if physical is None:
        return NO_SIZE_MAX
    return max(GB, physical * 3 // 4 // MEMORY_STEP * MEMORY_STEP)


def tick_gb(max_bytes):
    '''
    Returns the gap between the slider's ticks, in whole GB: 1, 2, 4...,
    the smallest giving at most MAX_TICKS.
    '''
    gap = 1
    while max_bytes / GB / gap > MAX_TICKS:
        gap *= 2
    return gap


def size_text(nbytes):
    '''
    Returns a memory size: in MB below 1 GB, e.g. "256 M", else in GB, e.g.
    "2.25 GB".
    '''
    if nbytes < GB:
        return '%u M' % round(nbytes / MB)
    return '%g GB' % round(nbytes / GB, 2)


def duration_text(secs):
    '''
    Returns secs as a rough duration, e.g. "40 minutes" or "2.5 days".
    '''
    for unit, size, limit in (('second', 1, 120), ('minute', 60, 120),
                              ('hour', 3600, 48), ('day', 86400, 60),
                              ('month', 30.44 * 86400, 24)):
        n = secs / size
        if n < limit:
            break
    else:
        unit, n = 'year', secs / (365.25 * 86400)
    text = '%.1f' % n if n < 10 else '%.0f' % n
    if text.endswith('.0'):
        text = text[:-2]
    return '%s %s%s' % (text, unit, '' if text == '1' else 's')


def reach_text(points, nsensors, rate):
    '''
    Returns what a history of points points buys, for nsensors sensors
    taking rate readings a second: how far back full detail and the
    overview go.
    '''
    full, total = tiers.reach(points)
    who = ('one sensor' if nsensors <= 1 else '%u sensors' % nsensors)
    return ('With %s at about %g readings a second: full detail for the '
            'last %s, and an overview going back about %s.'
            % (who, round(rate, 1), duration_text(full / rate),
               duration_text(total / rate)))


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


class MemorySlider(QSlider):
    '''
    A horizontal slider that can tell where its groove is drawn.
    '''
    def __init__(self, parent=None):
        super().__init__(Qt.Orientation.Horizontal, parent)
        self.centers = {}

    def groove_center(self):
        '''
        Returns the height of the middle of the slider's groove, which its
        handle slides along, as drawn at this widget's scale.
        '''
        scale = self.devicePixelRatioF()
        key   = (scale, self.minimum(), self.maximum(), self.tickPosition(),
                 self.tickInterval(), self.width(), self.height())
        if key not in self.centers:
            self.centers[key] = self._measure_groove(scale)
        return self.centers[key]

    def _measure_groove(self, scale):
        '''
        Draws a slider like this one into an image at scale, and returns
        the middle of its groove: of the rows drawn in most of its columns.
        A few columns also hold a tick mark or the handle.  macOS's style
        says the groove is the whole widget, but draws it higher, leaving
        room for the ticks below it.
        '''
        probe = QSlider(self.orientation())
        probe.setRange(self.minimum(), self.maximum())
        probe.setValue(self.minimum())
        probe.setTickPosition(self.tickPosition())
        probe.setTickInterval(self.tickInterval())
        probe.resize(self.size())
        img = QImage(max(1, round(self.width() * scale)),
                     max(1, round(self.height() * scale)),
                     QImage.Format.Format_ARGB32_Premultiplied)
        img.setDevicePixelRatio(scale)
        img.fill(Qt.GlobalColor.transparent)
        probe.render(img, QPoint(), QRegion(),
                     QWidget.RenderFlag.DrawChildren)
        spans = Counter()
        for x in range(img.width()):
            rows = [y for y in range(img.height())
                    if QColor.fromRgba(img.pixel(x, y)).alpha()]
            if rows:
                spans[rows[0], rows[-1]] += 1
        if not spans:
            opt = QStyleOptionSlider()
            self.initStyleOption(opt)
            r = self.style().subControlRect(
                QStyle.ComplexControl.CC_Slider, opt,
                QStyle.SubControl.SC_SliderGroove, self)
            return r.top() + r.height() / 2
        (first, last), _ = spans.most_common(1)[0]
        return (first + last + 1) / 2 / scale


class SliderEndLabel(QWidget):
    '''
    A label at one end of a MemorySlider, in the secondary label colour,
    drawn with the middle of its ink (capitals and digits) level with the
    middle of the slider's groove.  A QLabel centres its whole line instead,
    which leaves room for descenders and so sits lower.
    '''
    def __init__(self, text, slider, parent=None):
        super().__init__(parent)
        self._text   = text
        self.slider  = slider
        self.fm      = QFontMetricsF(self.font())
        self.centers = {}
        set_secondary_color(self)
        self.setSizePolicy(QSizePolicy.Policy.Fixed,
                           QSizePolicy.Policy.Fixed)

    def text(self):
        return self._text

    def sizeHint(self):
        return QSize(math.ceil(self.fm.horizontalAdvance(self._text)),
                     max(self.slider.sizeHint().height(),
                         math.ceil(self.fm.height())))

    def ink_center(self):
        scale = self.devicePixelRatioF()
        if scale not in self.centers:
            self.centers[scale] = ink_center(self.font(), self._text,
                                             scale)
        return self.centers[scale]

    def paintEvent(self, _event):
        groove = self.mapFromGlobal(self.slider.mapToGlobal(
            QPointF(0, self.slider.groove_center()))).y()
        top = groove - self.ink_center()
        p = QPainter(self)
        p.setPen(self.palette().color(QPalette.ColorRole.WindowText))
        p.drawText(QPointF(0, top + self.fm.ascent()), self._text)
        p.end()


def rows_height(table, rows):
    '''
    Returns the height table needs to show its header and rows rows.
    '''
    return (table.horizontalHeader().sizeHint().height() +
            rows * table.verticalHeader().defaultSectionSize() +
            2 * table.frameWidth())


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
    One destination's controls.  changed is emitted with whether recording
    there is on whenever the user turns it on or off.  checker is the
    destination's ConnectionChecker.
    '''
    changed = Signal(bool)

    def __init__(self, dest, enabled, recorder, checker, parent=None):
        super().__init__(dest.title, parent)
        self.dest     = dest
        self.recorder = recorder
        self.checker  = checker
        self.since    = time.monotonic() if enabled else None

        self.about = QLabel(dest.description)
        self.about.setWordWrap(True)
        self.about.setAlignment(Qt.AlignmentFlag.AlignLeft |
                                Qt.AlignmentFlag.AlignTop)

        # Whether the server answers.
        self.connection = secondary_label()
        self.connection.setAlignment(Qt.AlignmentFlag.AlignLeft |
                                     Qt.AlignmentFlag.AlignTop)
        self.dot        = StatusDot(self.connection.font())
        conn = QHBoxLayout()
        conn.setSpacing(DOT_SPACING)
        conn.addWidget(self.dot, 0, Qt.AlignmentFlag.AlignTop)
        conn.addWidget(self.connection, 1)

        # A plain button whose text says what it will do: a checkable one
        # is drawn highlighted while checked.  A dialog's push buttons are
        # also default buttons (drawn highlighted, pressed by Return) unless
        # told otherwise; this isn't.
        self.enabled = enabled
        self.button  = QPushButton()
        self.button.setAutoDefault(False)
        self.button.clicked.connect(lambda: self._toggled(not self.enabled))
        self.status = QLabel()
        self.status.setWordWrap(True)
        top = QHBoxLayout()
        top.addWidget(self.button)
        top.addWidget(self.status, 1)

        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(
            QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.setSelectionMode(
            QAbstractItemView.SelectionMode.NoSelection)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        # Never so narrow that a heading is cut off.
        self.table.setMinimumWidth(
            len(COLUMNS) * max(header.sectionSizeHint(i)
                               for i in range(len(COLUMNS))) +
            2 * self.table.frameWidth())

        layout = QVBoxLayout(self)
        layout.addWidget(self.about)
        layout.addLayout(conn)
        layout.addLayout(top)
        layout.addWidget(self.table)
        self._update_button()
        self.refresh()

    def _toggled(self, enabled):
        self.enabled = enabled
        self.since   = time.monotonic() if enabled else None
        self.recorder.set_enabled(enabled)
        self._update_button()
        self.refresh()
        self.changed.emit(enabled)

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


class MemoryBox(QGroupBox):
    '''
    The memory limit for the sensors' readings, set with a slider from
    MEMORY_STEP to max_bytes in MEMORY_STEP steps, as in macOS's own
    settings: its name and value on the left, the slider and its ends on
    the right, and what the limit buys below.  A new limit is given to
    monitor when the slider is let go (or moved by keyboard), since
    lowering it thins readings for good; changed is then emitted with it,
    in bytes.  With --history-limit the limit doesn't apply, and the
    slider is disabled.
    '''
    changed = Signal(object)

    def __init__(self, monitor, max_bytes, parent=None):
        super().__init__('Memory', parent)
        self.monitor   = monitor
        self.max_bytes = max(max_bytes, monitor.memory_limit or 0)
        self.proposed  = None

        about = QLabel(
            "The plots keep each sensor's readings in memory, sharing this "
            'limit equally.  To stay within it, older readings are thinned, '
            'and the oldest dropped.  Lowering it thins readings at once, '
            "and raising it again won't bring them back.")
        about.setWordWrap(True)

        name       = QLabel('Limit for readings')
        self.value = secondary_label()
        left = QVBoxLayout()
        left.setSpacing(2)
        left.addWidget(name)
        left.addWidget(self.value)

        # The scale runs from 0 to a whole number of tick gaps, so that the
        # ticks fall on whole GB (macOS spreads them evenly from end to
        # end), but the handle stops at one step and at max_bytes, the top
        # step.  The end labels give those stops.
        gap         = tick_gb(self.max_bytes) * GB // MEMORY_STEP
        self.top    = -(-self.max_bytes // MEMORY_STEP)
        self.slider = MemorySlider()
        self.slider.setRange(0, -(-self.top // gap) * gap)
        self.slider.setSingleStep(1)
        self.slider.setPageStep(GB // MEMORY_STEP)
        self.slider.setTickPosition(QSlider.TickPosition.TicksBelow)
        self.slider.setTickInterval(gap)
        self.slider.setMinimumWidth(260)
        limit = monitor.memory_limit
        self.slider.setValue(self.top if limit is None else
                             self._clamp(round(limit / MEMORY_STEP)))
        self.slider.valueChanged.connect(self._value_changed)
        self.slider.sliderReleased.connect(self._apply)
        self.ends = (SliderEndLabel(size_text(MEMORY_STEP), self.slider),
                     SliderEndLabel(size_text(self.top * MEMORY_STEP),
                                    self.slider))
        right = QHBoxLayout()
        right.addWidget(self.ends[0])
        right.addWidget(self.slider, 1)
        right.addWidget(self.ends[1])

        # Keep the name clear of the slider by about the width of "0 GB".
        row = QHBoxLayout()
        row.addLayout(left)
        row.addSpacing(round(QFontMetricsF(self.font()).horizontalAdvance(
            '0 GB')))
        row.addLayout(right, 1)

        self.reach = secondary_label()

        layout = QVBoxLayout(self)
        layout.addWidget(about)
        layout.addLayout(row)
        layout.addWidget(self.reach)
        # Beside the Filtering section, which may be taller.
        layout.addStretch(1)

        if monitor.history_limit is not None:
            self.slider.setEnabled(False)
        self.refresh()

    def limit(self):
        '''
        Returns the limit shown: the slider's while it's being moved, else
        the monitor's.
        '''
        if self.proposed is not None:
            return self.proposed
        return self.monitor.memory_limit

    def _clamp(self, value):
        return min(max(value, 1), self.top)

    def _value_changed(self, value):
        if self._clamp(value) != value:
            self.slider.setValue(self._clamp(value))
            return
        self.proposed = value * MEMORY_STEP
        if not self.slider.isSliderDown():
            self._apply()
        else:
            self.refresh()

    def _apply(self):
        limit         = self.slider.value() * MEMORY_STEP
        self.proposed = None
        if limit != self.monitor.memory_limit:
            self.monitor.set_memory_limit(limit)
            self.changed.emit(limit)
        self.refresh()

    def refresh(self):
        m = self.monitor
        if m.history_limit is not None:
            self.value.setText('%u points per sensor, set by '
                               '--history-limit' % m.history_limit)
            points = m.history_limit
        else:
            limit = self.limit()
            if limit is None:
                self.value.setText('No limit')
                self.reach.setText('')
                return
            self.value.setText(size_text(limit))
            points = m.share(limit)
        self.reach.setText(reach_text(points, len(m.entries),
                                      m.reading_rate()))


def discard_text(secs):
    '''
    Returns how long readings are dropped for after a sensor connects, e.g.
    "2.0 seconds", or "Off" for none.
    '''
    return 'Off' if secs <= 0 else '%.1f seconds' % secs


class FilterBox(QGroupBox):
    '''
    How long to drop each sensor's readings for after it connects, while
    its crystals start oscillating: from 0 to MAX_DISCARD_SECS, set with a
    slider in steps of DISCARD_STEP_SECS, with ticks every second.  The
    time is given to monitor when the slider is let go (or moved by
    keyboard), and changed is then emitted with it, in seconds.  It applies
    from each sensor's next connection.

    A check box below says whether to drop the values that depend on an
    oscillator for as long after the user switches it on, on a sensor that
    allows that; it is given to monitor, and osc_changed emitted with it,
    when it is clicked.  It has no effect, and is disabled, when the time
    is 0.
    '''
    changed     = Signal(float)
    osc_changed = Signal(bool)

    def __init__(self, monitor, parent=None):
        super().__init__('Filtering', parent)
        self.monitor = monitor

        about = QLabel(
            'Each time a sensor connects, its readings are dropped for this '
            'long, while its crystals start oscillating.')
        about.setWordWrap(True)

        name       = QLabel('Discard after connecting')
        self.value = secondary_label()

        steps       = round(MAX_DISCARD_SECS / DISCARD_STEP_SECS)
        per_second  = round(1 / DISCARD_STEP_SECS)
        self.slider = MemorySlider()
        self.slider.setRange(0, steps)
        self.slider.setSingleStep(1)
        self.slider.setPageStep(per_second)
        self.slider.setTickPosition(QSlider.TickPosition.TicksBelow)
        self.slider.setTickInterval(per_second)
        self.slider.setValue(round(monitor.discard_secs / DISCARD_STEP_SECS))
        self.slider.valueChanged.connect(self._value_changed)
        self.slider.sliderReleased.connect(self._apply)
        self.ends = (SliderEndLabel('0 s', self.slider),
                     SliderEndLabel('%g s' % MAX_DISCARD_SECS, self.slider))
        row = QHBoxLayout()
        row.addWidget(self.ends[0])
        row.addWidget(self.slider, 1)
        row.addWidget(self.ends[1])

        layout = QVBoxLayout(self)
        title = QHBoxLayout()
        title.addWidget(name, 1)
        title.addWidget(self.value)

        self.osc = QCheckBox('Discard when enabling oscillator power')
        self.osc.setToolTip(
            "When you switch on a sensor's oscillator, also drop the values "
            'that depend on it for this long, while it starts.')
        self.osc.setChecked(monitor.discard_osc)
        self.osc.clicked.connect(self._osc_clicked)

        layout.addWidget(about)
        layout.addLayout(title)
        layout.addLayout(row)
        layout.addWidget(self.osc)
        layout.addStretch(1)
        self._show(monitor.discard_secs)

    def secs(self):
        '''
        Returns the time the slider is set to, in seconds.
        '''
        return round(self.slider.value() * DISCARD_STEP_SECS, 6)

    def _show(self, secs):
        self.value.setText(discard_text(secs))
        self.osc.setEnabled(secs > 0)

    def _value_changed(self, _value):
        if self.slider.isSliderDown():
            self._show(self.secs())
        else:
            self._apply()

    def _apply(self):
        secs = self.secs()
        self._show(secs)
        if secs != self.monitor.discard_secs:
            self.monitor.set_discard_secs(secs)
            self.changed.emit(secs)

    def _osc_clicked(self, checked):
        self.monitor.set_discard_osc(checked)
        self.osc_changed.emit(checked)


class SettingsDialog(QDialog):
    '''
    The Settings dialog, for the destinations in boxes: (Destination,
    enabled, Recorder, ConnectionChecker) tuples, and, if
    memory is given, a (Monitor, max_bytes) pair for the MemoryBox, and if
    filtering is given, the Monitor for the FilterBox beside it.  While
    it's shown, it checks that each destination's server answers.  changed
    is emitted with (Destination, enabled) when the user turns one on or
    off, memory_changed with the new memory limit, in bytes,
    discard_changed with the new time to drop readings for, in seconds, and
    discard_osc_changed with whether to when an oscillator is switched on.
    It isn't modal, so it can stay open to watch the recording, and has no
    buttons of its own: it's closed like any window.
    '''
    changed             = Signal(object, object)
    memory_changed      = Signal(object)
    discard_changed     = Signal(float)
    discard_osc_changed = Signal(bool)

    def __init__(self, boxes, memory=None, filtering=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle('Settings')
        self.boxes     = []
        self.memory    = None
        self.filtering = None
        layout         = QVBoxLayout(self)
        top            = QHBoxLayout()
        if memory is not None:
            self.memory = MemoryBox(*memory)
            self.memory.changed.connect(self.memory_changed)
            top.addWidget(self.memory, MEMORY_STRETCH)
        if filtering is not None:
            self.filtering = FilterBox(filtering)
            self.filtering.changed.connect(self.discard_changed)
            self.filtering.osc_changed.connect(self.discard_osc_changed)
            top.addWidget(self.filtering, FILTERING_STRETCH)
        layout.addLayout(top)
        row = QHBoxLayout()
        for dest, enabled, rec, checker in boxes:
            box = DestinationBox(dest, enabled, rec, checker)
            box.changed.connect(
                lambda enabled, dest=dest: self.changed.emit(dest, enabled))
            box.table.setMinimumHeight(rows_height(box.table, TABLE_ROWS))
            row.addWidget(box, 1)
            self.boxes.append(box)
        layout.addLayout(row, 1)
        self.resize(DIALOG_WIDTH, self.sizeHint().height())

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)

    def refresh(self):
        for box in self.boxes:
            box.check()
            box.refresh()
        if self.memory is not None:
            self.memory.refresh()

    def _align_boxes(self):
        '''
        Gives the destinations' descriptions the same height, that of the
        one that wraps onto the most lines, so that the rest of the side by
        side boxes line up.  Then keeps the dialog tall enough for it all
        at its width: narrower, the text wraps onto more lines, and Qt's
        own minimum would lag a resize behind.  A QLabel's heightForWidth()
        is at least its minimum height, so that's cleared first.
        '''
        for box in self.boxes:
            box.about.setMinimumHeight(0)
        height = max(box.about.heightForWidth(box.about.width())
                     for box in self.boxes)
        for box in self.boxes:
            box.about.setMinimumHeight(height)
        layout = self.layout()
        layout.activate()
        self.setMinimumHeight(
            layout.totalMinimumHeightForWidth(self.width()))

    def showEvent(self, event):
        self.refresh()
        self.timer.start(REFRESH_MS)
        super().showEvent(event)
        self._align_boxes()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.boxes:
            # Again once the boxes have been laid out at the new width: the
            # descriptions may still have their old widths now.
            self._align_boxes()
            QTimer.singleShot(0, self, self._align_boxes)

    def hideEvent(self, event):
        self.timer.stop()
        super().hideEvent(event)
