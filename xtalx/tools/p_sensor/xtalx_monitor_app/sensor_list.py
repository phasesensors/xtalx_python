# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The sidebar's list of sensors, with a "show all" checkbox above it that
stays in view and '+'/'-' buttons below it.  Each row shows the sensor's
latest pressure on its right, under the header's "PSI".  When the list is
too narrow for the names beside the pressures, it shows short names
instead (see short_names()).
'''
import math
import re

from PySide6.QtCore import (QEvent, QPoint, QRect, QSignalBlocker, QSize,
                            Qt, Signal)
from PySide6.QtGui import (QColor, QFont, QFontMetricsF, QIcon, QPainter,
                           QPalette, QPixmap, QRegion)
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QCheckBox,
                               QHBoxLayout, QLabel, QListWidget,
                               QListWidgetItem, QStyle, QStyledItemDelegate,
                               QStyleOptionButton, QStyleOptionViewItem,
                               QToolButton, QToolTip, QVBoxLayout, QWidget)

from . import model


SWATCH_SIZE       = 12
ENTRY_ROLE        = Qt.ItemDataRole.UserRole
DISCONNECTED_ROLE = Qt.ItemDataRole.UserRole + 1
PRESSURE_ROLE     = Qt.ItemDataRole.UserRole + 2
SHORT_NAME_ROLE   = Qt.ItemDataRole.UserRole + 3

# The least space between a row's name and its pressure, in pixels.
PRESSURE_GAP = 12

# The widest sensor name expected: an XHTISS's serial number, in the digit
# that is the widest in macOS's system font, for its hardware revision too.
WIDEST_NAME = 'XHTISS-4-1444444'

# How many of the low-order digits of a sensor's number its short name
# keeps, at least.
SHORT_DIGITS = 3

# How much of the highlight colour a selected disconnected sensor's row
# gets, blended into the list's background.
LIGHT_HIGHLIGHT = 0.3

# The palette colours a row's cached pixmap depends on (see
# QuickCheckDelegate.row_pixmap()).
ROW_COLOR_ROLES = (
    QPalette.ColorRole.Base,
    QPalette.ColorRole.AlternateBase,
    QPalette.ColorRole.Text,
    QPalette.ColorRole.Highlight,
    QPalette.ColorRole.HighlightedText,
    QPalette.ColorRole.Accent,
    QPalette.ColorRole.Window,
    QPalette.ColorRole.WindowText,
    QPalette.ColorRole.Button,
    QPalette.ColorRole.ButtonText,
)

CHECK_STATES = {
    model.SHOW_NONE: Qt.CheckState.Unchecked,
    model.SHOW_SOME: Qt.CheckState.PartiallyChecked,
    model.SHOW_ALL:  Qt.CheckState.Checked,
}
SHOW_STATES = {v: k for k, v in CHECK_STATES.items()}


def blend(a, b, f):
    '''
    Returns the colour f of the way from b to a.
    '''
    return QColor.fromRgbF(*(a.getRgbF()[i] * f + b.getRgbF()[i] * (1 - f)
                             for i in range(3)))


def short_names(names):
    '''
    Returns a dict giving each of names, the sensors' names, a short form:
    the last SHORT_DIGITS digits of the number it ends with (the whole
    number if it is shorter), as users call sensors by their low-order
    digits.  "XHTISS-2-1000516" becomes "516", "XTI-7-1000035" "035" and
    "FAKE-3" "3".  Short names that would be the same get more digits until
    they differ, and a name that doesn't end in a number, or whose whole
    number is the same as another's, stays whole.  (Sensors of different
    kinds may have the same name.)
    '''
    numbers = {}
    digits  = {}
    for name in names:
        m = re.search(r'\d+$', name)
        if m:
            numbers[name] = m.group()
            digits[name]  = min(SHORT_DIGITS, len(m.group()))

    def short(name):
        if name not in digits:
            return name
        return numbers[name][-digits[name]:]

    while True:
        groups = {}
        for name in names:
            groups.setdefault(short(name), []).append(name)
        clashes = {n for g in groups.values() if len(g) > 1 for n in g
                   if n in digits}
        if not clashes:
            return {name: short(name) for name in names}
        for name in clashes:
            if digits[name] < len(numbers[name]):
                digits[name] += 1
            else:
                del digits[name]


def format_pressure(psi):
    '''
    Returns the text for a sensor's latest pressure, psi: nothing if it is
    None (no reading yet), a dash if it is NaN (out of range), else to 4
    decimal places.  The unit, PSI, is in the list's header.
    '''
    if psi is None:
        return ''
    if math.isnan(psi):
        return '\N{EN DASH}'
    return '%.4f' % psi


# The widest pressure expected, from a 30000 PSI sensor.
WIDEST_PRESSURE = format_pressure(29999.9999)


def text_width(font, text):
    '''
    Returns the width of text in font, rounded up to whole pixels, so that
    text in that width is never elided.
    '''
    return math.ceil(QFontMetricsF(font).horizontalAdvance(text))


def pressure_font(font):
    '''
    Returns font with tabular figures, so that digits keep their place as
    the pressure changes.
    '''
    f = QFont(font)
    f.setFeature(QFont.Tag('tnum'), 1)
    return f


def swatch_icon(color):
    '''
    Returns a square icon filled with color, an (r, g, b, a) tuple of
    floats.
    '''
    pm = QPixmap(SWATCH_SIZE, SWATCH_SIZE)
    pm.fill(QColor.fromRgbF(*color))
    return QIcon(pm)


class ShowAllCheckBox(QCheckBox):
    '''
    A tristate checkbox the user can only check or uncheck: clicking it
    when checked or partially checked unchecks it, and clicking it when
    unchecked checks it.  The partial state is set by the program.
    '''
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setTristate(True)

    def nextCheckState(self):
        state = SHOW_STATES[self.checkState()]
        self.setCheckState(Qt.CheckState.Checked
                           if model.show_all_target(state) else
                           Qt.CheckState.Unchecked)

    def indicator_center_x(self):
        '''
        Returns the x coordinate of the middle of the check box's indicator,
        relative to the widget.
        '''
        opt = QStyleOptionButton()
        self.initStyleOption(opt)
        r = self.style().subElementRect(QStyle.SubElement.SE_CheckBoxIndicator,
                                        opt, self)
        return r.x() + r.width() / 2


class QuickCheckDelegate(QStyledItemDelegate):
    '''
    An item delegate whose check boxes take quick clicks.  Qt delivers a
    second click within the double-click interval (half a second on macOS)
    as a double-click, which the standard delegate swallows, so a quick
    second click on a check box would be lost.  This one toggles it.

    It also keeps a disconnected sensor's name grey when it's selected:
    the style draws a selected row's text in the highlighted text colour
    (white on the accent colour, on macOS), whatever the item's own colour.
    The row gets a light tint of the highlight instead, as macOS uses for
    selected text, and the grey text.

    It draws each row's pressure, right-aligned in the row's text area,
    in the colour of its name.  The name is elided to leave room for it;
    only once the name has no room left does the pressure go too, as it
    is what the user is reading.

    Rows narrower than full_width show their short names (SHORT_NAME_ROLE)
    instead.  It is the width the widest name needs beside the widest
    pressure, so that every row switches at once, whatever its name and
    pressure, and names don't switch back and forth as pressures change.
    A row whose name is short or elided gives it in full as its tooltip.

    The style's part of each row (its background, check box, swatch and
    name) is drawn once and kept as a pixmap, which is drawn again until
    something it shows changes; only the pressure is drawn each time.  On
    macOS the style draws check boxes with AppKit, which is slow, and rows
    repaint whenever their pressures change.
    '''
    def __init__(self, parent=None):
        super().__init__(parent)
        self.full_width  = 0
        # Each row's (key, pixmap), by row number; see row_pixmap().
        self.row_pixmaps = {}

    def initStyleOption(self, option, index):
        super().initStyleOption(option, index)
        if not index.data(DISCONNECTED_ROLE):
            return
        # The grey the palette has now, which dark mode changes, for the
        # name and pressure in every state.
        pal  = option.palette
        grey = pal.color(QPalette.ColorGroup.Disabled,
                         QPalette.ColorRole.Text)
        pal.setColor(QPalette.ColorRole.Text, grey)
        pal.setColor(QPalette.ColorGroup.Active, QPalette.ColorRole.Highlight,
                     blend(pal.color(QPalette.ColorGroup.Active,
                                     QPalette.ColorRole.Highlight),
                           pal.color(QPalette.ColorGroup.Active,
                                     QPalette.ColorRole.Base),
                           LIGHT_HIGHLIGHT))
        # Grey text in every state, including the inactive one (a grey
        # highlight when the window isn't in front).
        for group in (QPalette.ColorGroup.Active,
                      QPalette.ColorGroup.Inactive):
            pal.setColor(group, QPalette.ColorRole.HighlightedText, grey)
        option.palette = pal

    @staticmethod
    def _style(option):
        widget = option.widget
        return widget.style() if widget else QApplication.style()

    def text_rect(self, option):
        '''
        Returns the rectangle the style draws a row's text in, inside its
        margins, for the style option option.
        '''
        style  = self._style(option)
        margin = style.pixelMetric(QStyle.PixelMetric.PM_FocusFrameHMargin,
                                   None, option.widget) + 1
        return style.subElementRect(
            QStyle.SubElement.SE_ItemViewItemText, option,
            option.widget).adjusted(margin, 0, -margin, 0)

    def row_layout(self, option, value=None):
        '''
        Returns (name, pressure, rect) for a row whose style option,
        option, has been initialised by initStyleOption(): the name to draw,
        elided if needed, and the pressure to draw in rect, right-aligned,
        or None if there is no room for it (or no pressure).  The pressure
        is the row's own, or the text value if given.
        '''
        index  = option.index
        short  = option.rect.width() < self.full_width
        name   = index.data(SHORT_NAME_ROLE if short else
                            Qt.ItemDataRole.DisplayRole) or ''
        if value is None:
            value = index.data(PRESSURE_ROLE)
        rect   = self.text_rect(option)
        room   = rect.width()
        if value:
            vw = text_width(pressure_font(option.font), value)
            if vw <= room:
                room -= vw + PRESSURE_GAP
            else:
                value = None
        else:
            value = None
        name = option.fontMetrics.elidedText(name, Qt.TextElideMode.ElideRight,
                                             max(room, 0))
        return name, value, rect

    def row_tooltip(self, option):
        '''
        Returns the tooltip for a row whose style option, option, has been
        initialised by initStyleOption(), if it shows its name short or
        elided: the name in full, above the row's own tooltip if it has
        one.  Returns None if the row shows its name in full.
        '''
        index = option.index
        name  = index.data(Qt.ItemDataRole.DisplayRole) or ''
        if self.row_layout(option)[0] == name:
            return None
        tip = index.data(Qt.ItemDataRole.ToolTipRole)
        return '%s\n%s' % (name, tip) if tip else name

    def helpEvent(self, event, view, option, index):
        if event.type() == QEvent.Type.ToolTip:
            opt = QStyleOptionViewItem(option)
            self.initStyleOption(opt, index)
            tip = self.row_tooltip(opt)
            if tip is not None:
                QToolTip.showText(event.globalPos(), tip, view)
                return True
        return super().helpEvent(event, view, option, index)

    def sizeHint(self, option, index):
        # Names are elided to fit, so rows never need a horizontal scroll.
        size = super().sizeHint(option, index)
        size.setWidth(0)
        return size

    @staticmethod
    def _color_group(option):
        '''
        Returns the palette's colour group the style draws a row in, for
        the style option option.
        '''
        S = QStyle.StateFlag
        if not option.state & S.State_Enabled:
            return QPalette.ColorGroup.Disabled
        if option.state & S.State_Active:
            return QPalette.ColorGroup.Active
        return QPalette.ColorGroup.Inactive

    def row_pixmap(self, painter, option):
        '''
        Returns a pixmap of the row whose style option is option, as the
        style draws it on the list's background, at the device pixel ratio
        of painter's device.  It is kept for the row and returned again
        while everything it depends on stays the same: the row's size, its
        state and text, the palette's colours (which change with dark mode
        and the accent colour) and the device pixel ratio.
        '''
        vp    = option.widget.viewport()
        bg    = vp.palette().color(vp.backgroundRole())
        # The device painted on, which painter.device() isn't when a
        # widget is rendered elsewhere, as by QWidget.render().
        dpr   = painter.paintEngine().paintDevice().devicePixelRatio()
        pal   = option.palette
        group = self._color_group(option)
        style = self._style(option)
        key   = (option.rect.width(), option.rect.height(), dpr,
                 option.state, option.features, option.checkState,
                 option.text, option.icon.cacheKey(),
                 option.decorationSize.toTuple(), option.font.key(),
                 bg.rgba(), id(style), QApplication.styleHints().colorScheme(),
                 tuple(pal.color(group, r).rgba() for r in ROW_COLOR_ROLES))
        row    = option.index.row()
        cached = self.row_pixmaps.get(row)
        if cached is not None and cached[0] == key:
            return cached[1]

        size = option.rect.size()
        pm   = QPixmap(round(size.width() * dpr), round(size.height() * dpr))
        pm.setDevicePixelRatio(dpr)
        pm.fill(bg)
        opt      = QStyleOptionViewItem(option)
        opt.rect = QRect(QPoint(0, 0), size)
        p        = QPainter(pm)
        style.drawControl(QStyle.ControlElement.CE_ItemViewItem, opt, p,
                          opt.widget)
        p.end()
        self.row_pixmaps[row] = (key, pm)
        return pm

    def paint(self, painter, option, index):
        opt = QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        name, value, rect = self.row_layout(opt)
        opt.text = name
        painter.drawPixmap(opt.rect.topLeft(), self.row_pixmap(painter, opt))
        if value is None:
            return

        # The colour the style draws the name in.
        group = self._color_group(opt)
        role  = (QPalette.ColorRole.HighlightedText
                 if opt.state & QStyle.StateFlag.State_Selected else
                 QPalette.ColorRole.Text)
        painter.save()
        painter.setPen(opt.palette.color(group, role))
        painter.setFont(pressure_font(opt.font))
        painter.drawText(rect, Qt.AlignmentFlag.AlignRight |
                         Qt.AlignmentFlag.AlignVCenter, value)
        painter.restore()

    def editorEvent(self, event, item_model, option, index):
        if (event.type() == QEvent.Type.MouseButtonDblClick and
                event.button() == Qt.MouseButton.LeftButton and
                index.flags() & Qt.ItemFlag.ItemIsUserCheckable):
            opt = QStyleOptionViewItem(option)
            self.initStyleOption(opt, index)
            widget = option.widget
            style  = widget.style() if widget else QApplication.style()
            r = style.subElementRect(
                QStyle.SubElement.SE_ItemViewItemCheckIndicator, opt, widget)
            if r.contains(event.position().toPoint()):
                state = Qt.CheckState(index.data(
                    Qt.ItemDataRole.CheckStateRole))
                new = (Qt.CheckState.Unchecked
                       if state == Qt.CheckState.Checked else
                       Qt.CheckState.Checked)
                item_model.setData(index, new,
                                   Qt.ItemDataRole.CheckStateRole)
                return True
        return super().editorEvent(event, item_model, option, index)


class HeaderLabel(QLabel):
    '''
    The header's text, which toggles the "show all" checkbox when clicked,
    as a checkbox's own text would.
    '''
    def __init__(self, text, check_box):
        super().__init__(text)
        self.check_box = check_box

    def mousePressEvent(self, event):
        if event.button() == Qt.MouseButton.LeftButton:
            self.check_box.click()


class SensorListPanel(QWidget):
    '''
    The list of sensors, with a "show all" checkbox above it and buttons
    below it: '-', and '+' unless can_add is False.
    '''
    visibility_changed = Signal(object, bool)
    selection_changed  = Signal()
    plus_clicked       = Signal()
    minus_clicked      = Signal()

    def __init__(self, parent=None, can_add=True):
        super().__init__(parent)
        self.items = {}
        # The pressures changed since repaint_pressures(), in the list's
        # viewport.
        self.pressure_region = QRegion()

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        # The header sits outside the list, so it never scrolls away.
        # _align_header() places its checkbox over the rows' checkboxes, its
        # text over the rows' colour swatches and the pressures' unit over
        # the pressures.
        self.header   = QWidget()
        self.show_all = ShowAllCheckBox(self.header)
        self.show_all.setToolTip('Show or hide all sensors')
        self.show_all.clicked.connect(self._show_all_clicked)
        self.header_label = HeaderLabel('Sensors', self.show_all)
        self.header_label.setParent(self.header)
        self.unit_label = QLabel('PSI', self.header)
        self.header.setFixedHeight(
            max(self.show_all.sizeHint().height(),
                self.header_label.sizeHint().height()) + 8)
        layout.addWidget(self.header)

        self.list = QListWidget()
        self.list.setItemDelegate(QuickCheckDelegate(self.list))
        # A fixed icon size makes _row_option() match the real rows.
        self.list.setIconSize(QSize(SWATCH_SIZE, SWATCH_SIZE))
        self.list.setHorizontalScrollBarPolicy(
            Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.list.setSelectionMode(
            QAbstractItemView.SelectionMode.SingleSelection)
        self.list.itemChanged.connect(self._item_changed)
        self.list.itemSelectionChanged.connect(self.selection_changed)
        # A scroll bar that appears or goes resizes only the viewport.
        self.list.viewport().installEventFilter(self)
        layout.addWidget(self.list, 1)

        buttons = QHBoxLayout()
        buttons.setContentsMargins(0, 4, 0, 0)
        buttons.setSpacing(2)
        self.plus = None
        if can_add:
            self.plus = QToolButton()
            self.plus.setText('+')
            self.plus.clicked.connect(self.plus_clicked)
            buttons.addWidget(self.plus)
        self.minus = QToolButton()
        self.minus.setText('−')
        self.minus.clicked.connect(self.minus_clicked)
        buttons.addWidget(self.minus)
        buttons.addStretch(1)
        layout.addLayout(buttons)

        self._update_show_all()

    def _row_option(self):
        '''
        Returns the style option the list draws its first row with, in
        viewport coordinates.  If the list is empty, as it is until a real
        sensor appears when there are no fake ones, returns the option for a
        row like the ones add_entry() adds, at the top of the list.
        '''
        opt = QStyleOptionViewItem()
        self.list.initViewItemOption(opt)
        if self.list.count():
            idx      = self.list.model().index(0, 0)
            opt.rect = self.list.visualRect(idx)
            self.list.itemDelegate().initStyleOption(opt, idx)
            return opt

        F = QStyleOptionViewItem.ViewItemFeature
        opt.features      |= (F.HasCheckIndicator | F.HasDecoration |
                              F.HasDisplay)
        opt.checkState     = Qt.CheckState.Checked
        opt.text           = self.header_label.text()
        opt.decorationSize = QSize(SWATCH_SIZE, SWATCH_SIZE)
        opt.rect           = QRect(0, 0, self.list.viewport().width(),
                                   opt.fontMetrics.height())
        return opt

    def _align_header(self):
        '''
        Places the header's checkbox so its indicator is centred over the
        rows' checkboxes, its text so it starts where the rows' colour
        swatches do, and the pressures' unit so it ends where they do.
        '''
        opt   = self._row_option()
        style = self.list.style()
        check = style.subElementRect(
            QStyle.SubElement.SE_ItemViewItemCheckIndicator, opt, self.list)
        deco  = style.subElementRect(
            QStyle.SubElement.SE_ItemViewItemDecoration, opt, self.list)
        vp_x  = self.list.viewport().mapTo(self, QPoint(0, 0)).x()

        h  = self.header.height()
        cb = self.show_all.sizeHint()
        x  = vp_x + check.x() + check.width() / 2
        self.show_all.setGeometry(
            round(x - self.show_all.indicator_center_x()),
            (h - cb.height()) // 2, cb.width(), cb.height())
        # The unit ends where the pressures, right-aligned, do.
        unit = self.unit_label
        us   = unit.sizeHint()
        ux   = (vp_x + self.list.itemDelegate().text_rect(opt).right() + 1 -
                us.width())
        unit.setGeometry(ux, (h - us.height()) // 2, us.width(),
                         us.height())
        # Start the text's first glyph, not its side bearing, at the swatch.
        # It takes clicks up to the unit.
        label = self.header_label
        lh    = label.sizeHint().height()
        lx    = (vp_x + deco.x() -
                 label.fontMetrics().leftBearing(label.text()[0]))
        label.setGeometry(lx, (h - lh) // 2, max(ux - lx, 0), lh)

    def eventFilter(self, obj, event):
        if (obj is self.list.viewport() and
                event.type() == QEvent.Type.Resize):
            self._align_header()
            # The least width depends on whether there's a scroll bar.
            self.updateGeometry()
        return super().eventFilter(obj, event)

    def row_width(self, name, pressure=WIDEST_PRESSURE):
        '''
        Returns the width a row needs to show name and pressure in full.
        '''
        opt  = self._row_option()
        text = self.list.itemDelegate().text_rect(opt)
        return (opt.rect.width() - text.width() +
                text_width(opt.font, name) + PRESSURE_GAP +
                text_width(pressure_font(opt.font), pressure))

    def list_width(self, name, pressure=WIDEST_PRESSURE):
        '''
        Returns the width the list needs to show a row's name and pressure
        in full, with its frame and, while it has a vertical scroll bar
        that doesn't overlay the rows, room for that.
        '''
        width = self.row_width(name, pressure) + 2 * self.list.frameWidth()
        style = self.list.style()
        if (self.list.verticalScrollBar().isVisible() and
                not style.styleHint(QStyle.StyleHint.SH_ScrollBar_Transient,
                                    None, self.list)):
            width += style.pixelMetric(QStyle.PixelMetric.PM_ScrollBarExtent,
                                       None, self.list)
        return width

    def sizeHint(self):
        '''
        Exactly wide enough to show the longest name expected, or any
        longer one listed, beside the widest pressure.
        '''
        size  = super().sizeHint()
        names = [WIDEST_NAME] + [e.name for e in self.items]
        size.setWidth(max(self.list_width(n) for n in names))
        return size

    def minimumSizeHint(self):
        '''
        Wide enough to show the widest short name, or SHORT_DIGITS digits,
        beside the widest pressure, so that the sidebar collapses before
        any pressure would be hidden.
        '''
        size  = super().minimumSizeHint()
        names = (['0' * SHORT_DIGITS] +
                 [item.data(SHORT_NAME_ROLE) for item in self.items.values()])
        size.setWidth(max(size.width(),
                          max(self.list_width(n) for n in names)))
        return size

    def showEvent(self, event):
        super().showEvent(event)
        self._align_header()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._align_header()

    def _update_names(self):
        '''
        Gives every row its short name, which depends on the others', and
        sets the width below which rows show them.
        '''
        shorts = short_names([e.name for e in self.items])
        for entry, item in self.items.items():
            item.setData(SHORT_NAME_ROLE, shorts[entry.name])
        self.list.itemDelegate().full_width = max(
            (self.row_width(e.name) for e in self.items), default=0)
        self.list.viewport().update()
        self.updateGeometry()

    def add_entry(self, entry):
        item = QListWidgetItem(swatch_icon(entry.color), entry.name)
        item.setFlags(Qt.ItemFlag.ItemIsEnabled |
                      Qt.ItemFlag.ItemIsSelectable |
                      Qt.ItemFlag.ItemIsUserCheckable)
        item.setData(ENTRY_ROLE, entry)
        item.setData(PRESSURE_ROLE, '')
        item.setCheckState(Qt.CheckState.Checked if entry.visible else
                           Qt.CheckState.Unchecked)
        self.items[entry] = item
        self.list.addItem(item)
        self.set_connected(entry, entry.connected)
        self._update_names()
        self._update_show_all()
        self._align_header()

    def remove_entry(self, entry):
        item = self.items.pop(entry)
        self.list.takeItem(self.list.row(item))
        self._update_names()
        self._update_show_all()

    def set_connected(self, entry, connected):
        '''
        Greys out a disconnected sensor's name, selected or not (see
        QuickCheckDelegate).  A sensor that departed because of an error
        shows the error as its tooltip.
        '''
        item = self.items[entry]
        item.setData(DISCONNECTED_ROLE, not connected)
        if not connected and entry.error is not None:
            item.setToolTip('Departed: %s' % entry.error)
        else:
            item.setToolTip('')

    def _pressure_rect(self, item, old, new):
        '''
        Returns the part of item's row, in viewport coordinates, to repaint
        when its pressure changes from the text old to new: from the left
        of the wider of the two, to clear the old, to the row's right edge.
        The name beside them stays as it is, as the list is wide enough for
        any name beside the widest pressure expected (see sizeHint() and
        minimumSizeHint()); should a wider pressure change it after all,
        the whole row.
        '''
        lw   = self.list
        dlg  = lw.itemDelegate()
        row  = lw.visualItemRect(item)
        opt  = QStyleOptionViewItem()
        lw.initViewItemOption(opt)
        opt.rect = row
        dlg.initStyleOption(opt, lw.indexFromItem(item))
        font = pressure_font(opt.font)
        ow   = text_width(font, old)
        nw   = text_width(font, new)
        if ow != nw and (dlg.row_layout(opt, old)[0] !=
                         dlg.row_layout(opt, new)[0]):
            return row
        # With a little room on the left, for antialiasing.
        left = max(dlg.text_rect(opt).right() + 1 - max(ow, nw) - 2,
                   row.left())
        return QRect(left, row.top(), row.right() + 1 - left, row.height())

    def set_pressure(self, entry, psi):
        '''
        Shows psi as the sensor's latest pressure (see format_pressure()).
        Only if its text changes is anything repainted, and then only the
        pressure if the name stays as it is (see _pressure_rect()).
        '''
        item = self.items[entry]
        text = format_pressure(psi)
        old  = item.data(PRESSURE_ROLE)
        if old == text:
            return
        # Without dataChanged: the list would repaint every row for it.
        with QSignalBlocker(self.list.model()):
            item.setData(PRESSURE_ROLE, text)
        rect = self._pressure_rect(item, old, text)
        self.pressure_region += rect
        self.list.viewport().update(rect)

    def repaint_pressures(self):
        '''
        Repaints the pressures set_pressure() has changed since the last
        call now, rather than when the event loop next repaints the
        window.  When the window's OpenGL widgets, its plots, repaint along
        with any other widget, Qt also repaints their whole area in the
        window's raster backing store, and uploads it all to the GPU again;
        repainting the pressures on their own keeps that small.
        '''
        if not self.pressure_region.isEmpty():
            self.list.viewport().repaint(self.pressure_region)
            self.pressure_region = QRegion()

    def select_entry(self, entry):
        self.list.setCurrentItem(self.items[entry])

    def selected_entry(self):
        items = self.list.selectedItems()
        return items[0].data(ENTRY_ROLE) if items else None

    def set_button_tips(self, plus_tip, minus_tip):
        '''
        Sets the buttons' tooltips; a None minus_tip disables '-'.  plus_tip
        is ignored if there is no '+'.
        '''
        if self.plus is not None:
            self.plus.setToolTip(plus_tip)
        self.minus.setEnabled(minus_tip is not None)
        self.minus.setToolTip(minus_tip or '')

    def _item_changed(self, item):
        entry   = item.data(ENTRY_ROLE)
        visible = item.checkState() == Qt.CheckState.Checked
        if entry is not None and visible != entry.visible:
            self.visibility_changed.emit(entry, visible)
        self._update_show_all()

    def _show_all_clicked(self):
        visible = self.show_all.checkState() == Qt.CheckState.Checked
        for item in self.items.values():
            item.setCheckState(Qt.CheckState.Checked if visible else
                               Qt.CheckState.Unchecked)
        self._update_show_all()

    def _update_show_all(self):
        # Only if it changes: setCheckState() repaints the checkbox even
        # when it doesn't, and this runs on every item change, pressures
        # included.
        state = CHECK_STATES[model.show_all_state(e.visible
                                                  for e in self.items)]
        if self.show_all.checkState() != state:
            self.show_all.setCheckState(state)
