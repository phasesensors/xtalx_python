# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The sidebar's list of sensors, with a "show all" checkbox above it that
stays in view and '+'/'-' buttons below it.
'''
from PySide6.QtCore import QEvent, QPoint, QRect, QSize, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QIcon, QPalette, QPixmap
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QCheckBox,
                               QHBoxLayout, QLabel, QListWidget,
                               QListWidgetItem, QStyle, QStyledItemDelegate,
                               QStyleOptionButton, QStyleOptionViewItem,
                               QToolButton, QVBoxLayout, QWidget)

from . import model


SWATCH_SIZE       = 12
ENTRY_ROLE        = Qt.ItemDataRole.UserRole
DISCONNECTED_ROLE = Qt.ItemDataRole.UserRole + 1

# How much of the highlight colour a selected disconnected sensor's row
# gets, blended into the list's background.
LIGHT_HIGHLIGHT = 0.3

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
    '''
    def initStyleOption(self, option, index):
        super().initStyleOption(option, index)
        if not index.data(DISCONNECTED_ROLE):
            return
        pal  = option.palette
        grey = pal.color(QPalette.ColorGroup.Disabled,
                         QPalette.ColorRole.Text)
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

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        # The header sits outside the list, so it never scrolls away.
        # _align_header() places its checkbox over the rows' checkboxes and
        # its text over the rows' colour swatches.
        self.header   = QWidget()
        self.show_all = ShowAllCheckBox(self.header)
        self.show_all.setToolTip('Show or hide all sensors')
        self.show_all.clicked.connect(self._show_all_clicked)
        self.header_label = HeaderLabel('Sensors', self.show_all)
        self.header_label.setParent(self.header)
        self.header.setFixedHeight(
            max(self.show_all.sizeHint().height(),
                self.header_label.sizeHint().height()) + 8)
        layout.addWidget(self.header)

        self.list = QListWidget()
        self.list.setItemDelegate(QuickCheckDelegate(self.list))
        # A fixed icon size makes _row_option() match the real rows.
        self.list.setIconSize(QSize(SWATCH_SIZE, SWATCH_SIZE))
        self.list.setSelectionMode(
            QAbstractItemView.SelectionMode.SingleSelection)
        self.list.itemChanged.connect(self._item_changed)
        self.list.itemSelectionChanged.connect(self.selection_changed)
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
        rows' checkboxes, and its text so it starts where the rows' colour
        swatches do.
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
        # Start the text's first glyph, not its side bearing, at the swatch.
        label = self.header_label
        lh    = label.sizeHint().height()
        lx    = (vp_x + deco.x() -
                 label.fontMetrics().leftBearing(label.text()[0]))
        label.setGeometry(lx, (h - lh) // 2, self.header.width(), lh)

    def showEvent(self, event):
        super().showEvent(event)
        self._align_header()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._align_header()

    def add_entry(self, entry):
        item = QListWidgetItem(swatch_icon(entry.color), entry.name)
        item.setFlags(Qt.ItemFlag.ItemIsEnabled |
                      Qt.ItemFlag.ItemIsSelectable |
                      Qt.ItemFlag.ItemIsUserCheckable)
        item.setData(ENTRY_ROLE, entry)
        item.setCheckState(Qt.CheckState.Checked if entry.visible else
                           Qt.CheckState.Unchecked)
        self.items[entry] = item
        self.list.addItem(item)
        self.set_connected(entry, entry.connected)
        self._update_show_all()
        self._align_header()

    def remove_entry(self, entry):
        item = self.items.pop(entry)
        self.list.takeItem(self.list.row(item))
        self._update_show_all()

    def set_connected(self, entry, connected):
        '''
        Greys out a disconnected sensor's name, selected or not (see
        QuickCheckDelegate).  A sensor that departed because of an error
        shows the error as its tooltip.
        '''
        item = self.items[entry]
        item.setData(DISCONNECTED_ROLE, not connected)
        if connected:
            item.setData(Qt.ItemDataRole.ForegroundRole, None)
        else:
            item.setForeground(QBrush(self.palette().color(
                self.palette().ColorGroup.Disabled,
                self.palette().ColorRole.Text)))
        if not connected and entry.error is not None:
            item.setToolTip('Departed: %s' % entry.error)
        else:
            item.setToolTip('')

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
        state = model.show_all_state(e.visible for e in self.items)
        self.show_all.setCheckState(CHECK_STATES[state])
