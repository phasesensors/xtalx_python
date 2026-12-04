# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from PySide6.QtCore import QEvent, QPointF, Qt
from PySide6.QtGui import QColor, QMouseEvent, QPalette
from PySide6.QtWidgets import QApplication, QStyle, QStyleOptionViewItem

from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_list import (
    DISCONNECTED_ROLE, LIGHT_HIGHLIGHT, SensorListPanel, blend)

from .qt_app import get_app


class Entry:
    def __init__(self, name):
        self.name      = name
        self.color     = (0.2, 0.4, 0.6, 1)
        self.visible   = True
        self.connected = True
        self.error     = None


class TestSensorList(unittest.TestCase):
    def setUp(self):
        get_app()
        self.panel   = SensorListPanel()
        self.entry   = Entry('FAKE-1')
        self.changes = []
        self.panel.add_entry(self.entry)
        self.panel.visibility_changed.connect(self.visibility_changed)

    def tearDown(self):
        self.panel.deleteLater()

    def visibility_changed(self, entry, visible):
        entry.visible = visible
        self.changes.append(visible)

    def click_check_box(self, *types):
        '''
        Sends the mouse events types to the middle of the sensor's check
        box, as the list's viewport would get them.
        '''
        lw  = self.panel.list
        opt = self.panel._row_option()
        r   = lw.style().subElementRect(
            QStyle.SubElement.SE_ItemViewItemCheckIndicator, opt, lw)
        pos = QPointF(r.center())
        vp  = lw.viewport()
        for t in types:
            buttons = (Qt.MouseButton.NoButton
                       if t == QEvent.Type.MouseButtonRelease else
                       Qt.MouseButton.LeftButton)
            QApplication.sendEvent(
                vp, QMouseEvent(t, pos, vp.mapToGlobal(pos),
                                Qt.MouseButton.LeftButton, buttons,
                                Qt.KeyboardModifier.NoModifier))

    def test_click_toggles(self):
        self.click_check_box(QEvent.Type.MouseButtonPress,
                             QEvent.Type.MouseButtonRelease)
        self.assertEqual(self.changes, [False])

    def test_quick_clicks_toggle(self):
        # Qt delivers a second click within the double-click interval as a
        # double-click; it should still toggle, as should a third.
        P = QEvent.Type.MouseButtonPress
        R = QEvent.Type.MouseButtonRelease
        D = QEvent.Type.MouseButtonDblClick
        self.click_check_box(P, R, D, R)
        self.assertEqual(self.changes, [False, True])
        self.click_check_box(P, R)
        self.assertEqual(self.changes, [False, True, False])


class TestHeader(unittest.TestCase):
    def setUp(self):
        self.app   = get_app()
        self.panel = SensorListPanel()
        self.panel.resize(240, 400)
        # Laid out as if shown, without appearing.
        self.panel.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
        self.panel.show()
        self.addCleanup(self.panel.deleteLater)
        self.addCleanup(self.panel.close)

    def header(self):
        self.app.processEvents()
        return (self.panel.show_all.geometry().getRect(),
                self.panel.header_label.geometry().getRect())

    def test_aligned_before_any_sensor(self):
        # With no sensors yet, the header is placed as it will be once the
        # first one is listed.
        empty = self.header()
        self.panel.add_entry(Entry('XTI-1'))
        self.assertEqual(self.header(), empty)


class TestDisconnectedHighlight(unittest.TestCase):
    def setUp(self):
        get_app()
        self.panel = SensorListPanel()
        self.addCleanup(self.panel.deleteLater)
        self.entries = [Entry('S-1'), Entry('S-2')]
        for e in self.entries:
            self.panel.add_entry(e)

    def option(self, row):
        lw  = self.panel.list
        opt = QStyleOptionViewItem()
        opt.initFrom(lw)
        lw.itemDelegate().initStyleOption(opt, lw.model().index(row, 0))
        # A copy: opt's own palette goes with opt.
        return QPalette(opt.palette)

    def test_role(self):
        item = self.panel.items[self.entries[1]]
        self.assertFalse(item.data(DISCONNECTED_ROLE))
        self.panel.set_connected(self.entries[1], False)
        self.assertTrue(item.data(DISCONNECTED_ROLE))
        self.panel.set_connected(self.entries[1], True)
        self.assertFalse(item.data(DISCONNECTED_ROLE))

    def test_blend(self):
        c = blend(QColor('#000000'), QColor('#ffffff'), 0.25)
        self.assertEqual(c.name(), '#bfbfbf')

    def test_palette(self):
        self.panel.set_connected(self.entries[1], False)
        base  = self.panel.list.palette()
        A, I  = QPalette.ColorGroup.Active, QPalette.ColorGroup.Inactive
        HL    = QPalette.ColorRole.Highlight
        HT    = QPalette.ColorRole.HighlightedText
        grey  = base.color(QPalette.ColorGroup.Disabled,
                           QPalette.ColorRole.Text)

        # A connected sensor keeps the style's colours.
        pal = self.option(0)
        self.assertEqual(pal.color(A, HL), base.color(A, HL))
        self.assertEqual(pal.color(A, HT), base.color(A, HT))

        # A disconnected one gets a light highlight and grey text.
        pal = self.option(1)
        self.assertEqual(pal.color(A, HL),
                         blend(base.color(A, HL),
                               base.color(A, QPalette.ColorRole.Base),
                               LIGHT_HIGHLIGHT))
        self.assertEqual(pal.color(A, HT), grey)
        self.assertEqual(pal.color(I, HT), grey)
        self.assertEqual(pal.color(I, HL), base.color(I, HL))
