# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import unittest
from unittest import mock

from PySide6.QtCore import QEvent, QPoint, QPointF, QRect, Qt
from PySide6.QtGui import (QColor, QFont, QFontMetrics, QHelpEvent, QImage,
                           QMouseEvent, QPainter, QPalette)
from PySide6.QtWidgets import QApplication, QStyle, QStyleOptionViewItem

from xtalx.tools.p_sensor.xtalx_monitor_app import sensor_list
from xtalx.tools.p_sensor.xtalx_monitor_app.sensor_list import (
    DISCONNECTED_ROLE, LIGHT_HIGHLIGHT, PRESSURE_GAP, PRESSURE_ROLE,
    SHORT_NAME_ROLE, WIDEST_NAME, WIDEST_PRESSURE, SensorListPanel, blend,
    format_pressure, pressure_font, short_names, text_width)

from .qt_app import PaintRecorder, get_app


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
                self.panel.header_label.geometry().getRect(),
                self.panel.unit_label.geometry().getRect())

    def test_unit_over_pressures(self):
        # The unit ends where the pressures do, and the clickable text
        # stops short of it.
        p = self.panel
        p.add_entry(Entry('XTI-1'))
        self.app.processEvents()
        opt  = p._row_option()
        text = p.list.itemDelegate().text_rect(opt)
        vp   = p.list.viewport().mapTo(p, QPoint(0, 0))
        self.assertEqual(p.unit_label.text(), 'PSI')
        self.assertEqual(p.unit_label.geometry().right(),
                         vp.x() + text.right())
        self.assertLessEqual(p.header_label.geometry().right(),
                             p.unit_label.geometry().left())

        # And follows the pressures as the panel narrows.
        p.resize(200, 400)
        self.app.processEvents()
        text = p.list.itemDelegate().text_rect(p._row_option())
        self.assertEqual(p.unit_label.geometry().right(),
                         vp.x() + text.right())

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

    def test_grey_follows_palette(self):
        # A disconnected sensor's name and pressure are in the palette's
        # grey as it is when drawn, not as it was when the sensor departed:
        # switching between light and dark mode changes it.
        self.panel.set_pressure(self.entries[1], 14.69594)
        self.panel.set_connected(self.entries[1], False)
        lw   = self.panel.list
        pal  = QPalette(lw.palette())
        grey = QColor('#00a000')
        pal.setColor(QPalette.ColorGroup.Disabled, QPalette.ColorRole.Text,
                     grey)
        lw.setPalette(pal)
        pal = self.option(1)
        for group in (QPalette.ColorGroup.Active,
                      QPalette.ColorGroup.Inactive):
            self.assertEqual(pal.color(group, QPalette.ColorRole.Text), grey)

        opt = QStyleOptionViewItem()
        lw.initViewItemOption(opt)
        opt.rect = QRect(0, 0, 300, 20)
        img = QImage(opt.rect.size(), QImage.Format.Format_ARGB32)
        img.fill(Qt.GlobalColor.white)
        p   = QPainter(img)
        lw.itemDelegate().paint(p, opt, lw.model().index(1, 0))
        p.end()
        greys = [x for x in range(img.width()) for y in range(img.height())
                 if img.pixelColor(x, y) == grey]
        # In both the name, on the left, and the pressure, on the right.
        self.assertTrue(greys)
        self.assertLess(min(greys), 150)
        self.assertGreater(max(greys), 150)


class TestFormatPressure(unittest.TestCase):
    def test_values(self):
        self.assertEqual(format_pressure(14.69594), '14.6959')
        self.assertEqual(format_pressure(0), '0.0000')
        self.assertEqual(format_pressure(1.23456), '1.2346')
        self.assertEqual(format_pressure(-0.5), '-0.5000')

    def test_widest(self):
        # Up to 30000 PSI: 9 digits and a point.
        self.assertEqual(WIDEST_PRESSURE, '29999.9999')
        self.assertEqual(format_pressure(15000), '15000.0000')

    def test_no_pressure(self):
        # Nothing before the first reading, a dash when out of range.
        self.assertEqual(format_pressure(None), '')
        self.assertEqual(format_pressure(math.nan), '\N{EN DASH}')

    def test_tabular_figures(self):
        fm = QFontMetrics(pressure_font(QFont()))
        self.assertEqual(len({fm.horizontalAdvance(d)
                              for d in '0123456789'}), 1)


class TestPressure(unittest.TestCase):
    def setUp(self):
        self.app     = get_app()
        self.panel   = SensorListPanel()
        self.addCleanup(self.panel.deleteLater)
        self.entries = [Entry('XHTISS-2-1000516'), Entry('XHTISS-2-1000517')]
        for e in self.entries:
            self.panel.add_entry(e)
        self.changed = []
        self.panel.list.model().dataChanged.connect(
            lambda tl, br, roles: self.changed.append(tl.row()))

    def pressure(self, row):
        return self.panel.list.item(row).data(PRESSURE_ROLE)

    def test_reaches_its_row(self):
        self.assertEqual([self.pressure(r) for r in (0, 1)], ['', ''])
        self.panel.set_pressure(self.entries[1], 1234.56789)
        self.assertEqual([self.pressure(r) for r in (0, 1)],
                         ['', '1234.5679'])
        self.panel.set_pressure(self.entries[0], math.nan)
        self.assertEqual(self.pressure(0), '\N{EN DASH}')

    def test_no_data_changed(self):
        # The list would repaint every row for it (see TestRepaints).
        self.panel.set_pressure(self.entries[0], 14.69594)
        self.assertEqual(self.changed, [])

    def test_kept_when_disconnected(self):
        self.panel.set_pressure(self.entries[0], 14.69594)
        self.panel.set_connected(self.entries[0], False)
        self.assertEqual(self.pressure(0), '14.6959')

    def layout(self, row, width):
        '''
        Returns the delegate's row_layout() for row, drawn width pixels
        wide.
        '''
        lw  = self.panel.list
        opt = QStyleOptionViewItem()
        lw.initViewItemOption(opt)
        idx      = lw.model().index(row, 0)
        opt.rect = QRect(0, 0, width, lw.visualRect(idx).height())
        lw.itemDelegate().initStyleOption(opt, idx)
        return lw.itemDelegate().row_layout(opt)

    def test_text_width(self):
        # Never too narrow for the text, though horizontalAdvance() rounds.
        font = self.panel.list.font()
        fm   = QFontMetrics(font)
        for text in ('516', 'XHTISS-2-1000516', WIDEST_PRESSURE):
            w = text_width(font, text)
            self.assertIn(w - fm.horizontalAdvance(text), (0, 1))
            self.assertEqual(fm.elidedText(text, Qt.TextElideMode.ElideRight,
                                           w), text)

    def test_layout(self):
        e    = self.entries[0]
        font = self.panel.list.font()
        fm   = QFontMetrics(font)
        self.panel.set_pressure(e, 29999.9999)
        nw   = text_width(font, e.name)
        vw   = text_width(pressure_font(font), WIDEST_PRESSURE)

        # Wide: the whole name, and the pressure on the right.
        name, value, rect = self.layout(0, 600)
        self.assertEqual((name, value), (e.name, WIDEST_PRESSURE))
        self.assertGreater(rect.width(), nw + PRESSURE_GAP + vw)

        # Narrower: the short name, then the short name elided, beside the
        # pressure.
        w = 600 - (rect.width() - nw - PRESSURE_GAP - vw) - 10
        name, value, rect = self.layout(0, w)
        self.assertEqual((name, value), ('516', WIDEST_PRESSURE))
        elided = '5\N{HORIZONTAL ELLIPSIS}'
        w -= rect.width() - vw - PRESSURE_GAP - text_width(font, elided)
        name, value, rect = self.layout(0, w)
        self.assertEqual((name, value), (elided, WIDEST_PRESSURE))
        self.assertLessEqual(fm.horizontalAdvance(name) + PRESSURE_GAP + vw,
                             rect.width())

        # Only once the pressure itself doesn't fit does it go.
        w -= rect.width() - vw
        name, value, rect = self.layout(0, w)
        self.assertEqual(value, WIDEST_PRESSURE)
        self.assertEqual(name, '')
        name, value, rect = self.layout(0, w - 1)
        self.assertIsNone(value)

        # With no pressure, the name has the row.
        name, value, rect = self.layout(1, 600)
        self.assertEqual((name, value), (self.entries[1].name, None))

    def test_row_width(self):
        # A row row_width() wide shows the name and pressure in full.
        e  = self.entries[0]
        self.panel.set_pressure(e, 29999.9999)
        w = self.panel.row_width(e.name)
        self.assertEqual(self.layout(0, w)[:2], (e.name, WIDEST_PRESSURE))
        name, value, _ = self.layout(0, w - 1)
        self.assertNotEqual(name, e.name)
        self.assertEqual(value, WIDEST_PRESSURE)
        # The widest name expected is wider than a real one.
        self.assertGreater(self.panel.row_width(WIDEST_NAME), w)

    def test_list_width(self):
        # The list's frame, and no room for a scroll bar while there is
        # none.
        lw = self.panel.list
        w  = self.panel.list_width(WIDEST_NAME)
        self.assertEqual(w, self.panel.row_width(WIDEST_NAME) +
                         2 * lw.frameWidth())

        # The panel asks for exactly that, or more for a longer name.
        self.assertEqual(self.panel.sizeHint().width(), w)
        longer = Entry(WIDEST_NAME + '-LONGER')
        self.panel.add_entry(longer)
        self.assertEqual(self.panel.sizeHint().width(),
                         self.panel.list_width(longer.name))
        self.assertGreater(self.panel.list_width(longer.name), w)

    @unittest.expectedFailure
    def test_wide_enough_for_any_serial_number(self):
        # The panel's width before any sensor is found has room for each,
        # though some digits are wider than others.
        w = self.panel.sizeHint().width()
        names = ['XHTISS-2-1000%03u' % n for n in range(1000)]
        names += ['XHTISS-%u-1444444' % rev for rev in range(1, 10)]
        for name in names:
            self.assertLessEqual(self.panel.list_width(name), w, name)

    def test_list_width_scroll_bar(self):
        # Room for a scroll bar while there is one, unless it overlays the
        # rows.
        lw    = self.panel.list
        style = lw.style()
        w     = self.panel.list_width(WIDEST_NAME)
        for i in range(30):
            self.panel.add_entry(Entry('FAKE-%d' % i))
        self.panel.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
        self.panel.resize(300, 150)
        self.panel.show()
        self.addCleanup(self.panel.close)
        self.app.processEvents()
        self.assertTrue(lw.verticalScrollBar().isVisible())
        if style.styleHint(QStyle.StyleHint.SH_ScrollBar_Transient, None,
                           lw):
            extra = 0
        else:
            extra = style.pixelMetric(QStyle.PixelMetric.PM_ScrollBarExtent,
                                      None, lw)
        self.assertEqual(self.panel.list_width(WIDEST_NAME), w + extra)

    def render(self):
        img = QImage(self.panel.size(), QImage.Format.Format_ARGB32)
        img.fill(0)
        self.panel.render(img)
        return img

    def test_paints(self):
        # Rows paint their pressures, selected or not, connected or not.
        self.panel.resize(300, 200)
        self.panel.list.setCurrentRow(1)
        self.panel.set_connected(self.entries[1], False)
        blank = self.render()
        for e in self.entries:
            self.panel.set_pressure(e, 14.69594)
            img = self.render()
            self.assertNotEqual(img, blank)
            blank = img


class TestRepaints(unittest.TestCase):
    def setUp(self):
        self.app   = get_app()
        self.panel = SensorListPanel()
        self.panel.resize(300, 200)
        self.addCleanup(self.panel.deleteLater)
        self.addCleanup(self.panel.close)
        self.entries = [Entry('XHTISS-2-1000516'), Entry('XHTISS-2-1000517')]
        for e in self.entries:
            self.panel.add_entry(e)
        self.panel.show()
        self.settle()
        self.paints = PaintRecorder()

    def settle(self):
        # Twice, for work the list does from a zero timer.
        self.app.processEvents()
        self.app.processEvents()

    def test_show_all_left_alone(self):
        # A new pressure doesn't repaint the "show all" checkbox.
        self.paints.watch(self.panel.show_all)
        self.panel.set_pressure(self.entries[0], 14.69594)
        self.settle()
        self.assertEqual(self.paints.regions[self.panel.show_all], [])

    def repainted(self, entry, psi):
        '''
        Sets entry's pressure to psi, and returns the bounding rectangle
        of the list's repaints that follow, or None if there were none.
        '''
        vp = self.panel.list.viewport()
        self.paints.watch(vp)
        self.panel.set_pressure(entry, psi)
        self.settle()
        rect = None
        for region in self.paints.regions[vp]:
            br   = region.boundingRect()
            rect = br if rect is None else rect.united(br)
        return rect

    def test_repaints_pressure(self):
        # A new pressure as wide as the last repaints only the pressure, at
        # the row's right.
        lw  = self.panel.list
        e   = self.entries[1]
        row = lw.visualItemRect(self.panel.items[e])
        self.repainted(e, 14.69594)
        rect = self.repainted(e, 14.71234)
        self.assertEqual((rect.top(), rect.height(), rect.right()),
                         (row.top(), row.height(), row.right()))
        opt  = self.panel._row_option()
        text = lw.itemDelegate().text_rect(opt)
        vw   = text_width(pressure_font(opt.font), '14.7123')
        self.assertLess(rect.width(), vw + 8)
        self.assertGreaterEqual(rect.left(), text.right() + 1 - vw - 4)

        # The same text repaints nothing.
        self.assertIsNone(self.repainted(e, 14.71231))

    def test_repaints_wider(self):
        # A pressure wider or narrower than the last repaints from the
        # wider of the two, to clear the old, to the row's right.
        lw   = self.panel.list
        e    = self.entries[0]
        row  = lw.visualItemRect(self.panel.items[e])
        opt  = self.panel._row_option()
        text = lw.itemDelegate().text_rect(opt)
        font = pressure_font(opt.font)
        self.repainted(e, 9.99994)
        for psi, wider in ((10.00004, '10.0000'), (math.nan, '10.0000'),
                           (9.99994, '9.9999')):
            rect = self.repainted(e, psi)
            vw   = text_width(font, wider)
            self.assertEqual((rect.top(), rect.height(), rect.right()),
                             (row.top(), row.height(), row.right()))
            self.assertLessEqual(rect.left(), text.right() + 1 - vw)
            self.assertGreaterEqual(rect.left(), text.right() + 1 - vw - 4)

    def test_repaints_row(self):
        # In the narrowest list, a pressure wider than the widest expected
        # elides the short name beside it, so it repaints the whole row, and
        # so does the next, which doesn't.
        self.panel.resize(self.panel.minimumSizeHint().width(), 200)
        self.settle()
        lw   = self.panel.list
        e    = self.entries[0]
        item = self.panel.items[e]
        row  = lw.visualItemRect(item)
        self.repainted(e, 14.69594)
        self.assertEqual(self.repainted(e, 123456.7), row)
        opt = QStyleOptionViewItem()
        lw.initViewItemOption(opt)
        opt.rect = row
        lw.itemDelegate().initStyleOption(opt, lw.indexFromItem(item))
        name, value, _ = lw.itemDelegate().row_layout(opt)
        self.assertEqual(value, '123456.7000')
        self.assertNotEqual(name, item.data(SHORT_NAME_ROLE))
        self.assertEqual(self.repainted(e, 14.69594), row)

    def test_repaint_pressures(self):
        # The pressures changed are repainted at once, without the event
        # loop, and only once.
        vp = self.panel.list.viewport()
        self.paints.watch(vp)
        self.panel.repaint_pressures()
        self.assertEqual(self.paints.regions[vp], [])
        for e in self.entries:
            self.panel.set_pressure(e, 14.69594)
        self.panel.repaint_pressures()
        rows = [self.panel.list.visualItemRect(self.panel.items[e])
                for e in self.entries]
        rects = [r.boundingRect() for r in self.paints.regions[vp]]
        self.assertEqual(len(rects), 1)
        both = rows[0].united(rows[1])
        self.assertEqual((rects[0].top(), rects[0].bottom(), rects[0].right()),
                         (both.top(), both.bottom(), both.right()))
        self.assertGreater(rects[0].left(), both.left())
        self.settle()
        self.panel.repaint_pressures()
        self.assertEqual(len(self.paints.regions[vp]), 1)

    def pixmaps(self):
        '''
        Repaints the list, and returns the cache keys of the pixmaps its
        rows were drawn from, by row.
        '''
        self.panel.list.viewport().update()
        self.settle()
        return {row: pm.cacheKey() for row, (_, pm) in
                self.panel.list.itemDelegate().row_pixmaps.items()}

    def test_row_pixmaps_kept(self):
        # A new pressure is drawn over the row's pixmap; the style doesn't
        # draw the row again.
        before = self.pixmaps()
        self.assertEqual(sorted(before), [0, 1])
        style = type(self.panel.list.style())
        with mock.patch.object(style, 'drawControl') as draw:
            self.panel.set_pressure(self.entries[0], 14.69594)
            self.assertEqual(self.pixmaps(), before)
            draw.assert_not_called()

    def test_row_pixmaps_redrawn(self):
        # The style draws a row again when anything it draws changes.
        before = self.pixmaps()
        self.panel.list.setCurrentRow(1)
        after = self.pixmaps()
        self.assertEqual(after[0], before[0])
        self.assertNotEqual(after[1], before[1])

        before = after
        self.panel.set_connected(self.entries[0], False)
        after = self.pixmaps()
        self.assertNotEqual(after[0], before[0])
        self.assertEqual(after[1], before[1])

        before = after
        self.panel.items[self.entries[1]].setCheckState(
            Qt.CheckState.Unchecked)
        after = self.pixmaps()
        self.assertEqual(after[0], before[0])
        self.assertNotEqual(after[1], before[1])

        # A narrower row, whose name is short.
        before = after
        self.panel.resize(150, 200)
        after = self.pixmaps()
        self.assertNotEqual(after, before)

        # A palette change, as dark mode makes.
        before = after
        pal = QPalette(self.panel.list.palette())
        pal.setColor(QPalette.ColorRole.Base, QColor('#202020'))
        self.panel.list.setPalette(pal)
        after = self.pixmaps()
        self.assertNotEqual(after[0], before[0])
        self.assertNotEqual(after[1], before[1])

    def test_row_pixmaps_dpr(self):
        # A pixmap is drawn at the painter's device pixel ratio.
        lw  = self.panel.list
        img = QImage(lw.viewport().size() * 2, QImage.Format.Format_ARGB32)
        for dpr in (1, 2, 1):
            img.setDevicePixelRatio(dpr)
            lw.viewport().render(img)
            pixmaps = lw.itemDelegate().row_pixmaps
            self.assertEqual({pm.devicePixelRatio()
                              for _, pm in pixmaps.values()}, {dpr})


class TestShortNames(unittest.TestCase):
    def test_low_order_digits(self):
        self.assertEqual(
            short_names(['XHTISS-2-1000516', 'XHTISS-2-1000517',
                         'XTI-7-1000035', 'FAKE-3', 'FAKE-12', 'FAKE-1234']),
            {'XHTISS-2-1000516': '516', 'XHTISS-2-1000517': '517',
             'XTI-7-1000035': '035', 'FAKE-3': '3', 'FAKE-12': '12',
             'FAKE-1234': '234'})

    def test_no_number(self):
        self.assertEqual(short_names(['SENSOR', 'S-1-A']),
                         {'SENSOR': 'SENSOR', 'S-1-A': 'S-1-A'})
        self.assertEqual(short_names([]), {})

    def test_clashes(self):
        # More digits until they differ...
        self.assertEqual(
            short_names(['XHTISS-2-1000516', 'XHTISS-2-1001516',
                         'XHTISS-2-1000517']),
            {'XHTISS-2-1000516': '0516', 'XHTISS-2-1001516': '1516',
             'XHTISS-2-1000517': '517'})
        # ... or the whole name, if the whole numbers are the same.
        self.assertEqual(
            short_names(['XHTISS-2-1000516', 'XTI-7-1000516', 'FAKE-516']),
            {'XHTISS-2-1000516': 'XHTISS-2-1000516',
             'XTI-7-1000516': 'XTI-7-1000516', 'FAKE-516': 'FAKE-516'})
        self.assertEqual(short_names(['FAKE-516', 'XHTISS-2-1000516']),
                         {'FAKE-516': 'FAKE-516', 'XHTISS-2-1000516': '0516'})
        # Sensors of different kinds can have the same name.
        self.assertEqual(short_names(['X-1000516', 'X-1000516', 'FAKE-1']),
                         {'X-1000516': 'X-1000516', 'FAKE-1': '1'})


class TestShortNamesShown(unittest.TestCase):
    def setUp(self):
        self.app   = get_app()
        self.panel = SensorListPanel()
        self.panel.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
        self.addCleanup(self.panel.deleteLater)
        self.addCleanup(self.panel.close)
        self.entries = [Entry('XHTISS-2-1000516'), Entry('FAKE-1')]
        for e in self.entries:
            self.panel.add_entry(e)
            self.panel.set_pressure(e, 14.69594)

    def shown(self, width):
        '''
        Returns the names the rows show when width pixels wide.
        '''
        lw = self.panel.list
        self.panel.resize(width + 2 * lw.frameWidth(), 300)
        self.panel.show()
        self.app.processEvents()
        self.assertEqual(lw.viewport().width(), width)
        names = []
        for row in range(lw.count()):
            opt = QStyleOptionViewItem()
            lw.initViewItemOption(opt)
            idx      = lw.model().index(row, 0)
            opt.rect = lw.visualRect(idx)
            lw.itemDelegate().initStyleOption(opt, idx)
            names.append(lw.itemDelegate().row_layout(opt)[0])
        return names

    def test_roles(self):
        self.assertEqual([self.panel.list.item(r).data(SHORT_NAME_ROLE)
                          for r in (0, 1)], ['516', '1'])
        # Short names change as sensors come and go.
        other = Entry('XHTISS-2-1001516')
        self.panel.add_entry(other)
        self.assertEqual([self.panel.list.item(r).data(SHORT_NAME_ROLE)
                          for r in (0, 1, 2)], ['0516', '1', '1516'])
        self.panel.remove_entry(other)
        self.assertEqual(self.panel.list.item(0).data(SHORT_NAME_ROLE),
                         '516')

    def test_narrowing(self):
        # Every name in full while the widest fits beside the widest
        # pressure, whatever the pressures are...
        w = self.panel.row_width('XHTISS-2-1000516')
        self.assertEqual(self.shown(w), ['XHTISS-2-1000516', 'FAKE-1'])
        # ... then every name short, even those that would fit.
        self.assertEqual(self.shown(w - 1), ['516', '1'])
        # Short names are elided only once they don't fit either.
        ws = self.panel.row_width('516', '14.6959')
        self.assertEqual(self.shown(ws), ['516', '1'])
        self.assertNotEqual(self.shown(ws - 1)[0], '516')
        self.assertEqual(self.shown(w), ['XHTISS-2-1000516', 'FAKE-1'])

        # A sensor added or removed can change it.
        self.panel.remove_entry(self.entries[0])
        self.assertEqual(self.shown(w - 1), ['FAKE-1'])
        self.panel.add_entry(self.entries[0])
        self.assertEqual(self.shown(w - 1), ['1', '516'])

    def test_minimum_width(self):
        # Room for the widest short name beside the widest pressure, or for
        # 3 digits.
        p = self.panel
        self.assertEqual(p.minimumSizeHint().width(),
                         max(p.list_width('516'), p.list_width('000')))
        self.assertLess(p.minimumSizeHint().width(), p.sizeHint().width())
        p.remove_entry(self.entries[0])
        self.assertEqual(p.minimumSizeHint().width(), p.list_width('000'))

        # A short name that has to stay whole widens it.
        p.add_entry(Entry('XHTISS-2-1000001'))
        p.add_entry(Entry('XTI-7-1000001'))
        self.assertEqual(p.minimumSizeHint().width(),
                         p.list_width('XHTISS-2-1000001'))

    def tooltips(self, width):
        '''
        Returns the rows' row_tooltip()s when width pixels wide.
        '''
        lw  = self.panel.list
        tips = []
        for row in range(lw.count()):
            opt = QStyleOptionViewItem()
            lw.initViewItemOption(opt)
            idx      = lw.model().index(row, 0)
            opt.rect = QRect(0, 0, width, lw.visualRect(idx).height())
            lw.itemDelegate().initStyleOption(opt, idx)
            tips.append(lw.itemDelegate().row_tooltip(opt))
        return tips

    def test_tooltips(self):
        # The name in full, when it isn't shown so.
        w = self.panel.row_width('XHTISS-2-1000516')
        self.assertEqual(self.tooltips(w), [None, None])
        self.assertEqual(self.tooltips(w - 1), ['XHTISS-2-1000516', 'FAKE-1'])

        # Above a departed sensor's error.
        self.entries[0].error = 'Sensor broke'
        self.panel.set_connected(self.entries[0], False)
        self.assertEqual(self.tooltips(w - 1)[0],
                         'XHTISS-2-1000516\nDeparted: Sensor broke')
        self.assertEqual(self.tooltips(w)[0], None)

    def test_help_event(self):
        lw  = self.panel.list
        idx = lw.model().index(0, 0)
        opt = QStyleOptionViewItem()
        lw.initViewItemOption(opt)
        opt.rect = QRect(0, 0, self.panel.row_width('516'),
                         lw.visualRect(idx).height())
        event = QHelpEvent(QEvent.Type.ToolTip, QPoint(5, 5), QPoint(50, 50))
        with mock.patch.object(sensor_list.QToolTip, 'showText') as show:
            self.assertTrue(lw.itemDelegate().helpEvent(event, lw, opt, idx))
        show.assert_called_once_with(QPoint(50, 50), 'XHTISS-2-1000516', lw)
