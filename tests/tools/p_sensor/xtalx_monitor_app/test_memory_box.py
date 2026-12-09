# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication

from xtalx.tools.p_sensor.xtalx_monitor_app import settings
from xtalx.tools.p_sensor.xtalx_monitor_app.app import (
    MainWindow, memory_limit_bytes)
from xtalx.tools.p_sensor.xtalx_monitor_app.model import (
    BYTES_PER_POINT, Monitor)
from xtalx.tools.p_sensor.xtalx_monitor_app.settings import GB
from xtalx.tools.p_sensor.xtalx_monitor_app.settings_dialog import (
    MEMORY_STEP, NO_SIZE_MAX, MemoryBox, duration_text, reach_text,
    size_text, slider_max, tick_gb)

from .qt_app import get_app
from .test_settings import temp_settings


class TestHelpers(unittest.TestCase):
    def test_slider_max(self):
        # Three quarters of physical memory, in whole steps.
        self.assertEqual(slider_max(8 * GB), 6 * GB)
        self.assertEqual(slider_max(32 * GB), 24 * GB)
        self.assertEqual(slider_max(10 * GB + 12345), 7.5 * GB)
        self.assertEqual(slider_max(GB), GB)
        self.assertEqual(slider_max(None), NO_SIZE_MAX)

    def test_tick_gb(self):
        self.assertEqual(tick_gb(6 * GB), 1)
        self.assertEqual(tick_gb(16 * GB), 1)
        self.assertEqual(tick_gb(24 * GB), 2)
        self.assertEqual(tick_gb(48 * GB), 4)

    def test_size_text(self):
        # Below 1 GB, in MB.
        self.assertEqual(size_text(GB // 4), '256 M')
        self.assertEqual(size_text(GB // 2), '512 M')
        self.assertEqual(size_text(GB * 3 // 4), '768 M')
        self.assertEqual(size_text(int(0.3 * GB)), '307 M')
        self.assertEqual(size_text(GB), '1 GB')
        self.assertEqual(size_text(2 * GB), '2 GB')
        self.assertEqual(size_text(GB * 9 // 4), '2.25 GB')
        self.assertEqual(size_text(int(1.3 * GB)), '1.3 GB')

    def test_duration_text(self):
        for secs, text in ((1, '1 second'), (45, '45 seconds'),
                           (300, '5 minutes'), (5400, '90 minutes'),
                           (36 * 3600, '36 hours'), (1.5 * 86400, '36 hours'),
                           (2.5 * 86400, '2.5 days'), (12 * 86400, '12 days'),
                           (95 * 86400, '3.1 months'),
                           (800 * 86400, '2.2 years')):
            with self.subTest(secs=secs):
                self.assertEqual(duration_text(secs), text)

    def test_reach_text(self):
        # 1024 points: 512 full readings and 512 + 64 * 510 in all, at 4 a
        # second.
        self.assertEqual(
            reach_text(1024, 5, 4),
            'With 5 sensors at about 4 readings a second: full detail for '
            'the last 2.1 minutes, and an overview going back about 2.3 '
            'hours.')
        self.assertIn('With one sensor', reach_text(1024, 0, 4))


class TestSaved(unittest.TestCase):
    def test_round_trip(self):
        qs = temp_settings(self)
        self.assertIsNone(settings.load_memory_limit(qs))
        settings.save_memory_limit(qs, 3 * GB)
        self.assertEqual(settings.load_memory_limit(qs), 3 * GB)

    def test_precedence(self):
        # --memory-limit, then the saved limit, then the default.
        qs = temp_settings(self)
        default = memory_limit_bytes(None)
        self.assertEqual(memory_limit_bytes(None, qs), default)
        settings.save_memory_limit(qs, 3 * GB)
        self.assertEqual(memory_limit_bytes(None, qs), 3 * GB)
        self.assertEqual(memory_limit_bytes(1.5, qs), 1.5 * GB)


class TestMemoryBox(unittest.TestCase):
    def setUp(self):
        get_app()
        self.changes = []

    def make_box(self, max_bytes=6 * GB, nsensors=2, **kwargs):
        m = Monitor(period=0.01, seed=1, history_secs=1000, **kwargs)
        self.addCleanup(m.shutdown)
        for _ in range(nsensors):
            m.add_sensor()
        box = MemoryBox(m, max_bytes)
        self.addCleanup(box.deleteLater)
        box.changed.connect(self.changes.append)
        return box

    def test_shows_the_limit(self):
        box = self.make_box(memory_limit=2 * GB)
        self.assertEqual(box.slider.maximum(), 24)
        self.assertEqual(box.slider.value(), 8)
        self.assertEqual(box.slider.tickInterval(), 4)
        self.assertEqual(box.value.text(), '2 GB')
        self.assertIn('With 2 sensors', box.reach.text())

    def test_slider_ends(self):
        # The low end is the lowest limit that can be chosen, not 0.
        box = self.make_box(memory_limit=2 * GB)
        self.assertEqual([end.text() for end in box.ends], ['256 M', '6 GB'])
        box.slider.resize(260, box.slider.sizeHint().height())
        self.assertGreater(box.slider.groove_center(), 0)
        self.assertLess(box.slider.groove_center(), box.slider.height())

    def test_odd_limit_shown_as_is(self):
        # A limit from --memory-limit between steps isn't changed until the
        # slider moves.
        box = self.make_box(memory_limit=int(1.3 * GB))
        self.assertEqual(box.value.text(), '1.3 GB')
        self.assertEqual(box.monitor.memory_limit, int(1.3 * GB))
        self.assertEqual(self.changes, [])

    def test_keyboard_applies_each_step(self):
        box = self.make_box(memory_limit=2 * GB)
        box.slider.setValue(9)
        self.assertEqual(box.monitor.memory_limit, 9 * MEMORY_STEP)
        self.assertEqual(self.changes, [9 * MEMORY_STEP])
        self.assertEqual(box.value.text(), '2.25 GB')

    def test_dragging_applies_on_release(self):
        box = self.make_box(memory_limit=2 * GB)
        box.slider.setSliderDown(True)
        box.slider.setValue(2)
        self.assertEqual(box.value.text(), '512 M')
        self.assertEqual(box.monitor.memory_limit, 2 * GB)
        self.assertEqual(self.changes, [])
        box.slider.setSliderDown(False)
        box.slider.sliderReleased.emit()  # pylint: disable=E1101
        self.assertEqual(box.monitor.memory_limit, GB // 2)
        self.assertEqual(self.changes, [GB // 2])
        points = GB // 2 // BYTES_PER_POINT // 2
        for e in box.monitor.entries:
            self.assertEqual(e.history.limit, points)

    def test_no_lower_than_a_step(self):
        box = self.make_box(memory_limit=2 * GB)
        box.slider.setValue(0)
        self.assertEqual(box.slider.value(), 1)
        self.assertEqual(box.monitor.memory_limit, MEMORY_STEP)

    def test_scale_rounded_up_to_whole_ticks(self):
        # 13.5 GB (an 18 GB Mac's): the scale goes to 14 GB so that the
        # ticks fall on whole GB, but the handle stops at 13.5 GB.
        box = self.make_box(max_bytes=13 * GB + GB // 2, memory_limit=GB)
        self.assertEqual(box.slider.maximum(), 56)
        self.assertEqual(box.slider.tickInterval(), 4)
        self.assertEqual(box.ends[1].text(), '13.5 GB')
        box.slider.setValue(56)
        self.assertEqual(box.slider.value(), 54)
        self.assertEqual(box.monitor.memory_limit, 54 * MEMORY_STEP)
        self.assertEqual(self.changes, [54 * MEMORY_STEP])

    def test_scale_with_wider_ticks(self):
        # 27 GB (a 36 GB Mac's), with ticks every 2 GB: the scale goes to
        # 28 GB.
        box = self.make_box(max_bytes=27 * GB)
        self.assertEqual(box.slider.maximum(), 112)
        self.assertEqual(box.slider.tickInterval(), 8)
        self.assertEqual(box.slider.value(), 108)

    def test_limit_above_the_slider(self):
        box = self.make_box(max_bytes=6 * GB, memory_limit=10 * GB)
        self.assertEqual(box.slider.maximum(), 40)
        self.assertEqual(box.value.text(), '10 GB')

    def test_no_limit(self):
        box = self.make_box()
        self.assertEqual(box.slider.value(), box.slider.maximum())
        self.assertEqual(box.value.text(), 'No limit')
        self.assertEqual(box.reach.text(), '')

    def test_history_limit(self):
        box = self.make_box(memory_limit=2 * GB, history_limit=512)
        self.assertFalse(box.slider.isEnabled())
        self.assertIn('512 points per sensor', box.value.text())


class TestMainWindowMemory(unittest.TestCase):
    def setUp(self):
        get_app()

    def test_saves_changes(self):
        qs = temp_settings(self)
        w  = MainWindow(scan_usb=False, qsettings=qs, memory_limit=2 * GB)
        self.addCleanup(self.destroy, w)
        w._show_settings()
        dialog = w.settings_dialog
        self.addCleanup(dialog.close)
        dialog.memory.slider.setValue(12)
        self.assertEqual(w.monitor.memory_limit, 3 * GB)
        self.assertEqual(settings.load_memory_limit(qs), 3 * GB)

    @staticmethod
    def destroy(w):
        w.shutdown()
        for rec in w.recorders.values():
            rec.close()
        w.deleteLater()
        QApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)
