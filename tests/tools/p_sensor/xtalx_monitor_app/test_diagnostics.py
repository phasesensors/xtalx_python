# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import datetime
import os
import signal
import sys
import tempfile
import tracemalloc
import unittest
from unittest import mock

from xtalx.tools.p_sensor.xtalx_monitor_app import diagnostics
from xtalx.tools.p_sensor.xtalx_monitor_app.diagnostics import (
    DumpOnSignal, capture_fd2, compare, dump, malloc_stats, object_counts)


NOW = datetime.datetime(2026, 12, 7, 18, 30, 5)


def read(directory, name):
    with open(os.path.join(directory, name), encoding='utf8') as f:
        return f.read()


class Allocated:
    '''
    Objects to find in a dump.
    '''


class DiagnosticsTestCase(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()  # pylint: disable=R1732
        self.addCleanup(tmp.cleanup)
        self.root = tmp.name
        # vmmap is slow, and only on macOS; see TestVmmap.
        patcher = mock.patch.object(diagnostics, 'vmmap_summary',
                                    return_value='vmmap here\n')
        patcher.start()
        self.addCleanup(patcher.stop)

    def trace(self):
        tracemalloc.start(2)
        self.addCleanup(tracemalloc.stop)


class TestParts(unittest.TestCase):
    def test_capture_fd2(self):
        def write():
            os.write(2, b'to fd 2\n')
        before = os.fstat(2)
        self.assertEqual(capture_fd2(write), 'to fd 2\n')
        # fd 2 is back where it was.
        after = os.fstat(2)
        self.assertEqual((after.st_dev, after.st_ino),
                         (before.st_dev, before.st_ino))

    @unittest.skipUnless(hasattr(sys, '_debugmallocstats'), 'CPython only')
    def test_malloc_stats(self):
        self.assertIn('arenas', malloc_stats())

    @unittest.skipUnless(hasattr(sys, '_debugmallocstats'), 'CPython only')
    def test_malloc_stats_while_tracing(self):
        tracemalloc.start()
        self.addCleanup(tracemalloc.stop)
        self.assertTrue(malloc_stats().startswith(
            'No arena statistics: tracemalloc is tracing.'))

    def test_object_counts(self):
        keep = [Allocated() for _ in range(1000)]
        rows = {name: (count, size) for name, count, size in object_counts()}
        count, size = rows['Allocated']
        self.assertGreaterEqual(count, len(keep))
        self.assertGreater(size, 0)
        sizes = [size for _, _, size in object_counts()]
        self.assertEqual(sizes, sorted(sizes, reverse=True))


class TestDump(DiagnosticsTestCase):
    def test_without_tracemalloc(self):
        d = dump(['sensor X: 12 points'], self.root, NOW)
        self.assertEqual(d, os.path.join(self.root, '20261207-183005'))
        summary = read(d, 'summary.txt')
        self.assertIn('sensor X: 12 points', summary)
        self.assertIn('allocated blocks: ', summary)
        self.assertIn('tracemalloc: off', summary)
        self.assertEqual(read(d, 'vmmap.txt'), 'vmmap here\n')
        self.assertIn(' dict\n', read(d, 'objects.txt'))
        self.assertTrue(os.path.exists(os.path.join(d, 'mallocstats.txt')))
        self.assertFalse(os.path.exists(
            os.path.join(d, diagnostics.SNAPSHOT_NAME)))

    def test_names_unique(self):
        d1 = dump((), self.root, NOW)
        d2 = dump((), self.root, NOW)
        self.assertEqual(d2, d1 + '-2')

    def test_tracemalloc(self):
        self.trace()
        d = dump((), self.root, NOW)
        self.assertIn('tracemalloc: 2 frames', read(d, 'summary.txt'))
        self.assertTrue(os.path.exists(
            os.path.join(d, diagnostics.SNAPSHOT_NAME)))
        self.assertIn(' entries, ', read(d, 'tracemalloc_lines.txt'))
        self.assertIn(' entries, ', read(d, 'tracemalloc_tracebacks.txt'))

    def test_compare_finds_growth(self):
        self.trace()
        old = dump((), self.root, NOW)
        keep = [Allocated() for _ in range(10000)]
        new = dump((), self.root, NOW)
        text = compare(old, new)
        # The comprehension above is the top grower.
        first = text.splitlines()[1]
        self.assertIn(os.path.basename(__file__), first)
        self.assertEqual(len(keep), 10000)
        self.assertIn(os.path.basename(__file__),
                      compare(old, new, 'traceback'))


@unittest.skipUnless(hasattr(signal, 'SIGUSR1'), 'needs SIGUSR1')
class TestDumpOnSignal(DiagnosticsTestCase):
    def setUp(self):
        super().setUp()
        self.scheduled = []
        self.logged    = []

    def make(self):
        d = DumpOnSignal(lambda: ['state'], self.scheduled.append, self.root,
                         self.logged.append)
        self.addCleanup(d.shutdown)
        return d

    def test_signal_schedules_a_dump(self):
        previous = signal.getsignal(signal.SIGUSR1)
        d = self.make()
        os.kill(os.getpid(), signal.SIGUSR1)
        # The handler only schedules the dump.
        self.assertEqual(self.scheduled, [d.dump])
        self.assertEqual(os.listdir(self.root), [])
        directory = self.scheduled[0]()
        self.assertEqual(os.listdir(self.root),
                         [os.path.basename(directory)])
        self.assertIn('state', read(directory, 'summary.txt'))
        self.assertTrue(self.logged[0].startswith(
            'Diagnostics written to %s' % directory))

        d.shutdown()
        d.shutdown()
        self.assertIs(signal.getsignal(signal.SIGUSR1), previous)

    def test_nothing_after_shutdown(self):
        d = self.make()
        d.shutdown()
        self.assertIsNone(d.dump())
        self.assertEqual(os.listdir(self.root), [])

    def test_failure_is_logged(self):
        d = self.make()
        with mock.patch.object(diagnostics, 'dump',
                               side_effect=OSError('disk full')):
            self.assertIsNone(d.dump())
        self.assertIn('disk full', self.logged[0])


@unittest.skipUnless(sys.platform == 'darwin', 'macOS only')
class TestVmmap(unittest.TestCase):
    def test_vmmap_summary(self):
        self.assertIn('Physical footprint', diagnostics.vmmap_summary())


class TestMain(DiagnosticsTestCase):
    def test_usage(self):
        with mock.patch('sys.stderr'):
            self.assertEqual(diagnostics.main([]), 2)
