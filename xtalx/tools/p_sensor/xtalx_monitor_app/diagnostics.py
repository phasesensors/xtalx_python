# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Diagnostics for finding what holds the monitor's memory in a long run.

Sending the monitor SIGUSR1 (not on Windows) writes a dump into a new
directory under ~/.xtalx/diagnostics, named after the time:

    pkill -USR1 -f -- '-m xtalx.tools.p_sensor.xtalx_monitor_app'

(Matching only "xtalx_monitor_app" would also signal its database daemons,
which SIGUSR1 kills.)  A dump holds:

    summary.txt     the app's own state, and Python's allocated block count
    vmmap.txt       macOS's vmmap --summary of the process
    mallocstats.txt CPython's small-object allocator: arenas, pools and
                    blocks per size class, which tell live objects from
                    mostly empty arenas (only without tracemalloc)
    objects.txt     the objects the garbage collector tracks, by type
    tracemalloc.*   if tracemalloc is tracing: what allocated the live
                    memory, by line and by traceback, and the raw snapshot

tracemalloc traces only what is allocated after it starts, so start it
with the process, e.g. PYTHONTRACEMALLOC=2 for two frames per traceback:

    open --env PYTHONTRACEMALLOC=2 -a "XtalX Monitor"

While tracemalloc traces, CPython can't report its arenas.  Then compare
the memory tracemalloc traces (summary.txt) with the untagged VM_ALLOCATE
regions in vmmap.txt, where CPython's 1 MiB arenas are: arenas that grow
while the traced memory doesn't are mostly empty.

To see what grew between two dumps:

    python3 -m xtalx.tools.p_sensor.xtalx_monitor_app.diagnostics OLD NEW

Taking a dump itself allocates memory, the tracemalloc snapshot most of
all (a tuple per traced block), so the cheaper parts are written first.
'''
import collections
import contextlib
import datetime
import gc
import os
import platform
import signal
import subprocess
import sys
import tempfile
import time
import tracemalloc

from xtalx.daemons.base import XTALX_PRIV_DIR


DIAGNOSTICS_DIR = os.path.join(XTALX_PRIV_DIR, 'diagnostics')
SNAPSHOT_NAME   = 'tracemalloc.snapshot'
TOP_LINES       = 100
TOP_TRACEBACKS  = 30
VMMAP_TIMEOUT   = 60


def capture_fd2(func):
    '''
    Calls func with file descriptor 2 (C's stderr) sent to a temporary file,
    and returns what was written there.  sys._debugmallocstats() writes to
    it.  Anything another thread writes to stderr meanwhile lands there too.
    '''
    sys.stderr.flush()
    with tempfile.TemporaryFile(mode='w+b') as f:
        saved = os.dup(2)
        try:
            os.dup2(f.fileno(), 2)
            func()
        finally:
            os.dup2(saved, 2)
            os.close(saved)
        f.seek(0)
        return f.read().decode(errors='replace')


def malloc_stats():
    '''
    Returns CPython's small-object allocator statistics, or a note if this
    Python can't give them.  The arenas, pools and blocks are left out
    while tracemalloc traces, as it wraps the allocator.
    '''
    if not hasattr(sys, '_debugmallocstats'):
        return 'sys._debugmallocstats() is not available.\n'
    text = capture_fd2(sys._debugmallocstats)
    if tracemalloc.is_tracing():
        text = ('No arena statistics: tracemalloc is tracing.  See the '
                'diagnostics module.\n\n' + text)
    return text


def object_counts():
    '''
    Returns (type name, count, bytes) for the objects the garbage collector
    tracks, largest total first.  Objects that hold no references (floats,
    ints, strings, bytes) aren't tracked, so aren't counted; tracemalloc
    sees them.  bytes is sys.getsizeof(), so doesn't include what an object
    refers to.
    '''
    counts = collections.Counter()
    sizes  = collections.Counter()
    for o in gc.get_objects():
        name = type(o).__qualname__
        counts[name] += 1
        try:
            sizes[name] += sys.getsizeof(o)
        except TypeError:
            pass
    return sorted(((n, counts[n], sizes[n]) for n in counts),
                  key=lambda r: (-r[2], -r[1], r[0]))


def vmmap_summary():
    '''
    Returns macOS's vmmap --summary of this process, or a note elsewhere or
    if it fails.
    '''
    if sys.platform != 'darwin':
        return 'vmmap is only available on macOS.\n'
    try:
        r = subprocess.run(['vmmap', '--summary', str(os.getpid())],
                           capture_output=True, text=True,
                           timeout=VMMAP_TIMEOUT, check=False)
    except (OSError, subprocess.SubprocessError) as e:
        return 'vmmap failed: %s\n' % e
    return r.stdout + r.stderr


def _log(text):
    # Flushed, as stdout may be a file, which Python buffers.
    print(text, flush=True)


def _write(directory, name, text):
    with open(os.path.join(directory, name), 'w', encoding='utf8') as f:
        f.write(text)


def _frames(traceback):
    # Not Traceback.format(), which would read the source files into
    # linecache.
    return ['    %s:%d' % (f.filename, f.lineno) for f in traceback]


def _stats_text(stats, limit):
    lines = ['%d entries, %.1f MB in all' %
             (len(stats), sum(s.size for s in stats) / 2**20)]
    for s in stats[:limit]:
        lines.append(str(s))
        if len(s.traceback) > 1:
            lines.extend(_frames(s.traceback))
    return '\n'.join(lines) + '\n'


def dump(summary_lines=(), root=DIAGNOSTICS_DIR, now=None):
    '''
    Writes a dump into a new directory under root, named after now (a
    datetime, by default the current time), and returns its path.
    summary_lines are the app's own lines for summary.txt.
    '''
    now = now or datetime.datetime.now()
    directory = os.path.join(root, now.strftime('%Y%m%d-%H%M%S'))
    n = 1
    while os.path.exists(directory):
        n += 1
        directory = os.path.join(root, now.strftime('%Y%m%d-%H%M%S') +
                                 '-%d' % n)
    os.makedirs(directory)

    summary = ['time: %s' % now.isoformat(timespec='seconds'),
               'pid: %d' % os.getpid(),
               'python: %s' % sys.version.replace('\n', ' '),
               'platform: %s' % platform.platform(),
               'allocated blocks: %d' % sys.getallocatedblocks()]
    tracing = tracemalloc.is_tracing()
    if tracing:
        current, peak = tracemalloc.get_traced_memory()
        summary += ['tracemalloc: %d frames, traced %.1f MB (peak %.1f MB), '
                    'own use %.1f MB' %
                    (tracemalloc.get_traceback_limit(), current / 2**20,
                     peak / 2**20,
                     tracemalloc.get_tracemalloc_memory() / 2**20)]
    else:
        summary += ['tracemalloc: off']
    summary += list(summary_lines)
    _write(directory, 'summary.txt', '\n'.join(summary) + '\n')
    _write(directory, 'vmmap.txt', vmmap_summary())
    _write(directory, 'mallocstats.txt', malloc_stats())

    rows = object_counts()
    _write(directory, 'objects.txt',
           '%d tracked objects, %.1f MB by getsizeof\n' %
           (sum(r[1] for r in rows), sum(r[2] for r in rows) / 2**20) +
           ''.join('%12d %10.1f KB  %s\n' % (c, b / 1024, n)
                   for n, c, b in rows))

    if tracing:
        snapshot = tracemalloc.take_snapshot()
        snapshot.dump(os.path.join(directory, SNAPSHOT_NAME))
        _write(directory, 'tracemalloc_lines.txt',
               _stats_text(snapshot.statistics('lineno'), TOP_LINES))
        _write(directory, 'tracemalloc_tracebacks.txt',
               _stats_text(snapshot.statistics('traceback'), TOP_TRACEBACKS))
    return directory


def compare(old_dir, new_dir, key='lineno', limit=TOP_LINES):
    '''
    Returns, as text, what grew most between the tracemalloc snapshots in
    two dumps, grouped by key ('lineno', 'filename' or 'traceback').
    '''
    old = tracemalloc.Snapshot.load(os.path.join(old_dir, SNAPSHOT_NAME))
    new = tracemalloc.Snapshot.load(os.path.join(new_dir, SNAPSHOT_NAME))
    diff = new.compare_to(old, key)
    lines = ['%s -> %s, by %s' % (old_dir, new_dir, key)]
    for d in diff[:limit]:
        lines.append(str(d))
        if key == 'traceback':
            lines.extend(_frames(d.traceback))
    return '\n'.join(lines) + '\n'


class DumpOnSignal:
    '''
    Writes a dump() whenever the process gets SIGUSR1, until shutdown().
    summary is called for the app's own summary lines.  schedule(f) must
    arrange for f to be called soon from the main thread's event loop, e.g.
    lambda f: QTimer.singleShot(0, f), so the dump runs between events
    rather than inside whatever Python code the signal interrupted.
    Python runs signal handlers only when the interpreter runs, so a dump
    waits for the app's next Python callback, such as a timer.

    Does nothing where there is no SIGUSR1 (Windows).
    '''
    def __init__(self, summary, schedule, root=DIAGNOSTICS_DIR,
                 log=None):
        self.summary  = summary
        self.schedule = schedule
        self.root     = root
        self.log      = log or _log
        self.previous = None
        self.active   = hasattr(signal, 'SIGUSR1')
        if self.active:
            self.previous = signal.signal(signal.SIGUSR1, self._signalled)

    def _signalled(self, _signum, _frame):
        if self.active:
            self.schedule(self.dump)

    def dump(self):
        '''
        Writes a dump now, and logs where.
        '''
        if not self.active:
            return None
        t0 = time.monotonic()
        try:
            directory = dump(self.summary(), self.root)
        except Exception as e:  # pylint: disable=broad-except
            self.log('Writing diagnostics failed: %r' % e)
            return None
        self.log('Diagnostics written to %s in %.1f s' %
                 (directory, time.monotonic() - t0))
        return directory

    def shutdown(self):
        '''
        Puts back the previous SIGUSR1 handler.  Safe to call more than once.
        '''
        if self.active:
            self.active = False
            signal.signal(signal.SIGUSR1, self.previous)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        print('usage: python3 -m %s OLD_DUMP NEW_DUMP' % __spec__.name,
              file=sys.stderr)
        return 2
    with contextlib.suppress(BrokenPipeError):
        sys.stdout.write(compare(argv[0], argv[1], 'lineno'))
        sys.stdout.write('\n')
        sys.stdout.write(compare(argv[0], argv[1], 'traceback',
                                 TOP_TRACEBACKS))
    return 0


if __name__ == '__main__':
    sys.exit(main())
