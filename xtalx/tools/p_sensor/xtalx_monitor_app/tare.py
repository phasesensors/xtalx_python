# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Taring: drawing every series shifted so that its leftmost visible point is
at 0, so that the sensors' drift relative to one another shows even when
their readings sit far apart.  The shift is a glotlib2 series transform, so
the data itself is never touched.

Switching taring on or off is animated over TARE_SECS, in screen space:
every point moves in a straight line at a steady speed from where it is
drawn untared to where it is drawn tared.  This module holds the arithmetic;
PlotPanel applies it to the plots.
'''
import numpy as np


TARE_SECS = 0.25

# How many points to look at first when stepping over a gap of NaNs; each
# further look doubles it.
_CHUNK = 64


def _first_finite(Y, i):
    '''
    Returns the index of the first finite value in Y at or after index i, or
    None.  Looks at growing chunks, so a short gap costs little however long
    Y is.
    '''
    n     = len(Y)
    chunk = _CHUNK
    while i < n:
        f = np.isfinite(Y[i:i + chunk])
        if f.any():
            return i + int(np.argmax(f))
        i     += chunk
        chunk *= 2
    return None


def _last_finite(Y, i):
    '''
    Returns the index of the last finite value in Y before index i, or None.
    '''
    chunk = _CHUNK
    while i > 0:
        j = max(i - chunk, 0)
        f = np.isfinite(Y[j:i])
        if f.any():
            return i - 1 - int(np.argmax(f[::-1]))
        i      = j
        chunk *= 2
    return None


def tare_value(vertices, l):
    '''
    Returns the y value that a series is tared to when the plot's left edge
    is at x = l, or None if the series has no finite y values.  vertices is
    an N x 2 array sorted by x.

    It is the y of the series' leftmost visible point: the first finite one
    at or after l, found by binary search and then stepping past any NaNs,
    which mark readings out of range and disconnections.  If there is none,
    for example when the view is panned past the end of the data, it is the
    last finite one.
    '''
    Y = vertices[:, 1]
    i = int(np.searchsorted(vertices[:, 0], l, side='left'))
    j = _first_finite(Y, i)
    if j is None:
        j = _last_finite(Y, i)
    return None if j is None else float(Y[j])


def view_at(s, untared, tared):
    '''
    Returns the vertical bounds, (bottom, top), that the animation shows a
    fraction s of the way from untared to tared.  untared and tared are the
    vertical bounds shown in each state.

    A point at y is drawn at height (y - b) / h within a view of bottom b and
    height h, so for every point to move in a straight line on screen, 1 / h
    moves in a straight line.  The bottom only sets the tick labels: each
    series' shift, from animated_shift(), places it on screen.
    '''
    (bu, tu), (bt, tt) = untared, tared
    b = bu + s * (bt - bu)
    h = 1 / ((1 - s) / (tu - bu) + s / (tt - bt))
    return b, b + h


def animated_shift(y0, s, untared, tared, view):
    '''
    Returns the vertical shift for a series tared to y0, a fraction s of the
    way through the animation from untared to tared, when the plot shows
    view, as (bottom, top).

    The series' tare point moves in a straight line, as a fraction of the
    view's height, from where it is drawn untared in the untared view to
    where 0 is drawn in the tared view.  The shift puts it there in the view
    actually shown, which follows view_at() but may lag it by a frame.
    '''
    (bu, tu), (bt, tt) = untared, tared
    b, t = view
    v0   = (y0 - bu) / (tu - bu)
    v1   = -bt / (tt - bt)
    v    = v0 + s * (v1 - v0)
    return b + v * (t - b) - y0


class TareAnimation:
    '''
    The progress of switching taring on or off.  tared is the state being
    switched to, or the state reached once the animation is over.  The
    progress, t in [0, TARE_SECS], moves at 1 s/s towards TARE_SECS while
    taring and towards 0 while untaring; s is t / TARE_SECS as of the latest
    update(), so it is exactly 0 untared and exactly 1 tared.  Times are in
    seconds, from time.monotonic() or any other clock.
    '''
    def __init__(self):
        self.tared       = False
        self.s           = 0
        self.animating   = False
        self.anchor_t    = 0
        self.anchor_time = 0

    def update(self, now):
        '''
        Brings s up to date, ending the animation once it gets there.
        '''
        direction = 1 if self.tared else -1
        t = self.anchor_t + direction * (now - self.anchor_time)
        t = min(max(t, 0), TARE_SECS)
        self.s = t / TARE_SECS
        if t == (TARE_SECS if self.tared else 0):
            self.animating = False

    def toggle(self, now):
        '''
        Switches to the other state, reversing from wherever the animation
        got to if it is running.  Returns the state being left, False for
        untared and True for tared, or None if it was left mid-animation.
        '''
        if self.animating:
            self.update(now)
        leaving = {0: False, 1: True}.get(self.s)

        self.anchor_t    = self.s * TARE_SECS
        self.anchor_time = now
        self.tared       = not self.tared
        self.animating   = True
        self.update(now)
        return leaving
