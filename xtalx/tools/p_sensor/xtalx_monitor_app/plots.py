# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The plots, in one glotlib2 context.

Everything here runs in the Qt main thread; glotlib2 defers the GPU uploads
to the next paint.
'''
import datetime
import math
import time

import numpy as np
from PySide6.QtCore import QEvent, QObject, Qt, Signal

import glotlib2
import glotlib2.pyside6
from glotlib2 import constants, matrix
from glotlib2.label import Label

from .tare import TareAnimation, animated_shift, tare_value, view_at


# Multisampling (antialiasing) samples per pixel by default; 0 turns it off.
# It smooths the lines and text, but multiplies the cost of every pixel the
# series cover: several times as long a frame for a long, noisy recording
# that fills its plot.
MSAA = 4

# While following, the plots show the last follow_secs seconds up to the
# newest data (by default FOLLOW_SECS), and then a gap of FOLLOW_PAD times
# that, so it's clear the data shown is up to date.  glotlib2 snaps to 1.05
# times the data's span, leaving 2.5% of it each side; following leaves the
# same.
FOLLOW_SECS = 300
FOLLOW_PAD  = 0.025

CROSSHAIR_COLOR = (0.5, 0.75, 0.5, 1)
ZERO_COLOR      = (0.85, 0.85, 0.85, 1)
READOUT_SIZE    = 36

MODE_VALUES = 'values'
MODE_FREQS  = 'freqs'

# How often the tare animation updates.
ANIMATION_FPS = 60


class PlotSpec:
    '''
    What one plot shows: a Sample field, its axis label, the %-format for
    the large readout and the plot's initial vertical limits.
    '''
    def __init__(self, field, label, fmt, y_limits):
        self.field    = field
        self.label    = label
        self.fmt      = fmt
        self.y_limits = y_limits


# Each mode shows two plots, one above the other.
MODES = {
    MODE_VALUES: (PlotSpec('pressure_psi', 'Pressure (PSI)', '%.4f PSI',
                           (0, 20)),
                  PlotSpec('temp_c', 'Temperature (°C)',
                           '%.4f °C', (20, 25))),
    MODE_FREQS:  (PlotSpec('pressure_freq', 'Pressure (Hz)',
                           '%.4f Hz', (48000, 52000)),
                  PlotSpec('temp_freq', 'Temperature (Hz)',
                           '%.4f Hz', (261000, 263000))),
}


def wall_time_text(t0_ns, t):
    '''
    Returns the local date and time t seconds after t0_ns (nanoseconds
    since the epoch), to the tenth of a second, as "YYYY-MM-DD
    HH:MM:SS.s".  It rounds first, so 59.96 s shows as the next minute.
    '''
    tenths      = round(t0_ns / 1e8 + t * 10)
    secs, tenth = divmod(tenths, 10)
    return '%s.%d' % (datetime.datetime.fromtimestamp(secs)
                      .strftime('%Y-%m-%d %H:%M:%S'), tenth)


def tared_label(label):
    return 'Tared ' + label[0].lower() + label[1:]


# Shown for a value that is being dropped because of the Filtering settings.
FILTERING = 'Filtering'

# Shown for a value that the sensor needs a calibration to give.
NO_CALIBRATION = 'No calibration'


def value_text(fmt, v, y0=None):
    '''
    Returns the large readout's text for the value v: formatted with fmt, or
    relative to y0 if given (when the plot is tared), or what is wrong with
    it.  Only a frequency can be infinite (see history.Sample).
    '''
    if math.isnan(v):
        return 'Out of range'
    if math.isinf(v):
        return 'Overflow' if v > 0 else 'Underflow'
    if y0 is not None:
        return fmt.replace('%', '%+', 1) % (v - y0)
    return fmt % v


class MouseReadout:
    '''
    What's under the mouse in a plot: wall_time, the local date and time as
    wall_time_text() gives it, t, the seconds since the monitor started,
    and the plot's quantity, label (e.g. "Pressure (PSI)"), and its value.
    '''
    def __init__(self, wall_time, t, label, value):
        self.wall_time = wall_time
        self.t         = t
        self.label     = label
        self.value     = value

    def __eq__(self, other):
        return (isinstance(other, MouseReadout) and
                vars(self) == vars(other))

    def __repr__(self):
        return 'MouseReadout(%r, %r, %r, %r)' % (self.wall_time, self.t,
                                                 self.label, self.value)


def _fit_limits(lo, hi):
    '''
    Pads the data range [lo, hi] by 5% on each side, or by 0.5 if it is a
    single value.
    '''
    if hi == lo:
        return lo - 0.5, hi + 0.5
    pad = (hi - lo) * 0.05
    return lo - pad, hi + pad


class PlotPanel(QObject, glotlib2.GLContextDelegate):
    '''
    Pressure on top and temperature underneath, against time in seconds
    since the monitor started, either as converted values or as crystal
    frequencies.  The two modes are four plots, each mode's pair stacked on
    top of the other's; switching modes shows one pair and hides the other.
    Every plot holds all the data, so switching is instant, and each plot
    keeps its own vertical bounds.  All four share one time axis, so both
    modes always show the same time span.

    Each sensor has a series in every plot, in the same colour, which
    glotlib2 picks from its palette.

    The plots follow the newest data, showing the last follow_secs seconds
    with a small gap after them (FOLLOW_PAD) and fitting the vertical axes
    to the visible data, until the user pans, zooms or snaps (space bar) a
    plot.  Pressing F or Home follows again.  Only the shown plots are
    fitted; a mode switch fits the others as it shows them, if following
    has moved on since they were hidden.
    Pressing V fits the vertical axis of the plot under the mouse to the
    data in the time span it shows, leaving the time span alone.

    Pressing T switches taring on or off for the plot under the mouse, so
    that, say, pressure can be tared to watch its drift while temperature
    still shows its real values.  Tared, each series in the plot is drawn
    shifted so that its leftmost visible point is at 0, where a faint line
    shows where a sensor that hasn't drifted lies; panning, and following,
    re-tare to the new left edge.  Switching is animated, each point moving
    in a straight line on screen.  While following, each state shows its
    data fitted vertically; otherwise the plot returns to the vertical
    bounds it had when that state was last left, or fits its data the first
    time.

    When exactly one sensor is shown, its latest values also appear in
    large text in the corner of each plot, tared in a tared plot.
    '''
    # A MouseReadout as the mouse moves over a plot, None when it leaves.
    mouse_data = Signal(object)

    # Pixel margins: left/right/bottom/top of the whole widget and the gap
    # between the plots.
    M_L, M_R, M_B, M_T = 90, 14, 44, 14
    GAP_Y              = 54

    def __init__(self, msaa=MSAA, t0_ns=None, follow_secs=FOLLOW_SECS):
        QObject.__init__(self)
        # The time that x = 0 stands for, in nanoseconds since the epoch.
        self.t0_ns       = time.time_ns() if t0_ns is None else t0_ns
        self.follow_secs = follow_secs
        self.widget    = glotlib2.pyside6.GLWidgetFocusable(msaa or None,
                                                            delegate=self)
        self.ctx       = self.widget.ctx
        self.mode      = MODE_VALUES
        self.series    = {}
        # The history generation each sensor's series were last loaded from
        # (see model.History).
        self.loaded    = {}
        # The number of points each sensor's series have room reserved for,
        # if any (see _reserve()).
        self.reserved  = {}
        self.following = True
        self.readout   = None

        # Taring, per plot.  tares maps each plot to its TareAnimation.
        # shifts maps each series to the vertical shift its transform
        # applies, or None for no transform.  views maps each plot to its
        # latest vertical bounds: those the tare animation last asked for, or
        # the plot's own once they change.  saved_views[p][tared] holds the
        # bounds to return to in that state, or None to fit the data.
        # anim_views holds each plot's (untared, tared) bounds as of its
        # latest animation frame.
        self.tares       = {}
        self.shifts      = {}
        self.views       = {}
        self.saved_views = {}
        self.anim_views  = {}

        # The hidden plots that following has left unfitted (see
        # _follow_fit()).
        self.unfitted = set()

        # plots[mode] is that mode's (top, bottom) pair; specs maps each
        # plot to its PlotSpec.  all_plots[0]'s time axis is shared.
        self.plots     = {}
        self.specs     = {}
        self.all_plots = []
        for mode, specs in MODES.items():
            pair = []
            for spec in specs:
                sharex = self.all_plots[0].x_axis if self.all_plots else None
                b, t   = spec.y_limits
                p      = self.ctx.add_plot((0.1, 0.1, 0.9, 0.9),
                                           limits=(0, b,
                                                   self.follow_width(), t),
                                           sharex=sharex)
                p.set_x_label('Time (s)')
                p.set_y_label(spec.label)
                if mode != self.mode:
                    p.hide()
                self.specs[p]       = spec
                self.tares[p]       = TareAnimation()
                self.views[p]       = spec.y_limits
                self.saved_views[p] = [None, None]
                self.all_plots.append(p)
                pair.append(p)
            self.plots[mode] = tuple(pair)

        # glotlib2 draws a plot's artists in the order they were added, so
        # the zero lines go behind the sensors' series, added later.
        self.zero_lines = {p: p.add_hline(0, color=ZERO_COLOR,
                                          visible=False)
                           for p in self.all_plots}
        self.vlines     = {p: p.add_vline(0, color=CROSSHAIR_COLOR,
                                          visible=False)
                           for p in self.all_plots}

        # One readout per row, showing the current mode's values.  Plain
        # Labels, placed in pixels by _relayout(): a FlexLabel can't be
        # moved before the context has a size.
        font = self.ctx.faces.vera_bold(READOUT_SIZE)
        self.readout_labels = [Label(self.ctx, (0, 0), '', anchor='NE',
                                     font=font)
                               for _ in range(2)]

        self.widget.installEventFilter(self)
        self.widget.gl_widget.installEventFilter(self)

    def visible_plots(self):
        return self.plots[self.mode]

    # Sensors.
    def add_entry(self, entry):
        '''
        Adds a sensor's series, with any history it already has, and sets
        entry.color to the colour glotlib2 picked for it.
        '''
        # A sensor's times never go backwards (see model.SensorEntry), so
        # the series can be sorted-X ones: glotlib2 then draws only what's
        # in view, and a reduction of it when it's zoomed out, so a long
        # recording draws as quickly as a short one.
        first  = self.all_plots[0].add_lines(width=1, sorted_x=True)
        series = {self.all_plots[0]: first}
        for p in self.all_plots[1:]:
            series[p] = p.add_lines(width=1, color=first.color,
                                    sorted_x=True)
        entry.color        = first.color
        self.series[entry] = series

        self._load(entry)
        self.set_visible(entry, entry.visible)

    def remove_entry(self, entry):
        '''
        Removes a sensor's series from the plots.
        '''
        for p, s in self.series.pop(entry).items():
            p.remove_series(s)
            self.shifts.pop(s, None)
        self.loaded.pop(entry, None)
        self.reserved.pop(entry, None)
        self._refit()

    def set_visible(self, entry, visible):
        for s in self.series[entry].values():
            if visible:
                s.show()
            else:
                s.hide()
        self._refit()

    def _refit(self):
        '''
        While following, fits the plots to the sensors shown now, rather than
        at the next tick, so that the series and the bounds that fit them
        change in the same frame.
        '''
        if self.following:
            self._follow_fit()

    def _load(self, entry):
        '''
        Sets entry's series, in every plot, to its history.
        '''
        h = entry.history
        X = h.column('t')
        self._reserve(entry)
        for p, s in self.series[entry].items():
            s.set_x_y_data(X, h.column(self.specs[p].field))
        self.loaded[entry] = h.generation
        # The tare point can move with the data.
        self._place_entry(entry)

    def _reserve(self, entry):
        '''
        Called before entry's series are loaded or appended to, to hold as
        many points as its history.  Once that is more than half of the
        history's limit plus its slack, reserves room for exactly that many
        points in every series, unless they already have room for as many.

        glotlib2 grows a series' vertex array, GL buffer and level-of-detail
        pyramid to the next power of two above what they need, so up to
        twice that, unless reserved.  Nothing ever shrinks, though, so the
        reserve waits: each sensor's share of memory falls as the others
        connect, and reserving at once would leave the first sensor room
        for all of it.  Until the series hold more than half the size,
        doubling keeps them within it.  The reserve comes before the series
        grow, as growing past half the size can itself overshoot it: a
        reload, or a large batch of points, can jump past the last power of
        two within it.
        '''
        h = entry.history
        if h.limit is None:
            return
        size = h.limit + h.SLACK
        if 2 * len(h) <= size or size <= self.reserved.get(entry, 0):
            return
        for s in self.series[entry].values():
            s.reserve(size)
        self.reserved[entry] = size

    def set_follow_secs(self, follow_secs):
        '''
        Follows the last follow_secs of data, following again if the user
        had stopped.
        '''
        self.follow_secs = follow_secs
        self.follow()

    def append(self, entry, samples):
        '''
        Appends new samples, which are already in the sensor's history, to
        its series in every plot, shown or not.  If older readings were
        thinned or dropped since the series were loaded, reloads them
        instead.
        '''
        if self.loaded.get(entry) != entry.history.generation:
            self._load(entry)
            return
        if not samples:
            return
        self._reserve(entry)
        # From the history, which holds no infinite values.
        h = entry.history
        n = len(samples)
        X = h.column('t')[-n:]
        for p, s in self.series[entry].items():
            s.append_x_y_data(X, h.column(self.specs[p].field)[-n:])

        # New data can move the tare point, e.g. when the series had none at
        # or after the left edge.
        self._place_entry(entry)

    def set_mode(self, mode):
        '''
        Switches between MODE_VALUES and MODE_FREQS.
        '''
        if mode == self.mode:
            return
        for p in self.plots[self.mode]:
            p.hide()
            self.vlines[p].hide()
        self.mode = mode
        for p in self.plots[self.mode]:
            p.show()
        # Following fits only the shown plots.  Fit the new ones to the
        # data now, in the frame that shows them, if following has moved
        # on while they were hidden.  A tare animation sets its plot's
        # vertical bounds itself until it ends.
        self._fit_y([p for p in self.plots[self.mode]
                     if p in self.unfitted and not self.tares[p].animating])
        self.update_readout(self.readout)

    # Large readout.
    def update_readout(self, entry):
        '''
        Shows entry's latest values in large text, or hides the readout if
        entry is None.
        '''
        self.readout = entry
        if entry is None:
            texts = ('', '')
        elif not entry.connected:
            texts = ('Disconnected', 'Disconnected')
        else:
            # A reading from before the sensor connected isn't shown.
            s       = None if entry.awaiting else entry.latest()
            dropped = entry.dropped_fields()
            l       = self.all_plots[0].x_axis.min
            texts   = []
            for p in self.visible_plots():
                spec = self.specs[p]
                if spec.field in entry.uncalibrated:
                    # Even while it is being dropped, as it would be missing
                    # anyway.
                    texts.append(NO_CALIBRATION)
                    continue
                if spec.field in dropped:
                    texts.append(FILTERING)
                    continue
                if s is None:
                    texts.append('')
                    continue
                y0 = None
                if self.tares[p].tared:
                    # If the latest value is finite the series holds it, so
                    # it has a tare value.
                    y0 = tare_value(self.series[entry][p].vertices, l)
                texts.append(value_text(spec.fmt, getattr(s, spec.field),
                                        y0))
        # Setting a label's text redraws everything, even if it's the same.
        for l, text in zip(self.readout_labels, texts):
            if l.text != text:
                l.set_text(text)

    # Following the newest data.
    def follow(self):
        '''
        Follows the newest data again.  Following fits the data, so the
        vertical bounds saved for each tare state are forgotten.
        '''
        self.following = True
        for saved in self.saved_views.values():
            saved[:] = [None, None]

    def follow_width(self):
        return self.follow_secs * (1 + FOLLOW_PAD)

    def _follow_x_limits(self, t):
        '''
        Returns the time span to show while following, at time t: from 0
        until the data fills follow_secs, then the last follow_secs of data
        and the gap after it.
        '''
        w = self.follow_width()
        r = max(t + self.follow_secs * FOLLOW_PAD, w)
        return r - w, r

    def tick(self, t):
        '''
        Called after new data arrives; t is the current time.  If following,
        moves the time span along and fits the shown plots' vertical axes.
        '''
        if not self.following:
            return
        l, r = self._follow_x_limits(t)
        self.all_plots[0].set_x_lim(l, r)
        self._follow_fit(l, r)

    def _follow_fit(self, l=None, r=None):
        '''
        Fits the shown plots' vertical axes while following, as _fit_y()
        does, except for those whose tare animation is setting their bounds
        until it ends.  The hidden plots are left alone, to save the work,
        and noted in unfitted for set_mode() to fit once they're shown.
        '''
        shown = self.visible_plots()
        self.unfitted.update(p for p in self.all_plots if p not in shown)
        self._fit_y([p for p in shown if not self.tares[p].animating], l, r)

    def _x_lim(self):
        x_axis = self.all_plots[0].x_axis
        return x_axis.min, x_axis.max

    def _data_range(self, p, tared, l, r):
        '''
        Returns the (min, max) of the visible sensors' data in plot p
        between times l and r, as drawn untared or fully tared to time l, or
        None if there is no data there.
        '''
        lo = math.inf
        hi = -math.inf
        for series in self.series.values():
            s = series[p]
            if not s.visible or s.npoints() == 0:
                continue
            yr = s.y_range(l, r)
            if yr is None:
                continue
            # Taring only shifts a series, so it shifts its range too.
            shift = -tare_value(s.vertices, l) if tared else 0
            lo    = min(lo, yr[0] + shift)
            hi    = max(hi, yr[1] + shift)
        return (lo, hi) if lo <= hi else None

    def _fit(self, p, tared, l, r):
        '''
        Returns the vertical bounds that fit plot p's data between times l
        and r, untared or fully tared, or None if there is no data there.
        '''
        yr = self._data_range(p, tared, l, r)
        return None if yr is None else _fit_limits(*yr)

    def _fit_y(self, plots, l=None, r=None):
        '''
        Fits the vertical axes of plots to the visible sensors' data between
        times l and r, by default the time span the plots show, as drawn in
        the current tare state.  A plot with no data there is left alone.
        '''
        if l is None:
            l, r = self._x_lim()
        for p in plots:
            self.unfitted.discard(p)
            view = self._fit(p, self.tares[p].tared, l, r)
            if view is not None:
                self.views[p] = view
                p.set_y_lim(*view)

    # Taring.
    def toggle_tare(self, p):
        '''
        Switches taring on or off for plot p, animated.  Pressing T
        mid-animation reverses it from wherever it got to.
        '''
        # Bring the animation up to date first: its last frame may not have
        # run yet even though its time is up, and then the bounds it last
        # asked for are a frame short of the state being left.
        now = time.monotonic()
        if self.tares[p].animating:
            self._animate(p, now)
        leaving = self.tares[p].toggle(now)

        # Leaving a state: remember the plot's vertical bounds to come back
        # to.  The latest bounds asked for, since the plot's axes only catch
        # up with set_y_lim() when it next draws.  While following, each
        # state fits its data instead.
        if leaving is not None and not self.following:
            self.saved_views[p][leaving] = self.views[p]

        # The zero line only means something once the plot is fully tared.
        self.zero_lines[p].hide()
        p.set_y_label(self._y_label(p))
        self.update_readout(self.readout)

        self.ctx.set_fps(ANIMATION_FPS)
        self._animate(p, now)

    def _y_label(self, p):
        label = self.specs[p].label
        return tared_label(label) if self.tares[p].tared else label

    @staticmethod
    def y_labels():
        '''
        Returns every label a plot's quantity can have, in any mode, tared
        or not.
        '''
        labels = [spec.label for specs in MODES.values() for spec in specs]
        return labels + [tared_label(l) for l in labels]

    def shutdown(self):
        '''
        Stops the tare animation's ticker.  Safe to call more than once.
        '''
        self.ctx.set_fps(0)

    def _end_views(self, p):
        '''
        Returns the vertical bounds plot p shows untared and tared, as
        (bottom, top) pairs: those saved when it last left the state, or the
        fit to its data.
        '''
        l, r = self._x_lim()
        saved = (None, None) if self.following else self.saved_views[p]
        U = saved[0] or self._fit(p, False, l, r) or self.views[p]
        T = saved[1] or self._fit(p, True, l, r) or U
        return U, T

    def _animate(self, p, now):
        '''
        Steps plot p's tare animation, moving its vertical bounds.  Moving
        them calls handle_plot_view_moved(), which shifts the series for the
        bounds actually shown, so the bounds and the shifts can't get out of
        step.
        '''
        tare = self.tares[p]
        tare.update(now)
        U, T               = self._end_views(p)
        self.anim_views[p] = (U, T)
        self.views[p]      = view_at(tare.s, U, T)
        p.set_y_lim(*self.views[p])
        if not tare.animating:
            if tare.tared:
                self.zero_lines[p].show()
            if not any(t.animating for t in self.tares.values()):
                self.ctx.set_fps(0)

    def _place_entry(self, entry):
        for p, s in self.series[entry].items():
            self._place(p, [s])

    def _place(self, p, series):
        '''
        Sets the transforms of series, all in plot p, for the tare state
        and, while animating, the bounds p now shows.
        '''
        tare = self.tares[p]
        if tare.animating:
            U, T = self.anim_views[p]
            view = (p.y_axis.min, p.y_axis.max)

            def shift_for(y0):
                return animated_shift(y0, tare.s, U, T, view)
        elif tare.s == 1:
            def shift_for(y0):
                return -y0
        else:
            shift_for = None

        l = p.x_axis.min
        for s in series:
            shift = None
            if shift_for is not None:
                y0 = tare_value(s.vertices, l)
                if y0 is not None:
                    shift = shift_for(y0)
            if shift != self.shifts.get(s):
                self.shifts[s] = shift
                s.set_transform(None if shift is None else
                                matrix.translate(0, shift, dtype=np.float64))

    # Layout.
    def _relayout(self):
        # The context is the size of the GL widget, inside the focus frame.
        # When it is too small, the plots get no area and glotlib2 doesn't
        # draw them.
        gw = self.widget.gl_widget
        w  = max(gw.width(), 1)
        h  = max(gw.height(), 1)
        ph = (h - self.M_B - self.M_T - self.GAP_Y) / 2
        x0 = self.M_L
        x1 = w - self.M_R
        for row, label in enumerate(self.readout_labels):
            y1 = h - self.M_T - row * (ph + self.GAP_Y)
            y0 = y1 - ph
            for pair in self.plots.values():
                pair[row].set_bounds((x0 / w, y0 / h, x1 / w, y1 / h),
                                     pad_l=0, pad_r=0, pad_b=0, pad_t=0)
            label.set_pos((x1 - 10, y1 - 8))

    def eventFilter(self, obj, event):
        t = event.type()
        if obj is self.widget:
            # glotlib2 snaps the plot under the mouse, if any, to its data.
            if (t == QEvent.Type.KeyPress and
                    event.key() == Qt.Key.Key_Space and
                    self._plot_under_mouse()):
                self.following = False
        elif obj is self.widget.gl_widget:
            if t == QEvent.Type.Resize:
                self._relayout()
            elif t == QEvent.Type.Wheel:
                self.following = False
        return False

    def _plot_under_mouse(self):
        '''
        Returns the shown plot under the mouse, or None.  glotlib2 skips
        hidden plots.
        '''
        if self.ctx.mouse_x is None:
            return None
        return self.ctx.find_plot(self.ctx.mouse_x, self.ctx.mouse_y)

    # glotlib2 delegate callbacks (Qt main thread).
    def handle_mouse_moved(self, plot, x, y):
        if any(p.mouse_state for p in self.all_plots):
            # Dragging pans the plot.
            self.following = False

        shown = self.visible_plots()
        if plot is None or plot.rmatrixi is None:
            # Hiding a line redraws everything, even if it's hidden already.
            for p in shown:
                if self.vlines[p].visible:
                    self.vlines[p].hide()
            self.mouse_data.emit(None)
            return

        fx, fy = plot.context_to_data(x, y)
        for p in shown:
            self.vlines[p].set_x_data(fx)
            self.vlines[p].show()
        self.mouse_data.emit(MouseReadout(wall_time_text(self.t0_ns, fx),
                                          fx, self._y_label(plot), fy))

    def handle_plot_view_moved(self, plot):
        self.views[plot] = (plot.y_axis.min, plot.y_axis.max)
        self._place(plot, [series[plot] for series in self.series.values()])

    def update_geometry(self):
        now = time.monotonic()
        for p, tare in self.tares.items():
            if tare.animating:
                self._animate(p, now)
        return False

    def handle_key_press(self, key):
        if key in ('f', 'F', constants.KEY_HOME):
            self.follow()
        elif key in ('t', 'T'):
            plot = self._plot_under_mouse()
            if plot:
                self.toggle_tare(plot)
        elif key in ('v', 'V'):
            # A tare animation sets its plot's vertical bounds itself until
            # it ends.
            plot = self._plot_under_mouse()
            if plot and not self.tares[plot].animating:
                self._fit_y([plot])
