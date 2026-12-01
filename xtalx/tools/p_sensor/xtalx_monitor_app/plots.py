# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The plots, in one glotlib2 context.

Everything here runs in the Qt main thread; glotlib2 defers the GPU uploads
to the next paint.
'''
import math

import numpy as np
from PySide6.QtCore import QEvent, QObject, Qt, Signal

import glotlib2
import glotlib2.pyside6
from glotlib2 import constants
from glotlib2.label import Label


MSAA = 4

# While following, the plots show this many seconds up to the newest data.
FOLLOW_SECS = 300

CROSSHAIR_COLOR = (0.5, 0.75, 0.5, 1)
READOUT_SIZE    = 36

MODE_VALUES = 'values'
MODE_FREQS  = 'freqs'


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
    MODE_FREQS:  (PlotSpec('pressure_freq', 'Pressure Frequency (Hz)',
                           '%.4f Hz', (48000, 52000)),
                  PlotSpec('temp_freq', 'Temperature Frequency (Hz)',
                           '%.4f Hz', (261000, 263000))),
}


def y_range(vertices, l, r):
    '''
    Returns the (min, max) of the finite y values among vertices whose x is
    in [l, r], or None if there are none.  vertices is an N x 2 array sorted
    by x; the ends of the time span are found by binary search, so only the
    points inside it are looked at, however long the history.
    '''
    X  = vertices[:, 0]
    i0 = np.searchsorted(X, l, side='left')
    i1 = np.searchsorted(X, r, side='right')
    Y  = vertices[i0:i1, 1]
    Y  = Y[np.isfinite(Y)]
    if len(Y) == 0:
        return None
    return Y.min(), Y.max()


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
    Every plot is kept up to date, so switching is instant, and each plot
    keeps its own vertical bounds.  All four share one time axis, so both
    modes always show the same time span.

    Each sensor has a series in every plot, in the same colour, which
    glotlib2 picks from its palette.

    The plots follow the newest data, showing the last FOLLOW_SECS seconds
    and fitting the vertical axes to the visible data, until the user pans,
    zooms or snaps (space bar) a plot.  Pressing F or Home follows again.
    Pressing V fits the vertical axis of the plot under the mouse to the
    data in the time span it shows, leaving the time span alone.

    When exactly one sensor is shown, its latest values also appear in
    large text in the corner of each plot.
    '''
    mouse_data = Signal(str)

    # Pixel margins: left/right/bottom/top of the whole widget and the gap
    # between the plots.
    M_L, M_R, M_B, M_T = 90, 14, 44, 14
    GAP_Y              = 54

    def __init__(self):
        QObject.__init__(self)
        self.widget    = glotlib2.pyside6.GLWidgetFocusable(MSAA,
                                                            delegate=self)
        self.ctx       = self.widget.ctx
        self.mode      = MODE_VALUES
        self.series    = {}
        self.following = True
        self.readout   = None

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
                                           limits=(0, b, FOLLOW_SECS, t),
                                           sharex=sharex)
                p.set_x_label('Time (s)')
                p.set_y_label(spec.label)
                if mode != self.mode:
                    p.hide()
                self.specs[p] = spec
                self.all_plots.append(p)
                pair.append(p)
            self.plots[mode] = tuple(pair)

        self.vlines = {p: p.add_vline(0, color=CROSSHAIR_COLOR,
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
        first  = self.all_plots[0].add_lines(width=1)
        series = {self.all_plots[0]: first}
        for p in self.all_plots[1:]:
            series[p] = p.add_lines(width=1, color=first.color)
        entry.color        = first.color
        self.series[entry] = series

        h = entry.history
        X = [s.t for s in h]
        for p, s in series.items():
            field = self.specs[p].field
            s.set_x_y_data(X, [getattr(smp, field) for smp in h])
        self.set_visible(entry, entry.visible)

    def remove_entry(self, entry):
        '''
        Removes a sensor's series from the plots.
        '''
        for p, s in self.series.pop(entry).items():
            p.remove_series(s)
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
            self._fit_y(self.all_plots)

    def append(self, entry, samples):
        '''
        Appends new samples to the sensor's series in every plot, shown or
        not.
        '''
        if not samples:
            return
        X = [s.t for s in samples]
        for p, s in self.series[entry].items():
            field = self.specs[p].field
            s.append_x_y_data(X, [getattr(smp, field) for smp in samples])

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
        elif entry.latest() is None:
            texts = ('', '')
        else:
            s     = entry.latest()
            texts = []
            for p in self.visible_plots():
                spec = self.specs[p]
                v    = getattr(s, spec.field)
                texts.append('Out of range' if math.isnan(v) else
                             spec.fmt % v)
        for l, text in zip(self.readout_labels, texts):
            l.set_text(text)

    # Following the newest data.
    def follow(self):
        self.following = True

    @staticmethod
    def _follow_x_limits(t):
        r = max(t, FOLLOW_SECS)
        return r - FOLLOW_SECS, r

    def tick(self, t):
        '''
        Called after new data arrives; t is the current time.  If following,
        moves the time span along and fits every plot's vertical axis, shown
        or not, so a mode switch shows fitted plots too.
        '''
        if not self.following:
            return
        l, r = self._follow_x_limits(t)
        self.all_plots[0].set_x_lim(l, r)
        self._fit_y(self.all_plots, l, r)

    def _fit_y(self, plots, l=None, r=None):
        '''
        Fits the vertical axes of plots to the visible sensors' data between
        times l and r, by default the time span the plots show.  A plot with
        no data there is left alone.
        '''
        if l is None:
            x_axis = self.all_plots[0].x_axis
            l, r   = x_axis.min, x_axis.max
        for p in plots:
            lo = math.inf
            hi = -math.inf
            for series in self.series.values():
                s = series[p]
                if not s.visible or s.npoints() == 0:
                    continue
                yr = y_range(s.vertices, l, r)
                if yr is not None:
                    lo = min(lo, yr[0])
                    hi = max(hi, yr[1])
            if lo <= hi:
                p.set_y_lim(*_fit_limits(lo, hi))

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
            for p in shown:
                self.vlines[p].hide()
            self.mouse_data.emit('')
            return

        fx, fy = plot.context_to_data(x, y)
        for p in shown:
            self.vlines[p].set_x_data(fx)
            self.vlines[p].show()
        self.mouse_data.emit('Time = %.1f s    %s = %.4f'
                             % (fx, self.specs[plot].label, fy))

    def handle_key_press(self, key):
        if key in ('f', 'F', constants.KEY_HOME):
            self.follow()
        elif key in ('v', 'V'):
            plot = self._plot_under_mouse()
            if plot:
                self._fit_y([plot])
