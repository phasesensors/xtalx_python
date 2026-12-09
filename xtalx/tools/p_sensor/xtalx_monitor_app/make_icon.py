# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Draws the XtalX Monitor icon, in one of two designs:

  - plots (the default): two stacked plots, as in the monitor's window, a
    pressure trace stepping up to a new setpoint above a temperature trace,
    on a dark orange background.  The temperature either wanders a little
    while rising slightly (the default) or makes a slow wave, as when a
    temperature controller settles;
  - drift: three sensor traces starting together at a tare point and
    drifting apart, as tared sensors do, on a dark teal background.

Each of our apps' icons has its own background colour, as dark as the
XtalX Crystal Sweeper's blue, so they're easy to tell apart.

    python3 -m xtalx.tools.p_sensor.xtalx_monitor_app.make_icon \\
        [--design plots|drift] [--temperature wander|wave] [--color NAME]
        [--out PNG]

rewrites resources/icon.png (1024 x 1024) next to this module by default.
The icon is committed, so this only needs to run when the drawing changes.
'''
import argparse
import os
import sys

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (QBrush, QColor, QGuiApplication, QImage,
                           QLinearGradient, QPainter, QPainterPath, QPen)

SIZE     = 1024
ICON_PNG = os.path.join(os.path.dirname(__file__), 'resources', 'icon.png')

# Background gradients, top left to bottom right.  Each matches the XtalX
# Crystal Sweeper icon's blue (#2f7fd6 -> #123c78) in relative luminance:
# about 0.21 at the top left and 0.047 at the bottom right.
COLORS = {
    'orange': ('#d05a24', '#6e220c'),
    'red':    ('#dc4640', '#6e181e'),
    'teal':   ('#168e70', '#0a463a'),
}

# Each design's default background, and the drift design's trace colours,
# back to front: opaque tints of its background, so they don't brighten
# where they cross.
DESIGN_COLORS = {'plots': 'orange', 'drift': 'teal'}
DRIFT_TRACES  = ('#7fc9b6', '#c2e8dd', '#ffffff')

# The macOS icon grid: an 824 px body centred in 1024, with a ~185 px
# corner radius.
BODY   = QRectF(100, 100, 824, 824)
RADIUS = 185

GRID_PEN = (255, 255, 255, 34)
ZERO_PEN = (255, 255, 255, 80)


def smooth(y, n):
    '''
    Returns y smoothed with an n-point Hann window, holding its ends.
    '''
    k = np.hanning(n)
    k /= k.sum()
    pad = np.concatenate((np.full(n, y[0]), y, np.full(n, y[-1])))
    return np.convolve(pad, k, mode='same')[n:-n]


def luminance(color):
    '''
    Returns a colour's relative luminance (WCAG), from 0 to 1.
    '''
    c = QColor(color)
    lin = [v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4
           for v in (c.redF(), c.greenF(), c.blueF())]
    return 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2]


def path_through(points):
    path = QPainterPath()
    path.moveTo(points[0])
    for pt in points[1:]:
        path.lineTo(pt)
    return path


def trace_pen(color, width):
    pen = QPen(QColor(color), width)
    pen.setCapStyle(Qt.PenCapStyle.RoundCap)
    pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    return pen


def grid_line(p, y, rgba):
    p.setPen(QPen(QColor(*rgba), 6))
    p.drawLine(QPointF(BODY.left() + 90, y), QPointF(BODY.right() - 90, y))


def draw_body(p, color):
    top_left, bottom_right = COLORS[color]
    grad = QLinearGradient(BODY.topLeft(), BODY.bottomRight())
    grad.setColorAt(0.0, QColor(top_left))
    grad.setColorAt(1.0, QColor(bottom_right))
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QBrush(grad))
    p.drawRoundedRect(BODY, RADIUS, RADIUS)


def pressure_trace(x):
    '''
    A pressure stepping up to a new setpoint and settling with a slight
    overshoot, from 0 to 1.
    '''
    t    = np.clip((x - 0.36) / 0.07, 0, None)
    rise = 1 - np.exp(-t) * (np.cos(0.9 * t) + np.sin(0.9 * t) / 0.9)
    return rise / rise.max()


def temperature_wave(x):
    '''
    A temperature making a slow wave around the middle of its plot, from
    0.2 to 0.8 of its height.
    '''
    return 0.5 + 0.3 * np.sin(2 * np.pi * (0.95 * x + 0.05))


def temperature_wander(x):
    '''
    A temperature wandering a little while rising slightly, as a fraction of
    its plot's height: the drift design's middle trace, plus a rise from 0
    at the left to half that trace's span at the right.  It is drawn at the
    drift design's scale, so it wanders as little as it does there.
    '''
    _, ys = drift_traces(len(x))
    y = ys[1] + x * np.ptp(ys[1]) / 2
    return y * drift_scale() / temperature_pane_height()


TEMPERATURES = {'wander': temperature_wander, 'wave': temperature_wave}


def plot_panes():
    '''
    Returns the two stacked plots' frames, top first.
    '''
    margin = 105
    gap    = 56
    mid    = BODY.center().y()
    return (QRectF(QPointF(BODY.left() + margin, BODY.top() + margin),
                   QPointF(BODY.right() - margin, mid - gap / 2)),
            QRectF(QPointF(BODY.left() + margin, mid + gap / 2),
                   QPointF(BODY.right() - margin, BODY.bottom() - margin)))


def trace_rect(pane):
    '''
    Returns the area of a plot that its trace spans.
    '''
    return pane.adjusted(62, 62, -62, -62)


def temperature_pane_height():
    return trace_rect(plot_panes()[1]).height()


def draw_plots(p, temperature='wander'):
    '''
    Two stacked plots, one trace each, as in the monitor's window.
    '''
    panes = plot_panes()

    # Each plot is a faint panel with a grid line across its middle.
    for pane in panes:
        p.setPen(QPen(QColor(255, 255, 255, 60), 6))
        p.setBrush(QColor(255, 255, 255, 22))
        p.drawRoundedRect(pane, 44, 44)
        p.setPen(QPen(QColor(*GRID_PEN), 6))
        p.drawLine(QPointF(pane.left() + 40, pane.center().y()),
                   QPointF(pane.right() - 40, pane.center().y()))

    x = np.linspace(0, 1, 600)
    p.setBrush(Qt.BrushStyle.NoBrush)
    p.setPen(trace_pen('white', 28))
    temp = TEMPERATURES[temperature](x)
    if temperature == 'wander':
        # Centred in its plot.
        temp = temp + 0.5 - (temp.min() + temp.max()) / 2
    for pane, y in zip(panes, (pressure_trace(x), temp)):
        r = trace_rect(pane)
        p.drawPath(path_through(
            [QPointF(r.left() + xi * r.width(), r.bottom() - yi * r.height())
             for xi, yi in zip(x, y)]))


def drift_traces(npts=600):
    '''
    Three traces over x in [0, 1], all 0 at x = 0: a drift (rising, flat
    and falling) plus a gentle wander, as tared sensors drift apart.
    '''
    x   = np.linspace(0, 1, npts)
    rng = np.random.default_rng(7)
    out = []
    for slope in (0.58, 0.06, -0.50):
        walk = smooth(np.cumsum(rng.normal(size=npts)), 160)
        walk = walk - walk[0]
        walk *= 0.07 / max(np.abs(walk).max(), 1e-9)
        out.append(slope * x ** 1.2 + walk * x)
    return x, out


DRIFT_TOP    = BODY.top() + 150
DRIFT_BOTTOM = BODY.bottom() - 150


def drift_scale():
    '''
    Returns the drift design's vertical scale, in pixels per unit of
    drift_traces()'s values.
    '''
    _, ys = drift_traces()
    return (DRIFT_BOTTOM - DRIFT_TOP) / 2 / max(np.abs(y).max() for y in ys)


def draw_drift(p):
    '''
    Three traces fanning out from a shared tare point on a zero line.
    '''
    left, right = BODY.left() + 120, BODY.right() - 110
    top, bottom = DRIFT_TOP, DRIFT_BOTTOM
    mid = (top + bottom) / 2

    for y in (top, bottom, (top + mid) / 2, (mid + bottom) / 2):
        grid_line(p, y, GRID_PEN)
    grid_line(p, mid, ZERO_PEN)

    x, ys = drift_traces()
    scale = drift_scale()
    p.setBrush(Qt.BrushStyle.NoBrush)
    # Back to front, so the brightest trace is on top.
    for y, color in zip(reversed(ys), DRIFT_TRACES):
        p.setPen(trace_pen(color, 30))
        p.drawPath(path_through(
            [QPointF(left + xi * (right - left), mid - yi * scale)
             for xi, yi in zip(x, y)]))

    # The tare point the traces share.
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor('white'))
    p.drawEllipse(QPointF(left, mid), 30, 30)


DESIGNS = ('drift', 'plots')


def draw(design='plots', color=None, temperature='wander'):
    '''
    Returns the icon as a SIZE x SIZE QImage, in design, on the background
    color (by default the design's own), with the plots design's
    temperature trace.  Needs a QGuiApplication.
    '''
    img = QImage(SIZE, SIZE, QImage.Format.Format_ARGB32_Premultiplied)
    img.fill(Qt.GlobalColor.transparent)
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    draw_body(p, color or DESIGN_COLORS[design])
    if design == 'plots':
        draw_plots(p, temperature)
    else:
        draw_drift(p)
    p.end()
    return img


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--design', choices=DESIGNS, default='plots')
    parser.add_argument('--temperature', choices=sorted(TEMPERATURES),
                        default='wander',
                        help="The plots design's temperature trace.")
    parser.add_argument('--color', choices=sorted(COLORS),
                        help="Background colour (default: the design's).")
    parser.add_argument('--out', default=ICON_PNG,
                        help='PNG to write (default: the app icon).')
    args = parser.parse_args()

    QGuiApplication(sys.argv[:1])
    draw(args.design, args.color, args.temperature).save(args.out)
    print('wrote', args.out)


if __name__ == '__main__':
    main()
