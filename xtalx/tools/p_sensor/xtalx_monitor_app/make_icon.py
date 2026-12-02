# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Draws the XtalX Monitor icon: a rounded dark teal square with three sensor
traces that start together at a tare point on the left and drift apart, as
tared sensors do.

    python3 -m xtalx.tools.p_sensor.xtalx_monitor_app.make_icon

rewrites resources/icon.png (1024 x 1024) next to this module.  The icon is
committed, so this only needs to run when the drawing changes.
'''
import os
import sys

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (QBrush, QColor, QGuiApplication, QImage,
                           QLinearGradient, QPainter, QPainterPath, QPen)

SIZE     = 1024
ICON_PNG = os.path.join(os.path.dirname(__file__), 'resources', 'icon.png')

# Matched in brightness to the XtalX Crystal Sweeper icon's blue gradient
# (#2f7fd6 -> #123c78): relative luminance about 0.21 at the top left and
# 0.047 at the bottom right.
TOP_LEFT     = '#168e70'
BOTTOM_RIGHT = '#0a463a'

# Trace colours, back to front.
BACK_TO_FRONT = ('#7fc9b6', '#c2e8dd', '#ffffff')


def smooth(y, n):
    '''
    Returns y smoothed with an n-point Hann window, holding its ends.
    '''
    k = np.hanning(n)
    k /= k.sum()
    pad = np.concatenate((np.full(n, y[0]), y, np.full(n, y[-1])))
    return np.convolve(pad, k, mode='same')[n:-n]


def traces(npts=600):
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
        y = slope * x ** 1.2 + walk * x
        out.append(y)
    return x, out


def draw():
    '''
    Returns the icon as a SIZE x SIZE QImage.  Needs a QGuiApplication.
    '''
    img = QImage(SIZE, SIZE, QImage.Format.Format_ARGB32_Premultiplied)
    img.fill(Qt.GlobalColor.transparent)
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)

    # macOS icon grid: ~824 px body centred in 1024, ~185 px corner radius.
    body = QRectF(100, 100, 824, 824)
    grad = QLinearGradient(body.topLeft(), body.bottomRight())
    grad.setColorAt(0.0, QColor(TOP_LEFT))
    grad.setColorAt(1.0, QColor(BOTTOM_RIGHT))
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QBrush(grad))
    p.drawRoundedRect(body, 185, 185)

    left, right = body.left() + 120, body.right() - 110
    top, bottom = body.top() + 150, body.bottom() - 150
    mid = (top + bottom) / 2

    # Faint grid, with the zero line a little stronger.
    p.setPen(QPen(QColor(255, 255, 255, 34), 6))
    for y in (top, bottom, (top + mid) / 2, (mid + bottom) / 2):
        p.drawLine(QPointF(body.left() + 90, y),
                   QPointF(body.right() - 90, y))
    p.setPen(QPen(QColor(255, 255, 255, 80), 6))
    p.drawLine(QPointF(body.left() + 90, mid), QPointF(body.right() - 90, mid))

    x, ys = traces()
    span = max(np.abs(y).max() for y in ys)
    half = (bottom - top) / 2
    # Back to front, so the brightest trace is on top.  The dimmer ones are
    # opaque tints of the background, so they don't brighten where they
    # cross.
    for y, color in zip(reversed(ys), BACK_TO_FRONT):
        path = QPainterPath()
        for i, (xi, yi) in enumerate(zip(x, y)):
            pt = QPointF(left + xi * (right - left), mid - yi / span * half)
            if i == 0:
                path.moveTo(pt)
            else:
                path.lineTo(pt)
        pen = QPen(QColor(color), 30)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(path)

    # The tare point the traces share.
    p.setPen(Qt.PenStyle.NoPen)
    p.setBrush(QColor('white'))
    p.drawEllipse(QPointF(left, mid), 30, 30)
    p.end()
    return img


def main():
    QGuiApplication(sys.argv[:1])
    draw().save(ICON_PNG)
    print('wrote', ICON_PNG)


if __name__ == '__main__':
    main()
