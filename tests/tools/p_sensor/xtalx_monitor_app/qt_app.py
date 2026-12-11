# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The QApplication the GUI tests share.  It uses Qt's offscreen platform, so
that the tests never put a window on the screen and can run without a
display, unless QT_QPA_PLATFORM says otherwise (e.g. QT_QPA_PLATFORM=cocoa
to run them against macOS's own platform).
'''
import os
import sys

from PySide6.QtCore import QEvent, QObject, qInstallMessageHandler
from PySide6.QtWidgets import QApplication

import glotlib2.pyside6

from xtalx.tools.p_sensor.xtalx_monitor_app.plots import MSAA


# What the offscreen platform says about what it can't do: it has no
# OpenGL, so the plots never draw, and windows are never really shown.
OFFSCREEN_NOISE = (
    'QOpenGLWidget is not supported on this platform',
    'QOpenGLWidget: Failed to create context',
    'This plugin does not support',
    'Replace uses of missing font family',
)


def _message_handler(_mode, _context, message):
    if not any(noise in message for noise in OFFSCREEN_NOISE):
        print(message, file=sys.stderr)


def get_app():
    '''
    Returns the QApplication, creating it the first time.  glotlib2's
    backend has to be set up before the QApplication exists.
    '''
    app = QApplication.instance()
    if app is None:
        if 'QT_QPA_PLATFORM' not in os.environ:
            os.environ['QT_QPA_PLATFORM'] = 'offscreen'
            qInstallMessageHandler(_message_handler)
        glotlib2.pyside6.init_backend(msaa=MSAA)
        app = QApplication([])
    return app


class PaintRecorder(QObject):
    '''
    Records the paint events the widgets it watches get: watch() one, and
    regions[widget] lists the regions painted, in that widget's
    coordinates.
    '''
    def __init__(self):
        super().__init__()
        self.regions = {}

    def watch(self, widget):
        self.regions[widget] = []
        widget.installEventFilter(self)

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Type.Paint and obj in self.regions:
            self.regions[obj].append(event.region())
        return False
