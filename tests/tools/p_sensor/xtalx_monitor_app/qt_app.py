# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
The QApplication the GUI tests share.  The widgets are never shown.
'''
from PySide6.QtWidgets import QApplication

import glotlib2.pyside6

from xtalx.tools.p_sensor.xtalx_monitor_app.plots import MSAA


def get_app():
    '''
    Returns the QApplication, creating it the first time.  glotlib2's
    backend has to be set up before the QApplication exists.
    '''
    app = QApplication.instance()
    if app is None:
        glotlib2.pyside6.init_backend(msaa=MSAA)
        app = QApplication([])
    return app
