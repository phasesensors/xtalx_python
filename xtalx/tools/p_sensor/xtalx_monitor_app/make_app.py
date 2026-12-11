# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Builds the monitor's macOS launcher, "XtalX Monitor.app", so that macOS
shows its name and icon rather than the Python interpreter's.  See
xtalx.make_apps, which builds it along with the package's other apps.

    python3 -m xtalx.tools.p_sensor.xtalx_monitor_app.make_app [--out DIR]

writes it into DIR, by default the current directory, with its README as
"XtalX Monitor README.pdf" beside it.
'''
import os

from xtalx.make_apps import AppSpec, build

from .app import APP_NAME, BUNDLE_ID
from .make_icon import ICON_PNG


# README.md, rendered by the Makefile's docs target.
README_PDF = os.path.join(os.path.dirname(__file__), 'resources',
                          'README.pdf')

APP = AppSpec(name=APP_NAME, bundle_id=BUNDLE_ID,
              exec_name='xtalx-monitor',
              module='xtalx.tools.p_sensor.xtalx_monitor_app',
              icon_png=ICON_PNG, readme_pdf=README_PDF)


def main(argv=None):
    build([APP], __doc__.split('\n\n', maxsplit=1)[0], argv)


if __name__ == '__main__':
    main()
