# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
macOS-specific helpers:

    bundle     the name macOS shows for an app run by Python;
    activity   keeping the system from sleeping, and App Nap from slowing
               an app down, while it's busy;
    launchctl  installing, removing and inspecting launchd agents;
    daemons    running xtalx.daemons' daemons as launchd agents.
'''
