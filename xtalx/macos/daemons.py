# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Running xtalx.daemons' daemons on macOS, as launchd agents.
'''
import os

from xtalx.daemons.base import (LOGS_DIR, Backend, DaemonError,
                                DaemonState)

from . import launchctl


class LaunchdBackend(Backend):
    '''
    Runs daemons as launchd agents, labelled LABEL_PREFIX plus their
    names, whose property lists go in agents_dir.
    '''
    LABEL_PREFIX = 'com.phasesensors.xtalx.'

    def __init__(self, agents_dir=launchctl.AGENTS_DIR, logs_dir=LOGS_DIR):
        super().__init__(logs_dir)
        self.agents_dir = agents_dir

    def label(self, daemon):
        return self.LABEL_PREFIX + daemon.name

    def install(self, daemon, debug=False):
        os.makedirs(self.logs_dir, exist_ok=True)
        plist = launchctl.agent_plist(
            self.label(daemon), daemon.command(debug), daemon.working_dir(),
            self.log_path(daemon))
        try:
            return launchctl.install(plist, self.agents_dir)
        except launchctl.LaunchctlError as e:
            raise DaemonError(str(e)) from e

    def uninstall(self, daemon):
        try:
            return launchctl.uninstall(self.label(daemon), self.agents_dir)
        except launchctl.LaunchctlError as e:
            raise DaemonError(str(e)) from e

    def state(self, daemon):
        label = self.label(daemon)
        return DaemonState(launchctl.is_installed(label, self.agents_dir),
                           launchctl.pid(label))
