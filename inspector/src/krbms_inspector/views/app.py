# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Application entrypoint for krBMS Inspector."""

from __future__ import annotations

import argparse
import sys

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from ..application.controller import InspectorController
from .main_window import InspectorMainWindow


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="krBMS Inspector — Formula Student Telemetry & Diagnostics")
    parser.add_argument("--mode", choices=["none", "sim", "replay", "live"], default="none")
    parser.add_argument("--scenario", default="healthy")
    parser.add_argument("--ticks", type=int, default=80)
    parser.add_argument("--asc", default="")
    parser.add_argument("--interface", default="socketcan")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--quit-after-ms", type=int, default=0)
    args = parser.parse_args(argv)

    qt_app = QApplication.instance() or QApplication(sys.argv)
    ctrl = InspectorController()
    win = InspectorMainWindow(controller=ctrl)
    win.show()

    if args.mode == "sim":
        ctrl.start_simulation(scenario=args.scenario, ticks=args.ticks)
    elif args.mode == "replay" and args.asc:
        ctrl.start_replay(args.asc)
    elif args.mode == "live":
        ctrl.start_live_can(interface=args.interface, channel=args.channel)

    if args.quit_after_ms > 0:
        QTimer.singleShot(args.quit_after_ms, win.close)

    return int(qt_app.exec())


if __name__ == "__main__":
    raise SystemExit(main())
