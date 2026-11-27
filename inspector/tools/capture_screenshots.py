#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Offscreen PySide6 screenshot generator driven by authentic C11 kr_can_sil_bridge frames."""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

if os.name != "nt":
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

INSPECTOR_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = INSPECTOR_DIR.parent
sys.path.insert(0, str(INSPECTOR_DIR / "src"))

from PySide6.QtCore import Qt  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from krbms_inspector.application.controller import InspectorController  # noqa: E402
from krbms_inspector.domain.state import SourceMode  # noqa: E402
from krbms_inspector.transport.base import RawCanFrame  # noqa: E402
from krbms_inspector.views.main_window import InspectorMainWindow  # noqa: E402


def _bridge() -> Path:
    for rel in ("build/sil/kr_can_sil_bridge.exe", "build/sil/kr_can_sil_bridge"):
        p = REPO_ROOT / rel
        if p.is_file():
            return p
    raise FileNotFoundError("Build SIL preset (kr_can_sil_bridge) before capturing screenshots.")


def _pump(ctrl: InspectorController, bridge: Path, scenario: str, ticks: int) -> None:
    res = subprocess.run([str(bridge), scenario, "", str(ticks)], check=True, capture_output=True, text=True)
    ctrl._reset_session(SourceMode.SIMULATION, connected=True)
    for line in res.stdout.splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        rec = json.loads(line)
        ctrl._on_raw_frame(
            RawCanFrame(
                can_id=int(rec["id"]),
                dlc=int(rec["dlc"]),
                data=bytes.fromhex(str(rec["hex"])),
                rx_time_ms=float(rec["t_ms"]),
            )
        )
    ctrl.flush_ui_now()


def main() -> int:
    out_dir = REPO_ROOT / "docs" / "inspector" / "screenshots"
    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = _bridge()
    app = QApplication.instance() or QApplication(sys.argv)
    ctrl = InspectorController(ui_refresh_ms=50, max_trace_entries=2000, max_trend_points=600)
    win = InspectorMainWindow(controller=ctrl)
    win.setAttribute(Qt.WA_DontShowOnScreen, True)
    win.resize(1280, 720)
    win.show()

    captures = [
        ("healthy", 80, 0, "01_overview_healthy.png"),
        ("imbalance", 80, 1, "02_cell_monitor_imbalance.png"),
        ("ov", 100, 3, "03_safety_faults_ov.png"),
        ("bal_unintended", 80, 5, "04_balancing_unintended.png"),
        ("demo", 120, 6, "05_can_trace.png"),
        ("all", 120, 7, "06_system_diagnostics.png"),
    ]
    for scen, ticks, page_idx, fname in captures:
        _pump(ctrl, bridge, scen, ticks)
        win.nav.setCurrentRow(page_idx)
        app.processEvents()
        win.grab().save(str(out_dir / fname))
        print("CAPTURED:", fname)

    win.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
