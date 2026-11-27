# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Headless Inspector stress benchmark and real PySide6 offscreen screenshot generator."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
import tracemalloc
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QCoreApplication
from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "inspector" / "src"))

from krbms_inspector.application.controller import InspectorController
from krbms_inspector.domain.assembler import SnapshotAssembler
from krbms_inspector.domain.state import SourceMode
from krbms_inspector.protocol.dbc_codec import DbcCodecEngine
from krbms_inspector.recording.exporter import export_cells_csv, export_faults_csv, export_summary_csv
from krbms_inspector.recording.recorder import SessionRecorder
from krbms_inspector.transport.base import RawCanFrame
from krbms_inspector.transport.firmware_sim import default_bridge_executable
from krbms_inspector.views.main_window import InspectorMainWindow


def _load_scenario_frames(scenario: str, ticks: int = 80) -> list[RawCanFrame]:
    exe = default_bridge_executable()
    proc = subprocess.run([str(exe), scenario, "", str(ticks)], capture_output=True, text=True, check=True)
    out: list[RawCanFrame] = []
    for line in proc.stdout.splitlines():
        if line.strip().startswith("{"):
            r = json.loads(line)
            out.append(RawCanFrame(int(r["id"]), int(r["dlc"]), bytes.fromhex(r["hex"]), float(r["t_ms"])))
    return out


def run_benchmark() -> dict[str, object]:
    frames = _load_scenario_frames("all", ticks=80)
    codec = DbcCodecEngine(REPO_ROOT / "protocol" / "krBMS.dbc")
    asm = SnapshotAssembler(codec, source_mode=SourceMode.SIMULATION)

    # Stress benchmark: repeat real frames to 10,000 total frames
    stress_frames: list[RawCanFrame] = []
    t_off = 0.0
    while len(stress_frames) < 10000:
        for f in frames:
            stress_frames.append(RawCanFrame(f.can_id, f.dlc, f.data, f.rx_time_ms + t_off))
            if len(stress_frames) >= 10000:
                break
        t_off += 1000.0

    tracemalloc.start()
    t0 = time.perf_counter()
    for f in stress_frames:
        asm.ingest_raw(f.can_id, f.dlc, f.data, f.rx_time_ms)
    t1 = time.perf_counter()
    cur_mem, peak_mem = tracemalloc.get_traced_memory()
    tracemalloc.stop()

    ingest_s = t1 - t0
    ingest_fps = len(stress_frames) / max(ingest_s, 1e-6)

    # Recording throughput benchmark
    tmp_asc = REPO_ROOT / "inspector" / "examples" / "bench_tmp.asc"
    rec = SessionRecorder(flush_interval_frames=100)
    rec.start(tmp_asc, SourceMode.SIMULATION, "bench")
    rt0 = time.perf_counter()
    for f in stress_frames:
        rec.write_frame(f.can_id, f.dlc, f.data, f.rx_time_ms)
    rec.stop()
    rt1 = time.perf_counter()
    rec_fps = len(stress_frames) / max(rt1 - rt0, 1e-6)
    tmp_asc.unlink(missing_ok=True)
    Path(str(tmp_asc) + ".meta.json").unlink(missing_ok=True)

    return {
        "frames_processed": len(stress_frames),
        "ingest_elapsed_s": round(ingest_s, 4),
        "ingest_frames_per_sec": round(ingest_fps, 1),
        "peak_traced_kib": round(peak_mem / 1024.0, 1),
        "record_frames_per_sec": round(rec_fps, 1),
        "bad_frames": asm.snap.bad_frame_count,
    }


def capture_screenshots_and_demo_csvs() -> list[str]:
    shot_dir = REPO_ROOT / "docs" / "inspector" / "screenshots"
    shot_dir.mkdir(parents=True, exist_ok=True)
    app = QApplication.instance() or QApplication([])
    for fpath in (
        r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\segoeuib.ttf",
        r"C:\Windows\Fonts\consola.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ):
        if Path(fpath).is_file():
            QFontDatabase.addApplicationFont(fpath)
    app.setFont(QFont("Segoe UI", 10))
    ctrl = InspectorController(ui_refresh_ms=50)
    win = InspectorMainWindow(controller=ctrl)
    win.resize(1280, 720)
    win.show()

    captures = [
        ("healthy", 50, 0, "01_overview_healthy.png"),
        ("imbalance", 50, 1, "02_cell_monitor_imbalance.png"),
        ("ov", 60, 3, "03_safety_faults_ov.png"),
        ("bal_unintended", 120, 5, "04_balancing_unintended.png"),
        ("all", 80, 6, "05_can_trace.png"),
        ("all", 80, 7, "06_system_diagnostics.png"),
    ]
    saved: list[str] = []
    for scenario, ticks, page_idx, fname in captures:
        ctrl._reset_session(SourceMode.SIMULATION, connected=True)
        for f in _load_scenario_frames(scenario, ticks=ticks):
            ctrl._on_raw_frame(f)
        ctrl.flush_ui_now()
        win.nav.setCurrentRow(page_idx)
        QCoreApplication.processEvents()
        QCoreApplication.processEvents()
        out_path = shot_dir / fname
        win.grab().save(str(out_path))
        saved.append(str(out_path))
        if scenario == "healthy":
            ex_dir = REPO_ROOT / "inspector" / "examples"
            export_summary_csv(ex_dir / "demo_summary.csv", ctrl.current_snapshot)
            export_cells_csv(ex_dir / "demo_cells.csv", ctrl.current_snapshot)
        if scenario == "ov":
            export_faults_csv(REPO_ROOT / "inspector" / "examples" / "demo_faults.csv", ctrl.fault_events, "SIMULATION")

    win.close()
    app.quit()
    return saved


if __name__ == "__main__":
    bench = run_benchmark()
    shots = capture_screenshots_and_demo_csvs()
    print("BENCHMARK_JSON:" + json.dumps(bench))
    print("SCREENSHOTS_COUNT:" + str(len(shots)))
    for s in shots:
        print("SHOT:" + s)
