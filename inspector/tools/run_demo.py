#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Cross-platform launcher for the krBMS v1.0.0 reproducible demonstration scenario."""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

INSPECTOR_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = INSPECTOR_DIR.parent
DEFAULT_DEMO_ASC = INSPECTOR_DIR / "examples" / "demo_session.asc"


def _bridge_exe() -> Path:
    for rel in (
        "build/sil/kr_can_sil_bridge.exe",
        "build/sil/kr_can_sil_bridge",
        "build/host-test/kr_can_sil_bridge.exe",
        "build/host-test/kr_can_sil_bridge",
    ):
        cand = REPO_ROOT / rel
        if cand.is_file():
            return cand
    return REPO_ROOT / "build" / "sil" / "kr_can_sil_bridge"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="krBMS v1.0.0 Reproducible Demo Launcher")
    parser.add_argument("--mode", choices=["sim", "replay"], default="sim")
    parser.add_argument("--scenario", default="demo")
    parser.add_argument("--ticks", type=int, default=120)
    parser.add_argument("--asc", default=str(DEFAULT_DEMO_ASC))
    parser.add_argument("--record-session", action="store_true", help="Regenerate demo_session.asc (+ .meta.json)")
    parser.add_argument("--quit-after-ms", type=int, default=0)
    args = parser.parse_args(argv)

    src_dir = str(INSPECTOR_DIR / "src")
    if src_dir not in sys.path:
        sys.path.insert(0, src_dir)

    if args.record_session:
        bridge = _bridge_exe()
        if not bridge.is_file():
            raise FileNotFoundError(f"Compiled SIL bridge not found at {bridge}. Build SIL preset first.")
        out_asc = Path(args.asc)
        out_asc.parent.mkdir(parents=True, exist_ok=True)
        res = subprocess.run([str(bridge), args.scenario, str(out_asc), str(args.ticks)], check=True, capture_output=True, text=True)
        from krbms_inspector.domain.state import SourceMode
        from krbms_inspector.recording.recorder import SessionRecorder
        import json

        rec = SessionRecorder()
        rec.start(out_asc, SourceMode.SIMULATION, f"kr_can_sil_bridge:{args.scenario}", notes="krBMS v1.0.0 reproducible demo recording (SIMULATED)")
        frames = 0
        for line in res.stdout.splitlines():
            line = line.strip()
            if not line.startswith("{"):
                continue
            item = json.loads(line)
            rec.write_frame(int(item["id"]), int(item["dlc"]), bytes.fromhex(str(item["hex"])), float(item["t_ms"]))
            frames += 1
        rec.stop()
        print(f"DEMO_RECORD_OK: {out_asc} ({frames} frames, fw=v1.0.0 SIMULATED)")
        return 0

    from krbms_inspector.views.app import main as app_main

    os.environ["PYTHONPATH"] = src_dir
    if args.mode == "replay":
        return app_main(["--mode", "replay", "--asc", args.asc, "--quit-after-ms", str(args.quit_after_ms)])
    return app_main(
        ["--mode", "sim", "--scenario", args.scenario, "--ticks", str(args.ticks), "--quit-after-ms", str(args.quit_after_ms)]
    )


if __name__ == "__main__":
    raise SystemExit(main())
