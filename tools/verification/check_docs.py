#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Verify curated public krBMS documentation, repository-relative links, and cleanliness."""

from __future__ import annotations

import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]

REQUIRED_DOCS = [
    "README.md",
    "CHANGELOG.md",
    "THIRD_PARTY_NOTICES.md",
    "CONTRIBUTING.md",
    "SECURITY.md",
    "docs/README.md",
    "docs/getting-started.md",
    "docs/build-and-toolchain.md",
    "docs/reference-configuration.md",
    "docs/hardware-interfaces.md",
    "docs/architecture.md",
    "docs/rtos-and-concurrency.md",
    "docs/adi-drivers.md",
    "docs/measurement-and-calibration.md",
    "docs/safety-and-fault-management.md",
    "docs/state-estimation.md",
    "docs/battery-control.md",
    "docs/can-protocol.md",
    "docs/inspector.md",
    "docs/matlab-and-simulink.md",
    "docs/verification.md",
    "docs/known-limitations.md",
    "docs/dependency-and-license-information.md",
]

LINK_RE = re.compile(r"\[[^\]]+\]\(([^)#]+)(?:#[^)]+)?\)")
FORBIDDEN_PATH_RE = re.compile(r"(C:\\Users|C:/Users|(?<![A-Za-z])[A-Za-z]:[\\/]|file://)", re.IGNORECASE)
FORBIDDEN_DEV_RE = re.compile(
    r"(\bM(?:0|1|2|3|4|5|6|7|8|9|10|11)\b|\b(?:DEC|EDR|GAP|DEF)-\d+|\bProject Lead\b|\bEngineering Academy\b|\bcheckpoint/|v1_0_0_demo_session|m9_system_session|run_m6_experiments|krbms_m7_control_experiments|run_m10_mutations|m10_endurance_sil|test_m10_)"
)


def main() -> int:
    errors: list[str] = []

    for rel in REQUIRED_DOCS:
        if not (ROOT / rel).is_file():
            errors.append(f"MISSING_DOC: {rel}")

    for lic_rel in ("LICENSE", "NOTICE"):
        p_lic = ROOT / lic_rel
        if not p_lic.is_file() or p_lic.stat().st_size == 0:
            errors.append(f"MISSING_OR_EMPTY_LICENSE_FILE: {lic_rel}")

    if (ROOT / "Source").exists():
        errors.append("FORBIDDEN_DIR: Source/ exists inside public tree")

    md_files = sorted((ROOT / "docs").rglob("*.md")) + [
        ROOT / "README.md",
        ROOT / "CHANGELOG.md",
        ROOT / "THIRD_PARTY_NOTICES.md",
        ROOT / "CONTRIBUTING.md",
        ROOT / "SECURITY.md",
    ]
    checked = 0
    for md in md_files:
        if not md.is_file():
            continue
        checked += 1
        rel_str = md.relative_to(ROOT).as_posix()
        text = md.read_text(encoding="utf-8", errors="replace")
        if FORBIDDEN_PATH_RE.search(text):
            errors.append(f"FORBIDDEN_WORKSTATION_REF in {rel_str}")
        dev_hit = FORBIDDEN_DEV_RE.search(text)
        if dev_hit:
            errors.append(f"FORBIDDEN_DEV_ID in {rel_str}: {dev_hit.group(0)}")
        for m in LINK_RE.finditer(text):
            target = m.group(1).strip()
            if target.startswith("file://"):
                errors.append(f"ABSOLUTE_FILE_URI in {rel_str}: {target}")
                continue
            if not target or target.startswith(("http://", "https://", "mailto:")):
                continue
            resolved = (md.parent / target).resolve()
            if not resolved.exists():
                errors.append(f"BROKEN_LINK in {rel_str}: {target} -> {resolved}")

    if errors:
        print("FAILED check_docs:")
        for e in errors:
            print(" -", e)
        return 1

    print(f"PASS: All {len(REQUIRED_DOCS)} curated docs present, {checked} markdown files checked, links & hygiene valid.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
