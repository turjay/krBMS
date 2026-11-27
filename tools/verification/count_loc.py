#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Reproducible source code inventory and LOC counter for krBMS public tree."""

from __future__ import annotations

import argparse
import pathlib
from collections import OrderedDict
from dataclasses import dataclass

ROOT = pathlib.Path(__file__).resolve().parents[2]

EXCLUDED_DIRS = {
    ".git",
    ".venv",
    "venv",
    "build",
    "out",
    "external",
    "slprj",
    "__pycache__",
    ".pytest_cache",
    ".mypy_cache",
    ".ruff_cache",
}

GENERATED_PROTOCOL_FILES = {
    "protocol/krBMS.dbc",
    "firmware/include/kr_can_ids.h",
    "inspector/src/krbms_inspector/protocol/spec_constants.py",
}
PROTOCOL_SPEC_FILES = {
    "protocol/krbms_can_spec.json",
    "protocol/golden_vectors.json",
}
BINARY_OR_MEDIA_SUFFIXES = {".png", ".svg", ".slx", ".mat", ".pdf", ".ico", ".slxc"}

BUCKETS = [
    "1. Original firmware C source",
    "2. Original firmware headers",
    "3. Firmware platform & application code",
    "4. Unit & integration tests",
    "5. SIL & emulation code",
    "6. Python Inspector code",
    "7. Python Inspector tests",
    "8. MATLAB scripts (.m)",
    "9. Simulink models (.slx)",
    "10. Verification & development tools",
    "11. Build & CI configuration",
    "12. Documentation (.md)",
    "13. Generated protocol artifacts & spec",
    "14. Third-party source code",
    "15. Sample traces, simulation CSV/MAT & images (non-LOC assets)",
]


@dataclass
class Stats:
    files: int = 0
    physical: int = 0
    code: int = 0
    comments: int = 0
    blank: int = 0
    bytes_total: int = 0


def _classify(rel: str) -> str:
    if rel in GENERATED_PROTOCOL_FILES or rel in PROTOCOL_SPEC_FILES:
        return "13. Generated protocol artifacts & spec"
    if rel.startswith("third_party/") or rel == "firmware/platform/stm32g4/LICENSE-STM32G4-CMSIS.txt":
        return "14. Third-party source code"
    if rel.startswith("models/simulink/") and rel.endswith(".slx"):
        return "9. Simulink models (.slx)"
    if rel.startswith("models/") and rel.endswith(".m"):
        return "8. MATLAB scripts (.m)"
    if rel.startswith("models/results/") or rel.startswith("docs/inspector/screenshots/") or rel.startswith("inspector/examples/"):
        return "15. Sample traces, simulation CSV/MAT & images (non-LOC assets)"
    if rel.startswith("tools/"):
        return "10. Verification & development tools"
    if (
        rel in ("CMakeLists.txt", "CMakePresets.json", ".gitignore", ".gitattributes", ".editorconfig", "inspector/pyproject.toml", "inspector/requirements-lock.txt")
        or rel.startswith("cmake/")
        or rel.startswith(".github/")
    ):
        return "11. Build & CI configuration"
    if rel.endswith(".md") or rel in ("LICENSE", "NOTICE"):
        return "12. Documentation (.md)"
    if rel.startswith("inspector/tests/"):
        return "7. Python Inspector tests"
    if rel.startswith("inspector/"):
        return "6. Python Inspector code"
    if rel.startswith("simulation/") or rel.startswith("tests/emulator/"):
        return "5. SIL & emulation code"
    if rel.startswith("tests/"):
        return "4. Unit & integration tests"
    if rel.startswith("firmware/platform/") or rel.startswith("firmware/application/"):
        return "3. Firmware platform & application code"
    if (rel.startswith("firmware/") or rel.startswith("config/")) and rel.endswith(".h"):
        return "2. Original firmware headers"
    if rel.startswith("firmware/") and rel.endswith(".c"):
        return "1. Original firmware C source"
    return "15. Sample traces, simulation CSV/MAT & images (non-LOC assets)"


def _count_text_file(path: pathlib.Path, ext: str) -> tuple[int, int, int, int]:
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    phys = len(lines)
    blank = comment = code = 0
    if ext in (".c", ".h", ".s", ".ld"):
        in_block = False
        for line in lines:
            s = line.strip()
            if not s:
                blank += 1
                continue
            if in_block:
                comment += 1
                if "*/" in s:
                    in_block = False
                continue
            if s.startswith("/*"):
                comment += 1
                if "*/" not in s[2:]:
                    in_block = True
                continue
            if s.startswith("//") or (ext == ".s" and (s.startswith("@") or s.startswith(";"))):
                comment += 1
                continue
            code += 1
    elif ext in (".py", ".sh", ".ps1", ".yml", ".yaml", ".toml", ".txt", ".cmake"):
        in_doc = False
        doc_delim = ""
        for line in lines:
            s = line.strip()
            if not s:
                blank += 1
                continue
            if ext == ".py":
                if in_doc:
                    comment += 1
                    if doc_delim in s:
                        in_doc = False
                    continue
                if s.startswith('"""') or s.startswith("'''"):
                    comment += 1
                    delim = s[:3]
                    if s.count(delim) == 1:
                        in_doc = True
                        doc_delim = delim
                    continue
            if s.startswith("#"):
                comment += 1
                continue
            code += 1
    elif ext == ".m":
        in_block = False
        for line in lines:
            s = line.strip()
            if not s:
                blank += 1
                continue
            if in_block:
                comment += 1
                if s.startswith("%}"):
                    in_block = False
                continue
            if s.startswith("%{"):
                comment += 1
                in_block = True
                continue
            if s.startswith("%"):
                comment += 1
                continue
            code += 1
    else:
        for line in lines:
            if not line.strip():
                blank += 1
            else:
                code += 1
    return phys, code, comment, blank


def collect() -> tuple[OrderedDict[str, Stats], int, int]:
    buckets: OrderedDict[str, Stats] = OrderedDict((b, Stats()) for b in BUCKETS)
    total_files = 0
    total_bytes = 0
    for p in sorted(ROOT.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(ROOT).as_posix()
        parts = rel.split("/")
        if any(part in EXCLUDED_DIRS for part in parts):
            continue
        if p.suffix.lower() in (".pyc", ".slxc", ".gcda", ".gcno", ".gcov", ".o", ".obj", ".tmp", ".bak"):
            continue
        bname = _classify(rel)
        st = buckets[bname]
        sz = p.stat().st_size
        st.files += 1
        st.bytes_total += sz
        total_files += 1
        total_bytes += sz
        suf = p.suffix.lower()
        if suf in BINARY_OR_MEDIA_SUFFIXES or bname in (
            "9. Simulink models (.slx)",
            "15. Sample traces, simulation CSV/MAT & images (non-LOC assets)",
        ):
            continue
        phys, code, comment, blank = _count_text_file(p, suf)
        st.physical += phys
        st.code += code
        st.comments += comment
        st.blank += blank
    return buckets, total_files, total_bytes


def main() -> int:
    parser = argparse.ArgumentParser(description="Count krBMS public repository LOC.")
    parser.parse_args()
    buckets, total_files, total_bytes = collect()
    for name, st in buckets.items():
        print(
            f"{name:<66} | files={st.files:3d} | phys={st.physical:6d} | code={st.code:6d} | cmt={st.comments:5d} | blk={st.blank:5d} | bytes={st.bytes_total:8d}"
        )
    print(f"TOTAL_PUBLIC_FILES={total_files} TOTAL_PUBLIC_BYTES={total_bytes}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
