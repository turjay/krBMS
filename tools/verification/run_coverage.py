#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""
Collect gcov line, branch & uncovered-function statistics for krBMS host coverage builds.
Parses `gcov -b -c -f` output cleanly when `gcovr` is unavailable.
"""

import pathlib
import re
import subprocess
import sys


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: run_coverage.py <coverage_build_dir>")
        return 2

    build_dir = pathlib.Path(sys.argv[1]).resolve()
    gcda_files = sorted(build_dir.rglob("*.gcda"))
    if not gcda_files:
        print(f"No .gcda files found under {build_dir}. Run `ctest --preset Coverage` first.")
        return 1

    print(f"Found {len(gcda_files)} .gcda instrumentation files under {build_dir}\n")
    summary = {}
    out_dir = build_dir / "gcov_reports"
    out_dir.mkdir(parents=True, exist_ok=True)

    for gcda in gcda_files:
        low = str(gcda).lower()
        if "unity" in low or "tests" in low or "emulator" in low:
            continue
        res = subprocess.run(
            ["gcov", "-b", "-c", str(gcda)],
            cwd=str(out_dir),
            capture_output=True,
            text=True,
        )
        cur_file = None
        for line in res.stdout.splitlines():
            s = line.strip()
            m_file = re.match(r"^File '(.+)'$", s)
            if m_file:
                cur_file = m_file.group(1).replace("\\", "/")
                continue
            if not cur_file or "firmware/" not in cur_file:
                continue
            rec = summary.setdefault(
                cur_file,
                {"line_pct": 0.0, "lines": 0, "branch_pct": 100.0, "taken_pct": 100.0, "branches": 0},
            )
            m_cov = re.match(r"^Lines executed:([0-9.]+)% of (\d+)$", s)
            if m_cov:
                rec["line_pct"] = float(m_cov.group(1))
                rec["lines"] = int(m_cov.group(2))
            m_br = re.match(r"^Branches executed:([0-9.]+)% of (\d+)$", s)
            if m_br:
                rec["branch_pct"] = float(m_br.group(1))
                rec["branches"] = int(m_br.group(2))
            m_tk = re.match(r"^Taken at least once:([0-9.]+)% of (\d+)$", s)
            if m_tk:
                rec["taken_pct"] = float(m_tk.group(1))

    # Extract uncovered functions from generated .gcov files
    uncov_by_file = {}
    for gpath in sorted(out_dir.glob("*.gcov")):
        lines_txt = gpath.read_text(errors="ignore").splitlines()
        if not lines_txt:
            continue
        src = lines_txt[0].split("Source:")[-1].replace("\\", "/")
        if "firmware/" not in src:
            continue
        short_src = src[src.find("firmware/"):]
        uncovs = []
        for l in lines_txt:
            if l.startswith("function ") and "called 0 " in l:
                uncovs.append(l.split()[1])
        if uncovs:
            uncov_by_file[short_src] = uncovs

    print(
        f"{'Source File':<42} {'Covered':>7} {'Lines':>6} {'Lines%':>8} "
        f"{'BrExec%':>8} {'BrTaken%':>9} {'Branches':>9}  UncovFuncs"
    )
    print("-" * 114)
    tot_exec = 0
    tot_lines = 0
    tot_br_exec = 0.0
    tot_br_taken = 0.0
    tot_branches = 0

    for fname in sorted(summary):
        r = summary[fname]
        cov_l = round((r["line_pct"] / 100.0) * r["lines"])
        tot_exec += cov_l
        tot_lines += r["lines"]
        tot_br_exec += (r["branch_pct"] / 100.0) * r["branches"]
        tot_br_taken += (r["taken_pct"] / 100.0) * r["branches"]
        tot_branches += r["branches"]
        short = fname[fname.find("firmware/"):]
        uf = ", ".join(uncov_by_file.get(short, [])) or "-"
        print(
            f"{short:<42} {cov_l:>7d} {r['lines']:>6d} {r['line_pct']:>7.2f}% "
            f"{r['branch_pct']:>7.2f}% {r['taken_pct']:>8.2f}% {r['branches']:>9d}  {uf}"
        )

    if tot_lines > 0:
        line_all = (tot_exec / tot_lines) * 100.0
        br_all = (tot_br_exec / tot_branches) * 100.0 if tot_branches > 0 else 100.0
        tk_all = (tot_br_taken / tot_branches) * 100.0 if tot_branches > 0 else 100.0
        print("-" * 114)
        print(
            f"{'TOTAL (krBMS firmware under host tests)':<42} {tot_exec:>7d} {tot_lines:>6d} {line_all:>7.2f}% "
            f"{br_all:>7.2f}% {tk_all:>8.2f}% {tot_branches:>9d}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
