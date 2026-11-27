#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
# Reproducible Linux Host ASan+UBSan and TSan execution script for krBMS.
# Requires Linux GCC or Clang with libasan, libubsan, libtsan, CMake >= 3.24, Ninja.
set -euo pipefail

echo "=== 1. Linux ASan + UBSan (Host + SIL) ==="
cmake --preset LinuxASanUBSan
cmake --build --preset LinuxASanUBSan
ASAN_OPTIONS=detect_leaks=1:strict_string_checks=1 \
UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
ctest --preset LinuxASanUBSan --output-on-failure

echo "=== 2. Linux ThreadSanitizer (Concurrency Stress) ==="
cmake --preset LinuxTSan
cmake --build --preset LinuxTSan --target test_rtos_concurrency
TSAN_OPTIONS=halt_on_error=1 \
ctest --preset LinuxTSan -R test_rtos_concurrency --output-on-failure
