# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Offscreen PySide6 + pytest-qt UI, safety policy, bounded memory, and shutdown tests."""

from __future__ import annotations

import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QPushButton

from krbms_inspector.application.controller import InspectorController
from krbms_inspector.domain.state import DataQuality, SourceMode
from krbms_inspector.protocol.dbc_codec import crc8_sae_j1850
from krbms_inspector.transport.base import RawCanFrame
from krbms_inspector.views.main_window import InspectorMainWindow


def test_gui_8_pages_safety_policy_and_bounded_memory(qtbot) -> None:
    ctrl = InspectorController(ui_refresh_ms=40, max_trace_entries=2000, max_trend_points=600)
    win = InspectorMainWindow(controller=ctrl)
    qtbot.addWidget(win)
    win.show()

    # Verify all 8 pages exist
    assert win.stack.count() == 8
    assert win.nav.count() == 8

    # Safety isolation audit: NEVER provide fault-clear, manual balancing, or contactor controls
    forbidden_terms = ("clear fault", "reset fault", "enable bal", "activate bal", "start bal", "close contactor", "send can")
    for btn in win.findChildren(QPushButton):
        txt = btn.text().lower()
        assert not any(term in txt for term in forbidden_terms), f"Forbidden safety control button found: {btn.text()}"

    # Initial disconnected state uses UNAVAILABLE (never fake zeros)
    assert ctrl.current_snapshot.overall_quality == DataQuality.DISCONNECTED
    assert "UNAVAILABLE" in win.page_overview.cards["pack_v"].text()

    # Pump 3000 simulated heartbeat frames -> verify trace buffer stays bounded to 2000
    hb_raw = bytearray.fromhex("100511000A000000")
    hb_raw[7] = crc8_sae_j1850(bytes(hb_raw[:7]))
    hb = bytes(hb_raw)
    ctrl._reset_session(SourceMode.SIMULATION, connected=True)
    for i in range(3000):
        ctrl._on_raw_frame(RawCanFrame(can_id=0x100, dlc=8, data=hb, rx_time_ms=float(i * 10)))
    assert len(ctrl.trace_entries) == 2000

    ctrl.flush_ui_now()
    qtbot.wait(50)
    for w, h in ((1280, 720), (1920, 1080)):
        win.resize(w, h)
        for page_idx in range(8):
            win.nav.setCurrentRow(page_idx)
            assert win.stack.currentIndex() == page_idx
    assert win.page_safety.lbl_banner.wordWrap()
    assert win.page_bal.lbl_status.wordWrap()
    assert win.page_safety.fault_table.horizontalHeader().sectionResizeMode(1) == win.page_safety.fault_table.horizontalHeader().ResizeMode.Stretch

    # Disconnect cleanly clears connected flag & quality
    ctrl.disconnect_source()
    assert ctrl.current_snapshot.overall_quality == DataQuality.DISCONNECTED
    assert not ctrl.current_snapshot.connected

    # Close cleanly terminates timers/adapters
    win.close()
    time.sleep(0.05)
