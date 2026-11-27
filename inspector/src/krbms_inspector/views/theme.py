# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Dark motorsport telemetry visual theme and palette tokens for krBMS Inspector."""

from __future__ import annotations

import pyqtgraph as pg

from ..domain.state import DataQuality, SourceMode

pg.setConfigOptions(antialias=True, background="#11161F", foreground="#DCE4EF")

COLORS = {
    "bg_main": "#0D1117",
    "bg_card": "#151B25",
    "bg_elevated": "#1C2432",
    "border": "#2A3547",
    "text_primary": "#EAF0F8",
    "text_muted": "#8FA1B8",
    "accent_cyan": "#38BDF8",
    "ok_green": "#22C55E",
    "warn_amber": "#F59E0B",
    "crit_red": "#EF4444",
    "sim_blue": "#3B82F6",
    "unknown_slate": "#64748B",
}


def quality_color(q: DataQuality) -> str:
    return {
        DataQuality.FRESH: COLORS["ok_green"],
        DataQuality.SIMULATED: COLORS["sim_blue"],
        DataQuality.STALE: COLORS["warn_amber"],
        DataQuality.PARTIAL_GENERATION: COLORS["warn_amber"],
        DataQuality.INVALID: COLORS["crit_red"],
        DataQuality.UNSUPPORTED_PROTOCOL: COLORS["crit_red"],
        DataQuality.UNAVAILABLE: COLORS["unknown_slate"],
        DataQuality.DISCONNECTED: COLORS["unknown_slate"],
    }.get(q, COLORS["unknown_slate"])


def source_color(m: SourceMode) -> str:
    return {
        SourceMode.LIVE: COLORS["ok_green"],
        SourceMode.SIMULATION: COLORS["sim_blue"],
        SourceMode.REPLAY: "#A855F7",
        SourceMode.DISCONNECTED: COLORS["unknown_slate"],
    }.get(m, COLORS["unknown_slate"])


STYLESHEET = f"""
QMainWindow, QWidget {{
    background-color: {COLORS["bg_main"]};
    color: {COLORS["text_primary"]};
    font-family: "Segoe UI", "Inter", sans-serif;
    font-size: 12px;
}}
QFrame#Card {{
    background-color: {COLORS["bg_card"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 6px;
}}
QFrame#SafetyBanner {{
    background-color: {COLORS["bg_elevated"]};
    border-bottom: 2px solid {COLORS["border"]};
}}
QListWidget#NavSidebar {{
    background-color: {COLORS["bg_card"]};
    border-right: 1px solid {COLORS["border"]};
    outline: none;
    padding-top: 6px;
}}
QListWidget#NavSidebar::item {{
    padding: 10px 14px;
    border-left: 3px solid transparent;
    color: {COLORS["text_muted"]};
    font-weight: 600;
}}
QListWidget#NavSidebar::item:selected {{
    background-color: {COLORS["bg_elevated"]};
    color: {COLORS["text_primary"]};
    border-left: 3px solid {COLORS["accent_cyan"]};
}}
QPushButton, QComboBox {{
    background-color: {COLORS["bg_elevated"]};
    border: 1px solid {COLORS["border"]};
    border-radius: 4px;
    padding: 5px 10px;
    color: {COLORS["text_primary"]};
}}
QPushButton:hover {{
    border-color: {COLORS["accent_cyan"]};
}}
QPushButton:disabled {{
    color: {COLORS["text_muted"]};
    background-color: {COLORS["bg_card"]};
}}
QTableWidget {{
    background-color: {COLORS["bg_card"]};
    gridline-color: {COLORS["border"]};
    border: 1px solid {COLORS["border"]};
    selection-background-color: {COLORS["bg_elevated"]};
}}
QHeaderView::section {{
    background-color: {COLORS["bg_elevated"]};
    color: {COLORS["text_muted"]};
    border: 1px solid {COLORS["border"]};
    padding: 4px 6px;
    font-weight: 600;
}}
"""
