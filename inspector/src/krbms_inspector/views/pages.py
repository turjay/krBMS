# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""All 8 PySide6 monitoring pages for krBMS Inspector (strictly read-only)."""

from __future__ import annotations

import math

import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ..domain.fault_catalog import FAULT_CATALOG, decode_mask_faults
from ..domain.state import (
    BAL_STATE_NAMES,
    BMS_STATE_NAMES,
    EST_STATE_NAMES,
    OPLIM_STATE_NAMES,
    BatterySnapshot,
    CanTraceEntry,
    FaultEventRecord,
)
from .theme import COLORS


def _fmt(val: float | int | None, fmt_str: str = "", suffix: str = "") -> str:
    if val is None or (isinstance(val, float) and math.isnan(val)):
        return "UNAVAILABLE"
    txt = format(val, fmt_str) if fmt_str else str(val)
    return f"{txt}{suffix}"


def _set_item(
    table: QTableWidget,
    row: int,
    col: int,
    text: str,
    *,
    bg: str | None = None,
    align_center: bool = False,
) -> None:
    item = QTableWidgetItem(text)
    item.setToolTip(text)
    if bg is not None:
        item.setBackground(QColor(bg))
    if align_center:
        item.setTextAlignment(Qt.AlignCenter)
    table.setItem(row, col, item)


def _make_card(title: str) -> tuple[QFrame, QLabel]:
    card = QFrame()
    card.setObjectName("Card")
    lay = QVBoxLayout(card)
    lay.setContentsMargins(10, 8, 10, 8)
    lbl_title = QLabel(title)
    lbl_title.setStyleSheet(f"color: {COLORS['text_muted']}; font-size: 11px; font-weight: 600;")
    lbl_val = QLabel("UNAVAILABLE")
    lbl_val.setWordWrap(True)
    lbl_val.setStyleSheet(f"color: {COLORS['text_primary']}; font-size: 15px; font-weight: 700;")
    lay.addWidget(lbl_title)
    lay.addWidget(lbl_val)
    return card, lbl_val


class OverviewPage(QWidget):
    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        grid = QGridLayout()
        cards_spec = [
            ("bms_state", "BMS State"),
            ("pack_v", "Pack V (Sum / HV)"),
            ("pack_curr", "Pack Current"),
            ("cell_minmax", "Cell Min / Max (delta)"),
            ("temp_minmax", "Cell Temp Min / Max"),
            ("soc", "State of Charge"),
            ("soh", "SOH Cap / Res"),
            ("limits", "DCL / CCL"),
            ("bal_state", "Balancing State"),
            ("fault_cnt", "Active / Latched Faults"),
        ]
        self.cards: dict[str, QLabel] = {}
        for idx, (key, title) in enumerate(cards_spec):
            frame, val_lbl = _make_card(title)
            self.cards[key] = val_lbl
            grid.addWidget(frame, idx // 5, idx % 5)
        root.addLayout(grid)

        charts_row = QHBoxLayout()
        self.plot_vi = pg.PlotWidget(title="Pack Voltage (V) & Current (A)")
        self.plot_vi.showGrid(x=True, y=True, alpha=0.2)
        self.curve_v = self.plot_vi.plot(pen=pg.mkPen(COLORS["accent_cyan"], width=2), name="V_sum (V)")
        self.curve_i = self.plot_vi.plot(pen=pg.mkPen(COLORS["warn_amber"], width=2), name="I_pack (A)")

        self.plot_soc = pg.PlotWidget(title="SOC (%) & Power Limits (A)")
        self.plot_soc.showGrid(x=True, y=True, alpha=0.2)
        self.curve_soc = self.plot_soc.plot(pen=pg.mkPen(COLORS["ok_green"], width=2), name="SOC (%)")
        self.curve_dcl = self.plot_soc.plot(pen=pg.mkPen(COLORS["sim_blue"], width=2), name="DCL (A)")
        self.curve_ccl = self.plot_soc.plot(pen=pg.mkPen("#A855F7", width=2), name="CCL (A)")

        charts_row.addWidget(self.plot_vi)
        charts_row.addWidget(self.plot_soc)
        root.addLayout(charts_row, stretch=2)

        self.seg_table = QTableWidget(5, 6)
        self.seg_table.setHorizontalHeaderLabels(
            ["Segment", "Valid Cells", "Min V (mV)", "Max V (mV)", "Min Temp (C)", "Max Temp (C)"]
        )
        seg_hdr = self.seg_table.horizontalHeader()
        seg_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        seg_hdr.setSectionResizeMode(0, QHeaderView.Stretch)
        self.seg_table.setEditTriggers(QTableWidget.NoEditTriggers)
        root.addWidget(self.seg_table, stretch=1)

    def update_view(self, snap: BatterySnapshot, trends: dict[str, list[float]]) -> None:
        self.cards["bms_state"].setText(BMS_STATE_NAMES.get(-1 if snap.bms_state is None else snap.bms_state, "UNAVAILABLE"))
        pv_s = _fmt(snap.pack_v_sum_v, ".1f", " V")
        pv_h = _fmt(snap.pack_v_hv_v, ".1f", " V")
        self.cards["pack_v"].setText(f"{pv_s} / {pv_h}")
        self.cards["pack_curr"].setText(_fmt(snap.pack_curr_a, ".1f", " A"))
        if snap.min_cell_v is not None and snap.max_cell_v is not None:
            dv_mv = (snap.max_cell_v - snap.min_cell_v) * 1000.0
            self.cards["cell_minmax"].setText(f"{snap.min_cell_v:.3f} / {snap.max_cell_v:.3f} V ({dv_mv:.0f} mV)")
        else:
            self.cards["cell_minmax"].setText("UNAVAILABLE")
        if snap.min_temp_c is not None and snap.max_temp_c is not None:
            self.cards["temp_minmax"].setText(f"{snap.min_temp_c:.1f} / {snap.max_temp_c:.1f} C")
        else:
            self.cards["temp_minmax"].setText("UNAVAILABLE")
        self.cards["soc"].setText(_fmt(snap.soc_pct, ".2f", " %") if snap.soc_valid else "UNAVAILABLE")
        if snap.soh_valid:
            self.cards["soh"].setText(f"{_fmt(snap.soh_cap_pct, '.1f', '%')} / {_fmt(snap.soh_res_pct, '.1f', '%')}")
        else:
            self.cards["soh"].setText("UNAVAILABLE")
        if snap.oplim_valid:
            self.cards["limits"].setText(f"{_fmt(snap.dcl_a, '.0f', ' A')} / {_fmt(snap.ccl_a, '.0f', ' A')}")
        else:
            self.cards["limits"].setText("UNAVAILABLE")
        self.cards["bal_state"].setText(BAL_STATE_NAMES.get(-1 if snap.bal_state is None else snap.bal_state, "UNAVAILABLE"))
        act_cnt = bin(snap.active_fault_mask_lo).count("1")
        lat_cnt = bin(snap.latched_fault_mask_lo).count("1")
        self.cards["fault_cnt"].setText(f"{act_cnt} active / {lat_cnt} latched")

        t = trends.get("t", [])
        if t:
            self.curve_v.setData(t, trends.get("v", []))
            self.curve_i.setData(t, trends.get("i", []))
            self.curve_soc.setData(t, trends.get("soc", []))
            self.curve_dcl.setData(t, trends.get("dcl", []))
            self.curve_ccl.setData(t, trends.get("ccl", []))

        for seg in range(5):
            _set_item(self.seg_table, seg, 0, f"Seg {seg} (SG {seg*26}..{seg*26+25})")
            _set_item(self.seg_table, seg, 1, f"{snap.seg_valid_cells[seg]} / 26")
            _set_item(self.seg_table, seg, 2, _fmt(snap.seg_min_mv[seg]))
            _set_item(self.seg_table, seg, 3, _fmt(snap.seg_max_mv[seg]))
            _set_item(self.seg_table, seg, 4, _fmt(snap.seg_min_temp_c[seg]))
            _set_item(self.seg_table, seg, 5, _fmt(snap.seg_max_temp_c[seg]))


class CellMonitorPage(QWidget):
    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        top = QHBoxLayout()
        self.lbl_sweep = QLabel("Sweep Gen: UNAVAILABLE | Partial: False | Drops: 0 | Dup: 0 | OOO: 0")
        self.seg_filter = QComboBox()
        self.seg_filter.addItems(["All 130 Groups", "Segment 0 (0-25)", "Segment 1 (26-51)", "Segment 2 (52-77)", "Segment 3 (78-103)", "Segment 4 (104-129)"])
        self.seg_filter.currentIndexChanged.connect(self._refresh_last)
        top.addWidget(self.lbl_sweep)
        top.addStretch()
        top.addWidget(QLabel("View:"))
        top.addWidget(self.seg_filter)
        root.addLayout(top)

        self.plot_bars = pg.PlotWidget(title="130-Series-Group Cell Voltages (V)")
        self.plot_bars.showGrid(x=True, y=True, alpha=0.2)
        self.plot_bars.setYRange(2.4, 4.35)
        self.bars = pg.BarGraphItem(x=list(range(130)), height=[0.0] * 130, width=0.7, brush=COLORS["accent_cyan"])
        self.plot_bars.addItem(self.bars)
        root.addWidget(self.plot_bars, stretch=2)

        self.table = QTableWidget(130, 6)
        self.table.setHorizontalHeaderLabels(["SG Index", "Segment", "Local", "Voltage (mV)", "Valid", "Bal Req / Obs"])
        c_hdr = self.table.horizontalHeader()
        c_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        c_hdr.setSectionResizeMode(5, QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        root.addWidget(self.table, stretch=2)
        self._last_snap = BatterySnapshot()

    def _refresh_last(self) -> None:
        self.update_view(self._last_snap)

    def update_view(self, snap: BatterySnapshot) -> None:
        self._last_snap = snap
        gen_txt = _fmt(snap.cell_sweep_gen)
        self.lbl_sweep.setText(
            f"Sweep Gen: {gen_txt} | Complete: {snap.cell_sweep_complete} | "
            f"Partial: {snap.cell_sweep_partial} | Drops: {snap.cell_sweep_drops} | "
            f"Dup: {snap.cell_sweep_duplicates} | OOO: {snap.cell_sweep_out_of_order}"
        )
        sel = self.seg_filter.currentIndex()
        lo, hi = (0, 130) if sel == 0 else ((sel - 1) * 26, sel * 26)
        xs = list(range(lo, hi))
        hs = [((snap.cell_mv[i] / 1000.0) if (snap.cell_valid[i] and snap.cell_mv[i] is not None) else 0.0) for i in xs]
        self.bars.setOpts(x=xs, height=hs, width=0.7)

        for i in range(130):
            visible = lo <= i < hi
            self.table.setRowHidden(i, not visible)
            if not visible:
                continue
            _set_item(self.table, i, 0, str(i))
            _set_item(self.table, i, 1, str(i // 26))
            _set_item(self.table, i, 2, str(i % 26))
            mv_txt = _fmt(snap.cell_mv[i]) if snap.cell_valid[i] else "UNAVAILABLE"
            _set_item(self.table, i, 3, mv_txt)
            _set_item(self.table, i, 4, "YES" if snap.cell_valid[i] else "NO")
            _set_item(self.table, i, 5, f"{int(snap.bal_req_mask[i])} / {int(snap.bal_obs_mask[i])}")


class TemperatureMonitorPage(QWidget):
    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        self.lbl_info = QLabel("Active Temp Channels: 0 | Sweep Complete: False")
        root.addWidget(self.lbl_info)
        self.plot = pg.PlotWidget(title="Cell NTC Temperatures (degC)")
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.bars = pg.BarGraphItem(x=[], height=[], width=0.7, brush=COLORS["warn_amber"])
        self.plot.addItem(self.bars)
        root.addWidget(self.plot, stretch=2)

        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["Channel", "Temp (degC)", "Valid", "Status"])
        t_hdr = self.table.horizontalHeader()
        t_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        t_hdr.setSectionResizeMode(3, QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        root.addWidget(self.table, stretch=2)

    def update_view(self, snap: BatterySnapshot) -> None:
        cnt = snap.active_temp_count
        self.lbl_info.setText(f"Active Temp Channels: {cnt} | Sweep Gen: {_fmt(snap.temp_sweep_gen)} | Complete: {snap.temp_sweep_complete}")
        xs = list(range(cnt))
        hs = [(snap.temp_c[i] if (snap.temp_valid[i] and snap.temp_c[i] is not None) else 0.0) for i in xs]
        self.bars.setOpts(x=xs, height=hs, width=0.7)
        self.table.setRowCount(cnt)
        for i in range(cnt):
            _set_item(self.table, i, 0, f"T{i}")
            _set_item(self.table, i, 1, _fmt(snap.temp_c[i], ".1f") if snap.temp_valid[i] else "UNAVAILABLE")
            _set_item(self.table, i, 2, "YES" if snap.temp_valid[i] else "NO")
            _set_item(self.table, i, 3, "VALID" if snap.temp_valid[i] else "UNAVAILABLE / FAULT")


class SafetyFaultsPage(QWidget):
    """Safety & Faults page — read-only telemetry; strictly NO fault clear control."""

    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        self.lbl_banner = QLabel("Logical AMS: UNAVAILABLE | HW Outputs Auth: False | Physical SDC: UNKNOWN (No physical clear control in Inspector)")
        self.lbl_banner.setWordWrap(True)
        self.lbl_banner.setStyleSheet(f"padding: 8px; background-color: {COLORS['bg_elevated']}; border: 1px solid {COLORS['border']}; font-weight: 600;")
        root.addWidget(self.lbl_banner)

        row = QHBoxLayout()
        self.fault_table = QTableWidget(0, 5)
        self.fault_table.setHorizontalHeaderLabels(["ID", "Fault Name", "Severity", "Active", "Latched"])
        f_hdr = self.fault_table.horizontalHeader()
        f_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        f_hdr.setSectionResizeMode(1, QHeaderView.Stretch)
        self.fault_table.setEditTriggers(QTableWidget.NoEditTriggers)

        self.event_table = QTableWidget(0, 6)
        self.event_table.setHorizontalHeaderLabels(["Time (ms)", "Fault", "Type", "Ch/Dev", "Meas", "BMS State"])
        e_hdr = self.event_table.horizontalHeader()
        e_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        e_hdr.setSectionResizeMode(1, QHeaderView.Stretch)
        e_hdr.setSectionResizeMode(5, QHeaderView.Stretch)
        self.event_table.setEditTriggers(QTableWidget.NoEditTriggers)
        row.addWidget(self.fault_table)
        row.addWidget(self.event_table)
        root.addLayout(row)

    def update_view(self, snap: BatterySnapshot, events: list[FaultEventRecord]) -> None:
        phys_txt = "CLOSED" if (snap.phys_sdc_known and snap.phys_sdc_closed) else ("OPEN" if snap.phys_sdc_known else "UNKNOWN")
        self.lbl_banner.setText(
            f"BMS State: {BMS_STATE_NAMES.get(-1 if snap.bms_state is None else snap.bms_state, 'UNAVAILABLE')} | "
            f"Logical AMS OK: {snap.logical_ams_ok} | SW Latch: {snap.sdc_sw_latch} | "
            f"Ext Latch: {snap.ext_latch_active} | HW Auth: {snap.hw_outputs_auth} | "
            f"Physical SDC: {phys_txt} | First Crit Fault: {snap.first_crit_fault}"
        )
        rows = []
        for fid in range(1, 32):
            act = bool((snap.active_fault_mask_lo >> fid) & 1)
            lat = bool((snap.latched_fault_mask_lo >> fid) & 1)
            if act or lat:
                meta = FAULT_CATALOG.get(fid)
                rows.append((fid, meta.name if meta else f"FAULT_{fid}", meta.severity if meta else "UNKNOWN", act, lat))
        self.fault_table.setRowCount(len(rows))
        for r, (fid, name, sev, act, lat) in enumerate(rows):
            _set_item(self.fault_table, r, 0, str(fid))
            _set_item(self.fault_table, r, 1, name)
            _set_item(self.fault_table, r, 2, sev)
            _set_item(self.fault_table, r, 3, "ACTIVE" if act else "No")
            _set_item(self.fault_table, r, 4, "LATCHED" if lat else "No")

        recent = list(reversed(events[-100:]))
        self.event_table.setRowCount(len(recent))
        for r, ev in enumerate(recent):
            _set_item(self.event_table, r, 0, f"{ev.rx_time_ms:.1f}")
            _set_item(self.event_table, r, 1, ev.fault_name)
            _set_item(self.event_table, r, 2, str(ev.event_type))
            _set_item(self.event_table, r, 3, str(ev.channel_or_dev))
            _set_item(self.event_table, r, 4, str(ev.meas_value))
            _set_item(self.event_table, r, 5, BMS_STATE_NAMES.get(ev.bms_state, str(ev.bms_state)))


class EstimationControlPage(QWidget):
    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        grid = QGridLayout()
        specs = [
            ("est_state", "Estimator State & Model"),
            ("soc", "SOC & Confidence"),
            ("soh", "SOH Cap / SOH Res / R0"),
            ("oplim", "OpLimits State & Provenance"),
            ("dcl_ccl", "DCL / CCL (A)"),
            ("energy", "Net / Abs Charge (Ah)"),
        ]
        self.cards: dict[str, QLabel] = {}
        for i, (k, title) in enumerate(specs):
            c, l = _make_card(title)
            self.cards[k] = l
            grid.addWidget(c, i // 3, i % 3)
        root.addLayout(grid)

        self.plot = pg.PlotWidget(title="Estimated SOC (%) vs DCL / CCL (A)")
        self.plot.showGrid(x=True, y=True, alpha=0.2)
        self.c_soc = self.plot.plot(pen=pg.mkPen(COLORS["ok_green"], width=2), name="SOC %")
        self.c_dcl = self.plot.plot(pen=pg.mkPen(COLORS["accent_cyan"], width=2), name="DCL A")
        self.c_ccl = self.plot.plot(pen=pg.mkPen(COLORS["warn_amber"], width=2), name="CCL A")
        root.addWidget(self.plot, stretch=2)

    def update_view(self, snap: BatterySnapshot, trends: dict[str, list[float]]) -> None:
        es = EST_STATE_NAMES.get(-1 if snap.est_state is None else snap.est_state, "UNAVAILABLE")
        self.cards["est_state"].setText(f"{es} | Model={_fmt(snap.model_id)} | Prov={_fmt(snap.est_prov)}")
        self.cards["soc"].setText(
            f"{_fmt(snap.soc_pct, '.2f', '%')} (Conf: {_fmt(snap.soc_conf_pct, '', '%')})"
            if snap.soc_valid
            else "UNAVAILABLE"
        )
        self.cards["soh"].setText(
            f"{_fmt(snap.soh_cap_pct, '.1f', '%')} / {_fmt(snap.soh_res_pct, '.1f', '%')} | R0={_fmt(snap.est_r0_mohm, '.1f', ' mOhm')}"
            if snap.soh_valid
            else "UNAVAILABLE"
        )
        os_txt = OPLIM_STATE_NAMES.get(-1 if snap.oplim_state is None else snap.oplim_state, "UNAVAILABLE")
        self.cards["oplim"].setText(f"{os_txt} | Prov={_fmt(snap.oplim_prov)} | LimCh={_fmt(snap.dcl_lim_ch)}")
        self.cards["dcl_ccl"].setText(
            f"DCL={_fmt(snap.dcl_a, '.1f', ' A')} / CCL={_fmt(snap.ccl_a, '.1f', ' A')}"
            if snap.oplim_valid
            else "UNAVAILABLE (Fail-Safe 0 A)"
        )
        self.cards["energy"].setText(f"{_fmt(snap.cum_net_charge_ah, '.3f', ' Ah')} / {_fmt(snap.cum_abs_throughput_ah, '.3f', ' Ah')}")

        t = trends.get("t", [])
        if t:
            self.c_soc.setData(t, trends.get("soc", []))
            self.c_dcl.setData(t, trends.get("dcl", []))
            self.c_ccl.setData(t, trends.get("ccl", []))


class BalancingPage(QWidget):
    """Read-only Balancing supervision page — strictly NO manual balancing activation control."""

    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        self.lbl_status = QLabel("Balancing State: UNAVAILABLE (Read-Only Telemetry)")
        self.lbl_status.setWordWrap(True)
        self.lbl_status.setStyleSheet(f"padding: 8px; background-color: {COLORS['bg_elevated']}; border: 1px solid {COLORS['border']}; font-weight: 600;")
        root.addWidget(self.lbl_status)

        self.table = QTableWidget(13, 10)
        self.table.setHorizontalHeaderLabels([f"Col {c}" for c in range(10)])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        root.addWidget(self.table)

    def update_view(self, snap: BatterySnapshot) -> None:
        bs = BAL_STATE_NAMES.get(-1 if snap.bal_state is None else snap.bal_state, "UNAVAILABLE")
        self.lbl_status.setText(
            f"State: {bs} | Prov: {_fmt(snap.bal_prov)} | HW Auth: {snap.bal_hw_auth} | "
            f"Obs Known: {snap.bal_obs_known} | Req/Obs Cnt: {_fmt(snap.bal_req_cnt)}/{_fmt(snap.bal_obs_cnt)} | "
            f"Mismatch: {snap.bal_readback_mismatch} | Unintended: {snap.bal_unintended_active} | "
            f"Unverifiable: {snap.bal_state_unverifiable}"
        )
        for sg in range(130):
            r, c = divmod(sg, 10)
            req = snap.bal_req_mask[sg]
            obs = snap.bal_obs_mask[sg]
            if req and obs:
                txt, bg = f"SG{sg}: R+O", "#14532D"
            elif req and not obs:
                txt, bg = f"SG{sg}: REQ", "#1E3A8A"
            elif not req and obs:
                txt, bg = f"SG{sg}: UNINT!", "#7F1D1D"
            else:
                txt, bg = f"SG{sg}: OFF", COLORS["bg_card"]
            _set_item(self.table, r, c, txt, bg=bg, align_center=True)


class CanTracePage(QWidget):
    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        bar = QHBoxLayout()
        self.filter_box = QLineEdit()
        self.filter_box.setPlaceholderText("Filter by CAN ID hex (e.g. 0x100) or name...")
        self.chk_pause = QCheckBox("Freeze View")
        bar.addWidget(QLabel("Filter:"))
        bar.addWidget(self.filter_box)
        bar.addWidget(self.chk_pause)
        root.addLayout(bar)

        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["Time (ms)", "CAN ID", "Name", "DLC", "Raw Data (Hex)", "Status", "Signals Summary"])
        tr_hdr = self.table.horizontalHeader()
        tr_hdr.setSectionResizeMode(QHeaderView.ResizeToContents)
        tr_hdr.setSectionResizeMode(2, QHeaderView.Stretch)
        tr_hdr.setSectionResizeMode(4, QHeaderView.Stretch)
        tr_hdr.setSectionResizeMode(6, QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        root.addWidget(self.table)

    def update_view(self, traces: list[CanTraceEntry]) -> None:
        if self.chk_pause.isChecked():
            return
        flt = self.filter_box.text().strip().lower()
        shown = [
            e
            for e in reversed(traces)
            if not flt or flt in f"0x{e.can_id:03x}" or flt in e.msg_name.lower() or flt in e.status.lower()
        ][:200]
        self.table.setRowCount(len(shown))
        for r, e in enumerate(shown):
            _set_item(self.table, r, 0, f"{e.rx_time_ms:.2f}")
            _set_item(self.table, r, 1, f"0x{e.can_id:03X}")
            _set_item(self.table, r, 2, e.msg_name)
            _set_item(self.table, r, 3, str(e.dlc))
            _set_item(self.table, r, 4, e.raw_hex)
            _set_item(self.table, r, 5, e.status)
            _set_item(self.table, r, 6, e.summary)


class DiagnosticsPage(QWidget):
    def __init__(self) -> None:
        super().__init__()
        root = QVBoxLayout(self)
        self.table = QTableWidget(0, 2)
        self.table.setHorizontalHeaderLabels(["Diagnostic Metric", "Observed Value"])
        d_hdr = self.table.horizontalHeader()
        d_hdr.setSectionResizeMode(0, QHeaderView.ResizeToContents)
        d_hdr.setSectionResizeMode(1, QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        root.addWidget(self.table)

    def update_view(self, snap: BatterySnapshot, rec_active: bool, rec_frames: int) -> None:
        rows = [
            ("Source Mode", snap.source_mode.value),
            ("Overall Data Quality", snap.overall_quality.value),
            ("Protocol Supported", f"{snap.protocol_supported} (v{_fmt(snap.proto_major)}.{_fmt(snap.proto_minor)})"),
            ("Firmware Version", snap.fw_version),
            ("Producer Restarts Observed", str(snap.producer_restart_count)),
            ("Config Origin / TargetHW / Calibrated", f"{_fmt(snap.cfg_origin)} / {snap.is_target_hw} / {snap.calibrated}"),
            ("Config CRC16 (lo)", f"0x{snap.cfg_crc16:04X}" if snap.cfg_crc16 is not None else "UNAVAILABLE"),
            ("CAN Bus-Off / Error-Passive", f"{snap.can_bus_off} / {snap.can_err_passive}"),
            ("CAN TEC / REC", f"{_fmt(snap.can_tec)} / {_fmt(snap.can_rec)}"),
            ("FW TX / RX Queue Overflows", f"{snap.tx_ovf_cnt} / {snap.rx_ovf_cnt}"),
            ("AFE Valid IC Count", _fmt(snap.afe_valid_cnt)),
            ("isoSPI Port A / Port B / Redundant Ring", f"{snap.port_a_ok} / {snap.port_b_ok} / {snap.redundant_ring}"),
            ("Total RX Frames / Bad Frames / Unsupported IDs", f"{snap.total_rx_frames} / {snap.bad_frame_count} / {snap.unsupported_id_count}"),
            ("Stale Message IDs", ", ".join(f"0x{i:03X}" for i in sorted(snap.stale_ids)) or "None"),
            ("Recorder Active / Frames Written", f"{rec_active} / {rec_frames}"),
        ]
        self.table.setRowCount(len(rows))
        for r, (k, v) in enumerate(rows):
            _set_item(self.table, r, 0, k)
            _set_item(self.table, r, 1, v)
