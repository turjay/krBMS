# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Türkay Kurtaran
"""Main window integrating safety banner, source controls, 8 engineering views, and clean shutdown."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSlider,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from ..application.controller import InspectorController
from ..domain.state import BMS_STATE_NAMES, BatterySnapshot, CanTraceEntry, FaultEventRecord, SourceMode
from ..transport.firmware_sim import AVAILABLE_SCENARIOS
from .pages import (
    BalancingPage,
    CanTracePage,
    CellMonitorPage,
    DiagnosticsPage,
    EstimationControlPage,
    OverviewPage,
    SafetyFaultsPage,
    TemperatureMonitorPage,
)
from .theme import COLORS, STYLESHEET, quality_color, source_color

PAGE_TITLES = [
    "1. Overview",
    "2. Cell Monitor (130s)",
    "3. Temperature Monitor",
    "4. Safety & Faults",
    "5. Estimation & Control",
    "6. Balancing",
    "7. CAN Trace",
    "8. System Diagnostics",
]


class InspectorMainWindow(QMainWindow):
    def __init__(self, controller: InspectorController | None = None) -> None:
        super().__init__()
        self.controller = controller or InspectorController()
        self.setWindowTitle("krBMS Inspector — Formula Student 130s4p Telemetry (Read-Only)")
        self.resize(1360, 820)
        self.setStyleSheet(STYLESHEET)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # Persistent Safety / Provenance / Quality Banner
        banner = QFrame()
        banner.setObjectName("SafetyBanner")
        b_lay = QHBoxLayout(banner)
        b_lay.setContentsMargins(12, 8, 12, 8)
        self.lbl_source_badge = QLabel("SOURCE: DISCONNECTED")
        self.lbl_quality_badge = QLabel("QUALITY: DISCONNECTED")
        self.lbl_safety_badge = QLabel("SAFETY: UNAVAILABLE | HW AUTH: False | PHYS SDC: UNKNOWN")
        self.lbl_readonly_badge = QLabel("READ-ONLY TELEMETRY (CAN TX DISABLED)")
        self.lbl_readonly_badge.setStyleSheet(f"color: {COLORS['accent_cyan']}; font-weight: 700;")
        b_lay.addWidget(self.lbl_source_badge)
        b_lay.addWidget(self.lbl_quality_badge)
        b_lay.addWidget(self.lbl_safety_badge, stretch=1)
        b_lay.addWidget(self.lbl_readonly_badge)
        root.addWidget(banner)

        # Toolbar
        tb = QHBoxLayout()
        tb.setContentsMargins(10, 6, 10, 6)
        self.cmb_scenario = QComboBox()
        self.cmb_scenario.addItems(AVAILABLE_SCENARIOS)
        self.btn_start_sim = QPushButton("Run FW Sim")
        self.btn_open_replay = QPushButton("Open .asc Replay")
        self.btn_live_can = QPushButton("Live CAN (RO)")
        self.btn_disconnect = QPushButton("Disconnect")
        self.btn_replay_pause = QPushButton("Pause")
        self.cmb_replay_speed = QComboBox()
        self.cmb_replay_speed.addItems(["0.5x", "1x", "2x", "5x", "10x"])
        self.cmb_replay_speed.setCurrentText("1x")
        self.sld_replay_seek = QSlider(Qt.Horizontal)
        self.sld_replay_seek.setRange(0, 1000)
        self.sld_replay_seek.setMaximumWidth(140)
        self.btn_record = QPushButton("Record .asc")
        self.btn_export = QPushButton("Export CSV")

        for w in (
            QLabel("Sim Scenario:"),
            self.cmb_scenario,
            self.btn_start_sim,
            self.btn_open_replay,
            self.btn_live_can,
            self.btn_disconnect,
            self.btn_replay_pause,
            self.cmb_replay_speed,
            self.sld_replay_seek,
            self.btn_record,
            self.btn_export,
        ):
            tb.addWidget(w)
        root.addLayout(tb)

        # Body: Left Navigation + Stacked Pages
        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        self.nav = QListWidget()
        self.nav.setObjectName("NavSidebar")
        self.nav.setFixedWidth(210)
        self.nav.addItems(PAGE_TITLES)
        self.nav.setCurrentRow(0)

        self.stack = QStackedWidget()
        self.page_overview = OverviewPage()
        self.page_cells = CellMonitorPage()
        self.page_temps = TemperatureMonitorPage()
        self.page_safety = SafetyFaultsPage()
        self.page_est = EstimationControlPage()
        self.page_bal = BalancingPage()
        self.page_trace = CanTracePage()
        self.page_diag = DiagnosticsPage()

        for p in (
            self.page_overview,
            self.page_cells,
            self.page_temps,
            self.page_safety,
            self.page_est,
            self.page_bal,
            self.page_trace,
            self.page_diag,
        ):
            self.stack.addWidget(p)

        body.addWidget(self.nav)
        body.addWidget(self.stack, stretch=1)
        root.addLayout(body, stretch=1)

        # Wiring
        self.nav.currentRowChanged.connect(self.stack.setCurrentIndex)
        self.btn_start_sim.clicked.connect(lambda: self.controller.start_simulation(self.cmb_scenario.currentText()))
        self.btn_open_replay.clicked.connect(self._on_open_replay)
        self.btn_live_can.clicked.connect(lambda: self.controller.start_live_can())
        self.btn_disconnect.clicked.connect(self.controller.disconnect_source)
        self.btn_replay_pause.clicked.connect(self._on_toggle_pause)
        self.cmb_replay_speed.currentTextChanged.connect(self._on_speed_change)
        self.sld_replay_seek.sliderMoved.connect(lambda v: self.controller.seek_replay_fraction(v / 1000.0))
        self.btn_record.clicked.connect(self._on_toggle_record)
        self.btn_export.clicked.connect(self._on_export_csv)

        self.controller.snapshot_updated.connect(self._on_snapshot_updated)
        self.controller.error_reported.connect(self._on_error)
        self.controller.recording_changed.connect(self._on_recording_changed)
        self.controller.replay_progress.connect(self._on_replay_progress)
        self._replay_paused = False
        self._update_banner(self.controller.current_snapshot)

    def _on_open_replay(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Open Vector ASCII Trace", str(Path.cwd()), "CAN ASCII (*.asc)")
        if path:
            self.controller.start_replay(path)

    def _on_toggle_pause(self) -> None:
        self._replay_paused = not self._replay_paused
        self.btn_replay_pause.setText("Resume" if self._replay_paused else "Pause")
        self.controller.set_replay_paused(self._replay_paused)

    def _on_speed_change(self, txt: str) -> None:
        try:
            self.controller.set_replay_speed(float(txt.rstrip("x")))
        except ValueError:
            pass

    def _on_toggle_record(self) -> None:
        if self.controller.recorder.recording:
            self.controller.toggle_recording()
            return
        path, _ = QFileDialog.getSaveFileName(self, "Save CAN Recording (.asc)", str(Path.cwd() / "session.asc"), "CAN ASCII (*.asc)")
        if path:
            self.controller.toggle_recording(path)

    def _on_export_csv(self) -> None:
        out_dir = QFileDialog.getExistingDirectory(self, "Select CSV Export Directory", str(Path.cwd()))
        if out_dir:
            files = self.controller.export_all_csv(out_dir)
            self.statusBar().showMessage(f"Exported {len(files)} CSV files to {out_dir}", 4000)

    def _on_error(self, msg: str) -> None:
        self.statusBar().showMessage(f"ERROR: {msg}", 6000)

    def _on_recording_changed(self, active: bool, info: str) -> None:
        self.btn_record.setText("Stop Recording" if active else "Record .asc")
        self.statusBar().showMessage(("Recording: " if active else "Recording stopped: ") + info, 4000)

    def _on_replay_progress(self, pos: int, tot: int) -> None:
        if tot > 0 and not self.sld_replay_seek.isSliderDown():
            self.sld_replay_seek.setValue(int((pos / tot) * 1000))

    def _update_banner(self, snap: BatterySnapshot) -> None:
        sc = source_color(snap.source_mode)
        qc = quality_color(snap.overall_quality)
        self.lbl_source_badge.setText(f"SOURCE: {snap.source_mode.value}")
        self.lbl_source_badge.setStyleSheet(f"padding: 3px 8px; border-radius: 4px; background-color: {sc}; color: #0B0F17; font-weight: 700;")
        self.lbl_quality_badge.setText(f"QUALITY: {snap.overall_quality.value}")
        self.lbl_quality_badge.setStyleSheet(f"padding: 3px 8px; border-radius: 4px; background-color: {qc}; color: #0B0F17; font-weight: 700;")
        phys = "CLOSED" if (snap.phys_sdc_known and snap.phys_sdc_closed) else ("OPEN" if snap.phys_sdc_known else "UNKNOWN")
        state_str = BMS_STATE_NAMES.get(-1 if snap.bms_state is None else snap.bms_state, "UNAVAILABLE")
        self.lbl_safety_badge.setText(
            f"STATE: {state_str} | LOGICAL AMS: {snap.logical_ams_ok} | HW AUTH: {snap.hw_outputs_auth} | PHYS SDC: {phys}"
        )

    def _on_snapshot_updated(
        self,
        snap: BatterySnapshot,
        traces: list[CanTraceEntry],
        events: list[FaultEventRecord],
        trends: dict[str, list[float]],
    ) -> None:
        self._update_banner(snap)
        self.page_overview.update_view(snap, trends)
        self.page_cells.update_view(snap)
        self.page_temps.update_view(snap)
        self.page_safety.update_view(snap, events)
        self.page_est.update_view(snap, trends)
        self.page_bal.update_view(snap)
        self.page_trace.update_view(traces)
        self.page_diag.update_view(snap, self.controller.recorder.recording, self.controller.recorder.frames_written)

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self.controller.shutdown()
        super().closeEvent(event)
