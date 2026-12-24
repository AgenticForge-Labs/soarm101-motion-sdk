"""Teleoperation tab and leader state for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

from typing import Any

from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.constants import (
    ARM_JOINTS,
    DEFAULT_TELEOP_STREAM_FREQUENCY_HZ,
)
from soarm101_motion.gui.telemetry_plot import TeleopMotionTrace
from soarm101_motion.gui.teleop_rate import (
    DEFAULT_TELEOP_TRACKING_PRESET,
    TELEOP_TRACKING_PRESETS,
)


class TeleopMixin:
    def _build_teleop_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(9)

        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(9)

        top_controls = QHBoxLayout()
        top_controls.setSpacing(9)
        self.teleop_coordination_box = self._build_coordination_panel()
        top_controls.addWidget(self.teleop_coordination_box, 1)

        teleop = QGroupBox("Live leader → follower teleoperation")
        self.teleop_settings_box = teleop
        teleop_grid = QGridLayout(teleop)
        teleop_grid.setColumnStretch(1, 1)
        teleop_grid.setColumnStretch(3, 1)

        teleop_grid.addWidget(QLabel("Mapping"), 0, 0)
        self.teleop_mode_combo = QComboBox()
        self.teleop_mode_combo.addItem("Relative / clutch-safe", "relative")
        self.teleop_mode_combo.addItem("Absolute calibrated angles", "absolute")
        self.teleop_mode_combo.setCurrentIndex(self.teleop_mode_combo.findData("absolute"))
        teleop_grid.addWidget(self.teleop_mode_combo, 0, 1)

        teleop_grid.addWidget(QLabel("Rate"), 0, 2)
        self.teleop_rate_combo = QComboBox()
        self.teleop_rate_combo.addItem("5 Hz — slow check", 5.0)
        self.teleop_rate_combo.addItem("10 Hz — diagnostic", 10.0)
        self.teleop_rate_combo.addItem("20 Hz — default", 20.0)
        self.teleop_rate_combo.addItem("50 Hz — experimental", 50.0)
        default_rate_index = self.teleop_rate_combo.findData(
            DEFAULT_TELEOP_STREAM_FREQUENCY_HZ
        )
        if default_rate_index >= 0:
            self.teleop_rate_combo.setCurrentIndex(default_rate_index)
        teleop_grid.addWidget(self.teleop_rate_combo, 0, 3)

        teleop_grid.addWidget(QLabel("Gripper speed"), 1, 0)
        self.teleop_gripper_speed_combo = self._new_gripper_speed_combo()
        teleop_grid.addWidget(self.teleop_gripper_speed_combo, 1, 1)

        teleop_grid.addWidget(QLabel("Tracking response"), 1, 2)
        self.teleop_tracking_combo = QComboBox()
        for preset in TELEOP_TRACKING_PRESETS:
            self.teleop_tracking_combo.addItem(preset.label, preset.key)
        tracking_index = self.teleop_tracking_combo.findData(
            DEFAULT_TELEOP_TRACKING_PRESET
        )
        if tracking_index >= 0:
            self.teleop_tracking_combo.setCurrentIndex(tracking_index)
        self.teleop_tracking_combo.setToolTip(
            "Controls how aggressively the follower closes the gap to the leader. "
            "The stream rate and lower-level safety envelope remain separate."
        )
        teleop_grid.addWidget(self.teleop_tracking_combo, 1, 3)

        self.teleop_gripper_check = QCheckBox("Mirror gripper; hold at contact")
        self.teleop_gripper_check.setChecked(True)
        self.teleop_gripper_check.setToolTip(
            "The follower closes gradually. If its gripper stops against an object, "
            "it holds that opening until you open the leader gripper."
        )
        teleop_grid.addWidget(self.teleop_gripper_check, 2, 0, 1, 2)

        self.teleop_button = QPushButton("Align follower and start")
        self.teleop_button.clicked.connect(self._toggle_teleop)
        teleop_grid.addWidget(self.teleop_button, 2, 2)

        self.transfer_manual_button = QPushButton("Stop → Manual + park leader")
        self.transfer_manual_button.setToolTip(
            "Stop following, hold the follower, park the leader at its current pose, "
            "and open Manual for fine adjustment."
        )
        self.transfer_manual_button.clicked.connect(self._transfer_to_manual_and_park)
        teleop_grid.addWidget(self.transfer_manual_button, 2, 3)

        self.teleop_status = QLabel(
            "Connect both arms in Setup. Starting teleoperation reads the leader, "
            "holds the follower at its current pose, aligns its five joints, then follows live."
        )
        self.teleop_status.setWordWrap(True)
        teleop_grid.addWidget(self.teleop_status, 3, 0, 1, 4)
        top_controls.addWidget(teleop, 1)
        left_layout.addLayout(top_controls)

        camera_box = QGroupBox("Live cameras")
        camera_layout = QVBoxLayout(camera_box)
        camera_toolbar = QHBoxLayout()
        camera_toolbar.addWidget(QLabel("Capture from"))
        self.teleop_camera_combo = QComboBox()
        self.teleop_camera_combo.addItems(list(self._workstation_profile.cameras))
        if self._workstation_profile.selected_camera:
            self.teleop_camera_combo.setCurrentText(
                self._workstation_profile.selected_camera
            )
        self.teleop_camera_combo.currentTextChanged.connect(
            self._on_teleop_camera_changed
        )
        camera_toolbar.addWidget(self.teleop_camera_combo, 1)

        self.teleop_start_all_cameras_button = QPushButton("Start all")
        self.teleop_start_all_cameras_button.clicked.connect(
            self._start_all_teleop_cameras
        )
        camera_toolbar.addWidget(self.teleop_start_all_cameras_button)

        self.teleop_stop_all_cameras_button = QPushButton("Stop all")
        self.teleop_stop_all_cameras_button.clicked.connect(self._stop_all_cameras)
        camera_toolbar.addWidget(self.teleop_stop_all_cameras_button)

        teleop_capture_button = QPushButton("Capture selected")
        teleop_capture_button.clicked.connect(self._capture_teleop_camera_frame)
        camera_toolbar.addWidget(teleop_capture_button)
        camera_toolbar.addWidget(
            self._help_button(
                "Teleoperation cameras",
                "All configured named cameras are shown together and reuse the same "
                "CameraSessionManager workers as the Camera tab. Start all opens every "
                "configured stream; Capture selected uses the camera chosen at left.",
            )
        )
        camera_layout.addLayout(camera_toolbar)

        self.teleop_camera_grid = QGridLayout()
        self.teleop_camera_grid.setHorizontalSpacing(8)
        self.teleop_camera_grid.setVerticalSpacing(6)
        camera_layout.addLayout(self.teleop_camera_grid)
        self.teleop_camera_previews: dict[str, QLabel] = {}
        self.teleop_camera_cards: dict[str, QGroupBox] = {}
        self.teleop_camera_status_labels: dict[str, QLabel] = {}
        self._rebuild_teleop_camera_grid()
        left_layout.addWidget(camera_box, 1)

        trace_box = QGroupBox("Motion trace")
        trace_layout = QVBoxLayout(trace_box)
        trace_toolbar = QHBoxLayout()
        trace_toolbar.addWidget(QLabel("View"))
        self.teleop_trace_mode_combo = QComboBox()
        self.teleop_trace_mode_combo.addItem("Joint angles", "angles")
        self.teleop_trace_mode_combo.addItem("Tracking error", "error")
        trace_toolbar.addWidget(self.teleop_trace_mode_combo)
        trace_note = QLabel(
            "Measured follower vs leader · 10 s history · no extra motor polling"
        )
        trace_note.setWordWrap(True)
        trace_toolbar.addWidget(trace_note, 1)
        trace_toolbar.addWidget(
            self._help_button(
                "Motion trace",
                "Joint angles are the most useful default movement view because they use "
                "the same high-rate leader samples and measured follower positions already "
                "needed for teleoperation. Tracking error shows follower minus leader. "
                "Motor current/load are intentionally not polled at teleop rate merely for "
                "the graph; use the existing effort diagnostics/recording path for those signals.",
            )
        )
        trace_layout.addLayout(trace_toolbar)
        self.teleop_motion_trace = TeleopMotionTrace()
        self.teleop_trace_mode_combo.currentIndexChanged.connect(
            lambda _index: self.teleop_motion_trace.set_mode(
                str(self.teleop_trace_mode_combo.currentData())
            )
        )
        trace_layout.addWidget(self.teleop_motion_trace)
        left_layout.addWidget(trace_box)

        layout.addWidget(left, 1)
        self.teleop_arm_panel = self.robot_sidebar
        return page

    def _begin_teleop(
        self,
        *,
        align_follower: bool,
        force_relative: bool = False,
    ) -> None:
        self._teleop_error = None
        self._teleop_fault_details = None
        self._teleop_alignment_note = None
        if hasattr(self, "teleop_status"):
            self.teleop_status.setStyleSheet("")
        if not self._connected:
            QMessageBox.warning(
                self,
                "Follower not ready",
                "Connect the follower in Setup before starting live teleoperation.",
            )
            return
        if not self._leader_connected or self._latest_leader_state is None:
            QMessageBox.warning(
                self,
                "Leader not ready",
                "Connect the leader/controller arm before starting live teleoperation.",
            )
            return
        frequency_hz = float(
            self.teleop_rate_combo.currentData() or DEFAULT_TELEOP_STREAM_FREQUENCY_HZ
        )
        if not self.simulation_check.isChecked() and frequency_hz > 20.0:
            answer = QMessageBox.question(
                self,
                "Experimental teleop rate",
                f"{frequency_hz:.0f} Hz has not been physically validated with the "
                "current per-sample serial safety monitoring. Start at 20 Hz and "
                "only increase after timing/STOP tests pass. Continue anyway?",
            )
            if answer != QMessageBox.StandardButton.Yes:
                return

        # A parked leader must become back-drivable before live teaching. These
        # queued calls target the same worker, so release is processed before the
        # fresh pose read that seeds teleoperation.
        if self._leader_torque_enabled:
            self.leader_release_requested.emit()

        mode = "relative" if force_relative else self.teleop_mode_combo.currentData()
        if force_relative:
            self.teleop_mode_combo.setCurrentIndex(
                self.teleop_mode_combo.findData("relative")
            )
        self._teleop_starting = True
        self._teleop_start_options = {
            "mode": mode,
            "frequency_hz": frequency_hz,
            "tracking_preset": str(
                self.teleop_tracking_combo.currentData()
                or DEFAULT_TELEOP_TRACKING_PRESET
            ),
            "mirror_gripper": self.teleop_gripper_check.isChecked(),
            "gripper_speed_multiplier": self._gripper_speed_multiplier,
            "align_follower": align_follower,
            "latch_follower_if_relaxed": not align_follower,
        }
        self.teleop_button.setText(
            "Cancel alignment" if align_follower else "Cancel relink"
        )
        self.teleop_status.setText(
            "Reading the leader's current pose for alignment…"
            if align_follower
            else "Reading both current poses for no-motion relative relink…"
        )
        self._update_enabled_state()
        self.leader_teleop_pose_requested.emit()

    def _toggle_teleop(self) -> None:
        if self._teleop_active or self._teleop_starting:
            self._teleop_starting = False
            self.teleop_stop_requested.emit()
            self.teleop_button.setText("Align follower and start")
            return
        self._begin_teleop(align_follower=True)

    @staticmethod
    def _teleop_fault_message(values: dict[str, Any]) -> str:
        reason = str(values.get("reason") or "teleoperation fault")
        frequency = float(values.get("frequency_hz", 0.0) or 0.0)
        recommended = float(values.get("recommended_frequency_hz", 0.0) or 0.0)
        processing_ms = float(values.get("processing_ms", 0.0) or 0.0)
        timing = (
            f" Last follower iteration: {processing_ms:.0f} ms at {frequency:.0f} Hz."
            if frequency > 0.0 and processing_ms > 0.0
            else ""
        )
        retry = (
            f" Select {recommended:.0f} Hz before retrying."
            if recommended > 0.0 and frequency > recommended
            else ""
        )
        return (
            "TELEOP STOPPED — follower is holding and leader/follower are DELINKED. "
            "No further leader motion will be sent until you explicitly realign or relink. "
            f"Cause: {reason}.{timing}{retry}"
        )

    def _on_teleop_changed(self, active: bool) -> None:
        self._teleop_active = bool(active)
        self._teleop_starting = False
        if active:
            self._banner_notice = None
            if hasattr(self, "teleop_motion_trace"):
                self.teleop_motion_trace.clear()
            self._latest_teleop_leader_joints_deg = None
            frequency_hz = float(
                self.teleop_rate_combo.currentData()
                or DEFAULT_TELEOP_STREAM_FREQUENCY_HZ
            )
            self._teleop_fault_details = None
            self._teleop_error = None
            self.teleop_status.setStyleSheet(
                "font-weight: 700; padding: 7px; border-radius: 8px; "
                "background: #dcfce7; color: #14532d;"
            )
            self.teleop_button.setText("Stop live teleop")
            self.teleop_status.setText(
                f"LIVE / LINKED — {self.teleop_mode_combo.currentText()} "
                f"at {frequency_hz:.0f} Hz · {self.teleop_tracking_combo.currentText()} tracking. "
                f"{self._teleop_alignment_note or ''}"
            )
            self.leader_stream_start_requested.emit(frequency_hz)
        else:
            self.leader_stream_stop_requested.emit()
            if self._teleop_fault_details is None:
                self.teleop_status.setStyleSheet("")
                self.teleop_button.setText("Align follower and start")
                self.teleop_status.setText(
                    "Teleoperation stopped normally · follower holding · leader/follower delinked."
                )
        self._refresh_status_banner()
        self._update_enabled_state()

    def _on_leader_stream_readout_changed(self, active: bool) -> None:
        if not active and self._teleop_active:
            self.teleop_stop_requested.emit()

    def _on_leader_busy(self, busy: bool) -> None:
        self._leader_busy = busy
        if not busy and self._active_calibration_target == "leader":
            self._active_calibration_target = None
            self.calibration_status.setText(
                "Leader calibration ended without a completion result; see the log."
            )
        self._update_enabled_state()

    def _on_leader_connected(self, connected: bool) -> None:
        self._leader_connecting = False
        self._leader_connected = connected
        if not connected:
            self._latest_leader_state = None
        if connected and self.leader_allow_uncalibrated_check.isChecked():
            self.calibration_status.setText(
                "Leader connected for calibration with torque off. Start the sweep when ready."
            )
        if not connected:
            if self._teleop_active:
                self.teleop_stop_requested.emit()
            self._latest_leader_state = None
            self._leader_busy = False
            self._leader_torque_enabled = False
            self._refresh_sidebar_context()
        elif not self.leader_simulation_check.isChecked():
            self._save_arm_connection_profile("leader")
        self.leader_connect_button.setText("Disconnect leader" if connected else "Connect leader")
        self._update_teach_readout()
        self._refresh_sidebar_context()
        self._update_enabled_state()

    def _on_leader_state(self, state: object) -> None:
        self._latest_leader_state = dict(state)  # type: ignore[arg-type]
        self._leader_torque_enabled = bool(self._latest_leader_state.get("torque_enabled"))
        self._refresh_sidebar_context()
        self._update_teach_readout()
        self._update_enabled_state()

    def _update_teach_readout(self) -> None:
        if not hasattr(self, "teaching_source_combo"):
            return
        source = str(self.teaching_source_combo.currentData())
        state = self._latest_state if source == "follower" else self._latest_leader_state
        if not state:
            self.teach_source_status.setText(f"{source.title()} state unavailable")
            for label in self.teach_joint_labels.values():
                label.setText("—")
            self.teach_gripper_label.setText("—")
            self.teach_pose_label.setText("TCP: —")
            self._refresh_sidebar_context()
            return
        self.teach_source_status.setText(
            f"{source.title()} connected"
            + (" — simulation" if state.get("simulation") else "")
        )
        for name in ARM_JOINTS:
            self.teach_joint_labels[name].setText(
                f"{float(state['joints_deg'][name]):.1f}°"
            )
        self.teach_gripper_label.setText(f"{float(state['gripper']):.3f}")
        pose = [float(value) for value in state["pose_mm_deg"]]
        self.teach_pose_label.setText(
            f"TCP: X {pose[0]:.1f}, Y {pose[1]:.1f}, Z {pose[2]:.1f} mm\n"
            f"RPY: {pose[3]:.1f}°, {pose[4]:.1f}°, {pose[5]:.1f}°"
        )
        self._refresh_sidebar_context()
