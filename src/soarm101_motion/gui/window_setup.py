"""Setup tab, connection, discovery and calibration for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

from dataclasses import replace
from math import ceil

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QProgressBar,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.calibration import default_calibration_path
from soarm101_motion.calibration_live import (
    PROVISIONAL_MINIMUM_TRAVEL_TICKS,
)
from soarm101_motion.constants import (
    ALL_MOTORS,
)
from soarm101_motion.gui.arm_status import RobotStatusPanel
from soarm101_motion.gui.setup_panel import SetupPanel
from soarm101_motion.gui.calibration_progress import CalibrationSweepPanel
from soarm101_motion.hardware import FeetechBackend
from soarm101_motion.gui.session_log import current_path as session_log_path
from soarm101_motion.workstation import (
    ArmConnectionProfile,
)


class SetupConnectionMixin:
    def _save_arm_connection_profile(self, role: str) -> None:
        if role == "leader":
            port = self.leader_port_combo.currentText().strip()
            robot_id = self.leader_robot_id_edit.text().strip() or "so101-leader"
        else:
            port = self.port_combo.currentText().strip()
            robot_id = self.robot_id_edit.text().strip() or "so101"
        arm = ArmConnectionProfile(
            port=port,
            robot_id=robot_id,
            calibration=str(default_calibration_path(robot_id)),
        ).validated()
        if role == "leader":
            self._workstation_profile = replace(
                self._workstation_profile,
                leader=arm,
            ).validated()
        else:
            self._workstation_profile = replace(
                self._workstation_profile,
                follower=arm,
            ).validated()
        self._workstation_profile = self._workstation_store.save(
            self._workstation_profile
        )

    def _build_setup_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)


        heading = QLabel("Mechanical-stop calibration · two full sweeps")
        heading.setStyleSheet("font-size: 18px; font-weight: 700; padding: 6px 0;")
        layout.addWidget(heading)

        calibration = QGroupBox("Calibrate arm — mechanical stops")
        calibration.setStyleSheet("QGroupBox { font-weight: 700; }")
        grid = QGridLayout(calibration)
        explanation = QLabel("Connect with motors off. Start recording, then gently move each joint by hand through both traversals. The software will not move the arm.")
        explanation.setWordWrap(True)
        grid.addWidget(explanation, 0, 0, 1, 3)
        grid.addWidget(
            self._help_button(
                "Mechanical-stop calibration",
                "Move each joint and the gripper gently from one printed/mechanical stop "
                "to the other and back twice. Never force or hold an actuator against a "
                "stop. All six channels must reach 2/2 before calibration is saved. A "
                "failed or cancelled sweep preserves the previous calibration.",
            ),
            0,
            3,
        )

        grid.addWidget(QLabel("Calibration target"), 1, 0)
        self.calibration_target_combo = QComboBox()
        self.calibration_target_combo.addItem("Follower", "follower")
        self.calibration_target_combo.addItem("Leader", "leader")
        self.calibration_target_combo.currentIndexChanged.connect(
            lambda _index: self._on_calibration_target_changed()
        )
        grid.addWidget(self.calibration_target_combo, 1, 1)

        grid.addWidget(QLabel("Time limit"), 1, 2)
        self.calibration_duration = self._spin(
            5.0, 180.0, 90.0, decimals=1, step=5.0, suffix=" s"
        )
        grid.addWidget(self.calibration_duration, 1, 3)

        self.setup_find_arms_button = QPushButton("1. Find Arms")
        self.setup_find_arms_button.clicked.connect(self._find_arms)
        grid.addWidget(self.setup_find_arms_button, 2, 0)

        self.setup_connect_button = QPushButton("2. Connect for calibration (torque off)")
        self.setup_connect_button.clicked.connect(self._connect_for_calibration)
        grid.addWidget(self.setup_connect_button, 2, 1, 1, 2)

        self.leader_allow_uncalibrated_check = QCheckBox(
            "Allow uncalibrated leader setup"
        )
        self.leader_allow_uncalibrated_check.setToolTip(
            "Used on the next leader connection for calibration/setup only. "
            "Keep leader torque off."
        )
        grid.addWidget(self.leader_allow_uncalibrated_check, 3, 0, 1, 4)

        self.run_calibration_button = QPushButton("3. Record hand-moved calibration")
        self.run_calibration_button.setMinimumHeight(36)
        self.run_calibration_button.setStyleSheet("font-weight: 700;")
        self.run_calibration_button.clicked.connect(self._start_calibration)
        grid.addWidget(self.run_calibration_button, 2, 3)

        self.cancel_calibration_button = QPushButton("Cancel sweep")
        self.cancel_calibration_button.clicked.connect(self._cancel_calibration)
        grid.addWidget(self.cancel_calibration_button, 3, 3)

        self.calibration_time_bar = QProgressBar()
        self.calibration_time_bar.setRange(0, 1000)
        self.calibration_time_bar.setValue(0)
        self.calibration_time_bar.setFormat("Recording has not started")
        grid.addWidget(self.calibration_time_bar, 4, 0, 1, 4)

        self.calibration_status = QLabel(
            "Simulation cannot perform encoder calibration."
            if self.simulation_check.isChecked()
            else "Find Arms, select Follower or Leader, then connect for calibration."
        )
        self.calibration_status.setWordWrap(True)
        self.calibration_status.setStyleSheet("font-weight: 700; padding: 8px;")
        grid.addWidget(self.calibration_status, 5, 0, 1, 4)

        self.calibration_target_note = QLabel()
        self.calibration_target_note.setWordWrap(True)

        self.calibration_sweep_panel = CalibrationSweepPanel()
        self.calibration_sweep_panel.reset(
            PROVISIONAL_MINIMUM_TRAVEL_TICKS,
            self._current_calibration_display_targets(),
        )
        self._update_calibration_guide()
        grid.addWidget(self.calibration_sweep_panel, 6, 0, 1, 4)
        grid.addWidget(self.calibration_target_note, 7, 0, 1, 4)
        layout.addWidget(calibration)

        layout.addStretch(1)
        calibration_page = page
        diagnostics = QWidget()
        page = diagnostics
        layout = QVBoxLayout(diagnostics)
        logging_box = QGroupBox("Session logging")
        logging_layout = QVBoxLayout(logging_box)
        self.detailed_logging_check = QCheckBox("Record detailed motion diagnostics")
        self.detailed_logging_check.setChecked(True)
        self.detailed_logging_check.setToolTip(
            "Writes each teleop sample's leader, target, command, measured joints, and timing "
            "to the session file. Session events and errors are always recorded."
        )
        self.detailed_logging_check.toggled.connect(self._set_detailed_logging)
        logging_layout.addWidget(self.detailed_logging_check)
        path = session_log_path()
        self.detailed_logging_check.setEnabled(path is not None)
        self.session_log_path = QLineEdit(str(path) if path is not None else "No session file configured")
        self.session_log_path.setReadOnly(True)
        self.session_log_path.setToolTip("Select and copy this path to inspect the JSONL log.")
        logging_layout.addWidget(self.session_log_path)
        layout.addWidget(logging_box)

        effort = QGroupBox("Motor effort safety / characterization")
        effort_grid = QGridLayout(effort)
        effort_note = QLabel(
            "Current/load feedback is a raw safety signal, not calibrated force. "
            "Settings below are session-only and reset on reconnect. Change thresholds "
            "only with torque OFF; hard joint, calibration, workspace, following-error, "
            "fault, and timing protections are unaffected."
        )
        effort_note.setWordWrap(True)
        effort_grid.addWidget(effort_note, 0, 0, 1, 7)

        self.effort_guard_check = QCheckBox("Effort guard enabled")
        self.effort_guard_check.setChecked(True)
        effort_grid.addWidget(self.effort_guard_check, 1, 0, 1, 2)

        effort_grid.addWidget(QLabel("Current trip"), 1, 2)
        self.effort_current_spin = QSpinBox()
        self.effort_current_spin.setRange(0, 4095)
        self.effort_current_spin.setValue(250)
        self.effort_current_spin.setSpecialValueText("disabled")
        self.effort_current_spin.setToolTip("0 disables the global current threshold.")
        effort_grid.addWidget(self.effort_current_spin, 1, 3)

        effort_grid.addWidget(QLabel("|Load| trip"), 1, 4)
        self.effort_load_spin = QSpinBox()
        self.effort_load_spin.setRange(0, 1023)
        self.effort_load_spin.setValue(850)
        self.effort_load_spin.setSpecialValueText("disabled")
        self.effort_load_spin.setToolTip("0 disables the global load threshold.")
        effort_grid.addWidget(self.effort_load_spin, 1, 5)

        effort_grid.addWidget(QLabel("Consecutive"), 1, 6)
        self.effort_consecutive_spin = QSpinBox()
        self.effort_consecutive_spin.setRange(1, 20)
        self.effort_consecutive_spin.setValue(2)
        effort_grid.addWidget(self.effort_consecutive_spin, 1, 7)

        self.effort_apply_button = QPushButton("Apply session settings")
        self.effort_apply_button.clicked.connect(self._apply_effort_settings)
        effort_grid.addWidget(self.effort_apply_button, 2, 0, 1, 2)
        self.effort_refresh_button = QPushButton("Refresh readings")
        self.effort_refresh_button.clicked.connect(
            lambda _checked=False: self.effort_refresh_requested.emit()
        )
        effort_grid.addWidget(self.effort_refresh_button, 2, 2, 1, 2)
        self.effort_reset_peaks_button = QPushButton("Reset peaks")
        self.effort_reset_peaks_button.clicked.connect(
            lambda _checked=False: self.effort_reset_peaks_requested.emit()
        )
        effort_grid.addWidget(self.effort_reset_peaks_button, 2, 4, 1, 2)
        self.effort_clear_button = QPushButton("Clear latched trip")
        self.effort_clear_button.clicked.connect(self._clear_effort_trip)
        effort_grid.addWidget(self.effort_clear_button, 2, 6, 1, 2)

        headers = ("Motor", "Current", "Load", "Peak I", "Peak |Load|", "I limit", "|Load| limit")
        for column, header in enumerate(headers):
            label = QLabel(header)
            label.setStyleSheet("font-weight: 600;")
            effort_grid.addWidget(label, 3, column)

        self.effort_value_labels: dict[str, dict[str, QLabel]] = {}
        for row, motor in enumerate(ALL_MOTORS, start=4):
            effort_grid.addWidget(QLabel(motor.replace("_", " ").title()), row, 0)
            labels: dict[str, QLabel] = {}
            for column, key in enumerate(
                ("current", "load", "peak_current", "peak_load", "current_limit", "load_limit"),
                start=1,
            ):
                label = QLabel("—")
                labels[key] = label
                effort_grid.addWidget(label, row, column)
            self.effort_value_labels[motor] = labels

        self.effort_status_label = QLabel(
            "Effort telemetry unavailable until compatible hardware is connected."
        )
        self.effort_status_label.setWordWrap(True)
        effort_grid.addWidget(self.effort_status_label, 10, 0, 1, 8)
        layout.addWidget(effort)

        later = QLabel("These settings are for diagnosis and tuning. Active faults remain visible in the robot sidebar.")
        later.setWordWrap(True)
        layout.addWidget(later)
        layout.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        calibration_scroll = QScrollArea()
        calibration_scroll.setWidgetResizable(True)
        calibration_scroll.setWidget(calibration_page)
        self.setup_panel = SetupPanel(self, calibration_scroll, scroll)
        return self.setup_panel

    def _new_follower_status_panel(
        self,
        title: str,
        *,
        subtitle: str = "",
        compact: bool = True,
    ) -> RobotStatusPanel:
        panel = RobotStatusPanel(title, subtitle=subtitle, compact=compact)
        self._follower_status_panels.append(panel)
        if self._latest_state is not None:
            panel.update_state(self._latest_state)
        return panel

    def _find_arms(self) -> None:
        if self._connected or self._leader_connected:
            QMessageBox.information(
                self,
                "Disconnect before scanning",
                "Disconnect the follower and leader before running read-only arm discovery.",
            )
            return
        if self.simulation_check.isChecked():
            QMessageBox.information(
                self,
                "Hardware discovery only",
                "Find Arms probes physical serial devices and is unavailable in simulation.",
            )
            return
        self.arm_discovery_status.setText("Arm discovery: scanning serial ports…")
        self.discover_arms_requested.emit()

    def _on_arm_discovery_completed(self, result: object) -> None:
        results = [dict(item) for item in list(result)]  # type: ignore[arg-type]
        found = [item for item in results if item.get("status") == "ok"]
        self._discovered_arms = {str(item["port"]): item for item in found}

        for item in results:
            port = str(item.get("port") or "unknown")
            if item.get("status") == "ok":
                voltage = float(item.get("voltage_v") or 0.0)
                role = str(item.get("role") or "unknown")
                count = int(item.get("motor_count") or 0)
                total = int(item.get("motor_total") or 6)
                self._log(
                    f"Found SO-101 on {port}: {voltage:.1f} V, {count}/{total} servos, role={role}."
                )
            else:
                self._log(f"Skipped {port}: {item.get('error') or 'not an SO-101'}")

        followers = [item for item in found if item.get("role") == "follower"]
        leaders = [item for item in found if item.get("role") == "leader"]
        if len(followers) == 1:
            self._set_combo_port(self.port_combo, str(followers[0]["port"]))
        else:
            self.port_combo.setCurrentIndex(-1)
        if len(leaders) == 1:
            self._set_combo_port(self.leader_port_combo, str(leaders[0]["port"]))
        else:
            self.leader_port_combo.setCurrentIndex(-1)

        if not found:
            self.arm_discovery_status.setText(
                "Arm discovery: no SO-101 arms found. Check USB connections and arm power, then rescan."
            )
            return

        summaries: list[str] = []
        for item in found:
            role = str(item.get("role") or "unknown")
            role_label = role.title() if role != "unknown" else "SO-101"
            summaries.append(
                f"{role_label} {item['port']} {float(item['voltage_v']):.1f} V "
                f"({int(item.get('motor_count') or 0)}/{int(item.get('motor_total') or 6)} servos)"
            )
        suffix = ""
        if len(followers) > 1 or len(leaders) > 1:
            suffix = " Multiple arms share a voltage role; choose the intended port manually."
        elif not followers or not leaders:
            suffix = " Manual port selection remains available for unclassified or missing roles."
        self.arm_discovery_status.setText("Arm discovery: " + "; ".join(summaries) + "." + suffix)

    def _refresh_device_hints(self) -> None:
        for role, combo_name in (("follower", "port_combo"), ("leader", "leader_port_combo")):
            label = getattr(self, f"{role}_device_info", None)
            combo = getattr(self, combo_name, None)
            if label is None or combo is None:
                continue
            item = self._discovered_arms.get(combo.currentText().strip())
            if item:
                label.setText(
                    f"Detected {float(item['voltage_v']):.1f} V · "
                    f"{item.get('motor_count', 0)}/6 servos · "
                    f"{item.get('role', 'unknown')} voltage"
                )
            else:
                label.setText("Voltage: not measured · use Find Arms to identify this device")

    def _refresh_ports(self) -> None:
        current = self.port_combo.currentText().strip()
        try:
            ports = FeetechBackend.candidate_ports()
        except Exception as exc:
            self._log(f"Port discovery failed: {exc}")
            ports = []
        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        self.port_combo.addItems(ports)
        if current:
            if self.port_combo.findText(current) < 0:
                self.port_combo.addItem(current)
            self.port_combo.setCurrentText(current)
        elif len(ports) == 1:
            self.port_combo.setCurrentText(ports[0])
        self.port_combo.blockSignals(False)

    def _toggle_connection(self) -> None:
        if self._connected:
            self.disconnect_requested.emit()
            return
        simulation = self.simulation_check.isChecked()
        port = self.port_combo.currentText().strip()
        if not simulation and not port:
            QMessageBox.warning(self, "Serial port required", "Choose a serial port first.")
            return
        if not simulation and not self.leader_simulation_check.isChecked() and port == self.leader_port_combo.currentText().strip():
            self._on_error("Choose different devices for Follower and Leader before connecting.")
            return
        self._follower_setup_session = not simulation and self.allow_uncalibrated_check.isChecked()
        self._follower_connecting = True
        self._update_enabled_state()
        self.connect_requested.emit(
            {
                "simulation": simulation,
                "port": port,
                "robot_id": self.robot_id_edit.text().strip() or "so101",
                "allow_uncalibrated": self.allow_uncalibrated_check.isChecked(),
            }
        )

    def _on_robot_id_changed(self) -> None:
        robot_id = self.robot_id_edit.text().strip() or "so101"
        self.robot_id_edit.setToolTip(
            f"Robot/calibration ID. Calibration file: {default_calibration_path(robot_id)}"
        )
        self._pose_library_cache = None
        self._trajectory_library_cache = None
        self._sequence_library_cache = None
        self._primitive_library_cache = None
        self._active_trajectory = None
        self._sequence_steps = []
        self._refresh_named_pose_status()
        self._refresh_point_list()
        self._refresh_trajectory_list()
        self._refresh_primitive_list()
        self._refresh_sequence_list()
        self._refresh_sequence_step_list()
        if hasattr(self, "save_home_button"):
            self._update_enabled_state()

    def _refresh_leader_ports(self) -> None:
        if not hasattr(self, "leader_port_combo"):
            return
        current = self.leader_port_combo.currentText().strip()
        try:
            ports = FeetechBackend.candidate_ports()
        except Exception as exc:
            self._log(f"Leader port discovery failed: {exc}")
            ports = []
        self.leader_port_combo.blockSignals(True)
        self.leader_port_combo.clear()
        self.leader_port_combo.addItems(ports)
        if current:
            if self.leader_port_combo.findText(current) < 0:
                self.leader_port_combo.addItem(current)
            self.leader_port_combo.setCurrentText(current)
        self.leader_port_combo.blockSignals(False)

    def _toggle_leader_connection(self) -> None:
        if self._leader_connected:
            self.leader_disconnect_requested.emit()
            return
        simulation = self.leader_simulation_check.isChecked()
        port = self.leader_port_combo.currentText().strip()
        if not simulation and not port:
            QMessageBox.warning(self, "Leader serial port required", "Choose a leader port first.")
            return
        if not simulation and not self.simulation_check.isChecked() and port == self.port_combo.currentText().strip():
            self._on_error("Choose different devices for Follower and Leader before connecting.")
            return
        self._leader_connecting = True
        self._update_enabled_state()
        self.leader_connect_requested.emit(
            {
                "simulation": simulation,
                "port": port,
                "robot_id": self.leader_robot_id_edit.text().strip() or "so101-leader",
                "allow_uncalibrated": self.leader_allow_uncalibrated_check.isChecked(),
            }
        )

    def _on_calibration_target_changed(self) -> None:
        target = str(self.calibration_target_combo.currentData())
        if self._active_calibration_target is None:
            self.calibration_sweep_panel.reset(
                PROVISIONAL_MINIMUM_TRAVEL_TICKS,
                self._current_calibration_display_targets(),
            )
            self._update_calibration_guide()
            self.calibration_time_bar.setValue(0)
            self.calibration_time_bar.setFormat("Recording has not started")
            self.calibration_status.setStyleSheet("font-weight: 700; padding: 8px;")
            self.calibration_status.setText(
                f"{target.title()} selected for mechanical-stop calibration."
            )
        self._update_enabled_state()

    def _update_calibration_guide(self) -> None:
        gripper_ticks = self._current_calibration_display_targets()["so101_gripper"]
        self.calibration_target_note.setText(
            f"Target: 2/2 on every dial · gripper display ≈ {gripper_ticks} ticks."
        )
        self.calibration_target_note.setToolTip(
            "Inner ring = first sweep; outer ring = return sweep. Both must reach 2/2. "
            "The gripper display uses saved travel when available. Voltage or communication "
            "faults stop calibration regardless of dial progress."
        )

    def _connect_for_calibration(self) -> None:
        target = str(self.calibration_target_combo.currentData())
        if target == "leader":
            if self._leader_connected:
                self.calibration_status.setText("Leader is already connected for calibration.")
                return
            if self.leader_simulation_check.isChecked():
                self.calibration_status.setText("Turn off Leader Simulation in Teach first.")
                return
            if not self.leader_port_combo.currentText().strip():
                self.calibration_status.setText("Click Find Arms to select the leader port first.")
                return
            self.leader_allow_uncalibrated_check.setChecked(True)
            self._toggle_leader_connection()
        else:
            if self._connected:
                self.calibration_status.setText("Follower is already connected for calibration.")
                return
            if self.simulation_check.isChecked():
                self.calibration_status.setText("Turn off Simulation in Robot session first.")
                return
            if not self.port_combo.currentText().strip():
                self.calibration_status.setText("Click Find Arms to select the follower port first.")
                return
            self.allow_uncalibrated_check.setChecked(True)
            self._toggle_connection()
        self.calibration_status.setText(
            f"Connecting {target} for calibration with torque off…"
        )

    def _start_calibration(self) -> None:
        target = str(self.calibration_target_combo.currentData())
        if target == "leader":
            connected = self._leader_connected
            simulation = self.leader_simulation_check.isChecked()
        else:
            connected = self._connected
            simulation = self.simulation_check.isChecked()

        if not connected:
            QMessageBox.warning(
                self,
                f"{target.title()} not connected",
                f"Connect the {target} first.",
            )
            return
        if simulation:
            QMessageBox.information(
                self,
                "Hardware calibration only",
                "Simulation has no raw encoders or mechanical stops to calibrate.",
            )
            return
        answer = QMessageBox.question(
            self,
            f"Calibrate {target}?",
            f"{target.title()} torque will be off. Move each joint and the gripper "
            "gently between both stops twice. Watch for 2/2 on every dial, then "
            "wait for the saved result. A failed or cancelled sweep keeps the "
            "previous calibration. Start recording?",
        )
        if answer != QMessageBox.StandardButton.Yes:
            return

        self._active_calibration_target = target
        self._calibration_cancelling = False
        (self._leader_worker if target == "leader" else self._worker).prepare_calibration()
        self.calibration_target_combo.setEnabled(False)
        self.calibration_sweep_panel.reset(
            PROVISIONAL_MINIMUM_TRAVEL_TICKS,
            self._current_calibration_display_targets(),
        )
        self.calibration_time_bar.setValue(0)
        self.calibration_time_bar.setFormat("Preparing motors — sweep has not started")
        self.calibration_status.setStyleSheet(
            "font-weight: 700; padding: 8px; background: #fff7ed; color: #7c2d12;"
        )
        self.calibration_status.setText(
            f"Preparing {target} motors. Wait for RECORDING, then begin the two sweeps. "
            "Recording ends automatically when all six reach DONE."
        )
        duration = self.calibration_duration.value()
        self._update_enabled_state()
        if target == "leader":
            self.leader_calibration_requested.emit(duration)
        else:
            self.calibration_requested.emit(duration)

    def _cancel_calibration(self) -> None:
        target = self._active_calibration_target
        if target is None:
            return
        (self._leader_worker if target == "leader" else self._worker).request_calibration_cancel()
        self._calibration_cancelling = True
        self.cancel_calibration_button.setEnabled(False)
        self.calibration_time_bar.setFormat("CANCELLING — restoring previous calibration")
        self.calibration_status.setText(
            f"CANCELLING {target.title()} — wait for previous motor settings to be restored."
        )
        self._log(f"{target.title()} calibration cancellation requested.")

    def _on_calibration_cancelled(self, target: str) -> None:
        if self._active_calibration_target != target:
            return
        self._active_calibration_target = None
        self._calibration_cancelling = False
        self.calibration_time_bar.setFormat("CALIBRATION CANCELLED")
        self.calibration_status.setText(
            f"{target.title()} calibration cancelled. Previous motor calibration restored; torque remains off."
        )
        self._update_enabled_state()

    def _on_calibration_progress(self, target: str, result: object) -> None:
        if self._active_calibration_target != target or self._calibration_cancelling:
            return
        payload = dict(result)  # type: ignore[arg-type]
        if payload.get("phase") == "preparing":
            self.calibration_time_bar.setFormat("Preparing motors — sweep has not started")
            return
        values = dict(payload.get("progress", payload))
        duration = float(payload.get("duration_s", self.calibration_duration.value()))
        remaining = max(0.0, float(payload.get("remaining_s", duration)))
        fraction = 1.0 - remaining / duration if duration > 0 else 0.0
        self.calibration_time_bar.setValue(round(1000 * max(0.0, min(1.0, fraction))))
        self.calibration_time_bar.setFormat(
            "Verifying and saving…" if remaining <= 0.0
            else f"Recording — {ceil(remaining)} s remaining"
        )
        self.calibration_sweep_panel.set_progress(values)
        passed = sum(
            1
            for item in values.values()
            if isinstance(item, dict) and bool(item.get("passed", False))
        )
        total = len(PROVISIONAL_MINIMUM_TRAVEL_TICKS)
        if passed == total:
            self.calibration_time_bar.setValue(1000)
            self.calibration_time_bar.setFormat("ALL SIX DONE — verifying and saving…")
        if remaining <= 0.0:
            self.calibration_status.setText(
                f"Recording ended · {passed}/{total} complete. "
                "Checking motor ranges and saving; wait for the result."
            )
        elif passed == total:
            self.calibration_status.setText(
                f"All {total} actuators reached 2/2. Stop moving the arm. "
                "Verifying and saving calibration now."
            )
        else:
            incomplete = [
                (name, item) for name, item in values.items()
                if isinstance(item, dict) and not bool(item.get("passed", False))
            ]
            if not incomplete:
                self.calibration_status.setText(
                    f"RECORDING {target.title()} · {ceil(remaining)} s left. "
                    "Waiting for motor sweep readings."
                )
                return
            next_name, next_item = min(
                incomplete,
                key=lambda pair: (
                    int(pair[1].get("traversals_completed", 0)),
                    float(pair[1].get("fraction", 0.0)),
                ),
            )
            next_label = next_name.replace("_", " ").title()
            span_shortfall = max(
                0,
                int(next_item.get("required_ticks", 0))
                - int(next_item.get("travel_ticks", 0)),
            )
            instruction = (
                f"{next_label} needs {span_shortfall} more ticks of range."
                if span_shortfall else
                f"Move {next_label} to the opposite stop for sweep "
                f"{int(next_item.get('sweep_number', 1))}/2."
            )
            self.calibration_status.setText(
                f"RECORDING {target.title()} · {passed}/{total} complete · "
                f"{ceil(remaining)} s left. {instruction}"
            )

    def _on_calibration_completed(self, target: str, result: object) -> None:
        values = dict(result)  # type: ignore[arg-type]
        self._active_calibration_target = None
        self._calibration_cancelling = False
        self.calibration_target_combo.setEnabled(True)
        calibration_id = str(values.get("calibration_id") or "unknown")
        short_id = (
            calibration_id.split(":", 1)[-1][:12]
            if calibration_id != "unknown"
            else "unknown"
        )
        self.calibration_time_bar.setValue(1000)
        self.calibration_time_bar.setFormat("CALIBRATION SAVED")
        self.calibration_status.setStyleSheet(
            "font-weight: 700; padding: 8px; background: #dcfce7; color: #14532d;"
        )
        self.calibration_status.setText(
            f"{target.title().upper()} CALIBRATION SAVED ({values.get('source', 'unknown')}); "
            f"ID {short_id}; saved to {values.get('path', 'unknown path')}. "
            "This arm will reuse the saved calibration next time. Disconnect, turn off 'allow uncalibrated connection', then reconnect normally."
        )
        limits = values.get("joint_limits_deg")
        if target == "follower" and limits:
            self._apply_joint_limits(dict(limits))
        self._log(
            f"{target.title()} mechanical-stop midpoint calibration completed "
            f"for {values.get('robot_id', 'unknown robot')}."
        )
        self._update_enabled_state()
        # Let the six completion pops finish before a dialog covers the gauges.
        QTimer.singleShot(
            500,
            self,
            lambda: QMessageBox.information(
                self,
                f"{target.title()} calibration saved",
                f"Calibration was verified and saved to {values.get('path', 'unknown path')}.\n\n"
                "Disconnect this arm, turn off 'allow uncalibrated connection', "
                "and reconnect normally.",
            ),
        )
