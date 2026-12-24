"""Teach tab, saved poses and recording for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

from dataclasses import replace
from math import degrees, radians
from typing import Any

from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.calibration import SO101Calibration, default_calibration_path
from soarm101_motion.constants import (
    ARM_JOINTS,
)
from soarm101_motion.gui.arm_status import RobotStatusPanel
from soarm101_motion.poses import HOME_POSE_NAME, REST_POSE_NAME, PoseLibrary, SavedPose
from soarm101_motion.primitives import MotionPrimitiveLibrary
from soarm101_motion.provenance import bind_target_calibration
from soarm101_motion.sequences import SequenceLibrary
from soarm101_motion.trajectories import Trajectory, TrajectoryLibrary


class PosesMixin:
    def _build_teach_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(9)

        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)

        teach_heading = QHBoxLayout()
        teach_heading.addWidget(QLabel("Save positions or record continuous motion."))
        teach_heading.addStretch(1)
        teach_heading.addWidget(
            self._help_button(
                "Teach / Record",
                "Saved positions are deterministic destinations for Programs. Continuous "
                "recordings preserve demonstration paths for replay, editing, and future "
                "Robo Puppeteer / learning workflows. Neither workflow replaces the other.",
            )
        )
        left_layout.addLayout(teach_heading)

        source = QGroupBox("Teaching source")
        source_grid = QGridLayout(source)
        source_grid.addWidget(QLabel("Capture/read from"), 0, 0)
        self.teaching_source_combo = QComboBox()
        self.teaching_source_combo.addItem("Follower", "follower")
        self.teaching_source_combo.addItem("Leader", "leader")
        self.teaching_source_combo.currentIndexChanged.connect(
            lambda _index: self._update_teach_readout()
        )
        source_grid.addWidget(self.teaching_source_combo, 0, 1)
        self.teach_source_status = QLabel("Follower state unavailable")
        source_grid.addWidget(self.teach_source_status, 0, 2, 1, 4)

        self.teach_joint_labels: dict[str, QLabel] = {}
        for row, name in enumerate(ARM_JOINTS, start=1):
            source_grid.addWidget(QLabel(name.replace("_", " ").title()), row, 0)
            label = QLabel("—")
            self.teach_joint_labels[name] = label
            source_grid.addWidget(label, row, 1)

        source_grid.addWidget(QLabel("Gripper"), 1, 3)
        self.teach_gripper_label = QLabel("—")
        source_grid.addWidget(self.teach_gripper_label, 1, 4)
        self.teach_pose_label = QLabel("TCP: —")
        self.teach_pose_label.setWordWrap(True)
        source_grid.addWidget(self.teach_pose_label, 2, 3, 2, 3)
        left_layout.addWidget(source)

        points = QGroupBox("Saved positions")
        point_grid = QGridLayout(points)
        point_grid.addWidget(QLabel("New position name"), 0, 0)
        self.point_name_edit = QLineEdit()
        self.point_name_edit.setPlaceholderText("pick, above_drop, inspect, park...")
        point_grid.addWidget(self.point_name_edit, 0, 1, 1, 2)
        self.save_point_button = QPushButton("Save current position")
        self.save_point_button.setToolTip(
            "Capture a fresh measured position from the selected teaching source."
        )
        self.save_point_button.clicked.connect(self._save_taught_point)
        point_grid.addWidget(self.save_point_button, 0, 3)

        point_grid.addWidget(QLabel("Saved position"), 1, 0)
        self.point_combo = QComboBox()
        self.point_combo.currentTextChanged.connect(
            lambda _text: self._preview_selected_taught_point()
        )
        point_grid.addWidget(self.point_combo, 1, 1)
        self.point_mode_combo = QComboBox()
        self.point_mode_combo.addItem("Joint / angular", "joint")
        self.point_mode_combo.addItem("Cartesian linear", "linear")
        point_grid.addWidget(self.point_mode_combo, 1, 2)
        self.move_point_button = QPushButton("Move follower here")
        self.move_point_button.clicked.connect(self._move_taught_point)
        point_grid.addWidget(self.move_point_button, 1, 3)

        self.add_point_to_program_button = QPushButton("Add position to current program")
        self.add_point_to_program_button.setToolTip(
            "Append a move to this saved position using the current point mode."
        )
        self.add_point_to_program_button.clicked.connect(
            self._add_selected_taught_point_to_program
        )
        point_grid.addWidget(self.add_point_to_program_button, 2, 0, 1, 3)
        self.delete_point_button = QPushButton("Delete position")
        self.delete_point_button.clicked.connect(self._delete_taught_point)
        point_grid.addWidget(self.delete_point_button, 2, 3)
        left_layout.addWidget(points)

        recording = QGroupBox("Trajectory recording / demonstration data")
        record_grid = QGridLayout(recording)
        record_grid.addWidget(QLabel("Name"), 0, 0)
        self.recording_name_edit = QLineEdit()
        self.recording_name_edit.setPlaceholderText("wave_raw_01")
        record_grid.addWidget(self.recording_name_edit, 0, 1, 1, 2)
        self.record_effort_check = QCheckBox("Record effort/current diagnostics")
        record_grid.addWidget(self.record_effort_check, 1, 0, 1, 2)
        self.recording_rate_label = QLabel("50 Hz")
        record_grid.addWidget(self.recording_rate_label, 1, 2)
        self.record_button = QPushButton("Start recording selected source")
        self.record_button.clicked.connect(self._toggle_recording)
        record_grid.addWidget(self.record_button, 0, 3, 2, 1)
        self.recording_status = QLabel(
            "Record the complete demonstrated motion when path/timing matters or when "
            "capturing motion data for later consumers. Raw recordings are immutable; "
            "editing creates a derived trajectory."
        )
        self.recording_status.setWordWrap(True)
        record_grid.addWidget(self.recording_status, 2, 0, 1, 4)
        left_layout.addWidget(recording)

        go_programs = QPushButton("Open Programs")
        go_programs.clicked.connect(lambda: self.tabs.setCurrentWidget(self.run_page))
        left_layout.addWidget(go_programs)
        left_layout.addStretch(1)
        layout.addWidget(left, 1)
        self.teach_arm_panel = self.robot_sidebar
        return page

    def _get_sequence_library(self) -> SequenceLibrary:
        robot_id = self.robot_id_edit.text().strip() or "so101"
        if self._sequence_library_cache is None or self._sequence_library_cache[0] != robot_id:
            self._sequence_library_cache = (robot_id, SequenceLibrary(robot_id))
        return self._sequence_library_cache[1]

    def _get_primitive_library(self) -> MotionPrimitiveLibrary:
        robot_id = self.robot_id_edit.text().strip() or "so101"
        if self._primitive_library_cache is None or self._primitive_library_cache[0] != robot_id:
            self._primitive_library_cache = (robot_id, MotionPrimitiveLibrary(robot_id))
        return self._primitive_library_cache[1]

    def _get_trajectory_library(self) -> TrajectoryLibrary:
        robot_id = self.robot_id_edit.text().strip() or "so101"
        if (
            self._trajectory_library_cache is None
            or self._trajectory_library_cache[0] != robot_id
        ):
            self._trajectory_library_cache = (robot_id, TrajectoryLibrary(robot_id))
        return self._trajectory_library_cache[1]

    def _get_pose_library(self) -> PoseLibrary:
        robot_id = self.robot_id_edit.text().strip() or "so101"
        if self._pose_library_cache is None or self._pose_library_cache[0] != robot_id:
            self._pose_library_cache = (robot_id, PoseLibrary(robot_id))
        return self._pose_library_cache[1]

    def _follower_calibration_binding(self) -> tuple[str, str] | None:
        robot_id = self.robot_id_edit.text().strip() or "so101"
        if self._latest_state is not None:
            calibration_id = self._latest_state.get("calibration_id")
            state_robot_id = str(self._latest_state.get("robot_id") or robot_id)
            if calibration_id:
                return state_robot_id, str(calibration_id)
        path = default_calibration_path(robot_id)
        if path.is_file():
            try:
                calibration = SO101Calibration.load(path)
            except Exception as exc:
                self._log(f"Could not read follower calibration binding from {path}: {exc}")
                return None
            return robot_id, calibration.calibration_id
        return None

    def _bind_pose_to_follower(self, pose: SavedPose) -> SavedPose:
        binding = self._follower_calibration_binding()
        if binding is None:
            return pose
        robot_id, calibration_id = binding
        return replace(
            pose,
            target_robot_id=robot_id,
            target_calibration_id=calibration_id,
        )

    def _bind_trajectory_to_follower(self, trajectory: Trajectory) -> Trajectory:
        binding = self._follower_calibration_binding()
        if binding is None:
            return trajectory
        robot_id, calibration_id = binding
        return replace(
            trajectory,
            metadata=bind_target_calibration(
                trajectory.metadata,
                robot_id=robot_id,
                calibration_id=calibration_id,
            ),
        )

    @staticmethod
    def _saved_pose_from_state(state: dict[str, Any], *, source: str) -> SavedPose:
        joints = {
            name: radians(float(state["joints_deg"][name]))
            for name in ARM_JOINTS
        }
        pose_values = [float(value) for value in state["pose_mm_deg"]]
        tcp = (
            pose_values[0] / 1000.0,
            pose_values[1] / 1000.0,
            pose_values[2] / 1000.0,
            radians(pose_values[3]),
            radians(pose_values[4]),
            radians(pose_values[5]),
        )
        return SavedPose(
            joints=joints,
            gripper=float(state["gripper"]),
            tcp_xyz_rpy=tcp,
            source=source,
            source_robot_id=(
                None if state.get("robot_id") is None else str(state["robot_id"])
            ),
            source_calibration_id=(
                None
                if state.get("calibration_id") is None
                else str(state["calibration_id"])
            ),
        )

    def _save_named_pose(self, name: str) -> None:
        if not self._connected:
            self._on_error("Cannot save pose: follower is not connected.")
            return
        self.capture_follower_pose_requested.emit(
            {
                "kind": "named",
                "name": name,
            }
        )
        self._log(f"Capturing fresh measured follower pose for {name}…")

    def _go_named_pose(self, name: str) -> None:
        try:
            pose = self._get_pose_library().require(name)
        except Exception as exc:
            self._on_error(f"Load {name}: {exc}")
            return
        for joint, value in pose.joints.items():
            self.joint_spins[joint].setValue(degrees(value))
        self.gripper_spin.setValue(pose.gripper)
        self.move_saved_pose_requested.emit(
            {
                "pose": pose,
                "mode": "joint",
                "move_gripper": True,
                "speed_deg_s": self.joint_speed.value(),
                "acceleration_deg_s2": self.joint_acceleration.value(),
                "speed_mm_s": self.linear_speed.value(),
                "acceleration_mm_s2": self.linear_acceleration.value(),
                "orientation_mode": self.orientation_combo.currentData(),
                "gripper_speed_multiplier": self._gripper_speed_multiplier,
            }
        )
        self._log(
            f"Moving to saved {name} pose; gripper command follows after arm settles."
        )

    def _refresh_named_pose_status(self) -> None:
        if not hasattr(self, "home_status"):
            return
        try:
            library = self._get_pose_library()
            home = library.get(HOME_POSE_NAME)
            rest = library.get(REST_POSE_NAME)
        except Exception as exc:
            self.home_status.setText(f"Home: error ({exc})")
            self.rest_status.setText(f"Rest: error ({exc})")
            return
        self.home_status.setText("Home: saved" if home else "Home: not saved")
        self.rest_status.setText("Rest: saved" if rest else "Rest: not saved")

    def _current_teaching_state(self) -> tuple[str, dict[str, Any] | None]:
        source = str(self.teaching_source_combo.currentData())
        state = self._latest_state if source == "follower" else self._latest_leader_state
        return source, state

    def _refresh_point_list(self) -> None:
        if not hasattr(self, "point_combo"):
            return
        current = self.point_combo.currentText()
        try:
            names = [
                name
                for name in self._get_pose_library().names()
                if name not in {HOME_POSE_NAME, REST_POSE_NAME}
            ]
        except Exception as exc:
            self._on_error(f"Refresh taught points: {exc}")
            names = []
        self.point_combo.blockSignals(True)
        self.point_combo.clear()
        self.point_combo.addItems(names)
        if current and current in names:
            self.point_combo.setCurrentText(current)
        self.point_combo.blockSignals(False)
        self._refresh_sequence_resources()
        self._preview_selected_taught_point()
        self._update_enabled_state()

    def _show_saved_pose_preview(
        self,
        panel: RobotStatusPanel,
        name: str,
        *,
        label: str | None = None,
    ) -> None:
        key = str(name).strip()
        if not key:
            panel.clear_secondary()
            return
        try:
            pose = self._get_pose_library().require(key)
        except Exception:
            panel.clear_secondary()
            return
        panel.show_saved_pose(
            joints_rad=pose.joints,
            gripper=pose.gripper,
            label=label or key,
        )

    def _preview_selected_taught_point(self, *, force: bool = False) -> None:
        if not hasattr(self, "teach_arm_panel"):
            return
        if not force and self.tabs.currentWidget() is not self.record_page:
            return
        self._show_saved_pose_preview(
            self.robot_sidebar,
            self.point_combo.currentText(),
            label="saved position",
        )

    def _preview_program_position(self, *, force: bool = False) -> None:
        if not hasattr(self, "program_arm_panel"):
            return
        if not force and self.tabs.currentWidget() is not self.run_page:
            return
        self._show_saved_pose_preview(
            self.robot_sidebar,
            self.run_point_combo.currentText(),
            label="selected position",
        )

    def _preview_selected_program_step(self, *, force: bool = False) -> None:
        if not hasattr(self, "program_arm_panel"):
            return
        if not force and self.tabs.currentWidget() is not self.run_page:
            return
        row = self.sequence_step_list.currentRow()
        if not 0 <= row < len(self._sequence_steps):
            self._preview_program_position(force=force)
            return
        step = self._sequence_steps[row]
        if step.kind == "point":
            name = str(step.params.get("name") or "")
            overrides = dict(step.params.get("joint_overrides_deg") or {})
            if overrides:
                try:
                    pose = self._get_pose_library().require(name)
                    joints = dict(pose.joints)
                    for joint, value_deg in overrides.items():
                        if joint in joints:
                            joints[joint] = radians(float(value_deg))
                    self.robot_sidebar.show_saved_pose(
                        joints_rad=joints,
                        gripper=pose.gripper,
                        label=f"step {row + 1}",
                    )
                except Exception:
                    self.robot_sidebar.clear_secondary()
            else:
                self._show_saved_pose_preview(
                    self.robot_sidebar,
                    name,
                    label=f"step {row + 1}",
                )
            return
        if step.kind in {"home", "rest"}:
            self._show_saved_pose_preview(
                self.robot_sidebar,
                step.kind,
                label=f"step {row + 1}",
            )
            return
        self.robot_sidebar.clear_secondary()

    def _add_selected_taught_point_to_program(self) -> None:
        name = self.point_combo.currentText().strip()
        if not name:
            return
        if self.run_point_combo.findText(name) < 0:
            self._refresh_sequence_resources()
        self.run_point_combo.setCurrentText(name)
        mode_index = self.run_point_mode_combo.findData(self.point_mode_combo.currentData())
        if mode_index >= 0:
            self.run_point_mode_combo.setCurrentIndex(mode_index)
        self._add_point_sequence_step()
        self._log(f"Added saved position {name!r} to the current program.")

    def _save_taught_point(self) -> None:
        name = self.point_name_edit.text().strip()
        if not name:
            QMessageBox.warning(self, "Point name required", "Enter a name for the point.")
            return
        if name in {HOME_POSE_NAME, REST_POSE_NAME}:
            QMessageBox.warning(
                self,
                "Reserved point name",
                "Use the dedicated Home/Rest controls for those standard poses.",
            )
            return
        source, state = self._current_teaching_state()
        if source == "follower":
            if not self._connected:
                self._on_error("Cannot save point: follower is not connected.")
                return
            self.capture_follower_pose_requested.emit(
                {
                    "kind": "point",
                    "name": name,
                }
            )
            self._log(f"Capturing fresh measured follower pose for taught point {name!r}…")
            return

        if state is None:
            self._on_error(f"Cannot save point: {source} state is unavailable.")
            return
        self.capture_leader_pose_requested.emit(
            {
                "kind": "point",
                "name": name,
                "source": "leader",
            }
        )
        self._log(f"Capturing fresh measured leader pose for taught point {name!r}…")

    def _on_measured_pose_captured(self, result: object) -> None:
        values = dict(result)  # type: ignore[arg-type]
        request = dict(values.get("request") or {})
        source = str(request.get("source") or "follower")
        error = values.get("error")
        if error:
            if str(request.get("kind") or "") == "sync":
                self._sync_capture_pending = None
                self._update_enabled_state()
            return

        pose = values.get("pose")
        if not isinstance(pose, SavedPose):
            self._on_error(f"Capture measured {source} pose: worker returned no valid pose.")
            self._sync_capture_pending = None
            self._update_enabled_state()
            return

        kind = str(request.get("kind") or "")
        name = str(request.get("name") or "").strip()
        try:
            if kind == "sync":
                destination = str(request.get("destination") or "")
                if destination not in {"leader", "follower"}:
                    raise ValueError("pose synchronization destination is invalid")
                payload = {
                    "joints_deg": {
                        joint: degrees(float(value)) for joint, value in pose.joints.items()
                    },
                    "gripper": float(pose.gripper),
                    "include_gripper": self._sync_include_gripper,
                    # Cross-arm synchronization deliberately uses the worker's
                    # conservative 8°/s, 25°/s² defaults rather than inheriting a
                    # potentially aggressive Manual joint-speed setting.
                    "gripper_speed_multiplier": self._gripper_speed_multiplier,
                    "source": source,
                }
                if destination == "leader":
                    self.leader_sync_requested.emit(payload)
                else:
                    self.follower_sync_requested.emit(payload)
                self._log(
                    f"Fresh {source} pose captured; moving {destination} to match "
                    f"{'including' if self._sync_include_gripper else 'without'} gripper."
                )
                self._sync_capture_pending = None
                self._update_enabled_state()
                return

            if kind == "named":
                if source != "follower":
                    raise ValueError("standard Home/Rest poses must be captured from the follower")
                if name not in {HOME_POSE_NAME, REST_POSE_NAME}:
                    raise ValueError(f"unknown standard pose {name!r}")
                pose = self._bind_pose_to_follower(pose)
                path = self._get_pose_library().save(name, pose)
                self._log(f"Saved {name} from fresh measured follower pose to {path}.")
                self._refresh_named_pose_status()
                self._update_enabled_state()
                return

            if kind == "point":
                if not name:
                    raise ValueError("point name is empty")
                if source == "leader":
                    pose = self._bind_pose_to_follower(pose)
                path = self._get_pose_library().save(name, pose)
                self._log(
                    f"Saved taught point {name!r} from fresh measured {source} pose to {path}."
                )
                self.point_name_edit.clear()
                self._refresh_point_list()
                self.point_combo.setCurrentText(name)
                return

            raise ValueError(f"unknown measured-pose request {kind!r}")
        except Exception as exc:
            self._sync_capture_pending = None
            self._on_error(f"Use measured {source} pose: {exc}")
            self._update_enabled_state()

    def _delete_taught_point(self) -> None:
        name = self.point_combo.currentText().strip()
        if not name:
            return
        try:
            self._get_pose_library().delete(name)
            self._log(f"Deleted taught point {name!r}.")
            self._refresh_point_list()
        except Exception as exc:
            self._on_error(f"Delete taught point: {exc}")

    def _move_taught_point(self) -> None:
        name = self.point_combo.currentText().strip()
        if not name:
            return
        try:
            pose = self._get_pose_library().require(name)
        except Exception as exc:
            self._on_error(f"Load taught point: {exc}")
            return
        self.move_saved_pose_requested.emit(
            {
                "pose": pose,
                "mode": self.point_mode_combo.currentData(),
                "speed_deg_s": self.joint_speed.value(),
                "acceleration_deg_s2": self.joint_acceleration.value(),
                "speed_mm_s": self.linear_speed.value(),
                "acceleration_mm_s2": self.linear_acceleration.value(),
                "orientation_mode": self.orientation_combo.currentData(),
            }
        )

    def _toggle_recording(self) -> None:
        if self._recording_source is not None:
            if self._recording_source == "leader":
                self.leader_recording_stop_requested.emit()
            else:
                self.recording_stop_requested.emit()
            return

        name = self.recording_name_edit.text().strip()
        if not name:
            QMessageBox.warning(
                self, "Trajectory name required", "Enter a raw trajectory name first."
            )
            return
        try:
            library = self._get_trajectory_library()
            library._validate_name(name)
            if any(entry.kind == "raw" and entry.name == name for entry in library.entries()):
                raise FileExistsError(
                    f"raw trajectory {name!r} already exists; choose a new name"
                )
        except Exception as exc:
            QMessageBox.warning(self, "Invalid trajectory name", str(exc))
            return

        source, state = self._current_teaching_state()
        if state is None:
            self._on_error(f"Cannot record: {source} state is unavailable.")
            return
        options = {
            "frequency_hz": 50.0,
            "record_effort": self.record_effort_check.isChecked(),
            "source": source,
        }
        self._recording_source = source
        self._pending_recording_name = name
        if source == "leader":
            self.leader_recording_start_requested.emit(options)
        else:
            self.recording_start_requested.emit(options)
        self.record_button.setText("Stop recording")
        self.recording_status.setText(
            f"Recording {source} at 50 Hz. Move the selected arm through the motion."
        )
        self._update_enabled_state()

    def _on_recording_changed(self, source: str, active: bool) -> None:
        if active:
            return
        if self._recording_source == source:
            self._recording_source = None
            self.record_button.setText("Start recording selected source")
            self._update_enabled_state()

    def _on_recording_completed(self, trajectory: object) -> None:
        if not isinstance(trajectory, Trajectory):
            self._on_error("Recording returned an invalid trajectory object.")
            return
        name = self._pending_recording_name
        self._pending_recording_name = None
        if not name:
            self._on_error("Recording completed without a pending trajectory name.")
            return
        try:
            library = self._get_trajectory_library()
            trajectory = self._bind_trajectory_to_follower(trajectory)
            entry = library.save(name, trajectory, kind="raw")
            loaded = library.load(entry.name, kind=entry.kind)
            self.recording_status.setText(
                f"Saved raw trajectory {name!r}: {loaded.sample_count} samples, "
                f"{loaded.duration_s:.2f} s."
            )
            self._log(f"Saved immutable raw trajectory to {entry.data_path}.")
            self.recording_name_edit.clear()
            self._refresh_trajectory_list()
            self._set_active_trajectory(loaded)
            self.tabs.setCurrentWidget(self.trajectory_page)
        except Exception as exc:
            self._on_error(f"Save raw trajectory: {exc}")
