"""Trajectory tab and editing for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

from math import radians

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSlider,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.constants import (
    ARM_JOINTS,
)
from soarm101_motion.gui.timeline import TrajectoryTimeline
from soarm101_motion.primitives import MotionPrimitive
from soarm101_motion.provenance import provenance_subset
from soarm101_motion.trajectories import Trajectory


class TrajectoriesMixin:
    def _build_trajectory_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)

        library_box = QGroupBox("Trajectory library")
        library_grid = QGridLayout(library_box)
        library_grid.addWidget(QLabel("Trajectory"), 0, 0)
        self.trajectory_combo = QComboBox()
        library_grid.addWidget(self.trajectory_combo, 0, 1)
        self.refresh_trajectory_button = QPushButton("Refresh")
        self.refresh_trajectory_button.clicked.connect(self._refresh_trajectory_list)
        library_grid.addWidget(self.refresh_trajectory_button, 0, 2)
        self.load_trajectory_button = QPushButton("Load")
        self.load_trajectory_button.clicked.connect(self._load_selected_trajectory)
        library_grid.addWidget(self.load_trajectory_button, 0, 3)
        self.trajectory_stats = QLabel("No trajectory loaded")
        library_grid.addWidget(self.trajectory_stats, 1, 0, 1, 4)
        layout.addWidget(library_box)

        self.trajectory_timeline = TrajectoryTimeline()
        layout.addWidget(self.trajectory_timeline, 1)
        self.trajectory_arm_panel = self.robot_sidebar

        edit_box = QGroupBox("Selection and playback")
        edit_grid = QGridLayout(edit_box)
        edit_grid.addWidget(QLabel("Scrub"), 0, 0)
        self.trajectory_scrub = QSlider(Qt.Orientation.Horizontal)
        self.trajectory_scrub.setRange(0, 10000)
        self.trajectory_scrub.valueChanged.connect(self._trajectory_scrub_changed)
        edit_grid.addWidget(self.trajectory_scrub, 0, 1, 1, 5)
        self.trajectory_cursor_label = QLabel("0.000 s")
        edit_grid.addWidget(self.trajectory_cursor_label, 0, 6)

        edit_grid.addWidget(QLabel("Selection start"), 1, 0)
        self.selection_start = self._spin(0.0, 0.0, 0.0, decimals=3, step=0.02, suffix=" s")
        self.selection_start.valueChanged.connect(lambda _value: self._selection_changed())
        edit_grid.addWidget(self.selection_start, 1, 1)
        self.cursor_to_start_button = QPushButton("Start = cursor")
        self.cursor_to_start_button.clicked.connect(
            lambda _checked=False: self._set_selection_from_cursor("start")
        )
        edit_grid.addWidget(self.cursor_to_start_button, 1, 2)

        edit_grid.addWidget(QLabel("Selection end"), 1, 3)
        self.selection_end = self._spin(0.0, 0.0, 0.0, decimals=3, step=0.02, suffix=" s")
        self.selection_end.valueChanged.connect(lambda _value: self._selection_changed())
        edit_grid.addWidget(self.selection_end, 1, 4)
        self.cursor_to_end_button = QPushButton("End = cursor")
        self.cursor_to_end_button.clicked.connect(
            lambda _checked=False: self._set_selection_from_cursor("end")
        )
        edit_grid.addWidget(self.cursor_to_end_button, 1, 5)

        edit_grid.addWidget(QLabel("Speed scale"), 2, 0)
        self.trajectory_speed_scale = self._spin(
            0.1, 3.0, 1.0, decimals=2, step=0.1, suffix="×"
        )
        edit_grid.addWidget(self.trajectory_speed_scale, 2, 1)
        self.replay_full_button = QPushButton("Replay full")
        self.replay_full_button.clicked.connect(
            lambda _checked=False: self._replay_trajectory(selection=False)
        )
        edit_grid.addWidget(self.replay_full_button, 2, 2)
        self.replay_selection_button = QPushButton("Replay selection")
        self.replay_selection_button.clicked.connect(
            lambda _checked=False: self._replay_trajectory(selection=True)
        )
        edit_grid.addWidget(self.replay_selection_button, 2, 3)
        edit_grid.addWidget(QLabel("Gripper speed"), 2, 4)
        self.trajectory_gripper_speed_combo = self._new_gripper_speed_combo()
        edit_grid.addWidget(self.trajectory_gripper_speed_combo, 2, 5)

        edit_grid.addWidget(QLabel("Save selection as"), 3, 0)
        self.edited_trajectory_name = QLineEdit()
        self.edited_trajectory_name.setPlaceholderText("wave_trimmed_v1")
        edit_grid.addWidget(self.edited_trajectory_name, 3, 1, 1, 3)
        self.save_edited_trajectory_button = QPushButton("Save derived clip")
        self.save_edited_trajectory_button.clicked.connect(self._save_edited_trajectory)
        edit_grid.addWidget(self.save_edited_trajectory_button, 3, 4, 1, 2)

        advanced_box = QGroupBox("Advanced non-destructive editing and primitives")
        advanced_grid = QGridLayout(advanced_box)

        advanced_grid.addWidget(QLabel("Smooth window"), 0, 0)
        self.smooth_window_spin = QSpinBox()
        self.smooth_window_spin.setRange(3, 51)
        self.smooth_window_spin.setSingleStep(2)
        self.smooth_window_spin.setValue(5)
        advanced_grid.addWidget(self.smooth_window_spin, 0, 1)
        self.smooth_button = QPushButton("Apply smoothing")
        self.smooth_button.clicked.connect(self._apply_smoothing)
        advanced_grid.addWidget(self.smooth_button, 0, 2)

        self.delete_selection_button = QPushButton("Delete selected region")
        self.delete_selection_button.clicked.connect(self._delete_trajectory_selection)
        advanced_grid.addWidget(self.delete_selection_button, 0, 3)

        advanced_grid.addWidget(QLabel("Hold"), 1, 0)
        self.hold_duration_spin = self._spin(
            0.02, 30.0, 0.5, decimals=2, step=0.1, suffix=" s"
        )
        advanced_grid.addWidget(self.hold_duration_spin, 1, 1)
        self.insert_hold_button = QPushButton("Insert hold at cursor")
        self.insert_hold_button.clicked.connect(self._insert_trajectory_hold)
        advanced_grid.addWidget(self.insert_hold_button, 1, 2)

        advanced_grid.addWidget(QLabel("Keyframe channel"), 2, 0)
        self.keyframe_channel_combo = QComboBox()
        for name in ARM_JOINTS:
            self.keyframe_channel_combo.addItem(name.replace("_", " ").title(), name)
        self.keyframe_channel_combo.addItem("Gripper", "gripper")
        self.keyframe_channel_combo.currentIndexChanged.connect(
            lambda _index: self._update_keyframe_units()
        )
        advanced_grid.addWidget(self.keyframe_channel_combo, 2, 1)
        self.keyframe_value_spin = self._spin(
            -180.0, 180.0, 0.0, decimals=2, step=1.0, suffix="°"
        )
        advanced_grid.addWidget(self.keyframe_value_spin, 2, 2)
        self.set_keyframe_button = QPushButton("Set at cursor")
        self.set_keyframe_button.clicked.connect(self._set_trajectory_keyframe)
        advanced_grid.addWidget(self.set_keyframe_button, 2, 3)

        advanced_grid.addWidget(QLabel("Marker"), 3, 0)
        self.marker_label_edit = QLineEdit()
        self.marker_label_edit.setPlaceholderText("contact, beat, release...")
        advanced_grid.addWidget(self.marker_label_edit, 3, 1, 1, 2)
        self.add_marker_button = QPushButton("Add marker at cursor")
        self.add_marker_button.clicked.connect(self._add_trajectory_marker)
        advanced_grid.addWidget(self.add_marker_button, 3, 3)

        advanced_grid.addWidget(QLabel("Loop selection"), 4, 0)
        self.loop_count_spin = QSpinBox()
        self.loop_count_spin.setRange(2, 100)
        self.loop_count_spin.setValue(2)
        advanced_grid.addWidget(self.loop_count_spin, 4, 1)
        self.loop_selection_button = QPushButton("Make repeated clip")
        self.loop_selection_button.clicked.connect(self._loop_trajectory_selection)
        advanced_grid.addWidget(self.loop_selection_button, 4, 2)

        advanced_grid.addWidget(QLabel("Primitive name"), 5, 0)
        self.primitive_name_edit = QLineEdit()
        self.primitive_name_edit.setPlaceholderText("ember_wave")
        advanced_grid.addWidget(self.primitive_name_edit, 5, 1)
        self.primitive_tags_edit = QLineEdit()
        self.primitive_tags_edit.setPlaceholderText("greeting, happy")
        advanced_grid.addWidget(self.primitive_tags_edit, 5, 2)
        self.primitive_loopable_check = QCheckBox("Loopable")
        advanced_grid.addWidget(self.primitive_loopable_check, 5, 3)
        self.primitive_interruptible_check = QCheckBox("Interruptible")
        self.primitive_interruptible_check.setChecked(True)
        advanced_grid.addWidget(self.primitive_interruptible_check, 6, 0)
        self.promote_primitive_button = QPushButton("Promote saved trajectory to primitive")
        self.promote_primitive_button.clicked.connect(self._promote_trajectory_primitive)
        advanced_grid.addWidget(self.promote_primitive_button, 6, 1, 1, 3)

        editor_tabs = QTabWidget()
        editor_tabs.addTab(edit_box, "Trim / Replay")
        editor_tabs.addTab(advanced_box, "Advanced / Primitives")
        layout.addWidget(editor_tabs)
        return page

    def _refresh_trajectory_list(self) -> None:
        if not hasattr(self, "trajectory_combo"):
            return
        current = self.trajectory_combo.currentData()
        try:
            entries = self._get_trajectory_library().entries()
        except Exception as exc:
            self._on_error(f"Refresh trajectory library: {exc}")
            entries = ()
        self.trajectory_combo.blockSignals(True)
        self.trajectory_combo.clear()
        for entry in entries:
            self.trajectory_combo.addItem(
                f"{entry.kind}: {entry.name}", (entry.kind, entry.name)
            )
        if current is not None:
            index = self.trajectory_combo.findData(current)
            if index >= 0:
                self.trajectory_combo.setCurrentIndex(index)
        self.trajectory_combo.blockSignals(False)
        self._refresh_sequence_resources()
        self._update_enabled_state()

    def _load_selected_trajectory(self) -> None:
        data = self.trajectory_combo.currentData()
        if not data:
            return
        kind, name = data
        try:
            trajectory = self._get_trajectory_library().load(name, kind=kind)
            self._set_active_trajectory(trajectory)
        except Exception as exc:
            self._on_error(f"Load trajectory: {exc}")

    def _set_active_trajectory(self, trajectory: Trajectory) -> None:
        self._active_trajectory = trajectory
        duration = trajectory.duration_s
        self.trajectory_timeline.set_trajectory(trajectory)
        self.selection_start.blockSignals(True)
        self.selection_end.blockSignals(True)
        self.selection_start.setRange(0.0, duration)
        self.selection_end.setRange(0.0, duration)
        self.selection_start.setValue(0.0)
        self.selection_end.setValue(duration)
        self.selection_start.blockSignals(False)
        self.selection_end.blockSignals(False)
        self.trajectory_scrub.setValue(0)
        self._update_trajectory_arm_preview(0.0)
        diagnostics = " + effort" if trajectory.effort_current_raw is not None else ""
        self.trajectory_stats.setText(
            f"{trajectory.metadata.get('kind', 'unsaved')} / "
            f"{trajectory.metadata.get('name', 'recording')} — "
            f"{trajectory.sample_count} samples, {duration:.3f} s, "
            f"median {trajectory.sample_rate_hz:.1f} Hz{diagnostics}"
        )
        self._selection_changed()
        self._update_enabled_state()

    def _update_trajectory_arm_preview(
        self,
        cursor_s: float,
        *,
        force: bool = False,
    ) -> None:
        trajectory = self._active_trajectory
        if trajectory is None or not hasattr(self, "trajectory_arm_panel"):
            return
        if not force and self.tabs.currentWidget() is not self.trajectory_page:
            return
        index = min(
            range(trajectory.sample_count),
            key=lambda item: abs(float(trajectory.timestamps_s[item]) - float(cursor_s)),
        )
        joints = {
            name: float(trajectory.joints_rad[index, joint_index])
            for joint_index, name in enumerate(ARM_JOINTS)
        }
        self.robot_sidebar.show_saved_pose(
            joints_rad=joints,
            gripper=float(trajectory.gripper[index]),
            label=f"recorded {float(trajectory.timestamps_s[index]):.2f} s",
        )

    def _trajectory_scrub_changed(self, value: int) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        cursor = trajectory.duration_s * float(value) / 10000.0
        self.trajectory_timeline.set_cursor(cursor)
        self.trajectory_cursor_label.setText(f"{cursor:.3f} s")
        self._update_trajectory_arm_preview(cursor)

    def _cursor_seconds(self) -> float:
        trajectory = self._active_trajectory
        if trajectory is None:
            return 0.0
        return trajectory.duration_s * self.trajectory_scrub.value() / 10000.0

    def _set_selection_from_cursor(self, which: str) -> None:
        cursor = self._cursor_seconds()
        if which == "start":
            self.selection_start.setValue(cursor)
        else:
            self.selection_end.setValue(cursor)
        self._selection_changed()

    def _selection_changed(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        start = self.selection_start.value()
        end = self.selection_end.value()
        if end <= start:
            epsilon = min(0.02, max(0.001, trajectory.duration_s / 100.0))
            if start + epsilon <= trajectory.duration_s:
                self.selection_end.blockSignals(True)
                self.selection_end.setValue(start + epsilon)
                self.selection_end.blockSignals(False)
            else:
                self.selection_start.blockSignals(True)
                self.selection_start.setValue(max(0.0, end - epsilon))
                self.selection_start.blockSignals(False)
            start = self.selection_start.value()
            end = self.selection_end.value()
        self.trajectory_timeline.set_selection(start, end)

    def _selection_clip(self) -> Trajectory:
        trajectory = self._active_trajectory
        if trajectory is None:
            raise RuntimeError("no trajectory is loaded")
        return trajectory.crop(self.selection_start.value(), self.selection_end.value())

    def _replay_trajectory(self, *, selection: bool) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        try:
            clip = self._selection_clip() if selection else trajectory
            self.trajectory_play_requested.emit(
                {
                    "trajectory": clip,
                    "speed_scale": self.trajectory_speed_scale.value(),
                    "move_to_start": True,
                    "gripper_speed_multiplier": self._gripper_speed_multiplier,
                }
            )
        except Exception as exc:
            self._on_error(f"Replay trajectory: {exc}")

    def _save_edited_trajectory(self) -> None:
        name = self.edited_trajectory_name.text().strip()
        if not name:
            QMessageBox.warning(
                self, "Edited trajectory name required", "Enter a Save As name."
            )
            return
        try:
            clip = self._bind_trajectory_to_follower(
                self._selection_clip().retime(self.trajectory_speed_scale.value())
            )
            entry = self._get_trajectory_library().save(name, clip, kind="edited")
            loaded = self._get_trajectory_library().load(entry.name, kind=entry.kind)
            self._log(
                f"Saved derived trajectory {name!r}; raw source was not modified."
            )
            self.edited_trajectory_name.clear()
            self._refresh_trajectory_list()
            self._set_active_trajectory(loaded)
        except Exception as exc:
            self._on_error(f"Save edited trajectory: {exc}")

    def _update_keyframe_units(self) -> None:
        if not hasattr(self, "keyframe_value_spin"):
            return
        channel = self.keyframe_channel_combo.currentData()
        if channel == "gripper":
            self.keyframe_value_spin.setRange(0.0, 1.0)
            self.keyframe_value_spin.setDecimals(3)
            self.keyframe_value_spin.setSingleStep(0.05)
            self.keyframe_value_spin.setSuffix("")
        else:
            self.keyframe_value_spin.setRange(-180.0, 180.0)
            self.keyframe_value_spin.setDecimals(2)
            self.keyframe_value_spin.setSingleStep(1.0)
            self.keyframe_value_spin.setSuffix("°")

    def _apply_smoothing(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        try:
            window = self.smooth_window_spin.value()
            if window % 2 == 0:
                window += 1
                self.smooth_window_spin.setValue(window)
            self._set_active_trajectory(trajectory.smooth(window))
            self._log(f"Applied in-memory smoothing window {window}; use Save As to persist.")
        except Exception as exc:
            self._on_error(f"Smooth trajectory: {exc}")

    def _delete_trajectory_selection(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        try:
            edited = trajectory.delete_region(
                self.selection_start.value(), self.selection_end.value()
            )
            self._set_active_trajectory(edited)
            self._log("Deleted selected region in memory; use Save As to persist.")
        except Exception as exc:
            self._on_error(f"Delete trajectory region: {exc}")

    def _insert_trajectory_hold(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        try:
            edited = trajectory.insert_hold(
                self._cursor_seconds(), self.hold_duration_spin.value()
            )
            self._set_active_trajectory(edited)
            self._log("Inserted hold in memory; use Save As to persist.")
        except Exception as exc:
            self._on_error(f"Insert trajectory hold: {exc}")

    def _set_trajectory_keyframe(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        try:
            channel = str(self.keyframe_channel_combo.currentData())
            value = self.keyframe_value_spin.value()
            if channel != "gripper":
                value = radians(value)
            edited = trajectory.set_keyframe(self._cursor_seconds(), channel, value)
            self._set_active_trajectory(edited)
            self._log(f"Set {channel} keyframe in memory; use Save As to persist.")
        except Exception as exc:
            self._on_error(f"Set trajectory keyframe: {exc}")

    def _add_trajectory_marker(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        label = self.marker_label_edit.text().strip()
        if not label:
            QMessageBox.warning(self, "Marker label required", "Enter a marker label.")
            return
        try:
            edited = trajectory.add_marker(self._cursor_seconds(), label)
            self._set_active_trajectory(edited)
            self.marker_label_edit.clear()
            self._log(f"Added marker {label!r} at the cursor.")
        except Exception as exc:
            self._on_error(f"Add trajectory marker: {exc}")

    def _loop_trajectory_selection(self) -> None:
        try:
            edited = self._selection_clip().repeat(self.loop_count_spin.value())
            self._set_active_trajectory(edited)
            self._log(
                f"Created {self.loop_count_spin.value()}× repeated clip in memory."
            )
        except Exception as exc:
            self._on_error(f"Loop trajectory selection: {exc}")

    def _promote_trajectory_primitive(self) -> None:
        trajectory = self._active_trajectory
        if trajectory is None:
            return
        name = self.primitive_name_edit.text().strip()
        trajectory_name = str(trajectory.metadata.get("name") or "").strip()
        trajectory_kind = str(trajectory.metadata.get("kind") or "").strip()
        if not name:
            QMessageBox.warning(self, "Primitive name required", "Enter a primitive name.")
            return
        if trajectory_kind not in {"raw", "edited"} or not trajectory_name:
            QMessageBox.warning(
                self,
                "Save trajectory first",
                "Save the current derived trajectory before promoting it to a primitive.",
            )
            return
        try:
            tags = tuple(
                item.strip()
                for item in self.primitive_tags_edit.text().split(",")
                if item.strip()
            )
            primitive = MotionPrimitive(
                name=name,
                trajectory_name=trajectory_name,
                trajectory_kind=trajectory_kind,
                tags=tags,
                loopable=self.primitive_loopable_check.isChecked(),
                interruptible=self.primitive_interruptible_check.isChecked(),
                default_speed_scale=self.trajectory_speed_scale.value(),
                metadata={
                    **provenance_subset(trajectory.metadata),
                    "trajectory_created_at": trajectory.created_at,
                },
            )
            path = self._get_primitive_library().save(primitive)
            self._log(f"Saved motion primitive {name!r} to {path}.")
            self.primitive_name_edit.clear()
            self.primitive_tags_edit.clear()
            self._refresh_primitive_list()
        except Exception as exc:
            self._on_error(f"Promote motion primitive: {exc}")
