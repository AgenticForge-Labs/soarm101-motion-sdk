"""Run/program tab and sequences for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

from math import degrees
from typing import Any

from PySide6.QtWidgets import (
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.constants import (
    JOINT_LIMITS,
)
from soarm101_motion.poses import HOME_POSE_NAME, REST_POSE_NAME
from soarm101_motion.sequences import MotionSequence, SequenceStep


class SequencesMixin:
    def _build_run_tab(self) -> QWidget:
        page = QWidget()
        outer = QVBoxLayout(page)
        outer.setContentsMargins(10, 10, 10, 10)
        outer.setSpacing(9)

        left = QWidget()
        layout = QVBoxLayout(left)
        layout.setContentsMargins(0, 0, 0, 0)

        intro = QLabel(
            "Build a deterministic program by arranging saved positions and simple "
            "actions. The rows execute from top to bottom; recorded trajectories remain "
            "available as an advanced step when a continuous path matters."
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)

        library_box = QGroupBox("Program library")
        library_grid = QGridLayout(library_box)
        library_grid.addWidget(QLabel("Saved program"), 0, 0)
        self.sequence_combo = QComboBox()
        library_grid.addWidget(self.sequence_combo, 0, 1)
        self.load_sequence_button = QPushButton("Load")
        self.load_sequence_button.clicked.connect(self._load_sequence)
        library_grid.addWidget(self.load_sequence_button, 0, 2)
        self.delete_sequence_button = QPushButton("Delete")
        self.delete_sequence_button.clicked.connect(self._delete_sequence)
        library_grid.addWidget(self.delete_sequence_button, 0, 3)
        library_grid.addWidget(QLabel("Program name"), 1, 0)
        self.sequence_name_edit = QLineEdit()
        self.sequence_name_edit.setPlaceholderText("pick_and_place")
        library_grid.addWidget(self.sequence_name_edit, 1, 1, 1, 2)
        self.save_sequence_button = QPushButton("Save / replace program")
        self.save_sequence_button.clicked.connect(self._save_sequence)
        library_grid.addWidget(self.save_sequence_button, 1, 3)
        layout.addWidget(library_box)

        step_tabs = QTabWidget()

        simple = QWidget()
        simple_grid = QGridLayout(simple)
        simple_grid.addWidget(QLabel("Saved position"), 0, 0)
        self.run_point_combo = QComboBox()
        self.run_point_combo.currentTextChanged.connect(
            lambda _text: self._preview_program_position()
        )
        simple_grid.addWidget(self.run_point_combo, 0, 1)
        self.run_point_mode_combo = QComboBox()
        self.run_point_mode_combo.addItem("Joint / angular", "joint")
        self.run_point_mode_combo.addItem("Cartesian linear", "linear")
        simple_grid.addWidget(self.run_point_mode_combo, 0, 2)

        simple_grid.addWidget(QLabel("Move speed"), 0, 3)
        self.program_move_speed_spin = self._spin(
            0.1, 3.0, 1.0, decimals=2, step=0.1, suffix="×"
        )
        self.program_move_speed_spin.setToolTip(
            "Per-move speed multiplier. This is multiplied by the program's overall speed."
        )
        simple_grid.addWidget(self.program_move_speed_spin, 0, 4)
        self.add_point_step_button = QPushButton("+ Move to position")
        self.add_point_step_button.clicked.connect(self._add_point_sequence_step)
        simple_grid.addWidget(self.add_point_step_button, 0, 5)

        self.add_home_step_button = QPushButton("+ Home")
        self.add_home_step_button.clicked.connect(
            lambda _checked=False: self._add_named_pose_program_step("home")
        )
        simple_grid.addWidget(self.add_home_step_button, 1, 0)
        self.add_rest_step_button = QPushButton("+ Rest")
        self.add_rest_step_button.clicked.connect(
            lambda _checked=False: self._add_named_pose_program_step("rest")
        )
        simple_grid.addWidget(self.add_rest_step_button, 1, 1)

        self.program_close_gripper_button = QPushButton("+ Close gripper")
        self.program_close_gripper_button.clicked.connect(
            lambda _checked=False: self._add_gripper_sequence_step(0.0)
        )
        simple_grid.addWidget(self.program_close_gripper_button, 1, 2)
        self.program_open_gripper_button = QPushButton("+ Open gripper")
        self.program_open_gripper_button.clicked.connect(
            lambda _checked=False: self._add_gripper_sequence_step(1.0)
        )
        simple_grid.addWidget(self.program_open_gripper_button, 1, 3)

        self.sequence_gripper_spin = self._spin(
            0.0, 1.0, 0.5, decimals=3, step=0.05
        )
        self.sequence_gripper_spin.setToolTip(
            "Custom normalized gripper position: 0 closed, 1 open."
        )
        simple_grid.addWidget(self.sequence_gripper_spin, 1, 4)
        self.add_gripper_step_button = QPushButton("+ Custom gripper")
        self.add_gripper_step_button.clicked.connect(
            lambda _checked=False: self._add_gripper_sequence_step()
        )
        simple_grid.addWidget(self.add_gripper_step_button, 1, 5)

        simple_grid.addWidget(QLabel("Wait"), 2, 0)
        self.sequence_wait_spin = self._spin(
            0.0, 60.0, 0.25, decimals=2, step=0.25, suffix=" s"
        )
        simple_grid.addWidget(self.sequence_wait_spin, 2, 1)
        self.add_wait_step_button = QPushButton("+ Wait")
        self.add_wait_step_button.clicked.connect(self._add_wait_sequence_step)
        simple_grid.addWidget(self.add_wait_step_button, 2, 2)

        simple_hint = QLabel(
            "Typical program: MOVE above_pick → MOVE pick → CLOSE → MOVE above_pick "
            "→ MOVE above_drop → MOVE drop → OPEN."
        )
        simple_hint.setWordWrap(True)
        simple_hint.setStyleSheet("color: palette(text); padding-top: 4px;")
        simple_grid.addWidget(simple_hint, 3, 0, 1, 6)

        pan_box = QGroupBox("Radial / shoulder-pan pattern")
        pan_grid = QGridLayout(pan_box)
        pan_note = QLabel(
            "Use the selected saved position as the base. Every generated Move keeps "
            "shoulder lift, elbow, wrists, and gripper unchanged and varies only "
            "shoulder pan by an offset from the saved angle."
        )
        pan_note.setWordWrap(True)
        pan_grid.addWidget(pan_note, 0, 0, 1, 6)
        pan_grid.addWidget(QLabel("Start offset"), 1, 0)
        self.radial_pan_start_spin = self._spin(
            -180.0, 180.0, -45.0, decimals=1, step=5.0, suffix="°"
        )
        pan_grid.addWidget(self.radial_pan_start_spin, 1, 1)
        pan_grid.addWidget(QLabel("End offset"), 1, 2)
        self.radial_pan_end_spin = self._spin(
            -180.0, 180.0, 45.0, decimals=1, step=5.0, suffix="°"
        )
        pan_grid.addWidget(self.radial_pan_end_spin, 1, 3)
        pan_grid.addWidget(QLabel("Increment"), 1, 4)
        self.radial_pan_step_spin = self._spin(
            0.5, 180.0, 15.0, decimals=1, step=5.0, suffix="°"
        )
        pan_grid.addWidget(self.radial_pan_step_spin, 1, 5)
        self.add_radial_pan_pattern_button = QPushButton("+ Append pan pattern")
        self.add_radial_pan_pattern_button.setToolTip(
            "Generate ordinary guarded joint Move steps. The base saved position is "
            "not modified and no new saved positions are created."
        )
        self.add_radial_pan_pattern_button.clicked.connect(self._add_radial_pan_pattern)
        pan_grid.addWidget(self.add_radial_pan_pattern_button, 2, 0, 1, 6)
        simple_grid.addWidget(pan_box, 4, 0, 1, 6)

        step_tabs.addTab(simple, "Position steps")

        advanced = QWidget()
        advanced_grid = QGridLayout(advanced)
        advanced_grid.addWidget(
            QLabel(
                "Insert a recorded trajectory or reusable motion primitive into the "
                "same deterministic Program. Recording/replay remains a separate "
                "first-class workflow in Teach / Record and Edit recordings."
            ),
            0,
            0,
            1,
            4,
        )
        self.run_trajectory_combo = QComboBox()
        advanced_grid.addWidget(self.run_trajectory_combo, 1, 0, 1, 2)
        self.add_trajectory_step_button = QPushButton("+ Recorded trajectory")
        self.add_trajectory_step_button.clicked.connect(self._add_trajectory_sequence_step)
        advanced_grid.addWidget(self.add_trajectory_step_button, 1, 2)

        self.run_primitive_combo = QComboBox()
        advanced_grid.addWidget(self.run_primitive_combo, 2, 0, 1, 2)
        self.add_primitive_step_button = QPushButton("+ Motion primitive")
        self.add_primitive_step_button.clicked.connect(self._add_primitive_sequence_step)
        advanced_grid.addWidget(self.add_primitive_step_button, 2, 2)
        step_tabs.addTab(advanced, "Trajectories / primitives")
        layout.addWidget(step_tabs)

        program_box = QGroupBox("Program steps · top to bottom")
        program_layout = QVBoxLayout(program_box)
        self.sequence_step_list = QListWidget()
        self.sequence_step_list.setAlternatingRowColors(True)
        self.sequence_step_list.itemSelectionChanged.connect(
            self._preview_selected_program_step
        )
        self.sequence_step_list.itemDoubleClicked.connect(
            lambda _item: self._run_sequence(step_only=True)
        )
        program_layout.addWidget(self.sequence_step_list, 1)

        edit_row = QHBoxLayout()
        self.sequence_up_button = QPushButton("↑ Move up")
        self.sequence_up_button.clicked.connect(lambda _checked=False: self._move_sequence_step(-1))
        edit_row.addWidget(self.sequence_up_button)
        self.sequence_down_button = QPushButton("↓ Move down")
        self.sequence_down_button.clicked.connect(lambda _checked=False: self._move_sequence_step(1))
        edit_row.addWidget(self.sequence_down_button)
        self.sequence_delete_step_button = QPushButton("Delete step")
        self.sequence_delete_step_button.clicked.connect(self._delete_sequence_step)
        edit_row.addWidget(self.sequence_delete_step_button)
        edit_row.addStretch(1)
        program_layout.addLayout(edit_row)
        layout.addWidget(program_box, 1)

        run_box = QGroupBox("Run program")
        run_grid = QGridLayout(run_box)
        run_grid.addWidget(QLabel("Repeat"), 0, 0)
        self.sequence_repeat_spin = QSpinBox()
        self.sequence_repeat_spin.setRange(1, 1000)
        self.sequence_repeat_spin.setValue(1)
        run_grid.addWidget(self.sequence_repeat_spin, 0, 1)
        run_grid.addWidget(QLabel("Overall speed"), 0, 2)
        self.sequence_speed_spin = self._spin(
            0.1, 3.0, 1.0, decimals=2, step=0.1, suffix="×"
        )
        run_grid.addWidget(self.sequence_speed_spin, 0, 3)
        run_grid.addWidget(QLabel("Gripper speed"), 0, 4)
        self.run_gripper_speed_combo = self._new_gripper_speed_combo()
        run_grid.addWidget(self.run_gripper_speed_combo, 0, 5)

        self.run_step_button = QPushButton("Run selected step")
        self.run_step_button.clicked.connect(
            lambda _checked=False: self._run_sequence(step_only=True)
        )
        run_grid.addWidget(self.run_step_button, 1, 0, 1, 2)
        self.run_sequence_button = QPushButton("Run full program")
        self.run_sequence_button.clicked.connect(
            lambda _checked=False: self._run_sequence(step_only=False)
        )
        run_grid.addWidget(self.run_sequence_button, 1, 2, 1, 2)
        self.pause_sequence_button = QPushButton("Pause after current step")
        self.pause_sequence_button.clicked.connect(self._toggle_sequence_pause)
        run_grid.addWidget(self.pause_sequence_button, 1, 4)
        self.stop_sequence_button = QPushButton("STOP / HOLD")
        self.stop_sequence_button.clicked.connect(
            lambda _checked=False: self._request_stop()
        )
        run_grid.addWidget(self.stop_sequence_button, 1, 5)
        self.sequence_status = QLabel("No program running")
        self.sequence_status.setWordWrap(True)
        run_grid.addWidget(self.sequence_status, 2, 0, 1, 6)
        layout.addWidget(run_box)

        outer.addWidget(left, 1)
        self.program_arm_panel = self.robot_sidebar
        return page

    def _refresh_primitive_list(self) -> None:
        if not hasattr(self, "run_primitive_combo"):
            return
        current = self.run_primitive_combo.currentText()
        try:
            names = self._get_primitive_library().names()
        except Exception as exc:
            self._on_error(f"Refresh motion primitives: {exc}")
            names = ()
        self.run_primitive_combo.blockSignals(True)
        self.run_primitive_combo.clear()
        self.run_primitive_combo.addItems(names)
        if current and current in names:
            self.run_primitive_combo.setCurrentText(current)
        self.run_primitive_combo.blockSignals(False)
        self._update_enabled_state()

    def _refresh_sequence_list(self) -> None:
        if not hasattr(self, "sequence_combo"):
            return
        current = self.sequence_combo.currentText()
        try:
            names = self._get_sequence_library().names()
        except Exception as exc:
            self._on_error(f"Refresh sequence library: {exc}")
            names = ()
        self.sequence_combo.blockSignals(True)
        self.sequence_combo.clear()
        self.sequence_combo.addItems(names)
        if current and current in names:
            self.sequence_combo.setCurrentText(current)
        self.sequence_combo.blockSignals(False)
        self._update_enabled_state()

    def _refresh_sequence_resources(self) -> None:
        if not hasattr(self, "run_point_combo"):
            return
        try:
            point_names = [
                name
                for name in self._get_pose_library().names()
                if name not in {HOME_POSE_NAME, REST_POSE_NAME}
            ]
        except Exception:
            point_names = []
        current_point = self.run_point_combo.currentText()
        self.run_point_combo.clear()
        self.run_point_combo.addItems(point_names)
        if current_point in point_names:
            self.run_point_combo.setCurrentText(current_point)

        try:
            entries = self._get_trajectory_library().entries()
        except Exception:
            entries = ()
        current_trajectory = self.run_trajectory_combo.currentData()
        self.run_trajectory_combo.clear()
        for entry in entries:
            self.run_trajectory_combo.addItem(
                f"{entry.kind}: {entry.name}", (entry.kind, entry.name)
            )
        if current_trajectory is not None:
            index = self.run_trajectory_combo.findData(current_trajectory)
            if index >= 0:
                self.run_trajectory_combo.setCurrentIndex(index)

        self._refresh_primitive_list()

    @staticmethod
    def _sequence_step_text(step: SequenceStep) -> str:
        params = step.params
        speed = float(params.get("speed_scale", 1.0))
        speed_text = f" · {speed:.2f}×" if abs(speed - 1.0) > 1e-9 else ""
        if step.kind == "point":
            overrides = dict(params.get("joint_overrides_deg") or {})
            if "shoulder_pan" in overrides:
                offset = params.get("radial_pan_offset_deg")
                offset_text = (
                    ""
                    if offset is None
                    else f" · {float(offset):+.1f}° offset"
                )
                return (
                    f"PAN  {params.get('name')} · "
                    f"shoulder {float(overrides['shoulder_pan']):+.1f}°"
                    f"{offset_text}{speed_text}"
                )
            mode = "linear" if params.get("mode", "joint") == "linear" else "joint"
            return f"MOVE  {params.get('name')} · {mode}{speed_text}"
        if step.kind in {"home", "rest"}:
            return f"MOVE  {step.kind.title()}{speed_text}"
        if step.kind == "gripper":
            position = float(params.get("position", 0.0))
            if position <= 0.001:
                return "GRIPPER  CLOSE"
            if position >= 0.999:
                return "GRIPPER  OPEN"
            return f"GRIPPER  {position:.3f}"
        if step.kind == "wait":
            return f"WAIT  {float(params.get('seconds', 0.0)):.2f} s"
        if step.kind == "trajectory":
            return (
                f"RECORDED  {params.get('kind', 'edited')}:{params.get('name')} "
                f"×{int(params.get('loops', 1))}{speed_text}"
            )
        if step.kind == "primitive":
            return (
                f"PRIMITIVE  {params.get('name')} ×{int(params.get('loops', 1))}"
                f"{speed_text}"
            )
        return step.kind.upper()

    def _refresh_sequence_step_list(self) -> None:
        if not hasattr(self, "sequence_step_list"):
            return
        current = self.sequence_step_list.currentRow()
        self.sequence_step_list.clear()
        for index, step in enumerate(self._sequence_steps, start=1):
            self.sequence_step_list.addItem(f"{index:02d}  {self._sequence_step_text(step)}")
        if self._sequence_steps:
            self.sequence_step_list.setCurrentRow(
                min(max(current, 0), len(self._sequence_steps) - 1)
            )
        else:
            if hasattr(self, "program_arm_panel"):
                self.program_arm_panel.clear_secondary()
        self._preview_selected_program_step()
        self._update_enabled_state()

    def _append_sequence_step(self, step: SequenceStep) -> None:
        self._sequence_steps.append(step)
        self._refresh_sequence_step_list()
        self.sequence_step_list.setCurrentRow(len(self._sequence_steps) - 1)

    def _current_program_move_speed(self) -> float:
        return (
            float(self.program_move_speed_spin.value())
            if hasattr(self, "program_move_speed_spin")
            else 1.0
        )

    def _add_point_sequence_step(self) -> None:
        name = self.run_point_combo.currentText().strip()
        if name:
            self._append_sequence_step(
                SequenceStep(
                    "point",
                    {
                        "name": name,
                        "mode": self.run_point_mode_combo.currentData(),
                        "speed_scale": self._current_program_move_speed(),
                    },
                )
            )

    def _shoulder_pan_limits_deg(self) -> tuple[float, float]:
        if self._last_joint_limits and "shoulder_pan" in self._last_joint_limits:
            return self._last_joint_limits["shoulder_pan"]
        lower, upper = JOINT_LIMITS["shoulder_pan"]
        return degrees(lower), degrees(upper)

    @staticmethod
    def _radial_offsets(start_deg: float, end_deg: float, increment_deg: float) -> list[float]:
        start = float(start_deg)
        end = float(end_deg)
        increment = abs(float(increment_deg))
        if increment <= 0:
            raise ValueError("radial pan increment must be positive")
        direction = 1.0 if end >= start else -1.0
        step = increment * direction
        values: list[float] = []
        current = start
        tolerance = increment * 1e-6 + 1e-9
        while (
            current <= end + tolerance
            if direction > 0
            else current >= end - tolerance
        ):
            values.append(round(current, 9))
            if len(values) > 361:
                raise ValueError("radial pan pattern is limited to 361 positions")
            current += step
        if not values or abs(values[-1] - end) > tolerance:
            values.append(end)
        return values

    def _add_radial_pan_pattern(self) -> None:
        name = self.run_point_combo.currentText().strip()
        if not name:
            QMessageBox.warning(
                self,
                "Saved position required",
                "Choose a saved position to use as the radial-pattern base.",
            )
            return
        try:
            pose = self._get_pose_library().require(name)
            base_pan_deg = degrees(float(pose.joints["shoulder_pan"]))
            offsets = self._radial_offsets(
                self.radial_pan_start_spin.value(),
                self.radial_pan_end_spin.value(),
                self.radial_pan_step_spin.value(),
            )
            lower, upper = self._shoulder_pan_limits_deg()
            targets = [base_pan_deg + offset for offset in offsets]
            outside = [
                target for target in targets
                if target < lower - 1e-9 or target > upper + 1e-9
            ]
            if outside:
                raise ValueError(
                    "generated shoulder-pan target "
                    f"{outside[0]:.1f}° is outside the current "
                    f"{lower:.1f}°..{upper:.1f}° limit"
                )

            speed = self._current_program_move_speed()
            for offset, target in zip(offsets, targets, strict=True):
                self._sequence_steps.append(
                    SequenceStep(
                        "point",
                        {
                            "name": name,
                            "mode": "joint",
                            "speed_scale": speed,
                            "joint_overrides_deg": {"shoulder_pan": target},
                            "radial_pan_offset_deg": offset,
                        },
                    )
                )
            self._refresh_sequence_step_list()
            if offsets:
                self.sequence_step_list.setCurrentRow(len(self._sequence_steps) - len(offsets))
            self._log(
                f"Appended {len(offsets)} radial pan moves from {name!r}; "
                f"all joints except shoulder_pan inherit the saved position."
            )
        except Exception as exc:
            self._on_error(f"Add radial pan pattern: {exc}")

    def _add_named_pose_program_step(self, kind: str) -> None:
        if kind not in {"home", "rest"}:
            raise ValueError(f"unknown named program pose {kind!r}")
        self._append_sequence_step(
            SequenceStep(kind, {"speed_scale": self._current_program_move_speed()})
        )

    def _add_gripper_sequence_step(self, position: float | None = None) -> None:
        target = self.sequence_gripper_spin.value() if position is None else float(position)
        self._append_sequence_step(
            SequenceStep("gripper", {"position": target})
        )

    def _add_wait_sequence_step(self) -> None:
        self._append_sequence_step(
            SequenceStep("wait", {"seconds": self.sequence_wait_spin.value()})
        )

    def _add_trajectory_sequence_step(self) -> None:
        data = self.run_trajectory_combo.currentData()
        if data:
            kind, name = data
            self._append_sequence_step(
                SequenceStep(
                    "trajectory",
                    {
                        "kind": kind,
                        "name": name,
                        "loops": 1,
                        "speed_scale": self._current_program_move_speed(),
                    },
                )
            )

    def _add_primitive_sequence_step(self) -> None:
        name = self.run_primitive_combo.currentText().strip()
        if name:
            self._append_sequence_step(
                SequenceStep(
                    "primitive",
                    {
                        "name": name,
                        "loops": 1,
                        "speed_scale": self._current_program_move_speed(),
                    },
                )
            )

    def _move_sequence_step(self, delta: int) -> None:
        row = self.sequence_step_list.currentRow()
        target = row + int(delta)
        if row < 0 or not 0 <= target < len(self._sequence_steps):
            return
        self._sequence_steps[row], self._sequence_steps[target] = (
            self._sequence_steps[target],
            self._sequence_steps[row],
        )
        self._refresh_sequence_step_list()
        self.sequence_step_list.setCurrentRow(target)

    def _delete_sequence_step(self) -> None:
        row = self.sequence_step_list.currentRow()
        if 0 <= row < len(self._sequence_steps):
            del self._sequence_steps[row]
            self._refresh_sequence_step_list()

    def _save_sequence(self) -> None:
        name = self.sequence_name_edit.text().strip()
        if not name:
            QMessageBox.warning(self, "Program name required", "Enter a program name.")
            return
        if not self._sequence_steps:
            QMessageBox.warning(self, "No steps", "Add at least one program step.")
            return
        try:
            binding = self._follower_calibration_binding()
            sequence_metadata: dict[str, Any] = {}
            if binding is not None:
                sequence_metadata = {
                    "target_robot_id": binding[0],
                    "target_calibration_id": binding[1],
                }
            sequence = MotionSequence(
                name,
                tuple(self._sequence_steps),
                metadata=sequence_metadata,
            )
            path = self._get_sequence_library().save(sequence)
            self._log(f"Saved program {name!r} to {path}.")
            self._refresh_sequence_list()
            self.sequence_combo.setCurrentText(name)
        except Exception as exc:
            self._on_error(f"Save program: {exc}")

    def _load_sequence(self) -> None:
        name = self.sequence_combo.currentText().strip()
        if not name:
            return
        try:
            sequence = self._get_sequence_library().require(name)
            self._sequence_steps = list(sequence.steps)
            self.sequence_name_edit.setText(sequence.name)
            self._refresh_sequence_step_list()
            self._log(f"Loaded program {name!r}.")
        except Exception as exc:
            self._on_error(f"Load program: {exc}")

    def _delete_sequence(self) -> None:
        name = self.sequence_combo.currentText().strip()
        if not name:
            return
        try:
            self._get_sequence_library().delete(name)
            self._log(f"Deleted program {name!r}.")
            self._refresh_sequence_list()
        except Exception as exc:
            self._on_error(f"Delete program: {exc}")

    def _run_sequence(self, *, step_only: bool) -> None:
        if not self._sequence_steps:
            return
        try:
            name = self.sequence_name_edit.text().strip() or "unsaved_sequence"
            sequence = MotionSequence(name, tuple(self._sequence_steps))
            row = self.sequence_step_list.currentRow()
            start_index = row if step_only and row >= 0 else 0
            stop_index = start_index + 1 if step_only else None
            self.sequence_run_requested.emit(
                {
                    "sequence": sequence,
                    "repeat": 1 if step_only else self.sequence_repeat_spin.value(),
                    "speed_scale": self.sequence_speed_spin.value(),
                    "gripper_speed_multiplier": self._gripper_speed_multiplier,
                    "start_index": start_index,
                    "stop_index": stop_index,
                }
            )
            self.sequence_status.setText(
                f"Running {'step ' + str(start_index + 1) if step_only else sequence.name}…"
            )
        except Exception as exc:
            self._on_error(f"Run program: {exc}")

    def _toggle_sequence_pause(self) -> None:
        if self._sequence_paused:
            self.sequence_resume_requested.emit()
        else:
            self.sequence_pause_requested.emit()

    def _on_sequence_progress(self, payload: object) -> None:
        values = dict(payload)  # type: ignore[arg-type]
        if values.get("type") == "sequence_control":
            status = str(values.get("status", ""))
            self._sequence_paused = status == "paused"
            self.pause_sequence_button.setText(
                "Resume sequence" if self._sequence_paused else "Pause after current step"
            )
            labels = {
                "paused": "Program paused",
                "running": "Program running",
                "completed": "Program complete",
                "failed": "Program stopped with an error",
            }
            self.sequence_status.setText(labels.get(status, f"Program {status}"))
            return
        if values.get("type") == "teleop":
            if self._teleop_active:
                self.teleop_status.setText(
                    f"Live teleop {float(values.get('frequency_hz', 0.0)):.0f} Hz — "
                    f"{int(values.get('samples', 0))} samples; follower cycle "
                    f"{float(values.get('processing_ms', 0.0)):.0f} ms; queued age "
                    f"{float(values.get('sample_age_ms', 0.0)):.0f} ms; "
                    f"{int(values.get('limited_samples', 0))} samples smoothed; "
                    + (
                        "gripper holding at contact. Open the leader gripper to release."
                        if values.get("gripper_contact_latched")
                        else "gripper tracking."
                    )
                )
            return
        if values.get("type") != "sequence":
            return
        index = int(values.get("index", -1))
        status = str(values.get("status", ""))
        if 0 <= index < self.sequence_step_list.count():
            self.sequence_step_list.setCurrentRow(index)
        self.sequence_status.setText(
            f"Step {index + 1}: {values.get('kind', 'unknown')} — {status}"
        )
