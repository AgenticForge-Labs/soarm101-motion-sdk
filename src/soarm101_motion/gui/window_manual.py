"""Manual, joint, Cartesian, gripper and coordination controls for :class:`MainWindow` (behaviour-preserving mixin)."""

from __future__ import annotations

from math import degrees

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QLayout,
    QMenu,
    QWidgetAction,
    QPushButton,
    QToolButton,
    QScrollArea,
    QSlider,
    QSizePolicy,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.calibration import default_calibration_path
from soarm101_motion.constants import (
    ARM_JOINTS,
    JOINT_LIMITS,
)
from soarm101_motion.gui.teleop_rate import (
    GRIPPER_SPEED_PRESETS,
)
from soarm101_motion.poses import HOME_POSE_NAME, REST_POSE_NAME


class ManualControlMixin:
    def _build_control_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setSizeConstraint(QLayout.SizeConstraint.SetMinimumSize)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(9)
        layout.addWidget(self._build_named_pose_controls())

        self.manual_mode_tabs = QTabWidget()
        self.manual_mode_tabs.addTab(self._build_joint_tab(), "Joint / angular")
        self.manual_mode_tabs.addTab(self._build_cartesian_tab(), "Cartesian")
        self.manual_mode_tabs.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        self.manual_mode_tabs.currentChanged.connect(self._resize_manual_mode)
        self._resize_manual_mode()
        layout.addWidget(self.manual_mode_tabs)

        tools = QHBoxLayout()
        tools.addWidget(self.joint_motion_panel, 1)
        tools.addWidget(self._build_gripper_panel(), 2)
        layout.addLayout(tools)
        layout.addStretch(1)
        self.manual_mode_tabs.currentChanged.connect(
            lambda index: self.joint_motion_panel.setVisible(index == 0)
        )
        self.manual_arm_panel = self.robot_sidebar
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(page)
        return scroll

    def _resize_manual_mode(self, _index: int = 0) -> None:
        page = self.manual_mode_tabs.currentWidget()
        for widget in (page, *page.findChildren(QWidget)):
            widget.ensurePolished()
        page.layout().invalidate()
        self.manual_mode_tabs.setFixedHeight(
            page.sizeHint().height() + self.manual_mode_tabs.tabBar().sizeHint().height() + 8
        )

    def _build_coordination_panel(self) -> QGroupBox:
        box = QGroupBox("Leader / follower coordination")
        grid = QGridLayout(box)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        leader_status = QLabel("Leader: disconnected")
        leader_status.setStyleSheet("font-weight: 700;")
        relation_status = QLabel("Pose relationship: unavailable")
        relation_status.setWordWrap(True)
        self._coordination_leader_labels.append(leader_status)
        self._coordination_relation_labels.append(relation_status)
        grid.addWidget(leader_status, 0, 0)
        grid.addWidget(relation_status, 0, 1)

        park = QPushButton("Park leader here")
        park.clicked.connect(self._toggle_leader_park)
        move_leader = QPushButton("Move leader → follower pose")
        move_leader.setToolTip(
            "Guarded joint move: the leader moves to the follower's fresh measured pose."
        )
        move_leader.clicked.connect(self._move_leader_to_follower)
        move_follower = QPushButton("Move follower → leader pose")
        move_follower.setToolTip(
            "Guarded joint move: the follower moves to the leader's fresh measured pose."
        )
        move_follower.clicked.connect(self._move_follower_to_leader)
        relink = QPushButton("Relink here — no motion")
        relink.setToolTip(
            "Start relative teleoperation using both arms' current poses as the new reference."
        )
        relink.clicked.connect(self._relink_here)

        self._coordination_park_buttons.append(park)
        self._coordination_move_leader_buttons.append(move_leader)
        self._coordination_move_follower_buttons.append(move_follower)
        self._coordination_relink_buttons.append(relink)

        grid.addWidget(park, 1, 0)
        grid.addWidget(relink, 1, 1)
        grid.addWidget(move_leader, 2, 0)
        grid.addWidget(move_follower, 2, 1)

        include_gripper = QCheckBox("Include gripper when matching poses")
        include_gripper.setChecked(self._sync_include_gripper)
        include_gripper.toggled.connect(
            lambda checked, source=include_gripper: self._set_sync_include_gripper(
                checked, source
            )
        )
        self._coordination_gripper_checks.append(include_gripper)
        grid.addWidget(include_gripper, 3, 0)

        hint = QLabel(
            "Park holds the leader. Match moves one arm. Relink keeps both poses and "
            "restarts relative control without an alignment move."
        )
        hint.setWordWrap(True)
        grid.addWidget(hint, 3, 1)
        return box

    def _build_named_pose_controls(self) -> QWidget:
        box = QWidget()
        grid = QGridLayout(box)
        self.home_status = QLabel("Home: not saved")
        self.rest_status = QLabel("Rest: not saved")
        self.save_home_button = QPushButton("Save current as Home")
        self.save_home_button.setToolTip(
            "Capture the follower's fresh measured pose, including during live teleoperation."
        )
        self.go_home_button = QPushButton("Go Home")
        self.save_rest_button = QPushButton("Save current as Rest")
        self.save_rest_button.setToolTip(
            "Capture the follower's fresh measured pose, including during live teleoperation."
        )
        self.go_rest_button = QPushButton("Go Rest")
        self.sleep_status = QLabel("Sleep: calibrated fold + gripper close")
        self.go_sleep_button = QPushButton("Go Sleep")
        self.go_sleep_button.setToolTip(
            "Fold to the calibrated Sleep posture, then close the stock gripper "
            "1 degree inside its calibrated closed stop."
        )
        self.save_home_button.clicked.connect(
            lambda _checked=False: self._save_named_pose(HOME_POSE_NAME)
        )
        self.go_home_button.clicked.connect(
            lambda _checked=False: self._go_named_pose(HOME_POSE_NAME)
        )
        self.save_rest_button.clicked.connect(
            lambda _checked=False: self._save_named_pose(REST_POSE_NAME)
        )
        self.go_rest_button.clicked.connect(
            lambda _checked=False: self._go_named_pose(REST_POSE_NAME)
        )
        self.go_sleep_button.clicked.connect(
            lambda _checked=False: self._go_sleep()
        )
        # Keep the guarded buttons themselves in the menu so enabled-state
        # updates and calibration checks still use the existing controls.
        menu = QMenu(box)
        for button in (self.save_home_button, self.save_rest_button):
            action = QWidgetAction(menu)
            action.setDefaultWidget(button)
            menu.addAction(action)
            button.clicked.connect(menu.close)
        save = QToolButton()
        save.setText("Save current as…")
        save.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        save.setMenu(menu)
        for column, control in enumerate((self.go_home_button, self.go_rest_button,
                                          self.go_sleep_button, save)):
            grid.addWidget(control, 0, column)
        grid.setColumnStretch(4, 1)
        for status in (self.home_status, self.rest_status, self.sleep_status):
            status.setParent(box)
            status.hide()
        self.go_sleep_button.setToolTip(self.sleep_status.text())
        grid.setContentsMargins(0, 0, 0, 0)
        for button in (self.go_home_button, self.go_rest_button, self.go_sleep_button):
            button.setStyleSheet("QPushButton { min-height: 20px; padding: 3px 10px; }")
        return box

    def _build_leader_connection(self) -> QWidget:
        leader = QGroupBox("Leader — the arm you move by hand")
        grid = QGridLayout(leader)
        stored = self._workstation_profile.leader

        self.leader_simulation_check = QCheckBox("Simulation")
        self.leader_simulation_check.setChecked(self.simulation_check.isChecked())
        self.leader_simulation_check.toggled.connect(
            lambda _checked: self._update_enabled_state()
        )
        grid.addWidget(self.leader_simulation_check, 0, 0)

        grid.addWidget(QLabel("Port"), 0, 1)
        self.leader_port_combo = QComboBox()
        self.leader_port_combo.setEditable(True)
        self.leader_port_combo.currentTextChanged.connect(lambda _: self._refresh_device_hints())
        if stored.port:
            self.leader_port_combo.addItem(stored.port)
            self.leader_port_combo.setCurrentText(stored.port)
        grid.addWidget(self.leader_port_combo, 0, 2)

        self.leader_refresh_button = QPushButton("Refresh ports")
        self.leader_refresh_button.clicked.connect(self._refresh_leader_ports)
        grid.addWidget(self.leader_refresh_button, 0, 3)
        grid.addWidget(
            self._help_button(
                "Leader connection",
                "The leader is normally back-drivable with torque off. Park deliberately "
                "only when you want it to hold a pose. Starting or relinking teleoperation "
                "releases it again. The selected port, robot ID, and calibration-file path "
                "are saved after a successful connection.",
            ),
            0,
            4,
        )

        grid.addWidget(QLabel("Calibration profile"), 1, 0, 1, 2)
        self.leader_robot_id_edit = QLineEdit(stored.robot_id or "so101-leader")
        self.leader_robot_id_edit.setToolTip(
            "Robot/calibration ID. Calibration file: "
            f"{stored.calibration or default_calibration_path(stored.robot_id)}"
        )
        grid.addWidget(self.leader_robot_id_edit, 1, 2)

        self.leader_connect_button = QPushButton("Connect leader")
        self.leader_connect_button.clicked.connect(self._toggle_leader_connection)
        grid.addWidget(self.leader_connect_button, 1, 3, 1, 2)

        self.leader_session_status = QLabel("Disconnected")
        self.leader_session_status.setWordWrap(True)
        grid.addWidget(self.leader_session_status, 2, 0, 1, 2)

        self.leader_device_info = QLabel("Voltage: not measured")
        grid.addWidget(self.leader_device_info, 2, 2, 1, 3)
        return leader

    def _build_joint_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        self.edit_joint_targets_check = QCheckBox("Edit joint targets")
        self.edit_joint_targets_check.setToolTip(
            "Off: targets follow the measured follower pose. On: set target angles "
            "with the sliders or numeric boxes, then press Move."
        )
        self.edit_joint_targets_check.toggled.connect(self._on_edit_joint_targets)
        layout.addWidget(self.edit_joint_targets_check)
        box = QGroupBox("Absolute joint targets")
        grid = QGridLayout(box)
        grid.addWidget(QLabel("Joint"), 0, 0)
        grid.addWidget(QLabel("Target"), 0, 1)
        grid.addWidget(QLabel(""), 0, 2)
        grid.addWidget(QLabel("Measured"), 0, 3)

        self.joint_sliders: dict[str, QSlider] = {}
        self.joint_spins: dict[str, QDoubleSpinBox] = {}
        self.joint_actual_labels: dict[str, QLabel] = {}

        for row, name in enumerate(ARM_JOINTS, start=1):
            lower, upper = JOINT_LIMITS[name]
            lower_deg = degrees(lower)
            upper_deg = degrees(upper)
            grid.addWidget(QLabel(name.replace("_", " ").title()), row, 0)

            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(round(lower_deg * 10), round(upper_deg * 10))
            slider.setSingleStep(1)
            slider.setPageStep(10)
            slider.setMinimumWidth(180)
            spin_width = 110
            spin = self._spin(
                lower_deg,
                upper_deg,
                0.0,
                decimals=1,
                step=0.5,
                suffix="°",
            )
            actual = QLabel("—")
            actual.setMinimumWidth(75)
            spin.setFixedWidth(spin_width)

            slider.valueChanged.connect(
                lambda value, control=spin: self._sync_slider_to_spin(value, control)
            )
            spin.valueChanged.connect(
                lambda value, control=slider: self._sync_spin_to_slider(value, control)
            )
            slider.valueChanged.connect(lambda _value, joint=name: self._submit_live_manual_target(joint))
            spin.valueChanged.connect(lambda _value, joint=name: self._submit_live_manual_target(joint))

            self.joint_sliders[name] = slider
            self.joint_spins[name] = spin
            self.joint_actual_labels[name] = actual
            grid.addWidget(spin, row, 1)
            grid.addWidget(slider, row, 2)
            grid.addWidget(actual, row, 3)

        grid.setColumnStretch(2, 1)
        layout.addWidget(box)

        motion = QGroupBox("Joint motion")
        form = QFormLayout(motion)
        self.joint_speed_preset = QComboBox()
        for label, key in (("Slow · 10°/s · 100°/s²", "slow"),
                           ("Medium · 50°/s · 500°/s²", "medium"),
                           ("Fast · 100°/s · 1000°/s²", "fast"),
                           ("Custom", "custom")):
            self.joint_speed_preset.addItem(label, key)
        self.joint_speed_preset.setCurrentIndex(0)
        self.joint_speed = self._spin(0.5, 100.0, 10.0, decimals=1, step=1.0, suffix=" °/s")
        self.joint_acceleration = self._spin(
            1.0, 1000.0, 100.0, decimals=1, step=5.0, suffix=" °/s²"
        )
        self.joint_speed_preset.currentIndexChanged.connect(self._on_joint_speed_preset)
        self.joint_speed.valueChanged.connect(self._mark_joint_rate_custom)
        self.joint_acceleration.valueChanged.connect(self._mark_joint_rate_custom)
        form.addRow("Rate preset", self.joint_speed_preset)
        form.addRow("Speed", self.joint_speed)
        form.addRow("Acceleration", self.joint_acceleration)
        self.live_manual_check = QCheckBox("Live Manual · stream targets while editing")
        self.live_manual_check.setToolTip(
            "Off by default. Requires a connected, ready follower already holding torque. "
            "Slider and numeric edits replace the single pending target. Disable or STOP to HOLD."
        )
        self.live_manual_check.toggled.connect(self._toggle_live_manual)
        form.addRow(self.live_manual_check)
        self.move_joints_button = QPushButton("Move to joint targets")
        self.move_joints_button.clicked.connect(self._move_joints)
        form.addRow(self.move_joints_button)
        self.joint_speed.setMaximumWidth(150)
        self.joint_acceleration.setMaximumWidth(150)
        self.joint_motion_panel = motion
        layout.addStretch(1)
        return page

    def _on_joint_speed_preset(self, _index: int) -> None:
        preset = self.joint_speed_preset.currentData()
        values = {"slow": (10.0, 100.0), "medium": (50.0, 500.0),
                  "fast": (100.0, 1000.0)}
        if preset not in values:
            return
        speed, acceleration = values[preset]
        if speed > self.joint_speed.maximum() or acceleration > self.joint_acceleration.maximum():
            self.joint_speed_preset.blockSignals(True)
            self.joint_speed_preset.setCurrentIndex(self.joint_speed_preset.findData("custom"))
            self.joint_speed_preset.blockSignals(False)
            self._log("Selected rate preset exceeds this session's configured limits.")
            return
        self.joint_speed.blockSignals(True)
        self.joint_acceleration.blockSignals(True)
        self.joint_speed.setValue(speed)
        self.joint_acceleration.setValue(acceleration)
        self.joint_speed.blockSignals(False)
        self.joint_acceleration.blockSignals(False)

    def _mark_joint_rate_custom(self, _value: float) -> None:
        if self.joint_speed_preset.currentData() != "custom":
            self.joint_speed_preset.blockSignals(True)
            self.joint_speed_preset.setCurrentIndex(
                self.joint_speed_preset.findData("custom")
            )
            self.joint_speed_preset.blockSignals(False)

    def _toggle_live_manual(self, enabled: bool) -> None:
        if enabled:
            if not self._connected or not self._torque_enabled or self._busy:
                self.live_manual_check.blockSignals(True)
                self.live_manual_check.setChecked(False)
                self.live_manual_check.blockSignals(False)
                self._log("Live Manual requires a connected, ready follower holding torque with no active motion.")
                return
            self._live_manual_active = True
            self._live_manual_session_id += 1
            self._live_manual_idle_targets = {
                name: self.joint_spins[name].value() for name in ARM_JOINTS
            }
            self._joint_targets_refresh_pending = False
            self._live_manual_heartbeat_timer.start()
            self.edit_joint_targets_check.setChecked(True)
            self.live_manual_start_requested.emit({
                "session_id": self._live_manual_session_id,
                "speed_deg_s": self.joint_speed.value(),
                "acceleration_deg_s2": self.joint_acceleration.value(),
                "gripper_speed_multiplier": self._gripper_speed_multiplier,
            })
            self.move_joints_button.setEnabled(False)
        else:
            if self._live_manual_active:
                self._live_manual_active = False
                self._live_manual_ready_state = False
                self._live_manual_heartbeat_timer.stop()
                self.live_manual_stop_requested.emit(self._live_manual_session_id)
                self._joint_targets_refresh_pending = True
            self._update_enabled_state()

    def _request_stop(self) -> None:
        if self._live_manual_active:
            self.live_manual_check.setChecked(False)
        self.stop_requested.emit()

    def _submit_live_manual_target(self, field: str | None = None) -> None:
        if self._live_manual_active and self._live_manual_ready_state:
            payload: dict[str, float] = {"session_id": float(self._live_manual_session_id)}
            if field in ARM_JOINTS:
                payload[field] = self.joint_spins[field].value()
            elif field == "gripper":
                payload["gripper"] = self.gripper_spin.value()
            else:
                return
            self._worker.publish_live_manual_target(payload)

    def _on_edit_joint_targets(self, editing: bool) -> None:
        if self._live_manual_active and not editing:
            self.edit_joint_targets_check.blockSignals(True)
            self.edit_joint_targets_check.setChecked(True)
            self.edit_joint_targets_check.blockSignals(False)
            return
        if not editing:
            self._load_current_targets()
        self._update_enabled_state()

    @staticmethod
    def _sync_slider_to_spin(value: int, spin: QDoubleSpinBox) -> None:
        spin.blockSignals(True)
        spin.setValue(value / 10.0)
        spin.blockSignals(False)

    @staticmethod
    def _sync_spin_to_slider(value: float, slider: QSlider) -> None:
        slider.blockSignals(True)
        slider.setValue(round(value * 10.0))
        slider.blockSignals(False)

    def _build_cartesian_tab(self) -> QWidget:
        page = QWidget()
        outer = QHBoxLayout(page)

        controls = QWidget()
        layout = QVBoxLayout(controls)
        outer.addWidget(controls, 3)

        current_box = QGroupBox("Measured TCP in robot world/base frame")
        current_grid = QGridLayout(current_box)
        self.pose_value_labels: list[QLabel] = []
        for column, label in enumerate(("X mm", "Y mm", "Z mm", "Roll °", "Pitch °", "Yaw °")):
            current_grid.addWidget(QLabel(label), 0, column)
            value = QLabel("—")
            value.setAlignment(Qt.AlignmentFlag.AlignCenter)
            value.setMinimumWidth(74)
            self.pose_value_labels.append(value)
            current_grid.addWidget(value, 1, column)
        layout.addWidget(current_box)

        absolute_box = QGroupBox("Absolute world pose — guarded linear move")
        absolute_grid = QGridLayout(absolute_box)
        self.absolute_spins: list[QDoubleSpinBox] = []
        absolute_specs = (
            ("X", -600.0, 600.0, " mm"),
            ("Y", -600.0, 600.0, " mm"),
            ("Z", -100.0, 600.0, " mm"),
            ("Roll", -180.0, 180.0, "°"),
            ("Pitch", -180.0, 180.0, "°"),
            ("Yaw", -180.0, 180.0, "°"),
        )
        for column, (label, minimum, maximum, suffix) in enumerate(absolute_specs):
            absolute_grid.addWidget(QLabel(label), 0, column)
            spin = self._spin(minimum, maximum, 0.0, decimals=2, step=1.0, suffix=suffix)
            self.absolute_spins.append(spin)
            absolute_grid.addWidget(spin, 1, column)

        self.use_current_pose_button = QPushButton("Use measured pose")
        self.use_current_pose_button.clicked.connect(self._load_current_pose)
        absolute_grid.addWidget(self.use_current_pose_button, 2, 0, 1, 2)
        self.absolute_move_button = QPushButton("Move linear to world pose")
        self.absolute_move_button.clicked.connect(self._move_absolute_pose)
        absolute_grid.addWidget(self.absolute_move_button, 2, 2, 1, 4)
        layout.addWidget(absolute_box)

        jog_box = QGroupBox("Relative linear jog")
        jog_grid = QGridLayout(jog_box)
        jog_grid.addWidget(QLabel("Frame"), 0, 0)
        self.frame_combo = QComboBox()
        self.frame_combo.addItem("World / base", "world")
        self.frame_combo.addItem("Tool / TCP", "tool")
        jog_grid.addWidget(self.frame_combo, 0, 1)

        jog_grid.addWidget(QLabel("Orientation"), 0, 2)
        self.orientation_combo = QComboBox()
        self.orientation_combo.addItem("5-axis compatible", "compatible")
        self.orientation_combo.addItem("Position only", "position_only")
        self.orientation_combo.addItem("Exact when reachable", "exact")
        jog_grid.addWidget(self.orientation_combo, 0, 3)

        jog_grid.addWidget(QLabel("Linear step"), 1, 0)
        self.linear_step = self._spin(0.1, 50.0, 2.0, decimals=1, step=0.5, suffix=" mm")
        jog_grid.addWidget(self.linear_step, 1, 1)
        jog_grid.addWidget(QLabel("Angular step"), 1, 2)
        self.angular_step = self._spin(0.1, 30.0, 2.0, decimals=1, step=1.0, suffix="°")
        jog_grid.addWidget(self.angular_step, 1, 3)

        jog_grid.addWidget(QLabel("Linear speed"), 2, 0)
        self.linear_speed = self._spin(0.5, 60.0, 10.0, decimals=1, step=1.0, suffix=" mm/s")
        jog_grid.addWidget(self.linear_speed, 2, 1)
        jog_grid.addWidget(QLabel("Linear acceleration"), 2, 2)
        self.linear_acceleration = self._spin(
            1.0, 200.0, 40.0, decimals=1, step=5.0, suffix=" mm/s²"
        )
        jog_grid.addWidget(self.linear_acceleration, 2, 3)

        axes = (("X", 0), ("Y", 1), ("Z", 2), ("Roll", 3), ("Pitch", 4), ("Yaw", 5))
        self.jog_buttons: list[QPushButton] = []
        for index, (label, axis) in enumerate(axes):
            row = 3 + index // 3
            column = (index % 3) * 2
            minus = QPushButton(f"{label} −")
            plus = QPushButton(f"{label} +")
            minus.clicked.connect(lambda _=False, item=axis: self._jog(item, -1.0))
            plus.clicked.connect(lambda _=False, item=axis: self._jog(item, 1.0))
            self.jog_buttons.extend((minus, plus))
            jog_grid.addWidget(minus, row, column)
            jog_grid.addWidget(plus, row, column + 1)

        help_label = QLabel(
            "Each click is a guarded Cartesian path. Repeated clicks are queued and run "
            "sequentially; STOP / HOLD cancels the active move and clears the queue. "
            "Tool-frame XYZ follows the current gripper axes."
        )
        help_label.setWordWrap(True)
        jog_grid.addWidget(help_label, 5, 0, 1, 6)

        self.jog_queue_label = QLabel("Jog queue: idle")
        self.jog_queue_label.setStyleSheet("font-weight: 600;")
        jog_grid.addWidget(self.jog_queue_label, 6, 0, 1, 2)
        self.cartesian_diag_label = QLabel(
            "Jog diagnostics: requested and achieved TCP will appear here."
        )
        self.cartesian_diag_label.setWordWrap(True)
        jog_grid.addWidget(self.cartesian_diag_label, 6, 2, 1, 4)
        layout.addWidget(jog_box)
        layout.addStretch(1)

        return page

    def _build_gripper_panel(self) -> QGroupBox:
        box = QGroupBox("Gripper — tool control")
        grid = QGridLayout(box)

        self.gripper_slider = QSlider(Qt.Orientation.Horizontal)
        self.gripper_slider.setRange(0, 1000)
        self.gripper_slider.setValue(1000)
        self.gripper_spin = self._spin(0.0, 1.0, 1.0, decimals=3, step=0.05)
        self.gripper_slider.valueChanged.connect(
            lambda value: self._set_gripper_spin(value / 1000.0)
        )
        self.gripper_spin.valueChanged.connect(
            lambda value: self._set_gripper_slider(value)
        )
        self.gripper_slider.valueChanged.connect(lambda _value: self._submit_live_manual_target("gripper"))
        self.gripper_spin.valueChanged.connect(lambda _value: self._submit_live_manual_target("gripper"))
        target_label = QLabel("Target")
        target_label.setToolTip("0 closed · 1 open")
        grid.addWidget(target_label, 0, 0)
        grid.addWidget(self.gripper_spin, 0, 1)
        grid.addWidget(self.gripper_slider, 0, 2)
        self.gripper_spin.setMaximumWidth(110)
        grid.setColumnStretch(2, 1)

        grid.addWidget(QLabel("Speed"), 1, 0)
        self.manual_gripper_speed_combo = self._new_gripper_speed_combo()
        grid.addWidget(self.manual_gripper_speed_combo, 1, 1)
        self.gripper_measured = QLabel("Measured: —")
        grid.addWidget(self.gripper_measured, 1, 2)

        self.close_gripper_button = QPushButton("Close")
        self.close_gripper_button.clicked.connect(lambda: self._request_gripper(0.0))
        self.move_gripper_button = QPushButton("Move to value")
        self.move_gripper_button.clicked.connect(
            lambda: self._request_gripper(self.gripper_spin.value())
        )
        self.open_gripper_button = QPushButton("Open")
        self.open_gripper_button.clicked.connect(lambda: self._request_gripper(1.0))
        grid.addWidget(self.close_gripper_button, 2, 0)
        grid.addWidget(self.move_gripper_button, 2, 1)
        grid.addWidget(self.open_gripper_button, 2, 2)
        self._manual_gripper_buttons = (
            self.close_gripper_button, self.move_gripper_button, self.open_gripper_button
        )
        return box

    def _new_gripper_speed_combo(self) -> QComboBox:
        combo = QComboBox()
        for label, multiplier in GRIPPER_SPEED_PRESETS:
            combo.addItem(label, multiplier)
        combo.setCurrentIndex(combo.findData(self._gripper_speed_multiplier))
        combo.setToolTip("Speed relative to the original gripper motor setting. Applies to the next move.")
        combo.currentIndexChanged.connect(
            lambda _index, source=combo: self._set_gripper_speed(source)
        )
        return combo

    def _set_gripper_speed(self, source: QComboBox) -> None:
        self._gripper_speed_multiplier = float(source.currentData())
        for combo in (
            getattr(self, "manual_gripper_speed_combo", None),
            getattr(self, "teleop_gripper_speed_combo", None),
            getattr(self, "trajectory_gripper_speed_combo", None),
            getattr(self, "run_gripper_speed_combo", None),
        ):
            if combo is not None and combo is not source:
                combo.blockSignals(True)
                combo.setCurrentIndex(combo.findData(self._gripper_speed_multiplier))
                combo.blockSignals(False)

    def _request_gripper(self, position: float) -> None:
        self.gripper_requested.emit({
            "position": position,
            "gripper_speed_multiplier": self._gripper_speed_multiplier,
        })

    def _set_gripper_spin(self, value: float) -> None:
        self.gripper_spin.blockSignals(True)
        self.gripper_spin.setValue(value)
        self.gripper_spin.blockSignals(False)

    def _set_gripper_slider(self, value: float) -> None:
        self.gripper_slider.blockSignals(True)
        self.gripper_slider.setValue(round(value * 1000.0))
        self.gripper_slider.blockSignals(False)

    @staticmethod
    def _set_combo_port(combo: QComboBox, port: str) -> None:
        if combo.findText(port) < 0:
            combo.addItem(port)
        combo.setCurrentText(port)

    def _apply_joint_limits(self, limits: dict[str, object]) -> None:
        normalized: dict[str, tuple[float, float]] = {}
        for name in ARM_JOINTS:
            bounds = limits.get(name)
            if bounds is None:
                continue
            lower, upper = bounds  # type: ignore[misc]
            lower_f, upper_f = float(lower), float(upper)
            normalized[name] = (lower_f, upper_f)
            slider = self.joint_sliders[name]
            spin = self.joint_spins[name]
            slider.setRange(round(lower_f * 10), round(upper_f * 10))
            spin.setRange(lower_f, upper_f)
        if normalized:
            self._last_joint_limits = normalized

    def _set_sync_include_gripper(
        self,
        checked: bool,
        source: QCheckBox | None = None,
    ) -> None:
        self._sync_include_gripper = bool(checked)
        for checkbox in self._coordination_gripper_checks:
            if checkbox is source:
                continue
            checkbox.blockSignals(True)
            checkbox.setChecked(self._sync_include_gripper)
            checkbox.blockSignals(False)
        self._update_coordination_panels()

    def _coordination_relation_text(self) -> str:
        if not self._connected or not self._leader_connected:
            return "Pose relationship: connect both arms"
        if self._latest_state is None or self._latest_leader_state is None:
            return "Pose relationship: waiting for measurements"

        joint_delta = max(
            abs(
                float(self._latest_state["joints_deg"][name])
                - float(self._latest_leader_state["joints_deg"][name])
            )
            for name in ARM_JOINTS
        )
        follower_xyz = tuple(float(v) for v in self._latest_state["pose_mm_deg"][:3])
        leader_xyz = tuple(float(v) for v in self._latest_leader_state["pose_mm_deg"][:3])
        tcp_delta = sum(
            (follower_xyz[index] - leader_xyz[index]) ** 2 for index in range(3)
        ) ** 0.5
        gripper_delta = abs(
            float(self._latest_state["gripper"])
            - float(self._latest_leader_state["gripper"])
        )
        aligned = (
            joint_delta <= 2.0
            and tcp_delta <= 5.0
            and (not self._sync_include_gripper or gripper_delta <= 0.03)
        )
        state = "ALIGNED" if aligned else "DIFFERENT"
        gripper_note = (
            f" · gripper Δ {gripper_delta:.3f}"
            if self._sync_include_gripper
            else " · gripper ignored"
        )
        return (
            f"Pose relationship: {state} · max joint Δ {joint_delta:.1f}° "
            f"· TCP Δ {tcp_delta:.1f} mm{gripper_note}"
        )

    def _update_coordination_panels(self) -> None:
        if self._leader_connected:
            leader_text = (
                "Leader: PARKED · torque on"
                if self._leader_torque_enabled
                else "Leader: FREE · torque off"
            )
        else:
            leader_text = "Leader: disconnected"
        relation = self._coordination_relation_text()
        for label in self._coordination_leader_labels:
            label.setText(leader_text)
        for label in self._coordination_relation_labels:
            label.setText(relation)

        calibration_leader = (
            hasattr(self, "leader_allow_uncalibrated_check")
            and self.leader_allow_uncalibrated_check.isChecked()
        )
        idle_pair = (
            self._connected
            and self._leader_connected
            and self._latest_state is not None
            and self._latest_leader_state is not None
            and not self._busy
            and not self._leader_busy
            and not self._teleop_active
            and not self._teleop_starting
            and self._recording_source is None
            and self._sync_capture_pending is None
        )
        can_park = (
            self._leader_connected
            and not self._leader_busy
            and not self._teleop_active
            and not self._teleop_starting
            and self._recording_source != "leader"
            and not calibration_leader
        )
        for button in self._coordination_park_buttons:
            button.setText(
                "Release leader" if self._leader_torque_enabled else "Park leader here"
            )
            button.setEnabled(can_park)
        for button in self._coordination_move_leader_buttons:
            button.setEnabled(idle_pair and not calibration_leader)
        for button in self._coordination_move_follower_buttons:
            button.setEnabled(idle_pair and not self._follower_setup_session)
        for button in self._coordination_relink_buttons:
            button.setEnabled(
                idle_pair
                and not calibration_leader
                and not self._follower_setup_session
            )
        for checkbox in self._coordination_gripper_checks:
            checkbox.setEnabled(not self._teleop_active and not self._teleop_starting)

    def _toggle_leader_park(self) -> None:
        if not self._leader_connected:
            return
        if self._leader_torque_enabled:
            self.leader_release_requested.emit()
            self._log("Releasing leader torque; leader will be FREE for hand movement.")
        else:
            self.leader_park_requested.emit()
            self._log("Parking leader at its freshly latched measured pose.")

    def _capture_pose_for_sync(self, *, source: str, destination: str) -> None:
        if self._sync_capture_pending is not None:
            return
        self._sync_capture_pending = f"{source}_to_{destination}"
        request = {
            "kind": "sync",
            "source": source,
            "destination": destination,
        }
        if source == "leader":
            self.capture_leader_pose_requested.emit(request)
        else:
            self.capture_follower_pose_requested.emit(request)
        self._log(f"Reading fresh {source} pose before moving {destination}…")
        self._update_enabled_state()

    def _move_leader_to_follower(self) -> None:
        self._capture_pose_for_sync(source="follower", destination="leader")

    def _move_follower_to_leader(self) -> None:
        self._capture_pose_for_sync(source="leader", destination="follower")

    def _relink_here(self) -> None:
        self._begin_teleop(align_follower=False, force_relative=True)

    def _transfer_to_manual_and_park(self) -> None:
        if self._teleop_active or self._teleop_starting:
            self._teleop_starting = False
            self.teleop_stop_requested.emit()
        self.leader_stream_stop_requested.emit()
        if self._leader_connected:
            self.leader_park_requested.emit()
        self.tabs.setCurrentWidget(self.manual_page)
        self._log(
            "Transferred to Manual: follower holds its current pose and leader is parking."
        )

    def _go_sleep(self) -> None:
        self.sleep_requested.emit(
            {
                "speed_deg_s": 8.0,
                "acceleration_deg_s2": 25.0,
            }
        )

    def _move_joints(self) -> None:
        self.move_joints_requested.emit(
            {
                "joints_deg": {name: self.joint_spins[name].value() for name in ARM_JOINTS},
                "speed_deg_s": self.joint_speed.value(),
                "acceleration_deg_s2": self.joint_acceleration.value(),
            }
        )

    def _jog(self, axis: int, sign: float) -> None:
        if axis >= 3 and self.orientation_combo.currentData() == "position_only":
            self.orientation_combo.setCurrentIndex(0)
            self._log("Rotation jog switched orientation mode to 5-axis compatible.")
        translation = [0.0, 0.0, 0.0]
        rotation = [0.0, 0.0, 0.0]
        if axis < 3:
            translation[axis] = sign * self.linear_step.value()
        else:
            rotation[axis - 3] = sign * self.angular_step.value()
        self.jog_requested.emit(
            {
                "frame": self.frame_combo.currentData(),
                "translation_mm": translation,
                "rotation_rpy_deg": rotation,
                "orientation_mode": self.orientation_combo.currentData(),
                "speed_mm_s": self.linear_speed.value(),
                "acceleration_mm_s2": self.linear_acceleration.value(),
            }
        )

    def _move_absolute_pose(self) -> None:
        values = [spin.value() for spin in self.absolute_spins]
        self.absolute_pose_requested.emit(
            {
                "xyz_mm": values[:3],
                "rpy_deg": values[3:],
                "orientation_mode": self.orientation_combo.currentData(),
                "speed_mm_s": self.linear_speed.value(),
                "acceleration_mm_s2": self.linear_acceleration.value(),
            }
        )

    def _load_current_targets(self) -> None:
        state = self._latest_state
        if not state:
            return
        for name in ARM_JOINTS:
            self.joint_spins[name].setValue(float(state["joints_deg"][name]))
        if not self._joint_targets_initialized:
            self._load_current_pose()
            self.gripper_spin.setValue(float(state["gripper"]))
        self._joint_targets_initialized = True

    def _load_current_pose(self) -> None:
        state = self._latest_state
        if not state:
            return
        for spin, value in zip(self.absolute_spins, state["pose_mm_deg"], strict=True):
            spin.setValue(float(value))
