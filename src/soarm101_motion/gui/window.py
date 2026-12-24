"""PySide6 control window for the SO-ARM101."""

# Names imported here stay importable from this module (tests monkeypatch some).
# ruff: noqa: F401

from __future__ import annotations

import os
import time
from dataclasses import replace
from math import ceil, degrees, radians
from typing import Any

from PySide6.QtCore import QMetaObject, Qt, QThread, QTimer, Signal, Slot
from PySide6.QtGui import QColor, QCloseEvent, QPalette, QPixmap
from PySide6.QtWidgets import (
    QApplication,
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
    QListWidget,
    QMainWindow,
    QMenu,
    QWidgetAction,
    QMessageBox,
    QPushButton,
    QProgressBar,
    QToolButton,
    QScrollArea,
    QSlider,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from soarm101_motion.calibration import SO101Calibration, default_calibration_path
from soarm101_motion.camera import CameraSettings, discover_camera_devices
from soarm101_motion.calibration_live import (
    PROVISIONAL_MINIMUM_TRAVEL_TICKS,
    display_travel_targets,
)
from soarm101_motion.constants import (
    ALL_MOTORS,
    ARM_JOINTS,
    DEFAULT_TELEOP_STREAM_FREQUENCY_HZ,
    JOINT_LIMITS,
)
from soarm101_motion.gui.arm_status import RobotStatusPanel
from soarm101_motion.gui.setup_panel import SetupPanel
from soarm101_motion.gui.calibration_progress import CalibrationSweepPanel
from soarm101_motion.gui.camera_manager import CameraSessionManager
from soarm101_motion.gui.latest_frame import PreviewFrame
from soarm101_motion.gui.timeline import TrajectoryTimeline
from soarm101_motion.gui.worker import RobotWorker
from soarm101_motion.gui.telemetry_plot import TeleopMotionTrace
from soarm101_motion.gui.teleop_rate import (
    DEFAULT_TELEOP_TRACKING_PRESET,
    GRIPPER_SPEED_PRESETS,
    TELEOP_TRACKING_PRESETS,
)
from soarm101_motion.hardware import FeetechBackend
from soarm101_motion.poses import HOME_POSE_NAME, REST_POSE_NAME, PoseLibrary, SavedPose
from soarm101_motion.primitives import MotionPrimitive, MotionPrimitiveLibrary
from soarm101_motion.provenance import bind_target_calibration, provenance_subset
from soarm101_motion.sequences import MotionSequence, SequenceLibrary, SequenceStep
from soarm101_motion.trajectories import Trajectory, TrajectoryLibrary
from soarm101_motion.gui.session_log import record as record_session
from soarm101_motion.gui.session_log import current_path as session_log_path
from soarm101_motion.workstation import (
    ArmConnectionProfile,
    WorkstationProfile,
    WorkstationProfileStore,
)
from soarm101_motion.gui.window_cameras import CamerasMixin
from soarm101_motion.gui.window_manual import ManualControlMixin
from soarm101_motion.gui.window_poses import PosesMixin
from soarm101_motion.gui.window_sequences import SequencesMixin
from soarm101_motion.gui.window_setup import SetupConnectionMixin
from soarm101_motion.gui.window_style import StyleMixin
from soarm101_motion.gui.window_teleop import TeleopMixin
from soarm101_motion.gui.window_trajectories import TrajectoriesMixin


class MainWindow(
    CamerasMixin,
    ManualControlMixin,
    PosesMixin,
    SequencesMixin,
    SetupConnectionMixin,
    StyleMixin,
    TeleopMixin,
    TrajectoriesMixin,
    QMainWindow,
):
    connect_requested = Signal(object)
    disconnect_requested = Signal()
    enable_requested = Signal()
    relax_requested = Signal()
    stop_requested = Signal()
    move_joints_requested = Signal(object)
    live_manual_start_requested = Signal(object)
    live_manual_stop_requested = Signal(object)
    live_manual_heartbeat_requested = Signal()
    sleep_requested = Signal(object)
    jog_requested = Signal(object)
    absolute_pose_requested = Signal(object)
    gripper_requested = Signal(object)
    calibration_requested = Signal(float)
    leader_calibration_requested = Signal(float)
    leader_connect_requested = Signal(object)
    leader_disconnect_requested = Signal()
    leader_park_requested = Signal()
    leader_release_requested = Signal()
    leader_sync_requested = Signal(object)
    follower_sync_requested = Signal(object)
    move_saved_pose_requested = Signal(object)
    trajectory_play_requested = Signal(object)
    recording_start_requested = Signal(object)
    recording_stop_requested = Signal()
    leader_recording_start_requested = Signal(object)
    leader_recording_stop_requested = Signal()
    leader_stream_start_requested = Signal(float)
    leader_stream_stop_requested = Signal()
    leader_teleop_pose_requested = Signal()
    teleop_start_requested = Signal(object)
    teleop_stop_requested = Signal()
    sequence_run_requested = Signal(object)
    sequence_pause_requested = Signal()
    sequence_resume_requested = Signal()
    effort_refresh_requested = Signal()
    effort_clear_requested = Signal()
    effort_reset_peaks_requested = Signal()
    effort_configure_requested = Signal(object)
    discover_arms_requested = Signal()
    capture_follower_pose_requested = Signal(object)
    capture_leader_pose_requested = Signal(object)
    diagnostic_logging_requested = Signal(bool)

    def __init__(
        self,
        *,
        port: str | None = None,
        robot_id: str = "so101",
        simulation: bool = False,
    ) -> None:
        super().__init__()
        self.setWindowTitle("SO-ARM101 Motion Studio")
        self.resize(1480, 900)
        self.setMinimumSize(1080, 720)

        self._workstation_store = WorkstationProfileStore()
        self._workstation_load_error: str | None = None
        try:
            self._workstation_profile = self._workstation_store.load()
        except Exception as exc:
            self._workstation_profile = WorkstationProfile().validated()
            self._workstation_load_error = str(exc)
        if not self._workstation_profile.cameras:
            self._workstation_profile = self._workstation_profile.with_camera(
                "camera",
                CameraSettings(),
            )
        if port is None and not simulation and self._workstation_profile.follower.port:
            port = self._workstation_profile.follower.port
            robot_id = self._workstation_profile.follower.robot_id

        self._connected = False
        self._live_manual_active = False
        self._live_manual_ready_state = False
        self._live_manual_idle_targets: dict[str, float] | None = None
        self._live_manual_session_id = 0
        self._follower_setup_session = False
        self._torque_enabled = False
        self._busy = False
        self._latest_state: dict[str, Any] | None = None
        self._joint_targets_initialized = False
        self._joint_targets_refresh_pending = False
        self._last_joint_limits: dict[str, tuple[float, float]] | None = None
        self._leader_connected = False
        self._leader_torque_enabled = False
        self._teleop_error: str | None = None
        self._teleop_fault_details: dict[str, Any] | None = None
        self._teleop_alignment_note: str | None = None
        self._follower_connecting = False
        self._leader_connecting = False
        self._discovered_arms: dict[str, dict[str, Any]] = {}
        self._leader_busy = False
        self._latest_leader_state: dict[str, Any] | None = None
        self._active_calibration_target: str | None = None
        self._calibration_cancelling = False
        self._pose_library_cache: tuple[str, PoseLibrary] | None = None
        self._trajectory_library_cache: tuple[str, TrajectoryLibrary] | None = None
        self._active_trajectory: Trajectory | None = None
        self._recording_source: str | None = None
        self._pending_recording_name: str | None = None
        self._teleop_active = False
        self._teleop_starting = False
        self._latest_teleop_leader_joints_deg: dict[str, float] | None = None
        self._banner_notice: tuple[str, str] | None = None
        self._gripper_speed_multiplier = 2.0
        self._sequence_library_cache: tuple[str, SequenceLibrary] | None = None
        self._primitive_library_cache: tuple[str, MotionPrimitiveLibrary] | None = None
        self._sequence_steps: list[SequenceStep] = []
        self._sequence_paused = False
        self._latest_effort_status: dict[str, Any] = {"supported": False}
        self._effort_controls_initialized = False
        self._cartesian_jog_active = False
        self._cartesian_jog_queued = 0
        self._follower_status_panels: list[RobotStatusPanel] = []
        self._coordination_leader_labels: list[QLabel] = []
        self._coordination_relation_labels: list[QLabel] = []
        self._coordination_park_buttons: list[QPushButton] = []
        self._coordination_move_leader_buttons: list[QPushButton] = []
        self._coordination_move_follower_buttons: list[QPushButton] = []
        self._coordination_relink_buttons: list[QPushButton] = []
        self._coordination_gripper_checks: list[QCheckBox] = []
        self._sync_include_gripper = True
        self._sync_capture_pending: str | None = None
        self._camera_settings = self._workstation_profile.camera()
        self._camera_connected = False
        self._camera_status_by_name: dict[str, dict[str, object]] = {}
        self._camera_latest_images: dict[str, object] = {}
        self._loaded_camera_name = self._workstation_profile.selected_camera or "camera"

        self._thread = QThread(self)
        self._worker = RobotWorker()
        self._worker.moveToThread(self._thread)
        self._thread.started.connect(self._worker.start)
        self._thread.finished.connect(self._worker.deleteLater)

        self.connect_requested.connect(self._worker.connect_robot)
        self.disconnect_requested.connect(self._worker.disconnect_robot)
        self.enable_requested.connect(self._worker.enable)
        self.relax_requested.connect(self._worker.relax)
        self.stop_requested.connect(self._worker.stop)
        self.move_joints_requested.connect(self._worker.move_joints)
        self.live_manual_start_requested.connect(self._worker.start_live_manual)
        self.live_manual_stop_requested.connect(self._worker.stop_live_manual)
        self.live_manual_heartbeat_requested.connect(self._worker.live_manual_heartbeat)
        self._live_manual_heartbeat_timer = QTimer(self)
        self._live_manual_heartbeat_timer.setInterval(500)
        self._live_manual_heartbeat_timer.timeout.connect(
            lambda: self._worker.live_manual_heartbeat({
                "session_id": self._live_manual_session_id,
                "timestamp": time.monotonic(),
            })
        )
        self.sleep_requested.connect(self._worker.move_sleep)
        self.jog_requested.connect(self._worker.jog_cartesian)
        self.absolute_pose_requested.connect(self._worker.move_absolute_pose)
        self.gripper_requested.connect(self._worker.move_gripper)
        self.calibration_requested.connect(self._worker.run_calibration)
        self.diagnostic_logging_requested.connect(self._worker.set_detailed_logging)
        self.move_saved_pose_requested.connect(self._worker.move_saved_pose)
        self.trajectory_play_requested.connect(self._worker.play_trajectory)
        self.recording_start_requested.connect(self._worker.start_recording)
        self.recording_stop_requested.connect(self._worker.stop_recording)
        self.teleop_start_requested.connect(self._worker.start_teleop)
        self.teleop_stop_requested.connect(self._worker.stop_teleop)
        self.sequence_run_requested.connect(self._worker.run_sequence)
        self.sequence_pause_requested.connect(self._worker.pause_sequence)
        self.sequence_resume_requested.connect(self._worker.resume_sequence)
        self.effort_refresh_requested.connect(self._worker.refresh_effort)
        self.effort_clear_requested.connect(self._worker.clear_effort_trip)
        self.effort_reset_peaks_requested.connect(self._worker.reset_effort_peaks)
        self.effort_configure_requested.connect(self._worker.configure_effort_safety)
        self.discover_arms_requested.connect(self._worker.discover_arms)
        self.capture_follower_pose_requested.connect(self._worker.capture_measured_pose)
        self.follower_sync_requested.connect(self._worker.synchronize_pose)

        self._worker.state_changed.connect(self._on_state)
        self._worker.joint_measurements.connect(self._on_follower_joint_measurements)
        self._worker.live_measurements.connect(self._on_follower_live_measurements)
        self._worker.live_manual_ready.connect(self._on_live_manual_ready)
        self._worker.live_manual_ended.connect(self._on_live_manual_ended)
        self._worker.connected_changed.connect(self._on_connected)
        self._worker.busy_changed.connect(self._on_busy)
        self._worker.log_message.connect(self._log)
        self._worker.error_message.connect(self._on_error)
        self._worker.calibration_completed.connect(self._on_follower_calibration_completed)
        self._worker.calibration_progress.connect(self._on_follower_calibration_progress)
        self._worker.calibration_cancelled.connect(self._on_follower_calibration_cancelled)
        self._worker.recording_completed.connect(self._on_recording_completed)
        self._worker.recording_changed.connect(self._on_follower_recording_changed)
        self._worker.teleop_changed.connect(self._on_teleop_changed)
        self._worker.teleop_faulted.connect(self._on_teleop_faulted)
        self._worker.teleop_alignment_adjusted.connect(self._on_teleop_alignment_adjusted)
        self._worker.sequence_progress.connect(self._on_sequence_progress)
        self._worker.effort_changed.connect(self._on_effort_status)
        self._worker.arm_discovery_completed.connect(self._on_arm_discovery_completed)
        self._worker.measured_pose_captured.connect(self._on_measured_pose_captured)
        self._worker.jog_queue_changed.connect(self._on_jog_queue_changed)
        self._worker.cartesian_jog_diagnostic.connect(self._on_cartesian_jog_diagnostic)

        self._leader_thread = QThread(self)
        self._leader_worker = RobotWorker()
        self._leader_worker.moveToThread(self._leader_thread)
        self._leader_thread.started.connect(self._leader_worker.start)
        self._leader_thread.finished.connect(self._leader_worker.deleteLater)
        self.leader_connect_requested.connect(self._leader_worker.connect_robot)
        self.leader_disconnect_requested.connect(self._leader_worker.disconnect_robot)
        self.leader_park_requested.connect(self._leader_worker.enable)
        self.leader_release_requested.connect(self._leader_worker.relax)
        self.leader_sync_requested.connect(self._leader_worker.synchronize_pose)
        self.leader_calibration_requested.connect(self._leader_worker.run_calibration)
        self.diagnostic_logging_requested.connect(self._leader_worker.set_detailed_logging)
        self.leader_recording_start_requested.connect(self._leader_worker.start_recording)
        self.leader_recording_stop_requested.connect(self._leader_worker.stop_recording)
        self.leader_stream_start_requested.connect(self._leader_worker.start_stream_readout)
        self.leader_stream_stop_requested.connect(self._leader_worker.stop_stream_readout)
        self.leader_teleop_pose_requested.connect(self._leader_worker.read_teleop_start_pose)
        self.capture_leader_pose_requested.connect(self._leader_worker.capture_measured_pose)
        self._leader_worker.teleop_start_pose.connect(self._on_leader_teleop_start_pose)
        self._leader_worker.stream_sample.connect(self._worker.apply_teleop_sample)
        self._leader_worker.stream_sample.connect(self._on_leader_stream_sample)
        self._leader_worker.stream_readout_changed.connect(
            self._on_leader_stream_readout_changed
        )
        self._leader_worker.state_changed.connect(self._on_leader_state)
        self._leader_worker.connected_changed.connect(self._on_leader_connected)
        self._leader_worker.busy_changed.connect(self._on_leader_busy)
        self._leader_worker.calibration_completed.connect(self._on_leader_calibration_completed)
        self._leader_worker.calibration_progress.connect(self._on_leader_calibration_progress)
        self._leader_worker.calibration_cancelled.connect(self._on_leader_calibration_cancelled)
        self._leader_worker.log_message.connect(self._on_leader_log_message)
        self._leader_worker.error_message.connect(self._on_leader_error_message)
        self._leader_worker.recording_completed.connect(self._on_recording_completed)
        self._leader_worker.recording_changed.connect(self._on_leader_recording_changed)
        self._leader_worker.measured_pose_captured.connect(self._on_measured_pose_captured)

        self._build_ui(port=port, robot_id=robot_id, simulation=simulation)
        self._camera_manager = CameraSessionManager()
        self._camera_manager.frame_ready.connect(self._on_camera_frame)
        self._camera_manager.status_changed.connect(self._on_camera_status)
        self._camera_manager.error_message.connect(self._on_camera_error)
        self._camera_manager.snapshot_saved.connect(self._on_camera_snapshot_saved)
        self._camera_manager.sync(self._workstation_profile.cameras)
        self._camera_manager.start_auto()
        self._thread.start()
        self._leader_thread.start()
        self._refresh_ports()
        self._refresh_leader_ports()
        self._refresh_named_pose_status()
        self._refresh_point_list()
        self._refresh_trajectory_list()
        self._refresh_primitive_list()
        self._refresh_sequence_list()
        self._update_enabled_state()

    def _build_ui(self, *, port: str | None, robot_id: str, simulation: bool) -> None:
        self._apply_modern_style()
        root = QWidget(self)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(9)

        self.follower_connection_panel = self._build_connection_bar(port, robot_id, simulation)
        self.leader_connection_panel = self._build_leader_connection()

        self.status_banner = QWidget()
        self.status_banner.setObjectName("statusBanner")
        banner_layout = QHBoxLayout(self.status_banner)
        banner_layout.setContentsMargins(10, 5, 7, 5)
        banner_layout.setSpacing(8)

        self.alert_label = QLabel()
        self.alert_label.setTextFormat(Qt.TextFormat.PlainText)
        self.alert_label.setWordWrap(True)
        self.alert_label.setStyleSheet("font-weight: 700;")
        banner_layout.addWidget(self.alert_label, 1)

        self.alert_clear_button = QPushButton("Clear")
        self.alert_clear_button.setMaximumWidth(72)
        self.alert_clear_button.setToolTip(
            "Acknowledge the displayed notice. This does not clear robot faults, "
            "change torque state, or bypass any safety condition."
        )
        self.alert_clear_button.clicked.connect(self._clear_status_banner_notice)
        banner_layout.addWidget(self.alert_clear_button)
        layout.addWidget(self.status_banner)
        self._refresh_status_banner()

        self.robot_sidebar = self._build_persistent_robot_sidebar()
        self._follower_status_panels = [self.robot_sidebar]
        self.cartesian_view = self.robot_sidebar.view

        self.tabs = QTabWidget()
        # Build in dependency order, then display in task order.
        self.calibration_page = self._build_setup_tab()
        self.camera_page = self._build_camera_tab()
        self.manual_page = self._build_control_tab()
        self.teleop_page = self._build_teleop_tab()
        self.record_page = self._build_teach_tab()
        self.trajectory_page = self._build_trajectory_tab()
        self.run_page = self._build_run_tab()
        self.tabs.addTab(self.calibration_page, "Setup")
        self.tabs.addTab(self.camera_page, "Camera")
        self.tabs.addTab(self.manual_page, "Manual")
        self.tabs.addTab(self.teleop_page, "Teleoperation")
        self.tabs.addTab(self.record_page, "Teach / Record")
        self.tabs.addTab(self.trajectory_page, "Edit recordings")
        self.tabs.addTab(self.run_page, "Programs")
        self.log_page = QWidget()
        log_layout = QVBoxLayout(self.log_page)
        log_layout.setContentsMargins(10, 10, 10, 10)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.document().setMaximumBlockCount(2000)
        self.log.setPlaceholderText("Connection, motion, and safety messages appear here.")
        log_layout.addWidget(self.log)
        self.tabs.addTab(self.log_page, "Log")
        self.tabs.currentChanged.connect(self._on_tab_changed)

        workspace = QSplitter(Qt.Orientation.Horizontal)
        workspace.setChildrenCollapsible(False)
        workspace.addWidget(self.tabs)

        workspace.addWidget(self.robot_sidebar_container)
        workspace.setStretchFactor(0, 1)
        workspace.setStretchFactor(1, 0)
        workspace.setSizes([920, 500])
        layout.addWidget(workspace, 1)
        self.workspace_splitter = workspace

        self.walkthrough_label = QLabel()
        self.walkthrough_label.setWordWrap(True)
        self.walkthrough_label.setStyleSheet("padding: 8px; background: palette(alternate-base); color: palette(text);")
        layout.insertWidget(1, self.walkthrough_label)
        self.walkthrough_label.setVisible(self.setup_panel.guided.isChecked())
        self._refresh_walkthrough()
        self.setCentralWidget(root)
        self._style_action_buttons()
        self._refresh_sidebar_context()

    def _status_banner_base(self) -> tuple[str, str]:
        """Return the current non-dismissible operating status for the top banner."""

        state = self._latest_state or {}
        if bool(state.get("faulted")):
            reason = str(state.get("fault_message") or "unknown motor fault")
            return (f"FOLLOWER FAULT — {reason}", "error")
        if self._teleop_active:
            frequency_hz = float(
                self.teleop_rate_combo.currentData()
                or DEFAULT_TELEOP_STREAM_FREQUENCY_HZ
            ) if hasattr(self, "teleop_rate_combo") else DEFAULT_TELEOP_STREAM_FREQUENCY_HZ
            return (
                f"TELEOP LIVE — leader linked to follower · {frequency_hz:.0f} Hz · "
                "STOP / HOLD is always available.",
                "success",
            )
        if self._teleop_fault_details is not None:
            return (
                "TELEOP STOPPED — follower holding · leader/follower delinked · "
                "realign or relink to continue.",
                "warning",
            )

        moving = bool(state.get("moving")) or self._busy
        if self._connected and moving:
            return ("FOLLOWER MOVING — STOP / HOLD is always available.", "warning")
        if self._connected and self._torque_enabled:
            return ("FOLLOWER HOLDING — connected · torque enabled.", "success")
        if self._connected:
            return ("FOLLOWER READY — connected · torque off.", "neutral")
        return ("READY — connect a follower in Setup to begin.", "neutral")

    def _refresh_status_banner(self) -> None:
        if not hasattr(self, "status_banner"):
            return
        if self._banner_notice is None:
            message, level = self._status_banner_base()
            dismissible = False
        else:
            message, level = self._banner_notice
            dismissible = True

        styles = {
            "error": ("#fee2e2", "#7f1d1d", "#fecaca"),
            "warning": ("#fef3c7", "#78350f", "#fde68a"),
            "success": ("#dcfce7", "#14532d", "#bbf7d0"),
            "neutral": ("#e8edf2", "#17212f", "#cbd5e1"),
        }
        background, foreground, border = styles.get(level, styles["neutral"])
        self.status_banner.setStyleSheet(
            "QWidget#statusBanner {"
            f"background: {background}; color: {foreground}; "
            f"border: 1px solid {border}; border-radius: 9px;"
            "}"
            "QWidget#statusBanner QLabel {"
            f"color: {foreground}; background: transparent; border: none;"
            "}"
            "QWidget#statusBanner QPushButton {"
            f"color: {foreground}; background: rgba(255, 255, 255, 120); "
            f"border: 1px solid {border}; border-radius: 7px; "
            "min-height: 26px; padding: 2px 9px; font-weight: 700;"
            "}"
        )
        self.alert_label.setText(message)
        self.alert_clear_button.setVisible(dismissible)

    def _set_status_banner_notice(self, message: str, *, level: str = "error") -> None:
        self._banner_notice = (str(message), str(level))
        self._refresh_status_banner()

    def _clear_status_banner_notice(self) -> None:
        """Acknowledge only the transient notice; underlying robot state remains."""

        self._banner_notice = None
        self._refresh_status_banner()

    def _build_persistent_robot_sidebar(self) -> RobotStatusPanel:
        container = QWidget()
        container.setObjectName("robotSidebarContainer")
        container.setMinimumWidth(430)
        container.setMaximumWidth(520)
        layout = QVBoxLayout(container)
        layout.setContentsMargins(4, 2, 4, 4)
        layout.setSpacing(9)

        heading = QHBoxLayout()
        title = QLabel("ROBOT")
        title.setStyleSheet("font-size: 11px; font-weight: 800; color: palette(text);")
        heading.addWidget(title)
        heading.addStretch(1)
        self.sidebar_mode_label = QLabel("FOLLOWER")
        self.sidebar_mode_label.setStyleSheet(
            "font-size: 10px; font-weight: 800; padding: 3px 7px; "
            "border-radius: 8px; background: palette(alternate-base);"
        )
        heading.addWidget(self.sidebar_mode_label)
        layout.addLayout(heading)

        panel = RobotStatusPanel(
            "Follower",
            subtitle="Measured follower state · solid arm is always the follower",
            compact=False,
        )
        panel_scroll = QScrollArea()
        panel_scroll.setWidgetResizable(True)
        panel_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        panel_scroll.setWidget(panel)
        layout.addWidget(panel_scroll, 1)
        self.robot_sidebar_scroll = panel_scroll

        controls = QGroupBox("Always available")
        controls_layout = QGridLayout(controls)
        self.status_label = QLabel("Disconnected")
        self.status_label.setWordWrap(True)
        self.status_label.setStyleSheet("font-weight: 700; padding: 4px 0;")
        controls_layout.addWidget(self.status_label, 0, 0, 1, 3)

        self.sidebar_enable_button = QPushButton("Enable hold")
        self.sidebar_enable_button.setToolTip(
            "Latch the follower's measured pose, then enable torque."
        )
        self.sidebar_enable_button.clicked.connect(
            lambda _checked=False: self.enable_requested.emit()
        )
        controls_layout.addWidget(self.sidebar_enable_button, 1, 0, 1, 2)

        self.stop_button.setObjectName("stopButton")
        self.stop_button.setStyleSheet(
            "QPushButton#stopButton { font-weight: 800; min-height: 34px; "
            "border: 2px solid #b91c1c; border-radius: 9px; }"
        )
        controls_layout.addWidget(self.stop_button, 2, 0, 1, 3)

        self.sidebar_relax_button = QPushButton("Relax")
        self.sidebar_relax_button.setToolTip("Disable follower servo torque.")
        self.sidebar_relax_button.clicked.connect(
            lambda _checked=False: self.relax_requested.emit()
        )
        controls_layout.addWidget(self.sidebar_relax_button, 1, 2)

        self.pose_summary = QLabel("TCP: —")
        self.pose_summary.setWordWrap(True)
        self.pose_summary.setStyleSheet("color: palette(text);")
        controls_layout.addWidget(self.pose_summary, 3, 0, 1, 3)
        layout.addWidget(controls)

        self.robot_sidebar_container = container
        return panel

    def _refresh_walkthrough(self) -> None:
        if not hasattr(self, "walkthrough_label"):
            return
        guides = {
            "Setup": "Connect your saved arms, or choose Set up this arm for first-time calibration. Guidance can be turned off below.",
            "Camera": "Choose a named camera → select its device → start preview → capture a test picture.",
            "Manual": "Connect the follower → Enable hold → choose joint or Cartesian control → edit a target → explicitly start the move.",
            "Teleoperation": "Connect both arms → confirm their assignments → choose the mapping → explicitly align and start. Use STOP / HOLD to stop motion.",
            "Teach / Record": "Choose follower or leader → position the arm → save a named position, or start and stop a demonstration recording.",
            "Edit recordings": "Select a recording → scrub its preview → trim or adjust → save a copy. Previewing does not move the physical arm.",
            "Programs": "Add saved-position, gripper, or wait steps → review their order → explicitly run. The sidebar always shows the follower.",
            "Log": "Review connection and motion events here. Detailed recording controls are in Setup → Diagnostics / advanced.",
        }
        self.walkthrough_label.setText(guides.get(self.tabs.tabText(self.tabs.currentIndex()), guides["Log"]))

    def _on_tab_changed(self, index: int) -> None:
        if self.tabs.widget(index) is self.manual_page:
            self._resize_manual_mode()
        self._refresh_walkthrough()
        if self.tabs.widget(index) is self.log_page:
            self.tabs.setTabText(index, "Log")
        self._refresh_sidebar_context()

    def _refresh_sidebar_context(self) -> None:
        if not hasattr(self, "robot_sidebar") or not hasattr(self, "tabs"):
            return

        panel = self.robot_sidebar
        panel.set_title(
            "Follower",
            "Measured follower state · solid arm is always the follower",
        )
        panel.clear_secondary()
        page = self.tabs.currentWidget()
        panel.context_label.setVisible(page is not self.manual_page)
        panel.subtitle_label.setVisible(page is not self.manual_page)

        if page is self.calibration_page:
            self.sidebar_mode_label.setText("SETUP")
            panel.set_context(
                "Setup and calibration. The solid arm remains the follower's live "
                "measured state whenever it is connected."
            )
            return

        if page is self.camera_page:
            self.sidebar_mode_label.setText("CAMERA")
            panel.set_context(
                "Camera configuration and capture. Camera settings are shared with "
                "Teleoperation, CLI capture, and higher-level agent workflows."
            )
            return

        if page is self.manual_page:
            self.sidebar_mode_label.setText("MANUAL")
            panel.set_context(
                "Manual control. The solid arm follows measured follower joints; "
                "Cartesian targets appear on this same view."
            )
            return

        if page is self.teleop_page:
            self.sidebar_mode_label.setText("TELEOP")
            panel.set_context(
                "Teleoperation. Follower is solid; connected leader is shown as a "
                "ghost so alignment and divergence stay visible."
            )
            if self._latest_leader_state is not None:
                panel.show_secondary_state(self._latest_leader_state, label="leader")
            return

        if page is self.record_page:
            self.sidebar_mode_label.setText("TEACH")
            source = (
                str(self.teaching_source_combo.currentData())
                if hasattr(self, "teaching_source_combo")
                else "follower"
            )
            selected = (
                self.point_combo.currentText().strip()
                if hasattr(self, "point_combo")
                else ""
            )
            panel.set_context(
                f"Teach / Record · source: {source}. Follower stays solid; a selected "
                "saved position is shown as a ghost."
            )
            if selected:
                self._preview_selected_taught_point(force=True)
            elif source == "leader" and self._latest_leader_state is not None:
                panel.show_secondary_state(self._latest_leader_state, label="leader source")
            return

        if page is self.trajectory_page:
            self.sidebar_mode_label.setText("RECORDING")
            panel.set_context(
                "Recording editor. Follower stays solid; the scrubbed trajectory pose "
                "is shown as a ghost."
            )
            if self._active_trajectory is not None:
                self._update_trajectory_arm_preview(self._cursor_seconds(), force=True)
            return

        if page is self.run_page:
            self.sidebar_mode_label.setText("PROGRAM")
            panel.set_context(
                "Program preview. Follower stays solid; the selected Move destination "
                "is shown as a ghost."
            )
            self._preview_selected_program_step(force=True)
            return

        self.sidebar_mode_label.setText("LOG")
        panel.set_context(
            "Live follower status remains visible while you inspect connection, motion, "
            "and safety events."
        )

    def _build_connection_bar(
        self,
        port: str | None,
        robot_id: str,
        simulation: bool,
    ) -> QGroupBox:
        box = QGroupBox("Follower — the arm that moves")
        layout = QGridLayout(box)

        self.simulation_check = QCheckBox("Simulation")
        self.simulation_check.setChecked(simulation)
        self.simulation_check.toggled.connect(lambda _checked: self._update_enabled_state())
        layout.addWidget(self.simulation_check, 0, 0)

        layout.addWidget(QLabel("Port"), 0, 1)
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.currentTextChanged.connect(lambda _: self._refresh_device_hints())
        if port:
            self.port_combo.addItem(port)
            self.port_combo.setCurrentText(port)
        layout.addWidget(self.port_combo, 0, 2)

        self.refresh_ports_button = QPushButton("Refresh ports")
        self.refresh_ports_button.clicked.connect(self._refresh_ports)
        layout.addWidget(self.refresh_ports_button, 0, 3)
        layout.addWidget(
            self._help_button(
                "Follower connection",
                "The follower is the powered arm that executes motion. Find Arms probes "
                "candidate serial devices read-only. Connect opens the session with torque "
                "off; Enable hold latches the measured pose before enabling torque. The "
                "selected port, robot ID, and calibration-file path are saved to the local "
                "workstation profile after a successful connection.",
            ),
            0,
            4,
        )

        layout.addWidget(QLabel("Calibration profile"), 1, 0, 1, 2)
        self.robot_id_edit = QLineEdit(robot_id)
        self.robot_id_edit.setToolTip(
            "Robot/calibration ID. Calibration file: "
            f"{default_calibration_path(robot_id)}"
        )
        self.robot_id_edit.textChanged.connect(
            lambda _text: self._on_robot_id_changed()
        )
        layout.addWidget(self.robot_id_edit, 1, 2)

        self.connect_button = QPushButton("Connect follower")
        self.connect_button.clicked.connect(self._toggle_connection)
        layout.addWidget(self.connect_button, 1, 3, 1, 2)

        self.enable_button = QPushButton("Enable hold")
        self.enable_button.setToolTip("Latch current positions, then enable torque.")
        self.enable_button.clicked.connect(lambda _checked=False: self.enable_requested.emit())
        layout.addWidget(self.enable_button, 2, 0)

        self.stop_button = QPushButton("STOP / HOLD")
        self.stop_button.setStyleSheet("font-weight: 800;")
        self.stop_button.setToolTip("Software stop only. Keep physical power accessible.")
        self.stop_button.clicked.connect(lambda _checked=False: self._request_stop())

        self.relax_button = QPushButton("Relax follower")
        self.relax_button.setToolTip("Disable servo torque.")
        self.relax_button.clicked.connect(lambda _checked=False: self.relax_requested.emit())
        layout.addWidget(self.relax_button, 2, 1)

        self.find_arms_button = QPushButton("Find Arms")
        self.find_arms_button.setToolTip(
            "Probe serial devices read-only, verify SO-101 servos, and identify leader/follower by voltage."
        )
        self.find_arms_button.clicked.connect(self._find_arms)
        layout.addWidget(self.find_arms_button, 2, 2)

        self.allow_uncalibrated_check = QCheckBox(
            "Allow uncalibrated setup connection"
        )
        self.allow_uncalibrated_check.setToolTip(
            "Calibration/setup only. Torque remains off until a valid calibration exists."
        )
        layout.addWidget(self.allow_uncalibrated_check, 2, 3, 1, 2)

        self.follower_session_status = QLabel("Disconnected")
        self.follower_session_status.setWordWrap(True)
        layout.addWidget(self.follower_session_status, 3, 0, 1, 2)
        self.follower_device_info = QLabel("Voltage: not measured")
        layout.addWidget(self.follower_device_info, 3, 2, 1, 3)

        self.arm_discovery_status = QLabel("Arm discovery: not run")
        self.arm_discovery_status.setWordWrap(True)
        self.arm_discovery_status.setToolTip(
            "Find Arms identifies likely leader/follower roles from measured voltage; "
            "confirm the physical hardware before connecting."
        )
        layout.addWidget(self.arm_discovery_status, 4, 0, 1, 5)
        return box

    @staticmethod
    def _spin(
        minimum: float,
        maximum: float,
        value: float,
        *,
        decimals: int = 2,
        step: float = 1.0,
        suffix: str = "",
    ) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(minimum, maximum)
        spin.setDecimals(decimals)
        spin.setSingleStep(step)
        spin.setValue(value)
        spin.setSuffix(suffix)
        spin.setKeyboardTracking(False)
        return spin

    @Slot(bool)
    def _set_detailed_logging(self, enabled: bool) -> None:
        self.diagnostic_logging_requested.emit(enabled)
        self._log(f"Detailed motion diagnostics {'enabled' if enabled else 'disabled'}.")

    @Slot(str, object)
    def _on_camera_frame(self, name: str, frame: object) -> None:
        if isinstance(frame, PreviewFrame):
            image = frame.image
            acquired_ns = frame.acquired_ns
            capture_fps = frame.capture_fps
            superseded = frame.superseded_frames
        else:
            image = frame
            acquired_ns = time.monotonic_ns()
            capture_fps = 0.0
            superseded = 0
        if not hasattr(image, "isNull") or image.isNull():
            return
        self._camera_latest_images[name] = image
        preview = getattr(self, "camera_preview_labels", {}).get(name)
        if preview is not None:
            self._set_preview_image(preview, image)
        teleop_preview = getattr(self, "teleop_camera_previews", {}).get(name)
        if teleop_preview is not None:
            self._set_preview_image(teleop_preview, image)
        age_ms = max(0.0, (time.monotonic_ns() - acquired_ns) / 1_000_000)
        values = self._camera_status_by_name.setdefault(name, {})
        values["preview_age_ms"] = age_ms
        values["capture_fps"] = capture_fps
        values["preview_superseded"] = superseded
        self._refresh_camera_preview_card(name)

    @Slot(str, object)
    def _on_camera_status(self, name: str, status: object) -> None:
        values = {
            **self._camera_status_by_name.get(name, {}),
            **dict(status),
        }
        self._camera_status_by_name[name] = values
        self._camera_connected = self._camera_is_connected(self._camera_name())
        self._refresh_camera_display(name)
        if not bool(values.get("connected")) and not bool(values.get("recovering")):
            preview = getattr(self, "camera_preview_labels", {}).get(name)
            if preview is not None:
                preview.clear()
                preview.setText("Camera stopped")
            teleop_preview = getattr(self, "teleop_camera_previews", {}).get(name)
            if teleop_preview is not None:
                teleop_preview.clear()
                teleop_preview.setText("Camera stopped")

    @Slot(str, str)
    def _on_camera_error(self, name: str, message: str) -> None:
        self._camera_status_by_name[name] = {
            "connected": False,
            "device": self._workstation_profile.cameras.get(
                name, self._camera_settings
            ).device,
            "error": message,
        }
        self._refresh_camera_display(name)
        if hasattr(self, "log"):
            self._log(f"Camera {name}: {message}")

    @Slot(str, str)
    def _on_camera_snapshot_saved(self, name: str, path: str) -> None:
        text = f"Captured {name}: {path}"
        if hasattr(self, "camera_status") and name == self._camera_name():
            self.camera_status.setText(text)
        if hasattr(self, "teleop_camera_status") and name == self._teleop_camera_name():
            self.teleop_camera_status.setText(text)
        self._log(text)

    @Slot(object)
    def _on_live_manual_ready(self, joints: object) -> None:
        if not self._live_manual_active:
            return
        payload = dict(joints)  # type: ignore[arg-type]
        if int(payload.get("session_id", self._live_manual_session_id)) != self._live_manual_session_id:
            return
        values = dict(payload.get("joints_deg", payload))
        for name in ARM_JOINTS:
            spin, slider = self.joint_spins[name], self.joint_sliders[name]
            spin.blockSignals(True)
            slider.blockSignals(True)
            spin.setValue(float(values[name]))
            slider.setValue(round(float(values[name]) * 10.0))
            spin.blockSignals(False)
            slider.blockSignals(False)
        if "gripper" in payload:
            self._set_gripper_spin(float(payload["gripper"]))
            self._set_gripper_slider(float(payload["gripper"]))
        self._live_manual_ready_state = True
        self._update_enabled_state()

    @Slot(object)
    def _on_live_manual_ended(self, joints: object) -> None:
        payload = dict(joints) if joints else {}
        if int(payload.get("session_id", self._live_manual_session_id)) != self._live_manual_session_id:
            return
        self._live_manual_active = False
        self._live_manual_ready_state = False
        self._live_manual_heartbeat_timer.stop()
        self.live_manual_check.blockSignals(True)
        self.live_manual_check.setChecked(False)
        self.live_manual_check.blockSignals(False)
        if "joints_deg" in payload:
            measured = dict(payload.get("joints_deg") or {})
            moved = bool(payload.get("moved", True))
        else:  # compatibility for direct signal calls in UI clients/tests
            measured = payload
            moved = True
        if measured:
            self._joint_targets_refresh_pending = False
            for name in ARM_JOINTS:
                value = float(measured[name])
                if not moved and self._live_manual_idle_targets is not None:
                    value = float(self._live_manual_idle_targets[name])
                self.joint_spins[name].blockSignals(True)
                self.joint_sliders[name].blockSignals(True)
                self.joint_spins[name].setValue(value)
                self.joint_sliders[name].setValue(round(value * 10.0))
                self.joint_spins[name].blockSignals(False)
                self.joint_sliders[name].blockSignals(False)
        if "gripper" in payload:
            self._set_gripper_spin(float(payload["gripper"]))
            self._set_gripper_slider(float(payload["gripper"]))
        else:
            self._joint_targets_refresh_pending = True
        self._live_manual_idle_targets = None
        self._update_enabled_state()

    def _current_calibration_display_targets(self) -> dict[str, int]:
        target = str(self.calibration_target_combo.currentData())
        robot_id = (
            self.leader_robot_id_edit.text().strip() or "so101-leader"
            if target == "leader"
            else self.robot_id_edit.text().strip() or "so101"
        )
        return display_travel_targets(robot_id)

    @Slot(object)
    def _on_follower_calibration_progress(self, result: object) -> None:
        self._on_calibration_progress("follower", result)

    @Slot(object)
    def _on_leader_calibration_progress(self, result: object) -> None:
        self._on_calibration_progress("leader", result)

    @Slot(object)
    def _on_follower_calibration_completed(self, result: object) -> None:
        self._on_calibration_completed("follower", result)

    @Slot(object)
    def _on_leader_calibration_completed(self, result: object) -> None:
        self._on_calibration_completed("leader", result)

    @Slot()
    def _on_follower_calibration_cancelled(self) -> None:
        self._on_calibration_cancelled("follower")

    @Slot()
    def _on_leader_calibration_cancelled(self) -> None:
        self._on_calibration_cancelled("leader")

    @Slot(str)
    def _on_leader_log_message(self, message: str) -> None:
        self._log(f"Leader: {message}")

    @Slot(str)
    def _on_leader_error_message(self, message: str) -> None:
        self._on_error(f"Leader: {message}")

    @Slot(bool)
    def _on_follower_recording_changed(self, active: bool) -> None:
        self._on_recording_changed("follower", active)

    @Slot(bool)
    def _on_leader_recording_changed(self, active: bool) -> None:
        self._on_recording_changed("leader", active)

    @Slot(object)
    def _on_leader_teleop_start_pose(self, result: object) -> None:
        if not self._teleop_starting:
            return
        values = dict(result)  # type: ignore[arg-type]
        if "error" in values:
            self._teleop_starting = False
            self.teleop_button.setText("Align follower and start")
            self.teleop_status.setText(f"Could not read leader: {values['error']}")
            self._update_enabled_state()
            return
        if bool(self._teleop_start_options.get("align_follower", True)):
            self.teleop_status.setText(
                "Aligning follower with leader. Keep leader still until live following starts. "
                "STOP/HOLD or Cancel alignment stops this move."
            )
        else:
            self.teleop_status.setText(
                "Relinking current leader/follower poses with no alignment move. "
                "Keep the leader still until live following starts."
            )
        self.teleop_start_requested.emit({
            **self._teleop_start_options,
            "leader_joints_rad": values["joints_rad"],
            "leader_gripper": values["gripper"],
        })

    @Slot(object)
    def _on_teleop_alignment_adjusted(self, adjustments: object) -> None:
        values = dict(adjustments)  # type: ignore[arg-type]
        self.teleop_mode_combo.setCurrentIndex(self.teleop_mode_combo.findData("relative"))
        names = ", ".join(
            f"{str(name).replace('_', ' ')} {float(amount):.1f}°"
            for name, amount in values.items()
        )
        self._teleop_alignment_note = f"Alignment offset: {names}; relative mapping active."
        self.teleop_status.setText(
            f"Leader extends beyond the conservative motion range. Aligning with "
            f"{names} offset to a legal pose, then following in relative mode."
        )

    @Slot(object)
    def _on_teleop_faulted(self, details: object) -> None:
        values = dict(details)  # type: ignore[arg-type]
        reason = str(values.get("reason") or "teleoperation fault")
        self._teleop_error = reason
        self._teleop_fault_details = values
        self._teleop_active = False
        self._teleop_starting = False
        self.teleop_button.setText("Realign and restart")
        self.teleop_status.setStyleSheet(
            "font-weight: 800; padding: 9px; border-radius: 9px; "
            "background: #fee2e2; color: #7f1d1d;"
        )
        fault_message = self._teleop_fault_message(values)
        self.teleop_status.setText(fault_message)
        self._set_status_banner_notice(fault_message, level="error")
        self.leader_stream_stop_requested.emit()
        self._update_enabled_state()

    @Slot(object)
    def _on_jog_queue_changed(self, state: object) -> None:
        values = dict(state)  # type: ignore[arg-type]
        self._cartesian_jog_active = bool(values.get("active", False))
        self._cartesian_jog_queued = int(values.get("queued", 0))
        if hasattr(self, "jog_queue_label"):
            if self._cartesian_jog_active:
                self.jog_queue_label.setText(
                    f"Jog queue: {self._cartesian_jog_queued} waiting"
                )
            else:
                self.jog_queue_label.setText("Jog queue: idle")
        if hasattr(self, "cartesian_view"):
            self.cartesian_view.set_queue_state(
                active=self._cartesian_jog_active,
                queued=self._cartesian_jog_queued,
            )
            if not self._cartesian_jog_active:
                self.cartesian_view.clear_target()
        self._update_enabled_state()

    @Slot(object)
    def _on_cartesian_jog_diagnostic(self, diagnostic: object) -> None:
        values = dict(diagnostic)  # type: ignore[arg-type]
        phase = str(values.get("phase") or "")
        target = values.get("target")
        if phase == "planned" and isinstance(target, dict):
            xyz = tuple(float(value) for value in target.get("xyz_mm", ()))
            if len(xyz) == 3 and hasattr(self, "cartesian_view"):
                self.cartesian_view.set_target_xyz_mm(xyz)
            start = values.get("start")
            if isinstance(start, dict) and len(xyz) == 3:
                start_xyz = tuple(float(value) for value in start.get("xyz_mm", ()))
                if len(start_xyz) == 3:
                    self.cartesian_diag_label.setText(
                        "Requested TCP: "
                        f"({start_xyz[0]:.1f}, {start_xyz[1]:.1f}, {start_xyz[2]:.1f}) → "
                        f"({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm"
                    )
        elif phase == "completed":
            achieved = values.get("achieved")
            if isinstance(target, dict) and isinstance(achieved, dict):
                requested_xyz = tuple(float(value) for value in target.get("xyz_mm", ()))
                achieved_xyz = tuple(float(value) for value in achieved.get("xyz_mm", ()))
                if len(requested_xyz) == 3 and len(achieved_xyz) == 3:
                    error = sum(
                        (requested_xyz[index] - achieved_xyz[index]) ** 2
                        for index in range(3)
                    ) ** 0.5
                    self.cartesian_diag_label.setText(
                        "Achieved TCP: "
                        f"({achieved_xyz[0]:.1f}, {achieved_xyz[1]:.1f}, {achieved_xyz[2]:.1f}) mm "
                        f"· position error {error:.2f} mm"
                    )

    def _on_connected(self, connected: bool) -> None:
        self._follower_connecting = False
        self._connected = connected
        if not connected:
            self._live_manual_heartbeat_timer.stop()
            self._live_manual_active = False
            if hasattr(self, "live_manual_check"):
                self.live_manual_check.blockSignals(True)
                self.live_manual_check.setChecked(False)
                self.live_manual_check.blockSignals(False)
            self._latest_state = None
            self._follower_setup_session = False
            self._torque_enabled = False
            self._busy = False
            self._joint_targets_initialized = False
            self._joint_targets_refresh_pending = False
            self.edit_joint_targets_check.setChecked(False)
            self._latest_effort_status = {"supported": False}
            self._effort_controls_initialized = False
            for panel in self._follower_status_panels:
                panel.clear_state()
        elif self._follower_setup_session:
            self.calibration_status.setText(
                "Follower connected for calibration with torque off. Start the sweep when ready."
            )
        if connected and not self.simulation_check.isChecked():
            self._save_arm_connection_profile("follower")
        self.connect_button.setText("Disconnect follower" if connected else "Connect follower")
        self._refresh_named_pose_status()
        self._refresh_point_list()
        self._refresh_sidebar_context()
        self._refresh_status_banner()
        self._update_enabled_state()

    def _on_busy(self, busy: bool) -> None:
        if busy and not self._live_manual_active:
            # Wait for the post-motion measured state, not a cached or commanded
            # pose. This also covers recalled poses, Cartesian moves and STOP.
            self._joint_targets_refresh_pending = True
        self._busy = busy
        if self._latest_state is not None and hasattr(self, "robot_sidebar"):
            live = dict(self._latest_state)
            live["moving"] = bool(live.get("moving")) or busy
            self.robot_sidebar.update_state(live)
        if not busy:
            if self._active_calibration_target == "follower":
                self._active_calibration_target = None
                self.calibration_status.setText(
                    "Follower calibration ended without a completion result; see the log."
                )
            self._sequence_paused = False
            if hasattr(self, "pause_sequence_button"):
                self.pause_sequence_button.setText("Pause after current step")
        self._refresh_status_banner()
        self._update_enabled_state()

    @Slot(object)
    def _on_follower_joint_measurements(self, joints: object) -> None:
        measured = {name: float(value) for name, value in dict(joints).items()}
        self._on_follower_live_measurements({"joints_deg": measured})
        if self._teleop_active and hasattr(self, "teleop_motion_trace"):
            self.teleop_motion_trace.add_follower_sample(measured)

    @Slot(object)
    def _on_leader_stream_sample(self, sample: object) -> None:
        values = dict(sample)  # type: ignore[arg-type]
        joints_rad = dict(values.get("joints_rad") or {})
        if not all(name in joints_rad for name in ARM_JOINTS):
            return
        measured = {
            name: degrees(float(joints_rad[name])) for name in ARM_JOINTS
        }
        self._latest_teleop_leader_joints_deg = measured
        if hasattr(self, "teleop_motion_trace"):
            self.teleop_motion_trace.set_leader_sample(
                measured,
                timestamp=float(values.get("timestamp", time.perf_counter())),
            )

    @Slot(object)
    def _on_follower_live_measurements(self, measurements: object) -> None:
        """Refresh the follower visualization from motion-owned feedback."""

        values = dict(measurements)  # type: ignore[arg-type]
        joints = values.get("joints_deg")
        if joints is not None:
            measured = {name: float(value) for name, value in dict(joints).items()}
            values["joints_deg"] = measured
            if self._latest_state is not None:
                self._latest_state["joints_deg"] = measured
            for name in ARM_JOINTS:
                self.joint_actual_labels[name].setText(f"{measured[name]:.1f}°")
                if not self.edit_joint_targets_check.isChecked():
                    self.joint_spins[name].setValue(measured[name])

        pose_values = values.get("pose_mm_deg")
        if pose_values is not None:
            pose = tuple(float(value) for value in pose_values)
            values["pose_mm_deg"] = pose
            if self._latest_state is not None:
                self._latest_state["pose_mm_deg"] = pose
            for label, value in zip(self.pose_value_labels, pose, strict=True):
                label.setText(f"{value:.2f}")
            self.pose_summary.setText(
                f"TCP: X {pose[0]:.1f}  Y {pose[1]:.1f}  Z {pose[2]:.1f} mm"
            )

        if "gripper" in values:
            gripper = float(values["gripper"])
            values["gripper"] = gripper
            if self._latest_state is not None:
                self._latest_state["gripper"] = gripper
            self.gripper_measured.setText(f"Measured: {gripper:.3f}")

        if self._latest_state is not None and "tcp_xyz_rpy" in values:
            self._latest_state["tcp_xyz_rpy"] = tuple(
                float(value) for value in values["tcp_xyz_rpy"]
            )

        if hasattr(self, "robot_sidebar"):
            self.robot_sidebar.update_live_measurements(values)
        self._update_teach_readout()

    def _on_state(self, state: object) -> None:
        values = dict(state)  # type: ignore[arg-type]
        self._latest_state = values
        self._connected = bool(values["connected"])
        self._torque_enabled = bool(values["torque_enabled"])
        if hasattr(self, "joint_speed"):
            speed_max = max(0.01, float(values.get("stream_joint_speed_limit_deg_s", 57.0)))
            accel_max = max(0.01, float(values.get("stream_joint_acceleration_limit_deg_s2", 286.0)))
            self.joint_speed.setMinimum(min(0.5, speed_max))
            self.joint_speed.setMaximum(speed_max)
            self.joint_acceleration.setMinimum(min(1.0, accel_max))
            self.joint_acceleration.setMaximum(accel_max)
            for index, (speed, accel) in enumerate(((10.0, 100.0), (50.0, 500.0), (100.0, 1000.0))):
                model_item = self.joint_speed_preset.model().item(index)
                if model_item is not None:
                    model_item.setEnabled(speed <= speed_max and accel <= accel_max)
                    model_item.setToolTip(
                        "" if speed <= speed_max and accel <= accel_max
                        else "Exceeds this session's configured stream limits"
                    )
            selected_item = self.joint_speed_preset.model().item(
                self.joint_speed_preset.currentIndex()
            )
            if selected_item is not None and not selected_item.isEnabled():
                self.joint_speed_preset.setCurrentIndex(
                    self.joint_speed_preset.findData("custom")
                )
        if values.get("joint_limits_deg"):
            self._apply_joint_limits(dict(values["joint_limits_deg"]))
        moving = bool(values["moving"]) or self._busy
        faulted = bool(values["faulted"])

        for name in ARM_JOINTS:
            angle = float(values["joints_deg"][name])
            self.joint_actual_labels[name].setText(f"{angle:.1f}°")
        pose = tuple(float(value) for value in values["pose_mm_deg"])
        for label, value in zip(self.pose_value_labels, pose, strict=True):
            label.setText(f"{value:.2f}")
        live_sidebar_state = dict(values)
        live_sidebar_state["moving"] = moving
        for panel in self._follower_status_panels:
            panel.update_state(live_sidebar_state)
        self.pose_summary.setText(
            f"TCP: X {pose[0]:.1f}  Y {pose[1]:.1f}  Z {pose[2]:.1f} mm"
        )
        gripper = float(values["gripper"])
        self.gripper_measured.setText(f"Measured: {gripper:.3f}")

        refresh_targets = self._joint_targets_refresh_pending and not moving
        if refresh_targets or not self.edit_joint_targets_check.isChecked():
            self._load_current_targets()
        if refresh_targets:
            self._joint_targets_refresh_pending = False

        if faulted:
            status = f"FAULT: {values.get('fault_message') or 'unknown motor fault'}"
            self.status_label.setStyleSheet(
                "font-weight: 700; padding: 5px; background: #7f1d1d; color: white;"
            )
        elif moving:
            status = "Moving"
            self.status_label.setStyleSheet(
                "font-weight: 700; padding: 5px; background: #854d0e; color: white;"
            )
        elif self._torque_enabled:
            status = "Enabled / holding"
            self.status_label.setStyleSheet(
                "font-weight: 700; padding: 5px; background: #166534; color: white;"
            )
        else:
            status = "Connected / torque off"
            self.status_label.setStyleSheet("font-weight: 600; padding: 5px;")
        if values.get("simulation"):
            status += " — simulation"
        self.status_label.setText(status)
        self._refresh_status_banner()
        self._update_teach_readout()
        self._update_enabled_state()

    def _on_effort_status(self, status: object) -> None:
        values = dict(status)  # type: ignore[arg-type]
        self._latest_effort_status = values
        supported = bool(values.get("supported", False))
        if not supported:
            self.effort_status_label.setText(
                "Effort telemetry is not available for this backend (simulation included)."
            )
            for labels in self.effort_value_labels.values():
                for label in labels.values():
                    label.setText("—")
            self._update_enabled_state()
            return

        enabled = bool(values.get("enabled", True))
        if not self._effort_controls_initialized:
            self.effort_guard_check.setChecked(enabled)
            current_trip = values.get("current_trip_raw")
            load_trip = values.get("load_trip_raw")
            self.effort_current_spin.setValue(
                0 if current_trip is None else int(current_trip)
            )
            self.effort_load_spin.setValue(
                0 if load_trip is None else int(load_trip)
            )
            self.effort_consecutive_spin.setValue(
                int(values.get("consecutive_samples", 2))
            )
            self._effort_controls_initialized = True

        readings = dict(values.get("readings") or {})
        peaks = dict(values.get("peaks") or {})
        limits = dict(values.get("effective_limits") or {})
        for motor, labels in self.effort_value_labels.items():
            reading = dict(readings.get(motor) or {})
            peak = dict(peaks.get(motor) or {})
            limit = dict(limits.get(motor) or {})
            labels["current"].setText(
                "—" if "current_raw" not in reading else str(int(reading["current_raw"]))
            )
            labels["load"].setText(
                "—" if "load_raw" not in reading else str(int(reading["load_raw"]))
            )
            labels["peak_current"].setText(str(int(peak.get("current_raw", 0))))
            labels["peak_load"].setText(str(int(peak.get("abs_load_raw", 0))))
            labels["current_limit"].setText(
                "off" if limit.get("current_raw") is None else str(int(limit["current_raw"]))
            )
            labels["load_limit"].setText(
                "off" if limit.get("load_raw") is None else str(int(limit["load_raw"]))
            )

        trip = values.get("trip_message")
        if trip:
            self.effort_status_label.setText(f"LATCHED TRIP: {trip}")
            self.effort_status_label.setStyleSheet(
                "font-weight: 700; padding: 4px; background: #7f1d1d; color: white;"
            )
        else:
            state = "enabled" if enabled else "DISABLED"
            self.effort_status_label.setText(
                f"Effort guard {state}. Raw current/load are diagnostic signals; "
                "session peaks accumulate until Reset peaks."
            )
            self.effort_status_label.setStyleSheet("padding: 4px;")
        self._update_enabled_state()

    def _apply_effort_settings(self) -> None:
        if self._torque_enabled:
            QMessageBox.warning(
                self,
                "Torque must be off",
                "Relax the follower before changing motor-effort safety thresholds.",
            )
            return
        enabled = self.effort_guard_check.isChecked()
        if not enabled:
            answer = QMessageBox.question(
                self,
                "Disable effort guard?",
                "This disables only current/load collision guarding for this session. "
                "Other SDK safety checks remain active. Continue?",
            )
            if answer != QMessageBox.StandardButton.Yes:
                self.effort_guard_check.setChecked(True)
                return
        self.effort_configure_requested.emit(
            {
                "enabled": enabled,
                "current_trip_raw": self.effort_current_spin.value(),
                "load_trip_raw": self.effort_load_spin.value(),
                "consecutive_samples": self.effort_consecutive_spin.value(),
            }
        )

    def _clear_effort_trip(self) -> None:
        trip = self._latest_effort_status.get("trip_message")
        if not trip:
            return
        answer = QMessageBox.question(
            self,
            "Clear effort trip?",
            "Only clear the latched trip after the obstruction/contact is removed. "
            "Clearing does not move the arm. Continue?",
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.effort_clear_requested.emit()

    def _update_enabled_state(self) -> None:
        if hasattr(self, "follower_session_status"):
            follower_status = (
                "Connected · holding" if self._torque_enabled else "Connected · relaxed"
            ) if self._connected else "Disconnected · press Connect follower"
            if self._follower_setup_session and self._connected:
                follower_status = "Connected for calibration · movement disabled"
            if self._follower_connecting:
                follower_status = "Connecting follower…"
            self.follower_session_status.setText(follower_status)
            self.leader_session_status.setText(
                "Connecting leader…" if self._leader_connecting else
                "Connected · PARKED · torque on" if self._leader_connected and self._leader_torque_enabled
                else "Connected · FREE · move by hand" if self._leader_connected
                else "Disconnected · press Connect leader"
            )
        if hasattr(self, "teleop_status") and self._teleop_starting:
            pass
        elif hasattr(self, "teleop_status") and not self._teleop_active and self._teleop_error:
            if self._teleop_fault_details is not None:
                self.teleop_button.setText("Realign and restart")
                self.teleop_status.setStyleSheet(
                    "font-weight: 800; padding: 9px; border-radius: 9px; "
                    "background: #fee2e2; color: #7f1d1d;"
                )
                self.teleop_status.setText(
                    self._teleop_fault_message(self._teleop_fault_details)
                )
            else:
                self.teleop_status.setText(f"Teleoperation stopped: {self._teleop_error}")
        elif hasattr(self, "teleop_status") and not self._teleop_active:
            if not self._connected or not self._leader_connected:
                message = "Connect Follower and Leader using the panels above."
            elif self._follower_setup_session:
                message = "Complete follower calibration before teleoperation."
            elif self._recording_source:
                message = "Stop recording before starting teleoperation."
            else:
                message = "Ready. Align follower and start; keep the leader still until live following begins."
            self.teleop_status.setText(message)
        self._update_coordination_panels()
        simulation = self.simulation_check.isChecked()
        session_editable = not self._connected and not self._follower_connecting and not self._busy
        self.connect_button.setEnabled(not self._follower_connecting and not self._busy)
        self.simulation_check.setEnabled(session_editable)
        self.port_combo.setEnabled(session_editable and not simulation)
        self.refresh_ports_button.setEnabled(session_editable and not simulation)
        self.robot_id_edit.setEnabled(session_editable)
        self.allow_uncalibrated_check.setEnabled(session_editable and not simulation)
        self.find_arms_button.setEnabled(
            session_editable
            and not simulation
            and not self._leader_connected
            and not self._busy
        )
        self.setup_find_arms_button.setEnabled(self.find_arms_button.isEnabled())

        can_enable_hold = (
            self._connected
            and not self._torque_enabled
            and not self._busy
            and not self._follower_setup_session
        )
        self.enable_button.setEnabled(can_enable_hold)
        self.sidebar_enable_button.setEnabled(can_enable_hold)
        can_relax = self._connected and self._torque_enabled
        self.relax_button.setEnabled(can_relax)
        self.sidebar_relax_button.setEnabled(can_relax)
        self.stop_button.setEnabled(self._connected)
        self.edit_joint_targets_check.setEnabled(
            self._connected and not self._busy and not self._live_manual_active
        )
        self.joint_speed_preset.setEnabled(not self._live_manual_active)
        self.joint_speed.setEnabled(not self._live_manual_active)
        self.joint_acceleration.setEnabled(not self._live_manual_active)
        gripper_live_edit = self._live_manual_active and self._live_manual_ready_state
        self.gripper_slider.setEnabled(gripper_live_edit or (self._connected and not self._busy))
        self.gripper_spin.setEnabled(gripper_live_edit or (self._connected and not self._busy))
        self.manual_gripper_speed_combo.setEnabled(not self._live_manual_active)
        for button in self._manual_gripper_buttons:
            button.setEnabled(self._connected and not self._busy and not self._live_manual_active)
        for control in (*self.joint_sliders.values(), *self.joint_spins.values()):
            control.setEnabled(self._connected and self.edit_joint_targets_check.isChecked()
                               and (not self._busy or self._live_manual_active)
                               and not self._joint_targets_refresh_pending)

        motion_ready = (
            self._connected
            and self._torque_enabled
            and not self._follower_setup_session
        )
        can_move = motion_ready and not self._busy
        can_jog = motion_ready and (not self._busy or self._cartesian_jog_active)
        self.move_joints_button.setEnabled(
            can_move and self.edit_joint_targets_check.isChecked()
            and not self._joint_targets_refresh_pending and not self._live_manual_active
        )
        self.live_manual_check.setEnabled(
            self._connected and (not self._busy or self._live_manual_active)
            and (self._torque_enabled or self._live_manual_active)
        )
        self.absolute_move_button.setEnabled(can_move)
        self.use_current_pose_button.setEnabled(self._connected and not self._busy)
        for button in self.jog_buttons:
            button.setEnabled(can_jog)
        self.close_gripper_button.setEnabled(can_move)
        self.move_gripper_button.setEnabled(can_move)
        self.open_gripper_button.setEnabled(can_move)

        calibration_target = str(self.calibration_target_combo.currentData())
        if calibration_target == "leader":
            calibration_connected = self._leader_connected
            calibration_simulation = self.leader_simulation_check.isChecked()
            calibration_busy = self._leader_busy
        else:
            calibration_connected = self._connected
            calibration_simulation = simulation
            calibration_busy = self._busy
        any_calibration_busy = self._busy or self._leader_busy
        self.setup_connect_button.setEnabled(
            self._active_calibration_target is None
            and not calibration_connected
            and not calibration_simulation
            and not any_calibration_busy
        )
        self.calibration_target_combo.setEnabled(
            self._active_calibration_target is None and not any_calibration_busy
        )
        self.calibration_duration.setEnabled(not any_calibration_busy)
        self.run_calibration_button.setEnabled(
            self._active_calibration_target is None
            and calibration_connected
            and not calibration_simulation
            and not calibration_busy
            and not any_calibration_busy
            and self._recording_source is None
            and not self._teleop_active
        )
        self.cancel_calibration_button.setEnabled(
            self._active_calibration_target is not None and not self._calibration_cancelling
        )
        self.leader_allow_uncalibrated_check.setEnabled(
            not self._leader_connected
            and not self.leader_simulation_check.isChecked()
            and not any_calibration_busy
        )

        effort_supported = bool(self._latest_effort_status.get("supported", False))
        effort_editable = (
            self._connected
            and effort_supported
            and not self._torque_enabled
            and not self._busy
        )
        self.effort_guard_check.setEnabled(effort_editable)
        self.effort_current_spin.setEnabled(effort_editable)
        self.effort_load_spin.setEnabled(effort_editable)
        self.effort_consecutive_spin.setEnabled(effort_editable)
        self.effort_apply_button.setEnabled(effort_editable)
        self.effort_refresh_button.setEnabled(
            self._connected and effort_supported and not self._busy and not self._teleop_active
        )
        self.effort_reset_peaks_button.setEnabled(self._connected and effort_supported)
        self.effort_clear_button.setEnabled(
            self._connected
            and effort_supported
            and not self._busy
            and not self._teleop_active
            and bool(self._latest_effort_status.get("trip_message"))
        )

        can_save_pose = (
            self._connected
            and self._recording_source is None
            and (not self._busy or self._teleop_active)
        )
        self.save_home_button.setEnabled(can_save_pose)
        self.save_rest_button.setEnabled(can_save_pose)
        try:
            library = self._get_pose_library()
            has_home = library.get(HOME_POSE_NAME) is not None
            has_rest = library.get(REST_POSE_NAME) is not None
        except Exception:
            has_home = has_rest = False
        self.go_home_button.setEnabled(can_move and has_home)
        self.go_rest_button.setEnabled(can_move and has_rest)
        self.go_sleep_button.setEnabled(can_move)

        leader_editable = not self._leader_connected and not self._leader_connecting and not self._leader_busy and not self._busy
        self.leader_connect_button.setEnabled(not self._leader_connecting and not self._leader_busy and not self._busy)
        self.leader_simulation_check.setEnabled(leader_editable)
        self.leader_port_combo.setEnabled(
            leader_editable and not self.leader_simulation_check.isChecked()
        )
        self.leader_refresh_button.setEnabled(
            leader_editable and not self.leader_simulation_check.isChecked()
        )
        self.leader_robot_id_edit.setEnabled(leader_editable)

        source, source_state = self._current_teaching_state()
        can_save_point = (
            self._recording_source is None
            and (
                (source == "follower" and self._connected)
                or (source != "follower" and source_state is not None)
            )
        )
        self.save_point_button.setEnabled(can_save_point)
        has_point = bool(self.point_combo.currentText())
        self.move_point_button.setEnabled(can_move and has_point)
        self.add_point_to_program_button.setEnabled(has_point and not self._busy)
        self.delete_point_button.setEnabled(has_point and self._recording_source is None)

        source_available = source_state is not None
        self.record_button.setEnabled(
            self._recording_source is not None
            or (source_available and not self._busy and not self._teleop_active)
        )

        can_start_teleop = (
            self._connected
            and not self._follower_setup_session
            and self._leader_connected
            and self._latest_leader_state is not None
            and self._recording_source is None
            and not self._busy
            and not self._leader_busy
            and self._sync_capture_pending is None
        )
        self.teleop_button.setEnabled(
            self._teleop_active or self._teleop_starting or can_start_teleop
        )
        self.transfer_manual_button.setEnabled(
            self._connected
            and self._leader_connected
            and not self._leader_busy
            and self._recording_source is None
        )
        self.teleop_mode_combo.setEnabled(not self._teleop_active and not self._teleop_starting)
        self.teleop_rate_combo.setEnabled(not self._teleop_active and not self._teleop_starting)
        self.teleop_tracking_combo.setEnabled(
            not self._teleop_active and not self._teleop_starting
        )
        self.teleop_gripper_check.setEnabled(not self._teleop_active and not self._teleop_starting)
        for combo in (
            self.teleop_gripper_speed_combo,
            self.manual_gripper_speed_combo,
            self.trajectory_gripper_speed_combo,
            self.run_gripper_speed_combo,
        ):
            combo.setEnabled(not self._teleop_active and not self._teleop_starting)
        follower_recording = self._recording_source == "follower"
        if follower_recording:
            self.move_joints_button.setEnabled(False)
            self.absolute_move_button.setEnabled(False)
            for button in self.jog_buttons:
                button.setEnabled(False)
            self.close_gripper_button.setEnabled(False)
            self.move_gripper_button.setEnabled(False)
            self.open_gripper_button.setEnabled(False)
            self.move_point_button.setEnabled(False)

        has_trajectory = self._active_trajectory is not None
        self.replay_full_button.setEnabled(can_move and has_trajectory)
        self.replay_selection_button.setEnabled(can_move and has_trajectory)
        self.save_edited_trajectory_button.setEnabled(has_trajectory)
        self.load_trajectory_button.setEnabled(self.trajectory_combo.count() > 0)
        for control in (
            self.smooth_button,
            self.delete_selection_button,
            self.insert_hold_button,
            self.set_keyframe_button,
            self.add_marker_button,
            self.loop_selection_button,
        ):
            control.setEnabled(has_trajectory)
        self.promote_primitive_button.setEnabled(has_trajectory)

        has_steps = bool(self._sequence_steps)
        can_run_sequence = can_move and has_steps
        self.run_sequence_button.setEnabled(can_run_sequence)
        self.run_step_button.setEnabled(
            can_run_sequence and self.sequence_step_list.currentRow() >= 0
        )
        self.stop_sequence_button.setEnabled(self._connected)
        self.pause_sequence_button.setEnabled(self._busy and not self._teleop_active)
        self.sequence_up_button.setEnabled(
            self.sequence_step_list.currentRow() > 0 and not self._busy
        )
        self.sequence_down_button.setEnabled(
            0 <= self.sequence_step_list.currentRow() < len(self._sequence_steps) - 1
            and not self._busy
        )
        self.sequence_delete_step_button.setEnabled(
            self.sequence_step_list.currentRow() >= 0 and not self._busy
        )
        self.save_sequence_button.setEnabled(has_steps and not self._busy)
        self.load_sequence_button.setEnabled(
            self.sequence_combo.count() > 0 and not self._busy
        )
        self.delete_sequence_button.setEnabled(
            self.sequence_combo.count() > 0 and not self._busy
        )
        self.add_point_step_button.setEnabled(
            self.run_point_combo.count() > 0 and not self._busy
        )
        self.add_home_step_button.setEnabled(has_home and not self._busy)
        self.add_rest_step_button.setEnabled(has_rest and not self._busy)
        self.add_gripper_step_button.setEnabled(not self._busy)
        self.program_open_gripper_button.setEnabled(not self._busy)
        self.program_close_gripper_button.setEnabled(not self._busy)
        self.program_move_speed_spin.setEnabled(not self._busy)
        self.run_point_mode_combo.setEnabled(not self._busy)
        self.radial_pan_start_spin.setEnabled(not self._busy)
        self.radial_pan_end_spin.setEnabled(not self._busy)
        self.radial_pan_step_spin.setEnabled(not self._busy)
        self.add_radial_pan_pattern_button.setEnabled(
            self.run_point_combo.count() > 0 and not self._busy
        )
        self.add_wait_step_button.setEnabled(not self._busy)
        self.add_trajectory_step_button.setEnabled(
            self.run_trajectory_combo.count() > 0 and not self._busy
        )
        self.add_primitive_step_button.setEnabled(
            self.run_primitive_combo.count() > 0 and not self._busy
        )

    @Slot(str)
    def _on_error(self, message: str) -> None:
        self._log(message)
        self._set_status_banner_notice(message, level="error")
        self.tabs.setTabText(self.tabs.indexOf(self.log_page), "Log •")
        if any(prefix in message.lower() for prefix in (
            "live teleoperation:", "teleop alignment:", "start teleoperation:",
        )):
            self._teleop_error = message.partition(":")[2].strip()
            if message.lower().startswith("live teleoperation:"):
                if self._teleop_fault_details is None:
                    self._teleop_fault_details = {
                        "reason": self._teleop_error,
                        "requires_relink": True,
                        "follower_holding": True,
                    }
                prominent = (
                    "TELEOP STOPPED — follower holding; leader/follower delinked. "
                    + self._teleop_error
                )
                self._set_status_banner_notice(prominent, level="error")
            self._update_enabled_state()
            self._update_enabled_state()
        self.statusBar().showMessage(self.alert_label.text(), 8000)
        if "calibration:" in message.lower():
            self._active_calibration_target = None
            self._calibration_cancelling = False
            self.tabs.setCurrentWidget(self.calibration_page)
            voltage_fault = "input voltage error" in message.lower()
            self.calibration_time_bar.setFormat(
                "STOPPED — SERVO VOLTAGE FAULT" if voltage_fault else "CALIBRATION FAILED"
            )
            self.calibration_status.setStyleSheet(
                "font-weight: 700; padding: 8px; background: #fee2e2; color: #7f1d1d;"
            )
            rollback_failed = "rollback also failed" in message.lower()
            preservation = (
                "Motor settings could not be restored; keep torque off."
                if rollback_failed else
                "Previous motor calibration restored. Saved calibration file unchanged."
            )
            self.calibration_status.setText(
                "Calibration stopped because a servo reported an input-voltage fault. "
                "Check the supply and gripper cable before retrying. " + preservation + " " + message
                if voltage_fault else f"Calibration failed: {message} {preservation}"
            )
            QMessageBox.warning(self, "Calibration failed", f"{message}\n\n{preservation}")
        elif "motors appear uncalibrated" in message:
            self.tabs.setCurrentWidget(self.calibration_page)
            self.calibration_status.setText(
                "The arm has uncalibrated motors. Select it here, then click "
                "'Connect for calibration (torque off)' before starting the sweep."
            )

    @Slot(str)
    def _log(self, message: str) -> None:
        self.log.append(message)
        record_session("gui_log", message=message)

    def closeEvent(self, event: QCloseEvent) -> None:
        try:
            if hasattr(self, "_camera_manager"):
                self._camera_manager.shutdown()
            if self._active_calibration_target is not None:
                # A sweep blocks its worker event loop, so request rollback
                # before waiting for the queued shutdown slot.
                (self._leader_worker if self._active_calibration_target == "leader"
                 else self._worker).request_calibration_cancel()
            if self._leader_thread.isRunning():
                QMetaObject.invokeMethod(
                    self._leader_worker,
                    "shutdown",
                    Qt.ConnectionType.BlockingQueuedConnection,
                )
                self._leader_thread.quit()
                self._leader_thread.wait(3000)
            if self._thread.isRunning():
                QMetaObject.invokeMethod(
                    self._worker,
                    "shutdown",
                    Qt.ConnectionType.BlockingQueuedConnection,
                )
                self._thread.quit()
                self._thread.wait(3000)
        finally:
            event.accept()
