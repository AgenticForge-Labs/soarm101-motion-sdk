"""Application-facing SO-ARM101 facade."""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Mapping, Sequence
from dataclasses import replace
from math import pi
from pathlib import Path
from typing import Literal, overload

import numpy as np
from scipy.spatial.transform import Rotation

from soarm101_motion.calibration import CALIBRATED_ENDPOINT_TOLERANCE_TICKS
from soarm101_motion.config import SOARM101Config
from soarm101_motion.constants import (
    ARM_JOINTS,
    DEFAULT_TELEOP_STREAM_FREQUENCY_HZ,
    ENCODER_MAX,
    HOME_JOINTS,
)
from soarm101_motion.exceptions import (
    ConfigurationError,
    InvalidCommandError,
    InvalidJointError,
    MotionCancelledError,
    RobotConnectionError,
    SafetyViolationError,
    StaleCartesianPlanError,
)
from soarm101_motion.hardware import FeetechBackend, SO101HardwareBackend, SimulationBackend
from soarm101_motion.kinematics import IKOptions, IKSolver, OrientationMode, SO101KinematicModel
from soarm101_motion.motion import (
    JointExecutionMode,
    JointProfileMode,
    MotionController,
    MotionHandle,
)
from soarm101_motion.poses import sleep_joint_positions, sleep_up_joint_positions
from soarm101_motion.provenance import require_calibration_compatibility
from soarm101_motion.safety import (
    resolve_effective_joint_limits,
    validate_joint_targets,
    validate_workspace_configuration,
    validate_workspace_path,
    validate_workspace_path_from_measured_start,
)
from soarm101_motion.tools import RobotTool, SO101Gripper
from soarm101_motion.trajectories import Trajectory
from soarm101_motion.types import HardwareState, IKResult, JointState, MotionResult, Pose


logger = logging.getLogger(__name__)


class SOARM101:
    """High-level SO-ARM101 motion API."""

    def __init__(
        self,
        config: SOARM101Config | None = None,
        *,
        port: str | None = None,
        robot_id: str | None = None,
        calibration_path: str | Path | None = None,
        backend: SO101HardwareBackend | None = None,
        tool: RobotTool | None = None,
    ) -> None:
        if config is None:
            config = SOARM101Config(
                port=port,
                robot_id=robot_id or "so101",
                calibration_path=Path(calibration_path).expanduser() if calibration_path else None,
            )
        elif any(value is not None for value in (port, robot_id, calibration_path)):
            raise ConfigurationError("pass either SOARM101Config or constructor overrides, not both")
        if backend is None:
            if not config.port:
                ports = FeetechBackend.candidate_ports()
                if len(ports) != 1:
                    detail = "none found" if not ports else ", ".join(ports)
                    raise ConfigurationError(
                        "hardware mode requires a serial port when auto-detection is not unique; "
                        f"candidates: {detail}"
                    )
                config = replace(config, port=ports[0])
            backend = FeetechBackend(config)
        self.config = config
        self.backend = backend
        self.tool = tool or SO101Gripper()
        bind = getattr(self.tool, "bind", None)
        if callable(bind):
            bind(backend)
        self.model = SO101KinematicModel()
        self.ik = IKSolver(self.model)
        self.motion = MotionController(backend, config, self.model)
        self._active_tcp = "gripper" if "gripper" in self.tool.tcp_frames else "tool"

    @classmethod
    def simulated(
        cls,
        *,
        gui: bool = False,
        realtime: bool = False,
        initial_positions: Mapping[str, float] | None = None,
        tool: RobotTool | None = None,
        config: SOARM101Config | None = None,
    ) -> "SOARM101":
        config = config or SOARM101Config(auto_enable_torque=False)
        if gui:
            from soarm101_motion.simulation.pybullet import PyBulletSimulationBackend

            backend: SO101HardwareBackend = PyBulletSimulationBackend(
                initial_positions=initial_positions,
                gui=True,
                realtime=realtime,
            )
        else:
            backend = SimulationBackend(initial_positions, realtime=realtime)
        return cls(config, backend=backend, tool=tool)

    def __enter__(self) -> "SOARM101":
        self.connect()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        try:
            self.disconnect()
        except Exception:
            if exc is None:
                raise
            # Preserve the first motion failure instead of replacing it with
            # a second failure while attempting STOP/HOLD during cleanup.
            logger.exception("secondary SO-ARM101 cleanup failure")

    @property
    def is_connected(self) -> bool:
        return self.backend.is_connected

    @property
    def is_moving(self) -> bool:
        tool_moving = bool(getattr(self.tool, "is_moving", False))
        return self.motion.is_moving or tool_moving or self.backend.get_hardware_state().moving

    @property
    def calibration_id(self) -> str | None:
        calibration = getattr(self.backend, "calibration", None)
        if calibration is None:
            return None
        return str(calibration.calibration_id)

    @property
    def calibration_source(self) -> str | None:
        calibration = getattr(self.backend, "calibration", None)
        if calibration is None:
            return None
        return str(calibration.source)

    def require_artifact_calibration(
        self,
        metadata: Mapping[str, object],
        *,
        artifact_label: str,
    ) -> None:
        """Require physical artifacts to match this robot's active calibration.

        Simulation backends do not expose a physical calibration object, so provenance
        gating is intentionally skipped there.
        """

        calibration = getattr(self.backend, "calibration", None)
        if calibration is None:
            return
        require_calibration_compatibility(
            metadata,
            current_robot_id=self.config.robot_id,
            current_calibration_id=calibration.calibration_id,
            artifact_label=artifact_label,
        )

    @property
    def active_tcp(self) -> Pose:
        frames = self.tool.tcp_frames
        if self._active_tcp not in frames:
            return self.model.tcp
        return frames[self._active_tcp]

    def set_active_tcp(self, name: str) -> None:
        if name not in self.tool.tcp_frames:
            raise KeyError(f"tool does not define TCP frame {name!r}")
        self._active_tcp = name

    def _stop_tool(self, *, wait: bool = True) -> None:
        stop = getattr(self.tool, "stop", None)
        if callable(stop):
            stop(wait=wait)

    def _workspace_kwargs(self) -> dict[str, float]:
        return {
            "minimum_z_m": self.config.minimum_workspace_z_m,
            "maximum_tcp_reach_m": self.config.maximum_tcp_reach_m,
            "minimum_self_clearance_m": self.config.minimum_self_clearance_m,
            "base_keepout_radius_m": self.config.base_keepout_radius_m,
            "base_keepout_height_m": self.config.base_keepout_height_m,
        }

    def _resolve_joint_target(
        self,
        positions: Mapping[str, float] | Sequence[float],
        *,
        relative: bool,
    ) -> tuple[dict[str, float], dict[str, float]]:
        current = self.backend.read_joint_positions()
        target = dict(current)
        if isinstance(positions, Mapping):
            for name, value in positions.items():
                if name not in ARM_JOINTS:
                    raise InvalidJointError(f"unknown arm joint: {name}")
                value = float(value)
                if not math.isfinite(value):
                    raise InvalidCommandError(f"joint {name} target must be finite")
                target[name] = current[name] + value if relative else value
        else:
            values = [float(value) for value in positions]
            if len(values) != len(ARM_JOINTS):
                raise InvalidCommandError(f"expected {len(ARM_JOINTS)} joint values")
            if not all(math.isfinite(value) for value in values):
                raise InvalidCommandError("all joint targets must be finite")
            target = {
                name: current[name] + value if relative else value
                for name, value in zip(ARM_JOINTS, values, strict=True)
            }
        limits = self.get_joint_limits()
        for name in ARM_JOINTS:
            lower, upper = limits[name]
            limits[name] = (min(lower, current[name]), max(upper, current[name]))
        validate_joint_targets(target, limits=limits)
        return current, target

    def _joint_workspace_samples(
        self,
        current: Mapping[str, float],
        target: Mapping[str, float],
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        profile_mode: JointProfileMode | None = None,
    ) -> tuple[dict[str, float], ...]:
        resolved_profile = self.motion._resolve_joint_profile_mode(profile_mode)
        if resolved_profile == "scurve_glide":
            joint_speed = self.motion._bounded(
                speed,
                self.config.default_joint_speed,
                self.config.max_joint_speed,
                "joint speed",
            )
            joint_acceleration = self.motion._bounded(
                acceleration,
                self.config.default_joint_acceleration,
                self.config.max_joint_acceleration,
                "joint acceleration",
            )
            limits = self.get_joint_limits()
            for name in ARM_JOINTS:
                lower, upper = limits[name]
                limits[name] = (
                    min(lower, float(current[name]), float(target[name])),
                    max(upper, float(current[name]), float(target[name])),
                )
            planned = self.motion._plan_joint_motion(
                current,
                target,
                speed=joint_speed,
                acceleration=joint_acceleration,
                limits=limits,
                profile_mode=resolved_profile,
            ).command_samples
            densified: list[dict[str, float]] = [dict(planned[0])]
            for previous, nxt in zip(planned, planned[1:]):
                seg_delta = max(
                    abs(float(nxt[name]) - float(previous[name]))
                    for name in ARM_JOINTS
                )
                sub_steps = max(
                    1,
                    int(math.ceil(seg_delta / self.config.workspace_check_step_rad)),
                )
                for sub_idx in range(1, sub_steps + 1):
                    frac = sub_idx / sub_steps
                    densified.append(
                        {
                            name: float(previous[name])
                            + (float(nxt[name]) - float(previous[name])) * frac
                            for name in ARM_JOINTS
                        }
                    )
            return tuple(densified)

        max_delta = max(abs(target[name] - current[name]) for name in ARM_JOINTS)
        steps = max(
            2,
            int(math.ceil(max_delta / self.config.workspace_check_step_rad)) + 1,
        )
        return tuple(
            {
                name: current[name] + (target[name] - current[name]) * fraction
                for name in ARM_JOINTS
            }
            for fraction in np.linspace(0.0, 1.0, steps)
        )

    def _validate_saved_pose_exit_workspace_path(
        self,
        current: Mapping[str, float],
        target: Mapping[str, float],
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        profile_mode: JointProfileMode | None = None,
    ) -> None:
        """Validate a saved-pose path from the physically measured start."""
        samples = self._joint_workspace_samples(
            current,
            target,
            speed=speed,
            acceleration=acceleration,
            profile_mode=profile_mode,
        )
        validate_workspace_path_from_measured_start(
            self.model,
            samples,
            tcp=self.active_tcp,
            **self._workspace_kwargs(),
        )

    def _validate_joint_workspace_path(
        self,
        positions: Mapping[str, float] | Sequence[float],
        *,
        relative: bool,
        workspace_check: Literal["full", "target_only", "off"] = "full",
        speed: float | None = None,
        acceleration: float | None = None,
        profile_mode: JointProfileMode | None = None,
    ) -> None:
        if workspace_check not in {"full", "target_only", "off"}:
            raise InvalidCommandError(
                "workspace_check must be 'full', 'target_only', or 'off'"
            )
        if not self.config.enable_workspace_checks or workspace_check == "off":
            return
        current, target = self._resolve_joint_target(positions, relative=relative)
        if workspace_check == "target_only":
            validate_workspace_configuration(
                self.model,
                target,
                tcp=self.active_tcp,
                **self._workspace_kwargs(),
            )
            return
        samples = self._joint_workspace_samples(
            current,
            target,
            speed=speed,
            acceleration=acceleration,
            profile_mode=profile_mode,
        )
        validate_workspace_path_from_measured_start(
            self.model,
            samples,
            tcp=self.active_tcp,
            **self._workspace_kwargs(),
        )

    def connect(self) -> None:
        connected = False
        try:
            self.backend.connect()
            connected = True
            if self.config.auto_enable_torque:
                self.enable()
        except Exception as exc:
            if connected:
                try:
                    self.backend.disconnect()
                except Exception:
                    pass
            if isinstance(exc, RobotConnectionError):
                raise
            raise RobotConnectionError("failed to connect to SO-ARM101") from exc

    def disconnect(self, *, stop_before_disconnect: bool = True) -> None:
        """Release transport; optionally avoid new commands after a failed STOP.

        The default cleanup preserves the legacy stop-before-close behavior.
        A broker session with an UNVERIFIED physical HOLD must not issue
        fresh position goals as a side effect of closing the port. Its
        operator is responsible for the accessible physical power cutoff.
        """
        errors: list[Exception] = []
        if stop_before_disconnect:
            # Use the owned controller primitive, not a second public
            # SOARM101.stop() dispatch. This retains the legacy independent
            # cleanup behavior even if the public method was monkeypatched
            # to emulate a failed broker STOP.
            try:
                self.motion.stop(wait=True)
            except Exception as exc:
                errors.append(exc)
            if errors or bool(getattr(self.tool, "is_moving", False)):
                try:
                    self._stop_tool(wait=True)
                except Exception as exc:
                    errors.append(exc)
        try:
            self.backend.disconnect()
        except Exception as exc:
            errors.append(exc)
        if errors:
            raise errors[0]

    def enable(self) -> None:
        """Latch present positions and enable torque without executing stale goals."""
        self.backend.enable_torque()

    def disable(self) -> None:
        self.motion.stop(wait=True)
        self._stop_tool(wait=True)
        self.backend.disable_torque()

    def hold(self) -> None:
        state = self.backend.get_hardware_state()
        if not state.connected:
            raise RobotConnectionError("robot is not connected")
        if state.torque_enabled:
            self.stop()
        else:
            self.enable()

    def relax(self) -> None:
        self.disable()

    def stop(self) -> None:
        """Attempt both arm HOLD and tool STOP, even when either fails.

        A gripper command must not be left running just because the joint
        controller reported an incomplete HOLD. Preserve the first failure;
        never claim full STOP success if either component failed.
        """
        errors: list[Exception] = []
        try:
            self.motion.stop(wait=True)
        except Exception as exc:
            errors.append(exc)
        # MotionController.stop() already latched ALL connected Feetech
        # motors, including the gripper. A second tool.stop() when the
        # gripper was idle sent another entire 1/1 HOLD packet in the
        # real 2026-10-11 joint-only STOP trace. Only cancel an active
        # tool worker independently, or attempt fallback if the arm HOLD
        # failed and the tool may still require a HOLD.
        if errors or bool(getattr(self.tool, "is_moving", False)):
            try:
                self._stop_tool(wait=True)
            except Exception as exc:
                errors.append(exc)
        if errors:
            raise errors[0]

    software_stop = stop

    def get_state(self) -> HardwareState:
        return self.backend.get_hardware_state()

    def get_effort_safety_status(self, *, refresh: bool = False) -> dict[str, object]:
        """Return backend effort-guard state when supported."""

        getter = getattr(self.backend, "get_effort_safety_status", None)
        if not callable(getter):
            return {"supported": False}
        return dict(getter(refresh=refresh))

    def configure_effort_safety(
        self,
        *,
        enabled: bool,
        current_trip_raw: int | None,
        load_trip_raw: int | None,
        consecutive_samples: int,
    ) -> None:
        """Apply session-only effort guard settings on supported hardware."""

        configure = getattr(self.backend, "configure_effort_safety", None)
        if not callable(configure):
            raise RuntimeError("active backend does not provide effort safety configuration")
        configure(
            enabled=enabled,
            current_trip_raw=current_trip_raw,
            load_trip_raw=load_trip_raw,
            consecutive_samples=consecutive_samples,
        )

    def clear_effort_trip(self) -> None:
        clear = getattr(self.backend, "clear_effort_trip", None)
        if not callable(clear):
            raise RuntimeError("active backend does not provide an effort safety interlock")
        clear()

    def reset_effort_peaks(self) -> None:
        reset = getattr(self.backend, "reset_effort_peaks", None)
        if not callable(reset):
            raise RuntimeError("active backend does not provide effort peak tracking")
        reset()

    def get_joint_limits(self) -> dict[str, tuple[float, float]]:
        """Return executable pose-joint limits for this calibrated arm."""
        calibration = getattr(self.backend, "calibration", None)
        calibrated_limits = None
        if calibration is not None:
            calibrated_limits = {
                name: motor.radians_limits
                for name, motor in calibration.motors.items()
                if name in ARM_JOINTS
            }
        return resolve_effective_joint_limits(
            calibrated_limits,
            calibrated_joint_stop_margin_rad=self.config.calibrated_joint_stop_margin_rad,
        )

    def get_joint_positions(self) -> JointState:
        return JointState(self.backend.read_joint_positions(), time.monotonic())

    def get_position(self, *, tcp: Pose | None = None) -> Pose:
        return self.model.forward(self.backend.read_joint_positions(), tcp=tcp or self.active_tcp)

    def _canonicalize_saved_pose_target(
        self,
        positions: Mapping[str, float] | Sequence[float],
    ) -> tuple[dict[str, float], dict[str, float], dict[str, float]]:
        """Project a measured saved pose onto the active executable calibration.

        Saved poses are measured artifacts. A measured endpoint can legitimately sit
        at a calibrated stop, or a few encoder counts beyond it because of backlash/
        quantization already tolerated by torque latching. Replaying that measurement
        must never command the stop itself: targets inside the measured endpoint band
        are projected inward to the current executable stop margin. A target farther
        outside the measured calibration than the endpoint tolerance remains invalid.
        """

        current = self.backend.read_joint_positions()
        if isinstance(positions, Mapping):
            provided = {}
            for name, value in positions.items():
                if name not in ARM_JOINTS:
                    raise InvalidJointError(f"unknown arm joint: {name}")
                numeric = float(value)
                if not math.isfinite(numeric):
                    raise InvalidCommandError(f"joint {name} target must be finite")
                provided[name] = numeric
        else:
            values = tuple(float(value) for value in positions)
            if len(values) != len(ARM_JOINTS):
                raise InvalidCommandError(f"expected {len(ARM_JOINTS)} joint values")
            if not all(math.isfinite(value) for value in values):
                raise InvalidCommandError("all joint targets must be finite")
            provided = dict(zip(ARM_JOINTS, values, strict=True))

        effective_limits = self.get_joint_limits()
        calibration = getattr(self.backend, "calibration", None)
        endpoint_tolerance_rad = (
            CALIBRATED_ENDPOINT_TOLERANCE_TICKS * 2.0 * pi / ENCODER_MAX
        )
        canonical = dict(provided)

        for name, value in provided.items():
            if calibration is not None and name in calibration.motors:
                motor = calibration.motors[name]
                mechanical_lower, mechanical_upper = motor.radians_limits
                if (
                    value < mechanical_lower - endpoint_tolerance_rad
                    or value > mechanical_upper + endpoint_tolerance_rad
                ):
                    raise SafetyViolationError(
                        f"saved pose joint {name} target {value:.6f} rad is outside "
                        f"the calibrated mechanical range "
                        f"[{mechanical_lower:.6f}, {mechanical_upper:.6f}] beyond the "
                        f"{CALIBRATED_ENDPOINT_TOLERANCE_TICKS}-tick endpoint tolerance"
                    )

                lower, upper = effective_limits[name]
                canonical[name] = min(upper, max(lower, value))

        validate_joint_targets(canonical, limits=effective_limits)
        target = dict(current)
        target.update(canonical)
        return current, target, canonical

    def move_joints_from_saved_pose(
        self,
        positions: Mapping[str, float] | Sequence[float],
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        wait: bool = True,
        execution_mode: JointExecutionMode = "streamed",
        profile_mode: JointProfileMode | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        """Move a measured saved pose through the active executable calibration."""
        current, target, canonical = self._canonicalize_saved_pose_target(positions)
        if self.config.enable_workspace_checks:
            self._validate_saved_pose_exit_workspace_path(
                current,
                target,
                speed=speed,
                acceleration=acceleration,
                profile_mode=profile_mode,
            )
        return self.motion.move_joints(
            canonical,
            speed=speed,
            acceleration=acceleration,
            relative=False,
            wait=wait,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
            monitor_workspace=self.config.enable_workspace_checks,
            tcp=self.active_tcp,
        )

    def move_joints(
        self,
        positions: Mapping[str, float] | Sequence[float],
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        relative: bool = False,
        wait: bool = True,
        servo_speed_raw: int | None = None,
        servo_acceleration_raw: int | None = None,
        synchronize_servo_arrival: bool = False,
        execution_mode: JointExecutionMode = "streamed",
        profile_mode: JointProfileMode | None = None,
        workspace_check: Literal["full", "target_only", "off"] = "full",
    ) -> MotionResult | MotionHandle[MotionResult]:
        self._validate_joint_workspace_path(
            positions,
            relative=relative,
            workspace_check=workspace_check,
            speed=speed,
            acceleration=acceleration,
            profile_mode=profile_mode,
        )
        return self.motion.move_joints(
            positions,
            speed=speed,
            acceleration=acceleration,
            relative=relative,
            wait=wait,
            servo_speed_raw=servo_speed_raw,
            servo_acceleration_raw=servo_acceleration_raw,
            synchronize_servo_arrival=synchronize_servo_arrival,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
            monitor_workspace=(
                self.config.enable_workspace_checks and workspace_check == "full"
            ),
            tcp=self.active_tcp,
        )

    def move_home(
        self,
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        wait: bool = True,
        execution_mode: JointExecutionMode = "streamed",
        profile_mode: JointProfileMode | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        return self.move_joints(
            HOME_JOINTS,
            speed=speed,
            acceleration=acceleration,
            wait=wait,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
        )

    move_gohome = move_home

    def get_sleep_joint_positions(self) -> dict[str, float]:
        """Return this arm's default smoother Sleep pose from executable limits."""
        return sleep_joint_positions(self.get_joint_limits())

    def get_sleep_up_joint_positions(self) -> dict[str, float]:
        """Return the historical fully folded wrist-up Sleep posture."""
        return sleep_up_joint_positions(self.get_joint_limits())

    def _sleep_gripper(self) -> SO101Gripper | None:
        if isinstance(self.tool, SO101Gripper):
            return self.tool
        primary = getattr(self.tool, "primary", None)
        return primary if isinstance(primary, SO101Gripper) else None

    def get_sleep_gripper_position(self) -> float | None:
        """Return the stock gripper Sleep target inset from its calibrated closed stop."""
        gripper = self._sleep_gripper()
        if gripper is None:
            return None
        return gripper.calibrated_closed_position(
            stop_margin_rad=self.config.calibrated_gripper_stop_margin_rad
        )

    @staticmethod
    def _wait_sleep_child(
        handle: MotionHandle[MotionResult],
        cancel_event: threading.Event,
    ) -> MotionResult:
        while not handle.done:
            if cancel_event.is_set():
                handle.cancel()
            time.sleep(0.01)
        return handle.wait()

    def _execute_sleep_target(
        self,
        cancel_event: threading.Event,
        target: Mapping[str, float],
        *,
        speed: float | None,
        acceleration: float | None,
        execution_mode: JointExecutionMode,
        profile_mode: JointProfileMode | None,
        label: str,
        close_gripper: bool,
        gripper_speed_raw: int | None,
        gripper_acceleration_raw: int | None,
    ) -> MotionResult:
        arm_handle = self.move_joints(
            target,
            speed=speed,
            acceleration=acceleration,
            wait=False,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
            # The historical Sleep exception covers its original synchronized
            # fold, not the independently timed experimental glide path.
            workspace_check=(
                "full"
                if self.motion._resolve_joint_profile_mode(profile_mode) == "scurve_glide"
                else "off"
            ),
        )
        assert isinstance(arm_handle, MotionHandle)
        arm_result = self._wait_sleep_child(arm_handle, cancel_event)
        final_positions = dict(arm_result.final_positions)
        if cancel_event.is_set():
            raise MotionCancelledError(f"{label} motion cancelled before gripper close")

        gripper = self._sleep_gripper() if close_gripper else None
        gripper_target = self.get_sleep_gripper_position() if close_gripper else None
        if gripper is not None and gripper_target is not None:
            gripper_options: dict[str, int] = {}
            if gripper_speed_raw is not None:
                gripper_options["speed_raw"] = gripper_speed_raw
            if gripper_acceleration_raw is not None:
                gripper_options["acceleration_raw"] = gripper_acceleration_raw
            gripper_handle = gripper.move(
                gripper_target, wait=False, **gripper_options
            )
            assert isinstance(gripper_handle, MotionHandle)
            gripper_result = self._wait_sleep_child(gripper_handle, cancel_event)
            final_positions.update(gripper_result.final_positions)

        return MotionResult(
            accepted=arm_result.accepted,
            completed=arm_result.completed,
            message=arm_result.message,
            final_positions=final_positions,
        )

    def _execute_sleep(
        self,
        cancel_event: threading.Event,
        *,
        speed: float | None,
        acceleration: float | None,
        execution_mode: JointExecutionMode,
        profile_mode: JointProfileMode | None,
        close_gripper: bool,
        gripper_speed_raw: int | None,
        gripper_acceleration_raw: int | None,
    ) -> MotionResult:
        return self._execute_sleep_target(
            cancel_event,
            self.get_sleep_joint_positions(),
            speed=speed,
            acceleration=acceleration,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
            label="Sleep",
            close_gripper=close_gripper,
            gripper_speed_raw=gripper_speed_raw,
            gripper_acceleration_raw=gripper_acceleration_raw,
        )

    def _execute_sleep_up(
        self,
        cancel_event: threading.Event,
        *,
        speed: float | None,
        acceleration: float | None,
        execution_mode: JointExecutionMode,
        profile_mode: JointProfileMode | None,
        gripper_speed_raw: int | None,
        gripper_acceleration_raw: int | None,
    ) -> MotionResult:
        return self._execute_sleep_target(
            cancel_event,
            self.get_sleep_up_joint_positions(),
            speed=speed,
            acceleration=acceleration,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
            label="sleep_up",
            close_gripper=True,
            gripper_speed_raw=gripper_speed_raw,
            gripper_acceleration_raw=gripper_acceleration_raw,
        )

    def move_sleep(
        self,
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        wait: bool = True,
        execution_mode: JointExecutionMode = "streamed",
        profile_mode: JointProfileMode | None = None,
        close_gripper: bool = True,
        gripper_speed_raw: int | None = None,
        gripper_acceleration_raw: int | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        """Move to the default calibration-relative Sleep pose.

        The default also closes the gripper. The explicit joint-only option
        leaves gripper commands unchanged, without weakening arm guards.

        Sleep keeps the historical shoulder/elbow fold but places wrist_flex
        three-quarters of the way from its executable lower limit to upper limit.
        Physical testing found this orientation substantially smoother than the
        historical fully folded wrist-up posture, which remains available through
        :meth:`move_sleep_up`.

        Sleep intentionally bypasses only the generic coarse arm workspace geometry
        check because the folded shoulder/elbow configuration is closer than the
        generic centerline self-clearance heuristic. Calibrated joint/tool
        limits, planned dynamics, active progress guards, effort, fault,
        communication, and completion checks remain active.
        """
        self.motion._resolve_joint_profile_mode(profile_mode)
        handle = MotionHandle(
            lambda event: self._execute_sleep(
                event,
                speed=speed,
                acceleration=acceleration,
                execution_mode=execution_mode,
                profile_mode=profile_mode,
                close_gripper=close_gripper,
                gripper_speed_raw=gripper_speed_raw,
                gripper_acceleration_raw=gripper_acceleration_raw,
            )
        )
        handle.start()
        return handle.wait() if wait else handle

    def move_sleep_up(
        self,
        *,
        speed: float | None = None,
        acceleration: float | None = None,
        wait: bool = True,
        execution_mode: JointExecutionMode = "streamed",
        profile_mode: JointProfileMode | None = None,
        gripper_speed_raw: int | None = None,
        gripper_acceleration_raw: int | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        """Move to the historical fully folded wrist-up Sleep posture.

        This preserves the pre-sleep2 calibration-relative pose as an explicit
        override while default :meth:`move_sleep` uses the smoother wrist geometry.
        The same narrow folded-posture workspace exception and all other runtime
        safety guards apply.
        """
        self.motion._resolve_joint_profile_mode(profile_mode)
        handle = MotionHandle(
            lambda event: self._execute_sleep_up(
                event,
                speed=speed,
                acceleration=acceleration,
                execution_mode=execution_mode,
                profile_mode=profile_mode,
                gripper_speed_raw=gripper_speed_raw,
                gripper_acceleration_raw=gripper_acceleration_raw,
            )
        )
        handle.start()
        return handle.wait() if wait else handle

    def solve_ik(
        self,
        target: Pose,
        *,
        seed: Mapping[str, float] | None = None,
        orientation_mode: OrientationMode = "compatible",
        look_at: Sequence[float] | None = None,
        tcp: Pose | None = None,
    ) -> IKResult:
        active_tcp = tcp or self.active_tcp
        result = self.ik.solve(
            target,
            seed=seed or self.backend.read_joint_positions(),
            tcp=active_tcp,
            options=IKOptions(
                orientation_mode=orientation_mode,
                look_at=np.asarray(look_at, dtype=float) if look_at is not None else None,
                joint_limits=self.get_joint_limits(),
            ),
        )
        if result.success and self.config.enable_workspace_checks:
            try:
                validate_workspace_configuration(
                    self.model,
                    result.joints,
                    tcp=active_tcp,
                    **self._workspace_kwargs(),
                )
            except SafetyViolationError as exc:
                return IKResult(
                    success=False,
                    joints=result.joints,
                    position_error_m=result.position_error_m,
                    orientation_error_rad=result.orientation_error_rad,
                    iterations=result.iterations,
                    message=f"IK solution violates workspace envelope: {exc}",
                )
        return result

    def move_pose(
        self,
        target: Pose,
        *,
        orientation_mode: OrientationMode = "compatible",
        look_at: Sequence[float] | None = None,
        speed: float | None = None,
        acceleration: float | None = None,
        wait: bool = True,
        execution_mode: JointExecutionMode = "streamed",
        profile_mode: JointProfileMode | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        solution = self.solve_ik(
            target,
            orientation_mode=orientation_mode,
            look_at=look_at,
        )
        if not solution.success:
            from soarm101_motion.exceptions import IKError

            raise IKError(solution.message)
        return self.move_joints(
            solution.joints,
            speed=speed,
            acceleration=acceleration,
            wait=wait,
            execution_mode=execution_mode,
            profile_mode=profile_mode,
        )

    def move_linear(
        self,
        target: Pose,
        *,
        orientation_mode: OrientationMode = "compatible",
        look_at: Sequence[float] | None = None,
        speed: float | None = None,
        acceleration: float | None = None,
        wait: bool = True,
        workspace_check: Literal["full", "target_only", "off"] = "full",
        target_seed: Mapping[str, float] | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        look_at_array = np.asarray(look_at, dtype=float) if look_at is not None else None
        if workspace_check not in {"full", "target_only", "off"}:
            raise InvalidCommandError(
                "workspace_check must be 'full', 'target_only', or 'off'"
            )
        inspect_workspace = self.config.enable_workspace_checks and workspace_check != "off"
        # A low-cost servo may continue settling by several encoder ticks while
        # the path is being inspected. Never execute a stale plan or increase its
        # start tolerance: rebuild and revalidate at most twice more instead.
        attempts = 3 if inspect_workspace else 1
        for attempt in range(attempts):
            if inspect_workspace:
                planned = self.motion.plan_linear(
                    target,
                    tcp=self.active_tcp,
                    orientation_mode=orientation_mode,
                    look_at=look_at_array,
                    speed=speed,
                    acceleration=acceleration,
                    target_seed=target_seed,
                )
                if workspace_check == "full":
                    validate_workspace_path(
                        self.model,
                        planned.command_samples,
                        tcp=self.active_tcp,
                        **self._workspace_kwargs(),
                    )
                else:
                    validate_workspace_configuration(
                        self.model,
                        planned.command_samples[-1],
                        tcp=self.active_tcp,
                        **self._workspace_kwargs(),
                    )
            try:
                return self.motion.move_linear(
                    target,
                    tcp=self.active_tcp,
                    orientation_mode=orientation_mode,
                    look_at=look_at_array,
                    speed=speed,
                    acceleration=acceleration,
                    wait=wait,
                    target_seed=target_seed,
                )
            except StaleCartesianPlanError:
                if attempt + 1 == attempts:
                    raise
                # The controller rejected the cached plan before launching any
                # motor command. Revalidate the same goal from a new measurement.
        raise AssertionError("Cartesian preflight loop ended unexpectedly")

    def get_servo_angle(self, *, is_radian: bool = True) -> list[float]:
        positions = self.backend.read_joint_positions()
        values = [positions[name] for name in ARM_JOINTS]
        return values if is_radian else [value * 180.0 / pi for value in values]

    def set_servo_angle(
        self,
        angle: Mapping[str, float] | Sequence[float],
        *,
        speed: float | None = None,
        mvacc: float | None = None,
        wait: bool = True,
        relative: bool = False,
        is_radian: bool = True,
        profile_mode: JointProfileMode | None = None,
    ) -> MotionResult | MotionHandle[MotionResult]:
        scale = 1.0 if is_radian else pi / 180.0
        if isinstance(angle, Mapping):
            targets = {name: float(value) * scale for name, value in angle.items()}
        else:
            targets = [float(value) * scale for value in angle]
        speed_value = speed if is_radian or speed is None else speed * scale
        acceleration_value = mvacc if is_radian or mvacc is None else mvacc * scale
        return self.move_joints(
            targets,
            speed=speed_value,
            acceleration=acceleration_value,
            wait=wait,
            relative=relative,
            profile_mode=profile_mode,
        )

    def set_position(
        self,
        *,
        x: float | None = None,
        y: float | None = None,
        z: float | None = None,
        roll: float | None = None,
        pitch: float | None = None,
        yaw: float | None = None,
        speed: float | None = None,
        mvacc: float | None = None,
        wait: bool = True,
        relative: bool = False,
        is_radian: bool = False,
        orientation_mode: OrientationMode = "compatible",
    ) -> MotionResult | MotionHandle[MotionResult]:
        current = self.get_position()
        cx, cy, cz, cr, cp, cyaw = current.xyz_rpy()
        distance_scale = 0.001
        angle_scale = 1.0 if is_radian else pi / 180.0
        supplied_position = np.array(
            [
                0.0 if x is None else x * distance_scale,
                0.0 if y is None else y * distance_scale,
                0.0 if z is None else z * distance_scale,
            ]
        )
        supplied_angles = np.array(
            [
                0.0 if roll is None else roll * angle_scale,
                0.0 if pitch is None else pitch * angle_scale,
                0.0 if yaw is None else yaw * angle_scale,
            ]
        )
        if relative:
            position = current.position + supplied_position
            rotation = current.rotation @ Rotation.from_euler("xyz", supplied_angles).as_matrix()
        else:
            position = np.array(
                [
                    cx if x is None else supplied_position[0],
                    cy if y is None else supplied_position[1],
                    cz if z is None else supplied_position[2],
                ]
            )
            angles = np.array(
                [
                    cr if roll is None else supplied_angles[0],
                    cp if pitch is None else supplied_angles[1],
                    cyaw if yaw is None else supplied_angles[2],
                ]
            )
            rotation = Rotation.from_euler("xyz", angles).as_matrix()
        target = Pose(position, rotation)
        speed_m = None if speed is None else speed * 0.001
        acceleration_m = None if mvacc is None else mvacc * 0.001
        return self.move_linear(
            target,
            orientation_mode=orientation_mode,
            speed=speed_m,
            acceleration=acceleration_m,
            wait=wait,
        )

    def start_joint_stream(
        self,
        *,
        frequency_hz: float = DEFAULT_TELEOP_STREAM_FREQUENCY_HZ,
        max_speed: float | Mapping[str, float] | None = None,
        max_acceleration: float | Mapping[str, float] | None = None,
    ) -> dict[str, float]:
        """Start guarded joint streaming and return its measured start baseline.

        The returned mapping is a copy of the exact baseline captured and
        validated atomically by the MotionController. Existing callers may
        ignore it; follower callers should use it instead of taking another
        measurement after stream startup.
        """
        if getattr(self.tool, "is_moving", False):
            self._stop_tool(wait=True)
        return self.motion.start_joint_stream(
            frequency_hz=frequency_hz,
            max_speed=max_speed,
            max_acceleration=max_acceleration,
            tcp=self.active_tcp,
        )

    def stream_joint_target(
        self,
        positions: Mapping[str, float],
        *,
        gripper: float | None = None,
        gripper_speed_raw: int | None = None,
    ) -> MotionResult:
        """Send one guarded streaming target while a joint stream is active."""
        return self.motion.stream_joint_target(
            positions, gripper=gripper, gripper_speed_raw=gripper_speed_raw
        )

    def stop_joint_stream(self, *, hold: bool = True) -> None:
        """End continuous streaming and optionally hold the measured pose."""
        self.motion.stop_joint_stream(hold=hold)

    @overload
    def play_trajectory(
        self,
        trajectory: Trajectory,
        *,
        speed_scale: float = ...,
        move_to_start: bool = ...,
        gripper_speed_raw: int | None = ...,
        gripper_acceleration_raw: int | None = ...,
        wait: Literal[True] = ...,
        joint_only: bool = ...,
    ) -> MotionResult: ...

    @overload
    def play_trajectory(
        self,
        trajectory: Trajectory,
        *,
        speed_scale: float = ...,
        move_to_start: bool = ...,
        gripper_speed_raw: int | None = ...,
        gripper_acceleration_raw: int | None = ...,
        wait: Literal[False],
        joint_only: bool = ...,
    ) -> MotionHandle[MotionResult]: ...

    @overload
    def play_trajectory(
        self,
        trajectory: Trajectory,
        *,
        speed_scale: float = ...,
        move_to_start: bool = ...,
        gripper_speed_raw: int | None = ...,
        gripper_acceleration_raw: int | None = ...,
        wait: bool,
        joint_only: bool = ...,
    ) -> MotionResult | MotionHandle[MotionResult]: ...

    def play_trajectory(
        self,
        trajectory: Trajectory,
        *,
        speed_scale: float = 1.0,
        move_to_start: bool = True,
        gripper_speed_raw: int | None = None,
        gripper_acceleration_raw: int | None = None,
        wait: bool = True,
        joint_only: bool = False,
    ) -> MotionResult | MotionHandle[MotionResult]:
        """Replay a guarded trajectory; joint_only never writes gripper goals."""
        self.require_artifact_calibration(
            trajectory.metadata,
            artifact_label="recorded trajectory",
        )
        if getattr(self.tool, "is_moving", False):
            self._stop_tool(wait=True)
        return self.motion.play_trajectory(
            trajectory,
            speed_scale=speed_scale,
            move_to_start=move_to_start,
            tcp=self.active_tcp,
            gripper_speed_raw=gripper_speed_raw,
            gripper_acceleration_raw=gripper_acceleration_raw,
            wait=wait,
            joint_only=joint_only,
        )

    def diagnostics(self):
        return self.backend.diagnostics()
