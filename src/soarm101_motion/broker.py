"""Narrow HTTP broker for bounded SO-ARM101 agent capabilities.

The broker is intentionally a transport boundary, not a second robot-control stack.
The default physical path delegates to the bounded agent CLI. Opt-in native SDK
actions reuse one guarded SDK session with private supervisor/watchdog control.
Calibration, motion validation, HOLD and device policy remain owned by the SDK.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import hmac
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import uuid
from dataclasses import asdict, dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import MappingProxyType
from typing import TYPE_CHECKING, Callable, Mapping, Sequence, Union, cast

from soarm101_motion.broker_sdk import SDKAgentExecutor
from soarm101_motion.broker_watchdog import BrokerWatchdog
from soarm101_motion.replay_policy import ReplayPolicy
from soarm101_motion.replay_snapshot import load_pinned_recording
from soarm101_motion.simulated_replay import ReplayExecutionError, replay_simulated_recording
from soarm101_motion.agent_control import AgentAuthorityStore
from soarm101_motion.capability_profile import CapabilityProfile, ProfileError
from soarm101_motion.config import SOARM101Config, rate_within_ceiling
from soarm101_motion.exceptions import SOARM101Error
from soarm101_motion.constants import (
    DEFAULT_MAX_JOINT_ACCEL_DEG_S2,
    DEFAULT_MAX_JOINT_SPEED_DEG_S,
    DEFAULT_MAX_LINEAR_ACCEL_MM_S2,
    DEFAULT_MAX_LINEAR_SPEED_MM_S,
    DEFAULT_MAX_TOOL_ANGULAR_ACCEL_DEG_S2,
    DEFAULT_MAX_TOOL_ANGULAR_SPEED_DEG_S,
)

if TYPE_CHECKING:
    from soarm101_motion.choreography import ChoreographyPolicy, JointChoreography, JointTarget
    from soarm101_motion.live_stream import JointEnvelope, LiveJointStream

    # Operator-pinned catalog entries: programs, startup/named targets, live envelopes.
    TrustedProgram = Union[JointChoreography, JointTarget, JointEnvelope]


DEFAULT_BROKER_HOST = "127.0.0.1"


def load_trusted_choreography_catalog(
    path: Path,
) -> tuple[ChoreographyPolicy, dict[str, TrustedProgram]]:
    """Load the typed immutable trusted choreography catalog used by broker entry points."""
    if path.stat().st_size > 262144:
        raise ValueError("trusted choreography catalog exceeds 256 KiB")
    from soarm101_motion.choreography import ChoreographyPolicy, JointChoreography, JointFrame
    catalog_doc = json.loads(path.read_text(encoding="utf-8"))
    if (not isinstance(catalog_doc, dict) or not {"policy", "programs"} <= set(catalog_doc)
            or set(catalog_doc) - {"policy", "programs", "startup_target", "targets", "envelopes"}):
        raise ValueError("trusted choreography catalog requires policy and programs only")
    policy_doc = catalog_doc["policy"]
    if not isinstance(policy_doc, dict) or set(policy_doc) - {
        "robot_id", "calibration_id", "allowed_revisions", "max_duration_s",
        "max_samples", "max_start_error_rad", "max_speed_deg_s",
        "max_acceleration_deg_s2", "allow_physical_trial", "target_timing",
    }:
        raise ValueError("invalid trusted choreography policy fields")
    policy_doc = dict(policy_doc)
    policy_doc["allowed_revisions"] = tuple(policy_doc.get("allowed_revisions", ()))
    policy = ChoreographyPolicy(**policy_doc)
    if not isinstance(catalog_doc["programs"], list):
        raise ValueError("trusted choreography programs must be a list")
    programs: dict[str, TrustedProgram] = {}
    for item in catalog_doc["programs"]:
        if not isinstance(item, dict) or set(item) != {"name", "robot_id", "calibration_id", "revision", "frames"}:
            raise ValueError("invalid choreography program fields")
        if not isinstance(item["frames"], list):
            raise ValueError("choreography frames must be a list")
        frames = tuple(JointFrame(frame["at_s"], tuple(frame["joints_rad"])) for frame in item["frames"] if isinstance(frame, dict) and set(frame) == {"at_s", "joints_rad"})
        if len(frames) != len(item["frames"]):
            raise ValueError("invalid choreography frame fields")
        program = JointChoreography(item["name"], item["robot_id"], item["calibration_id"], frames, item["revision"])
        if program.name in programs:
            raise ValueError("duplicate trusted choreography name")
        programs[program.name] = program
    if "startup_target" in catalog_doc:
        from soarm101_motion.choreography import JointTarget
        item = catalog_doc["startup_target"]
        if not isinstance(item, dict) or set(item) != {"name", "robot_id", "calibration_id", "revision", "joints_rad"}:
            raise ValueError("invalid trusted startup target fields")
        target = JointTarget(item["name"], item["robot_id"], item["calibration_id"], tuple(item["joints_rad"]), item["revision"])
        if (target.name != "wake_to_neutral" or target.name in programs
                or target.robot_id != policy.robot_id or target.calibration_id != policy.calibration_id):
            raise ValueError("startup target identity mismatch")
        programs[target.name] = target
    targets = catalog_doc.get("targets", [])
    if not isinstance(targets, list):
        raise ValueError("trusted targets must be a list")
    for item in targets:
        from soarm101_motion.choreography import JointTarget
        if not isinstance(item, dict) or set(item) != {"name", "robot_id", "calibration_id", "revision", "joints_rad"}:
            raise ValueError("invalid trusted target fields")
        target = JointTarget(item["name"], item["robot_id"], item["calibration_id"], tuple(item["joints_rad"]), item["revision"])
        if (target.name in programs or target.robot_id != policy.robot_id
                or target.calibration_id != policy.calibration_id):
            raise ValueError("trusted target duplicate or identity mismatch")
        programs[target.name] = target
    envelopes = catalog_doc.get("envelopes", [])
    if not isinstance(envelopes, list):
        raise ValueError("trusted envelopes must be a list")
    for item in envelopes:
        from soarm101_motion.live_stream import JointEnvelope
        if not isinstance(item, dict) or set(item) != {
                "name", "robot_id", "calibration_id", "revision", "center_rad", "max_offset_rad"}:
            raise ValueError("invalid trusted envelope fields")
        envelope = JointEnvelope(item["name"], item["robot_id"], item["calibration_id"],
                                 tuple(item["center_rad"]), tuple(item["max_offset_rad"]),
                                 item["revision"])
        if (envelope.name in programs or envelope.robot_id != policy.robot_id
                or envelope.calibration_id != policy.calibration_id):
            raise ValueError("trusted envelope duplicate or identity mismatch")
        programs[envelope.name] = envelope
    if set(policy.allowed_revisions) != {program.revision for program in programs.values()}:
        raise ValueError("trusted choreography catalog revisions must exactly match policy pins")
    return policy, programs
DEFAULT_BROKER_PORT = 8765

# Trusted-host-only physical STOP qualifications. These are not public broker
# capabilities: the regular broker CLI still rejects SDK motion POST routes.
# Keep the fixed single-joint envelope here so the example and the server
# cannot drift apart.
PHYSICAL_SHORT_STOP_JOINT = "shoulder_pan"
PHYSICAL_SHORT_STOP_DELTA_DEG = 8.0
_PHYSICAL_TRIAL_COMMON_TOOLS = frozenset({
    "robot_health", "robot_capabilities", "robot_state", "stop",
})
_PHYSICAL_TRIAL_POSE_TOOLS = _PHYSICAL_TRIAL_COMMON_TOOLS | {"go_pose", "sleep"}
# Joint-only canonical Sleep PREP precedes exactly one pan move. The
# profile alone never authorizes an arbitrary sequence of these actions.
_PHYSICAL_TRIAL_SHORT_TOOLS = _PHYSICAL_TRIAL_COMMON_TOOLS | {"jog_joint", "sleep"}
# Separately approved one-shot saved Overhead trial: no Sleep or other pose
# and no automatic return. Exact payload and phases are enforced below.
_PHYSICAL_TRIAL_OVERHEAD_SINGLE_TOOLS = _PHYSICAL_TRIAL_COMMON_TOOLS | {"go_pose"}
DEFAULT_EVENT_PATH = Path.home() / ".local" / "state" / "soarm101" / "broker" / "events.jsonl"


class BrokerCommandError(RuntimeError):
    """A bounded agent command was rejected or failed."""


@dataclass(frozen=True)
class BrokerResponse:
    status: int
    body: dict[str, object]


@dataclass(frozen=True, slots=True)
class AgentMotionRates:
    """Operator-pinned rate ceilings shared by every agent movement route."""

    joint_speed_deg_s: float = 8.0
    joint_acceleration_deg_s2: float = 25.0
    cartesian_speed_mm_s: float = 10.0
    cartesian_acceleration_mm_s2: float = 40.0
    gripper_speed_raw: int = 250
    gripper_acceleration_raw: int = 20

    _ACTION_FIELDS = {
        "go_pose": ("joint_speed_deg_s", "joint_acceleration_deg_s2",
                    "gripper_speed_raw", "gripper_acceleration_raw"),
        "joint": ("joint_speed_deg_s", "joint_acceleration_deg_s2"),
        "jog": ("cartesian_speed_mm_s", "cartesian_acceleration_mm_s2"),
        "gripper": ("gripper_speed_raw", "gripper_acceleration_raw"),
        "sleep": ("joint_speed_deg_s", "joint_acceleration_deg_s2",
                  "gripper_speed_raw", "gripper_acceleration_raw"),
        "sleep_up": ("joint_speed_deg_s", "joint_acceleration_deg_s2",
                     "gripper_speed_raw", "gripper_acceleration_raw"),
    }

    _REQUEST_FIELDS = {
        "joint_speed_deg_s": ("speed_deg_s", "--speed-deg-s"),
        "joint_acceleration_deg_s2": ("acceleration_deg_s2", "--acceleration-deg-s2"),
        "cartesian_speed_mm_s": ("speed_mm_s", "--speed-mm-s"),
        "cartesian_acceleration_mm_s2": ("acceleration_mm_s2", "--acceleration-mm-s2"),
        "gripper_speed_raw": ("gripper_speed_raw", "--gripper-speed-raw"),
        "gripper_acceleration_raw": ("gripper_acceleration_raw", "--gripper-acceleration-raw"),
    }

    def selected(self, action: str, request: Mapping[str, object]) -> dict[str, float | int]:
        """Resolve optional lower requested rates under pinned trusted-host limits."""
        names = self._ACTION_FIELDS.get(action, ())
        allowed = {self._REQUEST_FIELDS[name][0] for name in names}
        unexpected = set(request) & {
            spec[0] for spec in self._REQUEST_FIELDS.values()
        } - allowed
        if unexpected:
            raise ValueError(f"{action} does not support motion rate fields {sorted(unexpected)}")
        result: dict[str, float | int] = {}
        for name in names:
            key, _ = self._REQUEST_FIELDS[name]
            ceiling = getattr(self, name)
            raw = request.get(key, ceiling)
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                raise ValueError(f"{key} must be a finite positive number")
            value = float(raw)
            if not math.isfinite(value) or value <= 0 or value > ceiling:
                raise ValueError(f"{key} must be within (0, {ceiling:g}]")
            if name.startswith("gripper_"):
                if type(raw) is not int:
                    raise ValueError(f"{key} must be a positive integer")
                result[key] = raw
            else:
                result[key] = value
        return result

    def arguments(self, action: str, request: Mapping[str, object]) -> list[str]:
        selected = self.selected(action, request)
        result: list[str] = []
        for key, value in selected.items():
            attr = next(name for name, (field, _) in self._REQUEST_FIELDS.items()
                        if field == key)
            result.extend([self._REQUEST_FIELDS[attr][1], f"{value:g}"])
        return result

    def validated(self, config: SOARM101Config) -> "AgentMotionRates":
        limits = config.motion_limits_human
        ceilings = {
            "joint_speed_deg_s": limits["max_joint_speed_deg_s"],
            "joint_acceleration_deg_s2": limits["max_joint_acceleration_deg_s2"],
            "cartesian_speed_mm_s": limits["max_linear_speed_mm_s"],
            "cartesian_acceleration_mm_s2": limits["max_linear_acceleration_mm_s2"],
        }
        for name, ceiling in ceilings.items():
            value = getattr(self, name)
            if isinstance(value, bool) or not rate_within_ceiling(float(value), ceiling):
                raise ValueError(
                    f"{name} must be finite, positive and at most {ceiling:g}"
                )
        for name, maximum in (("gripper_speed_raw", 3400),
                              ("gripper_acceleration_raw", 254)):
            value = getattr(self, name)
            if type(value) is not int or not 1 <= value <= maximum:
                raise ValueError(f"{name} must be an integer in [1, {maximum}]")
        return self


class AgentCommandExecutor:
    """Invoke only the bounded agent namespace under the broker's motion policy."""

    _MOTION_LIMIT_COMMANDS = frozenset(
        {
            "capabilities",
            "state",
            "go-pose",
            "joint",
            "jog",
            "gripper",
            "sleep",
            "sleep-up",
            "sleep_up",
            "stop",
        }
    )

    def __init__(
        self,
        *,
        robot_id: str = "so101",
        config: SOARM101Config | None = None,
        rates: AgentMotionRates | None = None,
    ) -> None:
        self.config = config or SOARM101Config(robot_id=str(robot_id))
        self.robot_id = self.config.robot_id
        self.rates = (rates or AgentMotionRates()).validated(self.config)

    def _motion_limit_arguments(self) -> list[str]:
        limits = self.config.motion_limits_human
        return [
            "--max-joint-speed-deg-s",
            f"{min(limits['max_joint_speed_deg_s'], self.rates.joint_speed_deg_s):g}",
            "--max-joint-acceleration-deg-s2",
            f"{min(limits['max_joint_acceleration_deg_s2'], self.rates.joint_acceleration_deg_s2):g}",
            "--max-linear-speed-mm-s",
            f"{min(limits['max_linear_speed_mm_s'], self.rates.cartesian_speed_mm_s):g}",
            "--max-linear-acceleration-mm-s2",
            f"{min(limits['max_linear_acceleration_mm_s2'], self.rates.cartesian_acceleration_mm_s2):g}",
            "--max-tool-angular-speed-deg-s",
            f"{limits['max_tool_angular_speed_deg_s']:g}",
            "--max-tool-angular-acceleration-deg-s2",
            f"{limits['max_tool_angular_acceleration_deg_s2']:g}",
        ]

    def run(self, arguments: Sequence[str]) -> dict[str, object]:
        bounded_arguments = list(arguments)
        if bounded_arguments:
            action = bounded_arguments[0].replace("-", "_")
            # Broker callers can append selected rate arguments after
            # authorization; parse only known rate switches and revalidate.
            request_rates: dict[str, float | int] = {}
            for name in self.rates._ACTION_FIELDS.get(action, ()):
                key, flag = self.rates._REQUEST_FIELDS[name]
                if flag in bounded_arguments:
                    index = bounded_arguments.index(flag)
                    if index + 1 >= len(bounded_arguments):
                        raise BrokerCommandError(f"missing {flag} value")
                    raw = bounded_arguments[index + 1]
                    try:
                        request_rates[key] = (int(raw) if name.startswith("gripper_") else float(raw))
                    except ValueError as exc:
                        raise BrokerCommandError(f"invalid {flag} value") from exc
            validated = self.rates.selected(action, request_rates)
            for name in self.rates._ACTION_FIELDS.get(action, ()):
                key, flag = self.rates._REQUEST_FIELDS[name]
                if flag not in bounded_arguments:
                    bounded_arguments.extend([flag, f"{validated[key]:g}"])
            if bounded_arguments[0] in self._MOTION_LIMIT_COMMANDS:
                bounded_arguments.extend(self._motion_limit_arguments())
        command = [
            sys.executable,
            "-m",
            "soarm101_motion.cli.main",
            "agent",
            *bounded_arguments,
        ]
        try:
            completed = subprocess.run(
                command,
                check=False,
                capture_output=True,
                text=True,
                timeout=120.0,
            )
        except subprocess.TimeoutExpired as exc:
            raise BrokerCommandError(
                "bounded agent command exceeded the 120 second broker timeout"
            ) from exc
        stdout = completed.stdout.strip()
        stderr = completed.stderr.strip()
        if completed.returncode != 0:
            detail = stderr or stdout or f"agent command exited {completed.returncode}"
            raise BrokerCommandError(detail)
        if not stdout:
            return {}
        try:
            payload = json.loads(stdout)
        except json.JSONDecodeError as exc:
            raise BrokerCommandError(
                f"bounded agent command returned non-JSON output: {stdout[:200]!r}"
            ) from exc
        if not isinstance(payload, dict):
            raise BrokerCommandError("bounded agent command JSON root must be an object")
        return payload


def validate_physical_agent_policy(profile: CapabilityProfile | None, rates: AgentMotionRates) -> None:
    """Experimental rollout only: observations and small joint-space actions."""
    permitted = {"robot_health", "robot_capabilities", "robot_state", "capture_camera",
                 "jog_joint", "stop"}
    if profile is None or not {"robot_capabilities", "robot_state", "jog_joint"}.issubset(
        profile.allowed_tools
    ) or not profile.allowed_tools.issubset(permitted):
        raise ValueError("physical SDK profile requires state, capabilities and bounded joint tools only")
    if (profile.max_joint_delta_deg is None or profile.max_joint_delta_deg > 2
            or profile.max_model_jog_mm is not None):
        raise ValueError("physical SDK profile requires a joint delta cap at most 2 degrees")
    if rates.joint_speed_deg_s > 8 or rates.joint_acceleration_deg_s2 > 25:
        raise ValueError("physical SDK agent rates are capped at 8 deg/s and 25 deg/s^2")


class RobotBrokerService:
    """Serialize and audit a narrow set of agent-safe robot/camera requests."""

    def __init__(
        self,
        *,
        executor: AgentCommandExecutor | SDKAgentExecutor | None = None,
        token: str,
        event_path: str | Path = DEFAULT_EVENT_PATH,
        profile: CapabilityProfile | None = None,
        allow_simulated_sdk_posts: bool = False,
        allow_physical_sdk_trial: bool = False,
        allow_physical_sdk_actions: bool = False,
        watchdog_timeout_s: float | None = None,
        catalog_paths: tuple[Path, Path, Path] | None = None,
        replay_policy: ReplayPolicy | None = None,
        trusted_host_token: str | None = None,
        choreography_policy: ChoreographyPolicy | None = None,
        choreography_catalog: Mapping[str, TrustedProgram] | None = None,
    ) -> None:
        if allow_simulated_sdk_posts and not (
            isinstance(executor, SDKAgentExecutor) and executor.simulation
        ):
            raise ValueError(
                "simulated SDK POST tests require an explicitly simulated SDK executor"
            )
        if allow_physical_sdk_trial and not (
            isinstance(executor, SDKAgentExecutor) and executor.physical_trial
            and not executor.simulation
        ):
            raise ValueError("physical trial requires a real explicitly provisioned SDK executor")
        if allow_simulated_sdk_posts and allow_physical_sdk_trial:
            raise ValueError("cannot combine simulated and physical broker modes")
        if allow_physical_sdk_actions:
            if not (isinstance(executor, SDKAgentExecutor) and executor.physical_actions
                    and not allow_simulated_sdk_posts and not allow_physical_sdk_trial):
                raise ValueError("physical SDK actions require an exclusive physical executor")
            validate_physical_agent_policy(profile, executor.rates)
            if watchdog_timeout_s is None:
                raise ValueError("physical SDK actions require a trusted supervisor watchdog")
        if watchdog_timeout_s is not None and not (
            isinstance(executor, SDKAgentExecutor)
            and (allow_simulated_sdk_posts or allow_physical_sdk_actions
                 or executor.operator_choreography_only)
        ):
            raise ValueError("watchdog requires a persistent SDK action broker")
        physical_short_stop_trial = False
        physical_overhead_single_trial = False
        if allow_physical_sdk_trial:
            if profile is None or profile.allowed_cameras:
                raise ValueError("physical trial requires a restricted camera-free profile")
            physical_short_stop_trial = (
                profile.allowed_tools == _PHYSICAL_TRIAL_SHORT_TOOLS
                and profile.max_joint_delta_deg == PHYSICAL_SHORT_STOP_DELTA_DEG
                and profile.max_model_jog_mm is None
            )
            physical_pose_trial = (
                profile.allowed_tools == _PHYSICAL_TRIAL_POSE_TOOLS
                and profile.max_joint_delta_deg is None
                and profile.max_model_jog_mm is None
            )
            physical_overhead_single_trial = (
                profile.allowed_tools == _PHYSICAL_TRIAL_OVERHEAD_SINGLE_TOOLS
                and profile.max_joint_delta_deg is None
                and profile.max_model_jog_mm is None
            )
            if not (physical_short_stop_trial or physical_pose_trial
                    or physical_overhead_single_trial):
                raise ValueError(
                    "physical trial profile must be an approved short-pan, "
                    "historical pose, or one-shot saved Overhead STOP set"
                )
        if not str(token):
            raise ValueError("broker token cannot be empty")
        if profile is not None and "list_assets" in profile.allowed_tools and catalog_paths is None:
            raise ValueError("asset catalog grant requires operator-selected library paths")
        if catalog_paths is not None:
            if profile is None or "list_assets" not in profile.allowed_tools:
                raise ValueError("asset catalog requires an explicit profile grant")
            pose_path, trajectory_root, sequence_path = catalog_paths
            if not pose_path.is_file() or not trajectory_root.is_dir() or not sequence_path.is_file():
                raise ValueError("catalog paths must identify existing operator-selected libraries")
            catalog_paths = tuple(path.resolve() for path in catalog_paths)  # type: ignore[assignment]
        replay_granted = profile is not None and bool(
            {"replay_recording", "replay_sequence"} & profile.allowed_tools
        )
        if replay_granted or replay_policy is not None:
            if not (replay_granted and replay_policy is not None and catalog_paths is not None
                    and isinstance(executor, SDKAgentExecutor) and executor.simulation
                    and executor.simulation_actions and allow_simulated_sdk_posts
                    and not allow_physical_sdk_trial and not allow_physical_sdk_actions
                    and watchdog_timeout_s is not None and profile is not None
                    and "stop" in profile.allowed_tools):
                raise ValueError("replay requires explicit grant, pinned policy, libraries, "
                                 "STOP and supervised SDK simulation actions only")
            if (replay_policy.robot_id != executor.robot_id
                    or replay_policy.calibration_id != "simulation"):
                raise ValueError("replay policy does not match simulated SDK identity")
        self.executor = executor or AgentCommandExecutor()
        # Native physical POST is an explicit attended joint-only opt-in.
        # The default broker path and fixed qualification trials stay separate.
        self._allow_simulated_sdk_posts = allow_simulated_sdk_posts
        self._allow_physical_sdk_trial = allow_physical_sdk_trial
        self._allow_physical_sdk_actions = allow_physical_sdk_actions
        self._physical_short_stop_trial = physical_short_stop_trial
        self._physical_overhead_single_trial = physical_overhead_single_trial
        # One motion from the measured pose directly to saved Overhead;
        # the local operator must confirm it, and no second move is permitted.
        self._physical_overhead_phase = (
            "ready" if physical_overhead_single_trial else None
        )
        # This trusted trial progresses one way only: Sleep -> pan -> STOP.
        # It is not a second unrestricted physical broker.
        self._physical_short_phase = (
            "await_sleep" if physical_short_stop_trial else None
        )
        self.token = str(token)
        self.event_path = Path(event_path).expanduser()
        self._replay_durable_ids: dict[str, dict[str, object]] = {}
        self._replay_quarantined = self._read_replay_quarantine()
        self.profile = profile if profile is not None else CapabilityProfile.full()
        self._catalog_paths = catalog_paths
        self._replay_policy = replay_policy
        self._replay_policy_sha256 = (
            hashlib.sha256(json.dumps(asdict(replay_policy), sort_keys=True,
                                      separators=(",", ":")).encode()).hexdigest()
            if replay_policy is not None else None
        )
        # Process/session lifetime retention, no eviction or retry. Refuse new
        # identities at capacity; a new SDK session rejects old session IDs.
        self._replay_requests: dict[str, tuple[dict[str, object], BrokerResponse | None]] = {}
        self._replay_lock = threading.Lock()
        self._trusted_stop_responses: dict[str, BrokerResponse] = {}
        self._profile_provenance = self.profile.public()
        self._operation_lock = threading.Lock()
        self._live_stream: LiveJointStream | None = None
        # Native-session queued actions admitted before STOP must never run
        # after it, even if an action was waiting for this dispatch lock.
        self._sdk_stop_epoch = 0
        self._sdk_epoch_lock = threading.Lock()
        self._event_lock = threading.Lock()
        self.watchdog: BrokerWatchdog | None = None
        # Private, separately authenticated host interface. This catalog is
        # copied once at service construction and never derived from requests.
        self.trusted_host_token = trusted_host_token
        self._choreography_policy = choreography_policy
        self._choreography_catalog: Mapping[str, TrustedProgram] = MappingProxyType(
            dict(choreography_catalog or {})
        )
        if trusted_host_token is not None:
            from soarm101_motion.choreography import ChoreographyPolicy, JointChoreography
            trusted_executor_mode = (
                isinstance(executor, SDKAgentExecutor)
                and watchdog_timeout_s is not None
                and (
                    (allow_simulated_sdk_posts and executor.simulation
                     and executor.simulation_actions)
                    or (allow_physical_sdk_actions and executor.physical_actions
                        and not executor.simulation)
                    or (getattr(executor, "operator_choreography_only", False)
                        and executor.physical_actions and not executor.simulation)
                )
            )
            if (not trusted_host_token or trusted_host_token == token
                    or not trusted_executor_mode):
                raise ValueError(
                    "trusted choreography requires a distinct token and a supervised "
                    "SDK simulation or explicitly provisioned physical-actions executor"
                )
            if not isinstance(choreography_policy, ChoreographyPolicy) or not self._choreography_catalog:
                raise ValueError("trusted choreography interface requires an immutable policy and catalog")
            if (isinstance(executor, SDKAgentExecutor) and executor.physical_actions
                    and not choreography_policy.allow_physical_trial):
                raise ValueError("physical trusted choreography requires explicit policy allow_physical_trial")
            if (isinstance(executor, SDKAgentExecutor) and executor.simulation
                    and not executor.simulation_actions):
                raise ValueError("trusted simulation choreography requires supervised SDK simulation actions")
            for name, program in self._choreography_catalog.items():
                if isinstance(program, JointChoreography):
                    if name != program.name:
                        raise ValueError("trusted catalog keys must exactly match choreography names")
                    choreography_policy.require(program)
                else:
                    from soarm101_motion.choreography import JointTarget
                    from soarm101_motion.live_stream import JointEnvelope
                    if (not isinstance(program, (JointTarget, JointEnvelope))
                            or program.name != name or program.robot_id != choreography_policy.robot_id
                            or program.calibration_id != choreography_policy.calibration_id
                            or program.revision not in choreography_policy.allowed_revisions):
                        raise ValueError("invalid pinned startup target")
        elif choreography_policy is not None or choreography_catalog:
            raise ValueError("choreography policy/catalog require trusted-host authentication")
        if watchdog_timeout_s is not None:
            assert isinstance(self.executor, SDKAgentExecutor)
            self.watchdog = BrokerWatchdog(
                timeout_s=watchdog_timeout_s,
                validate=self.executor.validate_supervision, trip=self._watchdog_trip,
            )
            self.executor.motion_guard = self.watchdog.check

    def _watchdog_trip(self, reason: str) -> None:
        # Terminal admission fence first, then use the SAME independent native
        # STOP as the human supervisor. No competing motor-control path.
        assert isinstance(self.executor, SDKAgentExecutor)
        error = RuntimeError(f"broker watchdog: {reason}")
        self.executor._fault(error)
        try:
            response = self._execute(
                request_id=uuid.uuid4().hex, action="stop", request={}, arguments=[],
            )
            result = response.body.get("result", {})
            if not isinstance(result, dict):
                result = {}
            confirmed = response.status == HTTPStatus.OK and bool(
                result.get("completed") and result.get("holding")
            )
            self._record(
                request_id=uuid.uuid4().hex, action="watchdog_trip",
                request={"reason": reason}, ok=confirmed, duration_s=0,
                result=result, error=None if confirmed else str(response.body.get("error")),
            )
        finally:
            if not self.executor.operator_choreography_only:
                self.executor._revoke_authority()
            self.executor._fault(error)


    def authorized(self, authorization: str | None) -> bool:
        if authorization is None:
            return False
        return hmac.compare_digest(authorization, f"Bearer {self.token}")

    def trusted_host_authorized(self, authorization: str | None) -> bool:
        return bool(self.trusted_host_token and authorization and hmac.compare_digest(
            authorization, f"Bearer {self.trusted_host_token}"))

    def _operator_stop_available(self) -> bool:
        return (isinstance(self.executor, SDKAgentExecutor)
                and self.executor.operator_choreography_only
                and self.executor.physical_actions and not self.executor.simulation
                and self.watchdog is not None)

    def dispatch_trusted_host(self, method: str, path: str,
                              payload: Mapping[str, object]) -> BrokerResponse:
        """Exact-name/revision trusted-host entry; never part of agent routing."""
        if method.upper() == "GET" and path == "/v1/trusted/catalog":
            return BrokerResponse(HTTPStatus.OK, {"ok": True, "result": {
                "programs": [
                    {"name": name, "revision": program.revision,
                     "duration_s": program.frames[-1].at_s}
                    for name, program in sorted(self._choreography_catalog.items())
                    if hasattr(program, "frames")
                ],
                **({"startup_target": {"name": "wake_to_neutral", "revision": self._choreography_catalog["wake_to_neutral"].revision}}
                   if "wake_to_neutral" in self._choreography_catalog and not hasattr(self._choreography_catalog["wake_to_neutral"], "frames") else {})
                , "targets": [{"name": name, "revision": target.revision}
                    for name, target in sorted(self._choreography_catalog.items())
                    if not hasattr(target, "frames") and not hasattr(target, "max_offset_rad")],
                "envelopes": [{"name": name, "revision": item.revision,
                               "max_offset_rad": list(item.max_offset_rad)}
                    for name, item in sorted(self._choreography_catalog.items())
                    if hasattr(item, "max_offset_rad")],
            }})
        if path.startswith("/v1/trusted/stream"):
            return self._dispatch_live_stream(method, path, payload)
        if method.upper() != "POST" or path not in {
            "/v1/trusted/choreography", "/v1/trusted/target", "/v1/trusted/stop",
            "/v1/trusted/cancel",
        }:
            return BrokerResponse(HTTPStatus.NOT_FOUND, {"ok": False, "error": "unknown trusted endpoint"})
        expected = ({"request_id"} if path.endswith(("stop", "cancel"))
                    else {"request_id", "name", "revision"})
        if set(payload) != expected:
            return BrokerResponse(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "unexpected trusted request fields"})
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,80}", request_id):
            return BrokerResponse(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "bounded request_id required"})
        if path.endswith("stop"):
            return self._dispatch_trusted_stop(request_id)
        if path.endswith("cancel"):
            return self._dispatch_trusted_cancel(request_id)
        identity = dict(payload)
        # Share the existing bounded per-session idempotency table used by
        # trusted replay requests, including cross-operation ID collision fencing.
        with self._replay_lock:
            prior = self._replay_requests.get(request_id)
            if prior is not None:
                if prior[0] != identity:
                    return BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "error": "request_id reused with different request"})
                return prior[1] or BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "error": "request is still in progress"})
            if len(self._replay_requests) >= 1000:
                return BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "error": "broker request id capacity exhausted; restart requires operator reconciliation"})
            self._replay_requests[request_id] = (identity, None)
        started = time.monotonic()
        try:
            name, revision = payload.get("name"), payload.get("revision")
            if not isinstance(name, str) or not isinstance(revision, str):
                raise ValueError("exact choreography name and revision required")
            program = self._choreography_catalog.get(name)
            from soarm101_motion.choreography import JointChoreography, JointTarget
            expected_type = JointTarget if path.endswith("target") else JointChoreography
            if not isinstance(program, expected_type) or program.revision != revision:
                raise PermissionError("unknown or stale operator-pinned choreography")
            if not isinstance(self.executor, SDKAgentExecutor) or self.watchdog is None:
                raise PermissionError("persistent SDK executor/watchdog unavailable")
            with self._sdk_epoch_lock:
                epoch = self._sdk_stop_epoch
            with self._operation_lock:
                with self._sdk_epoch_lock:
                    if epoch != self._sdk_stop_epoch:
                        raise PermissionError("request cancelled by a newer STOP")
                from soarm101_motion.choreography import execute_trusted_choreography, execute_trusted_joint_target
                execute = cast(
                    "Callable[..., dict[str, object]]",
                    execute_trusted_joint_target if path.endswith("target") else execute_trusted_choreography,
                )
                result = execute(
                    self.executor, self.watchdog, self._choreography_policy, program,
                )
                with self._sdk_epoch_lock:
                    if epoch != self._sdk_stop_epoch:
                        raise PermissionError("completion superseded by STOP; outcome unknown")
            response = BrokerResponse(HTTPStatus.OK, {"ok": True, "request_id": request_id, "result": result})
        except (PermissionError, RuntimeError, ValueError, OSError, SOARM101Error) as exc:
            response = BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "request_id": request_id, "error": str(exc)})
        self._record(request_id=request_id,
            action="trusted_target" if path.endswith("target") else "trusted_choreography",
            request=identity, ok=response.body.get("ok") is True,
            duration_s=time.monotonic() - started,
            result=cast("Mapping[str, object] | None", response.body.get("result")),
            error=cast("str | None", response.body.get("error")))
        with self._replay_lock:
            self._replay_requests[request_id] = (identity, response)
        return response

    def _dispatch_trusted_stop(self, request_id: str) -> BrokerResponse:
        """STOP admission never depends on the motion request-ID table.

        A full table, or an ID already used by a motion request, must not keep
        STOP from the arm. Only a repeat of a finished STOP is answered from
        memory; the watchdog still allows one STOP latch per session.
        """
        prior = self._trusted_stop_responses.get(request_id)
        if prior is not None:
            return prior
        response = self._execute(request_id=request_id, action="stop", request={}, arguments=[])
        # A concurrent duplicate is refused by the one-shot latch; its refusal
        # must not replace the outcome of the STOP that ran.
        with self._replay_lock:
            if response.status == HTTPStatus.OK or (
                    request_id not in self._trusted_stop_responses
                    and len(self._trusted_stop_responses) < 1000):
                self._trusted_stop_responses[request_id] = response
        return response

    def _dispatch_trusted_cancel(self, request_id: str) -> BrokerResponse:
        """Soft cancel of the in-flight pinned program; trusted host only.

        NOT a STOP and not safety-rated: it asks the program to decelerate to a hold
        along its own validated path and may be ignored (the program then finishes).
        The in-flight program holds ``_operation_lock`` and the executor dispatch
        lock, so this takes neither, only records a request, and never uses the
        motion request-ID table. STOP always wins and is never delayed by this.
        """
        started = time.monotonic()
        try:
            if not isinstance(self.executor, SDKAgentExecutor) or self.watchdog is None:
                raise PermissionError("persistent SDK executor/watchdog unavailable")
            # status is read without check(): a cancel request must not itself trip
            # the watchdog or start STOP. A trip/STOP is terminal for the session.
            if self.watchdog.status["state"] in {"tripped", "stopped"}:
                raise PermissionError("STOP or watchdog trip already occurred; soft cancel refused")
            self.executor._require_active()
            arm = self.executor._session
            policy = self._choreography_policy
            accepted = bool(
                arm is not None and policy is not None
                and arm.motion.request_soft_cancel(
                    max_speed=math.radians(policy.max_speed_deg_s),
                    max_acceleration=math.radians(policy.max_acceleration_deg_s2),
                )
            )
            detail = (
                "soft cancel recorded; the program's own reply reports whether it was "
                "cancelled or finished" if accepted
                else "no pinned program is in flight (a live stream is ended with stream/close)"
            )
            response = BrokerResponse(HTTPStatus.OK, {
                "ok": True, "request_id": request_id,
                "result": {"accepted": accepted, "detail": detail},
            })
        except (PermissionError, RuntimeError, ValueError, OSError, SOARM101Error) as exc:
            response = BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "request_id": request_id, "error": str(exc)})
        self._record(request_id=request_id, action="trusted_cancel", request={"request_id": request_id},
                     ok=response.body.get("ok") is True, duration_s=time.monotonic() - started,
                     result=cast("Mapping[str, object] | None", response.body.get("result")),
            error=cast("str | None", response.body.get("error")))
        return response

    def _dispatch_live_stream(self, method: str, path: str,
                              payload: Mapping[str, object]) -> BrokerResponse:
        """Bounded live joint stream (``/v1/trusted/stream/...``); trusted host only.

        ``open``/``close`` are audited and serialised with choreographies;
        ``offsets`` is the high-rate setpoint call and is clamped to the pinned
        envelope. A stream and a pinned program never run at the same time.
        """
        from soarm101_motion.live_stream import JointEnvelope, LiveJointStream

        def reply(status: HTTPStatus, body: dict[str, object]) -> BrokerResponse:
            return BrokerResponse(status, body)

        def conflict(exc: BaseException) -> BrokerResponse:
            return reply(HTTPStatus.CONFLICT, {"ok": False, "error": str(exc)})

        stream = self._live_stream
        if method.upper() == "GET" and path == "/v1/trusted/stream":
            return reply(HTTPStatus.OK, {"ok": True, "result": stream.status() if stream else {"active": False}})
        if method.upper() != "POST" or path not in {
            "/v1/trusted/stream/open", "/v1/trusted/stream/offsets", "/v1/trusted/stream/close",
        }:
            return reply(HTTPStatus.NOT_FOUND, {"ok": False, "error": "unknown trusted endpoint"})
        if path.endswith("offsets"):
            if set(payload) != {"offsets_rad"}:
                return reply(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "unexpected trusted request fields"})
            if stream is None:
                return reply(HTTPStatus.CONFLICT, {"ok": False, "error": "live stream is not active"})
            try:
                return reply(HTTPStatus.OK, {"ok": True, "result": stream.set_offsets(cast("list[float]", payload["offsets_rad"]))})
            except ValueError as exc:
                return reply(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})
            except (PermissionError, RuntimeError) as exc:
                return conflict(exc)
        expected = {"request_id", "name", "revision"} if path.endswith("open") else {"request_id"}
        if set(payload) != expected:
            return reply(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "unexpected trusted request fields"})
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,80}", request_id):
            return reply(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "bounded request_id required"})
        started = time.monotonic()
        action = "trusted_stream_open" if path.endswith("open") else "trusted_stream_close"
        try:
            if not isinstance(self.executor, SDKAgentExecutor) or self.watchdog is None:
                raise PermissionError("persistent SDK executor/watchdog unavailable")
            with self._sdk_epoch_lock:
                epoch = self._sdk_stop_epoch
            with self._operation_lock:
                with self._sdk_epoch_lock:
                    if epoch != self._sdk_stop_epoch:
                        raise PermissionError("request cancelled by a newer STOP")
                if path.endswith("open"):
                    envelope = self._choreography_catalog.get(cast("str", payload.get("name")))
                    if (not isinstance(envelope, JointEnvelope)
                            or envelope.revision != payload.get("revision")):
                        raise PermissionError("unknown or stale operator-pinned envelope")
                    if self._live_stream is not None and self._live_stream.running:
                        raise PermissionError("a live stream is already open")
                    candidate = LiveJointStream(self.executor, self.watchdog,
                                                cast("ChoreographyPolicy", self._choreography_policy),
                                                envelope)
                    result = candidate.open()
                    self._live_stream = candidate
                else:
                    if self._live_stream is None:
                        result = {"active": False}
                    else:
                        result = self._live_stream.close()
                        self._live_stream = None
            response = BrokerResponse(HTTPStatus.OK, {"ok": True, "request_id": request_id, "result": result})
        except (PermissionError, RuntimeError, ValueError, OSError, SOARM101Error) as exc:
            response = BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "request_id": request_id, "error": str(exc)})
        self._record(request_id=request_id, action=action, request=dict(payload),
                     ok=response.body.get("ok") is True, duration_s=time.monotonic() - started,
                     result=cast("Mapping[str, object] | None", response.body.get("result")),
            error=cast("str | None", response.body.get("error")))
        return response

    @staticmethod
    def _number(payload: Mapping[str, object], key: str, default: float = 0.0) -> float:
        raw = payload.get(key, default)
        if isinstance(raw, bool) or not isinstance(raw, (int, float, str)):
            raise ValueError(f"{key} must be numeric")
        value = float(raw)
        if not (float("-inf") < value < float("inf")):
            raise ValueError(f"{key} must be finite")
        return value

    @staticmethod
    def _text(payload: Mapping[str, object], key: str) -> str:
        value = str(payload.get(key, "")).strip()
        if not value:
            raise ValueError(f"{key} is required")
        return value

    def _record(
        self,
        *,
        request_id: str,
        action: str,
        request: Mapping[str, object],
        ok: bool,
        duration_s: float,
        result: Mapping[str, object] | None = None,
        error: str | None = None,
    ) -> None:
        event = {
            "schema_version": 1,
            "request_id": request_id,
            "timestamp": time.time(),
            "action": action,
            "profile_sha256": self._profile_provenance["sha256"],
            "request": dict(request),
            "ok": ok,
            "duration_s": duration_s,
            "result": dict(result or {}),
            "error": error,
        }
        if self._replay_policy_sha256 is not None:
            event["replay_policy_sha256"] = self._replay_policy_sha256
        self.event_path.parent.mkdir(parents=True, exist_ok=True)
        line = (json.dumps(event, sort_keys=True) + "\n").encode("utf-8")
        with self._event_lock:
            with self.event_path.open("a+b") as handle:
                # Keep JSONL framing intact after a process died mid-record.
                # The scanner treats the damaged fragment as ambiguous until a
                # later confirmed STOP reconciliation record.
                handle.seek(0, os.SEEK_END)
                if handle.tell():
                    handle.seek(handle.tell() - 1)
                    if handle.read(1) != b"\n":
                        handle.seek(0, os.SEEK_END)
                        handle.write(b"\n")
                handle.write(line)
                handle.flush()
                os.fsync(handle.fileno())

    def _read_replay_quarantine(self) -> bool:
        """Recover ambiguous replay intents across broker process restarts."""
        if not self.event_path.exists():
            return False
        pending = False
        try:
            with self.event_path.open(encoding="utf-8", errors="replace") as handle:
                for line in handle:
                    try:
                        event = json.loads(line)
                    except (ValueError, TypeError):
                        pending = True
                        continue
                    if not isinstance(event, dict):
                        pending = True
                        continue
                    action = event.get("action")
                    if action == "replay_identity_reserved":
                        pending = True
                        request = event.get("request")
                        if isinstance(request, dict):
                            request_id = request.get("request_id")
                            if isinstance(request_id, str):
                                self._replay_durable_ids[request_id] = dict(request)
                    elif action == "replay_reconciled_stop":
                        pending = False
        except (OSError, UnicodeError, AttributeError):
            # A damaged journal cannot prove that no replay was in flight.
            return True
        return pending

    def _reserve_replay_identity(self, request_id: str, request: Mapping[str, object]) -> None:
        self._record(request_id=request_id, action="replay_identity_reserved", request=request,
                     ok=True, duration_s=0.0)
        self._replay_quarantined = True
        identity = request.get("request_id")
        if isinstance(identity, str):
            self._replay_durable_ids[identity] = dict(request)

    def _reconcile_replay_stop(self, request_id: str, request: Mapping[str, object]) -> None:
        self._record(request_id=request_id, action="replay_reconciled_stop", request=request,
                     ok=True, duration_s=0.0, result={"holding": True})
        self._replay_quarantined = False

    def _execute(
        self,
        *,
        request_id: str,
        action: str,
        request: Mapping[str, object],
        arguments: Sequence[str],
        expected_epoch: int | None = None,
    ) -> BrokerResponse:
        started = time.monotonic()
        stop_admitted = False
        if isinstance(self.executor, (AgentCommandExecutor, SDKAgentExecutor)):
            rates = self.executor.rates.selected(action, request)
            request = {**request, **rates}
            arguments = [*arguments, *self.executor.rates.arguments(action, request)]
        with self._sdk_epoch_lock:
            admitted_epoch = self._sdk_stop_epoch
        if expected_epoch is not None and expected_epoch != admitted_epoch:
            return BrokerResponse(
                status=HTTPStatus.CONFLICT,
                body={"ok": False, "request_id": request_id,
                      "error": "request cancelled by a newer STOP"},
            )
        try:
            if isinstance(self.executor, AgentCommandExecutor) and action == "stop":
                # The legacy CLI stop does not revoke the human agent lease.
                # Revoke BEFORE waiting behind a previous CLI action, so
                # future spawned commands cannot acquire fresh authority.
                # This alone cannot interrupt an already-running CLI move:
                # that requires the persistent SDK control-plane cutover.
                AgentAuthorityStore().clear()
            if isinstance(self.executor, SDKAgentExecutor) and action == "stop":
                if not (self._allow_simulated_sdk_posts or self._allow_physical_sdk_trial
                        or self._allow_physical_sdk_actions or self._operator_stop_available()):
                    raise PermissionError("native SDK STOP is not available in read-only preview")
                if self.watchdog is not None:
                    self.watchdog.begin_stop()
                    stop_admitted = True
                # An authorized STOP must not queue behind the synchronous
                # broker command lock. Invalidate previously admitted actions
                # even if the backend STOP itself raises.
                with self._sdk_epoch_lock:
                    self._sdk_stop_epoch += 1
                    if self._physical_short_stop_trial:
                        self._physical_short_phase = "stopped"
                    if self._physical_overhead_single_trial:
                        self._physical_overhead_phase = "stopped"
                result = self.executor.execute(action, request)
                if self.watchdog is not None:
                    self.watchdog.finish_stop(result=result)
            else:
                with self._operation_lock:
                    if self._physical_overhead_single_trial and action == "go_pose":
                        with self._sdk_epoch_lock:
                            if self._physical_overhead_phase != "ready":
                                raise PermissionError(
                                    "one-shot Overhead STOP trial denies replay "
                                    f"in phase {self._physical_overhead_phase}"
                                )
                            # Consume before touching the device, including on
                            # failure or an independent STOP racing the movement.
                            self._physical_overhead_phase = "pose_in_flight"
                    if self._physical_short_stop_trial and action in {"sleep", "joint"}:
                        with self._sdk_epoch_lock:
                            required = "await_sleep" if action == "sleep" else "ready"
                            if self._physical_short_phase != required:
                                raise PermissionError(
                                    f"short STOP trial action {action} denied in "
                                    f"phase {self._physical_short_phase}"
                                )
                            # Mark consumed BEFORE execution to reject retries
                            # even if hardware returns an error or STOP races.
                            self._physical_short_phase = (
                                "sleep_in_flight" if action == "sleep"
                                else "joint_in_flight"
                            )
                    if isinstance(self.executor, SDKAgentExecutor):
                        with self._sdk_epoch_lock:
                            if admitted_epoch != self._sdk_stop_epoch:
                                raise BrokerCommandError(
                                    "request cancelled by a newer STOP"
                                )
                        if (
                            action not in {"state", "capabilities"}
                            and not (self._allow_simulated_sdk_posts or self._allow_physical_sdk_trial
                        or self._allow_physical_sdk_actions)
                        ):
                            raise PermissionError("SDK preview currently permits only read-only routes")
                        if action == "replay_recording":
                            assert self._replay_policy is not None
                            assert self._catalog_paths is not None and self.watchdog is not None
                            from soarm101_motion.trajectories import TrajectoryLibrary
                            snapshot = load_pinned_recording(
                                self._replay_policy, str(request["asset_id"]),
                                TrajectoryLibrary(self.executor.robot_id, root=self._catalog_paths[1]),
                            )
                            result = replay_simulated_recording(
                                self.executor, self.watchdog, self._replay_policy, snapshot,
                                speed_scale=self._number(request, "speed_scale"),
                            )
                            result["broker_session"] = self.executor.session_evidence
                        elif action == "replay_sequence":
                            assert self._replay_policy is not None
                            assert self._catalog_paths is not None and self.watchdog is not None
                            from soarm101_motion.poses import PoseLibrary
                            from soarm101_motion.sequences import SequenceLibrary
                            from soarm101_motion.trajectories import TrajectoryLibrary
                            from soarm101_motion.asset_catalog import discover_assets
                            from soarm101_motion.replay_preflight import preflight_sequence
                            from soarm101_motion.simulated_sequence import execute_simulated_sequence
                            pose_path, trajectory_root, sequence_path = self._catalog_paths
                            poses = PoseLibrary(self.executor.robot_id, path=pose_path)
                            trajectories = TrajectoryLibrary(self.executor.robot_id, root=trajectory_root)
                            sequences = SequenceLibrary(self.executor.robot_id, path=sequence_path)
                            descriptor = next((item for item in discover_assets(
                                poses, trajectories, sequences) if item.id == request["asset_id"]), None)
                            if descriptor is None or descriptor.kind != "sequence":
                                raise ValueError("sequence is missing from configured library")
                            if descriptor.revision != request["revision"]:
                                raise PermissionError("sequence revision differs from pinned policy")
                            preflight = preflight_sequence(
                                self._replay_policy, str(request["asset_id"]), poses,
                                trajectories, sequences,
                                speed_scale=self._number(request, "speed_scale"),
                            )
                            result = execute_simulated_sequence(
                                self.executor, self.watchdog, self._replay_policy,
                                preflight, poses, trajectories, sequences,
                                speed_scale=self._number(request, "speed_scale"),
                            )
                        else:
                            result = self.executor.execute(action, request)
                        # The SDK may return a completed result while an
                        # independent STOP is racing with its final settle or
                        # HOLD. The broker must never acknowledge that stale
                        # result as a successful motion after STOP admission.
                        # This is the response linearization point.
                        with self._sdk_epoch_lock:
                            if admitted_epoch != self._sdk_stop_epoch:
                                raise BrokerCommandError(
                                    "request interrupted by a newer STOP; "
                                    "completion is not confirmed"
                                )
                            if self._physical_short_stop_trial and action == "sleep":
                                if not (result.get("accepted") and result.get("completed")):
                                    raise BrokerCommandError(
                                        "short STOP preparation Sleep incomplete"
                                    )
                                self._physical_short_phase = "ready"
                            elif self._physical_short_stop_trial and action == "joint":
                                self._physical_short_phase = "joint_finished"
                            elif (self._physical_overhead_single_trial
                                  and action == "go_pose"):
                                self._physical_overhead_phase = "pose_finished"
                    else:
                        result = self.executor.run(arguments)
        except (BrokerCommandError, SOARM101Error, RuntimeError, ValueError,
                KeyError, OSError, PermissionError) as exc:
            if stop_admitted and self.watchdog is not None:
                self.watchdog.finish_stop(error=str(exc))
            duration = time.monotonic() - started
            self._record(
                request_id=request_id,
                action=action,
                request=request,
                ok=False,
                duration_s=duration,
                result={"stop": exc.stop} if isinstance(exc, ReplayExecutionError) else None,
                error=str(exc),
            )
            return BrokerResponse(
                status=HTTPStatus.CONFLICT,
                body={"ok": False, "request_id": request_id, "error": str(exc),
                      **({"stop": exc.stop} if isinstance(exc, ReplayExecutionError) else {})},
            )
        duration = time.monotonic() - started
        self._record(
            request_id=request_id,
            action=action,
            request=request,
            ok=True,
            duration_s=duration,
            result=result,
        )
        if (action == "stop" and isinstance(self.executor, SDKAgentExecutor)
                and self.executor.simulation_actions
                and result.get("completed") is True and result.get("holding") is True):
            self._reconcile_replay_stop(request_id, request)
        return BrokerResponse(
            status=HTTPStatus.OK,
            body={"ok": True, "request_id": request_id, "result": result},
        )

    def _dispatch_replay(self, request_id: str, request: dict[str, object]) -> BrokerResponse:
        """Reserve caller identity before queuing; reconcile without executing twice."""
        def rejected(status: int, detail: str) -> BrokerResponse:
            return BrokerResponse(status, {"ok": False, "request_id": request_id, "error": detail})

        policy = self._replay_policy
        if policy is None or not isinstance(self.executor, SDKAgentExecutor):
            return rejected(HTTPStatus.FORBIDDEN, "recording replay is not configured")
        if set(request) != {"request_id", "session_id", "asset_id", "revision", "speed_scale"}:
            return rejected(HTTPStatus.BAD_REQUEST, "invalid recording replay fields")
        caller_id = request["request_id"]
        scale = request["speed_scale"]
        if (not isinstance(caller_id, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,128}", caller_id)
                or not isinstance(request["asset_id"], str)
                or not request["asset_id"].startswith("soarm101/recording/")
                or not isinstance(request["revision"], str)
                or isinstance(scale, bool) or not isinstance(scale, (int, float))
                or not math.isfinite(scale) or not 0 < scale <= policy.max_speed_scale):
            return rejected(HTTPStatus.BAD_REQUEST, "invalid recording replay identity or speed")
        if request["session_id"] != self.executor.session_id:
            return rejected(HTTPStatus.CONFLICT, "SDK session changed; prior outcome is unknown")
        try:
            policy.require_asset(request["asset_id"], request["revision"])
        except PermissionError as exc:
            return rejected(HTTPStatus.FORBIDDEN, str(exc))
        with self._replay_lock:
            prior = self._replay_requests.get(caller_id)
            if prior is not None:
                original, response = prior
                if original != request:
                    return rejected(HTTPStatus.CONFLICT, "request ID already bound to another payload")
                if response is None:
                    return rejected(HTTPStatus.CONFLICT, "replay is pending; outcome unknown")
                return response
            durable = self._replay_durable_ids.get(caller_id)
            if durable is not None:
                detail = ("request ID already bound to another payload" if durable != request
                          else "request outcome is unknown after broker restart; never retry this ID")
                return rejected(HTTPStatus.CONFLICT, detail)
            if self._replay_quarantined:
                return rejected(HTTPStatus.CONFLICT,
                                "prior replay outcome is unknown; confirmed STOP required")
            if len(self._replay_requests) >= 1000:
                return rejected(HTTPStatus.CONFLICT, "replay request retention capacity reached")
            with self._sdk_epoch_lock:
                admitted_epoch = self._sdk_stop_epoch
            self._reserve_replay_identity(request_id, request)
            self._replay_requests[caller_id] = (dict(request), None)
        # If execution/auditing unexpectedly raises, keep the pending reservation.
        # An unknown result must never grant a fresh execution of this identity.
        response = self._execute(request_id=request_id, action="replay_recording",
                                 request=request, arguments=[], expected_epoch=admitted_epoch)
        with self._replay_lock:
            self._replay_requests[caller_id] = (dict(request), response)
        return response

    def _dispatch_sequence(self, request_id: str, request: dict[str, object]) -> BrokerResponse:
        """Execute one caller-identified, policy-pinned sequence in simulation."""
        def rejected(status: int, detail: str) -> BrokerResponse:
            return BrokerResponse(status, {"ok": False, "request_id": request_id, "error": detail})
        policy = self._replay_policy
        if policy is None or not isinstance(self.executor, SDKAgentExecutor):
            return rejected(HTTPStatus.FORBIDDEN, "sequence replay is not configured")
        if set(request) != {"request_id", "session_id", "asset_id", "revision", "speed_scale"}:
            return rejected(HTTPStatus.BAD_REQUEST, "invalid sequence replay fields")
        caller_id, scale = request["request_id"], request["speed_scale"]
        if (not isinstance(caller_id, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,128}", caller_id)
                or not isinstance(request["asset_id"], str)
                or not request["asset_id"].startswith("soarm101/sequence/")
                or not isinstance(request["revision"], str)
                or isinstance(scale, bool) or not isinstance(scale, (int, float))
                or not math.isfinite(scale) or not 0 < scale <= policy.max_speed_scale):
            return rejected(HTTPStatus.BAD_REQUEST, "invalid sequence replay identity or speed")
        if request["session_id"] != self.executor.session_id:
            return rejected(HTTPStatus.CONFLICT, "SDK session changed; prior outcome is unknown")
        try:
            policy.require_asset(request["asset_id"], request["revision"])
        except PermissionError as exc:
            return rejected(HTTPStatus.FORBIDDEN, str(exc))
        with self._replay_lock:
            prior = self._replay_requests.get(caller_id)
            if prior is not None:
                original, response = prior
                if original != request:
                    return rejected(HTTPStatus.CONFLICT, "request ID already bound to another payload")
                return (rejected(HTTPStatus.CONFLICT, "sequence is pending; outcome unknown")
                        if response is None else response)
            durable = self._replay_durable_ids.get(caller_id)
            if durable is not None:
                detail = ("request ID already bound to another payload" if durable != request
                          else "request outcome is unknown after broker restart; never retry this ID")
                return rejected(HTTPStatus.CONFLICT, detail)
            if self._replay_quarantined:
                return rejected(HTTPStatus.CONFLICT,
                                "prior replay outcome is unknown; confirmed STOP required")
            if len(self._replay_requests) >= 1000:
                return rejected(HTTPStatus.CONFLICT, "replay request retention capacity reached")
            with self._sdk_epoch_lock:
                admitted_epoch = self._sdk_stop_epoch
            self._reserve_replay_identity(request_id, request)
            self._replay_requests[caller_id] = (dict(request), None)
        response = self._execute(request_id=request_id, action="replay_sequence",
                                 request=request, arguments=[], expected_epoch=admitted_epoch)
        with self._replay_lock:
            self._replay_requests[caller_id] = (dict(request), response)
        return response

    def _project_capabilities(self, response: BrokerResponse) -> BrokerResponse:
        if response.status != HTTPStatus.OK:
            return response
        result = response.body.get("result")
        if not isinstance(result, dict):
            return response
        visible = dict(result)
        actions = visible.get("actions")
        if isinstance(actions, dict):
            names = {
                "robot_state": "state", "capture_camera": "capture",
                "go_pose": "go_pose", "jog_joint": "joint",
                "jog_cartesian": "jog", "move_gripper": "gripper",
                "sleep": "sleep", "sleep_up": "sleep_up", "stop": "stop",
            }
            visible["actions"] = {
                key: value for key, value in actions.items()
                if key not in names.values() or any(
                    name in self.profile.allowed_tools and action == key
                    for name, action in names.items()
                )
            }
        if isinstance(visible.get("cameras"), list):
            visible["cameras"] = [
                camera for camera in visible["cameras"]
                if camera in self.profile.allowed_cameras
            ]
        if isinstance(visible.get("actions"), dict):
            actions = dict(visible["actions"])
            if isinstance(actions.get("capture"), list):
                actions["capture"] = [
                    camera for camera in actions["capture"]
                    if camera in self.profile.allowed_cameras
                ]
            visible["actions"] = actions
        visible["broker_profile"] = self.profile.public()
        if self._replay_policy is not None:
            assert isinstance(self.executor, SDKAgentExecutor)
            visible["recording_replay"] = {
                "mode": "simulation", "session_id": self.executor.session_id,
                "policy_sha256": self._replay_policy_sha256,
                "max_speed_scale": self._replay_policy.max_speed_scale,
                "max_duration_s": self._replay_policy.max_duration_s,
                "max_start_error_rad": self._replay_policy.max_start_error_rad,
                "max_start_gripper_error": self._replay_policy.max_start_gripper_error,
                "request_retention": "SDK session lifetime; maximum 1000 IDs; no eviction",
                "automatic_entry_motion": False,
            }
            visible["sequence_replay"] = {
                "mode": "simulation", "session_id": self.executor.session_id,
                "policy_sha256": self._replay_policy_sha256,
                "max_steps": self._replay_policy.max_steps,
                "max_duration_s": self._replay_policy.max_duration_s,
                "request_retention": "SDK session lifetime; maximum 1000 IDs; no eviction",
            }
        if isinstance(self.executor, (AgentCommandExecutor, SDKAgentExecutor)):
            visible["broker_requested_motion"] = asdict(self.executor.rates)
            visible["broker_motion_rate_limits"] = asdict(self.executor.rates)
        return BrokerResponse(response.status, {**response.body, "result": visible})

    def dispatch(
        self,
        method: str,
        path: str,
        payload: Mapping[str, object] | None = None,
    ) -> BrokerResponse:
        method = method.upper()
        request = dict(payload or {})
        request_id = uuid.uuid4().hex

        if method == "GET" and path == "/v1/supervisor/watchdog":
            if self.watchdog is None:
                return BrokerResponse(HTTPStatus.NOT_FOUND, {"ok": False, "error": "no watchdog"})
            return BrokerResponse(HTTPStatus.OK, {"ok": True, "result": self.watchdog.status})
        if method == "POST" and path == "/v1/supervisor/heartbeat":
            if self.watchdog is None or request:
                return BrokerResponse(HTTPStatus.BAD_REQUEST, {
                    "ok": False, "error": "watchdog unavailable or unexpected heartbeat fields",
                })
            try:
                result = self.watchdog.heartbeat()
            except (PermissionError, RuntimeError, ValueError, OSError) as exc:
                return BrokerResponse(HTTPStatus.CONFLICT, {"ok": False, "error": str(exc)})
            return BrokerResponse(HTTPStatus.OK, {"ok": True, "result": result})
        if method == "GET" and path == "/v1/profile":
            return BrokerResponse(
                HTTPStatus.OK,
                {"ok": True, "request_id": request_id, "result": dict(self._profile_provenance)},
            )
        try:
            self.profile.check(method, path, request)
            if self._physical_short_stop_trial and method == "POST" and path == "/v1/sleep":
                if request != {"joint_only": True}:
                    raise PermissionError(
                        "short physical STOP preparation requires joint-only Sleep"
                    )
            if (self._physical_overhead_single_trial and method == "POST"
                    and path == "/v1/go-pose"):
                if request != {"name": "agent_start_overhead", "joint_only": True}:
                    raise PermissionError(
                        "one-shot Overhead STOP trial permits only the fixed "
                        "joint-only agent_start_overhead pose"
                    )
            if self._physical_short_stop_trial and method == "POST" and path == "/v1/joint":
                # The signed/local broker profile caps the magnitude, and
                # this exact-payload gate prevents other axes, reversed motion,
                # rate overrides, or extra fields in a physical STOP bench run.
                if not (
                    set(request) == {"joint", "delta_deg"}
                    and request["joint"] == PHYSICAL_SHORT_STOP_JOINT
                    and type(request["delta_deg"]) in (int, float)
                    and request["delta_deg"] == PHYSICAL_SHORT_STOP_DELTA_DEG
                ):
                    raise PermissionError(
                        "short physical STOP trial permits only shoulder_pan +8 degrees"
                    )
        except (PermissionError, ProfileError) as exc:
            self._record(
                request_id=request_id,
                action="profile_rejection",
                request={"method": method, "path": path, **request},
                ok=False,
                duration_s=0.0,
                error=str(exc),
            )
            status = HTTPStatus.FORBIDDEN if isinstance(exc, PermissionError) else HTTPStatus.BAD_REQUEST
            return BrokerResponse(
                status,
                {"ok": False, "request_id": request_id, "error": str(exc)},
            )

        if method == "GET" and path == "/v1/health":
            return BrokerResponse(
                HTTPStatus.OK,
                {
                    "ok": True,
                    "request_id": request_id,
                    "result": {"service": "soarm101-agent-broker", "status": "ok"},
                },
            )
        if method == "GET" and path == "/v1/capabilities":
            return self._project_capabilities(self._execute(
                request_id=request_id,
                action="capabilities",
                request=request,
                arguments=["capabilities", "--robot-id", self.executor.robot_id],
            ))
        if method == "GET" and path == "/v1/state":
            return self._execute(
                request_id=request_id,
                action="state",
                request=request,
                arguments=["state", "--robot-id", self.executor.robot_id],
            )
        if method == "POST" and path == "/v1/replay-recording":
            return self._dispatch_replay(request_id, request)
        if method == "POST" and path == "/v1/replay-sequence":
            return self._dispatch_sequence(request_id, request)
        if method == "POST" and path == "/v1/assets":
            if self._catalog_paths is None:
                return BrokerResponse(HTTPStatus.FORBIDDEN, {
                    "ok": False, "request_id": request_id, "error": "asset catalog not configured",
                })
            offset, limit, kind = request.get("offset", 0), request.get("limit", 50), request.get("kind")
            if (set(request) - {"offset", "limit", "kind"} or type(offset) is not int
                    or type(limit) is not int or not 0 <= offset <= 10000 or not 1 <= limit <= 100
                    or kind not in (None, "pose", "recording", "sequence")):
                return BrokerResponse(HTTPStatus.BAD_REQUEST, {
                    "ok": False, "request_id": request_id, "error": "invalid catalog filter or pagination",
                })
            try:
                from soarm101_motion.asset_catalog import discover_assets
                from soarm101_motion.poses import PoseLibrary
                from soarm101_motion.sequences import SequenceLibrary
                from soarm101_motion.trajectories import TrajectoryLibrary
                pose_path, trajectory_root, sequence_path = self._catalog_paths
                assets = discover_assets(
                    PoseLibrary(self.executor.robot_id, path=pose_path),
                    TrajectoryLibrary(self.executor.robot_id, root=trajectory_root),
                    SequenceLibrary(self.executor.robot_id, path=sequence_path),
                )
                if len(assets) > 10000:
                    raise ValueError("catalog exceeds item limit")
                filtered = [asset for asset in assets if kind is None or asset.kind == kind]
                page = filtered[offset:offset + limit]
                result = {"items": [asdict(asset) for asset in page], "offset": offset,
                          "next_offset": offset + len(page) if offset + len(page) < len(filtered) else None}
            except Exception:
                return BrokerResponse(HTTPStatus.CONFLICT, {
                    "ok": False, "request_id": request_id, "error": "asset catalog unavailable or invalid",
                })
            return BrokerResponse(HTTPStatus.OK, {"ok": True, "request_id": request_id, "result": result})
        if isinstance(self.executor, SDKAgentExecutor) and not (
            self._allow_simulated_sdk_posts or self._allow_physical_sdk_trial
                        or self._allow_physical_sdk_actions
                        or (method == "POST" and path == "/v1/stop" and self._operator_stop_available())
        ):
            return BrokerResponse(
                HTTPStatus.FORBIDDEN,
                {"ok": False, "request_id": request_id,
                 "error": "SDK simulation preview is read-only"},
            )
        if method != "POST":
            return BrokerResponse(
                HTTPStatus.NOT_FOUND,
                {"ok": False, "request_id": request_id, "error": "unknown endpoint"},
            )

        try:
            if path == "/v1/capture":
                name = self._text(request, "camera")
                started = time.monotonic()
                try:
                    # Keep capture, host-file read, and evidence hashing in one serialized
                    # operation. Otherwise a second capture could race the first request's
                    # evidence read after the device command returns.
                    with self._operation_lock:
                        if isinstance(self.executor, SDKAgentExecutor):
                            result = self.executor.execute("capture", request)
                        else:
                            result = self.executor.run(["capture", name])
                        capture_path = Path(str(result["path"])).expanduser()
                        image_bytes = capture_path.read_bytes()
                        image_sha256 = hashlib.sha256(image_bytes).hexdigest()
                except (BrokerCommandError, RuntimeError, ValueError, KeyError,
                        OSError, PermissionError) as exc:
                    duration = time.monotonic() - started
                    self._record(
                        request_id=request_id,
                        action="capture",
                        request=request,
                        ok=False,
                        duration_s=duration,
                        error=str(exc),
                    )
                    return BrokerResponse(
                        status=HTTPStatus.CONFLICT,
                        body={"ok": False, "request_id": request_id, "error": str(exc)},
                    )

                duration = time.monotonic() - started
                trusted_capture_metadata = {
                    key: value
                    for key, value in result.items()
                    if key != "path"
                }
                trusted_capture_metadata["sha256"] = image_sha256
                sandbox_capture_metadata = {
                    key: value
                    for key, value in trusted_capture_metadata.items()
                    if key != "device"
                }
                self._record(
                    request_id=request_id,
                    action="capture",
                    request=request,
                    ok=True,
                    duration_s=duration,
                    result=trusted_capture_metadata,
                )
                self._record(
                    request_id=request_id,
                    action="capture_evidence",
                    request={"camera": name},
                    ok=True,
                    duration_s=0.0,
                    result={
                        **trusted_capture_metadata,
                        "host_path": str(capture_path),
                    },
                )
                return BrokerResponse(
                    status=HTTPStatus.OK,
                    body={
                        "ok": True,
                        "request_id": request_id,
                        "result": {
                            **sandbox_capture_metadata,
                            "image_base64": base64.b64encode(image_bytes).decode("ascii"),
                        },
                    },
                )

            if path == "/v1/go-pose":
                name = self._text(request, "name")
                return self._execute(
                    request_id=request_id,
                    action="go_pose",
                    request=request,
                    arguments=["go-pose", name, "--robot-id", self.executor.robot_id],
                )

            if path == "/v1/joint":
                joint = self._text(request, "joint")
                delta = self._number(request, "delta_deg")
                return self._execute(
                    request_id=request_id,
                    action="joint",
                    request=request,
                    arguments=[
                        "joint",
                        joint,
                        "--delta-deg",
                        f"{delta:g}",
                        "--robot-id",
                        self.executor.robot_id,
                    ],
                )

            if path == "/v1/jog":
                frame = str(request.get("frame", "world")).strip()
                if frame not in {"world", "tool"}:
                    raise ValueError("frame must be 'world' or 'tool'")
                x = self._number(request, "x_mm")
                y = self._number(request, "y_mm")
                z = self._number(request, "z_mm")
                return self._execute(
                    request_id=request_id,
                    action="jog",
                    request=request,
                    arguments=[
                        "jog",
                        "--frame",
                        frame,
                        "--x-mm",
                        f"{x:g}",
                        "--y-mm",
                        f"{y:g}",
                        "--z-mm",
                        f"{z:g}",
                        "--robot-id",
                        self.executor.robot_id,
                    ],
                )

            if path == "/v1/gripper":
                target = self._text(request, "target")
                if target not in {"open", "close"}:
                    raise ValueError("gripper target must be 'open' or 'close'")
                return self._execute(
                    request_id=request_id,
                    action="gripper",
                    request=request,
                    arguments=["gripper", target, "--robot-id", self.executor.robot_id],
                )

            if path == "/v1/sleep":
                return self._execute(
                    request_id=request_id,
                    action="sleep",
                    request=request,
                    arguments=["sleep", "--robot-id", self.executor.robot_id],
                )

            if path in {"/v1/sleep-up", "/v1/sleep_up"}:
                return self._execute(
                    request_id=request_id,
                    action="sleep_up",
                    request=request,
                    arguments=["sleep-up", "--robot-id", self.executor.robot_id],
                )

            if path == "/v1/stop":
                return self._execute(
                    request_id=request_id,
                    action="stop",
                    request=request,
                    arguments=["stop", "--robot-id", self.executor.robot_id],
                )
        except (BrokerCommandError, ValueError, KeyError, OSError) as exc:
            self._record(
                request_id=request_id,
                action=path.removeprefix("/v1/") or "unknown",
                request=request,
                ok=False,
                duration_s=0.0,
                error=str(exc),
            )
            return BrokerResponse(
                HTTPStatus.BAD_REQUEST,
                {"ok": False, "request_id": request_id, "error": str(exc)},
            )

        return BrokerResponse(
            HTTPStatus.NOT_FOUND,
            {"ok": False, "request_id": request_id, "error": "unknown endpoint"},
        )


class _BrokerHandler(BaseHTTPRequestHandler):
    server_version = "SOARM101AgentBroker/1"

    @property
    def service(self) -> RobotBrokerService:
        return self.server.service  # type: ignore[attr-defined,no-any-return]

    def _send(self, response: BrokerResponse) -> None:
        data = json.dumps(response.body).encode("utf-8")
        self.send_response(int(response.status))
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _authorized(self) -> bool:
        if self.service.authorized(self.headers.get("Authorization")):
            return True
        self._send(BrokerResponse(HTTPStatus.UNAUTHORIZED, {"ok": False, "error": "unauthorized"}))
        return False

    def _payload(self) -> dict[str, object]:
        length = int(self.headers.get("Content-Length", "0"))
        if length == 0:
            return {}
        if length > 65536:
            raise ValueError("request body exceeds 64 KiB")
        raw = self.rfile.read(length)
        parsed = json.loads(raw.decode("utf-8"))
        if not isinstance(parsed, dict):
            raise ValueError("request JSON root must be an object")
        return parsed

    def do_GET(self) -> None:  # noqa: N802
        if self.path.startswith("/v1/trusted/"):
            if not self.service.trusted_host_authorized(self.headers.get("Authorization")):
                self._send(BrokerResponse(HTTPStatus.UNAUTHORIZED, {"ok": False, "error": "trusted-host authorization required"}))
                return
            self._send(self.service.dispatch_trusted_host("GET", self.path, {}))
            return
        if self._authorized():
            self._send(self.service.dispatch("GET", self.path))

    def do_POST(self) -> None:  # noqa: N802
        trusted = self.path.startswith("/v1/trusted/")
        if trusted:
            if not self.service.trusted_host_authorized(self.headers.get("Authorization")):
                self._send(BrokerResponse(HTTPStatus.UNAUTHORIZED, {"ok": False, "error": "trusted-host authorization required"}))
                return
        elif not self._authorized():
            return
        try:
            payload = self._payload()
        except (ValueError, json.JSONDecodeError) as exc:
            self._send(BrokerResponse(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)}))
            return
        response = (self.service.dispatch_trusted_host("POST", self.path, payload)
                    if trusted else self.service.dispatch("POST", self.path, payload))
        self._send(response)

    def log_message(self, format: str, *args: object) -> None:
        del format, args


class RobotBrokerHTTPServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address: tuple[str, int], service: RobotBrokerService) -> None:
        if (service._allow_physical_sdk_trial or service._allow_simulated_sdk_posts
                or service._allow_physical_sdk_actions or service._operator_stop_available()) and (
            address[0] != "127.0.0.1"
        ):
            raise ValueError("native SDK action broker must bind to IPv4 loopback only")
        self.service = service
        super().__init__(address, _BrokerHandler)


class BrokerRelayService:
    """Thin authenticated *agent* facade; private SDK broker owns execution.

    The agent has a different token and a narrower profile. A trusted host
    supervisor reaches the loopback broker directly, so it can STOP even when
    an agent has no STOP tool. No additional SDK/motor state exists here.
    """

    def __init__(
        self, *, backend: RobotBrokerService, token: str,
        agent_profile: CapabilityProfile,
    ) -> None:
        if not token or token == backend.token:
            raise ValueError("agent relay requires a separate, nonempty token")
        self.backend = backend
        self.token = token
        self.agent_profile = agent_profile

    def authorized(self, authorization: str | None) -> bool:
        return bool(
            authorization is not None
            and hmac.compare_digest(authorization, f"Bearer {self.token}")
        )

    def dispatch(
        self, method: str, path: str,
        payload: Mapping[str, object] | None = None,
    ) -> BrokerResponse:
        request = dict(payload or {})
        if path.startswith("/v1/supervisor/"):
            return BrokerResponse(HTTPStatus.FORBIDDEN, {
                "ok": False, "error": "host supervisor endpoint is private",
            })
        if method.upper() == "GET" and path == "/v1/profile":
            return BrokerResponse(
                HTTPStatus.OK, {
                    "ok": True, "result": self.agent_profile.public(),
                },
            )
        try:
            self.agent_profile.check(method.upper(), path, request)
        except (PermissionError, ProfileError) as exc:
            return BrokerResponse(
                HTTPStatus.FORBIDDEN, {"ok": False, "error": str(exc)},
            )
        response = self.backend.dispatch(method, path, request)
        if method.upper() == "GET" and path == "/v1/capabilities" and response.status == HTTPStatus.OK:
            result = response.body.get("result")
            if isinstance(result, dict):
                # Do not claim the external agent may call host-only STOP.
                if "replay_recording" not in self.agent_profile.allowed_tools:
                    result = dict(result)
                    result.pop("recording_replay", None)
                allowed_actions = {
                    "robot_state": "state", "go_pose": "go_pose",
                    "jog_joint": "joint", "jog_cartesian": "jog",
                    "move_gripper": "gripper", "sleep": "sleep",
                    "sleep_up": "sleep_up", "stop": "stop",
                    "capture_camera": "capture",
                }
                original = result.get("actions")
                if isinstance(original, dict):
                    result = dict(result)
                    result["actions"] = {
                        name: value for name, value in original.items()
                        if name not in allowed_actions.values()
                        or any(
                            tool in self.agent_profile.allowed_tools
                            and action == name
                            for tool, action in allowed_actions.items()
                        )
                    }
                    response = BrokerResponse(
                        response.status, {**response.body, "result": result},
                    )
        return response


class BrokerRelayHTTPServer(ThreadingHTTPServer):
    """Per-run token-scoped OpenShell facade; never owns or opens motors."""

    daemon_threads = True

    def __init__(
        self, address: tuple[str, int], service: BrokerRelayService,
    ) -> None:
        if not (service.backend._allow_simulated_sdk_posts
                or service.backend._allow_physical_sdk_actions):
            raise ValueError("agent relay requires a permitted native SDK action broker")
        self.service = service
        super().__init__(address, _BrokerHandler)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=DEFAULT_BROKER_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_BROKER_PORT)
    parser.add_argument("--robot-id", default="so101")
    parser.add_argument(
        "--sdk-agent-relay-port", type=int,
        help="OpenShell native SDK ingress with separate agent token; "
             "trusted SDK executor remains bound to 127.0.0.1",
    )
    simulated_modes = parser.add_mutually_exclusive_group()
    simulated_modes.add_argument(
        "--sdk-simulation-preview", action="store_true",
        help="read-only persistent simulated SDK session; no serial or motion endpoints",
    )
    simulated_modes.add_argument(
        "--sdk-simulation-actions", action="store_true",
        help="opt-in persistent SDK simulation with bounded POST actions; "
             "requires a trusted camera-free --profile and loopback",
    )
    simulated_modes.add_argument(
        "--sdk-physical-actions", action="store_true",
        help="EXPERIMENTAL attended native physical joint actions; requires pinned profile, "
             "human authority, loopback and supervisor watchdog",
    )
    parser.add_argument("--watchdog-timeout-s", type=float, default=None)
    parser.add_argument("--events", type=Path, default=DEFAULT_EVENT_PATH)
    parser.add_argument(
        "--profile", type=Path,
        help="trusted-host JSON capability profile, pinned for broker process lifetime",
    )
    parser.add_argument("--catalog-poses", type=Path, help="operator-selected pose library file")
    parser.add_argument("--catalog-trajectories", type=Path, help="operator-selected trajectory root")
    parser.add_argument("--catalog-sequences", type=Path, help="operator-selected sequence library file")
    parser.add_argument("--replay-policy", type=Path,
                        help="operator-pinned replay policy; supervised simulation actions only")
    parser.add_argument("--trusted-choreography", type=Path,
                        help="operator-pinned choreography catalog; private host route for supervised simulation or attended physical mode")
    parser.add_argument("--trusted-host-token-env", default="SOARM101_TRUSTED_HOST_TOKEN",
                        help="environment variable containing a token distinct from the agent token")
    envelope = parser.add_argument_group("trusted host motion envelope")
    envelope.add_argument(
        "--max-joint-speed-deg-s",
        type=float,
        default=DEFAULT_MAX_JOINT_SPEED_DEG_S,
    )
    envelope.add_argument(
        "--max-joint-acceleration-deg-s2",
        type=float,
        default=DEFAULT_MAX_JOINT_ACCEL_DEG_S2,
    )
    envelope.add_argument(
        "--max-linear-speed-mm-s",
        type=float,
        default=DEFAULT_MAX_LINEAR_SPEED_MM_S,
    )
    envelope.add_argument(
        "--max-linear-acceleration-mm-s2",
        type=float,
        default=DEFAULT_MAX_LINEAR_ACCEL_MM_S2,
    )
    envelope.add_argument(
        "--max-tool-angular-speed-deg-s",
        type=float,
        default=DEFAULT_MAX_TOOL_ANGULAR_SPEED_DEG_S,
    )
    envelope.add_argument(
        "--max-tool-angular-acceleration-deg-s2",
        type=float,
        default=DEFAULT_MAX_TOOL_ANGULAR_ACCEL_DEG_S2,
    )
    requests = parser.add_argument_group("trusted host agent motion ceilings")
    requests.add_argument(
        "--agent-joint-speed-deg-s", type=float, default=8.0,
        help="maximum joint speed for all broker joint actions (default 8 deg/s)",
    )
    requests.add_argument(
        "--agent-joint-acceleration-deg-s2", type=float, default=25.0,
        help="maximum joint acceleration for all broker joint actions (default 25 deg/s^2)",
    )
    requests.add_argument(
        "--agent-cartesian-speed-mm-s", type=float, default=10.0,
        help="maximum Cartesian jog speed (default 10 mm/s)",
    )
    requests.add_argument(
        "--agent-cartesian-acceleration-mm-s2", type=float, default=40.0,
        help="requested Cartesian acceleration ceiling (default 40 mm/s^2)",
    )
    requests.add_argument(
        "--agent-gripper-speed-raw", type=int, default=250,
        help="maximum gripper servo speed register (1..3400; default 250)",
    )
    requests.add_argument(
        "--agent-gripper-acceleration-raw", type=int, default=20,
        help="maximum gripper servo acceleration register (1..254; default 20)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    token = os.environ.get("SOARM101_BROKER_TOKEN", "").strip()
    if not token:
        raise SystemExit(
            "SOARM101_BROKER_TOKEN is required; generate a per-run token before starting the broker"
        )
    config = SOARM101Config.from_motion_limits(
        robot_id=args.robot_id,
        max_joint_speed_deg_s=args.max_joint_speed_deg_s,
        max_joint_acceleration_deg_s2=args.max_joint_acceleration_deg_s2,
        max_linear_speed_mm_s=args.max_linear_speed_mm_s,
        max_linear_acceleration_mm_s2=args.max_linear_acceleration_mm_s2,
        max_tool_angular_speed_deg_s=args.max_tool_angular_speed_deg_s,
        max_tool_angular_acceleration_deg_s2=args.max_tool_angular_acceleration_deg_s2,
    )
    rates = AgentMotionRates(
        joint_speed_deg_s=args.agent_joint_speed_deg_s,
        joint_acceleration_deg_s2=args.agent_joint_acceleration_deg_s2,
        cartesian_speed_mm_s=args.agent_cartesian_speed_mm_s,
        cartesian_acceleration_mm_s2=args.agent_cartesian_acceleration_mm_s2,
        gripper_speed_raw=args.agent_gripper_speed_raw,
        gripper_acceleration_raw=args.agent_gripper_acceleration_raw,
    ).validated(config)
    simulated_actions = bool(args.sdk_simulation_actions)
    physical_actions = bool(args.sdk_physical_actions)
    if physical_actions:
        from dataclasses import replace
        from soarm101_motion.workstation import WorkstationProfileStore
        follower = WorkstationProfileStore().load().follower
        if not follower.port:
            raise SystemExit("physical SDK actions require a configured workstation follower port")
        assert follower.calibration is not None  # Validated persisted profile.
        config = replace(config, port=follower.port, robot_id=follower.robot_id,
                         calibration_path=Path(follower.calibration),
                         configure_motors_on_connect=False, disable_torque_on_disconnect=False,
                         command_frequency_hz=20)
        if args.watchdog_timeout_s is None:
            raise SystemExit("physical SDK actions require --watchdog-timeout-s")
    if args.watchdog_timeout_s is not None and not (simulated_actions or physical_actions):
        raise SystemExit("--watchdog-timeout-s requires native SDK actions")
    relay_port = args.sdk_agent_relay_port
    if relay_port is not None and (
        not (simulated_actions or physical_actions) or not 1 <= relay_port <= 65535
    ):
        raise SystemExit(
            "--sdk-agent-relay-port requires native SDK actions and a valid port"
        )
    preview: CapabilityProfile | None
    executor: AgentCommandExecutor | SDKAgentExecutor
    if physical_actions:
        if args.host != "127.0.0.1" or args.profile is None:
            raise SystemExit("physical SDK actions require loopback and an explicit --profile")
        preview = CapabilityProfile.from_file(args.profile)
        validate_physical_agent_policy(preview, rates)
        executor = SDKAgentExecutor(config=config, rates=rates, physical_actions=True)
    elif args.sdk_simulation_preview or simulated_actions:
        if args.host != "127.0.0.1":
            raise SystemExit("SDK simulation broker must bind only to 127.0.0.1")
        if simulated_actions:
            if args.profile is None:
                raise SystemExit("--sdk-simulation-actions requires an explicit --profile")
            preview = CapabilityProfile.from_file(args.profile)
            # The first cutover step intentionally has neither real cameras,
            # physical workspace calibration nor Cartesian execution.
            unsupported = preview.allowed_tools.intersection({
                "capture_camera", "jog_cartesian",
            })
            if preview.allowed_cameras or unsupported:
                raise SystemExit(
                    "SDK simulation actions cannot authorize cameras or Cartesian jogs"
                )
            required = {"robot_capabilities", "robot_state"}
            if not required.issubset(preview.allowed_tools) or (
                relay_port is None and "stop" not in preview.allowed_tools
            ):
                raise SystemExit(
                    "SDK simulation actions profile requires capabilities, state and STOP "
                    "(agent relay may omit STOP from its external profile)"
                )
        else:
            if args.profile is not None:
                raise SystemExit(
                    "--profile is not supported in read-only SDK simulation preview"
                )
            preview = CapabilityProfile.from_document({
                "schema_version": 1,
                "name": "sdk-preview-read-only",
                "tools": ["robot_health", "robot_capabilities", "robot_state"],
                "cameras": [],
                "limits": {},
            })
        executor = SDKAgentExecutor(
            config=config, rates=rates, simulation=True,
            simulation_actions=simulated_actions,
        )
    else:
        preview = CapabilityProfile.from_file(args.profile) if args.profile else None
        executor = AgentCommandExecutor(config=config, rates=rates)
    # The loopback controller always retains STOP even if the external
    # agent profile omits it. The relay independently enforces exactly
    # the agent profile and uses a different bearer token.
    backend_profile = preview
    if relay_port is not None:
        assert preview is not None
        agent_token = os.environ.get("SOARM101_RELAY_TOKEN", "").strip()
        if not agent_token or agent_token == token:
            raise SystemExit(
                "SOARM101_RELAY_TOKEN must be a distinct per-run agent token"
            )
        backend_document = preview.as_dict()
        backend_document["tools"] = sorted(
            preview.allowed_tools | {"stop", "robot_health"}
        )
        backend_profile = CapabilityProfile.from_document(backend_document)
    paths = (args.catalog_poses, args.catalog_trajectories, args.catalog_sequences)
    if any(path is not None for path in paths) and not all(path is not None for path in paths):
        raise SystemExit("catalog requires all three operator-selected library paths")
    catalog_paths = tuple(paths) if all(path is not None for path in paths) else None
    replay_policy = None
    if args.replay_policy is not None:
        if not simulated_actions or args.watchdog_timeout_s is None:
            raise SystemExit("--replay-policy requires supervised SDK simulation actions")
        if args.replay_policy.stat().st_size > 262144:
            raise SystemExit("replay policy exceeds 256 KiB")
        replay_policy = ReplayPolicy.from_document(json.loads(args.replay_policy.read_text()))
    choreography_policy = None
    choreography_catalog = None
    trusted_host_token = None
    if args.trusted_choreography is not None:
        if not (simulated_actions or physical_actions) or args.watchdog_timeout_s is None:
            raise SystemExit(
                "trusted choreography requires supervised SDK simulation actions or "
                "explicit --sdk-physical-actions and --watchdog-timeout-s"
            )
        try:
            choreography_policy, choreography_catalog = load_trusted_choreography_catalog(args.trusted_choreography)
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            raise SystemExit(str(exc)) from None
        if physical_actions and not choreography_policy.allow_physical_trial:
            raise SystemExit(
                "physical trusted choreography requires catalog policy allow_physical_trial=true"
            )
        trusted_host_token = os.environ.get(args.trusted_host_token_env, "").strip()
        if not trusted_host_token or trusted_host_token == token:
            raise SystemExit("trusted-host token must be configured and distinct from the general broker token")
    service = RobotBrokerService(
        executor=executor,
        token=token,
        event_path=args.events,
        profile=backend_profile,
        allow_simulated_sdk_posts=simulated_actions,
        allow_physical_sdk_actions=physical_actions,
        watchdog_timeout_s=args.watchdog_timeout_s,
        catalog_paths=catalog_paths,  # type: ignore[arg-type]
        replay_policy=replay_policy,
        trusted_host_token=trusted_host_token,
        choreography_policy=choreography_policy,
        choreography_catalog=choreography_catalog,
    )
    server = RobotBrokerHTTPServer((args.host, args.port), service)
    relay_server = None
    if relay_port is not None:
        assert preview is not None
        relay_service = BrokerRelayService(
            backend=service, token=agent_token, agent_profile=preview,
        )
        # Exposure is explicit, authenticated, confined to the restricted
        # agent facade. Private supervisor endpoints never traverse this relay.
        relay_server = BrokerRelayHTTPServer(
            ("0.0.0.0", relay_port), relay_service,
        )
    limits = config.motion_limits_human
    authority_note = (
        "simulation-only; no physical authority lease"
        if simulated_actions else
        "human arming remains external via 'soarm101 agent arm'"
    )
    print(
        f"SO-ARM101 agent broker listening on http://{args.host}:{args.port}; "
        f"{authority_note}; "
        f"motion envelope joint={limits['max_joint_speed_deg_s']:g} deg/s, "
        f"{limits['max_joint_acceleration_deg_s2']:g} deg/s^2; "
        f"linear={limits['max_linear_speed_mm_s']:g} mm/s, "
        f"{limits['max_linear_acceleration_mm_s2']:g} mm/s^2; "
        f"tool angular={limits['max_tool_angular_speed_deg_s']:g} deg/s, "
        f"{limits['max_tool_angular_acceleration_deg_s2']:g} deg/s^2; "
        f"agent ceilings joint={rates.joint_speed_deg_s:g} deg/s, "
        f"{rates.joint_acceleration_deg_s2:g} deg/s^2; "
        f"Cartesian={rates.cartesian_speed_mm_s:g} mm/s, "
        f"{rates.cartesian_acceleration_mm_s2:g} mm/s^2"
    )
    relay_worker = None
    if service.watchdog is not None:
        service.watchdog.start()
    try:
        if relay_server is not None:
            relay_worker = threading.Thread(
                target=server.serve_forever, daemon=True,
            )
            relay_worker.start()
            relay_server.serve_forever()
        else:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if relay_server is not None:
            relay_server.server_close()
            server.shutdown()
            if relay_worker is not None:
                relay_worker.join(timeout=5)
        server.server_close()
        if service.watchdog is not None:
            if service.watchdog.status["state"] == "watching":
                service._watchdog_trip("broker shutting down")
            service.watchdog.close()
        if isinstance(executor, SDKAgentExecutor):
            executor.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
