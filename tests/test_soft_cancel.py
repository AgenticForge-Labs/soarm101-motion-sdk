"""Trusted-host soft cancel of an in-flight pinned program: simulation only.

A soft cancel decelerates a pinned choreography or joint target to a hold along
its own validated path. It is a convenience, not a STOP and not safety-rated.
The simulated backend has no clock (``realtime=False``): every tick runs at once,
so each cancel is fired from a hooked backend write at an exact command index.
No sleeps, no races.
"""

from __future__ import annotations

import contextlib
import json
import math
import pathlib
import threading
import time
from http import HTTPStatus

import numpy as np
import pytest

import soarm101_motion.choreography as choreography_module
from soarm101_motion import SOARM101
from soarm101_motion.broker import (
    AgentMotionRates,
    BrokerRelayService,
    RobotBrokerService,
    load_trusted_choreography_catalog,
)
from soarm101_motion.broker_sdk import SDKAgentExecutor
from soarm101_motion.capability_profile import BROKER_CAPABILITY_ROUTES, CapabilityProfile
from soarm101_motion.choreography import (
    ChoreographyPolicy,
    JointChoreography,
    JointFrame,
    JointTarget,
    preflight_choreography,
    preflight_joint_target,
)
from soarm101_motion.config import SOARM101Config
from soarm101_motion.constants import ARM_JOINTS
from soarm101_motion.exceptions import InvalidCommandError
from soarm101_motion.live_stream import JointEnvelope
from soarm101_motion.types import MotionResult

DEG = math.radians(1.0)
SPEED_DEG, ACCEL_DEG = 50.0, 500.0
CONFIG = SOARM101Config(robot_id="so101")
DT = 1.0 / CONFIG.command_frequency_hz

# Smooth multi-joint motion with reversals: each joint is a sine of its own
# frequency under a window that starts and ends at rest. Keyframes every 50 ms.
WAVE = {  # joint: (amplitude degrees, hertz, phase)
    "shoulder_pan": (4.0, 0.4, 0.0),
    "shoulder_lift": (2.0, 0.6, 1.0),
    "elbow_flex": (3.0, 0.5, 2.0),
    "wrist_flex": (3.0, 0.7, 0.5),
    "wrist_roll": (5.0, 0.9, 1.5),
}
WAVE_SECONDS = 4.0


def wave(origin, name="wave"):
    times = [0.05 * k for k in range(round(WAVE_SECONDS / 0.05) + 1)]
    frames = []
    for t in times:
        window = math.sin(math.pi * t / WAVE_SECONDS) ** 2
        frames.append(JointFrame(t, tuple(
            origin[i] + window * WAVE[joint][0] * DEG
            * math.sin(2 * math.pi * WAVE[joint][1] * t + WAVE[joint][2])
            for i, joint in enumerate(ARM_JOINTS)
        )))
    return JointChoreography.author(name, "so101", "simulation", tuple(frames))


def offset_target(origin, name, joint, degrees):
    values = list(origin)
    values[ARM_JOINTS.index(joint)] += degrees * DEG
    return JointTarget.author(name, "so101", "simulation", tuple(values))


def policy_for(*assets, speed=SPEED_DEG, accel=ACCEL_DEG):
    return ChoreographyPolicy(
        robot_id="so101", calibration_id="simulation",
        allowed_revisions=tuple(asset.revision for asset in assets),
        max_duration_s=8, max_start_error_rad=0.05,
        max_speed_deg_s=speed, max_acceleration_deg_s2=accel,
    )


def positions(arm):
    got = arm.get_joint_positions().positions
    return np.array([got[name] for name in ARM_JOINTS])


def oracle_samples(trajectory):
    """The independent expectation: the resampled pinned samples themselves."""
    mappings = trajectory.retime(1.0).resample(CONFIG.command_frequency_hz).joint_mappings()
    return np.array([[row[name] for name in ARM_JOINTS] for row in mappings])


def history(arm, since=0):
    return np.array([[row[name] for name in ARM_JOINTS] for row in arm.backend.command_history[since:]])


def check_limits(points, *, speed_deg=SPEED_DEG, accel_deg=ACCEL_DEG):
    """Speed, acceleration and step limits over a commanded sequence."""
    pts = np.asarray(points)
    velocity = np.diff(pts, axis=0) / DT
    acceleration = np.diff(velocity, axis=0) / DT
    assert np.abs(velocity).max() <= math.radians(speed_deg) * 1.001
    assert np.abs(velocity).max() <= CONFIG.max_joint_speed * 1.001
    assert np.abs(acceleration).max() <= math.radians(accel_deg) * 1.001
    assert np.abs(acceleration).max() <= CONFIG.max_joint_acceleration * 1.001
    assert np.abs(np.diff(pts, axis=0)).max() <= CONFIG.max_command_step_radians


def distance_to_path(points, path):
    """Largest distance from any commanded point to the original polyline."""
    start, end = path[:-1], path[1:]
    segment = end - start
    length2 = np.maximum((segment**2).sum(axis=1), 1e-30)
    worst = 0.0
    for point in np.asarray(points):
        t = np.clip(((point - start) * segment).sum(axis=1) / length2, 0.0, 1.0)
        nearest = start + segment * t[:, None]
        worst = max(worst, float(np.sqrt(((nearest - point) ** 2).sum(axis=1)).min()))
    return worst


@contextlib.contextmanager
def hooked(arm, actions):
    """Run ``actions[n]()`` right after the n-th joint write made inside the block."""
    backend = arm.backend
    original = backend.write_joint_positions
    count = 0

    def write(positions_, **kwargs):
        nonlocal count
        original(positions_, **kwargs)
        count += 1
        if count in actions:
            actions[count]()

    backend.write_joint_positions = write
    try:
        yield
    finally:
        del backend.write_joint_positions


@contextlib.contextmanager
def build_host(tmp_path, *, speed=SPEED_DEG, accel=ACCEL_DEG):
    executor = SDKAgentExecutor(
        config=CONFIG,
        rates=AgentMotionRates(joint_speed_deg_s=speed, joint_acceleration_deg_s2=accel),
        simulation=True, simulation_actions=True,
    )
    executor.execute("state", {})
    arm = executor._session
    origin = tuple(arm.get_joint_positions().positions[name] for name in ARM_JOINTS)
    program = wave(origin)
    away = offset_target(origin, "away", "wrist_flex", 10)
    home = JointTarget.author("home", "so101", "simulation", origin)
    envelope = JointEnvelope.author("presence", "so101", "simulation", origin, (3 * DEG,) * 5)
    policy = policy_for(program, away, home, envelope, speed=speed, accel=accel)
    doc = {
        "policy": {
            "robot_id": "so101", "calibration_id": "simulation",
            "allowed_revisions": list(policy.allowed_revisions),
            "max_speed_deg_s": speed, "max_acceleration_deg_s2": accel,
            "max_duration_s": 8, "max_start_error_rad": 0.05,
        },
        "programs": [{
            "name": program.name, "robot_id": "so101", "calibration_id": "simulation",
            "revision": program.revision,
            "frames": [{"at_s": f.at_s, "joints_rad": list(f.joints_rad)} for f in program.frames],
        }],
        "targets": [
            {"name": t.name, "robot_id": "so101", "calibration_id": "simulation",
             "revision": t.revision, "joints_rad": list(t.joints_rad)}
            for t in (away, home)
        ],
        "envelopes": [{
            "name": envelope.name, "robot_id": "so101", "calibration_id": "simulation",
            "revision": envelope.revision, "center_rad": list(origin),
            "max_offset_rad": list(envelope.max_offset_rad),
        }],
    }
    path = tmp_path / "catalog.json"
    path.write_text(json.dumps(doc))
    loaded_policy, catalog = load_trusted_choreography_catalog(path)
    service = RobotBrokerService(
        executor=executor, token="agent", trusted_host_token="host",
        allow_simulated_sdk_posts=True, watchdog_timeout_s=8,
        choreography_policy=loaded_policy, choreography_catalog=catalog,
        event_path=tmp_path / "events.jsonl",
    )
    service.watchdog.start()
    service.watchdog.heartbeat()
    host = Host(service, executor, arm, origin, catalog, loaded_policy)
    try:
        yield host
    finally:
        stream = service._live_stream
        if stream is not None and stream.running:
            with contextlib.suppress(Exception):
                stream.close()
        service.watchdog.close()
        executor.close()


class Host:
    def __init__(self, service, executor, arm, origin, catalog, policy):
        self.service, self.executor, self.arm = service, executor, arm
        self.origin, self.catalog, self.policy = origin, catalog, policy
        self._ids = 0

    def rid(self, prefix="r"):
        self._ids += 1
        return f"{prefix}-{self._ids}"

    def post(self, route, **payload):
        return self.service.dispatch_trusted_host("POST", f"/v1/trusted/{route}", payload)

    def run(self, kind, name):
        asset = self.catalog[name]
        return self.post(kind, request_id=self.rid(kind), name=name, revision=asset.revision)

    def cancel(self, request_id=None):
        return self.post("cancel", request_id=request_id or self.rid("cancel"))

    def samples(self, name):
        asset = self.catalog[name]
        if isinstance(asset, JointChoreography):
            return oracle_samples(preflight_choreography(self.arm, asset, self.policy).trajectory)
        return oracle_samples(preflight_joint_target(self.arm, asset, self.policy).trajectory)


@pytest.fixture
def host(tmp_path):
    with build_host(tmp_path) as parts:
        yield parts


def cancel_during(host, kind, name, at):
    """Run a pinned asset and request a soft cancel right after command ``at``."""
    replies = []
    since = len(host.arm.backend.command_history)
    with hooked(host.arm, {at: lambda: replies.append(host.cancel())}):
        reply = host.run(kind, name)
    return reply, replies, history(host.arm, since)


# --------------------------------------------------------------------- broker


def test_cancel_mid_program_ends_early_on_the_path_and_at_rest(host):
    original = host.samples("wave")
    start = positions(host.arm)
    assert np.allclose(start, original[0], atol=1e-9)
    since = len(host.arm.backend.command_history)
    locks = []

    def cancel():
        # The in-flight program holds both locks; cancel must still answer.
        locks.append((host.service._operation_lock.locked(), host.executor._dispatch_lock.locked()))
        locks.append(host.cancel())

    with hooked(host.arm, {60: cancel}):
        reply = host.run("choreography", "wave")
    assert locks[0] == (True, True)
    assert locks[1].status == HTTPStatus.OK
    assert locks[1].body["result"]["accepted"] is True
    assert reply.status == HTTPStatus.OK
    result = reply.body["result"]
    assert result["status"] == "cancelled_holding_on_path"
    assert result["cancelled"] is True
    assert "settled" in result and "final_joint_positions_rad" in result
    commands = history(host.arm, since)
    full = np.vstack([original[0], commands])
    assert 60 < len(commands) < len(original) - 1, "ended before the endpoint"
    # The first 60 commands are exactly the original program, the rest stays on it.
    assert np.array_equal(commands[:60], original[1:61])
    assert distance_to_path(commands[60:], original) < 1e-8
    check_limits(full)
    # At rest: the last commands repeat, and the arm sits where it was last commanded.
    assert np.array_equal(commands[-1], commands[-2])
    final = np.array([result["final_joint_positions_rad"][name] for name in ARM_JOINTS])
    assert np.allclose(final, commands[-1], atol=1e-9)
    assert np.abs(final - original[-1]).max() > 1e-3, "did not reach the endpoint"
    assert host.service.watchdog.status["state"] == "watching"


def test_no_cancel_sends_exactly_the_original_commands(host):
    original = host.samples("wave")
    since = len(host.arm.backend.command_history)
    reply = host.run("choreography", "wave")
    result = reply.body["result"]
    assert result["cancelled"] is False
    assert result["status"] == "sdk_execution_completed_physical_settling_not_certified"
    assert np.array_equal(history(host.arm, since), original[1:])


def test_the_session_is_still_usable_after_a_cancel(host):
    reply, replies, _ = cancel_during(host, "choreography", "wave", 100)
    assert reply.body["result"]["cancelled"] is True
    stops = host.arm.backend.stop_count
    # The arm sits partway (further than the entry tolerance), so the program's own
    # start check refuses before anything moves...
    assert np.abs(positions(host.arm) - host.origin).max() > host.policy.max_start_error_rad
    refused = host.run("choreography", "wave")
    assert refused.status == HTTPStatus.CONFLICT
    assert "measured start differs" in refused.body["error"]
    assert host.service.watchdog.status["state"] == "watching"
    # ...until a pinned target, which plans from the measured pose, brings it back.
    back = host.run("target", "home")
    assert back.status == HTTPStatus.OK and back.body["result"]["cancelled"] is False
    assert np.allclose(positions(host.arm), host.origin, atol=0.02)
    again = host.run("choreography", "wave")
    assert again.status == HTTPStatus.OK
    assert again.body["result"]["cancelled"] is False
    assert host.arm.backend.stop_count == stops, "a soft cancel is not a STOP and needs none"
    assert host.arm.is_connected and host.executor.connection_count == 1


def test_cancel_on_a_joint_target_skips_the_endpoint_check(host):
    original = host.samples("away")
    reply, replies, commands = cancel_during(host, "target", "away", 100)
    assert replies[0].body["result"]["accepted"] is True
    assert reply.status == HTTPStatus.OK
    result = reply.body["result"]
    assert result["status"] == "cancelled_holding_on_path" and result["cancelled"] is True
    assert len(commands) < len(original) - 1
    assert distance_to_path(commands[100:], original) < 1e-8
    check_limits(np.vstack([original[0], commands]))
    final = np.array([result["final_joint_positions_rad"][name] for name in ARM_JOINTS])
    away = np.array(host.catalog["away"].joints_rad)
    assert np.abs(final - away).max() > 0.02, "stopped short, outside the endpoint tolerance"
    # An uncancelled target still must arrive; it now reports cancelled false.
    done = host.run("target", "away")
    assert done.status == HTTPStatus.OK and done.body["result"]["cancelled"] is False
    assert done.body["result"]["status"] == "sdk_execution_completed_physical_settling_not_certified"


def test_cancel_near_the_end_lets_the_program_finish_normally(host):
    original = host.samples("wave")
    n = len(original) - 1
    since = len(host.arm.backend.command_history)
    # Seen at the very last command: no path left for a ramp.
    with hooked(host.arm, {n - 1: lambda: replies.append(host.cancel())}):
        replies = []
        reply = host.run("choreography", "wave")
    assert replies[0].body["result"]["accepted"] is True
    assert reply.body["result"]["cancelled"] is False
    assert reply.body["result"]["status"] == "sdk_execution_completed_physical_settling_not_certified"
    assert np.array_equal(history(host.arm, since), original[1:])
    assert host.arm.backend.stop_count == 0


def test_a_request_after_the_last_command_does_not_leak_into_the_next_program(host):
    original = host.samples("wave")
    n = len(original) - 1
    since = len(host.arm.backend.command_history)
    replies = []
    with hooked(host.arm, {n: lambda: replies.append(host.cancel())}):
        first = host.run("choreography", "wave")
    assert first.body["result"]["cancelled"] is False
    assert host.arm.motion._soft_cancel is None
    second_since = len(host.arm.backend.command_history)
    assert np.array_equal(history(host.arm, since), original[1:])
    second = host.run("choreography", "wave")
    assert second.body["result"]["cancelled"] is False
    assert np.array_equal(history(host.arm, second_since), original[1:])
    # And with nothing in flight any more it is simply not accepted.
    assert host.cancel().body["result"]["accepted"] is False


def test_no_program_in_flight_is_not_accepted(host):
    reply = host.cancel()
    assert reply.status == HTTPStatus.OK
    assert reply.body["result"]["accepted"] is False
    assert "no pinned program" in reply.body["result"]["detail"]
    assert host.service.watchdog.status["state"] == "watching"


def test_an_open_live_stream_is_not_a_cancellable_program(host):
    envelope = host.catalog["presence"]
    opened = host.post("stream/open", request_id="open-1", name="presence",
                       revision=envelope.revision)
    assert opened.status == HTTPStatus.OK
    reply = host.cancel()
    assert reply.status == HTTPStatus.OK and reply.body["result"]["accepted"] is False
    assert host.service._live_stream.running, "the stream is untouched"
    assert host.post("stream/close", request_id="close-1").status == HTTPStatus.OK


def test_a_program_still_in_preflight_is_not_accepted(host, monkeypatch):
    replies = []
    real = choreography_module.preflight_choreography

    def preflight(*args, **kwargs):
        replies.append(host.cancel())
        return real(*args, **kwargs)

    monkeypatch.setattr(choreography_module, "preflight_choreography", preflight)
    original = host.samples("wave")  # uses the patched name once, harmlessly
    replies.clear()
    since = len(host.arm.backend.command_history)
    reply = host.run("choreography", "wave")
    assert replies[0].body["result"]["accepted"] is False
    assert reply.body["result"]["cancelled"] is False
    assert np.array_equal(history(host.arm, since), original[1:])


def stop_in_the_ramp(host, *, with_cancel):
    """STOP from another thread while the program (or its ramp) is in flight."""
    outcome = {}

    def stop():
        outcome["thread"] = threading.Thread(
            target=lambda: outcome.update(stop=host.post("stop", request_id="stop-1")))
        outcome["thread"].start()
        end = time.monotonic() + 5
        while host.arm.backend.stop_count < 1 and time.monotonic() < end:
            time.sleep(0.001)

    actions = {63: stop}
    if with_cancel:
        actions[60] = lambda: outcome.update(cancel=host.cancel())
    since = len(host.arm.backend.command_history)
    with hooked(host.arm, actions):
        reply = host.run("choreography", "wave")
    outcome["thread"].join(10)
    return reply, outcome, history(host.arm, since)


def test_stop_during_the_ramp_wins_and_is_terminal_with_the_usual_single_latch(tmp_path):
    (tmp_path / "plain").mkdir()
    (tmp_path / "ramp").mkdir()
    with build_host(tmp_path / "plain") as plain:
        _, _, plain_commands = stop_in_the_ramp(plain, with_cancel=False)
        plain_stops = plain.arm.backend.stop_count
    with build_host(tmp_path / "ramp") as host:
        reply, outcome, commands = stop_in_the_ramp(host, with_cancel=True)
        assert outcome["cancel"].body["result"]["accepted"] is True
        assert outcome["stop"].status == HTTPStatus.OK
        assert reply.status == HTTPStatus.CONFLICT, "the cancelled program did not report success"
        assert "cancelled" not in reply.body.get("result", {})
        assert len(commands) == 63, "no command is written after STOP"
        assert len(commands) == len(plain_commands)
        assert host.arm.backend.stop_count == plain_stops == 1
        assert host.service.watchdog.status["state"] == "stopped"
        # Terminal: nothing runs afterwards and a late cancel is refused.
        assert host.run("choreography", "wave").status == HTTPStatus.CONFLICT
        late = host.cancel()
        assert late.status == HTTPStatus.CONFLICT and late.body["ok"] is False
        assert host.arm.backend.stop_count == 1


def test_cancel_after_stop_is_refused(host):
    assert host.post("stop", request_id="stop-1").status == HTTPStatus.OK
    reply = host.cancel()
    assert reply.status == HTTPStatus.CONFLICT
    assert reply.body["ok"] is False and "result" not in reply.body


def test_cancel_after_a_watchdog_trip_is_refused(host):
    host.service.watchdog._reason = "supervisor heartbeat expired"
    reply = host.cancel()
    assert reply.status == HTTPStatus.CONFLICT and reply.body["ok"] is False


def test_cancel_never_touches_the_gripper(host, monkeypatch):
    writes = []

    def forbidden(*args, **kwargs):
        writes.append((args, kwargs))
        raise AssertionError("a soft cancel must not command the gripper")

    monkeypatch.setattr(host.arm.backend, "write_tool_position", forbidden)
    reply, replies, _ = cancel_during(host, "choreography", "wave", 60)
    assert reply.body["result"]["cancelled"] is True and writes == []


def test_the_route_is_unreachable_with_the_agent_token_and_not_in_any_agent_surface(host, tmp_path):
    service = host.service
    assert service.trusted_host_authorized("Bearer host")
    assert not service.trusted_host_authorized("Bearer agent")
    assert not service.trusted_host_authorized(None)
    body = {"request_id": "x-1"}
    agent = service.dispatch("POST", "/v1/trusted/cancel", body)
    assert agent.status != HTTPStatus.OK and "result" not in agent.body
    relay = BrokerRelayService(
        backend=service, token="relay",
        agent_profile=CapabilityProfile.from_document(
            {"schema_version": 1, "name": "t", "tools": [], "cameras": [], "limits": {}}),
    )
    relayed = relay.dispatch("POST", "/v1/trusted/cancel", body)
    assert relayed.status != HTTPStatus.OK and "result" not in relayed.body
    assert not any("cancel" in route for pair in BROKER_CAPABILITY_ROUTES.values() for route in pair)
    assert not any("cancel" in name for name in BROKER_CAPABILITY_ROUTES)
    source = pathlib.Path(__file__).resolve().parents[1] / "src" / "soarm101_motion"
    mentions = sorted(
        str(path.relative_to(source)) for path in source.rglob("*.py")
        if "trusted/cancel" in path.read_text(encoding="utf-8")
    )
    assert mentions == ["broker.py"]
    # The agent surface never grew a cancel action.
    with pytest.raises(ValueError):
        host.executor.execute("cancel", {})


def test_cancel_takes_exactly_a_request_id(host):
    assert host.post("cancel").status == HTTPStatus.BAD_REQUEST
    assert host.post("cancel", request_id="a", name="wave").status == HTTPStatus.BAD_REQUEST
    assert host.post("cancel", request_id="bad id!").status == HTTPStatus.BAD_REQUEST
    assert host.service.dispatch_trusted_host("GET", "/v1/trusted/cancel", {}).status == HTTPStatus.NOT_FOUND


def test_cancel_is_audited_and_does_not_use_the_motion_request_table(host):
    table = dict(host.service._replay_requests)
    for _ in range(3):
        assert host.cancel("same-id").status == HTTPStatus.OK  # no reuse conflict
    assert host.service._replay_requests == table
    program = host.run("choreography", "wave")
    assert program.status == HTTPStatus.OK
    reused = [k for k in host.service._replay_requests if k.startswith("choreography")][0]
    assert host.cancel(reused).status == HTTPStatus.OK  # an id a motion used
    events = [json.loads(line) for line in
              host.service.event_path.read_text(encoding="utf-8").splitlines()]
    cancels = [e for e in events if e["action"] == "trusted_cancel"]
    assert len(cancels) == 4
    assert all(e["ok"] and e["result"]["accepted"] is False for e in cancels)


def test_cancel_uses_the_policy_limits_not_the_caller(host, monkeypatch):
    seen = []
    real = host.arm.motion.request_soft_cancel

    def spy(**kwargs):
        seen.append(kwargs)
        return real(**kwargs)

    monkeypatch.setattr(host.arm.motion, "request_soft_cancel", spy)
    host.cancel()
    assert seen == [{"max_speed": math.radians(SPEED_DEG),
                     "max_acceleration": math.radians(ACCEL_DEG)}]


# ----------------------------------------------------------------- controller


def make_arm():
    arm = SOARM101.simulated(config=CONFIG, realtime=False)
    arm.connect()
    arm.enable()
    return arm


def sweep_case(arm, program, policy, at, *, speed=SPEED_DEG, accel=ACCEL_DEG, trajectory=None):
    """Play ``program``, request a soft cancel after command ``at``; return the outcome."""
    arm.backend._positions.update(dict(zip(ARM_JOINTS, program.frames[0].joints_rad)))
    if trajectory is None:
        trajectory = preflight_choreography(arm, program, policy).trajectory
    original = oracle_samples(trajectory)
    since = len(arm.backend.command_history)
    accepted = []
    request = lambda: accepted.append(  # noqa: E731
        arm.motion.request_soft_cancel(
            max_speed=math.radians(speed), max_acceleration=math.radians(accel)))
    with hooked(arm, {at: request}):
        result = arm.play_trajectory(trajectory, move_to_start=False, wait=True, joint_only=True)
    return original, history(arm, since), result, accepted


def check_outcome(original, commands, result, accepted, at, *, speed, accel, tail_only=False):
    assert result.accepted and result.completed
    assert accepted == [True], "in flight when asked"
    full = np.vstack([original[0], commands])
    if result.cancelled:
        # A slower request cannot undo what already ran: judge from the entry samples on.
        check_limits(full[max(at - 1, 0):] if tail_only else full, speed_deg=speed, accel_deg=accel)
        assert at < len(commands) < len(original) - 1
        assert np.array_equal(commands[:at], original[1:at + 1])
        assert distance_to_path(commands[at:], original) < 1e-8
        assert np.array_equal(commands[-1], commands[-2]), "comes to rest"
        assert np.abs(commands[-1] - original[-1]).max() > 0 or len(commands) == len(original) - 1
    else:
        assert np.array_equal(commands, original[1:]), "not cancelled means untouched"


@pytest.fixture(scope="module")
def sweep_program():
    arm = make_arm()
    origin = tuple(arm.get_joint_positions().positions[name] for name in ARM_JOINTS)
    program = wave(origin)
    return origin, program, policy_for(program)


N_SAMPLES = 200  # 4 s at 50 Hz


@pytest.mark.parametrize("at", [1, 2, 3, 5, 8, 13, 21, 34, 50, 55, 70, 89, 100, 110, 123, 144,
                                160, 175, 185, 190, 193, 195, 196, 197, 198, 199])
def test_a_sweep_of_cancel_times_always_stays_within_limits_and_on_the_path(sweep_program, at):
    origin, program, policy = sweep_program
    arm = make_arm()
    arm.backend._positions.update(dict(zip(ARM_JOINTS, origin)))
    original, commands, result, accepted = sweep_case(arm, program, policy, at)
    assert len(original) == N_SAMPLES + 1
    check_outcome(original, commands, result, accepted, at, speed=SPEED_DEG, accel=ACCEL_DEG)
    assert arm.backend.stop_count == 0


@pytest.mark.parametrize("at", [20, 60, 100, 140])
@pytest.mark.parametrize("factor", [0.5, 0.2])
def test_a_slower_request_is_honoured_or_the_program_finishes_untouched(sweep_program, at, factor):
    origin, program, policy = sweep_program
    arm = make_arm()
    arm.backend._positions.update(dict(zip(ARM_JOINTS, origin)))
    speed, accel = SPEED_DEG * factor, ACCEL_DEG * factor
    original, commands, result, accepted = sweep_case(
        arm, program, policy, at, speed=speed, accel=accel)
    check_outcome(original, commands, result, accepted, at, speed=speed, accel=accel,
                  tail_only=True)


def test_every_cancel_time_and_the_cost_of_deciding(sweep_program):
    """Sweep every command index on one arm; time the ramp computation."""
    origin, program, policy = sweep_program
    arm = make_arm()
    arm.backend._positions.update(dict(zip(ARM_JOINTS, origin)))
    timings = []
    real = arm.motion._plan_soft_cancel_ramp

    def timed(*args, **kwargs):
        begin = time.perf_counter()
        try:
            return real(*args, **kwargs)
        finally:
            timings.append(time.perf_counter() - begin)

    arm.motion._plan_soft_cancel_ramp = timed
    cancelled = 0
    arm.backend._positions.update(dict(zip(ARM_JOINTS, program.frames[0].joints_rad)))
    trajectory = preflight_choreography(arm, program, policy).trajectory
    for at in range(1, N_SAMPLES, 2):
        original, commands, result, accepted = sweep_case(
            arm, program, policy, at, trajectory=trajectory)
        check_outcome(original, commands, result, accepted, at, speed=SPEED_DEG, accel=ACCEL_DEG)
        cancelled += result.cancelled
    del arm.motion._plan_soft_cancel_ramp
    assert cancelled > N_SAMPLES // 4, "most cancel times must really decelerate"
    assert len(timings) >= cancelled
    # Deciding happens before the tick's sleep; keep it a small part of the lateness budget.
    assert max(timings) < CONFIG.max_command_lateness_s / 2
    print(f"soft cancel plan: mean {1e3 * np.mean(timings):.2f} ms, "
          f"p99 {1e3 * np.percentile(timings, 99):.2f} ms, max {1e3 * max(timings):.2f} ms "
          f"over {len(timings)} plans (lateness budget {1e3 * CONFIG.max_command_lateness_s:.0f} ms)")


def test_a_program_that_already_exceeds_the_requested_limits_finishes_normally(sweep_program):
    origin, program, policy = sweep_program
    arm = make_arm()
    arm.backend._positions.update(dict(zip(ARM_JOINTS, origin)))
    original, commands, result, accepted = sweep_case(
        arm, program, policy, 50, speed=1.0, accel=5.0)
    assert result.completed and not result.cancelled and accepted == [True]
    assert np.array_equal(commands, original[1:])


def test_only_a_recorded_joint_only_program_is_eligible(sweep_program):
    origin, program, policy = sweep_program
    arm = make_arm()
    limits = {"max_speed": 0.1, "max_acceleration": 1.0}
    assert arm.motion.request_soft_cancel(**limits) is False  # nothing in flight
    target = {name: value + 0.2 for name, value in zip(ARM_JOINTS, origin)}
    outcomes = []
    with hooked(arm, {3: lambda: outcomes.append(arm.motion.request_soft_cancel(**limits))}):
        arm.move_joints(target, wait=True)
    assert outcomes == [False], "an ordinary move is never soft-cancelled"
    arm.backend._positions.update(dict(zip(ARM_JOINTS, origin)))
    trajectory = preflight_choreography(arm, program, policy).trajectory
    # A full replay that drives the gripper is not eligible either.
    outcomes.clear()
    with hooked(arm, {3: lambda: outcomes.append(arm.motion.request_soft_cancel(**limits))}):
        arm.play_trajectory(trajectory, move_to_start=False, wait=True, joint_only=False)
    assert outcomes == [False]
    for bad in (0.0, -1.0, math.nan, math.inf, True):
        with pytest.raises(InvalidCommandError):
            arm.motion.request_soft_cancel(max_speed=bad, max_acceleration=1.0)


def test_a_stop_before_the_ramp_is_still_a_stop_and_ignores_the_request(sweep_program):
    origin, program, policy = sweep_program
    arm = make_arm()
    arm.backend._positions.update(dict(zip(ARM_JOINTS, origin)))
    trajectory = preflight_choreography(arm, program, policy).trajectory
    answers = []

    def both():
        answers.append(arm.motion.request_soft_cancel(max_speed=1.0, max_acceleration=10.0))
        threading.Thread(target=arm.stop).start()
        end = time.monotonic() + 5
        while arm.backend.stop_count < 1 and time.monotonic() < end:
            time.sleep(0.001)

    from soarm101_motion.exceptions import MotionCancelledError

    with hooked(arm, {40: both}):
        with pytest.raises(MotionCancelledError):
            arm.play_trajectory(trajectory, move_to_start=False, wait=True, joint_only=True)
    assert answers == [True]
    assert len(arm.backend.command_history) == 40
    assert arm.motion.request_soft_cancel(max_speed=1.0, max_acceleration=10.0) is False


def test_motion_result_outputs_are_unchanged_unless_cancelled():
    plain = MotionResult(True, True, "m", {"a": 1.0})
    assert repr(plain) == "MotionResult(accepted=True, completed=True, message='m', final_positions={'a': 1.0})"
    assert plain.as_payload() == {
        "accepted": True, "completed": True, "message": "m", "final_positions": {"a": 1.0}}
    cancelled = MotionResult(True, True, cancelled=True)
    assert cancelled.as_payload()["cancelled"] is True and "cancelled=True" in repr(cancelled)
    assert MotionResult(True, True) == MotionResult(True, True, None, {}, False)
