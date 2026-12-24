"""Trusted-host bounded live joint stream: simulation only, no hardware."""

from __future__ import annotations

import contextlib
import dataclasses
import json
import math
import random
import time

import pytest

from soarm101_motion.broker import (
    AgentMotionRates,
    RobotBrokerService,
    load_trusted_choreography_catalog,
)
from soarm101_motion.broker_sdk import SDKAgentExecutor
from soarm101_motion.choreography import JointChoreography, JointFrame
from soarm101_motion.config import SOARM101Config
from soarm101_motion.constants import ARM_JOINTS
from soarm101_motion import live_stream
from soarm101_motion.live_stream import JointEnvelope, LiveJointStream, close_timeout_s, slew_step

DEG = math.radians(1.0)
OFFSETS = tuple(6 * DEG if name in {"shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"} else 0.0
                for name in ARM_JOINTS)


def wait_for(predicate, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


@contextlib.contextmanager
def build_host(tmp_path, *, speed=50, accel=500, offsets=OFFSETS, shift=None):
    """A simulated trusted host; ``shift`` moves the envelope centre off the measured start."""
    executor = SDKAgentExecutor(
        config=SOARM101Config(robot_id="so101"),
        rates=AgentMotionRates(joint_speed_deg_s=speed, joint_acceleration_deg_s2=accel),
        simulation=True, simulation_actions=True,
    )
    executor.execute("state", {})
    origin = tuple(executor._session.get_joint_positions().positions[n] for n in ARM_JOINTS)
    centre = tuple(o + (shift[i] if shift else 0.0) for i, o in enumerate(origin))
    envelope = JointEnvelope.author("presence", "so101", "simulation", centre, tuple(offsets))
    nod = list(origin)
    nod[ARM_JOINTS.index("wrist_flex")] += 3 * DEG
    program = JointChoreography.author(
        "nod", "so101", "simulation", (JointFrame(0, origin), JointFrame(1, tuple(nod)),
                                       JointFrame(2, origin)))
    doc = {
        "policy": {"robot_id": "so101", "calibration_id": "simulation",
                   "allowed_revisions": [envelope.revision, program.revision],
                   "max_speed_deg_s": speed, "max_acceleration_deg_s2": accel,
                   "max_duration_s": 6, "max_start_error_rad": 0.05},
        "programs": [{"name": program.name, "robot_id": "so101", "calibration_id": "simulation",
                      "revision": program.revision,
                      "frames": [{"at_s": f.at_s, "joints_rad": list(f.joints_rad)}
                                 for f in program.frames]}],
        "envelopes": [{"name": envelope.name, "robot_id": "so101", "calibration_id": "simulation",
                       "revision": envelope.revision, "center_rad": list(centre),
                       "max_offset_rad": list(offsets)}],
    }
    path = tmp_path / "catalog.json"
    path.write_text(json.dumps(doc))
    policy, catalog = load_trusted_choreography_catalog(path)
    service = RobotBrokerService(
        executor=executor, token="agent", trusted_host_token="host",
        allow_simulated_sdk_posts=True, watchdog_timeout_s=8, choreography_policy=policy,
        choreography_catalog=catalog, event_path=tmp_path / "events.jsonl")
    service.watchdog.start()
    service.watchdog.heartbeat()
    try:
        yield service, executor, envelope, program, origin
    finally:
        stream = service._live_stream
        if stream is not None and stream.running:
            try:
                stream.close()
            except Exception:
                pass
        service.watchdog.close()
        executor.close()


@pytest.fixture
def host(tmp_path):
    with build_host(tmp_path) as parts:
        yield parts


def post(service, route, **payload):
    return service.dispatch_trusted_host("POST", f"/v1/trusted/stream/{route}", payload)


def open_stream(service, envelope, request_id="open-1"):
    return post(service, "open", request_id=request_id, name=envelope.name, revision=envelope.revision)


def positions(executor):
    got = executor._session.get_joint_positions().positions
    return [got[name] for name in ARM_JOINTS]


def test_the_slew_limiter_never_exceeds_the_speed_or_acceleration_limits():
    rng = random.Random(7)
    dt, vmax, amax = 0.05, math.radians(50), math.radians(500)
    pos, vel, target = 0.0, 0.0, 0.0
    envelope = 6 * DEG
    prev_vel = 0.0
    for i in range(4000):
        if i % 3 == 0:
            target = rng.choice([-envelope, envelope, rng.uniform(-envelope, envelope), 0.0])
        new_pos, new_vel = slew_step(pos, vel, target, vmax, amax, dt)
        speed = (new_pos - pos) / dt
        assert abs(speed) <= vmax * 1.001
        assert abs(speed - prev_vel) <= amax * dt * 1.001
        assert abs(new_pos) <= envelope * 1.0001, "overshot the requested range"
        prev_vel, pos, vel = speed, new_pos, new_vel


def test_the_limiter_comes_to_rest_on_the_target():
    pos, vel = 0.0, 0.0
    for _ in range(200):
        pos, vel = slew_step(pos, vel, 5 * DEG, math.radians(50), math.radians(500), 0.05)
    assert pos == pytest.approx(5 * DEG, abs=1e-4) and abs(vel) < 1e-3


def test_an_envelope_is_pinned_and_bounded():
    origin = (0.0,) * 5
    envelope = JointEnvelope.author("presence", "so101", "simulation", origin, (DEG,) * 5)
    with pytest.raises(ValueError, match="content differs"):
        JointEnvelope("presence", "so101", "simulation", origin, (2 * DEG,) * 5, envelope.revision)
    with pytest.raises(ValueError, match="0..15 degrees"):
        JointEnvelope.author("wide", "so101", "simulation", origin, (16 * DEG,) * 5)
    with pytest.raises(ValueError, match="nonzero"):
        JointEnvelope.author("none", "so101", "simulation", origin, (0.0,) * 5)


def test_open_follow_clamp_and_close_return_to_the_centre(host):
    service, executor, envelope, _program, origin = host
    assert open_stream(service, envelope).status == 200
    flex = ARM_JOINTS.index("wrist_flex")
    lift = ARM_JOINTS.index("shoulder_lift")
    pan = ARM_JOINTS.index("shoulder_pan")
    try:
        reply = post(service, "offsets", offsets_rad=[0.0, 0.0, 0.0, 4 * DEG, 0.0])
        assert reply.status == 200 and reply.body["result"]["clamped"] is False
        assert wait_for(lambda: abs(positions(executor)[flex] - origin[flex] - 4 * DEG) < 0.3 * DEG)
        # Far outside the range: clamped to the pinned 6 deg, and a locked joint stays locked.
        reply = post(service, "offsets", offsets_rad=[1.0, 1.0, 0.0, 1.0, 0.0])
        assert reply.body["result"]["clamped"] is True
        assert wait_for(lambda: positions(executor)[flex] - origin[flex] > 5.5 * DEG)
        time.sleep(0.4)
        now = positions(executor)
        assert now[flex] - origin[flex] <= 6 * DEG + 1e-6
        assert now[lift] - origin[lift] <= 6 * DEG + 1e-6
        assert now[pan] == pytest.approx(origin[pan], abs=1e-9)
    finally:
        closed = post(service, "close", request_id="close-1")
    assert closed.status == 200
    assert max(abs(a - b) for a, b in zip(positions(executor), origin)) < 0.2 * DEG
    assert not executor._session.motion.is_streaming
    assert service.dispatch_trusted_host("GET", "/v1/trusted/stream", {}).body["result"]["active"] is False


def test_it_heads_back_to_the_centre_when_setpoints_stop(host):
    service, executor, envelope, _program, origin = host
    assert open_stream(service, envelope).status == 200
    flex = ARM_JOINTS.index("wrist_flex")
    post(service, "offsets", offsets_rad=[0.0, 0.0, 0.0, 5 * DEG, 0.0])
    assert wait_for(lambda: positions(executor)[flex] - origin[flex] > 4 * DEG)
    # No more setpoints: after the timeout it settles at the centre by itself.
    assert wait_for(lambda: abs(positions(executor)[flex] - origin[flex]) < 0.2 * DEG, timeout=4.0)
    assert post(service, "close", request_id="close-2").status == 200


def test_open_requires_the_exact_pinned_envelope_and_the_centre_pose(host):
    service, executor, envelope, _program, origin = host
    assert post(service, "open", request_id="a", name="presence", revision="sha256:" + "0" * 64).status == 409
    assert post(service, "open", request_id="b", name="nod", revision=envelope.revision).status == 409
    bad = post(service, "open", request_id="c", name="presence", revision=envelope.revision, extra=1)
    assert bad.status == 400
    assert service.dispatch("POST", "/v1/trusted/stream/open", {}).status == 404
    # Away from the centre pose the stream is refused rather than snapping there.
    arm = executor._session
    arm.enable()
    moved = dict(zip(ARM_JOINTS, origin))
    moved["wrist_flex"] += 5 * DEG
    arm.move_joints(moved) if hasattr(arm, "move_joints") else arm.motion.move_joints(moved)
    refused = open_stream(service, envelope, "d")
    assert refused.status == 409 and "centre" in refused.body["error"]


def test_offsets_without_a_stream_or_with_bad_values_are_refused(host):
    service, _executor, envelope, _program, _origin = host
    assert post(service, "offsets", offsets_rad=[0.0] * 5).status == 409
    assert open_stream(service, envelope).status == 200
    assert post(service, "offsets", offsets_rad=[0.0] * 4).status == 400
    assert post(service, "offsets", offsets_rad=[0.0, 0.0, 0.0, float("nan"), 0.0]).status == 400
    assert post(service, "offsets", offsets_rad=[True, 0, 0, 0, 0]).status == 400
    assert open_stream(service, envelope, "again").status == 409
    assert post(service, "close", request_id="x").status == 200


def test_a_pinned_program_cannot_run_while_the_stream_is_open(host):
    service, _executor, envelope, program, _origin = host
    assert open_stream(service, envelope).status == 200
    refused = service.dispatch_trusted_host("POST", "/v1/trusted/choreography", {
        "request_id": "nod-1", "name": program.name, "revision": program.revision})
    assert refused.status == 409
    assert post(service, "close", request_id="close-3").status == 200
    ran = service.dispatch_trusted_host("POST", "/v1/trusted/choreography", {
        "request_id": "nod-2", "name": program.name, "revision": program.revision})
    assert ran.status == 200, ran.body


def test_stop_ends_the_stream_and_further_setpoints_are_refused(host):
    service, executor, envelope, _program, _origin = host
    assert open_stream(service, envelope).status == 200
    assert service.dispatch_trusted_host("POST", "/v1/trusted/stop", {"request_id": "stop-1"}).status == 200
    stream = service._live_stream
    assert wait_for(lambda: not stream.active and stream.error is not None)
    assert post(service, "offsets", offsets_rad=[0.0] * 5).status == 409
    assert not executor._session.motion.is_streaming


def test_a_tripped_watchdog_stops_the_stream(host):
    service, executor, envelope, _program, _origin = host
    assert open_stream(service, envelope).status == 200
    service.watchdog._trip_callback("test trip")
    with service.watchdog._lock:
        service.watchdog._reason = "test trip"
    stream = service._live_stream
    assert wait_for(lambda: not stream.active and stream.error is not None)
    assert post(service, "offsets", offsets_rad=[0.0] * 5).status == 409


def test_open_and_close_are_audited(host, tmp_path):
    service, _executor, envelope, _program, _origin = host
    assert open_stream(service, envelope).status == 200
    assert post(service, "close", request_id="close-4").status == 200
    actions = [json.loads(line)["action"] for line in (tmp_path / "events.jsonl").read_text().splitlines()]
    assert "trusted_stream_open" in actions and "trusted_stream_close" in actions


def test_the_catalog_advertises_envelopes_but_not_as_targets(host):
    service, *_ = host
    listed = service.dispatch_trusted_host("GET", "/v1/trusted/catalog", {}).body["result"]
    assert [e["name"] for e in listed["envelopes"]] == ["presence"]
    assert all(t["name"] != "presence" for t in listed["targets"])


def trusted(service, route, **payload):
    return service.dispatch_trusted_host("POST", f"/v1/trusted/{route}", payload)


def assert_stopped(service, response):
    assert response.status == 200, response.body
    assert response.body["result"]["holding"] is True
    assert service.watchdog.status["state"] == "stopped"


def test_stop_is_admitted_when_the_motion_request_table_is_full(host):
    service, _executor, envelope, _program, _origin = host
    assert open_stream(service, envelope).status == 200
    for index in range(1000):
        service._replay_requests[f"used-{index}"] = ({}, None)
    refused = trusted(service, "choreography", request_id="more", name="nod", revision="x")
    assert refused.status == 409 and "capacity" in refused.body["error"]
    assert_stopped(service, trusted(service, "stop", request_id="stop-now"))


def test_stop_is_admitted_with_an_id_a_motion_request_already_used(host):
    service, executor, *_ = host
    executor._session.enable()
    assert trusted(service, "choreography", request_id="same", name="nod", revision="x").status == 409
    recorded = service._replay_requests["same"]
    assert_stopped(service, trusted(service, "stop", request_id="same"))
    assert service._replay_requests["same"] is recorded


def test_repeating_a_finished_stop_returns_its_outcome_without_a_second_latch(host, monkeypatch):
    service, executor, *_ = host
    executor._session.enable()
    calls = []
    original = executor.execute
    monkeypatch.setattr(executor, "execute", lambda action, request: (
        calls.append(action), original(action, request))[1])
    first = trusted(service, "stop", request_id="once")
    assert_stopped(service, first)
    assert trusted(service, "stop", request_id="once") == first
    assert calls == ["stop"]
    assert trusted(service, "stop", request_id="another").status == 409


# -- start outside the envelope: slew, never snap -------------------------------------
def drive_to_centre(tmp_path, monkeypatch, speed, accel, error, range_rad=0.0):
    """Open a stream whose measured start is ``error`` off the centre; tick until at centre."""
    monkeypatch.setattr(LiveJointStream, "_run", lambda self: None)  # drive the ticks by hand
    pan = ARM_JOINTS.index("shoulder_pan")
    shift = [0.0] * 5
    shift[pan] = error  # centre is `error` away from where the arm really is
    offsets = list(OFFSETS)
    offsets[pan] = range_rad
    with build_host(tmp_path, speed=speed, accel=accel, offsets=offsets, shift=shift) as parts:
        service, executor, envelope, _program, origin = parts
        assert open_stream(service, envelope).status == 200
        stream, arm = service._live_stream, executor._session
        dt = 1.0 / stream.hz
        sent = []
        original = arm.stream_joint_target
        monkeypatch.setattr(arm, "stream_joint_target",
                            lambda p, **k: (sent.append(dict(p)), original(p, **k))[1])
        centre = list(envelope.center_rad)
        stream._closing = True  # recentre and finish like a close
        for count in range(3000):
            stream._tick(list(centre))
            if count >= 40 and stream._at_centre():  # keep sampling like the live thread does
                break
        else:
            raise AssertionError("never reached the centre")
        rows = [dict(zip(ARM_JOINTS, origin)), *sent]
        speeds = [[(b[n] - a[n]) / dt for n in ARM_JOINTS] for a, b in zip(rows, rows[1:])]
        accs = [[(b[i] - a[i]) / dt for i in range(5)] for a, b in zip(speeds, speeds[1:])]
        return stream, rows, speeds, accs


@pytest.mark.parametrize("speed,accel", [(8, 25), (24, 75), (50, 500)])
@pytest.mark.parametrize("error", [0.0015, 0.01, 0.019])
def test_a_zero_range_joint_off_centre_is_slewed_within_the_pinned_limits(
        tmp_path, monkeypatch, speed, accel, error):
    stream, rows, speeds, accs = drive_to_centre(tmp_path, monkeypatch, speed, accel, error)
    pan = ARM_JOINTS.index("shoulder_pan")
    assert stream._speed <= math.radians(speed) * 1.0001
    assert stream._acceleration <= math.radians(accel) * 1.0001
    assert max(abs(v[i]) for v in speeds for i in range(5)) <= stream._speed * 1.001
    assert max(abs(a[i]) for a in accs for i in range(5)) <= stream._acceleration * 1.001
    pans = [r["shoulder_pan"] for r in rows]
    centre = stream.envelope.center_rad[pan]
    # Never farther from the centre than the start, and never across to the other side.
    sign = math.copysign(1.0, pans[0] - centre)
    assert all(math.copysign(1.0, p - centre) == sign or abs(p - centre) < 1e-12 for p in pans)
    assert all(abs(b - centre) <= abs(a - centre) + 1e-12 for a, b in zip(pans, pans[1:]))
    assert abs(pans[-1] - centre) < 1e-3


@pytest.mark.parametrize("speed,accel", [(8, 25), (50, 500)])
def test_a_joint_outside_a_small_range_is_slewed_back_inside_it(tmp_path, monkeypatch, speed, accel):
    stream, rows, speeds, accs = drive_to_centre(
        tmp_path, monkeypatch, speed, accel, 0.019, range_rad=0.005)
    pan = ARM_JOINTS.index("shoulder_pan")
    centre = stream.envelope.center_rad[pan]
    assert max(abs(a[pan]) for a in accs) <= stream._acceleration * 1.001
    assert max(abs(v[pan]) for v in speeds) <= stream._speed * 1.001
    pans = [r["shoulder_pan"] for r in rows]
    assert all(abs(b - centre) <= abs(a - centre) + 1e-12 for a, b in zip(pans, pans[1:]))
    # The hard bounds have tightened to the envelope itself.
    assert stream._hi[pan] == pytest.approx(centre + 0.005)
    assert stream._lo[pan] == pytest.approx(centre - 0.005)


def test_the_open_workspace_check_includes_the_path_from_the_measured_start(tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(live_stream, "validate_workspace_path_from_measured_start",
                        lambda model, samples, **k: seen.append(list(samples)))
    shift = [0.019, 0.0, 0.0, 0.0, 0.0]
    with build_host(tmp_path, shift=shift) as (service, _executor, envelope, _p, origin):
        assert open_stream(service, envelope).status == 200
    samples = [[s[n] for n in ARM_JOINTS] for s in seen[0]]
    assert samples[0] == pytest.approx(list(origin))
    assert samples[-1] != pytest.approx(list(origin))
    assert list(envelope.center_rad) in [pytest.approx(s) for s in samples] or any(
        s == pytest.approx(list(envelope.center_rad)) for s in samples)


# -- close timeout ---------------------------------------------------------------------
def test_the_close_timeout_follows_the_pinned_rates_and_stays_finite():
    slow = close_timeout_s(math.radians(15), 0.0, math.radians(2), math.radians(25))
    assert 15 / 2 < slow < 120  # more than the bare travel time at 2 deg/s, but finite
    fast = close_timeout_s(math.radians(1), 0.0, math.radians(50), math.radians(500))
    assert fast == live_stream.CLOSE_TIMEOUT_S  # never below the old minimum
    assert close_timeout_s(math.radians(15), math.radians(50), 1e-3, 1e-3) < float("inf")


def test_closing_from_the_edge_at_a_slow_rate_does_not_time_out(tmp_path, monkeypatch):
    # Shrink the minimum so only the rate-derived timeout can let this close succeed.
    monkeypatch.setattr(live_stream, "CLOSE_TIMEOUT_S", 0.5)
    flex = ARM_JOINTS.index("wrist_flex")
    offsets = [0.0, 0.0, 0.0, 15 * DEG, 0.0]
    with build_host(tmp_path, speed=8, accel=25, offsets=offsets) as (service, executor, envelope, _p, origin):
        assert open_stream(service, envelope).status == 200
        service._live_stream.setpoint_timeout_s = 60.0  # hold the setpoint at the edge
        post(service, "offsets", offsets_rad=[0.0, 0.0, 0.0, 15 * DEG, 0.0])
        assert wait_for(lambda: positions(executor)[flex] - origin[flex] > 14 * DEG, timeout=12)
        closed = post(service, "close", request_id="slow-close")
        assert closed.status == 200, closed.body
        assert closed.body["result"]["ended_reason"] == "closed"
        assert closed.body["result"]["error"] is None
        assert max(abs(a - b) for a, b in zip(positions(executor), origin)) < 0.2 * DEG


# -- session expiry ----------------------------------------------------------------------
def test_an_expired_session_recentres_ends_with_hold_and_refuses_offsets(host):
    service, executor, envelope, _program, origin = host
    assert open_stream(service, envelope).status == 200
    stream = service._live_stream
    flex = ARM_JOINTS.index("wrist_flex")
    post(service, "offsets", offsets_rad=[0.0, 0.0, 0.0, 5 * DEG, 0.0])
    assert wait_for(lambda: positions(executor)[flex] - origin[flex] > 4 * DEG)
    stops = executor._session.backend.stop_count
    stream.max_session_s = 0.0  # expire now
    assert wait_for(lambda: not stream.active, timeout=2)
    assert post(service, "offsets", offsets_rad=[0.0, 0.0, 0.0, 1 * DEG, 0.0]).status == 409
    assert wait_for(lambda: not stream.running, timeout=6)
    status = service.dispatch_trusted_host("GET", "/v1/trusted/stream", {}).body["result"]
    assert status["active"] is False and status["ended_reason"] == "session_expired"
    assert status["error"] is None and status["stop"] is None
    assert not executor._session.motion.is_streaming
    assert max(abs(a - b) for a, b in zip(positions(executor), origin)) < 0.2 * DEG
    assert executor._session.backend.stop_count == stops + 1  # the normal HOLD, not a STOP
    assert service.watchdog.status["state"] != "stopped"
    assert post(service, "offsets", offsets_rad=[0.0] * 5).status == 409
    closed = post(service, "close", request_id="late-close")
    assert closed.status == 200 and closed.body["result"]["ended_reason"] == "session_expired"
    assert post(service, "close", request_id="late-close-2").status == 200
    assert open_stream(service, envelope, "reopen").status == 200
    assert post(service, "offsets", offsets_rad=[0.0] * 5).status == 200
    assert post(service, "close", request_id="end").body["result"]["ended_reason"] == "closed"


def test_ended_reason_distinguishes_open_closed_and_failed(host):
    service, _executor, envelope, _program, _origin = host
    assert open_stream(service, envelope).status == 200
    assert service.dispatch_trusted_host("GET", "/v1/trusted/stream", {}).body["result"]["ended_reason"] is None
    assert post(service, "close", request_id="c").body["result"]["ended_reason"] == "closed"
    assert open_stream(service, envelope, "o2").status == 200
    stream = service._live_stream
    service.dispatch_trusted_host("POST", "/v1/trusted/stop", {"request_id": "s"})
    assert wait_for(lambda: stream.error is not None)
    assert stream.status()["ended_reason"] == "failed"


# -- settled end-of-stream and stream feedback ----------------------------------------------
def test_close_waits_for_the_servos_to_settle_so_a_program_can_follow(host):
    service, executor, envelope, program, _origin = host
    backend = executor._session.backend
    backend.realtime = True  # make the settle poll behave like hardware
    until = [0.0]
    real_stop, real_state = backend.stop, backend.get_hardware_state
    backend.stop = lambda: (real_stop(), until.__setitem__(0, time.monotonic() + 0.3))[0]
    backend.get_hardware_state = lambda: dataclasses.replace(
        real_state(), moving=time.monotonic() < until[0])
    assert open_stream(service, envelope).status == 200
    assert service.dispatch_trusted_host("GET", "/v1/trusted/stream", {}).body["result"]["settled"] is None
    closed = post(service, "close", request_id="settle-close")
    assert closed.status == 200 and closed.body["result"]["settled"] is True
    ran = service.dispatch_trusted_host("POST", "/v1/trusted/choreography", {
        "request_id": "right-after", "name": "nod", "revision": program.revision})
    assert ran.status == 200, ran.body
    assert ran.body["result"]["settled"] is True


def test_a_stream_that_never_settles_closes_with_settled_false_and_no_stop(host):
    service, executor, envelope, _program, _origin = host
    backend = executor._session.backend
    backend.realtime = True
    real_state = backend.get_hardware_state
    assert open_stream(service, envelope).status == 200
    backend.get_hardware_state = lambda: dataclasses.replace(real_state(), moving=True)
    started = time.monotonic()
    closed = post(service, "close", request_id="never")
    assert closed.status == 200, closed.body
    assert closed.body["result"]["settled"] is False and closed.body["result"]["error"] is None
    assert time.monotonic() - started < 6.0
    assert service.watchdog.status["state"] != "stopped"


def test_a_fault_while_the_stream_settles_is_a_stop(host):
    service, executor, envelope, _program, _origin = host
    backend = executor._session.backend
    real_stop, real_state = backend.stop, backend.get_hardware_state
    flag = [False]
    backend.stop = lambda: (real_stop(), flag.__setitem__(0, True))[0]
    backend.get_hardware_state = lambda: dataclasses.replace(
        real_state(), faulted=flag[0], fault_message="servo fault")
    assert open_stream(service, envelope).status == 200
    assert post(service, "close", request_id="faulty").status == 409
    assert service.watchdog.status["state"] == "stopped"


def test_feedback_is_null_then_reports_slew_limiting_and_tracking_error(tmp_path, monkeypatch):
    monkeypatch.setattr(LiveJointStream, "_run", lambda self: None)  # drive the ticks by hand
    with build_host(tmp_path) as (service, executor, envelope, _program, _origin):
        assert open_stream(service, envelope).status == 200
        stream, arm = service._live_stream, executor._session
        status = stream.status()
        assert status["slew_limited"] is False and status["tracking_error_rad"] is None
        monkeypatch.setattr(arm, "get_joint_positions",
                            lambda *a, **k: pytest.fail("feedback must not read the bus"))
        far = list(envelope.center_rad)
        far[ARM_JOINTS.index("wrist_flex")] += 6 * DEG
        stream._tick(far)  # 20 Hz at 500 deg/s^2 cannot reach 6 deg in one tick
        status = stream.status()
        assert status["slew_limited"] is True
        assert status["tracking_error_rad"] == pytest.approx(0.0, abs=1e-9)
        assert stream.set_offsets([0.0, 0.0, 0.0, 6 * DEG, 0.0])["slew_limited"] is True
        for _ in range(200):
            stream._tick(far)
        assert stream.status()["slew_limited"] is False
        reply = stream.set_offsets([0.0, 0.0, 0.0, 6 * DEG, 0.0])
        assert reply["slew_limited"] is False and reply["tracking_error_rad"] is not None
        # The measured positions the guarded stream returns drive the error.
        real = arm.stream_joint_target

        def lagging(positions, **kwargs):
            result = real(positions, **kwargs)
            measured = dict(result.final_positions)
            measured["wrist_flex"] = positions["wrist_flex"] - 0.01
            return dataclasses.replace(result, final_positions=measured)

        monkeypatch.setattr(arm, "stream_joint_target", lagging)
        stream._tick(far)
        assert stream.status()["tracking_error_rad"] == pytest.approx(0.01)


def test_a_stream_ending_after_stop_does_not_latch_hold_again(host, monkeypatch):
    service, executor, envelope, _program, _origin = host
    assert open_stream(service, envelope).status == 200
    stream = service._live_stream
    held = []
    monkeypatch.setattr(executor._session, "stop_joint_stream", lambda **_: held.append(1))
    assert trusted(service, "stop", request_id="race").status == 200
    with pytest.raises(PermissionError):
        stream._finish()
    assert held == []


@pytest.mark.parametrize("name", [["presence"], {"a": 1}, 3, None])
def test_open_with_a_non_string_name_is_refused(host, name):
    service, _executor, envelope, *_ = host
    assert post(service, "open", request_id="n", name=name, revision=envelope.revision).status == 409


def test_a_tool_without_gripper_feedback_is_refused_cleanly(host, monkeypatch):
    from soarm101_motion.tools import PassiveTool

    service, executor, _envelope, program, _origin = host
    monkeypatch.setattr(executor._session, "tool", PassiveTool("probe"))
    reply = trusted(service, "choreography", request_id="p", name=program.name, revision=program.revision)
    assert reply.status == 409 and "stock gripper" in reply.body["error"]
    with pytest.raises(ValueError, match="stock gripper"):
        executor.execute("gripper", {"target": "close"})
    assert service.watchdog.status["state"] == "watching"
