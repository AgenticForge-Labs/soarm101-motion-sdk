# Trusted deterministic choreography capability (PR 3 of 5)

**Status:** Trusted choreography is available through the SDK's private host interface for supervised simulation and explicitly configured attended physical trials. Physical execution remains experimental: independent STOP qualification, calibrated clearance and final three-robot demonstration are outstanding. See [Safety](safety.md), [Architecture](architecture.md) and [Motion Programs](programs.md).

## Authority boundary

```text
Forge Conversationalist (LLM personality 4G and business tools)
          |
Forge Puppeteer (named gestures, emotional interpretation,
                  choreography authoring and loops)
          |
TRUSTED operator-selected Puppet SDK adapter (PR 4, later)
          |    - EXACT approved segment/revision
          v
SO-ARM101 Motion SDK (this PR)
  JointChoreography + ChoreographyPolicy
       -> read-only full-path preflight
       -> existing persistent SDK executor + supervisor watchdog
       -> SOARM101.play_trajectory (canonical motion controller)
       -> measured hardware feedback + STOP/HOLD
```

**4G is not a motion profile.** This SDK has no emotion, personality, voice, tool-agent or Conversationalist dependency. All robots may embody 4G simultaneously through Puppeteer in later PRs.

The **existing untrusted agent-as-policy** route remains unchanged, including the historical `AGENT_JOINT_MAX_DELTA_DEG` ±2° envelope. This module deliberately does **not** add a route to `_ACTION_FIELDS`, `BROKER_CAPABILITY_ROUTES`, `robotctl`, CLI or the SDK's old MCP executable. A model cannot create a trusted choreography grant by passing its own data.

The separately authorized choreography path is reusable by a trusted *human-owned* native SDK application and by the future Puppeteer operator-configured SDK adapter. It is neither a new motor driver nor an alternative emergency-stop system.

## Source contract

`src/soarm101_motion/choreography.py` exports:

- `JointFrame(at_s, joints_rad)`: one full five-joint, finite absolute target in canonical `ARM_JOINTS` order, radians, timestamp relative to program start. No gripper channel, action name, direct servo registers or Cartesian/world-relative motion.
- `JointChoreography.author(name, robot_id, calibration_id, frames)`: a finite reviewed segment, 2–256 keyframes, starting at t=0 and finishing in at most 30 s. The exact canonical content is identified by a `sha256:` revision; loading mutated/stale data is rejected.
- `ChoreographyPolicy(... allowed_revisions, max_duration_s, max_samples, max_start_error_rad, max_speed_deg_s, max_acceleration_deg_s2, allow_physical_trial=False)`: the trusted host's pin set, robot/calibration identity, duration, start and motion envelope. The policy limits are *additional*, never an SDK limit override.
- `preflight_choreography(arm, pattern, policy, speed_scale=1)`: **read-only** complete-path preflight. It checks the current measured start, exact revision/robot/calibration, SDK health/stationarity, retimes/resamples via `Trajectory`, and runs the canonical controller's per-sample joint-speed/acceleration validation and SDK workspace validator. It cannot silently move into the pattern's first pose or auto-enable physical torque.
- `execute_trusted_choreography(executor, watchdog, policy, pattern, speed_scale=1)`: requires an already-connected persistent `SDKAgentExecutor` and its **same** actively running `BrokerWatchdog`; no implicit device creation. Checks all identity, authority, lease, full path, and watchdog boundaries before motion. Calls the existing public `SOARM101.play_trajectory`, which performs a second fresh guarded preflight at execution, uses the SDK controller, and reports its outcome. It never opens another serial connection.

For physical trials, additional requirements are: the existing broker started in `--sdk-physical-actions` mode by the *trusted operator*, explicit catalog policy `allow_physical_trial=true`, a separate trusted-host token, active human lease bound to the real calibration, existing operator-enabled torque HOLD, an active watchdog, current SDK workspace checks, and available physical STOP/power isolation. The ordinary agent capability table remains unchanged; `/v1/trusted/choreography` is dispatched only after trusted-host authentication and cannot be invoked through agent routes or the relay. No automatic torque enable, auto-connect/reconnect, or rearm is added by this feature. These are **necessary but not evidence of physical qualification**.

To configure the broker, use its existing `--sdk-physical-actions`, explicit restricted `--profile`, and `--watchdog-timeout-s` options, then add `--trusted-choreography /absolute/path/to/catalog.json`. Set the environment variable named by `--trusted-host-token-env` to a token distinct from the general broker token. The selected robot file, calibration, live human lease, and torque HOLD remain operator-owned inputs. `--trusted-choreography` alone never selects physical mode, and a catalog without `allow_physical_trial: true` is rejected when physical mode is selected. Do not treat daemon startup or software preflight as a hardware qualification result.

For software CI, only the existing `SimulationBackend` is used; simulation can enable virtual torque after successful preflight. The physical path remains a supervised experimental one, not the default agent broker.

### Why this executes a complete path instead of chaining agent jogs

An authored 20 Hz sinusoid, nod, shake, or transition can have movement exceeding the ±2° untrusted jog envelope **only when it has been preapproved in its entirety**, pinned to a calibration, and passed the SDK's existing whole-path, rate and workspace checks. It is never implemented by chaining agent-policy jog requests or skipping SDK planning. Segment repetition and expressive meaning remain in Puppeteer, **not** in the SDK.

The SDK's ordinary recorded playback historically writes gripper goals at every sample. PR 3 adds a **default-preserving** `joint_only=True` option at the canonical `SOARM101.play_trajectory` and `MotionController.play_trajectory` boundary, and expressive execution always selects it. The authored trajectory's constant gripper channel records the measured start but the joint-only executor **never writes any gripper goal**. Ordinary recording replay keeps the existing default gripper semantics.

`preflight` and SDK completion are **not** proof of physical vertical direction, self-clearance in the real workspace, servo response, or a safety-rated emergency stop. The SDK's known history includes ~18.4° post-STOP elbow travel in an earlier physical trial. Keep hardware attended with readily accessible power isolation.

## Measured-start pinned target

`JointTarget` is a distinct immutable endpoint asset, hashed over its name,
robot ID, calibration ID and exactly five arm-joint values. The trusted-host
`preflight_joint_target` and `execute_trusted_joint_target` APIs use the same
operator `ChoreographyPolicy` revision allowlist. Under the existing executor
dispatch lock, the SDK measures the current arm state, validates the complete
measured-start-to-target path with the normal planner and workspace checks,
then executes through `SOARM101.play_trajectory(joint_only=True)`. It does not
write the gripper or enable physical torque. Existing session, lease, active
watchdog, STOP/HOLD, and physical-trial policy requirements remain in force.
For this timestamp-free endpoint API, the reviewed `max_duration_s` remains the
hard execution deadline and the SDK authors the measured path at one second
less than that deadline. The unchanged linear interpolation is checked by the
normal SDK speed, acceleration and workspace preflight; infeasible targets are
rejected without retiming. A policy deadline of one second or less is therefore
infeasible for joint targets.

This API is not in the untrusted action fields, broker route table, robotctl,
CLI or MCP. A higher-level host may expose only a fixed operator-selected
target through its existing performer/runtime ownership. Simulation tests do
not establish sensed neutral, physical settling, clearance or STOP quality.

## Interruption and failure

The existing broker watchdog runs independently of ordinary motion dispatch. During execution, it fences command admission on heartbeat/lease loss, invokes the SDK-owned STOP/HOLD attempt and retains its terminal state. Each segment also has a bounded deadline; failure or uncertain completion invokes the existing `_stop_after_failure` path and raises `ChoreographyExecutionError` with separate STOP evidence. There are no retries, automatic reconnects or automatic recovery after unconfirmed outcomes.

The returned success message is intentionally limited to `sdk_execution_completed_physical_settling_not_certified`. Follow-up robot telemetry and independently measured hardware positions remain a separate local qualification.

## Soft cancel

When a pinned choreography or joint target is in flight, the trusted host can ask
it to slow to a hold instead of sending STOP, so a person can talk over the robot
without ending the SDK session. `POST /v1/trusted/cancel` with exactly
`{"request_id"}` (host token only; it is not an agent, relay, `robotctl`, MCP or
profile route). It does not take the operation or dispatch lock, does not use the
motion request-ID table, and is audited as `trusted_cancel`. It replies 200 with
`{"accepted": bool, "detail": str}`; `accepted: false` means no pinned program is
in flight (including while one is still in preflight, or when only a live stream
is open: end that with `stream/close`). After a STOP or a tripped watchdog it is
refused with 409.

**This is not a STOP and not a safety-rated stop.** It is a convenience:

- `accepted: true` only means the request was recorded. The program may still
  finish normally (too little path left, or no deceleration within the pinned
  speed and acceleration fits); the program's own reply says which happened:
  `status: "cancelled_holding_on_path"` with `cancelled: true`, or the usual
  status with `cancelled: false`. A cancelled reply is a success, includes
  `final_joint_positions_rad` and `settled`, and a joint target skips its endpoint
  tolerance check only in that case.
- STOP always wins. A STOP during the ramp ends the program with the usual STOP
  semantics (terminal session, one latch); a soft cancel never delays or replaces it.
- The ramp walks the already-validated resampled samples with a path parameter whose
  rate falls from one sample per tick to zero (half-cosine, never increasing, never
  reversing, never past the last sample), so every command lies on the validated path
  and the original clock and one command per tick are kept. The first of several
  short ramp lengths whose full commanded sequence passes the controller's own speed,
  acceleration and command-step validators at the lower of the pinned and configured
  limits is used; otherwise the program is untouched. The gripper is never written.
- The arm is left partway along the path, holding. The next program's start check
  will refuse (a start outside the entry tolerance is refused, and one only just
  inside the preflight tolerance but outside the controller's own is refused by the
  SDK as a failed attempt with the usual STOP), so bring the arm back with a pinned
  joint target first: it plans from the measured pose.
- Evidence is simulation only. Whether a physical arm decelerates as commanded,
  and how far it coasts, has not been measured.

## Usage by a trusted host (simulation only)

```python
from soarm101_motion.choreography import (
    ChoreographyPolicy, JointChoreography, JointFrame,
    preflight_choreography, execute_trusted_choreography,
)

# In a trusted host, use an ALREADY-CONNECTED persistent SDKAgentExecutor
# and its existing BrokerWatchdog. Do not construct a new arm/USB owner.
arm = executor._session
measured = arm.get_joint_positions().positions
names = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
start = tuple(measured[name] for name in names)

frames = (JointFrame(0, start), JointFrame(1.0, start))
pattern = JointChoreography.author("still-check", "so101", "simulation", frames)
policy = ChoreographyPolicy(
    robot_id="so101", calibration_id="simulation",
    allowed_revisions=(pattern.revision,),
)
report = preflight_choreography(arm, pattern, policy)
# This call is only available to the already-authorized trusted host:
result = execute_trusted_choreography(executor, watchdog, policy, pattern)
```

The final Puppeteer adapter in PR 4 must use the SDK's **canonical** segment and policy revision pins, not copy these checks into Puppeteer or provide agent-supplied policy objects. It must maintain one host SDK connection and the existing watchdog.

## Software acceptance and Codex handoff

GitHub CI must run Python 3.10 and 3.12, full `uv run pytest`, Ruff, compilation, wheel build and CLI/GUI smoke as configured in `.github/workflows/ci.yml`. The focused simulation tests must establish:

- exact content hash and calibration identity, finite strict timestamps, five-joint schema and bounded full path;
- no actual motion/torque during preflight; no implicit path-to-start;
- successful simulator execution through the existing SDK;
- no new untrusted broker/MCP route or widening of agent policy;
- denial for missing watchdog, unapproved revision, stale measured entry, rate increase and unqualified physical mode;
- failure and STOP evidence with no autonomous retry.

After all five software PRs, local Codex will validate the *actual* Overhead taught pose, verify modeled versus real +Z, supervise 0.1 Hz breathing and bounded wrist behaviors, capture encoder traces, verify STOP drift and any effects of the wobble/trajectory profile work, and certify only what the attended measurements support. Use exact merged SDK and Puppeteer SHAs in that handoff. Never issue an unattended hardware command as part of CI.

## Private broker transport

The broker accepts `--trusted-choreography catalog.json` with supervised
`--sdk-simulation-actions` or explicitly selected `--sdk-physical-actions`.
Physical mode additionally requires a restricted explicit broker profile and a
catalog with `allow_physical_trial: true`. Set the environment variable named
by `--trusted-host-token-env` to a token distinct from the regular broker
token. The broker validates and pins the catalog and policy at startup. Its
loopback `/v1/trusted/choreography` route accepts only `request_id`, exact
`name`, and exact `revision`; `/v1/trusted/stop` and `/v1/trusted/cancel` (see
"Soft cancel") accept only `request_id`.
All these routes require the separate host token and stay out of the general
capability registry and agent relay. STOP ends the broker session's motion
authority and requires operator reconciliation through a fresh session.

## Live joint stream

A pinned choreography is a finished trajectory that starts and ends at rest. For
presence motion that follows live input (breathing, listening, talking), the
trusted host can instead hold a **live joint stream** open and send setpoints.
It is a trusted-host capability only: there is no agent, MCP or `robotctl`
route, no gripper motion and no raw servo access. Evidence is software and
**simulation only**; physical STOP/HOLD and watchdog qualification is not
implied.

**Envelope.** The operator pins a `JointEnvelope` in the catalog `envelopes`
list: `name`, `robot_id`, `calibration_id`, `revision` (SHA-256), `center_rad`
(five joints) and `max_offset_rad` (five values, each 0 to 15 degrees, at least
one nonzero). The envelope revision must be in the policy `allowed_revisions`.
`GET /v1/trusted/catalog` lists envelopes as `{name, revision, max_offset_rad}`;
they are never listed as targets. The stream uses the policy speed and
acceleration ceilings and cannot widen the host's motion rates.

**Routes** (host token, `/v1/trusted/stream...`):

| Route | Payload | Reply |
| --- | --- | --- |
| `POST .../open` | `request_id`, `name`, `revision` | stream status |
| `POST .../offsets` | `offsets_rad`: five finite numbers in joint order | `active`, `clamped`, `slew_limited`, `tracking_error_rad` |
| `POST .../close` | `request_id` | final status (`settled`, `ended_reason`) |
| `GET /v1/trusted/stream` | none | status |

`open` and `close` are audited and serialised with pinned programs; a program
or a second stream is refused (409, not a STOP) while one is open. `open`
requires the measured start within `max_start_error_rad` of the centre, a
healthy stationary SDK state and the usual human lease and torque HOLD for a
physical trial. Offsets for a stream that is not active, including one that is
closing or expired, are refused with 409.

**Clamping and slewing.** Offsets are clamped to the envelope. The SDK slews its
own command toward them under the pinned speed and acceleration with a braking
margin, then writes each 20 Hz sample through the guarded joint stream (joint
limits, step, speed and acceleration checks, feedback monitoring, watchdog
checked every tick). Workspace is validated for the envelope at open; per-tick
workspace checks run only if `teleop_workspace_checks` is enabled (off by
default). A joint whose measured start is off
the centre, for example a zero-range joint a fraction of a degree away, is
slewed back under the same limits instead of being snapped to the envelope: the
hard bounds are widened just enough to contain the measured start and tighten
monotonically as the joint moves inward, never permitting motion farther out
than the current position. The open-time workspace check covers the path from
the measured start to the centre as well as the envelope corners.

**Timeouts, close and expiry.** If no setpoint arrives for 0.6 s the stream
recentres by itself but stays open. `close` returns to the centre, ends the SDK
stream with the normal HOLD, and polls until the servos report stationary. Its
timeout is derived from the remaining distance, the pinned rates and the
exponential approach tail (plus the settle time and a margin), never below 6 s
and always finite. At `max_session_s` (one hour) the stream returns to the
centre, ends with the same HOLD (not a STOP), reports `active: false` and
`ended_reason: "session_expired"`, and refuses offsets with 409 from the moment
of expiry; a later `close` succeeds harmlessly and a new `open` works.

**Settled replies.** After a program, a target or the end of a stream, the SDK
polls the arm state until two consecutive reads report not moving (about 1.5 s
at most, checking the watchdog on each poll) and reports `settled` (boolean) in
the reply. Not settling in time is `settled: false`, not an error and not a
STOP. A faulted or disconnected state during polling raises and goes through
the existing failure path (STOP). A simulated backend adds no delay.

**Status fields.** `active`, `name`, `revision`, `samples`, `clamped_setpoints`,
`error`, `stop`, `position_rad`, plus `ended_reason` (`closed`, `failed`,
`session_expired` or null), `settled` (null until the stream ends),
`slew_limited` (the latest tick limited at least one joint by more than
0.001 rad from the requested target) and `tracking_error_rad` (maximum absolute
commanded minus measured arm joint of the latest tick, from the measured
positions the guarded stream already returns, no extra bus read; null before
the first tick).

**STOP.** `POST /v1/trusted/stop` does not take the dispatch lock or depend on
the stream. A STOP, tripped watchdog, fault, failed tick or close timeout ends
the stream with `ended_reason: "failed"`, the usual STOP outcome and no
automatic restart. Servo STOP/HOLD is not a safety-rated emergency stop.
