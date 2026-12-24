# Changelog

## Unreleased

- Answer a non-string live stream name with 409, and refuse choreography or a
  gripper action cleanly when the installed tool is not the stock gripper,
  instead of raising an unhandled `TypeError` or `AttributeError`.
- Split `broker.py`: trusted-host methods, HTTP servers and the response type now
  live in `broker_trusted.py`, `broker_http.py` and `broker_response.py`. Existing
  imports from `soarm101_motion.broker` still work.
- Type-check the broker, stream, choreography, daemon and controller modules in CI
  through `scripts/typecheck.sh`.
- Refuse a pinned program in preflight when the measured start is outside the
  controller's own position tolerance. Previously a start inside the policy's
  tolerance but outside the controller's passed preflight, failed at play time
  and ended the session with a STOP.
- Add a trusted-host soft cancel (`POST /v1/trusted/cancel`, issue #112): an
  in-flight pinned choreography or joint target decelerates to a hold along its
  already-validated path and the SDK session stays usable. Replies report
  `status: "cancelled_holding_on_path"` and `cancelled`; `MotionResult` gains
  `cancelled` (omitted from payloads unless true). Not a STOP and not
  safety-rated; STOP is unchanged and always wins; no agent route. Simulation
  evidence only.
- Fix three live joint stream lifecycle bugs. A joint whose measured start is
  off the envelope centre (for example a zero-range joint, up to the policy
  start tolerance) is now slewed under the pinned speed and acceleration instead
  of being clamped to the envelope in one tick, which the controller rejected
  and answered with a terminal STOP; the hard bounds are widened just enough to
  contain the measured start and tighten as the joint moves inward, and the
  open-time workspace check covers the path from the measured start to the
  centre. The close timeout now follows the pinned rates and remaining distance
  (6 s minimum, finite) instead of a fixed 6 s. At `max_session_s` the stream
  recentres, ends with the normal HOLD (not a STOP), reports `active: false` and
  `ended_reason: "session_expired"`, and refuses offsets with 409; status also
  reports `ended_reason` `closed`, `failed` or null, and a new `open` works.
- Report `settled` in trusted choreography, target and live-stream-close replies.
  A shared helper polls the arm state until two consecutive reads are not
  moving (about 1.5 s, watchdog checked each poll), so a program submitted just
  after a stream close or another program is no longer refused as moving. Not
  settling is `settled: false`, not an error or STOP; a fault or disconnect
  while polling goes through the existing STOP path. No delay in simulation.
- Add `slew_limited` and `tracking_error_rad` (from the measured positions the
  guarded stream already returns, no extra bus read) to live stream status and
  the offsets reply, and document the live joint stream in
  `docs/trusted-choreography.md`.
- Fix trusted-host STOP being refused when the per-session request-ID table was
  full (1000 requests) or when its ID had already been used by a motion request.
  STOP admission no longer consults that table; repeating a finished STOP still
  returns its recorded outcome without a second latch.
- Add a trusted-host bounded live joint stream (`/v1/trusted/stream/open`,
  `offsets`, `close`, `GET /v1/trusted/stream`). The operator pins a
  `JointEnvelope` (centre pose plus at most 15 degrees per joint, listed under
  `envelopes` in the trusted catalog). The host sends offsets; the SDK clamps
  them, slews under the pinned speed/acceleration ceilings, and writes every
  sample through the guarded joint stream with the watchdog checked each tick.
  It returns to the centre pose when setpoints stop, STOP ends it, and pinned
  programs are refused (not escalated to STOP) while it is open.
- Add an explicit operator-only `establish_hold_on_startup` daemon option.
  It uses the existing calibrated measured-position torque latch under the
  broker watchdog and verifies stability before readiness. Default startup
  remains read-only; failures retain a durable no-retry fence. This is an
  operator startup capability, not an agent arming or rearm operation.
- Correct operator-only trusted choreography/target admission to use its bound
  watchdog/session authority without an agent lease. Keep general agent and
  recording replay permissions unchanged. Admit the existing independent STOP
  route in operator-only mode and audit trusted target/program outcomes.

- Add `soarm101-sim-daemon start/status/stop` for a loopback-only persistent
  SDK simulation session. It reuses the broker executor and one-shot watchdog,
  keeps heartbeat host-managed, and grants no physical lease or hardware access.
  Physical local intent still requires a separately trusted SDK capability and
  attended hardware qualification.

- Guarded joint-stream startup now returns its controller-captured measured
  baseline; Live Manual initializes its follower and ready targets from that
  exact baseline without a separate earlier joint read.
- 3D standard perspective changes preserve the current scale and world-space
  orbit center; Fit range and Fit pose remain explicit refit actions.
- Live Manual now offers synchronized gripper slider and numeric targets using
  measured startup state, the selected speed preset, and the existing teleop
  gripper contact latch and guarded arm stream.
- GUI Live Manual now keeps motion fault-latched when SDK HOLD is unconfirmed,
  retries through the normal arm STOP route, and requires an explicit verified
  STOP before motion can resume.
- The follower mesh now includes the attributed official moving-jaw STL, posed
  from SDK stock-jaw calibration mapping and gripper position.
- The full Manual 3D viewer uses topology-preserving decimated upstream meshes,
  draws each retained face, fits conservative mesh bounds across a deterministic SDK
  joint-range grid, and checks its visual manifest against the pinned URDF.
- The CPU mesh viewer caches unchanged raster frames, fits sampled range bounds
  from transformed local mesh boxes, and uses a Blender quadric-decimated LOD
  during view drag, zoom, and rapid measured-pose updates.
- Live Manual now publishes measured stream-result joints/TCP, refreshes targets
  after HOLD, ignores late startup-ready signals, keeps rate controls fixed during
  a run, and rejects competing arm/gripper actions. The follower uses discrete
  stopping-distance shaping with finite-input checks.

## Unreleased — trusted measured-start joint target

- Add immutable, calibration-bound `JointTarget` assets and a trusted-host-only
  preflight/execute operation. It plans from measured start under the existing
  SDK dispatch lock and reuses the existing executor, watchdog, authority,
  workspace checks, STOP/HOLD and terminal failure handling. Physical torque is
  never enabled, the gripper is excluded, and no broker/agent route is added.
- Add simulation coverage for target pinning, measured-start planning, no
  gripper writes and supervision requirements. This does not qualify physical
  clearance, settling or STOP performance.

- Keep Manual motion/tool controls directly below the active joint or Cartesian panel and pack sidebar measurements at the top instead of spreading them through unused window height.

- Refresh Manual joint targets from fresh measured feedback after motion ends, including recalled poses and Cartesian moves, even with target editing enabled. Block the next Manual joint command until that feedback arrives so stale wrist or other joint targets cannot be resubmitted during the refresh.

- Keep Manual controls readable in smaller windows by allowing the workspace to scroll.
- Reorganize Manual around full-width joint sliders, side-by-side motion/gripper controls and a compact pose toolbar with a save menu. Keep coordination in Teleoperation and make detailed sidebar telemetry expandable.

## Unreleased — trusted choreography (three-robot PR 3)

- Add `soarm101_motion.choreography` as an operator-only,
  content-hashed five-joint segment contract with immutable revision pins,
  calibration identity, start tolerance, full-path read-only validation,
  independent watchdog and existing SDK execution/STOP.
- Preserve the physical agent-broker CLI, legacy ±2° untrusted jog policy,
  SDK motion limits, gripper policy and existing broker route registry.
  Add a default-preserving native `joint_only=True` trajectory replay mode, ensuring expressive choreography never writes even constant gripper targets. No automatic torque enable for real hardware and no physical qualification.
- Add software simulation and denial tests. See
  [trusted choreography](docs/trusted-choreography.md) before any
  operator-attended physical testing.


## Unreleased — experimental S-curve motion profiles

- Document and regression-test that saved poses and programs remain reusable across joint profiles, while recording replay preserves its recorded joint and gripper samples and timing semantics.
- Set the joint-profile comparison tools' default speed and acceleration to 24°/s and 75°/s². General SDK, human CLI, and broker rate defaults are unchanged.
- Change the default modeled coarse self-clearance threshold from 25 mm to 20 mm across SDK configuration and standalone workspace validators. This changes the default for all workspace-checked motion, not only Sleep; it is not physical collision evidence.
- Prototype `scurve_paced` and `scurve_glide`, per-joint servo pacing, and comparison tooling. The glide planner uses separately timed joints and workspace preflight samples its resulting path. Experimental profiles have software coverage only; physical smoothness and hardware behavior remain unverified.

## Unreleased — selectable joint trajectory profile modes (`minimum_jerk` vs `cosine_cruise`)

- Add `JointProfileMode` (`"minimum_jerk"` default baseline and `"cosine_cruise"` half-cosine cruise + calibrated terminal duplicate-encoder sample coalescing) across `SOARM101Config.joint_profile_mode`, `SOARM101` joint/pose/Sleep primitives, `SDK_CAPABILITIES`, `soarm101` CLI (`--profile-mode`), and `examples/motion_quality_trace.py`.
- Add `scripts/run_joint_profile_comparison.sh` and `profile_mode` reporting in `scripts/analyze_wobble_traces.py` for side-by-side comparison of streamed joint trajectory profiles without extra serial bus polling.
- Align base `MotionController.move_linear()` with `ManagedMotionController.move_linear()` (`speed_raw=0, acceleration_raw=254`, `synchronize_servo_arrival=False`), and compute explicit streamed `synchronize_servo_arrival=True` per-joint `speed_raw` from continuous float joint velocity with a smooth minimum floor so 0-tick rounding cycles never drop `speed_raw` to `1`.
- Software simulation and offline trace analyzer tests are included; physical side-by-side evaluation remains operator-attended.

## Unreleased — SDK-owned MCP removed; Puppeteer is the agent-facing interface

- Native SDK Python, CLI, GUI, simulation, trusted broker, authority,
  watchdog, replay, stop and operator hardware safety remain SDK-owned.
- Historical `soarm101-mcp` CLI, SDK `[mcp]` extra, and old
  `mcp_server.py`, `mcp_guidance.py`, `agent_mcp_runtime.py`
  implementation/tests are removed **on the cleanup branch**.
- Optional `soarm101 agent sandbox --interface mcp` now requests
  the independently installed `forge-puppeteer[mcp]` host package and
  stages only Puppeteer Python client modules plus the pure broker
  capability registry into the isolated OpenShell client environment.
- The host supervisor and independent STOP channel remain unchanged.
- Actual Hermes/Codex OpenShell, installed-wheel and simulator
  validation are not yet complete. **Do not merge/deploy until passed.**


## Unreleased — reconcile SO-ARM101 broker with Puppeteer-owned MCP

- Establish `BROKER_CAPABILITY_ROUTES` as the canonical, MCP-independent
  SDK/broker route registry. `TOOL_ROUTES` remains a compatibility
  alias to the same dictionary; grants and routes do not change.
- Add regression tests for SDK-only profile enforcement and route
  identities, and document the post-PR-97 Puppeteer handoff.
- No MCP CLI, OpenShell client, SDK motion path, broker route, physical
  privilege, simulation replay or other hardware behavior was removed
  or enabled. The actual MCP implementation migration is staged
  after Puppeteer's replacement is accepted.


## Unreleased — bounded recording replay (software simulation only)

- Add an explicit broker/profile/robotctl/MCP recording replay capability requiring
  a pinned policy, selected libraries, existing simulated SDK session and trusted
  watchdog heartbeat. Simulation replay uses the broker's exact profile grant and
  replay policy; it does not create or require physical authority.
  Revalidate exact content, calibration, entry state and broker joint rates;
  forward pinned gripper speed and acceleration through guarded SDK playback.
- Retain replay request IDs and responses for the session (1000 IDs, no eviction),
  reject conflicting payloads and stale sessions, fence queued and late work on
  STOP/watchdog loss, and return separate failure STOP evidence.
- Keep sequences, automatic entry moves and physical replay disabled. No physical
  modes are widened and no hardware qualification is claimed.

## Unreleased — broker watchdog and attended OpenShell physical joint mode

- Add a broker-owned monotonic heartbeat deadline, independent STOP on supervisor loss or lease/session failure, terminal admission fencing, queued/late-result rejection, and recorded STOP outcomes without automatic retries. Lease revocation failure cannot suppress STOP. Canonical controller admission inhibition also fences actions still in facade/path preflight.
- Pulse the private control endpoint from the trusted OpenShell supervisor, with separate relay credentials for Hermes/Codex over robotctl or MCP. Apply supervision to native SDK simulation too.
- Add explicit experimental `sandbox run --sdk-physical`, restricted to observed state, approved cameras and small joint actions, using the configured follower and existing human torque HOLD. No arming, Cartesian/pose/gripper cutover, or hardware validation is included.

**Current status (2026-10-21):** PRs #90–#93 are merged on `main`. They added supervised native-SDK STOP qualification primitives, host-supervisor STOP handling, a persistent **simulated** SDK broker and an isolated NVIDIA OpenShell relay for Hermes/Codex. Physical agent execution continues to use the bounded CLI broker; general persistent native-SDK physical agent cutover with watchdog/qualification is not released. PR #94 subsequently revised the public README; it is not the earlier proposed hardware milestone. The chronological entries below document development-time experiments, including draft-stage statements that should not be read as present PR status.

- **Merged PR #93:** Connect simulated OpenShell Hermes/Codex to the
  persistent SDK using a separate-token, capability-restricted ingress
  while the controller remains loopback-only. Supervisor STOP uses a
  private token independently of exposed agent tools. Add policy/tool
  discovery projection and simulated HTTP/sandbox regressions. No
  physical agent mode or deployment change.


- **Merged PR #92:** Introduce `--sdk-simulation-actions` as an explicit,
  loopback-only, camera-free, profile-restricted broker option. Reuse one
  simulated SDK session and native independent STOP across bounded HTTP
  requests, with truthful capability/lease projections and regressions for
  session reuse, stop revocation, denied profiles and forbidden external
  binding. **No physical SDK agent motion or OpenShell cutover.**


- **Merged PR #91:** Trusted OpenShell agent supervisor now requests
  broker STOP before sandbox deletion/broker termination on normal
  completion, Ctrl+C and failure, with `supervisor-stop.json` and
  failed-run treatment if STOP does not confirm HOLD. Read-only runs
  do not issue STOP. The legacy CLI broker revokes human motion
  authority on STOP admission. Physical CLI STOP now avoids a
  redundant Feetech 1/1 torque-enable latch and fails when torque is
  already off rather than secretly rearming. This does not add independent
  interruption to in-flight CLI subprocesses or activate persistent
  native physical broker for agents.


- **Draft PR #90, 2026-10-12:** Fix real one-shot Overhead preflight refusal from canonical Sleep-adjacent measured posture. Remove redundant extra 5° limit inset after existing SDK mechanical-stop margin; retain effective-calibration bounds, distance, rate and live HOLD checks. Record read-only saved Overhead targets and executable limits in failure summary; add out-of-range negative regression. No real Overhead movement occurred during the failed trial.

- Draft PR #90: added operator-only `overhead-single` stopped-pose
  qualification. One trusted-broker joint-only saved Overhead action
  from measured stationary pose, no initial Sleep/roundtrip/rearm,
  only exact fixed go-pose payload and one-shot phase. 6°/s 30°/s²
  defaults (hard caps 8°/s 40°/s²), joint margin/travel checks,
  two-joint passive moving feedback at STOP and unchanged fault/settling
  gates. Physical go-pose reuses human torque HOLD, avoids 1/1 latch;
  fake-hardware tests cover rate/profile/replay/refused torque-off.
  Real multi-joint braking remains to be validated locally.


- **Draft PR #90, 2026-10-12:** Reconcile real short STOP trace with measured
  2°/s in-flight pan encoder changes, one 0/254 stop latch and <=0.088°
  post-latch drift. Fix the evaluator's previous-sample timestamp error
  and treat contradictory Feetech Moving=false as a recorded warning,
  not stronger proof than direct encoder motion. Add trace-derived positive
  and stationary negative regressions. Keep broader Overhead and native
  production safety gates blocked pending separately approved evidence.

- Draft PR #90: preserve read-only physical broker preflight semantics
  through executor teardown. Sessions which connected to externally
  torque-held servos but attempted **no motion** close the transport
  without implicitly writing another servo STOP/HOLD goal; after any
  attempted movement, preexisting cancellation/fault protections remain.
  Added a regression test for preflight-only cleanup.


- Draft PR #90: repair the attended short physical STOP trial failing
  `Sleep preparation requires a stationary, healthy torque HOLD`
  after a human `agent arm`. Feetech now reads all motor
  `Torque_Enable` registers on a fresh connection (all enabled/off
  accepted; mixed/invalid rejected) without sending motor goals.
  Joint-only physical Sleep reuses an existing healthy HOLD instead
  of repeating an all-motor 1/1 latch. Preflight failure emits
  precise flags and read-only per-motor diagnostics. Added fake
  hardware and SDK tests; physical STOP remains unqualified.


- **Draft PR #90, next physical STOP gate (2026-10-11):** replace the
  short trial's assumed Sleep starting posture with an operator-approved
  canonical **joint-only** Sleep action from a healthy, calibrated
  measured posture. The trusted broker enforces one Sleep, one +8°
  pan move, independent STOP, and no motion replay. The passive
  tracer provides read-only, pre-STOP encoder/Moving evidence, with
  >=2° remaining and a recent changing encoder requirement to
  distinguish actual moving-servo interruption from the earlier
  stable near-endpoint cancellation. Tests exercise denial of
  pan-before-Sleep, duplicate Sleep, invalid start, and stationary
  STOP evidence. No autonomous hardware run, production broker
  cutover, or emergency-stop certification.


- Continue draft #90 after a physical-trial **preflight** (no motion)
  rejected an 86.23° difference from Sleep. Confirmed `agent arm` holds
  current position rather than parking. Add a short-only measured-start
  option with per-joint diagnostic evidence, validated all-joint limits,
  healthy stationary torque HOLD and explicit human `MEASURED` clearance
  approval. Preserve Sleep defaults and the Overhead Sleep-only gate.
  Physical STOP remains unqualified.


- Repair PR #90 trusted-host short STOP bootstrap: the physical-trial
  broker's previous pose/Sleep-only allowlist rejected the new
  `jog_joint` short trial before motion. Support two exact, distinct
  allowlisted local trial profiles, require an 8° joint profile cap and
  reject any physical short command other than shoulder-pan +8° with
  no extra fields. Regression-test the script's profile through the
  real broker constructor. No production broker change or physical
  qualification claimed.


- Stage PR #90's default supervised short STOP profile: a single
  calibrated-inset +8° pan command from encoder-verified Sleep at
  narrow rates, manual ENTER interrupt, verified hold plus a later
  stability readback. No baseline roundtrip or post-STOP REARM.
  Preserve historical Overhead test behind explicit opt-in.
  Suppress a duplicate servo latch from successful STOP teardown.
  This remains draft and physically unqualified.


- Correct a **real 2026-10-11 physical STOP false positive**: an
  acknowledged STOP was followed by 18.4° elbow movement in ~1 s with
  no new host movement command. In the staged SDK broker, sample
  physical encoder hold stability over 1.5 s before acknowledging STOP;
  refuse drift >1°, moving/faulted/disconnected/torque-off state, latch
  session fault and preserve revoked authority. Add deterministic
  replay-style regression from measured values. The attended STOP script
  must not reissue STOP blindly after an unverified first latch.
  The servo braking cause remains unresolved: PR #90 physical gate
  failed and production cutover remains blocked.


- Replace PR #90's fixed 150 ms in-flight STOP trigger with operator
  ENTER while motion is active; fail if motion finishes before input.
  Following human `STATIONARY` verification, offer an optional
  explicitly human-confirmed `REARM`: validate held state, issue a
  fresh five-minute calibration-bound lease, then finish Overhead via
  a **new** validated joint-only broker command. Never resume the
  cancelled action. Add hardware-free manual-trigger and lease gates.


- Update the PR #90 physical STOP qualification to **assume measured Sleep**
  rather than command an initial no-op Sleep. Require the actual joint angles
  to be within 5° of calibrated Sleep, an Overhead target at least 10° away,
  and a completed/measured Overhead -> Sleep baseline before interrupting a
  *new* Overhead leg. STOP revokes authority and never automatically returns
  to Sleep. Add hardware-free pose and route-order regressions.


- Add the **operator-only** real HTTP in-flight STOP qualification
  `examples/persistent_broker_stop_trial.py`, with human confirmations,
  20 Hz joint-only candidate pacing, observed active movement, independent
  authenticated 5-second-timeout STOP, live state readback, motor and
  broker event traces, and explicit stationary confirmation. Tests only
  validate script operator gates, starting pose, and baseline route order; no hardware is exercised in CI.

- Broker native HTTP now catches the SDK's own typed motion-cancel,
  communication and hardware exceptions as auditable errors instead of
  allowing uncaught exceptions to break the request connection. The
  attended STOP trial also requires positive torque-held confirmation.

- PR #90 (draft): complete both arm and tool/gripper STOP attempts even
  on partial HOLD failure, reject stale in-flight native broker successes
  after STOP, latch any failed existing-session HOLD and revoke physical
  authority, and require connected/nonfaulted live feedback for STOP
  acknowledgement. Add simulation-only cancellation, generic STOP fault,
  gripper STOP and broker audit regression tests; real STOP latency and
  physical interruption are **not yet qualified**.


- PR #88 staging consolidation: remove the unattended `--yes` bypass from
  `examples/persistent_broker_motion_trace.py`; require a TTY and literal RUN
  confirmation in addition to the existing human lease. Add a hardware-free
  regression for rejection before starting a broker or touching a device.
  Record the sequential #88–#93 staging, ownership, STOP, parity, physical
  cutover and wrapper-retirement plan in source-controlled documentation.


- Fix PR #88 OpenShell/MCP broker preflight HTTP 409 when the operator's
  trusted motion pacing is below the SDK's default rate. The bounded CLI now
  clamps its internal *default* joint/Cartesian/tool rates to explicit lower
  absolute ceilings (8 deg/s, 25 deg/s^2, 10 mm/s, 40 mm/s^2 by default)
  instead of constructing an invalid config. This does not increase the
  authorized rate, change physical motion policy, or bypass any safety checks.
  Add hardware-free capabilities and parsed-session regression tests.


- Fix exact-ceiling 15°/s supervised persistent-broker startup. Human-unit
  limits are converted deg/s -> rad/s -> deg/s for reporting; binary rounding
  can return 14.999999999999998. The shared ceiling validator now tolerates
  only four ULPs of representation error; actual rate increases still fail.
  Both trusted broker and bounded CLI use the same validator, with regression
  coverage for 15/150 and over-ceiling rejection.


- PR #88: Add a restricted **physical persistent-SDK broker bench trial**
  for Sleep → Overhead → Left → Right → Sleep. The trusted loopback HTTP
  client uses the actual broker dispatch, calibration-bound human lease,
  canonical saved-pose/Sleep operations, pinned speed/acceleration
  ceilings, optional joint-only gripper omission, independently requested
  STOP, and a single persistent SDK connection. Expose connection-count
  identity and passive motor/broker event traces. Enforce cooperative
  Linux tty ownership with a per-device advisory lock across updated
  SDK processes. This is **not** a production broker or OpenShell agent
  cutover; physical validation and comprehensive CI are still required.


- PR #88: Introduce one human-pinned broker motion pacing policy with
  joint, Cartesian and gripper speed/acceleration ceilings. Apply joint
  rates equally to `go_pose`, both Sleep postures and joint jogs;
  apply gripper raw rates to standalone and embedded gripper commands.
  MCP, robotctl and OpenShell accept optional **slower** action rates,
  with pre-execution rejection above the operator limits. Update typed
  direct-SDK preview parity, tests and docs; the preview remains
  simulation-only and hardware motion is not yet MCP-validated.


- PR #88 follow-up to operator-reported 2026-10-10 gripper servo `Overload` status:
  retained fail-closed fault reporting while allowing STOP/HOLD to latch all
  *readable* motors even if the gripper position cannot be read. STOP still
  reports incomplete and never substitutes stale/unverified encoder values.
  Cleanup now attempts transport closure after HOLD errors and preserves the
  initiating motion exception instead of replacing it with a secondary failure.
  Added an opt-in `close_gripper=False` for the SDK default Sleep operation,
  exposed as `--joint-only` in the existing programmed pose quality tracer.
  This preserves the five-joint Sleep movement and normal fault checks without
  requesting the extra gripper close. Software tests are not a physical pass.

- Fix OpenShell MCP startup on Codex/Hermes after a real Codex read-only
  preflight failed to read `/opt/soarm101-mcp/pyvenv.cfg` under Landlock.
  Permit only read-only access to that fixed client-only Python environment
  when `--interface mcp` is selected. Retain the original read-only policy
  for robotctl-only runs, the explicit network executable allowlist, broker
  capability restrictions, and all physical-motion gates. Add regression
  tests for both interfaces, agents, and read-only/full broker profiles.

- Preserve redacted stdout/stderr and the subprocess exit status when an isolated
  OpenShell MCP preflight fails before the Codex/Hermes agent starts. Doctor's
  image-present result alone does not establish that an image contains a working
  MCP runtime. Failure messages scrub the run's broker bearer token and retain
  the strict fail-closed broker/profile permissions; regression tests cover
  missing readiness markers and nonzero exits.

- Avoid exact executable joint-limit targets in the generated Sleep and
  sleep_up postures: lower/upper selectors are inset by up to 2° (or 10%
  of a narrow joint's range), on top of the calibrated mechanical-stop
  margin. This addresses previously observed endpoint rounding rejection
  without widening safety limits; physical Sleep replay remains to be
  validated separately. A recovered Feetech `Lock` reply warning remains
  independent of joint position and must not be masked as a limit issue.

- PR #88 fake native-camera parity: exercise trusted-host image read,
  SHA-256 evidence, sandbox path/device redaction and failure-before-success
  auditing under the existing broker profile. No physical camera access
  or production direct-SDK routing is activated.

- PR #88 fake/HTTP cancellation hardening: test authorized, profile-limited
  out-of-band STOP during a blocked fake movement; reject queued native
  commands admitted before STOP, revoke simulated motion authority on
  STOP (including failed HOLD), and retain profile-linked error evidence.
  No physical broker control is enabled by these changes.

- PR #88 work in progress: introduce a strictly typed persistent SDK broker
  executor with a lazy simulated session and an opt-in **read-only**
  `soarm101-broker --sdk-simulation-preview` mode. Existing production
  broker/agent CLI execution remains unchanged. All preview POST endpoints
  are forbidden; no physical port opens or torque enables. New session,
  authority, profile and fake interrupt tests do not establish real-arm
  STOP safety or physical Cartesian validity.



- Extend PR 1 registry to saved-pose capture and provenance-checked joint/linear
  replay, named-camera still capture with trusted caller settings, and persisted
  camera profiles. Ordinary CLI continues to own confirmation and torque
  activation; registry never activates hardware implicitly. Existing MCP
  and bounded agent broker paths retain their original authority and URLs.

- Extend PR 1 registry with saved pose listing and hardware/effort status
  reads, using existing SDK and PoseLibrary operations. Ordinary CLI
  pose-list/effort commands share dispatch; no broker, motion-policy, or
  physical hardware-control changes.

- Begin typed SDK capability-registry migration (PR 1): pure descriptions
  and validated direct SDK dispatch for foundational operations; ordinary
  operator CLI read, IK, joint, Cartesian, jog and gripper commands reuse
  them while preserving confirmation and connection behavior. Add read-only
  `soarm101 sdk-capabilities --json` introspection and fake/simulation tests.
  Broker, MCP permissions, physical authority and agent CLI execution remain
  unchanged; this PR does not add a persistent broker session.


- Temporarily constrain the optional GUI dependency to PySide6 <6.12 while
  investigating CI-native Qt teardown aborts: green main resolved PySide6
  6.11.2 whereas the unpinned PR runner resolved 6.12.0. Full matrix exit
  codes, not Python test-pass counts alone, determine the merge gate.

- Add opt-in trusted-host `agent jog --trace-file` evidence using the
  shared passive backend trace. It captures model-space intent, streamed
  joint commands, encoder feedback, raw Feetech STOP/HOLD goal latching,
  and two post-HOLD observations. A read-only `agent trace-summary`
  command distinguishes planned-model Z, feedback-model Z and HOLD
  goal shifts without adding polling during trajectory execution.
  Existing authority, motion policy and safety checks are unchanged.

- Revalidate Cartesian paths on bounded stale-start recovery for
  low-cost SO-ARM101 servos. A typed pre-execution stale-plan exception
  prompts up to two complete replans and repeat workspace safety checks.
  The cached-plan encoder tolerance, motor/path safety checks and agent
  step limits are unchanged; continuous drift still fails closed.

- Let the trusted broker pin requested single-joint and Cartesian agent
  jog speeds and accelerations separately from the SDK maximum envelope.
  Broker startup flags pass validated rates to the existing bounded CLI;
  the CLI revalidates them before hardware access. Default rates remain
  unchanged, rates are not agent-selectable, and the SDK safety contract
  remains authoritative.

- Added a supervised MCP manipulation profile with both cameras,
  saved poses/Sleep, Cartesian jogs, 10-degree-per-command joint control,
  and gripper access. It defers distance authority to the existing
  calibrated physical-height 50 mm/10 mm bounded CLI guard instead
  of the earlier demonstration's 5 mm model-coordinate profile cap.
  No motion speed or safety guards were increased.

- Advertise MCP-first live robot operation through MCP v2 server initialization
  instructions and clearer tool descriptions, with matching repository Codex
  guidance. Live state/camera/pose/motion should use the bounded broker tools,
  not host camera discovery or untrusted CLI fallbacks. No tool or permission
  changes; client adoption of instructions remains host-dependent.

- Added opt-in Hermes/Codex OpenShell MCP agent integration with one-run
  client-only Python bundles, operator-pinned broker profiles, dual broker +
  OpenShell read-only enforcement, camera evidence retention and run provenance.
  Legacy robotctl remains the default baseline; live provider and physical
  operation still require local validation. Documented future hand-coded and
  multi-model specialist perception experiments in PLAN.md.


- Added harness-neutral MCP guidance resources for coordinate, joint, visual, and failure-recovery operation plus an experimental task prompt; these are semantic context only and add no robot authority or motion primitive.

- Added operator-pinned, versioned broker capability profiles, validated at startup and enforced before broker dispatch, with matching MCP tool discovery, camera allowlists, model-frame/joint jog ceilings, configuration hashes, and example experimental profiles. No new robot-control authority or motion primitive.

- Added an optional stdio MCP adapter for the existing authenticated bounded SO-ARM101 broker. It exposes typed robot state, cameras, saved poses, relative joint/Cartesian jogs, gripper, Sleep, and STOP/HOLD without creating a second motion or authority path. Camera images are SHA-verified; MCP configuration profiles, skills, and hosted perception remain future work.

## Guided desktop setup (locally validated)

- Compact arm readiness cards; calibration and diagnostics open on demand inside Setup.
- Optional remembered guidance, readable light/dark colors, responsive calibration gauges, and explicit offline model labeling.
- Validated portable setup backup/restore with previous-file recovery and no hardware I/O.

## Model visualization (software validated)

- Corrected the GUI stock-gripper schematic to show a fixed finger and rotating jaw
  using the official model pivot/travel. Added stable scale, standard orthographic
  views, Fit/optional Auto fit, and a millimeter ruler. The grid is explicitly model
  Z=0. Active TCP markers and numerical FK now share the measured joint snapshot.
- Recorded the nominal-model comparison and remaining physical geometry/TCP and
  shaking investigations in PLAN.md; motion/calibration policy is unchanged.

## Unreleased
- Replaced the sticky error-only strip with an always-visible operating-status banner. The
  banner shows current follower/teleoperation state, surfaces important errors as dismissible
  notices, and provides Clear as an acknowledgement only: clearing a notice never clears a
  robot fault or safety state and falls back to the current underlying status.
- Rebalanced the Teleoperation workspace around live operation: widened the shared follower
  sidebar and model view, placed leader/follower coordination beside teleop settings, replaced
  the duplicate bottom joint-value table with a rolling 10-second measured joint-angle /
  tracking-error trace, and show all named cameras together with Start all / Stop all controls.
  The trace consumes the existing leader stream and follower measurements only; it adds no
  high-rate current/load or servo-register polling.
- Reworked the desktop robot schematic so physical presentation no longer reuses the coarse
  joint-origin safety polyline. Link strokes now follow the packaged URDF visual-body axes,
  while FK/joint markers and safety geometry keep their existing authoritative roles.
  Offline views use a neutral 45% gripper opening and render the moving jaw distinctly from
  the fixed finger, making Front/Side/Top views easier to interpret without changing motion.
  Follow-up GUI review reduced raw URDF-derived stroke thickness, removed rounded body caps and
  the extra body shadow, and shrank joint markers so missing servo housings are not rendered as
  large artificial blobs. A subsequent assumption audit removed the implicit
  "printed member ends at the joint center" model: upper/lower arm strokes now retain the
  official mesh-model lateral/vertical offsets, and the six STS3215 bodies are drawn as
  oriented manufacturer-sized case envelopes at the official SO-101 mesh poses. This puts
  shoulder/elbow/wrist pivots inside their actuator bodies where appropriate instead of
  inventing shoulder/wrist bars or snapping every arm member to a pivot. The moving jaw is
  neutral dark and slightly heavier than the fixed finger. These remain presentation-only
  changes; FK, planning, and safety geometry are unchanged.
- Made the persistent GUI robot view live during commanded motion without adding a competing
  hardware poller. The MotionController and stock gripper publish motion-owned measured
  feedback so the GUI animates measured joints, model-estimated TCP readouts, and jaw aperture
  while normal full-state polling is paused. Combined recorded/alignment paths sample gripper
  state only at existing controller feedback checkpoints. Visualization callbacks are
  observational and cannot affect motion.
- Added a pluggable self-contained `soarm101 agent sandbox` workflow for constrained
  autonomous robot operation without Forge-Bench or another harness. Hermes/OpenRouter and
  Codex are first-class adapters behind the same OpenShell, `robotctl`, broker, authority,
  and Motion SDK safety boundary. Codex supports OpenAI Platform API-key mode
  (`OPENAI_API_KEY`), `--auth installed` to reuse a one-run copy of the host's existing
  file-backed ChatGPT Codex login without mounting or modifying the host Codex home, and an
  optional separate SDK-owned `--auth chatgpt` device-login mode. `sandbox doctor` checks
  readiness, `sandbox setup` builds/updates adapter assets, and `sandbox run --read-only`
  provides a hard no-motion validation path that does not require a motion-authority lease.
  Read-only validation now fails unless post-handoff broker evidence shows capabilities/state
  inspection plus a SHA-verified retained capture for every configured camera, with no motion
  action reaching the broker. OpenShell-compatible CLI harnesses beyond the packaged adapters
  use a harness-neutral validation task and can use a strict JSON manifest selecting an
  existing image/provider and direct argv without changing the robot execution path. Full
  runs require pre-existing human authority; the unrestricted SDK, serial/camera devices,
  calibration files, Docker socket, SSH material, and unrelated host files are not exposed to
  the reasoning sandbox.
- Added GUI **Tracking response** presets for leader→follower teleoperation while keeping
  stream cadence independent: Slow is 0.6 rad/s and 3.0 rad/s², Medium preserves the
  previous 1.2 rad/s and 6.0 rad/s² behavior and remains the default, and Fast is
  wrist-aware. Fast allows 100 deg/s on all five joints and 1000 deg/s² on the four
  non-wrist-flex joints, while wrist_flex is capped at 500 deg/s² after a physical Fast run
  showed +0.057 rad of residual motion in the prior direction during a 1000 deg/s² reversal.
  The GUI limiter and deterministic MotionController both enforce the same per-joint limits.
  Live streams additionally distinguish a recent genuine commanded reversal from runaway
  motion: at most 100 ms of non-growing carry-through is permitted while the servo brakes,
  capped at 0.10 rad cumulative wrong-way travel; stale, growing, persistent, or over-cap
  wrong-way motion still stops the stream. Planned motion keeps the strict direction rule.
- Fixed exact human-unit envelope values such as 100 deg/s / 1000 deg/s² being rejected
  by a few floating-point ULPs after conversion to SI. Boundary-equivalent values now clamp
  to the configured ceiling while genuinely larger requests remain rejected.
- Investigated an STS3215 gripper overload observed after Sleep. Follow-up showed the
  gripper was holding a pen, so the overload is evidence that Sleep's commanded close is
  not object-aware rather than evidence against the calibration-derived 1° stop inset.
  Sleep therefore retains the calibration-derived target; operator/agent documentation now
  warns that the gripper close is a consequential tool action when an object is already held.
- Replaced the original undocumented host motion ceilings with an explicit human-facing
  100/1000 envelope: joints 100 deg/s and 1000 deg/s^2, TCP translation 100 mm/s and
  1000 mm/s^2, and TCP/tool orientation 100 deg/s and 1000 deg/s^2. Ordinary motion
  defaults remain conservative. Added SDK human-unit construction/reporting, a
  `soarm101 motion-envelope` command, degree-based `move-joints` dynamics flags, and
  matching CLI envelope overrides. The broker owns the trusted host envelope and propagates
  it to bounded agent subprocesses; `robotctl` cannot widen it. Cartesian IK-generated
  joint trajectories are now validated against the absolute joint envelope rather than the
  slower ordinary defaults.
- Removed the hidden slow Feetech profile from default host-streamed joint plans.
  Planned joint/saved-pose/Sleep trajectories now use the teleoperation-style responsive
  actuator profile (Goal_Velocity=0, acceleration=254) unless explicitly overridden, so the
  validated host trajectory owns requested speed/acceleration. This fixes a 40 deg/s,
  250 deg/s² hardware case where wrist_flex lagged the host by 0.305 rad and correctly
  tripped the unchanged 0.300 rad following-error guard. Recorded arm trajectory replay now
  uses the same 0/254 tracking profile, and experimental final-target execution keeps its
  synchronized per-joint speed calculation while defaulting servo acceleration to 254.
- Changed the calibration-relative default Sleep wrist geometry after physical A/B testing:
  `wrist_flex` now targets 75% of its executable range
  (`upper - 0.25 * (upper - lower)`). The historical wrist-at-lower-limit fold is preserved
  as `sleep_up` / `move_sleep_up()`, with operator CLI, bounded-agent CLI, broker, and
  `robotctl` access. Existing `sleep` callers automatically use the smoother posture.
- Added a simple `sleep2` hardware diagnostic: capture the current measured arm pose before
  any commanded motion, save it as the named pose `sleep2`, then compare RIGHT -> canonical
  Sleep against RIGHT -> sleep2 at identical dynamics. The test uses the same narrow
  Sleep-family coarse-self-clearance exception while retaining other workspace preflight and
  normal streamed runtime guards.
- Added a supervised Sleep-geometry diagnostic that now teaches the experimental wrist
  position physically: canonical Sleep holds the arm, only wrist_flex is relaxed for manual
  placement, the measured wrist is range/drift checked and safely relatched, and the pose is
  saved locally. The retest compares direct canonical Sleep, direct taught-wrist Sleep, and a
  staged wrist-only final fold from the same RIGHT pose. The Sleep-family diagnostic omits
  only the known coarse self-clearance heuristic while preserving floor/reach/base preflight
  and normal runtime guards.
- Added an experimental `final_target` execution mode for validated joint-space moves
  alongside the existing default `streamed` mode. Both modes build the same joint plan;
  final-target writes one synchronized endpoint command per leg and monitors guarded progress
  to settle rather than sending host micro-waypoints. Cartesian linear motion is unchanged.
  Added `scripts/run_joint_execution_comparison.sh` for a supervised same-route A/B test.
- Corrected the experimental final-target monitor after the first physical run showed that
  cross-joint phase matching falsely rejected normal asynchronous servo progress. Final-target
  now keeps fault/effort, reverse-motion, per-joint corridor/overshoot, timeout/cancellation,
  and settle guards without requiring joints to remain synchronized in phase. Full-workspace
  and saved-pose one-shot moves also validate the accumulated measured intermediate path with
  the measured-start workspace policy, so asynchronous physical motion is not assumed to
  follow the synchronized host plan. The comparison runner accepts `final_target` as a
  single-mode rerun.
- Added a guided teleop-versus-programmed motion-quality study for the low-speed shake
  investigation. It marks/extracts a slow GUI teleop reference, can replay the exact accepted
  arm-joint command sequence through guarded streaming, runs the same saved-pose route at 50 Hz
  and 20 Hz without per-leg prompts, and packages the evidence for review. The reusable passive
  backend tracer records existing joint commands, raw encoder goals, natural feedback reads,
  TCP positions, effective servo parameters, hardware-state checks, and route markers without
  adding motion-time bus polling; detailed teleop frames now include raw encoder targets and
  monotonic timing.
- Added a safe post-study exact-teleop replay runner. When the guided run ends too far from
  the first recorded teleop command for immediate streaming, the runner performs a normal
  guarded pre-positioning move with full workspace checks, verifies measured arrival, then
  reuses the original GUI session's recorded teleop speed, acceleration, command-step, and
  following-error limits to preflight and replay the exact captured sequence. Missing or
  invalid recorded settings fail closed. Success or safety-refusal evidence is appended to
  the same study archive.
- Planned calibrated motion now suppresses redundant intermediate servo writes when adjacent
  continuous joint samples resolve to the exact same five encoder targets. Host timing,
  monitoring, speed/acceleration validation, and the exact final sample are unchanged. This
  targets low-speed quantization chatter without introducing a new PID or servo-profile
  heuristic; physical smoothness validation remains pending.
- Added a narrow host-side HTTP/JSON broker for isolated reasoning agents. The broker
  serializes an explicit allowlist of bounded agent actions, delegates to the existing
  `soarm101 agent` CLI, requires a bearer token, records JSONL request evidence, and
  returns camera captures as bytes plus SHA-256 so sandboxes need no host camera mount.
  Added a standard-library-only `robotctl` client intended to be copied into OpenShell or
  other isolated workers without installing the unrestricted Motion SDK.

- Fixed boundary-valid joint moves (including calibrated Sleep) that could fail when the
  trajectory planner reconstructed the final sample one floating-point ULP beyond an exact
  effective joint-limit target. Joint planning now preserves the already-validated start and
  target samples exactly; calibrated stop margins and limit guards are unchanged.
- Added bounded single-joint relative agent adjustments (one named joint, max 30° per
  command) and tool-frame translation through the existing `agent jog` capability.
  Agent tool-frame jogs use the current gripper/TCP axes while retaining the same physical
  displacement/height policy and normal SDK motion guards.
- Fixed the general `move-joints` CLI so a successful physical joint move remains
  torque-held after process exit instead of dropping the arm on disconnect.

- Added a bounded `soarm101 agent ...` robot/camera interface for external reasoning
  agents. Human-interactive `agent arm` parks the follower and creates a time-limited
  lease bound to robot/calibration identity; non-interactive arming fails closed.
- Agent motion exposes only `agent_*` saved poses, calibration-inset gripper open/close,
  calibrated Sleep, STOP/HOLD, and world/model-frame translational jogs. Named
  `overhead`/`wrist` cameras are available through the same deterministic capture layer.
- Agent jogs additionally use the matching measured workspace transform as safety evidence:
  requested physical displacement is limited to 50 mm above 100 mm physical height and
  10 mm at or below 100 mm. Targets must remain at least 10 mm above the calibrated ground
  plane, preserving clearance for ordinary joint settle/model error observed during physical
  validation. `agent capabilities` now also exposes human direction guidance derived from
  the same paper/workspace calibration:
  left/right, forward/back, and up/down are reported as model/world XYZ deltas per physical
  millimeter, so reasoning agents can use the existing `agent jog` command without guessing
  model-axis signs.
- Physical bounded-agent validation on 2026-10-03 confirmed human-interactive arming,
  calibration-bound lease expiry/fail-closed behavior, both named camera captures, saved-pose
  departure from Sleep, persistent hold, >100 mm and <=100 mm jog request ceilings,
  STOP/HOLD without authority, and ENTER-confirmed human relax. Saved-pose joint transit
  remained visibly shaky while moving but became stable once holding; small jogs also showed
  a few millimeters of achieved workspace-position difference from the policy-predicted
  target, motivating the 10 mm ground-plane margin rather than weakening motion guards.
- Added an opt-in object-to-container robot/camera skill with a fresh-overhead-image
  completion contract under `agent-as-code/skills/robot-camera/`.
- Joint-space motion now accepts the physically measured starting state as the starting
  authority for the coarse centerline self-clearance heuristic. If the arm is already inside
  that generic envelope, motion may proceed only while modeled self-clearance does not worsen;
  it no longer has to fully exit the envelope merely to make a valid improving move. Once
  normal clearance is reached, strict self-clearance validation resumes and re-entry is
  rejected. Other workspace and runtime motion guards remain unchanged. This fixes normal
  folded/resting poses being rejected at workspace path sample 0 during replay pre-positioning.
- Physical `pose go` now preserves torque hold after the CLI disconnects instead of
  automatically relaxing at command exit. `soarm101 relax` requires explicit ENTER
  confirmation. Sleep likewise holds after reaching the folded posture and only relaxes after
  the operator presses ENTER.
- Hardware validation of the endpoint-seeded reverse fallback still failed safely on
  A_UP->B_UP. The forward solve bottomed out at 0.648 mm and the reverse solve at
  0.646 mm against the unchanged 0.5 mm Cartesian tolerance, while both endpoints still
  preflighted at 0.00 mm. Because both directions converged to essentially the same miss,
  the next question is geometric reachability/singularity/joint-limit interaction rather
  than another directional solver heuristic.
- Paper replay now performs read-only full-segment preflight for
  A_UP->B_UP->C_UP->D_UP->CENTER_UP before offering powered traversal. A failing IK sample
  reports command-rate sample index, line progress, target XYZ, signed XYZ residual, best
  joint solution, positional Jacobian conditioning, and nearest effective joint-limit
  margin. This prevents repeated shaky powered entry motion when a later elevated segment
  is already known to be unplannable.
- Added `soarm101 limits --json` as a hardware-free view of saved mechanical calibration
  ranges, nominal model limits, the arm-specific executable range, the active calibrated
  extension stop margin, and the configured coarse Cartesian envelope.
- Added a read-only paper `--limit-compare-only` diagnostic. It compares the saved
  reference-height Cartesian path under the unchanged executable model/calibration
  intersection versus calibration-derived joint bounds inset from the measured mechanical
  stops by `--calibration-stop-margin-deg`. Explicit diagnostic IK bounds are accepted
  only by read-only planning and may never exceed the active calibration; executable
  `move-linear`/joint motion limits are unchanged.
- The current arm calibration measured wider stop-to-stop travel than the nominal model
  on every pose joint: shoulder pan ±121.1° vs ±110°, shoulder lift ±105.1° vs ±100°,
  elbow flex ±97.0° vs about ±96.8°, wrist flex ±103.9° vs ±95°, and wrist roll
  ±168.8° vs roughly -157.2°/+162.8°. This means the prior +95° wrist-flex failure was
  a nominal model boundary, not the measured physical stop. Hardware-side read-only
  comparison at the saved 107 mm paper height confirmed the distinction: the normal
  model/effective bounds failed A_UP->B_UP at the +95° wrist-flex cap, while calibration-
  derived bounds inset 3.0° from the measured stops planned all four straight Cartesian
  segments successfully. The feasible path used wrist flex up to +100.91°, exactly the
  +103.91° measured stop minus the 3° inset, so the margin is binding. Added a torque-off
  binary-search diagnostic to find the largest measured-stop margin that still keeps the
  107 mm path feasible. The completed search bounded that transition between 5.430° feasible
  and 5.469° infeasible; the boundary solution used wrist flex through +98.48°, leaving
  5.43° to the measured +103.91° stop. Runtime limit policy now treats the official URDF
  limits as the generic fallback/reference while a calibrated real arm uses its measured
  pose-joint travel with a 1° inset from each mechanical stop. A narrower calibration
  remains authoritative. This gives the current arm nearly all of its measured travel,
  including wrist flex to about ±102.91°. Endpoint IK, joint motion, Cartesian planning,
  live streaming, and the limits CLI share this resolver.
- Sleep closes the stock gripper after the arm fold completes. The close target is
  derived from the active gripper calibration and defaults to 1° inside the calibrated
  closed mechanical stop rather than normalized 0.0 at the stop itself. The conversion is
  drive-direction independent, and `soarm101 limits --json` reports the normalized/raw
  Sleep gripper target for read-only inspection.
- Added a calibration-derived Sleep posture for demos and power-down preparation.
  Sleep is computed from the active executable limits: shoulder pan midpoint, shoulder lift
  lower limit, elbow flex upper limit, wrist flex lower limit, and wrist roll midpoint.
  On a calibrated arm those endpoint limits are already 1° inside the measured mechanical
  stops. It is exposed through `SOARM101.get_sleep_joint_positions()`,
  `SOARM101.move_sleep()`, `soarm101 sleep --yes`, and a GUI **Go Sleep** control.
  `soarm101 limits --json` reports the exact derived Sleep pose without moving hardware.
  Sleep is never commanded automatically on connect or torque enable. The dedicated Sleep
  primitive skips only the generic coarse workspace-geometry check because the designed
  folded posture violates the generic 25 mm link-centerline self-clearance heuristic; normal
  joint motion still uses that check, and calibrated joint, trajectory, following-error,
  effort, fault, communication, and completion guards remain active.
- Added `--height-sweep-only` for replay diagnostics. It keeps torque disabled and searches
  the calibrated workspace Z range for the nearest height whose endpoints and complete
  straight paper path are feasible under the unchanged model/calibration joint limits.
  Explicit-start Cartesian planning is now genuinely read-only and no longer requires
  torque to be enabled. On the saved paper calibration, the nearest-first 5 mm sweep
  continued to hit the wrist-flex upper limit through 125 mm and found all four straight
  segments feasible at 130 mm (+23 mm from the measured 107 mm reference). Because 130 mm
  is above the measured reference, it remains extrapolated workspace geometry rather than
  powered-motion validation.
- Feasible height-sweep results now print per-segment planned joint step/speed/acceleration/
  jerk plus per-joint jerk, direction reversals, encoder zero-delta fraction, and maximum
  encoder step. These are read-only diagnostics for the unresolved visible shake.


- Hardware replay after #74 remained very shaky and A_UP->B_UP still failed safely during
  pre-motion planning, now at 0.794 mm against the unchanged 0.5 mm Cartesian tolerance.
  Review of the public managed controller confirmed that real Cartesian execution was
  already using the intended teleoperation-style `speed_raw=0`,
  `acceleration_raw=254` profile, so the visible shake remains unresolved and this change
  does not introduce another servo-profile experiment.
- Position-only Cartesian planning now has an endpoint-seeded reverse fallback. If forward
  sequential IK hits a numerical pocket, the planner solves the same Cartesian samples
  backward from a reachable target solution and accepts the result only if it reconnects
  continuously to the measured start. The paper workflow reuses its exact read-only
  endpoint-preflight joint solution as that boundary-condition seed. Every sample still
  must satisfy the same hard Cartesian tolerance, joint limits, continuity, dynamic, and
  runtime safety checks.


- Superseded the #73 launch-only smoothness experiment after physical replay remained
  shaky and A_UP->B_UP again failed during read-only planning with a 0.812 mm intermediate
  IK miss against the unchanged 0.5 mm tolerance. Cartesian timing returns to the symmetric
  half-cosine profile used before #73; the validated teleoperation-style Feetech tracking
  profile remains unchanged.
- Hardened numerical IK against soft-regularization false misses. If continuity/joint-center
  penalties leave a candidate outside the hard task tolerance, the solver performs a
  task-space-only bounded refinement from the regularized candidates and still requires the
  original tolerance.
- Added Cartesian-constrained smoothing for position-only paths. A five-tap filter creates
  smoother joint seeds, each interior Cartesian sample is re-solved at the unchanged
  tolerance, and the refined sequence is accepted only when discrete joint jerk decreases.
  Cartesian geometry, endpoint targets, workspace policy, host cadence, and servo authority
  are unchanged.

- Refined Cartesian launch smoothness after hardware replay became faster/error-free
  but remained visibly shakier at the beginning of each line than near the endpoint. The
  host profile now uses bounded constant acceleration from rest, optional cruise, and the
  existing half-cosine deceleration. At the paper validation settings (20 Hz, 20 mm/s,
  100 mm/s²), the first 50 ms Cartesian increment increases from about 0.021 mm to
  0.125 mm while respecting the same speed/acceleration ceilings. The validated
  teleoperation servo profile (speed_raw=0, acceleration_raw=254), Cartesian geometry,
  endpoint IK, startup clearance, cadence, and workspace policy are unchanged.

- Restored the supervised elevated-paper experiment to its intended purpose: validating
  Cartesian `move_linear()` at one calibrated physical height. The newer workspace
  leveling and true paper-center geometry remain, but A_UP→B_UP→C_UP→D_UP→CENTER_UP
  is again executed as Cartesian linear segments rather than the temporary joint-space
  endpoint replay introduced in #67–#71.
- Planned Cartesian Feetech tracking now matches the physically smooth leader/follower
  strategy: host-side trajectory generation remains the sole speed/acceleration shaper,
  while each streamed setpoint uses `speed_raw=0` and `acceleration_raw=254`.
  This supersedes the calibrated per-sample proportional servo-speed caps, which added a
  second quantized trajectory on top of the Cartesian IK stream and are the leading
  explanation for the observed stick-slip/shaking.
- Added regressions requiring calibrated `move_linear()` to retain the teleoperation
  servo profile and requiring the paper perimeter to call `move_linear()`, not
  `move_joints()`.

- Fixed paper joint replay after the first synchronized-servo hardware test reached
  A_UP preflight but was rejected before motion by the generic model-frame workspace floor
  at sample 0 (model TCP z=-2 mm), despite the calibrated paper path reporting a safe
  physical workspace Z minimum of 23.3 mm. Guarded `move_joints()` now exposes the same
  explicit `full / target_only / off` workspace-check modes as `move_linear()`, with
  `full` remaining the default. The paper workflow uses `target_only` only after its
  calibrated full-path FK check, preserving a generic destination sanity check without
  allowing the known-invalid model table floor to override measured workspace authority.

- Paper joint-space replay now enables calibrated synchronized servo arrival on each
  20 Hz planned sample. The joint trajectory and timing are unchanged; only the servo-side
  pacing changes from fixed unrestricted speed to proportional per-joint speed limits so
  all joints target the next sample on the same arrival horizon. This is a targeted
  smoothness change built on the physically successful joint-space replay.

- Fixed CENTER_UP geometry in the supervised paper replay. The previous target came
  from averaging the four corner joint states and applying FK, which is not the physical
  midpoint because FK is nonlinear. CENTER_UP is now generated directly from the calibrated
  paper frame at (physical_width/2, physical_height/2, reference_height); the averaged-joint
  pose is retained only as an IK seed.

- Startup clearance acceptance is now based on measured rise rather than Cartesian
  endpoint shortfall. Replay still commands 20 mm by default, but requires at least
  10 mm measured workspace-Z increase before paper travel. Hardware evidence motivating
  the threshold is explicit: the earlier dragging case rose only about 5.4 mm, while the
  later visually acceptable startup rose about 14.0 mm. The legacy
  `--startup-height-tolerance-mm` option remains available as an explicit compatibility
  override.

- Hardware replay reached A_UP but the straight A_UP->B_UP Cartesian path still failed
  at an intermediate pose with 0.782 mm residual against the unchanged 0.5 mm IK
  tolerance, while both endpoints preflighted at 0.00 mm. Elevated paper traversal now
  reuses the endpoint IK joint solutions with smooth joint-space interpolation and the
  teleoperation servo profile. Before each move, dense FK sampling rejects any joint-space
  locus that would dip more than 5 mm below the lower endpoint in calibrated workspace Z.
  The one-shot 20 mm Cartesian startup clearance is unchanged.

- Paper replay now uses one 20 mm calibrated-Z startup clearance move by default,
  checks the measured endpoint against the existing 5 mm tolerance, and then follows
  A_UP -> B_UP -> C_UP -> D_UP -> CENTER_UP. The D_UP sample remains the workspace-height
  reference but is no longer repeated as the first powered target.

- Hardware replay after #64 still moved laterally toward the base before rising and
  remained much slower/jerkier than teleoperation. Cartesian planning now uses smooth
  half-cosine acceleration/deceleration ramps with constant-speed cruise when distance
  permits; requested linear speed is a real cruise ceiling instead of a minimum-jerk peak.
  Position-only motion no longer incurs an irrelevant orientation-time penalty.
- Calibrated Feetech Cartesian execution now derives a per-joint position-mode speed for
  every synchronous write from the planned encoder-tick increment and command interval.
  This keeps lightly loaded joints from racing at unrestricted speed while gravity-loaded
  joints lag behind the same Cartesian sample.
- Paper startup now climbs to transport height in separately preflighted, settled, and
  remeasured 10 mm calibrated-Z stages by default, bounding low-height tracking error
  before any lateral traversal.

- Hardware replay showed that a nominal 10 mm startup clearance reached only 5.8 mm
  measured workspace Z and still allowed the tool to drag the paper. Paper replay now
  lifts straight to at least the full reference/transport height before lateral travel,
  verifies measured workspace Z within 5 mm, and retries up to three separately
  preflighted lift corrections before failing closed. The supervised paper workflow also
  uses the known-smooth 20 Hz teleoperation host cadence while leaving the SDK-wide 50 Hz
  planned-motion default unchanged.
- Intermediate command-rate Cartesian IK now retries with multi-start when a sequential
  single-start solve misses the existing 0.5 mm tolerance. Hardware exposed this as a
  0.556 mm B-segment miss; the retry improves branch recovery without loosening tolerance.

- Fixed paper replay startup from low/resting poses where the calibrated physical-Z
  clearance target was valid but the generic model-frame workspace floor rejected it
  (for example model TCP z=-11 mm). The startup lift now receives a dedicated calibrated-
  workspace preflight that requires fixed workspace X/Y, nondecreasing physical Z,
  sequential IK continuity, and effective joint limits. Only that verified clearance move
  bypasses the generic model-Z floor; the normal runtime joint, step, speed/acceleration,
  following-error, effort, fault, communication, and timing guards remain active.

- Superseded the temporary multi-height teaching approach from #61. The original
  A/B/C/D + one physically measured D_UP workflow remains authoritative. Hardware showed
  that the reachable FK replay landed at ~30 mm workspace Z at A/B and ~107 mm at C/D;
  replay now preserves each reachable endpoint's calibrated workspace X/Y and explicitly
  sets workspace Z to the single measured reference height before mapping back to model
  coordinates. Every corrected endpoint is read-only IK-preflighted before motion.
  Replay also preflights and performs a 10 mm calibrated workspace-Z clearance lift before
  the first long move from a low/resting pose. No additional elevated teaching is required.

- Cartesian `move_linear()` no longer solves sparse IK waypoints and then linearly
  interpolates between those joint-space knots. Hardware testing showed that reducing the
  knot spacing to 1 mm did not remove visible shaking. Linear planning now applies the
  minimum-jerk progress law in Cartesian space and solves sequential IK directly at each
  host command-rate sample. Joint limits, per-step limits, velocity/acceleration retiming,
  workspace validation, cached-plan start validation, and the responsive servo profile
  remain in force.
- Hardware replay after #58 confirmed that translating the measured D→UP Cartesian
  displacement still left B_UP 10.09 mm outside IK tolerance. The supervised paper
  traversal now restores the previously preflighted construction: apply the taught D→UP
  **joint** delta to each taught corner joint pose, verify limits, then use FK to define
  known-reachable Cartesian endpoints. Only D_UP has direct physical-height evidence;
  affine-inverse heights for the other endpoints are reported as diagnostics rather than
  claimed as an exact constant physical height. Exact constant-height validation requires
  additional elevated physical correspondences.

- Corrected the constant-height paper replay after hardware preflight showed that the
  global affine transform placed B_UP 10.09 mm outside IK tolerance. The fixed supervised
  traversal now anchors A/B/C/D to their directly taught model positions and adds the
  directly measured D→UP displacement to each corner; CENTER_UP is the mean of those
  elevated measured corners. This preserves the trained physical lift without letting
  affine fit residuals move measured endpoints. The affine transform remains diagnostic
  workspace evidence. The 1 mm Cartesian IK waypoint spacing remains in effect.

- Cartesian `move_linear()` now uses the same responsive Feetech servo-side profile as
  live teleoperation (speed_raw=0 / unrestricted, acceleration_raw=254). The host-side
  50 Hz trajectory remains authoritative for Cartesian/joint speed and acceleration.
  This removes the previous second slow servo trajectory (250/20) that could make a
  stream of smooth waypoints lag and catch up in visible bursts.

- Relaxed only the supervised paper-linear experiment's completion criterion to 3.0°
  per joint with an 8 s settle window (SDK-wide defaults remain unchanged). The previous
  P=32 hardware replay reached within 2.18° but was still rejected by the global 1.43°
  precision criterion.
- Settle timeouts now identify the worst joint, report all per-joint target-minus-measured
  errors, and include best-effort live motor voltage/current/moving/status diagnostics.

- Restored the STS3215 follower position P gain to the factory value 32 instead of 16.
  Hardware testing showed a slow/shaky gravity-loaded Cartesian climb that stopped about
  0.071 rad from target, and an upstream SO-arm report independently documents a P=16
  static-friction/deadband problem that is resolved by P=32.
- Paper Cartesian validation now stops/holds on motion failure and waits for the operator
  to support/release the arm instead of immediately relaxing and dropping it.

- Reworked the paper experiment around its actual purpose: validating Cartesian
  `move_linear()`. After UP teaching, the arm now counts down and holds that pose;
  `--replay` can reuse the saved teaching from an ordinary resting pose without
  reteaching. Elevated endpoints are generated from known-reachable FK configurations
  inferred from taught corner joints plus the taught D→UP joint delta, while the segments
  themselves remain Cartesian linear moves. The supervised paper workflow now uses
  target-only coarse workspace checks on each segment, retaining the joint/dynamic/
  following-error/fault/effort/communication/timeout guard stack.

- Refined the supervised paper traversal after hardware preflight showed affine-
  extrapolated B_UP was 14 mm outside the IK tolerance. Powered targets now use the
  directly measured A/B/C/D model positions translated by the directly measured D→UP
  displacement; CENTER_UP is the mean elevated corner. Preflight also tries measured-
  pose-derived multi-seed IK branches before any torque-on motion.

- Corrected paper workspace measurement acceptance: D→UP wrist/tool-orientation change
  is now diagnostic only. With a 5-DOF arm and the fixed fingertip as the probe, wrist
  rotation may be required to reach the measured UP point. Table fit, affine residual,
  mapping conditioning, and plausible UP scale remain the acceptance gates; saved
  workspaces remain unvalidated for autonomous motion.

- Fixed the managed Feetech torque-enable precheck to actually implement the documented
  calibrated-endpoint tolerance: a measured relaxed position up to 8 encoder ticks beyond
  an EEPROM limit is now clamped inward for the startup latch, while larger violations
  still fail before any goal or torque write. Commanded motion remains bounded by the
  calibrated limits.

- Superseded the paper hover / base-Z floor-recovery experiment after physical hardware
  showed that a numerically valid model +Z move could travel laterally into the table.
  Both paper workflows are now measurement/calibration only: the three-corner script
  reports geometry without motion, while the four-corner script adds a manually measured
  physical-UP point and persists a motor-calibration-bound local workspace transform.
  Newly measured workspace calibrations remain unvalidated for autonomous Cartesian
  motion until a separate supervised direction test passes.

- Fixed the managed Feetech torque path to use the same bounded readback/retry recovery
  as the protocol backend for idempotent `Lock` and `Torque_Enable` writes. A single
  lost status packet during guarded enable/disable no longer aborts paper/CLI/GUI startup
  when register readback confirms the requested value; persistent communication failures
  still fail closed and torque-enable rollback keeps EEPROM locked.

- Set the OpenCV camera buffer request to two frames after hardware testing showed that a
  one-frame V4L2 buffer halved icSpring capture throughput. The GUI's one-frame latest-preview
  mailbox remains unchanged, and live diagnostics continue to show measured capture FPS and
  preview age.

- Changed named-camera GUI previews to use a one-frame latest-observation mailbox per camera
  and a 30 Hz UI refresh. Superseded display frames are discarded, with capture FPS,
  presentation age, and preview-coalescing counts shown on live camera cards. Snapshot
  capture remains on the camera worker and retains fresh-observation semantics.

- Restored 20 Hz as the practical live leader→follower teleoperation default after 10 Hz
  proved visibly stepped during physical hand-following. Follower cycle overruns remain
  measured, but teleoperation now stops on actual stale queued leader data rather than
  three nominal-period overruns alone. The existing communication, following-error,
  hardware-fault, effort, and STOP/HOLD guards remain active.
- New camera profiles default to 640×480 MJPG at 15 FPS to reduce USB bandwidth and host
  processing load; existing saved camera profiles are preserved unchanged.

- Made Feetech torque/lock control writes tolerant of a single corrupted or missing status
  reply: the backend first reads the control register back, accepts the write only if the
  requested value is confirmed, otherwise retries the same idempotent write once and still
  rolls back/fails closed on persistent communication errors.

- Added explicit USB camera disconnect recovery for live GUI streams. A vanished Linux camera
  or V4L2 reopen failure after a previously live stream now enters a visible WAITING state for
  up to 30 seconds, keeps the last good frame, and automatically reopens the same saved stable
  device identity when it returns.

- Made GUI camera streams tolerant of transient USB frame drops: one missed frame no longer
  stops a stream, snapshots survive retry, repeated misses trigger device reopen, and terminal
  open failures remain explicit.
- Tightened the multi-camera dashboard with smaller preview cards, recovery-state labeling,
  friendly device names, and automatic migration from legacy `/dev/videoN` selections to
  stable Linux `/dev/v4l/by-id/` identifiers when possible.

- Made the Camera tab more compact, turned USB device selection into an explicit discovered-
  device dropdown, and added an adaptive named-camera preview area: one view fills the panel,
  two split side-by-side, and larger sets use a two-column grid.

- Increased Motion Studio button contrast using colors computed from the active Qt palette,
  added explicit primary/danger action roles, and kept disabled controls visibly button-shaped
  instead of allowing Ubuntu palette roles to collapse into the page background.

- Added one machine-local workstation profile shared by GUI, CLI, and agents for follower/
  leader ports, robot/calibration identities, and named cameras.
- Added named multi-camera GUI sessions: profiles such as `overhead` and `wrist` can run
  concurrently, while Camera and Teleoperation choose which shared stream to display.
- Added named camera CLI operations, `camera capture --all`, workstation inspection/arm
  configuration, and stable Linux `/dev/v4l/by-id/*-video-index0` discovery when available.
- Migrated the legacy single-camera configuration into the workstation profile and removed
  duplicate hardware addressing from agent-as-code experiment setup.
- Simplified high-density GUI guidance into contextual help/tooltips and strengthened the
  global push-button treatment so actions are visually distinct across tabs.

- Added a neutral `docs/agent-arm101-cli.md` tool contract for direct coding-agent and
  automation use without prescribing an agent reasoning or action policy.
- Added read-only `soarm101 ik` target solving plus JSON output for read, joint motion,
  Cartesian jog, linear motion, and gripper commands. Read/motion commands now support
  `--simulation` consistently for software-only agent checks.
- Simplified `agent-as-code/` to machine-local robot/camera setup and multi-view capture
  support; agent launchers, model selection, sandboxing, and task policy remain outside the SDK.
- Added hardware-free setup validation coverage for primary-camera selection and ordering.

- Added first-class local USB camera support shared across SDK, CLI, and GUI. Camera settings
  persist once for device, resolution, FPS, FourCC, mirroring, auto-start, and snapshot folder.
- Added a dedicated Camera tab with live preview, start/stop, device discovery, settings, and
  still capture. Teleoperation now embeds the same live stream and can capture a still without
  opening a second camera session.
- Added `soarm101 camera list`, `camera show`, `camera configure`, and `camera capture`
  for constrained agent observation loops. The camera layer returns raw frames only; perception
  and task reasoning remain outside the SDK.

- Replaced duplicated per-tab arm cards with one persistent **right-hand follower sidebar**
  outside the tab widget. It remains visible in Setup, Manual, Teleoperation, Teach /
  Record, Edit recordings, Programs, and Log.
- The solid 3D arm is now always the live follower when connected. The sidebar also shows
  all five current joint angles, full TCP XYZ/RPY, gripper position, motion/torque/fault
  status, and persistent Enable hold / STOP-HOLD / Relax controls.
- Context from the active workflow is shown only as a ghost overlay: leader in
  Teleoperation, saved pose in Teach, scrubbed recorded pose in Edit recordings, and the
  selected destination in Programs. Selecting the leader as a teaching source no longer
  replaces the primary follower model.
- Added a broader modern Qt style pass with cleaner cards, tabs, controls, spacing,
  rounded inputs/buttons, status chips, and a resizable task/sidebar workspace. The
  model/readout portion may scroll vertically on short windows while Enable hold,
  STOP/HOLD, and Relax remain pinned at the bottom of the sidebar.
- Renamed the follower torque-off sidebar state from **FREE** to **RELAXED** to avoid
  confusing it with the leader's explicit FREE/PARKED teaching state.

- Added a **Radial / shoulder-pan pattern** generator to Programs. It uses any selected
  saved position as a base, generates a start/end/increment series of pan offsets, and
  executes each row by overriding only `shoulder_pan` while all other joints inherit the
  saved pose. Generated angles are checked against shoulder-pan limits; the base pose is
  never modified.
- Generalized Program saved-position steps to support explicit joint overrides while
  rejecting Cartesian-linear replay when an override would make the stored TCP inconsistent.
- Clarified that continuous trajectory recording/replay/editing remains first-class and
  is the intended future demonstration-data path into Robo Puppeteer as well as a direct
  deterministic motion capability.

- Reframed deterministic GUI sequencing as **Programs**: users can save named positions,
  append Move/Open/Close/Custom-gripper/Wait steps, assign a per-Move speed multiplier,
  reorder the linear list, save it, and run one step or the complete program. The existing
  `MotionSequence` persistence/runner remains the compatibility layer underneath.
- Modernized the shared arm renderer with a rounded gradient canvas, floor grid, link
  shadows, clearer joints/TCP/gripper styling, and reusable ghost-pose overlays; these
  previews now feed the persistent sidebar rather than separate per-tab cards.
- Reorganized Teach / Record around saved positions first; continuous trajectory recording
  is now presented as an optional workflow for cases where the exact path/timing matters.

- Added explicit leader **FREE / PARKED** states in Manual and Teleoperation. Parking
  latches the leader's freshly measured pose and enables torque; release returns it to
  back-drivable teaching. Starting or relinking live teleoperation releases a parked leader.
- Added guarded cross-arm handoff controls: capture a fresh follower pose and move the
  leader to it, capture a fresh leader pose and move the follower to it, optionally include
  the gripper, or **Relink here — no motion** to establish a new relative teleoperation
  reference without forcing either arm into the other's pose.
- Added **Stop → Manual + park leader** for the coarse leader → fine Manual teaching
  workflow while the follower holds its current position.
- Reorganized Manual into Joint / angular and Cartesian arm modes with one persistent
  gripper tool panel. The kinematic view now stops the arm centerline at wrist roll and
  renders a schematic two-jaw gripper from the actual modeled gripper-link frame instead
  of drawing wrist-roll → TCP as a fake arm link.
- Made the GUI gripper-speed preset consistent across manual gripper moves, teleoperation
  alignment/live mirroring, Home/Rest gripper completion, sequence gripper actions, and
  recorded trajectory replay. Edit and Run surfaces now expose the same synchronized preset.

- Reworked Cartesian jogging around small, repeatable bench motion: the GUI now defaults
  to 2 mm translation steps, accepts up to 32 queued jog clicks while the current jog
  completes, executes them sequentially through the existing guarded motion path, and
  clears the queue on STOP/HOLD, relax, disconnect, or jog failure.
- Added requested-versus-achieved TCP diagnostics and a joint-center kinematic view driven
  by the same native SO-101 FK model as planning. The view now stays visible in the Manual
  workspace beside the Joints/Cartesian/Gripper controls, starts in an orthographic X/Z
  side view, can be rotated by dragging, and resets to the side view on double-click.
- Added full-path 2 mm world-axis regression tests so +X/-X, +Y/-Y, and +Z/-Z must produce
  distinct requested Cartesian displacement in simulation.
- Added a configurable 0.5 mm Cartesian IK position tolerance for planned linear paths.
- Torque enable now tolerates only a tiny calibrated-endpoint overshoot: a measured position
  up to 8 encoder ticks (about 0.7°) outside the active EEPROM limit is clamped inward to
  the limit and clearly logged before torque is enabled; larger violations still fail closed.

- Added content-addressed calibration provenance: every physical calibration has a
  SHA-256 ID, the current calibration file is retained for compatibility, and immutable
  history snapshots are archived per robot ID.
- Bound saved Home/Rest poses, taught points, raw/edited trajectories, primitives, and
  sequences to their source/target calibration context. Physical replay now fails closed
  for legacy, stale, or cross-robot-unbound artifacts; simulation remains permissive.
- Moved trajectory and sequence provenance checks into the public replay APIs so scripts
  and higher-level consumers cannot bypass the GUI safety gate.
- Routed Home/Rest through guarded saved-pose replay and sequence the stored gripper
  command only after the arm reaches the saved joint pose.
- Added a backend torque-enable refusal for motors that still use factory 0..4095
  calibration ranges, even when connected through the setup/uncalibrated path.
- Added a first-physical-run bench card and tightened TESTING.md around ordered stop
  gates, 2° joint smoke tests, small initial gripper motion, and calibration-ID checks.
- Unified follower and leader mechanical-stop calibration in the Setup tab. A single
  target selector routes the same sweep algorithm, live gauges, and pass criteria to
  either arm while preserving separate robot IDs and calibration files.
- Added a leader setup-only "allow uncalibrated connection" option so a fresh leader can
  connect for calibration without weakening its normal read-only teaching workflow.
- Added a Setup GUI motor-effort safety/characterization panel with per-motor live
  current/load, session peaks, effective thresholds, latched-trip visibility, manual
  refresh/reset/clear actions, and explicit session-only global threshold controls.
- Effort threshold changes now require torque OFF; changing settings never clears a
  latched trip, and disabling the effort guard requires an explicit GUI confirmation.
- Cached effort readings/peaks are updated by the existing guarded motion monitor so the
  GUI can display characterization data without adding a competing serial-read loop.
- Fixed LeRobot calibration coordinate compatibility: arm-joint zero is now the
  midpoint of each calibrated `range_min` / `range_max` pair rather than always
  encoder tick 2047. Asymmetric imported LeRobot calibrations therefore preserve
  their recorded midpoint as 0 rad, while native symmetric mechanical-stop
  calibrations remain effectively unchanged.
- Made leader→follower streaming rate explicit with 5/10/20/50 Hz GUI choices.
  Hardware validation proceeds 5→10→20 Hz, 10 Hz is the conservative default, and
  50 Hz remains experimental with an explicit confirmation.
- Stream speed/acceleration checks now use the selected teleop rate rather than the
  separate 50 Hz planned-trajectory clock.
- Added stale-sample and repeated-cycle-overrun guards so serial backlog terminates
  teleoperation and holds the follower instead of executing increasingly delayed commands.
- Added live teleop cycle-time/sample-age reporting and a documented 5→10→20→50 Hz
  hardware validation/optimization ladder.
- Strengthened live mechanical-stop calibration: all five pose joints require at least
  2048 encoder ticks (180°), the gripper requires 900 ticks, and every actuator must
  complete two full end-to-end traversals before a calibration can be saved.
- Updated the six live calibration gauges to show two-traversal progress, use realistic
  display spans (including the larger wrist-roll travel), and reuse the selected arm's
  prior gripper range for display scaling without changing pass/fail thresholds.
- Calibration now defaults to a 90-second time limit, ends early when all six actuators
  reach 2/2, and aborts on servo input-voltage faults while preserving the previous
  calibration on cancel or failure.
- Hardened Feetech torque enable: every selected motor's measured Present_Position is
  checked against its active EEPROM Min/Max Position Limits before any Goal_Position,
  EEPROM lock, or Torque_Enable write. Out-of-range or invalid limits now fail closed
  with a SafetyViolationError to prevent firmware-clamped startup movement.
- Added a persistent sequence editor/runner with point, Home/Rest, gripper, wait,
  trajectory, and semantic primitive steps; supports Run Step, repeat, speed scaling,
  step-boundary pause/resume, cancellation, and STOP/HOLD.
- Added guarded leader-to-follower joint streaming with 5/10/20/50 Hz selection,
  relative/clutch-safe and absolute calibrated mappings, guarded startup alignment,
  host-side target smoothing, and optional contact-aware gripper mirroring.
- Added advanced non-destructive trajectory editing for smoothing, delete/splice, holds,
  keyframes, markers, repeated clips, and semantic motion primitives.
- Added named taught points captured from follower or leader, with joint or Cartesian replay.
- Added immutable 50 Hz trajectory recording, optional motor effort/current diagnostic channels,
  validated exact replay, and non-destructive raw/edited trajectory libraries.
- Added a PySide6 trajectory timeline/editor with scrub, crop selection, speed scaling,
  Save As, and replay of full or selected clips.
- Evolved the GUI into Setup, Manual, Teleoperation, Record / Teach, Edit recordings, Run, and Log workspaces, with persistent Home/Rest poses, calibrated joint-slider ranges, independent leader-arm readout, and persistent session logging.
- Unified GUI and CLI calibration on the mechanical-extrema midpoint method with encoder seam unwrapping.
- Added TESTING.md as the staged handoff checklist for deferred physical validation.

- Added Agentic Forge Director 0.2 integration metadata, library manifest, resource identity, frame convention, stop classification, and TCP ownership rules.
- Documented the Studio and Puppeteer adapter responsibilities while keeping the SDK independent of Director.
- Replaced the LeRobot runtime plan with direct official Feetech SDK control.
- Added calibration compatibility, stock-gripper tooling, FK, bounded IK, smooth joint and linear motion, diagnostics, CLI workflows, and simulation.
- Hardened torque enable by latching measured positions before energizing the servos.
- Unified blocking and nonblocking motion cancellation and made software stop wait for the active motion task to terminate.
- Added complete command-rate trajectory prevalidation, joint speed/acceleration checks, and feedback-based completion timeouts.
- Fixed anti-parallel camera and approach-axis IK constraints.
- Made calibration transactional with EEPROM rollback on failure or interruption.
- Serialized Feetech transport access and made torque transitions transactional.
- Added in-motion fault, following-error, direction, and command-deadline monitoring.
- Added absolute motion safety ceilings and independent compatible-orientation residuals.
- Made stock-gripper operations cancellable through the arm-level stop lifecycle.
- Added one-time direct motor ID/baud setup and explicit motor configuration commands.
- Made ordinary connections and diagnostics configuration-neutral by default.
- Pinned the reviewed Feetech transport package to version 2.0.0.
- Added conservative floor/base/reach/self-clearance checks and a physical FK validation recorder.
- Replaced the misleading `emergency_stop` alias with `software_stop`.
- Added a guided one-joint hardware smoke-test command.
- Added `soarm101-setup`, a single guided diagnose/configure/calibrate workflow for assembled arms.
- Made isolated-motor setup fast by default and added best-effort EEPROM relocking after failures.
- Separated ordinary torque control from EEPROM locking so relax, disconnect, and rollback never leave persistent motor settings unlocked.
- Added an optional PySide6 controller with joint sliders, world/tool Cartesian linear jogs, absolute world poses, responsive stop, simulation, and gripper controls.
- Added matching `soarm101 jog` and `soarm101 gripper` CLI actions using shared frame-transform semantics.
- Expanded CLI/GUI parity with arm discovery, absolute Cartesian moves, named pose capture/replay, trajectory replay, sequence execution, and effort-status inspection through shared SDK operations.
- Added read-only TCP/table repeated-point calibration support in `examples/tcp_table_calibration.py` for separating base/table offsets from pose-dependent TCP or kinematic error.
- Reused the workspace-validated Cartesian plan for execution so GUI and CLI linear moves run IK and time-parameterization only once.

### Unreleased — offline asset catalog

- Add read-only descriptors for configured pose, trajectory, and sequence
  libraries, including revisions, provenance, and calibration-only status.
  This does not add broker routes or authorize replay.
- Add explicitly profiled, operator-path-scoped read-only catalog discovery to
  the broker, `robotctl`, and MCP facade. Defaults and physical grants do not
  expand; replay remains unavailable.
- Add non-executing replay policy primitives for operator-pinned asset revisions,
  calibration identity, resource bounds, and start-state comparison. No replay
  broker capability or physical authorization is introduced.
- Add offline, fail-closed preflight for a bounded subset of sequence steps and
  their pinned pose/trajectory dependencies; replay is not yet exposed.
- Add non-executing direct-recording preflight and separate joint/gripper entry
  tolerances; execution remains unavailable pending broker lifecycle integration.
- Bind offline recording preflight to bounded, revision-checked in-memory
  snapshots; actual broker replay and physical qualification remain outstanding.
- Add a simulation-only recording replay development helper using pinned
  snapshots and the existing watchdog, planner and STOP; it is not exposed as
  an agent route and has no physical replay authority.
- Report confirmed versus unconfirmed STOP outcomes on simulated replay failures;
  use the existing independent arm/gripper STOP path and revoke the lease.
- Add separately granted, simulation-only pinned sequence execution for ordered
  saved-pose, recording, gripper, and wait steps, with request reconciliation,
  live state/rate checks, lease expiry, STOP fencing, and late-success rejection.
## Unreleased — GUI mesh viewer and Live Manual

- Added a CPU-rendered SO-101 triangle mesh viewer using the SDK's kinematic link
  frames and packaged, attributed upstream visual assets.
- Added configured-envelope-aware joint speed/acceleration presets and opt-in Live
  Manual target streaming with a latest-target slot, bounded follower, heartbeat
  timeout, and SDK HOLD lifecycle.
