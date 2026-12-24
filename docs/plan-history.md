# Development plan history

These are dated records moved verbatim from `PLAN.md` on 2026-12-23 so that PLAN.md can state current priorities. They are historical and superseded where they conflict with the current `PLAN.md`, `README.md`, `AGENTS.md` and `docs/`. PR states, and words such as "open", "draft", "proposed" or "next", describe each record as of when it was written. Consult the current PLAN for present status.

These records authorise no motion. The software, simulation, CI and fake-transport results they cite are software evidence only. None of them qualifies physical STOP, HOLD, speed, trajectory or broker cutover.

Verified PR states (read-only `gh pr view`, 2026-12-23):

- #79 MERGED 2026-10-08. The model audit section cites it as open.
- #86 MERGED 2026-10-09.
- #87 MERGED 2026-10-09.
- #88 MERGED 2026-10-10.
- #89 MERGED 2026-10-10.
- #90 MERGED 2026-10-12. The records describe it as draft, open or unmerged. Its merged title is "Make broker STOP independent and fail closed on interrupted/faulted motion."
- #91 MERGED 2026-10-12. Its merged title is "Make trusted agent supervisor STOP before OpenShell teardown." The "Proposed PR #91" native registry scope in the Milestone B record is not that PR.
- #92 MERGED 2026-10-12. Its merged title is "Stage native SDK broker execution with persistent simulation sessions." The "Proposed PR #92" physical cutover scope in the Milestone B record is not that PR.
- #93 MERGED 2026-10-12. Its merged title is "Connect OpenShell agent supervisor to token-separated persistent SDK simulation broker."
- #94 MERGED 2026-10-21. It is the README cleanup only ("make SO-ARM101 README a public-facing user guide"). The "PR #94" physical milestone named in the history was never that implementation.
- #97 MERGED 2026-10-31. Its merged title is "Add asset catalog and supervised simulation replay."

The Draft #90 record says no physical Overhead STOP result exists. One was recorded later that day: see [physical-stop-overhead-20261012.md](physical-stop-overhead-20261012.md).

---

## Historical implementation plans and qualification records

## #93 — OpenShell persistent SDK integration (merged; simulation only)

`--sdk-simulation` in the agent runner starts a host-owned persistent
simulated SDK controller with a distinct-token, bounded relay for
Hermes/Codex MCP or robotctl. The host supervisor owns the private
STOP path and invokes it before teardown. The default physical broker
remains CLI-backed. Hardware/multi-action SDK agent authorization is
NOT provided by #93.

**Next physical hardware milestone (not PR #94):** add broker-owned heartbeat/fault handling and
physically bounded multi-action profile, validate locally through Codex
with real joint encoder and STOP evidence, then decide on an explicit
configuration cutover. #93 is merged; no physical production service cutover was made.


## PR #92 — persistent native-SDK simulated broker (merged)

The **only new CLI execution mode** is `--sdk-simulation-actions`. It creates
one persistent simulated SO-ARM101 SDK session and dispatches a
human-profiled subset of the existing broker HTTP API **without spawning
a CLI process for each action**. It requires a trusted, camera-free
`--profile`, includes `robot_state`, `robot_capabilities` and `stop`,
and binds **only to 127.0.0.1**. A bounded example profile is
`docs/examples/sdk-broker-simulation-actions.json`. Production and
physical-agent brokers remain CLI-backed. `--sdk-simulation-preview`
remains read-only and mutually exclusive with the new option.

With a local human-issued **simulation** authority lease, multiple
bounded simulated joint actions reuse one SDK session. STOP uses
the existing independent SDK dispatch, invalidates queued actions,
revokes the lease and writes broker events. STOP completion in
simulation is **not proof of physical servo braking**. This PR does
not change the OpenShell listener, start/stop live services, turn on
real-hardware POST, or use the trial's restricted physical capability
bypass. The ordinary physical broker does not have a `--sdk-physical`
mode. Real-world integration belongs to later #93/#94.

**Local software check (no physical hardware):**
```bash
ruff check .
python -m pytest --no-cov -q tests/test_broker_sdk.py tests/test_broker.py \
  tests/test_broker_stop_faults.py tests/test_broker_session_lifecycle.py
python -m pytest --no-cov -q
```

**Isolated simulated HTTP broker example (terminal 1):**
```bash
SOARM101_BROKER_TOKEN="$(python -c 'import secrets; print(secrets.token_hex(24))')"
export SOARM101_BROKER_TOKEN
soarm101-broker --sdk-simulation-actions --host 127.0.0.1 \
  --port 8765 --profile docs/examples/sdk-broker-simulation-actions.json
```
The `soarm101-broker` entrypoint is defined in `pyproject.toml`.
The test suite exercises full protocol behavior with an isolated
simulation lease; no real-arm arming is used.

**Historical sequence:** #93 subsequently added the trusted OpenShell/MCP
transport and supervisor integration. Broker-owned watchdog, fault-injection,
supervised physical testing and any deployment cutover remain a separate,
unassigned milestone; they were not part of #92.


## Draft #90 — faster one-shot Overhead STOP qualification (2026-10-12)

**2026-10-12 preflight correction:** The first attended `overhead-single`
attempt stopped before any movement at measured shoulder-lift **−101.89°**.
The SDK's canonical Sleep is approximately **−102.05°** for that joint
and deliberately uses a **2° inset inside already safety-margined
executable joint limits**. The trial's extra 5° start/target inset
mistakenly rejected a healthy Sleep-adjacent pose. This extra inset is
removed only from the experimental Overhead preflight: both measured
positions and saved targets must still lie within the SDK's authoritative
effective calibrated limits, which already incorporate its configured
mechanical-stop margin. Calibration provenance, max 100° joint travel,
at least two joints with ≥12° travel, stationary healthy torque HOLD,
rate caps, independent STOP and post-STOP verification remain enforced.
On refusal, the summary now includes the measured joints, saved target
and executable bounds; the original failure trace is unchanged.
No physical Overhead STOP result has yet been recorded.

**Unmerged, operator-only physical experiment, not production motor control.**
New `--trial overhead-single` uses the CURRENT measured, calibrated and
stationary torque-held posture and moves **once** toward the existing saved
`agent_start_overhead` pose, joint-only (no gripper, preparatory Sleep,
Overhead roundtrip, retry, automatic recovery or REARM). The operator must
review every joint's printed displacement and swept-route clearance and
type `OVERHEAD_START`. ENTER during physical motion requests independent
broker STOP; `STATIONARY` is only for confirmed stable physical HOLD.

The speed is **6°/s, acceleration 30°/s²** by default (3x faster than
the earlier 2°/s short-pan trial); hard caps are **8°/s, 40°/s²**
and 20 Hz. The measured pose and saved Overhead must match calibrated
joint identities, remain inside SDK effective calibrated joint limits (which already incorporate its configured stop margin), require at least two
joints moving ≥12°, and no joint may travel more than 100°. The broker
accepts only one exact joint-only Overhead POST and STOP; it blocks any
second pose, other pose, Sleep, jog, gripper, rate override or post-STOP
replay. The physical joint-only pose reuses existing human torque HOLD
rather than issuing another 1/1 servo latch.

The STOP qualification requires fresh measured encoder progress from
at least **two** distinct joints with ≥2° remaining, one corrected
0/254 HOLD, ≤1° 1.5-s settling, fault-free connected torque state,
cancellation of the interrupted action, human STATIONARY observation
and revoked authority. The Feetech Moving bit can be false even as an
encoder changes: preserve it as diagnostic, not sole motion authority.
Neither software success nor a hobby arm implies certified braking.
An earlier real elbow STOP continued ~18.4°; the later short 2°/s
pan test stopped with ~0.088° settling. The multi-joint physical gate
still requires separate supervised evidence, clear workspace, no load
and a reachable physical power cutoff.

### Software validation (no hardware)

```bash
cd ~/AgenticForge/soarm101-motion-sdk
git switch feature/broker-independent-stop-faults
git pull --ff-only
git rev-parse HEAD
source .venv/bin/activate
ruff check .
python -m pytest --no-cov -q tests/test_broker_stop_trial.py tests/test_broker_sdk.py tests/test_broker_stop_faults.py tests/test_stop_ownership.py
python -m pytest --no-cov -q
```

### Attended test (only after exact-head CI, human readiness and clearance)

```bash
soarm101 agent arm --minutes 30
python examples/persistent_broker_stop_trial.py \
  --trial overhead-single --port /dev/ttyACM1 --robot-id so101 \
  --output "$HOME/soarm-motion-tests/overhead-stop-$(date +%Y%m%d-%H%M%S).jsonl"
```

Decline at `OVERHEAD_START` for a read-only pose/torque preflight;
the script reports a nonpassing qualification, with no scripted motion
when declined. Human arming itself can enable motors. After confirmation,
press ENTER **early, when more than one joint is physically moving**.
If anything behaves unexpectedly, use the accessible power cutoff
rather than retrying software STOP. Do not issue a recovery move.

Share `*.summary.json`, `*.broker-events.jsonl`, and motor `*.jsonl`
together (redact tokens/leases). Distinguish raw stop-latch timing,
braking response, and the separate 1.5-s stabilization-monitor HTTP
duration. Never edit these original evidence files.


## 2026-10-12 attended moving-pan STOP: physical response good, evidence-gate defect

The operator's `short-stop-20261012-082341` trace was collected on real
hardware. The pan encoder advanced 2091 -> 2098 ticks in 0.299 s immediately
before STOP (0.6154°, consistent with the commanded 2°/s), with 3.69° still
to go. STOP made ONE 0/254 six-motor position latch; no additional position
targets were issued afterward. Maximum post-latch drift was 0.0879°,
remaining stationary to encoder resolution through the follow-up read.
The human reported an immediate physical stop. Torque reattachment was
healthy: connected=true, torque_enabled=true, moving=false, faulted=false.

The old script nevertheless reported `passed=false`. Its last-change
timestamp mistakenly used the earlier *different* sample's time
(0.1232 s old) instead of the changed sample's time (0.0231 s old).
It also vetoed genuine moving encoder evidence merely because the Feetech
`Moving` status bit was false during slow movement. The evidence evaluator
now timestamps actual encoder transitions and records contradictory but
fresh `Moving` flags as warnings, retaining strict measured-change,
freshness, progress, remaining-travel, after-STOP settling, fault, human
authority and one-write rules. Do not edit this original trial summary;
its software `passed=false` was the *old evaluator's* result.

This is encouraging **attended 2°/s single-joint STOP evidence**, not a
qualification of the earlier higher-energy 18.4° elbow excursion.
Do not default to the multi-joint Overhead trial or release native
production motion based on it. A broader Overhead stop requires separate
operator-reviewed joint-specific bounds, workspace/clearance planning,
and physical cutoff. The present change is software-only; hardware has
not been moved by this change. See
`docs/physical-stop-short-trial-20261012.md`.


## 2026-10-11 PR #90 — reconnected live torque preflight repair

The attended Sleep-first short STOP script failed before motion:
`Sleep preparation requires a stationary, healthy torque HOLD`.
Root-cause source review established that `FeetechBackend.connect()`
did not recover the live `Torque_Enable` register state left by the
previous human `agent arm` process, so its new local cache could
incorrectly report torque off. The branch now reads all six real servo
torque registers on connect, rejects mixed/invalid states, and keeps
connection side-effect free. Joint-only physical Sleep does not
re-enable torque or send another 1/1 latch when already held. The
preflight logs exact flags and per-servo read-only diagnostics on failure.

Added software tests for new-session all-ON, all-OFF, mixed torque, no
goal write, joint-only Sleep reuse, and genuine torque-off refusal.
Keep the existing short STOP physical gate **blocked** until exact-head
software tests pass and the operator reviews hardware state. If moving,
faulted, or gripper-state issues persist, investigate original state
rather than bypassing the gate. No new physical STOP evidence yet.


## Draft PR #90 — prepared Sleep and actual in-motion evidence

2026-10-11 subsequent operator evidence shows a stable, single 0/254
HOLD and revoked lease in the short +8° pan trial, but **not moving-servo
braking**, because physical pan feedback was already stationary near the
endpoint before STOP. The same branch now stages the next test:

- All healthy, calibrated starting postures are eligible **only if**
  the operator confirms the entire multi-joint path to Sleep is clear.
- One trusted loopback broker session executes one **joint-only** canonical
  Sleep, verifies measured Sleep, then admits one fixed short pan motion.
  A broker-owned phase gate denies pan-before-Sleep, Sleep replay,
  and post-STOP motion. The production and public broker remain unchanged.
- A passive trace snapshot at the operator keypress must show recent
  changing encoder data, a fresh servo Moving flag, >=0.5° progress and
  >=2° remaining; otherwise the physical braking gate remains
  inconclusive even if stationary HOLD succeeded.
- No automated START/STOP, added hardware polling, agent authority,
  gripper close, auto-return or rearm. Local Codex/software validation
  and separately attended hardware evidence are still required.

Keep PR #90 draft/unmerged and the original 18.4° powered excursion
open as an unresolved physical safety blocker.

The motion SDK remains authoritative for hardware, calibration, kinematics, planning,
and safety. Forge Puppeteer owns higher-level physical performer/stage coordination;
historical Director/Studio integration references below describe older adapter work.

## PR #89 — Broker-owned SDK session lifecycle (merged)

Following staged PR #88 merged into `main` at
`957e86fb1f090a52960a593ce5b07caeaffb7ec6`, PR #89 hardens the
**opt-in SDK executor and existing Feetech device-locking implementation**.
The session is deliberately one-shot: lazy connection is permitted once, but
shutdown is terminal, and connection, calibration drift, serial faults, or
hardware faults latch a `faulted` state rather than reconnecting behind an
agent's back. Physical trial fault/shutdown revokes its human lease; STOP/HOLD
remains reachable against an *existing* arm while it is faulted or closing,
but STOP never opens a new device. Shutdown serializes with ordinary actions
and any active STOP. Serial open failure closes any partially opened transport
**before** releasing the cooperative lock.

This is **not** a production physical broker cutover. The normal
`soarm101-broker` stays CLI-backed; `--sdk-simulation-preview` continues
to deny physical and POST operations; the only real native-SDK entrypoint
remains the restricted operator-confirmed #88 trial. No automatic reconnect,
authority rearming, or failure retry is introduced.

Software gates: `ruff check .`, the new
`tests/test_broker_session_lifecycle.py`, real-tty advisory lock/failed-open
regressions in `tests/test_feetech_backend.py`, full suite, and simulated
concurrency/STOP regression. Hardware gates: local Codex/read-only
verification of one-owner GUI/CLI/second-broker exclusion and shutdown
with power cutoff accessible; no unintended motion. Complete physical STOP,
fault injection, native camera parity and 2 mm Cartesian qualifications belong
to proposed #90–#92. PR #89 merged into `main` at `77b28edba0f2beb129c031e6adf11513d0e240fe`
after Python 3.10/3.12 CI and operator-reported read-only local checks.

## 2026-10-11 physical STOP trace adjudication — FAILED safety gate

A complete source-level packet/firmware command analysis, original evidence
hashes, confirmed 1/1 new-goal defect, duplicate cancellation writers,
candidate 0/254 correction, and remaining hardware gates are maintained at
[Feetech STOP protocol investigation](feetech-stop-protocol-investigation.md).
The same open PR now consolidates controller-owned cancellation, skips
idle-gripper STOP duplication, and prevents faulted shutdown from creating
additional position-latch commands. These changes are **simulation-gated
only** until verified with real motor feedback and an approved test plan.


User-supplied `stop-20261011-113611.jsonl`, `*.broker-events.jsonl`,
and `*.summary.json` document a real unattended 1-second post-STOP
joint drift despite HTTP 200 / `completed=true`. The operator correctly
reported acceleration and a subsequent return toward the commanded hold
posture. Broker STOP was requested at trace +62.899 s, ended at +62.922 s
(~24 ms), but the elbow moved from about **82.8°** then to **64.4°** by
+63.934 s (**18.4° further motion**), while the shoulder moved ~5.0° and
the model-derived TCP physical height changed from **51.1 to 111.6 mm**.
The position-latch raw writes at +62.907, +62.910 and +62.913 s all used
`speed_raw=1, acceleration_raw=1` and position ~2990 ticks. The last
ordinary streamed goal was +62.896 s, speed 0 / acceleration 254.
**No new ordinary motion command appears in the intervening second.**
By +92.13 s before the operator's separately authorized move, elbow
feedback was again ~83.3°: this suggests a motion reversal around the
latched position, but sparse feedback cannot determine the peak or exact
physical cause. Motor acceleration/braking dynamics at the servo are
**suspected**, not proven. The previous trial's `passed=true` result
is explicitly REVOKED as a physical STOP safety qualification.

Remediation in the same open PR: fail-closed physical STOP acceptance:
sample measured joint positions over 1.5 s after latch, reject >1°
post-latch drift or ongoing motor `Moving`/fault/torque loss, latch
`faulted` and keep authority revoked; expose stability evidence and
HTTP failure rather than claiming `completed=true`. Do not repeat a
failed/unverified hardware STOP command automatically, or offer the
post-STOP REARM path on failure. Fake-transport tests replay the
observed elbow displacement. This **detects** unsafe HOLD; it does
not repair or certify servo braking. Keep PR #90 draft, do not
activate native production motor paths or resume real STOP qualification
until Feetech STOP register behavior (especially 1/1 vs prior 0/254)
has been investigated with local Codex and a physical safety plan.

## PR #90 — Independent STOP response and fail-closed HOLD (open, unmerged)

Built on the #89 terminal broker session, this PR reinforces the existing
shared SDK STOP path rather than adding an alternate hardware controller.
`SOARM101.stop()` now attempts both motion-controller HOLD and gripper STOP,
preserving the original failure if either fails. The trusted native broker
serializes ordinary actions while dispatching STOP independently. After SDK
dispatch, the broker rechecks the original request's STOP epoch, refusing a
late success result for an action interrupted by a newer STOP. STOP that fails
in any way after reaching an existing SDK session latches a fault and revokes
physical-trial human authority; no automatic reconnect or resume is allowed.
A STOP success requires live connected/nonfaulted state and joint readback,
rather than unverified last-commanded positions. A successful simulated test
is not a physical STOP guarantee.

The reusable `examples/persistent_broker_stop_trial.py` adds a
separate trusted-host qualification: **verify measured Sleep without
commanding it**, complete Overhead -> Sleep and verify both positions,
then initiate a new Overhead movement and **wait for operator ENTER
while motion is active** before issuing independent STOP. Human
ROUNDTRIP/START/ENTER/STATIONARY gates, immutable bounded HTTP broker,
finite STOP timeout, and trace/event/summary evidence remain active.
STOP revokes the original lease and leaves the arm between poses.
The attended operator can decline recovery or explicitly type `REARM`
after verifying stationary HOLD. Only a new short calibration-bound
lease plus a new joint-only broker command can finish Overhead; the
cancelled action is never resumed automatically. Automated test
`tests/test_broker_stop_trial.py` checks no initial no-op Sleep,
measured pose tolerances, command order, and unattended rejection,
never serial activity. Actual physical acceptance remains operator-run.

Software gates: Ruff, `tests/test_broker_stop_faults.py`, existing
`test_broker_sdk.py` STOP/queued/HTTP tests, full pytest and both supported
CI Python versions. Physical gate: human-supervised active-motion STOP via
the restricted trusted-host loopback broker, with unloaded calibrated arm,
power cutoff available, timestamped independent STOP response, motor and
broker traces, no unintended resumed motion, and operator observation.
An error or incomplete HOLD is a BLOCKER; do not treat fake STOP or read-only
Codex success as completing this qualification.

Production remains bounded CLI-backed and the public persistent-SDK preview
remains read-only simulation. No interactive OpenShell physical motion is
enabled. Future #91 (native capability parity) and #92 (physical cutover)
must not branch until this PR merges.

## 2026-10-10 operator gripper fault and joint-only tracing

A supervised Sleep/Overhead/Left/Right/Sleep run reported Feetech
`so101_gripper` overload status 0x20; visual inspection alone cannot
determine whether the fault was sustained overload or a prior protection
status. The normal SDK correctly aborted motion, but the old hardware
STOP/HOLD read all six motors before requesting a hold. An unreadable
gripper therefore blocked the arm-motor hold command, and cleanup hid
the original failure. PR #88 now attempts live-position HOLD on each
readable motor, still reports partial failure, always tries disconnect,
and preserves the initiating exception. The route gains `--joint-only`
to avoid the post-Sleep gripper close during arm-joint characterization.
These software fixes require local hardware validation. Motor protection
is not suppressed. A separate trusted operator-only loopback bench experiment
is now available; physical persistent SDK execution is still not enabled for
the production broker or OpenShell agents.

## 2026-10-10 persistent physical broker route experiment (merged PR #88)

The trusted operator-only `examples/persistent_broker_motion_trace.py`
exercises five existing poses through the **real HTTP broker** with one
persistent SDK session: Sleep → Overhead → Left → Right → Sleep.
It uses joint-only requests by default (the earlier gripper overload
was transient), pinned joint speed/acceleration rates, a
calibration-bound human lease, a profile restricted to state, pose,
Sleep and STOP, and a loopback-only bearer-token service.
Evidence includes a session UUID, SDK connection count, passive motor
trace, broker event JSONL, and summary. A cooperative Linux tty
file lock prevents another updated SDK process from opening the same
real serial port, though older uncooperative software remains a risk.

**The supervised five-leg joint-only route completed on real hardware on
2026-10-10**, with one SDK connection, 1,677 commands, 444 feedback samples,
and five completed legs (operator-supplied JSONL trace, broker events and
summary). This narrowly validates that route, not interruptible physical
STOP, cross-process fault recovery or OpenShell agent motion. The experiment
does not authorize agent/OpenShell motion or the general physical SDK broker.
Production continues with the existing bounded CLI. The open merge
gates remain physical STOP/HOLD, device exclusivity, fault recovery,
camera/trace parity, and supervised calibrated Cartesian movement.
Retain the operator's trace evidence on merged #88. Additional physical
safety qualification belongs to subsequent PRs and must be attached to those
reviews rather than presented as already released behavior.

## Milestone B integration sequence (#88/#89 merged; #90 open)

GitHub `main` is authoritative. Do not create a dependent branch until the
preceding PR is merged. Preserve the extensive #88 staged work rather than
starting a competing SDK executor.

1. **PR #88 — staged SDK/broker foundation (merged):** complete software
   CI and local read-only OpenShell/MCP preflight passed. Production
   still uses the bounded CLI subprocess broker; the public SDK preview is
   read-only simulation. The operator-only physical route requires a terminal,
   human arming, explicit RUN confirmation and a separate narrow loopback profile.
   The completed 2026-10-10 five-leg experiment is evidence for *that route*
   only, not generalized robot safety.
2. **PR #89 — exclusive hardware ownership/session lifecycle (merged):**
   one broker-owned persistent SDK session; fail-closed disconnect, restart,
   authority expiry and calibration changes; confirm GUI/CLI/second-broker
   exclusivity, including cooperative lock limitations.
3. **PR #90 — independent STOP and fault handling (open):** true active-motion
   cancellation, generation-based queued-request invalidation, incomplete HOLD
   and servo faults; hardware-free race tests followed by a supervised STOP
   while moving with physical power cutoff accessible.
4. **Proposed PR #91 — native registry dispatch and camera evidence parity:**
   bounded joint/Cartesian/pose/Sleep/gripper/camera operations through the
   shared SDK; retain MCP/robotctl contracts, immutable profile, human lease,
   camera SHA evidence and complete auditable errors. Reject any duplicate
   untrusted host paths or direct agent hardware entrypoints.
5. **Proposed PR #92 — supervised physical qualification and cutover:**
   conservative 20 Hz trial candidate, observed 2 mm calibrated jog, STOP,
   stale position/workspace checks, fault recovery, camera capture and
   attended Codex/MCP run. Switch the production broker only after the
   documented physical gate passes. Do not infer clearance from model FK.
6. **Proposed PR #93 — retire duplicate agent CLI execution paths:**
   remove only the superseded bounded-agent motion executor and duplicate
   code; retain the human CLI, calibration/diagnostics and stable external
   capability contracts, update source-controlled architecture docs.

These PR numbers are tentative. This sequence **supersedes the original
three-PR cutover schedule below**, but keeps its original acceptance gates.
After Milestone B has merged, implement the persistent interactive Codex/Hermes
OpenShell terminal separately. Read-only interactive tests may be designed
earlier, but must not create a parallel robot controller. Ordinary real robot
usage is not a replacement for fault-injection and independently observed
STOP/ownership testing.

## Next milestone — interactive, sandboxed Codex/Hermes (design only)

The existing `soarm101 agent sandbox run` executes a one-shot harness process
(`codex exec --json --ephemeral` for Codex) then tears down its sandbox
and trusted broker. Running the interactive host `codex` with MCP is *not*
equivalent to OpenShell confinement: host tools can discover uncontrolled
device, subprocess, or network routes even when MCP tools are profile-limited.
Do not treat a prompt's instruction to stay within MCP as a security control.

**After the Milestone B production-broker safety gates are merged**,
implement a persistent interactive OpenShell terminal as a dedicated
follow-on change. Reuse the packaged Codex/Hermes adapters and current
MCP/broker/lease/profile primitives; never invent a second robot transport.
Proposed CLI UX (not yet implemented): `soarm101 agent sandbox interactive
--agent codex --auth installed --interface mcp --capability-profile FILE`,
plus explicit attach/status/close, selectable read-only or human-authorized
control, and predictable teardown/evidence. Preserve a single broker-owned
device session across prompts, with no host Codex shell fallback.

Acceptance requirements: per-session immutable broker profile/digest and
one-time bearer-token handling; sandbox unable to reach serial/camera nodes,
unrestricted SDK/host CLI, Docker socket, host code tree or unrelated credentials;
MCP tool denials enforced in the broker even when an agent attempts direct HTTP
or alternate shell paths; explicit human arming outside sandbox; lease expiry
and broker loss fail closed; independently interruptible STOP/HOLD; authenticated
named camera capture with SHA evidence; interactive attach/reconnect and
process cleanup without leaving torque or open hardware ownership ambiguous.
Use fake OpenShell/broker tests and real read-only Codex/Hermes interactive
trials *before* supervised physical motion. A narrow shipped joint-only
profile should be easy to select in one command, not require editing SDK code.
Physical validation and independent human power cutoff remain mandatory.

## Shared SDK registry and broker migration plan

**PR 2 work in progress (branch `feature/broker-persistent-sdk-session`):**
PR #87 merged into `main` at `e941e2686d2fd87569cdf1e91d6e508b228787ee`.
The new `broker_sdk.py` contains a persistent SDK session and strict typed
action adapter, initially exposed through an explicitly opted-in
`soarm101-broker --sdk-simulation-preview` **read-only simulation mode**.
In the public preview, `GET /v1/state` and `GET /v1/capabilities` use the
SDK session and **all POST routes remain denied**. An internal,
explicitly simulated test-only service setting permits HTTP regression
coverage for pinned profiles, expired authority, serialized commands and
concurrent STOP. A native STOP also invalidates already-queued requests
and revokes the simulated motion authority even if HOLD fails. It is not
a CLI option and cannot activate a physical SDK session. Production broker
operation still uses the existing bounded agent CLI subprocesses by default.
The preview intentionally does not authorize real hardware; tests of the
session adapter do not establish STOP interruptibility at the physical bus,
cross-process exclusivity, calibrated jog safety, or live reliability.
The internal fake-capture tests also verify image hashing, response
redaction and failure evidence without opening a camera device.

**Original PR 2 production cutover blockers (now sequenced across proposed
PRs #89–#92):** before replacing the production broker, complete
profile/lease enforcement at execution, direct SDK HTTP motion and evidence
parity, reliable concurrent STOP independent of the operation lock, shared
cross-process hardware ownership with ordinary CLI/GUI, session fault/
disconnect handling, simulated/fake-transport regression, and a supervised,
traced physical 2 mm jog with clear operator observation. Keep all fixes on
the sequential follow-up PRs; no new dependent branch before its prerequisite merges.



**Implementation update:** PR #86 merged into `main` at
`dfa2cbd128cf6cb4e37f9742333a63c0fc249cbc`.
PR #87 implements PR 1: typed SDK action registry, shared ordinary CLI
read/motion/IK/jog/gripper operations, saved-pose capture/replay, named
camera still capture, camera profiles, state and effort diagnostics.
Software CI passed on Python 3.10 and 3.12 with 586 tests; the GitHub
PR state is authoritative for whether #87 has merged. Operator-only
configuration, calibration, sequence/trajectory execution and the
agent-specific bounded subprocess remain deliberately unchanged.
The original PR 2/3 wording above is historical. The current staged #88
branch is implemented but unmerged; production cutover and wrapper retirement
are separated into the proposed #89–#93 sequence.


Detailed design, authority boundaries, STOP/cancellation acceptance tests, and
merge gates: [`docs/capability-registry-migration.md`](capability-registry-migration.md).

**Status:** #86 merged and #87 implemented the first registry phase.
This original three-PR roadmap remains here for reference. PR 2 (trusted
broker direct SDK execution and persistent session) and PR 3 (agent-only
wrapper retirement) are **not implemented**. They must not begin from
`main` until #87 has actually merged; PR 2 also requires its own
separate real-arm safety/STOP validation.

**Target:** a single typed, deterministic SDK capability registry becomes
authoritative for supported motion/camera actions, descriptions, units, argument
schemas, SDK dispatch, and shared CLI/broker introspection. Human CLI and
broker/MCP are adapters. The broker owns agent allowlists, narrower per-field
limits, human-issued authority leases, request auditing and exclusive robot
session ownership. SDK guards remain non-negotiable independently of profiles.
Registry actions may be designated operator-only and cannot be enabled for a
remote agent by profile editing.

Implement as **three sequential follow-on PRs**:

1. **Registry and ordinary CLI parity.** Introduce typed action specs and
   adapters to existing SDK primitives; preserve human CLI syntax/semantics.
   Register existing read/state, single-joint, Cartesian, saved pose, gripper,
   camera, STOP and diagnostic operations. Cross-check parameters, units,
   descriptions and schemas against existing CLI; retain operator-only admin
   commands. Tests prove dispatch parity with today's SDK and no accidental
   hardware I/O during introspection. No broker runtime migration here.
2. **Broker registry dispatch and persistent session.** Broker validates
   static tool and parameter policies against the registry, performs **dynamic**
   calibration/physical-workspace/authority prechecks against current measured
   state, and directly invokes trusted SDK operations through one serialized
   long-lived device session. Preserve bounded retries, following-error, STOP,
   fault and cancellation behavior, camera evidence/sha, execution audit and
   OpenShell isolation; deny unknown arguments rather than forwarding CLI flags.
   Importantly, profile limits intersect with SDK safety and can only narrow.
   Test TOCTOU/revalidation, lease expiry, request concurrency, reconnect and
   failed HOLD, and supervised physical 2 mm jog/tracing versus subprocess
   baseline before merge.
3. **Retire agent-only execution wrappers.** Remove duplicate agent motion
   methods/subprocess execution while retaining human-only arm/disarm, regular
   operator CLI, generic trace diagnostics and stable MCP/robotctl contracts.
   Migrate existing profile examples, tests, docs and agent sandbox callers;
   verify there is no second authority source or motion implementation.

The broker should invoke Python SDK operations directly rather than shelling out
to unrestricted `soarm101` commands; exposing arbitrary CLI argv would be a
capability escalation. Generic registry metadata does **not** permit raw servo
register writes or arbitrary configuration from an agent. Do not widen policy
based on the unverified model/table geometry or treat model FK as true clearance.

**Precondition for PR 1:** #86 merged, local smoke/trace evidence reviewed,
and CI exits cleanly on supported Python versions. Current `main` remains
authoritative until then.

## Future PR 5 plan — composable agent/perception experiments (design only)

**Status:** intentionally not implemented. Begin experiments after the PR 4 MCP
sandbox interface passes local OpenShell/physical read-only validation and the
robot's measured coordinate mapping is independently checked. The motion SDK
must not become a perception engine, orchestration platform, or benchmark
runner. New perception providers belong in optional agent-side adapters; the
authenticated broker remains the sole robot execution boundary.

The experimental factor **agent/model setup** is broader than an LLM name.
Represent it as a versioned, explicit *pipeline graph* (components + interfaces +
configurations + provenance), including fully deterministic hand-coded baselines:

- A hand-coded finite-state controller using fixed cues and safety-bounded
  visual/pose corrections (no LLM inference);
- A hand-coded camera segmentation, feature-tracking, color/shape detection or
  fiducial pipeline feeding deterministic action selection;
- A small local detector or pointing/grounding model feeding deterministic
  planning with uncertainty gates;
- One general-purpose VLM controlling tools through MCP;
- An LLM planner + specialist vision model + deterministic target/guard
  converter + MCP execution;
- An inexpensive local observer with conditional hosted VLM escalation;
- Hybrid human-in-the-loop, scripted replay, and learned-policy baselines
  when they use the same authoritative validated motion interface.

Treat each as an **agent configuration**, not a new robot control plane.
Model identity, model build/hash, hand-coded algorithm revision/parameters,
pre/post-processing, perception model, observer/camera topology, reasoning
strategy, interface profile hash, safety gate, retry/escalation policy, and
human intervention must be independently identifiable. Keep provider and
inference cost distinct from local deterministic computation.

Candidate *read-only* perception outputs are timestamped image identifiers,
bounded image coordinates, bounding boxes, tracked object IDs, confidence,
uncertainty, and optional pixel grounding. Only a calibrated, validated
camera-to-robot transform can produce physical target poses; report missing
calibration as unavailable, not a guessed XYZ. Never let a detector directly
invoke motion or replace the Motion SDK workspace/IK/limit checks.

First supervised study: repeated cube-marker recognition, target selection,
coarse alignment, and re-observation using matched scenes and identical broker
constraints. Record visual evidence hashes, state, commands, rejected motions,
settle/error outcomes, wall time, inference tokens/cost, intervention/faults,
physical calibration provenance, and run configuration. Randomize/counterbalance
run order and scene arrangement where practicable. Forge Bench later owns the
experimental design, trial IDs, analysis and cross-run comparisons; do not
duplicate that engine in Motion SDK.

**PR 5 entry criteria:** physical coordinate calibration and read-only
image/tool plumbing characterized, benchmarkable control baselines defined,
clear ownership for specialist perception adapter, and an explicit safe
physical test protocol. Do not start implementation merely because PR 4
merged.

