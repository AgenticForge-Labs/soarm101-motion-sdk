# Attended qualification run sheet

For a human operator at the robot. **No agent, CI job or timer may run any step
here.** This sheet authorises no motion, and a completed sheet is evidence for the
exact conditions tested, not a safety certification. Servo STOP/HOLD is not an
emergency stop: keep a hand on the power cutoff for every step.

## Already recorded

Do not repeat these as if they were untested, and do not extend them beyond their scope.

| Evidence | Scope |
| --- | --- |
| [Pan STOP, 2026-10-12](physical-stop-short-trial-20261012.md) | One joint, 2°/s, unloaded. The STOP held; the script's own verdict was `passed=false` because of an evidence-evaluator defect. |
| [Overhead STOP, 2026-10-12](physical-stop-overhead-20261012.md) | One multi-joint interruption at 6°/s, 30°/s². Passed; 0.70° maximum drift. |

## Before every session

- [ ] Exact SDK commit (and Puppeteer commit, if used) written down; CI green on it.
- [ ] [Bench card](physical-run.md) gates 1 to 5 pass on this arm and calibration.
- [ ] Arm secured and unloaded, workspace clear, power cutoff within reach and tested.
- [ ] Encoder trace and `events.jsonl` go to a new directory; originals are never edited.
- [ ] Start at the lowest rates listed. Raise them only after the step passes at the lower rate.

**Stop the session** on any unexpected motion, a fault, `holding` not true, STOP drift
above the SDK bound, or a marker file (`startup-hold-failure.json`,
`operator-reconciliation-required.json`). Do not delete a marker to retry.

## A. STOP and watchdog

These follow the pending protocol in [physical-run.md](physical-run.md#pending-attended-native-agent-watchdog-qualification).

| # | Step | Pass when |
| --- | --- | --- |
| A1 | Several normal bounded joint actions in one session | Each completes; one SDK connection throughout |
| A2 | STOP during a moving single joint | `completed` and `holding` true; exactly one latch in the trace; no position goal after it |
| A3 | Kill the supervisor heartbeat during motion, leaving the broker running | Watchdog trips and the arm holds; authority revoked; later actions refused |
| A4 | Lease expiry, then lease revocation, during a session | Motion stops and is refused afterwards |
| A5 | Submit an action, then STOP before it is dispatched | The queued action never runs |
| A6 | STOP through `/v1/trusted/stop` using a request ID already used by a program | STOP runs normally (regression for the request-ID bug) |

Killing the broker process itself does not test the watchdog, which lives in that process.

## B. Trusted live stream and soft cancel

Only after section A passes. All evidence for these so far is simulation. Run each
at 8°/s, 25°/s² first, then at the intended profile.

| # | Step | Pass when |
| --- | --- | --- |
| B1 | Open the stream with the arm resting slightly off centre | No STOP; the arm eases to centre |
| B2 | Small offsets on one joint, then on all enabled joints | Motion stays inside the envelope; record the largest `tracking_error_rad` |
| B3 | Stop sending offsets | Arm returns to centre by itself |
| B4 | Close from full offset | Reply has `settled: true`; a program sent immediately is accepted |
| B5 | STOP while streaming | As A2, and further offsets are refused |
| B6 | Soft cancel mid-program, slow program first | Reply says `cancelled_holding_on_path`; measure coast and overshoot from the trace |
| B7 | After B6, send the pinned target, then the program again | Both complete in the same session |
| B8 | STOP immediately after a soft cancel | STOP wins and the session is terminal |

## C. Experimental motion profiles

Run `./scripts/run_joint_profile_comparison.sh both 8 25` and compare the traces. The
default profile does not change without this result.

## Record for each step

Date and operator; commits; calibration ID; joint, rate, acceleration and load; trace
path and SHA-256; STOP request to last measured movement; maximum post-STOP drift; pass
or fail in the operator's words. Put each session in its own dated file in `docs/`, and
keep failed runs.
