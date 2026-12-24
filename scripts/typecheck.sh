#!/usr/bin/env bash
# Single source of truth for the type-checked (gated) modules.
# The rest of the package (mostly GUI) is not yet clean under mypy.
set -euo pipefail
cd "$(dirname "$0")/.."
P=src/soarm101_motion
exec uv run mypy --follow-imports=silent \
  $P/broker.py \
  $P/broker_response.py \
  $P/broker_trusted.py \
  $P/broker_http.py \
  $P/broker_sdk.py \
  $P/broker_watchdog.py \
  $P/live_stream.py \
  $P/choreography.py \
  $P/simulated_replay.py \
  $P/physical_daemon.py \
  $P/local_sim_daemon.py \
  $P/agent_control.py \
  $P/capability_profile.py \
  $P/safety.py \
  $P/types.py \
  $P/motion/controller.py \
  "$@"
