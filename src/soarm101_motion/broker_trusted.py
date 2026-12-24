"""Trusted-host catalog loader and dispatch methods for the SDK broker.

Moved verbatim out of ``broker.py``; ``RobotBrokerService`` inherits
:class:`TrustedHostMixin`. ``dispatch_trusted_host`` itself stays in
``broker.py`` with the trusted route table.
"""

from __future__ import annotations

import hmac
import json
import math
import re
import threading
import time
from http import HTTPStatus
from pathlib import Path
from typing import TYPE_CHECKING, Mapping, Sequence, Union, cast

from soarm101_motion.broker_response import BrokerResponse
from soarm101_motion.broker_sdk import SDKAgentExecutor
from soarm101_motion.exceptions import SOARM101Error

if TYPE_CHECKING:
    from soarm101_motion.broker import AgentCommandExecutor
    from soarm101_motion.broker_watchdog import BrokerWatchdog
    from soarm101_motion.choreography import ChoreographyPolicy, JointChoreography, JointTarget
    from soarm101_motion.live_stream import JointEnvelope, LiveJointStream

    # Operator-pinned catalog entries: programs, startup/named targets, live envelopes.
    TrustedProgram = Union[JointChoreography, JointTarget, JointEnvelope]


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


class TrustedHostMixin:
    """Trusted-host methods of ``RobotBrokerService`` (state lives in ``broker.py``)."""

    if TYPE_CHECKING:
        # Typing-only view of the state/methods these methods use on the service.
        executor: SDKAgentExecutor | AgentCommandExecutor
        watchdog: BrokerWatchdog | None
        trusted_host_token: str | None
        _replay_lock: threading.Lock
        _operation_lock: threading.Lock
        _sdk_epoch_lock: threading.Lock
        _sdk_stop_epoch: int
        _live_stream: LiveJointStream | None
        _trusted_stop_responses: dict[str, BrokerResponse]
        _choreography_policy: ChoreographyPolicy | None
        _choreography_catalog: Mapping[str, TrustedProgram]

        def _execute(
            self,
            *,
            request_id: str,
            action: str,
            request: Mapping[str, object],
            arguments: Sequence[str],
            expected_epoch: int | None = None,
        ) -> BrokerResponse: ...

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
        ) -> None: ...

    def trusted_host_authorized(self, authorization: str | None) -> bool:
        return bool(self.trusted_host_token and authorization and hmac.compare_digest(
            authorization, f"Bearer {self.trusted_host_token}"))

    def _operator_stop_available(self) -> bool:
        return (isinstance(self.executor, SDKAgentExecutor)
                and self.executor.operator_choreography_only
                and self.executor.physical_actions and not self.executor.simulation
                and self.watchdog is not None)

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
                    name = payload.get("name")
                    envelope = self._choreography_catalog.get(name) if isinstance(name, str) else None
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
