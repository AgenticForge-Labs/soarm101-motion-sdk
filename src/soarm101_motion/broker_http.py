"""HTTP handler/server and agent-relay classes for the SDK broker.

Moved verbatim out of ``broker.py``, which re-exports every name.
"""

from __future__ import annotations

import hmac
import json
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import TYPE_CHECKING, Mapping

from soarm101_motion.broker_response import BrokerResponse
from soarm101_motion.capability_profile import CapabilityProfile, ProfileError

if TYPE_CHECKING:
    from soarm101_motion.broker import RobotBrokerService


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
