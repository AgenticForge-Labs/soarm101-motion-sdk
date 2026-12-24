"""Shared broker response value type (leaf module; no broker imports)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BrokerResponse:
    status: int
    body: dict[str, object]
