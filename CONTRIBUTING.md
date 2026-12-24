# Contributing

```bash
uv sync --extra dev --extra simulation
uv run ruff check .
uv run ruff format --check .
scripts/typecheck.sh   # mypy over the gated safety-critical modules only
uv run pytest
uv build
```

The whole package is not yet mypy-clean (mostly GUI code), so `scripts/typecheck.sh` is the single source of truth for the gated modules; add a module to it only once it passes. Do not use `# type: ignore` or runtime `assert`s in motion, STOP, watchdog or authority paths to satisfy mypy; use annotations, Protocols or `typing.cast` instead.

Physical tests must be marked `hardware`, start with conservative motion, and document the exact arm, calibration, firmware, payload, and result.
