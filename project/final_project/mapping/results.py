"""Atomic persistence helpers for street-mapping results."""

from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path
from typing import Any

RESULT_PATH: Path = Path(__file__).resolve().parents[1] / "runtime" / "latest-map.json"


def save_result(data: dict[str, Any], path: Path | str = RESULT_PATH) -> Path:
    """Atomically write mapping result JSON to *path*, creating parent dirs."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)

    payload = json.dumps(data, indent=2, sort_keys=False) + "\n"
    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=target.parent,
            prefix=f".{target.name}.",
            suffix=".tmp",
            delete=False,
        ) as handle:
            tmp_path = Path(handle.name)
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_path, target)
        tmp_path = None
    finally:
        if tmp_path is not None and tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass
    return target


def load_result(path: Path | str = RESULT_PATH) -> dict[str, Any] | None:
    """Load the latest mapping result JSON, returning None if absent or invalid."""
    target = Path(path)
    if not target.exists():
        return None
    try:
        raw = target.read_text(encoding="utf-8")
        parsed = json.loads(raw)
    except (OSError, json.JSONDecodeError):
        return None
    return parsed if isinstance(parsed, dict) else None


def clear_result(path: Path | str = RESULT_PATH) -> None:
    """Remove the persisted mapping result file if it exists."""
    try:
        Path(path).unlink(missing_ok=True)
    except OSError:
        pass
