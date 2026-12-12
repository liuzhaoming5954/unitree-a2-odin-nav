"""Robot-local store for PiPER preset postures taught from the web console.

Only postures that were explicitly taught on this robot are stored; every other preset keeps
following ``config/arm_params.yaml``. ``ons2_a2.sh`` passes the store path as
``<repo>/robots/a2/arm_presets.yaml`` and ``deploy_to_a2.sh`` excludes it from rsync.
"""

import math
import os
import tempfile
from typing import Any, Dict, List, Optional

import yaml

STORE_VERSION = 1
JOINT_COUNT = 6

_HEADER = """\
# PiPER arm preset postures taught from the web console ("设为当前姿态").
# Robot-local field asset: excluded from deploy_to_a2.sh and loaded by a2_arm_bridge at start.
# Delete this file to return to the defaults in ros2_ws/src/a2_arm_bridge/config/arm_params.yaml.
"""


def _finite_floats(values: Any) -> Optional[List[float]]:
    """Return ``values`` as a list of finite floats, or None when it is not a flat numeric list."""
    if not isinstance(values, (list, tuple)):
        return None
    out: List[float] = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        value = float(value)
        if not math.isfinite(value):
            return None
        out.append(value)
    return out


def validate_preset(preset: Any) -> Optional[Dict[str, Any]]:
    """Return a normalised copy (name, joints_rad[6], gripper_m) of a preset, or None if malformed."""
    if not isinstance(preset, dict):
        return None
    name = preset.get("name")
    joints = _finite_floats(preset.get("joints_rad"))
    gripper = _finite_floats([preset.get("gripper_m", 0.0)])
    if not isinstance(name, str) or not name.strip() or joints is None or len(joints) != JOINT_COUNT:
        return None
    if gripper is None:
        return None
    return {"name": name.strip(), "joints_rad": joints, "gripper_m": gripper[0]}


def load_overrides(path: str) -> Dict[str, Dict[str, Any]]:
    """Read taught presets keyed by lowercase name; a missing file yields an empty store.

    Raises ValueError when the file exists but cannot be parsed, so the caller can fall back to
    the configured defaults instead of running with a half-read store.
    """
    if not path:
        return {}
    try:
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
    except FileNotFoundError:
        return {}
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"cannot read preset store {path}: {exc}") from exc
    if data is None:
        return {}
    if not isinstance(data, dict) or not isinstance(data.get("presets"), list):
        raise ValueError(f"malformed preset store {path}: expected a top-level 'presets' list")
    overrides: Dict[str, Dict[str, Any]] = {}
    for index, entry in enumerate(data["presets"]):
        preset = validate_preset(entry)
        if preset is None:
            raise ValueError(f"malformed preset store {path}: entry #{index + 1}")
        overrides[preset["name"].lower()] = preset
    return overrides


def save_override(path: str, preset: Dict[str, Any]) -> None:
    """Atomically add or replace one taught preset, keeping the other stored entries."""
    clean = validate_preset(preset)
    if clean is None:
        raise ValueError(f"refusing to store malformed preset: {preset!r}")
    overrides = load_overrides(path)
    overrides[clean["name"].lower()] = clean
    document = {"version": STORE_VERSION, "presets": [overrides[key] for key in sorted(overrides)]}

    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".arm_presets.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(_HEADER)
            yaml.safe_dump(document, fh, allow_unicode=True, sort_keys=False)
            fh.flush()
            os.fsync(fh.fileno())
        os.chmod(tmp_path, 0o644)
        os.replace(tmp_path, path)
    finally:
        if os.path.exists(tmp_path):
            os.unlink(tmp_path)


def merge_presets(
    defaults: List[Dict[str, Any]], overrides: Dict[str, Dict[str, Any]]
) -> List[Dict[str, Any]]:
    """Copy ``defaults`` and apply taught postures by name; order and labels follow the defaults."""
    merged: List[Dict[str, Any]] = []
    for preset in defaults:
        item = dict(preset)
        item["joints_rad"] = list(preset["joints_rad"])
        taught = overrides.get(str(preset.get("name", "")).strip().lower())
        if taught is not None:
            item["joints_rad"] = list(taught["joints_rad"])
            item["gripper_m"] = taught["gripper_m"]
        merged.append(item)
    return merged
