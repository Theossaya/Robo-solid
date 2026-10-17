"""Load config/robot_params.yaml, the single source of truth."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PARAMS_FILE = ROOT / "config" / "robot_params.yaml"


def load(path: Path = PARAMS_FILE) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def val(section: dict, key: str):
    """Return the value of a {value, unit, kind} entry (or a plain value)."""
    entry = section[key]
    return entry["value"] if isinstance(entry, dict) and "value" in entry else entry
