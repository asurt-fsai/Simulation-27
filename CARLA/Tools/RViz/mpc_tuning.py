"""Restart-only MPC configuration. No ROS writes or controller restarts."""
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile

CONTROLLER = "asurt-team-mpc-90747f53"
SCHEMA = 2
TELEMETRY_SCHEMA = 1
ADDED_FIELDS = {
    "weight_state": "State weight (legacy, unused)",
    "weight_control": "Control weight (legacy, unused)",
    "weight_slack": "Slack weight (legacy, unused)",
    "ref_velocity": "Reference speed (m/s)",
}
FIELDS = {
    **ADDED_FIELDS,
    "q_c": "Contouring error", "q_c_N_mult": "Terminal contour multiplier",
    "q_l": "Lag error", "q_vs": "Velocity tracking", "q_mu": "Heading alignment",
    "r_delta": "Steering angle", "r_dD": "Acceleration rate",
    "r_dDelta": "Steering rate", "sc_quad_track": "Track slack quadratic",
    "sc_lin_track": "Track slack linear",
}
POSITIVE = {"q_c", "q_c_N_mult", "r_dD", "r_dDelta", "sc_quad_track"}
LEGACY_FIELDS = set(FIELDS) - set(ADDED_FIELDS)
MAX_VALUES = {"weight_slack": 1e12, "ref_velocity": 100.0}
def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
def digest(value):
    return hashlib.sha256(canonical(value)).hexdigest()
def settings_root():
    return Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "asurt/mpc-presets"
def default_path():
    return Path(os.environ["ASURT_ROOT"]) / "libexec/asurt-mpc/share/mpc_controller/config/cost.json"
def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))
def atomic_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temp = tempfile.mkstemp(prefix=".mpc-", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(canonical(value) + b"\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, path)
    finally:
        Path(temp).unlink(missing_ok=True)
def weights(cost):
    return {key: cost[key] for key in FIELDS}
def validate(values):
    if not isinstance(values, dict) or set(values) != set(FIELDS):
        raise ValueError("Provide the complete supported weight set, with no unknown fields.")
    for key, value in values.items():
        maximum = MAX_VALUES.get(key, 1e8)
        if type(value) not in (int, float) or not 0 <= value <= maximum or not math.isfinite(value):
            raise ValueError(f"{key}: expected a finite value between 0 and {maximum:g}.")
        if key in POSITIVE and value <= 0:
            raise ValueError(f"{key}: must be positive.")
    if values["q_c"] * values["q_c_N_mult"] > 1e8:
        raise ValueError("Terminal contour weight exceeds 1e8.")
    return {key: float(values[key]) for key in FIELDS}
def record(default, values, name):
    return {"schema": SCHEMA, "controller": CONTROLLER, "default_digest": digest(default),
            "name": name, "weights": validate(values)}
def check_record(default, value):
    if not isinstance(value, dict):
        raise ValueError("Invalid preset record.")
    if (value.get("controller"), value.get("default_digest")) != (CONTROLLER, digest(default)):
        raise ValueError("Preset incompatible with this bundled controller/configuration.")
    fields = value.get("weights")
    if value.get("schema") == 1 and isinstance(fields, dict) and set(fields) == LEGACY_FIELDS:
        # Old snapshots used these exact bundled defaults for the four fields.
        # Upgrade on read without modifying the original preset or staged file.
        return validate({**{key: default[key] for key in ADDED_FIELDS}, **fields})
    if value.get("schema") != SCHEMA:
        raise ValueError("Unsupported or incomplete MPC preset schema.")
    return validate(fields)
def preset_path(root, name):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9 _-]{0,63}", name):
        raise ValueError("Preset name must be 1–64 letters, numbers, spaces, underscores or hyphens.")
    return root / "named" / (name + ".json")
def save_preset(root, default, values, name):
    atomic_json(preset_path(root, name), record(default, values, name))
def stage(root, default, values):
    atomic_json(root / "next-run.json", record(default, values, "next-run"))
def startup_snapshot(root, default):
    values = weights(default)
    staged = root / "next-run.json"
    if staged.exists():
        values = check_record(default, read_json(staged))
    cost = dict(default, **validate(values))
    revision = digest(cost)
    path = root / "snapshots" / (revision + ".json")
    if path.exists() and digest(read_json(path)) != revision:
        raise ValueError("Existing immutable startup snapshot is corrupted.")
    if not path.exists():
        atomic_json(path, cost)
    return path, revision
if __name__ == "__main__":
    path, revision = startup_snapshot(settings_root(), read_json(default_path()))
    print(path)
    print(revision)
