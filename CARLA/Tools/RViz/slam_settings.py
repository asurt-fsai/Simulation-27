"""Persist simulation-only cone faults and initial car spawn noise."""

import json
import math
import os
from pathlib import Path
import tempfile
from random import Random, SystemRandom


MODES = ("fake_map", "fake_slam")
PERCENT_KEYS = tuple(f"{mode}_{kind}_pct" for mode in MODES for kind in ("missing", "ghost"))
SPAWN_KEYS = ("spawn_forward_cm", "spawn_lateral_cm", "spawn_yaw_deg")
KEYS = MODES + PERCENT_KEYS + SPAWN_KEYS


def validate_settings(values):
    result = {key: validate_noise(values.get(key, 0.0)) for key in KEYS}
    for key in PERCENT_KEYS:
        if result[key] > 100:
            raise ValueError("Cone percentages must be between 0 and 100.")
    if result["spawn_yaw_deg"] > 180:
        raise ValueError("Spawn yaw range must not exceed 180 degrees.")
    return result


def spawn_offsets(values, rng=None):
    """Independent symmetric uniform bounds, local forward/lateral metres and yaw degrees."""
    rng = rng if rng is not None else SystemRandom()
    forward, lateral, yaw = (values[key] for key in SPAWN_KEYS)
    return (rng.uniform(-forward, forward) / 100,
            rng.uniform(-lateral, lateral) / 100,
            rng.uniform(-yaw, yaw))


def perturb_spawn(transform, carla, values, rng=None):
    if not any(values[key] for key in SPAWN_KEYS):
        return transform
    forward, lateral, yaw = spawn_offsets(values, rng)
    heading = math.radians(transform.rotation.yaw)
    return carla.Transform(
        carla.Location(x=transform.location.x + forward*math.cos(heading) - lateral*math.sin(heading),
                       y=transform.location.y + forward*math.sin(heading) + lateral*math.cos(heading),
                       z=transform.location.z),
        carla.Rotation(roll=transform.rotation.roll, pitch=transform.rotation.pitch,
                       yaw=transform.rotation.yaw + yaw))


def cone_faults(course, missing_pct, ghost_pct, seed):
    """Choose stable exact rounded counts from the unmodified course.
    Ghosts are virtual, distributed around randomly selected course cones.
    Negative int32 IDs never collide with positive CARLA actor IDs.
    """
    if not missing_pct and not ghost_pct:
        return set(), {}
    ids = sorted(course)
    def count(pct):
        return min(len(ids), math.floor(len(ids)*pct/100 + .5))
    missing = set(Random(f"{seed}:missing").sample(ids, count(missing_pct)))
    ghosts = {}
    for actor_id in Random(f"{seed}:ghost").sample(ids, count(ghost_pct)):
        rng = Random(f"{seed}:ghost:{actor_id}")
        x, y, z, style = course[actor_id]
        angle = rng.uniform(0, 2*math.pi)
        radius = rng.uniform(.5, 3.)
        ghosts[-actor_id] = (x + radius*math.cos(angle), y + radius*math.sin(angle), z, style)
    return missing, ghosts


def settings_path():
    return Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "asurt/slam-settings.json"


def validate_noise(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError("Enter a finite, non-negative numeric value.")
    return float(value)


def read_sim_settings():
    try:
        values = json.loads(settings_path().read_text(encoding="utf-8"))
    except FileNotFoundError:
        values = {}
    if not isinstance(values, dict):
        raise ValueError("SLAM settings must be a JSON object.")
    return validate_settings(values)


def read_settings():
    """Legacy position-noise-only interface."""
    values = read_sim_settings()
    return {mode: values[mode] for mode in MODES}


def save_settings(values):
    document = validate_settings(values)
    path = settings_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                         delete=False) as target:
            temp = Path(target.name)
            json.dump(document, target, indent=2)
            target.write("\n")
        temp.replace(path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
