"""Virtual map faults and spawn perturbations for the simulated car."""
from dataclasses import replace
import math
from random import Random, SystemRandom

MODES = ("fake_map", "fake_slam")
SPAWN_KEYS = ("spawn_forward_cm", "spawn_lateral_cm", "spawn_yaw_deg")
PERCENT_KEYS = tuple(f"{mode}_{kind}_pct" for mode in MODES for kind in ("missing", "ghost"))
KEYS = (*MODES, *PERCENT_KEYS, *SPAWN_KEYS)


def validate(values):
    settings = {key: float(values.get(key, 0.)) for key in KEYS}
    if any(not math.isfinite(value) or value < 0 for value in settings.values()):
        raise ValueError("Enter finite, non-negative values.")
    if any(settings[key] > 100 for key in PERCENT_KEYS):
        raise ValueError("Missing and ghost percentages must be between 0 and 100.")
    if settings["spawn_yaw_deg"] > 180:
        raise ValueError("Spawn yaw must be at most 180 degrees.")
    return settings


def perturb_spawn(pose, settings):
    rng = SystemRandom()
    forward, lateral, yaw_delta = (rng.uniform(-settings[key], settings[key]) for key in SPAWN_KEYS)
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x+(c*forward-s*lateral)/100, y+(s*forward+c*lateral)/100, z, yaw+math.radians(yaw_delta)


def map_faults(cones, mode, settings, seed):
    rng = Random(seed + mode)
    ids = range(len(cones))
    missing = set(rng.sample(ids, math.floor(len(cones) * settings[f"{mode}_missing_pct"]/100 + .5)))
    ghost_indices = rng.sample(ids, math.floor(len(cones) * settings[f"{mode}_ghost_pct"]/100 + .5))
    inputs = [(idx, cone) for idx, cone in enumerate(cones) if idx not in missing]
    for idx in ghost_indices:
        angle, distance = rng.uniform(0, 2*math.pi), rng.uniform(.5, 3.)
        cone = cones[idx]
        inputs.append((-idx-1, replace(cone, x=cone.x+distance*math.cos(angle), y=cone.y+distance*math.sin(angle))))
    sigma = settings[mode]
    return [(idx, replace(cone, x=cone.x + rng.gauss(0, sigma), y=cone.y + rng.gauss(0, sigma)))
            for idx, cone in inputs]
