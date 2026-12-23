"""Verify the cone sizes and core D4/D5 geometry of the bundled worlds."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

WORLDS = Path(__file__).resolve().parents[1] / "fsai_worlds"


def models(event):
    source = WORLDS / "salma" / event / "worlds" / f"{event}.sdf"
    return {model.get("name"): tuple(map(float, model.findtext("pose", "0 0").split()[:2]))
            for model in ET.parse(source).findall("world/model")
            if Path(model.findtext(".//visual/geometry/mesh/uri", "")).name.startswith("cone_")}


def cone_bounds():
    sizes = {}
    for color in ("blue", "yellow", "orange", "orange_big"):
        path = WORLDS / "cones" / f"{color}.obj"
        vertices = np.array([line.split()[1:] for line in path.read_text().splitlines()
                             if line.startswith("v ")], dtype=float)
        width, height = (.285, .505) if color == "orange_big" else (.228, .325)
        assert np.allclose(np.ptp(vertices, axis=0), [width, width, height], atol=.00001), color
        assert np.isclose(vertices[:, 2].min(), 0.), color
        sizes[color] = [width, width, height]
    return sizes


def skidpad():
    cones = models("skidpad")
    rings = {}
    for side in ("left", "right"):
        for ring, count, diameter in (("inner", 16, 15.25), ("outer", 13, 21.25)):
            prefix = f"{side}_{ring}_"
            points = np.array([p for name, p in cones.items() if name.startswith(prefix)])
            assert len(points) == count, prefix
            x, y = points.T
            design = np.column_stack((2*x, 2*y, np.ones(count)))
            cx, cy, intercept = np.linalg.lstsq(design, x*x + y*y, rcond=None)[0]
            radius = np.sqrt(intercept + cx*cx + cy*cy)
            assert np.isclose(2*radius, diameter, atol=.003), prefix
            assert np.allclose(np.hypot(x-cx, y-cy), radius, atol=.003), prefix
            rings[side, ring] = np.array([cx, cy])
    for side in ("left", "right"):
        assert np.allclose(rings[side, "inner"], rings[side, "outer"], atol=.003), side
    separation = float(np.linalg.norm(rings["left", "inner"] - rings["right", "inner"]))
    assert np.isclose(separation, 18.25, atol=.003)
    return {"centre_separation_m": round(separation, 3), "inner_cones_per_circle": 16, "outer_cones_per_circle": 13}


def acceleration():
    cones = models("acceleration")
    start, start_left = cones["start_gate_orange_left"]
    finish, finish_left = cones["finish_gate_orange_left"]
    assert np.isclose(finish - start, 75.)
    assert np.isclose(cones["start_gate_orange_right"][0], start)
    assert np.isclose(cones["finish_gate_orange_right"][0], finish)
    assert start_left - cones["start_gate_orange_right"][1] >= 3.
    assert finish_left - cones["finish_gate_orange_right"][1] >= 3.
    for color in ("blue", "yellow"):
        side = sorted(x for name, (x, _) in cones.items() if name.startswith(f"cone_{color}_run_"))
        assert np.allclose(np.diff([start, *side, finish]), 5.)
    furthest = max(x for x, _ in cones.values())
    return {"timed_distance_m": finish-start, "gate_cone_centre_width_m": start_left-cones["start_gate_orange_right"][1],
            "cone_spacing_m": 5., "authored_cone_runoff_m": furthest-finish, "rule_stop_limit_m": 100.}


if __name__ == "__main__":
    print(json.dumps({"cone_dimensions_m": cone_bounds(), "skidpad": skidpad(), "acceleration": acceleration()}, indent=2))
