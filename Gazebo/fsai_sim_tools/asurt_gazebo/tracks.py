"""Shared ASURT cone file contract, adapted from the CARLA Track Importer."""

import csv
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
from statistics import median
from typing import Any
from xml.sax.saxutils import escape

from .cone_assets import cone_mesh

COLORS = ("blue", "yellow", "orange", "orange_big", "unknown")
@dataclass(frozen=True)
class Cone:
    color: str
    x: float
    y: float
    z: float = 0.0


def _number(value: Any, field: str) -> float:
    if isinstance(value, bool) or value is None:
        raise ValueError(f"Invalid {field}: {value!r}")
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Invalid {field}: {value!r}") from exc
    if not math.isfinite(number):
        raise ValueError(f"Non-finite {field}: {value!r}")
    return number


def _cone(color: Any, coords: Any, index: int) -> Cone:
    tag = str(color).strip().lower()
    if tag not in COLORS:
        raise ValueError(f"Cone {index}: unsupported color {color!r}; supported: {', '.join(COLORS)}")
    if isinstance(coords, dict):
        if "position" in coords and "x" not in coords:
            coords = coords["position"]
        else:
            coords = [coords.get("x"), coords.get("y"), coords.get("z", 0.0)]
    if not isinstance(coords, (tuple, list)) or len(coords) not in (2, 3):
        raise ValueError(f"Cone {index}: position must have x/y and optional z")
    x, y = (_number(value, f"cone {index} {axis}") for axis, value in zip("xy", coords[:2]))
    z = _number(coords[2], f"cone {index} z") if len(coords) == 3 else 0.0
    return Cone(tag, x, y, z)


def load_cones(filename: str | Path, max_cones: int = 1000) -> list[Cone]:
    """CSV: tag,x,y[,z]. JSON: array, {cones:[...]}, {blue:[...], yellow:[...]}.

    JSON records accept tag/color plus x,y,z or position: [x,y,z].
    Parallel JSON arrays {"x":[...], "y":[...], "color":[...]} are also
    supported, including orange_big and unknown labels in FSD datasets.
    Units must be metres in a local coordinate frame.
    """
    path = Path(filename).expanduser()
    if not path.is_file():
        raise ValueError(f"Track file does not exist: {path}")
    if path.suffix.lower() == ".csv":
        with path.open(newline="", encoding="utf-8-sig") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames is None:
                raise ValueError("CSV is empty")
            reader.fieldnames = [name.strip().lower() for name in reader.fieldnames]
            if not {"tag", "x", "y"}.issubset(reader.fieldnames):
                raise ValueError("CSV must have tag,x,y columns (optional z)")
            cones = [
                _cone(row["tag"], [row["x"], row["y"], row.get("z") or 0.0], idx)
                for idx, row in enumerate(reader, 1)
            ]
    elif path.suffix.lower() == ".json":
        with path.open(encoding="utf-8") as stream:
            data = json.load(stream)
        if isinstance(data, dict) and data.get("units", "m") not in ("m", "meters", "metres"):
            raise ValueError("JSON coordinates must be in metres")
        if isinstance(data, dict) and all(key in data for key in ("x", "y", "color")):
            arrays = [data[key] for key in ("x", "y", "color")]
            if any(not isinstance(array, list) for array in arrays):
                raise ValueError("Parallel JSON x, y and color fields must all be lists")
            if len({len(array) for array in arrays}) != 1:
                raise ValueError("Parallel JSON x, y and color arrays have different lengths")
            cones = [_cone(color, [x, y], idx) for idx, (x, y, color)
                     in enumerate(zip(*arrays), 1)]
        else:
            cones = None
        if cones is None and isinstance(data, dict) and "cones" in data:
            data = data["cones"]
        if cones is not None:
            pass
        elif isinstance(data, list):
            cones = []
            for idx, record in enumerate(data, 1):
                if not isinstance(record, dict):
                    raise ValueError(f"Cone {idx}: JSON array items must be objects")
                cones.append(_cone(record.get("tag", record.get("color")), record, idx))
        elif isinstance(data, dict):
            cones = []
            for color, keys in (("blue", ("blue", "blue_cones", "left_cones")),
                                ("yellow", ("yellow", "yellow_cones", "right_cones")),
                                ("orange_big", ("orange_big", "orange_big_cones")),
                                ("orange", ("orange", "orange_cones")),
                                ("unknown", ("unknown", "unknown_cones"))):
                for key in keys:
                    if key in data:
                        if not isinstance(data[key], list):
                            raise ValueError(f"{key} must be a list of coordinates")
                        for record in data[key]:
                            cones.append(_cone(color, record, len(cones) + 1))
                        break
        else:
            raise ValueError("JSON must be a cone array or an object containing cones/blue/yellow")
    else:
        raise ValueError("Track file must end in .csv or .json")
    if not cones:
        raise ValueError("No cones found. Expected CSV tag,x,y or JSON cones / x,y,color arrays")
    if len(cones) > max_cones:
        raise ValueError(f"{len(cones)} cones exceeds --max-cones {max_cones}")
    span_x = max(c.x for c in cones) - min(c.x for c in cones)
    span_y = max(c.y for c in cones) - min(c.y for c in cones)
    if max(span_x, span_y) > 1000:
        raise ValueError("Track exceeds 1000 m span; check CSV units (expected metres)")
    return cones


@dataclass(frozen=True)
class Placement:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    mirror_y: bool = False
    forward: float = 0.0
    fixed_z: float | None = None
    scale: float = 1.0

    def transform(self, cone):
        y = self.scale * (-cone.y if self.mirror_y else cone.y)
        x = self.scale * cone.x + self.forward
        angle = math.radians(self.yaw)
        return replace(cone, x=self.x + math.cos(angle) * x - math.sin(angle) * y,
                       y=self.y + math.sin(angle) * x + math.cos(angle) * y,
                       z=self.fixed_z if self.fixed_z is not None else 0.0)


def start_gate(cones):
    blue = [cone for cone in cones if cone.color == "blue"]
    yellow = [cone for cone in cones if cone.color == "yellow"]
    if min(len(blue), len(yellow)) < 2:
        raise ValueError("An automatic start needs two ordered cones on each side.")
    left, right = blue[0], yellow[0]
    dx, dy = right.x - left.x, right.y - left.y
    width = math.hypot(dx, dy)
    if not 2.7 <= width <= 15:
        raise ValueError("The first blue and yellow cones do not form a valid starting pair.")
    forward = (-dy, dx)
    for side in (blue, yellow):
        direction = (side[1].x - side[0].x, side[1].y - side[0].y)
        if sum(a * b for a, b in zip(forward, direction)) <= 0:
            raise ValueError("Check Mirror Y and the order of the blue and yellow cones.")
    return (left.x + dx / 2, left.y + dy / 2, math.atan2(*reversed(forward)), width)


def is_closed_circuit(cones):
    """Recognize ordered boundaries whose ends rejoin at ordinary cone spacing."""
    for color in ("blue", "yellow"):
        boundary = [(cone.x, cone.y) for cone in cones if cone.color == color]
        if len(boundary) < 4:
            return False
        spacing = median(math.dist(first, second) for first, second in zip(boundary, boundary[1:]))
        if spacing <= 0. or math.dist(boundary[0], boundary[-1]) > 2. * spacing:
            return False
    return True


def fit_placement(cones, placement, bounds):
    xmin, xmax, ymin, ymax = bounds
    oriented = [replace(placement, x=0, y=0).transform(cone) for cone in cones]
    centering = lambda low, high, values: (low + high - min(values) - max(values)) / 2
    fitted = replace(placement, x=centering(xmin, xmax, [c.x for c in oriented]),
                     y=centering(ymin, ymax, [c.y for c in oriented]))
    place_track(cones, fitted, bounds)
    return fitted


def unsupported_cones(placed, bounds):
    xmin, xmax, ymin, ymax = bounds
    return {index for index, cone in enumerate(placed)
            if not (xmin + .25 < cone.x < xmax - .25 and ymin + .25 < cone.y < ymax - .25)
            or abs(cone.z) > .05}


def place_track(cones, placement, bounds):
    values = (placement.x, placement.y, placement.yaw, placement.forward, placement.fixed_z or 0., placement.scale)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Placement values must be finite.")
    if not .1 <= placement.scale <= 8:
        raise ValueError("Track scale must be between 0.1× and 8×.")
    placed = [placement.transform(cone) for cone in cones]
    if unsupported_cones(placed, bounds):
        raise ValueError("One or more cones are off the asphalt or above its surface. Find ground-supported placement or edit the origin.")
    return placed


def cone_dimensions(big):
    return (.1425, .505) if big else (.114, .325)


def cone_sdf(name, cone):
    big = cone.color == "orange_big"
    mass = 1.05 if big else .45
    radius, height = cone_dimensions(big)
    contact_radius = radius / 2
    mesh = cone_mesh(cone.color)
    if mesh:
        visuals = f"""<visual name="cone"><geometry><mesh>
          <uri>{escape(str(mesh))}</uri>
        </mesh></geometry></visual>"""
    else:
        visuals = f"""<visual name="cone"><pose>0 0 {height / 2} 0 0 0</pose>
          <geometry><cone><radius>{radius}</radius><length>{height}</length></cone></geometry>
          <material><diffuse>.55 .55 .55 1</diffuse><ambient>.55 .55 .55 1</ambient></material></visual>
        <visual name="base"><pose>0 0 .01 0 0 0</pose>
          <geometry><box><size>{radius*2} {radius*2} .02</size></box></geometry>
          <material><diffuse>.06 .06 .06 1</diffuse></material></visual>"""
    return f"""<sdf version="1.10"><model name="{name}">
      <pose>{cone.x} {cone.y} {cone.z + .002} 0 0 0</pose>
      <link name="body">
        <inertial><pose>0 0 {height / 4} 0 0 0</pose><mass>{mass}</mass>
          <inertia><ixx>{mass * (radius**2 + height**2) * .15}</ixx>
          <iyy>{mass * (radius**2 + height**2) * .15}</iyy><izz>{mass * radius**2 * .3}</izz></inertia>
        </inertial>
        <!-- A low sphere keeps ground contact cheap and clears the underside of the car. -->
        <collision name="cone_base"><pose>0 0 {contact_radius} 0 0 0</pose>
          <geometry><sphere><radius>{contact_radius}</radius></sphere></geometry></collision>
        {visuals}
      </link></model></sdf>"""


def recommended_mirror(path, cones):
    """Recognize explicit frame metadata, then infer using an ordered start gate."""
    if path.suffix.lower() == ".json":
        metadata = json.loads(path.read_text())
        if isinstance(metadata, dict):
            frame = str(metadata.get("coordinate_system", "")).lower()
            if "y_right" in frame:
                return True
            if "y_left" in frame:
                return False
    try:
        start_gate(cones)
        return False
    except ValueError:
        try:
            start_gate([replace(cone, y=-cone.y) for cone in cones])
            return True
        except ValueError:
            return False
