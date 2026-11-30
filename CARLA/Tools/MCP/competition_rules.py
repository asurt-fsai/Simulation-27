"""FS-AI 2027 checks for the closed circuits exported by MCP."""

from math import pi


FS_AI = "fs-ai-2027-rules.pdf"
FSUK = "fsuk-2027-rules---v1-0-supplementary.pdf"
CONES = "fs-ai-dynamic-events-setup-and-cones-specification.pdf"
MISSIONS = "Dynamic_Missions_Details.pdf"
RULEBOOKS = (FS_AI, FSUK, CONES, MISSIONS)
WIDTH = 3.0
CONE_GAP = 5.0
STRAIGHT = 80.0
TURN_DIAMETER = 50.0
HAIRPIN_OUTSIDE_DIAMETER = 9.0
CIRCUITS = {"trackdrive": (200.0, 500.0, "D8.1", "D8.1.2"),
            "sprint": (None, 1500.0, "D6.1", "D6.1.2")}
TOLERANCE = 1e-6


def apply_limits(rules, event, thresholds):
    lower, _, _, _ = CIRCUITS[event]
    for name, value in (("min_track_width", WIDTH), ("max_cone_spacing", CONE_GAP),
                        ("min_track_length", lower)):
        rule = rules[name]
        rule.enabled = value is not None
        rule.threshold = value
        rule.severity = "error"
    # D6.1 and D8.1 specify outside hairpin diameter. They do not specify a
    # minimum centreline radius or a minimum spacing between cones in corners.
    rules["min_centerline_radius"].enabled = False
    rules["min_cone_spacing"].enabled = False
    for name, detail in thresholds.items():
        if name not in rules or not name.startswith(("min_", "max_")):
            raise ValueError(f"Trackdraw has no numeric threshold for {name!r}.")
        rule = rules[name]
        value = detail["value_m"]
        if rule.enabled and rule.threshold is not None:
            direction = 1 if name.startswith("min_") else -1
            if direction * (value - rule.threshold) < 0:
                raise ValueError(f"{name} cannot be relaxed below the applicable checks. "
                                 f"The current limit is {rule.threshold:g} m.")
        rule.enabled, rule.threshold, rule.severity = True, value, "error"


def check_profiles(width, spacing, rules):
    for label, function, name, bounds in (
        ("Track width", width, "min_track_width", lambda value, limit: value >= limit),
        ("Cone spacing", spacing, "max_cone_spacing", lambda value, limit: value <= limit),
    ):
        limit = rules[name].threshold
        if any(not bounds(value, limit) for _, value in function.get_control_points()):
            relation = "at least" if name.startswith("min_") else "at most"
            raise ValueError(f"{label} must be {relation} {limit:g} m throughout the course.")
    if any(value <= 0 for _, value in spacing.get_control_points()):
        raise ValueError("Cone spacing must be positive.")


def boundary_cones(boundary, scale, spacing):
    """Sample each boundary by distance so the outside of a turn stays within the cap."""
    import numpy as np

    if not np.allclose(boundary[0], boundary[-1]):
        boundary = np.vstack((boundary, boundary[0]))
    lengths = np.insert(np.cumsum(np.linalg.norm(np.diff(boundary, axis=0), axis=1) / scale), 0, 0.0)
    total = float(lengths[-1])
    if total <= TOLERANCE:
        return boundary[:0]
    distances = [0.0]
    while distances[-1] < total:
        step = spacing.evaluate(distances[-1] / total)
        distances.append(distances[-1] + step)
    # Distribute the seam remainder over the whole loop instead of leaving
    # nearly coincident cones at the start.
    stations = np.asarray(distances[:-1]) * (total / distances[-1])
    return np.column_stack([np.interp(stations, lengths, axis) for axis in boundary.T])


def longest_span(mask, step):
    """Longest contiguous distance, including across the course seam."""
    import numpy as np

    if mask.all():
        return float(len(mask) * step)
    split = int(np.flatnonzero(~mask)[0])
    ordered = np.roll(mask, -split)
    changes = np.flatnonzero(np.diff(np.r_[False, ordered, False]))
    return float(np.max(changes[1::2] - changes[::2], initial=0) * step)


def oversized_constant_turn(curvature, step):
    # Use a 30-degree sweep within a 5% curvature band to distinguish a sustained
    # constant-radius turn from a transition in or out of a corner.
    count = len(curvature)
    for start, value in enumerate(curvature):
        if not 1e-4 < value < 2 / TURN_DIAMETER:
            continue
        swept = 0.0
        for offset in range(count):
            other = curvature[(start + offset) % count]
            if abs(other - value) > value * .05 or other >= 2 / TURN_DIAMETER:
                break
            swept += other * step
            if swept >= pi / 6:
                return float(2 / value)
    return None


def course_checks(geometry, width, event, checked):
    from trackdraw.validation import make_issue
    import numpy as np

    _, maximum, layout, length_clause = CIRCUITS[event]
    length = geometry.track_length_m
    curvature = np.asarray(geometry.curvature_values)
    step = length / len(curvature)
    straight = longest_span(curvature <= 1e-4, step)
    outside = np.divide(2., curvature, out=np.full_like(curvature, np.inf), where=curvature > 1e-4)
    outside += width.evaluate_array(geometry.curvature_progress)
    diameter = float(np.min(outside))
    oversized = oversized_constant_turn(curvature, step)
    checked.metrics.update(longest_straight_m=straight, min_outside_turn_diameter_m=diameter)
    if oversized is not None:
        checked.metrics["oversized_constant_turn_diameter_m"] = oversized

    def reject(rule, text, clause):
        checked.issues.append(make_issue(rule, "error", text, f"{text} ({clause})."))

    if length > maximum + TOLERANCE or (event == "sprint" and length >= maximum):
        reject("max_track_length", f"Circuit length {length:.2f} m exceeds the {maximum:g} m layout limit", length_clause)
    if straight > STRAIGHT + TOLERANCE:
        reject("max_straight_length", f"Straight of {straight:.2f} m exceeds {STRAIGHT:g} m", f"{layout}.1")
    if diameter + TOLERANCE < HAIRPIN_OUTSIDE_DIAMETER:
        reject("min_outside_turn_diameter", f"Outside turn diameter {diameter:.2f} m is below 9 m", f"{layout}.1")
    if oversized is not None:
        reject("max_constant_turn_diameter", f"Constant turn diameter about {oversized:.2f} m exceeds 50 m", f"{layout}.1")


def timing_gate(geometry, scale):
    """Mark the circuit timing line with big orange cones before and after it."""
    import numpy as np

    start = geometry.centerline[0]
    tangent = geometry.centerline[1] - geometry.centerline[-2]
    tangent = tangent / np.linalg.norm(tangent)
    markers = []
    for boundary in (geometry.left_boundary, geometry.right_boundary):
        offset = boundary[0] - start
        edge = boundary[0] + scale * .45 * offset / np.linalg.norm(offset)
        markers.extend(edge + scale * distance * tangent for distance in (-.75, .75))
    return markers
