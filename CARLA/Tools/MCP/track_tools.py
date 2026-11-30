"""Headless course generation and rulebook resources for ASURT MCP."""

from dataclasses import asdict, replace
from hashlib import sha256
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from uuid import uuid4

from competition_rules import (CIRCUITS, CONES, FS_AI, FSUK, RULEBOOKS, apply_limits, boundary_cones,
                               check_profiles, course_checks, timing_gate)

DEFAULT_RULES = "asurt://rules/trackdraw"
COMPETITION_RULES = "asurt://rules/fs-ai-2027"
DOCUMENT_TYPES = {".pdf", ".md", ".txt", ".yaml", ".yml", ".json"}


def json_write(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def read_document(directory, name, page_start=1, page_end=None):
    if name != Path(name).name or Path(name).suffix.lower() not in DOCUMENT_TYPES:
        raise ValueError("Choose a file listed by list_rulebooks.")
    path = directory / name
    if path.is_symlink() or not path.is_file():
        raise ValueError("Rulebook is missing from the workspace Rulebooks folder.")
    if path.suffix.lower() == ".pdf":
        command = shutil.which("pdftotext")
        if command is None:
            raise RuntimeError("PDF text extraction requires poppler-utils in Ubuntu or WSL.")
        page_end = page_end or page_start + 4
        if not 1 <= page_start <= page_end or page_end - page_start > 9:
            raise ValueError("Select up to ten consecutive PDF pages.")
        result = subprocess.run([command, "-f", str(page_start), "-l", str(page_end), "-layout", path, "-"],
                                check=True, capture_output=True, text=True, timeout=15)
        body = result.stdout
    else:
        with path.open(encoding="utf-8") as stream:
            body = stream.read(50001)
    return {"file": name, "pages": [page_start, page_end] if path.suffix.lower() == ".pdf" else None,
            "text": body[:50000], "truncated": len(body) > 50000}


class TrackTools:
    def __init__(self, trackdraw, rulebooks, outputs, *, bundled=None):
        self.trackdraw, self.rulebooks, self.outputs = trackdraw, rulebooks, outputs
        self.bundled = bundled if bundled is not None else rulebooks
        self.defaults = trackdraw / "config/validation_rules.yaml"

    def list_rulebooks(self):
        documents = (sorted(path.name for path in self.rulebooks.iterdir()
                            if path.is_file() and not path.is_symlink() and path.suffix.lower() in DOCUMENT_TYPES)
                     if self.rulebooks.is_dir() else [])
        bundled = [name for name in RULEBOOKS if (self.bundled / name).is_file()]
        return {"trackdraw_defaults": DEFAULT_RULES, "competition_rules": COMPETITION_RULES,
                "folder": str(self.rulebooks), "files": sorted(set(documents) | set(bundled)), "bundled": bundled}

    def read_rulebook(self, name, page_start=1, page_end=None):
        directory = self.bundled if name in self.list_rulebooks()["bundled"] else self.rulebooks
        return read_document(directory, name, page_start, page_end)

    def generate_track(self, seed=7, area_m=100, width_m=3.15, spacing_m=3.5, expectation="pass",
                       width_profile=None, spacing_profile=None, control_points_m=None,
                       rulebook=None, thresholds=None, event="trackdrive"):
        if expectation == "fail":
            raise ValueError("MCP exports compliant courses only. Set width, cone spacing or the layout near the rule limits for an edge case.")
        if event not in CIRCUITS:
            raise ValueError("Choose Trackdrive or Sprint for closed-circuit generation.")
        source_path = str(self.trackdraw / "src")
        if source_path not in sys.path:
            sys.path.insert(0, source_path)
        from parameter_function import ParameterFunction
        from trackdraw.exporter import export_track_csv, export_track_json, transform_points_to_export_frame
        from trackdraw.generator import generate_control_points
        from trackdraw.geometry import build_track_geometry
        from trackdraw.models import BackgroundSpec, GeneratorSettings, ProjectState
        from trackdraw.project_io import save_project
        from trackdraw.validation import build_default_rules, make_issue, validate_track
        from shapely.geometry import Point, Polygon

        rules = build_default_rules()
        apply_limits(rules, event, thresholds or {})
        documents = self.list_rulebooks()
        if set(documents["bundled"]) != set(RULEBOOKS):
            raise RuntimeError("The bundled FS-AI rulebooks are incomplete. Run the ASURT installer.")
        _, _, layout, length_clause = CIRCUITS[event]
        sources = [
            {"name": name, "sha256": sha256((self.bundled / name).read_bytes()).hexdigest(), "clauses": clauses}
            for name, clauses in ((FS_AI, [f"{layout}.1"]), (FSUK, [length_clause]), (CONES, ["DE6.3.1"]))
        ]
        source = sources[0]
        if rulebook:
            if rulebook not in documents["files"]:
                raise ValueError("Choose a rulebook listed in the workspace Rulebooks folder.")
            directory = self.bundled if rulebook in documents["bundled"] else self.rulebooks
            with (directory / rulebook).open("rb") as stream:
                source = {"name": rulebook, "sha256": sha256_stream(stream)}
        if thresholds and not rulebook:
            raise ValueError("Name the rulebook that supplies your threshold overrides.")

        scale = 10.0
        size = area_m * scale
        area = [(0., 0.), (size, 0.), (size, size), (0., size)]
        width = ParameterFunction(width_m)
        spacing = ParameterFunction(spacing_m)
        for function, profile in ((width, width_profile), (spacing, spacing_profile)):
            if profile:
                if sorted(set(row[0] for row in profile)) != [row[0] for row in profile]:
                    raise ValueError("Profile positions must be unique and increasing.")
                function.set_control_points(profile)
        check_profiles(width, spacing, rules)
        settings = GeneratorSettings(seed=seed, min_clearance_m=rules["min_clearance"].threshold,
                                     attempts=10, timeout_s=2)
        # The design preview currently samples from the centreline. Enforce the
        # official gap on both final boundaries after sampling their own lengths.
        preview_rules = dict(rules, max_cone_spacing=replace(rules["max_cone_spacing"], enabled=False))
        checked = None
        for attempt in range(1 if control_points_m else 5):
            if control_points_m:
                points = [(x * scale, y * scale) for x, y in control_points_m]
            else:
                settings.seed = (seed + attempt) % 2**32
                proposal = generate_control_points(area, scale, width, spacing, 180, preview_rules, settings)
                points = proposal.control_points
                if not points:
                    continue
            geometry = build_track_geometry(points, scale, 720, width, spacing)
            if not geometry.has_track:
                continue
            geometry.left_cones = boundary_cones(geometry.left_boundary, scale, spacing)
            geometry.right_cones = boundary_cones(geometry.right_boundary, scale, spacing)
            if min(len(geometry.left_cones), len(geometry.right_cones)) < 2:
                continue
            checked = validate_track(area, geometry, scale, rules)
            course_checks(geometry, width, event, checked)
            orange_big = timing_gate(geometry, scale)
            polygon = Polygon(area)
            if not all(polygon.covers(Point(marker)) for marker in orange_big):
                checked.issues.append(make_issue("timing_gate", "error", "Timing gate leaves the area",
                                                 "The big orange timing cones must fit in the chosen area."))
            if checked.is_valid:
                break
        if checked is None:
            raise ValueError("The supplied layout did not produce a circuit with two cone boundaries.")
        findings = [asdict(item) for item in checked.issues]
        if not checked.is_valid:
            return {"matches_expectation": False, "trackdraw_pass": False, "event": event,
                    "findings": findings, "competition_sources": sources,
                    "metrics": {key: finite_metric(value) for key, value in checked.metrics.items()}}

        ident = uuid4().hex
        output = self.outputs / ident
        output.mkdir(parents=True)
        args = (geometry.centerline, geometry.left_cones, geometry.right_cones, scale)
        export_track_csv(str(output / "cones.csv"), *args, orange_big_cones=orange_big)
        export_track_json(str(output / "cones.json"), *args, orange_big_cones=orange_big)
        save_project(str(output / "trackdraw.yaml"), ProjectState(
            background=BackgroundSpec(kind="grid", px_per_m=scale, grid_width_px=int(size), grid_height_px=int(size)),
            allowed_area_points=area, control_points=points, generator_settings=settings, rules=rules,
            width_control_points=width.get_control_points(), cone_spacing_control_points=spacing.get_control_points(),
            left_cone_overrides=geometry.left_cones.tolist(), right_cone_overrides=geometry.right_cones.tolist(),
            orange_big_cone_overrides=[marker.tolist() for marker in orange_big],
        ))
        centerline = transform_points_to_export_frame(geometry.centerline, geometry.centerline, scale)
        json_write(output / "centerline.json", centerline)
        metadata = {"track_id": ident, "matches_expectation": True, "trackdraw_pass": checked.is_valid,
                    "event": event, "findings": findings, "seed": seed, "generation_seed": settings.seed,
                    "rule_source": source, "competition_sources": sources, "threshold_overrides": thresholds or {},
                    "metrics": {key: finite_metric(value) for key, value in checked.metrics.items()},
                    "artifacts": {name: str(output / filename) for name, filename in (
                        ("csv", "cones.csv"), ("json", "cones.json"), ("trackdraw", "trackdraw.yaml"),
                        ("centerline", "centerline.json"))}}
        json_write(output / "track.json", metadata)
        return metadata


def sha256_stream(stream):
    digest = sha256()
    for chunk in iter(lambda: stream.read(1024 * 1024), b""):
        digest.update(chunk)
    return digest.hexdigest()


def finite_metric(value):
    if isinstance(value, (int, float)):
        return value if math.isfinite(value) else None
    return value
