"""Isolated candidate configuration and evidence for MCP-driven MPC searches."""
import json
import math
import copy
import fcntl
import os
import random
import shutil
import time
from statistics import mean
from uuid import uuid4

import mpc_tuning as tuning

UNUSED = {"weight_state", "weight_control", "weight_slack"}
OBJECTIVES = {"min_lap_time": "lap_time_s", "min_rms_error": "centerline_rms_error_m",
              "max_progress": "progress_m", "min_solver_time": "solve_mean_ms"}


class CandidateRejected(RuntimeError):
    """A bad controller candidate, rather than a simulator infrastructure failure."""


def mpc_config():
    default = tuning.read_json(tuning.default_path())
    root = tuning.settings_root()
    presets = []
    for path in sorted((root / "named").glob("*.json")):
        try:
            tuning.check_record(default, tuning.read_json(path))
            presets.append(path.stem)
        except (OSError, ValueError):
            continue
    staged = root / "next-run.json"
    return {"controller": tuning.CONTROLLER, "default_digest": tuning.digest(default),
            "defaults": tuning.weights(default), "fields": tuning.FIELDS,
            "unused": sorted(UNUSED),
            "positive": sorted(tuning.POSITIVE), "max_values": tuning.MAX_VALUES,
            "other_maximum": 1e8, "velocity_bound_mps": 18,
            "staged": tuning.check_record(default, tuning.read_json(staged)) if staged.exists() else None,
            "presets": presets, "activation": "restart_only"}


def save_mpc_preset(name, weights, expected_default_digest):
    default = tuning.read_json(tuning.default_path())
    if tuning.digest(default) != expected_default_digest:
        raise ValueError("Bundled defaults changed; refresh mpc_config.")
    root = tuning.settings_root()
    path = tuning.preset_path(root, name)
    record = tuning.record(default, weights, name)
    temporary = path.with_name("." + uuid4().hex + ".json")
    try:
        tuning.atomic_json(temporary, record)
        try:
            os.link(temporary, path)
        except FileExistsError:
            raise ValueError("Choose a new preset name; existing presets are preserved.") from None
    finally:
        temporary.unlink(missing_ok=True)
    return {"name": name, "path": str(path), "staged": False,
            "revision": tuning.digest(dict(default, **tuning.validate(weights)))}


def summarize_telemetry(rows, candidate):
    if not rows:
        raise RuntimeError("No MPC tuning telemetry was recorded.")
    revisions = {row.get("revision") for row in rows}
    pids = {row.get("pid") for row in rows}
    if revisions != {candidate["revision"]} or len(pids) != 1 or None in pids:
        raise RuntimeError("MPC telemetry did not identify exactly one candidate revision and process.")
    if any(row.get("controller") != tuning.CONTROLLER or
           tuning.digest(row.get("cost")) != candidate["revision"] for row in rows):
        raise RuntimeError("MPC telemetry cost does not match the candidate snapshot.")
    attempts = [row for row in rows if row.get("status") not in ("manual", "waiting_reference")]
    solved = [row for row in attempts if row.get("status") == "solved" and row.get("solver_status") == 0]
    if not solved:
        if attempts:
            raise CandidateRejected("MPC recorded solver attempts but no successful solves.")
        raise RuntimeError("MPC never received an autonomous reference.")
    times = [row["solve_ms"] for row in solved if isinstance(row.get("solve_ms"), (int, float))
             and math.isfinite(row["solve_ms"])]
    if not times:
        raise RuntimeError("MPC recorded no finite solver timing.")
    return {"mpc_revision": candidate["revision"], "mpc_pid": next(iter(pids)),
            "mpc_weights": candidate["weights"], "solver_attempts": len(attempts),
            "solver_successes": len(solved), "solver_failures": len(attempts) - len(solved),
            "solve_mean_ms": mean(times), "solve_max_ms": max(times)}


def evaluate_bag(bag, candidate):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from std_msgs.msg import String
    topic = "/mpc/tuning_state"
    if not bag["topics"].get(topic):
        raise RuntimeError("Missing MPC telemetry.")
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag["path"], storage_id="sqlite3"), ConverterOptions("cdr", "cdr"))
    reader.set_filter(StorageFilter(topics=[topic]))
    rows = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        rows.append(json.loads(deserialize_message(data, String).data))
    metrics = summarize_telemetry(rows, candidate)
    if not bag["topics"].get("/drive"):
        raise RuntimeError("MPC solved but no accepted drive messages were recorded.")
    return metrics


def candidates(default, base, search_values, max_trials, seed):
    """Deterministically sample distinct points of the user-supplied discrete grid."""
    if not search_values or set(search_values) - (set(tuning.FIELDS) - UNUSED):
        raise ValueError("Search only effective MPC fields; legacy global weights are unused.")
    if not 1 <= max_trials <= 200:
        raise ValueError("Choose 1–200 candidate trials.")
    base = tuning.validate({**tuning.weights(default), **(base or {})})
    keys = sorted(search_values)
    choices = []
    for key in keys:
        values = search_values[key]
        if not isinstance(values, list) or not 1 <= len(values) <= 20:
            raise ValueError("Provide 1–20 explicit values per searched field.")
        for value in values:
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("Candidate values must be finite numbers.")
            if key == "ref_velocity" and not 0 <= value <= 18:
                raise ValueError("Search reference speeds only within the bundled 18 m/s bound.")
            if value < 0 or value > tuning.MAX_VALUES.get(key, 1e8) or key in tuning.POSITIVE and value <= 0:
                raise ValueError(f"Out-of-range search value for {key}: {value}")
        choices.append(sorted(set(values)))
    count = math.prod(map(len, choices))
    maximum = dict(base, **{key: max(options) for key, options in zip(keys, choices)})
    tuning.validate(maximum)
    indices = random.Random(seed).sample(range(count), min(max_trials, count))
    result = []
    for index in indices:
        values = dict(base)
        for key, options in zip(keys, choices):
            index, offset = divmod(index, len(options))
            values[key] = options[offset]
        result.append(tuning.validate(values))
    return result, count


def score_trial(metrics, constraints, objective):
    if (metrics["collision_messages"] > 0 or
            constraints["require_lap"] and not metrics["lap_completed"] or
            metrics["progress_m"] < constraints["min_progress_m"] or
            metrics["centerline_rms_error_m"] > constraints["max_rms_error_m"] or
            metrics["solver_attempts"] <= 0 or
            metrics["solver_failures"] / metrics["solver_attempts"] > constraints["max_solver_failure_fraction"]):
        return None
    value = metrics[OBJECTIVES[objective]]
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return -value if objective == "max_progress" else value


def start_mpc_search(search_values, max_trials, max_wall_time_s, objective,
                     min_progress_m, max_rms_error_m, max_solver_failure_fraction=.05,
                     require_lap=True, seed=0, base_weights=None, repeats=1,
                     duration_s=120, map_id="flat-asphalt", profile=None,
                     modules=None, planner_topic=None, origin=None, track_ids=None,
                     courses=None, preset_name=None):
    """Queue a finite, cancellable search; the worker never applies the winner."""
    from runner import scenario_spec, start_job
    if bool(track_ids) == bool(courses):
        raise ValueError("Choose track_ids for one map or courses for explicit map/track pairs.")
    if courses:
        if not 1 <= len(courses) <= 10 or any(not c.get("map_id") or not c.get("track_id") for c in courses):
            raise ValueError("Choose 1–10 explicit map/track pairs.")
        if len({(c["map_id"], c["track_id"], tuple(c.get("origin") or [])) for c in courses}) != len(courses):
            raise ValueError("Duplicate map/track placements; use repeats instead.")
    else:
        if not 1 <= len(track_ids) <= 5 or len(set(track_ids)) != len(track_ids):
            raise ValueError("Choose 1–5 distinct generated tracks.")
        courses = [{"track_id": track_id, "map_id": map_id, "origin": origin} for track_id in track_ids]
    if preset_name is not None:
        path = tuning.preset_path(tuning.settings_root(), preset_name)
        if path.exists():
            raise ValueError("Choose a new preset name.")
    if objective not in OBJECTIVES or objective == "min_lap_time" and not require_lap:
        raise ValueError("Lap-time optimization requires completed laps.")
    if min_progress_m <= 0 or max_rms_error_m <= 0:
        raise ValueError("Require positive progress and tracking limits.")
    if not 60 <= max_wall_time_s <= 43200 or not 1 <= repeats <= 3:
        raise ValueError("Choose a bounded wall-time budget and 1–3 repeats.")
    if not 0 <= max_solver_failure_fraction <= 1:
        raise ValueError("Solver failure fraction must be between zero and one.")
    default = tuning.read_json(tuning.default_path())
    values, grid_size = candidates(default, base_weights, search_values, max_trials, seed)
    if len(values) * len(courses) * repeats > 500:
        raise ValueError("Limit the campaign to at most 500 simulator runs.")
    scenarios = [scenario_spec(course["track_id"], map_id=course["map_id"], profile=profile, duration_s=duration_s,
                               driver="team_mpc", modules=modules, planner_topic=planner_topic,
                               mpc_weights=values[0], origin=course.get("origin"), bag="mpc") for course in courses]
    if any(s["plan"]["mpc"]["default_digest"] != tuning.digest(default) for s in scenarios):
        raise RuntimeError("MPC defaults changed while preparing the campaign.")
    return start_job({"kind": "mpc_search", "scenarios": scenarios, "candidates": values,
                      "grid_size": grid_size, "seed": seed, "max_wall_time_s": max_wall_time_s,
                      "repeats": repeats, "objective": objective, "preset_name": preset_name,
                      "constraints": {"require_lap": require_lap, "min_progress_m": min_progress_m,
                                      "max_rms_error_m": max_rms_error_m,
                                      "max_solver_failure_fraction": max_solver_failure_fraction}})


class Deadline:
    def __init__(self, stop, seconds):
        self.stop, self.deadline = stop, time.monotonic() + seconds

    def is_set(self):
        return self.stop.is_set() or time.monotonic() >= self.deadline

    def wait(self, seconds):
        return self.stop.wait(max(0, min(seconds, self.deadline - time.monotonic()))) or self.is_set()


def search_worker(directory, spec, stop, status):
    from runner import OUTPUT, run_scenario_worker
    from track_tools import json_write
    deadline = Deadline(stop, spec["max_wall_time_s"])
    trials = directory / "trials"
    trials.mkdir()
    results = []
    ranking = []
    total = len(spec["candidates"]) * len(spec["scenarios"]) * spec["repeats"]
    completed = 0
    reason = "candidate_limit"
    def persist():
        ranking.sort(key=lambda row: row["score"])
        json_write(directory / "leaderboard.json", {"objective": spec["objective"],
                   "constraints": spec["constraints"], "results": results, "ranking": ranking})

    with (OUTPUT / "scenario.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        for index, values in enumerate(spec["candidates"]):
            if deadline.is_set():
                reason = "cancelled" if stop.is_set() else "wall_time_budget"
                break
            default = tuning.read_json(tuning.default_path())
            candidate = {"weights": values, "default_digest": tuning.digest(default),
                         "revision": tuning.digest(dict(default, **values))}
            scores, run_ids = [], []
            eligible = True
            for scenario in spec["scenarios"]:
                for repeat in range(spec["repeats"]):
                    if deadline.is_set():
                        reason = "cancelled" if stop.is_set() else "wall_time_budget"
                        eligible = False
                        break
                    if shutil.disk_usage(directory).free < 2 * 1024**3:
                        raise RuntimeError("MPC search stopped: less than 2 GiB free for run artifacts.")
                    if scenario["plan"]["mpc"]["default_digest"] != candidate["default_digest"]:
                        raise RuntimeError("Bundled MPC defaults changed after submission.")
                    trial = copy.deepcopy(scenario)
                    trial["plan"]["mpc"].update(candidate)
                    run_id = uuid4().hex
                    run_ids.append(run_id)
                    folder = trials / run_id
                    folder.mkdir()
                    json_write(folder / "job.json", trial)
                    report = {"candidate": index, "run_id": run_id, "repeat": repeat,
                              "track_id": trial["track_id"], "map_id": trial.get("map_id"),
                              "revision": candidate["revision"]}
                    def trial_status(state, **details):
                        report.update(state=state, **details)
                        json_write(folder / "report.json", report)
                        status("running", trials_completed=completed, total_trials=total,
                               current_trial=run_id, candidate_index=index, best=ranking[0] if ranking else None,
                               leaderboard=str(directory / "leaderboard.json"))
                    try:
                        trial_status("starting")
                        outcome = run_scenario_worker(folder, trial, deadline, trial_status, lock_owned=True)
                        if deadline.is_set():
                            trial_status("cancelled")
                            score = None
                        else:
                            score = score_trial(outcome["metrics"], spec["constraints"], spec["objective"])
                            trial_status("complete", **outcome, score=score)
                    except CandidateRejected as error:
                        score = None
                        trial_status("rejected", error=str(error))
                    except Exception as error:
                        score = None
                        trial_status("cancelled" if deadline.is_set() else "failed", error=str(error))
                        results.append(dict(report, directory=str(folder)))
                        persist()
                        if deadline.is_set():
                            reason = "cancelled" if stop.is_set() else "wall_time_budget"
                            eligible = False
                            break
                        raise
                    results.append(dict(report, directory=str(folder)))
                    completed += 1
                    if score is None:
                        eligible = False
                    else:
                        scores.append(score)
                    persist()
                if deadline.is_set():
                    reason = "cancelled" if stop.is_set() else "wall_time_budget"
                    break
            if eligible and len(scores) == len(spec["scenarios"]) * spec["repeats"]:
                ranking.append({"candidate": index, "revision": candidate["revision"],
                                "weights": values, "score": mean(scores), "run_ids": run_ids})
            persist()
            status("running", trials_completed=completed, total_trials=total,
                   best=ranking[0] if ranking else None, leaderboard=str(directory / "leaderboard.json"))
    persist()
    preset = None
    preset_error = None
    if ranking and not stop.is_set():
        name = spec.get("preset_name") or ("MPC Search " + directory.name[:12])
        try:
            preset = save_mpc_preset(name, ranking[0]["weights"],
                                     spec["scenarios"][0]["plan"]["mpc"]["default_digest"])
        except (OSError, ValueError) as error:
            preset_error = str(error)
    json_write(directory / "winner.json", {"best": ranking[0] if ranking else None,
               "preset": preset, "preset_error": preset_error, "activated": False})
    return {"search_stop_reason": reason, "trials_completed": completed, "total_trials": total,
            "best": ranking[0] if ranking else None, "top_candidates": ranking[:10],
            "leaderboard": str(directory / "leaderboard.json"), "winner": str(directory / "winner.json"),
            "preset": preset, "preset_error": preset_error, "activated": False}
