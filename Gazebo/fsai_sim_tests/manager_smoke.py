"""Harmonic acceptance run in an isolated ROS domain and Gazebo partition."""
import argparse
import json
import math
from pathlib import Path
from tempfile import mkdtemp
import time
from threading import RLock
from types import SimpleNamespace

from asurt_gazebo.bridge import Bridge

from asurt_gazebo.session import Session
from asurt_gazebo.tracks import Cone, Placement, load_cones, start_gate


def until(condition, delay=15):
    deadline = time.monotonic() + delay
    while time.monotonic() < deadline:
        result = condition()
        if result:
            return result
        time.sleep(.04)
    raise TimeoutError("Expected simulator evidence was not observed.")


def physics(session):
    bridge = session.bridge
    session.place_car((-110, 0, 0))
    bridge.release(False)
    origin = bridge.odom.pose.pose.position.x
    start = bridge.last_sim_ns

    def accelerate():
        bridge.manual_input(1., 0., 0.)
        return bridge.odom.pose.pose.position.x - origin >= 75

    until(accelerate, 35)
    point = bridge.odom.pose.pose.position
    speed = bridge.speed()
    elapsed = (bridge.last_sim_ns - start) * 1.e-9
    brake_origin = point.x

    def brake():
        bridge.manual_input(0., 1., 0.)
        return bridge.stationary()

    until(brake, 15)
    stop = bridge.odom.pose.pose.position.x
    bridge.hold()
    assert speed > 5, f"75 m crossing was only {speed:.2f} m/s"
    assert .05 < stop - brake_origin < 60, f"Unexpected stopping distance {stop - brake_origin:.2f} m"

    session.place_car((-80, 0, 0))
    bridge.release(False)

    def turn():
        bridge.manual_input(.30, 0., .25)
        pose = bridge.odom.pose.pose
        return pose.position.y > .4 and pose.orientation.z > .08

    until(turn, 15)
    steering_response = bridge.odom.pose.pose.position.y
    until(bridge.stationary, 15)  # Stop issuing keyboard commands, exercise the dead-man timeout.
    bridge.hold()
    return {"75_m_time_s": elapsed, "75_m_speed_kmh": speed*3.6,
            "brake_from_kmh": speed*3.6, "brake_distance_m": stop - brake_origin,
            "left_turn_displacement_m": steering_response, "keyboard_deadman_stopped": True}


def lap_count():
    counter = SimpleNamespace(lock=RLock())
    Bridge.set_gate(counter, (0., 0., 0., 3.5))
    circuit = [(0., 0.), (.4, 0.), (12., 0.), (12., 12.), (-12., 12.), (-12., 0.), (.4, 0.)]
    outside = [(12., 0.), (12., 12.), (-12., 12.), (-12., 4.), (.4, 4.)]
    for step, (x, y) in enumerate(circuit + outside, 1):
        counter.last_sim_ns = step * 10**9
        Bridge.observe_lap(counter, SimpleNamespace(x=x, y=y))
        if step < len(circuit):
            assert counter.laps == 0
        else:
            assert counter.laps == 1 and counter.last_lap_s == 5.
    return counter.laps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("track", type=Path)
    parser.add_argument("--domain", type=int, default=176)
    args = parser.parse_args()
    folder = Path(mkdtemp(prefix="asurt-gazebo-acceptance-"))
    print(folder, flush=True)
    session = Session(args.domain, folder / "settings", folder / "runs")
    results = {"lap_counter_from_start_line": lap_count()}
    try:
        session.track_boot("empty", "testing61", True, None)
        results["physics"] = physics(session)
        print(results["physics"], flush=True)
        session.weather("Heavy rain")
        wet = until(lambda: (state if (state := session.weather_state())["wetness"] > .15 else None), 25)
        assert 0.65 < wet["applied_grip"] < .98
        assert session.transport.contact_samples > 0
        results["wet_grip"] = wet["applied_grip"]
        results["road_wetness"] = wet["wetness"]
        results["tire_contact_samples"] = session.transport.contact_samples
        session.weather("Clear")
        drying = until(lambda: (state if 0. < (state := session.weather_state())["wetness"] < wet["wetness"] else None))
        assert not drying["rain"]
        results["drying_wetness"] = drying["wetness"]
        track = load_cones(args.track)
        session.spawn_track(track, Placement(55, 12, mirror_y=True))
        session.place_car()
        assert session.bridge.gate == start_gate(session.course)
        assert len(session.transport.models() & session.owned_cones) == len(track)
        for name in ("fake_map", "skidpad_ransac", "team_mpc", "inertial"):
            session.toggle(name)
        session.select("skidpad_ransac")
        until(session.bridge.path_ready)
        until(lambda: session.bridge.count_publishers("/mpc/tuning_state") == 1)
        topics = ("/clock", "/odom", "/drive", "/map/global_cones", "/imu",
                  "/planning/skidpad_ransac/path", "/mpc/tuning_state")
        until(lambda: all(session.bridge.count_publishers(topic) == 1 for topic in topics))
        results["live_imported_cones"] = len(track)
        results["single_ros_publishers"] = list(topics)
        # Readiness and release must observe the same odometry sample.
        def release_when_stationary():
            with session.bridge.lock:
                if not session.bridge.stationary():
                    return False
                session.bridge.release(True)
                return True

        until(release_when_stationary)
        until(lambda: session.bridge.speed() > .20, delay=12)
        results["autonomous_speed_mps"] = session.bridge.speed()
        session.bridge.manual_input(0., 1., 0.)
        assert session.bridge.braked and not session.bridge.autonomous
        until(session.bridge.stationary)
        results["manual_takeover_stopped"] = True
        session.start_bag()
        time.sleep(2.)
        session.stop_bag()
        assert list(session.run.glob("bag-*/metadata.yaml"))
        results["bag_finalized"] = True
        session.toggle("team_mpc")
        assert "team_mpc" not in session.processes
        assert session.bridge.braked
        session.clear_track()
        assert not {name for name in session.transport.models() if name.startswith("asurt_track_")}
        results["live_clear_preserved_world"] = "ground_plane" in session.transport.models()

        session.toggle("skidpad_ransac")
        session.toggle("planning_acceleration")
        session.toggle("team_mpc")
        session.select("")
        preference = (session.config / "modules.json").read_bytes()
        circuit = [Cone(color, radius * math.sin(angle), 24. - radius * math.cos(angle))
                   for color, radius in (("blue", 22.25), ("yellow", 25.75))
                   for angle in (math.tau * index / 32 for index in range(32))]
        session.spawn_track(circuit, Placement(-80., -40.))
        expected_gate = start_gate(session.course)
        assert session.bridge.gate == expected_gate
        session.place_car(start_offset=0.)
        assert session.bridge.gate == expected_gate
        assert session.bridge.planner_topic == "/planning/classical/path"
        assert "planning_acceleration" not in session.processes
        assert session.bridge.braked
        until(lambda: session.bridge.path_ready() and not session.bridge.controller_problem())
        until(release_when_stationary)
        results["circuit_autonomous_speed_mps"] = until(lambda: speed if (speed := session.bridge.speed()) > 1. else None)
        session.clear_track()
        assert session.bridge.planner_topic == "/planning/acceleration/path"
        assert (session.config / "modules.json").read_bytes() == preference
        for name in ("skidpad", "acceleration"):
            session.stop()
            session.enabled.clear()
            session.track_boot(name, "testing61", True, None)
            results[name] = {"scene_models": len(session.transport.models()),
                             "authored_cones": len(session.bridge.cones)}
        print(json.dumps(results, indent=2), flush=True)
    finally:
        (folder / "results.json").write_text(json.dumps(results, indent=2) + "\n")
        session.close()


if __name__ == "__main__":
    main()
