"""Check steering, suspension travel and body-mounted sensors on flat asphalt."""

import argparse
from collections import deque
import json
import math
from pathlib import Path
from statistics import mean, pstdev
from tempfile import mkdtemp
import time

import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked

from asurt_gazebo.session import Session
from asurt_gazebo.ultra_puck import CALIBRATED_CLOUD


def horizon(image):
    pixels = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
    rgb = pixels[:, :3 * image.width].reshape(image.height, image.width, 3).astype(np.int16)
    sky = (rgb[:, :, 2] - rgb[:, :, 0] > 40) & (rgb[:, :, 1] - rgb[:, :, 0] > 35)
    columns = np.arange(image.width // 5, 4 * image.width // 5, 4)
    edge = (sky[:, columns] * np.arange(image.height)[:, None]).max(axis=0)
    visible = edge > 0
    if visible.sum() < len(columns) * .8:
        return None
    return np.polyfit(columns[visible] - image.width / 2, edge[visible], 1)


def ground_angles(cloud):
    xyz = np.ndarray((cloud.width, 3), dtype="<f4", buffer=cloud.data, strides=(cloud.point_step, 4))[::8]
    distance = np.linalg.norm(xyz[:, :2], axis=1)
    asphalt = xyz[(distance > 2.) & (distance < 10.)]
    if len(asphalt) < 50:
        return None
    ax, ay, _ = np.linalg.lstsq(np.column_stack((asphalt[:, :2], np.ones(len(asphalt)))),
                               asphalt[:, 2], rcond=None)[0]
    return -math.atan(ay), math.atan(ax)


def test_handling(session, sensors):
    session.track_boot("empty", "testing61", True, None, driving=sensors)
    bridge = session.bridge
    transport = session.transport
    session.place_car((-82., -20., 0.))

    frames = {name: deque(maxlen=256) for name in ("cockpit", "zed", "lidar")}

    def measure(callback, name):
        def receive(message):
            result = callback(message)
            stamp = message.header.stamp
            if result is not None:
                frames[name].append((stamp.sec + stamp.nsec * 1.e-9, result))
        return receive

    if sensors:
        transport.node.subscribe(Image, "/asurt/driving/cockpit", measure(horizon, "cockpit"))
        transport.node.subscribe(Image, "/zed/zed_node/left/image_rect_color", measure(horizon, "zed"))
        transport.node.subscribe(PointCloudPacked, CALIBRATED_CLOUD, measure(ground_angles, "lidar"))
        deadline = time.monotonic() + 15.
        while not all(frames.values()) and time.monotonic() < deadline:
            time.sleep(.03)
        assert all(frames.values()), f"Missing asphalt sensor data: {[name for name, queue in frames.items() if not queue]}"

    rest = transport.drive_report
    assert max(abs(q) for q in rest[15:19]) < .012, "Suspension is not near its loaded ride height"
    bridge.release(False)

    def clock():
        return bridge.last_sim_ns * 1.e-9

    def drive(seconds, throttle, brake=0., steer=0., speed_target=None):
        start = clock()
        end = start + seconds
        timeout = time.monotonic() + max(15., 3 * seconds)
        samples = []
        previous = None
        while clock() < end:
            if time.monotonic() > timeout:
                raise TimeoutError("Waiting for the Gazebo physics clock.")
            demand = throttle
            if speed_target is not None:
                demand = min(1., max(0., throttle + .65 * (speed_target - bridge.speed())))
            bridge.manual_input(demand, brake, steer)
            report = transport.drive_report
            if report is not previous:
                samples.append((clock(), report))
                previous = report
            time.sleep(.012)
        return start, end, samples

    measurement_start = clock()
    wall_start = time.monotonic()
    drive(6., 1.)
    steer = math.radians(9.)
    turn_start, turn_end, turn = drive(1.8, .5, steer=steer)
    steady = [report for stamp, report in turn if stamp > turn_start + .8]
    measured = [math.degrees(r[7]) for r in steady]
    assert abs(mean(measured) - 9.) < .35 and pstdev(measured) < .4, measured
    roll = mean(r[13] for r in steady)
    load_travel = mean(r[16] - r[15] for r in steady)
    assert roll > math.radians(.45) and load_travel > .008, (roll, load_travel)

    drive(.65, .5)
    brake_start, brake_end, stop = drive(1.35, 0., 1.)
    real_time_factor = (clock() - measurement_start) / (time.monotonic() - wall_start)
    max_dive = max(r[14] for _, r in stop)
    assert max_dive > math.radians(.4) and bridge.speed() < 1.0, (max_dive, bridge.speed())
    assert any(mean(r[15:17]) - mean(r[17:19]) > .01 for _, r in stop), "Front load transfer is missing"
    bridge.hold()

    results = {"steady_steering_deg": mean(measured), "steering_stddev_deg": pstdev(measured),
               "body_roll_deg": math.degrees(roll), "peak_brake_dive_deg": math.degrees(max_dive),
               "outside_front_extra_compression_mm": 1000 * load_travel,
               "asphalt_grip": transport.applied_grip, "real_time_factor": real_time_factor}
    if sensors:
        def window(name, start, end):
            data = [v for t, v in frames[name].copy() if start <= t <= end]
            assert data, f"No {name} data between {start:.2f} and {end:.2f}"
            return np.mean(data, axis=0)

        lidar_roll, _ = window("lidar", turn_start + .8, turn_end)
        assert abs(lidar_roll - roll) < math.radians(.35), (lidar_roll, roll)
        results["lidar_ground_roll_deg"] = math.degrees(lidar_roll)
        _, lidar_dive = window("lidar", brake_start + .3, brake_end - .35)
        body_dive = mean(r[14] for t, r in stop if brake_start + .3 <= t <= brake_end - .35)
        assert lidar_dive > math.radians(.4) and abs(lidar_dive - body_dive) < math.radians(.35), (
            lidar_dive, body_dive)
        results["lidar_ground_brake_dive_deg"] = math.degrees(lidar_dive)
        for name in ("cockpit", "zed"):
            slope, _ = window(name, turn_start + .8, turn_end)
            before = window(name, brake_start - .22, brake_start)[1]
            during = window(name, brake_start + .22, brake_end - .35)[1]
            assert abs(math.atan(slope)) > math.radians(.35) and before - during > 1., (name, slope, before, during)
            results[f"{name}_horizon_roll_deg"] = math.degrees(math.atan(slope))
            results[f"{name}_braking_horizon_rise_px"] = float(before - during)

    session.place_car((-82., -20., 0.))
    bridge.release(False)
    drive(6., .14, speed_target=6.85)
    skidpad_start, _, skidpad = drive(2.8, .14, steer=-math.atan(1.53 / 9.02), speed_target=6.85)
    bridge.hold()
    steady_skidpad = [report for stamp, report in skidpad if stamp > skidpad_start + 1.3]
    skidpad_speed = mean(r[1] for r in steady_skidpad)
    skidpad_roll = mean(math.degrees(r[13]) for r in steady_skidpad)
    skidpad_load_travel = mean(r[15] - r[16] for r in steady_skidpad)
    assert 6.5 < skidpad_speed < 7.1, skidpad_speed
    assert -.85 < skidpad_roll < -.15 and skidpad_load_travel > .003, (skidpad_roll, skidpad_load_travel)
    results["skidpad_speed_kmh"] = 3.6 * skidpad_speed
    results["skidpad_roll_deg"] = skidpad_roll
    results["skidpad_outside_front_extra_compression_mm"] = 1000 * skidpad_load_travel
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, default=219)
    parser.add_argument("--sensors", action="store_true")
    args = parser.parse_args()
    folder = Path(mkdtemp(prefix="asurt-gazebo-handling-"))
    session = Session(args.domain, folder / "settings", folder / "runs")
    print(folder, flush=True)
    try:
        results = test_handling(session, args.sensors)
        evidence = json.dumps(results, indent=2)
        (folder / "results.json").write_text(evidence + "\n")
        print(evidence, flush=True)
    finally:
        session.close()


if __name__ == "__main__":
    main()
