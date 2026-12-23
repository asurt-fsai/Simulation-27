"""Exercise held driving inputs and reverse through the Tk window and Gazebo."""
import argparse
import json
import math
from pathlib import Path
from tempfile import mkdtemp
import time
import tkinter as tk

from gz.msgs10.pose_v_pb2 import Pose_V

from asurt_gazebo.manager import Manager
from asurt_gazebo.session import Session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, default=217)
    args = parser.parse_args()
    evidence = Path(mkdtemp(prefix="asurt-keyboard-"))
    root = tk.Tk()
    session = Session(args.domain, evidence / "config", evidence / "runs")
    manager = Manager(root, session)
    errors = []
    root.report_callback_exception = lambda kind, error, trace: errors.append(error)
    driver = None

    def wait(predicate, timeout=20.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            root.update()
            if errors:
                raise errors[0]
            if predicate():
                return
            time.sleep(.004)
        details = manager.info.get()
        if driver is not None and session.running:
            details += (f" | {driver.notice.get()} | held={sorted(driver.held)}"
                        f" | speed={session.bridge.speed():.2f} m/s"
                        f" | brake={session.bridge.braked}, reverse={session.bridge.manual_reverse}"
                        f" | frame age={time.monotonic() - driver.last_frame_at:.2f}s")
        raise TimeoutError(details)

    results = {}
    try:
        manager.start_gazebo()
        wait(lambda: manager.future is None, 60.)
        assert session.running, manager.info.get()
        driver = manager.windows["driving"].driver
        bridge = session.bridge
        screen = driver.screen
        def enable_keyboard():
            wait(lambda: time.monotonic() - driver.last_frame_at < .5 and bridge.stationary())
            driver.mode_button.invoke()
            screen.focus_force()
            wait(lambda: screen.focus_get() == screen and not bridge.braked)

        enable_keyboard()

        camera_samples = []
        pose_topic = f"/world/{session.world.name}/pose/info"

        def record_camera(poses):
            for pose in poses.pose:
                if pose.name == "asurt_chase_camera":
                    camera_samples.append((pose.position.x, pose.position.y, pose.orientation))
                    break

        assert session.transport.node.subscribe(Pose_V, pose_topic, record_camera)
        wait(lambda: camera_samples)
        initial_camera = camera_samples[-1]

        def key(name, event="KeyPress"):
            screen.event_generate(f"<{event}-{name}>")

        def repeat(*keys, duration=1.):
            start = bridge.last_sim_ns

            def held_for_interval():
                for name in keys:
                    key(name, "KeyRelease")
                    key(name)
                root.update()
                assert set(keys) <= driver.held
                time.sleep(.014)
                return bridge.last_sim_ns - start >= duration * 1.e9

            wait(held_for_interval)

        def report():
            return session.transport.drive_report or (0.,) * 11

        key("w")
        key("a")
        wait(lambda: report()[2] > .98 and report()[4] > .2 and report()[7] > .15 and bridge.speed() > .5)
        repeat("w", "a")
        assert report()[2] > .98 and report()[4] > .2
        key("a", "KeyRelease")
        wait(lambda: "a" not in driver.held)
        key("d")
        wait(lambda: report()[4] < -.2 and report()[7] < -.15)
        repeat("w", "d")
        assert report()[2] > .98 and report()[4] < -.2
        key("d", "KeyRelease")
        key("s")
        wait(lambda: report()[2] == 0. and report()[3] > .5)
        repeat("w", "s")
        assert report()[2] == 0. and report()[3] > .5
        key("w", "KeyRelease")
        wait(bridge.stationary)
        key("s", "KeyRelease")
        wait(lambda: not driver.held)
        assert len(camera_samples) >= 5
        samples = tuple(camera_samples)
        assert max(math.dist(initial_camera[:2], sample[:2]) for sample in samples) > 1.
        for _, _, q in samples:
            pitch = math.asin(2. * (q.w*q.y - q.z*q.x))
            roll = math.atan2(2. * (q.w*q.x + q.y*q.z), 1. - 2. * (q.x*q.x + q.y*q.y))
            assert abs(pitch - .31) < .001 and abs(roll) < .001
        session.transport.node.unsubscribe(pose_topic)
        results["chase camera follows with steady pitch and roll through braking"] = True
        results["held throttle, left, right and brake"] = True

        # Begin reverse from the same parked pose on each run, independently
        # of the forward turn and braking loads exercised above.
        session.place_car((-82., -20., 0.))
        enable_keyboard()
        key("q")
        repeat("q", duration=.25)
        assert bridge.manual_reverse
        assert "R · Reverse" in screen.itemcget(driver.telemetry, "text")
        key("q", "KeyRelease")
        wait(lambda: "q" not in driver.held)
        key("w")
        repeat("w", duration=.75)
        wait(lambda: bridge.speed() < -.8, 30.)
        results["reverse speed m/s"] = round(bridge.speed(), 2)
        key("q")
        assert bridge.manual_reverse
        assert "Release the throttle" in driver.notice.get()
        key("q", "KeyRelease")
        key("w", "KeyRelease")
        wait(lambda: not driver.held)
        key("s")
        wait(bridge.stationary)
        key("s", "KeyRelease")
        key("q")
        wait(lambda: "D · Forward" in screen.itemcget(driver.telemetry, "text"))
        assert not bridge.manual_reverse
        key("q", "KeyRelease")

        key("w")
        wait(lambda: report()[2] > .98 and bridge.speed() > .5)
        root.focus_force()
        wait(lambda: not driver.held and report()[2] == 0.)
        wait(bridge.stationary)
        results["focus loss stops the car"] = True
        print(json.dumps(results, indent=2), flush=True)
        print(evidence, flush=True)
    finally:
        manager.worker.shutdown()
        session.close()
        manager.endpoint.close()
        manager.resources.stop.set()
        root.destroy()


if __name__ == "__main__":
    main()
