"""Exercise the real driving-window camera streams in an isolated session."""
import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
from tempfile import mkdtemp
import time
import tkinter as tk
from types import SimpleNamespace

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from zed_msgs.msg import ObjectsStamped

from asurt_gazebo.driving import VIEWS
from asurt_gazebo.manager import Manager
from asurt_gazebo.session import Session
from asurt_gazebo.track_importer import COMPETITION_TRACKS, TrackImporter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, default=216)
    parser.add_argument("--track", type=Path, default=COMPETITION_TRACKS["2027 Acceleration"])
    args = parser.parse_args()
    evidence = Path(mkdtemp(prefix="asurt-camera-switch-"))
    root = tk.Tk()
    session = Session(args.domain, evidence / "config", evidence / "runs")
    manager = Manager(root, session)
    errors = []
    root.report_callback_exception = lambda kind, error, trace: errors.append(error)

    def wait(predicate, timeout=20.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            root.update()
            if errors:
                raise errors[0]
            if predicate():
                return
            time.sleep(.004)
        raise TimeoutError(manager.info.get())

    results = {}
    try:
        manager.start_gazebo()
        wait(lambda: manager.future is None, 50.)
        assert session.running, manager.info.get()
        driver = manager.windows["driving"].driver
        wait(lambda: driver.last_frame is not None)

        def current_frame():
            image = driver.last_frame
            assert len(image.data) == image.height * image.step
            return hashlib.sha256(image.data).hexdigest()

        results["Chase"] = current_frame()
        software = os.environ.get("LIBGL_ALWAYS_SOFTWARE", "").lower() in {"1", "true"}
        size = (640, 360) if software else (960, 540)
        assert (driver.last_frame.width, driver.last_frame.height) == size
        wait(lambda: driver.hud_bottom > 0)
        assert "km/h" in driver.screen.itemcget(driver.telemetry, "text")
        for view in ("Cockpit", "Overhead", "Chase"):
            began = time.monotonic()
            previous = driver.last_frame
            driver.view_button.invoke()
            wait(lambda: driver.view == view and driver.last_frame is not previous, 8.)
            results[view] = current_frame()
            results[f"{view} switch seconds"] = round(time.monotonic() - began, 3)
            assert not driver.video.pending and not driver.notice.get()
            assert list(driver.video.subscriptions) == [view]
        assert len({results[name] for name in VIEWS}) == len(VIEWS)

        importer = TrackImporter(tk.Toplevel(root), manager)
        dialog = f"{importer.root}.__tk_filedialog"
        picker_focus = []

        def select_track():
            if not root.tk.call("winfo", "exists", dialog):
                root.after(30, select_track)
                return
            entry = root.tk.call("set", "::tk::dialog::file::__tk_filedialog(ent)")
            root.tk.call("focus", "-force", entry)
            previous = driver.last_frame
            previous_hud = driver.last_hud_at

            def submit_after_update():
                if not root.tk.call("winfo", "exists", dialog):
                    return
                focus = str(root.tk.call("focus", "-displayof", driver.screen))
                if (not focus.startswith(dialog + ".") or driver.last_frame is previous
                        or driver.last_hud_at <= previous_hud):
                    root.after(30, submit_after_update)
                    return
                picker_focus.append(focus)
                root.tk.call(entry, "delete", 0, "end")
                root.tk.call(entry, "insert", 0, str(args.track.resolve()))
                root.tk.call("::tk::dialog::file::ActivateEnt", dialog)

            root.after(30, submit_after_update)

        start_picker = root.after(50, select_track)
        cancel_picker = root.after(8000, lambda: root.tk.call("::tk::dialog::file::CancelCmd", dialog))
        try:
            importer.choose_file()
        finally:
            root.after_cancel(start_picker)
            root.after_cancel(cancel_picker)
        if errors:
            raise errors[0]
        assert picker_focus, "No new frame and HUD update arrived while the file picker had focus."
        assert importer.cones, importer.feedback.get()
        results["frames and HUD updated while the native file picker had focus"] = True
        importer.ox.set("-85")
        importer.perform("spawn")
        wait(lambda: manager.future is None)
        assert session.owned_cones and driver.view == "Chase" and not driver.video.pending
        # Give the importer a distinct starting pose. The keyboard test
        # separately verifies driving and braking through the real window.
        parked = session.bridge.odom.pose.pose.position
        session.place_car((parked.x + 4., parked.y, 0.))
        previous = driver.last_frame
        importer.perform("place-car")
        wait(lambda: manager.future is None)
        assert "Car placed" in importer.feedback.get(), importer.feedback.get()
        wait(lambda: driver.last_frame is not previous)
        assert manager.windows["driving"].driver is driver
        assert driver.view == "Chase" and not driver.video.pending

        def cones_visible():
            frame = driver.last_frame
            rows = np.frombuffer(frame.data, dtype=np.uint8).reshape(frame.height, frame.step)
            rgb = rows[frame.height // 3:, :frame.width * 3].reshape(-1, 3).astype(float)
            if frame.pixel_format_type == 8:
                rgb = rgb[:, ::-1]
            red, green, blue = rgb.T
            return (np.count_nonzero((blue > 70) & (blue > 1.5 * green) & (blue > 1.5 * red)) > 8
                    and np.count_nonzero((red > 70) & (green > 60) & (blue < .65 * green)) > 8)

        wait(cones_visible)
        results["blue and yellow cones visible in Chase after placement"] = True
        manager.close_driving_window()
        importer.perform("place-car")
        wait(lambda: manager.future is None)
        assert "Car placed" in importer.feedback.get(), importer.feedback.get()
        driver = manager.windows["driving"].driver
        wait(lambda: driver.last_frame is not None)
        assert driver.view == "Chase"
        results["placement restored a closed driving window"] = True
        driver.select_view("Overhead")
        wait(lambda: driver.view == "Overhead" and not driver.notice.get(), 8.)
        driver.press(SimpleNamespace(keysym="Tab"))
        driver.held.discard("tab")
        wait(lambda: driver.view == "Chase" and not driver.notice.get(), 8.)

        driver.select_view("Cockpit")
        driver.select_view("Overhead")
        driver.select_view("Chase")
        assert not driver.video.pending and driver.view == "Chase"
        assert list(driver.video.subscriptions) == ["Chase"]
        results["imported cones"] = len(session.owned_cones)
        results["rapid switching settled"] = driver.view

        # Model a requested camera with no publisher without altering any real
        # camera, then exercise recovery through the same driving-window button.
        cockpit_topic = VIEWS["Cockpit"]
        VIEWS["Cockpit"] = "/asurt/test/unavailable_camera"
        try:
            driver.view_button.invoke()
            wait(lambda: "camera unavailable" in driver.notice.get(), 9.)
            assert driver.view == "Chase" and not driver.video.pending
        finally:
            VIEWS["Cockpit"] = cockpit_topic
        driver.view_button.invoke()
        wait(lambda: driver.view == "Cockpit" and not driver.notice.get(), 8.)
        results["missing camera fallback and retry"] = True

        overlays = deque(maxlen=1)
        detections = deque(maxlen=1)
        eye_stamps = {eye: deque(maxlen=6) for eye in ("left", "right")}
        for eye, stamps in eye_stamps.items():
            session.bridge.create_subscription(Image, f"/zed/zed_node/{eye}/image_rect_color",
                                               lambda item, queue=stamps: queue.append(
                                                   item.header.stamp.sec + item.header.stamp.nanosec / 1.e9),
                                               qos_profile_sensor_data)
        session.bridge.create_subscription(Image, "/zed/zed_node/rgb/cones_overlay",
                                           lambda item: overlays.append((item.width, item.height)),
                                           qos_profile_sensor_data)
        session.bridge.create_subscription(ObjectsStamped, "/zed/zed_node/obj_det/objects",
                                           detections.append, 10)
        manager.task(session.toggle, "stereo")
        wait(lambda: manager.future is None)
        try:
            wait(lambda: (overlays and detections) or session.module_status("stereo").startswith("Exited"), 30.)
        except TimeoutError as exc:
            detail = {eye: list(stamps) for eye, stamps in eye_stamps.items()}
            log = (session.run / "stereo.log").read_text(errors="replace") if "stereo" in session.processes else ""
            raise AssertionError(f"ZED published no synchronized overlay. Eye stamps {detail}.\n{log}") from exc
        assert overlays and detections and overlays[-1] == (640, 360), session.module_status("stereo")
        results["ZED detection overlay in the installed runtime"] = list(overlays[-1])
        print(json.dumps(results, indent=2), flush=True)
        print(evidence, flush=True)
    finally:
        (evidence / "results.json").write_text(json.dumps(results, indent=2) + "\n")
        manager.worker.shutdown()
        session.close()
        manager.endpoint.close()
        manager.resources.stop.set()
        root.destroy()


if __name__ == "__main__":
    main()
