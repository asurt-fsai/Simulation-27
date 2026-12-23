"""Gazebo-rendered driving camera and focused keyboard controls."""
from collections import deque
from datetime import timedelta
from threading import Event, Lock, RLock
import math
import time
import tkinter as tk

import cv2
from gz.msgs10.image_pb2 import Image as GazeboImage
import numpy as np
from PIL import Image, ImageTk

from .assets import BICYCLE_LOCK_RAD
from .atmosphere import Atmosphere

VIEWS = {"Chase": "/asurt/driving/chase", "Cockpit": "/asurt/driving/cockpit",
         "Overhead": "/asurt/driving/overhead"}
BACKGROUND = "#101b18"
TEXT = "#eaf6ef"
GREEN = "#80e0ad"
FRAME_POLL_MS = 4
CONTROL_INTERVAL = .03
HUD_INTERVAL = .1
CAMERA_TIMEOUT = 5.
KEYBOARD_LOCK_TIME_S = 1.5


class DrivingVideo:
    def __init__(self, node):
        self.node = node
        self.lock = Lock()
        self.operations = RLock()
        self.ready = Event()
        self.frame = None
        self.view = "Chase"
        self.pending = self.pending_frame = None
        self.subscriptions = {}
        self.closed = False
        self.subscribe(self.view)

    def subscribe(self, view):
        topic = VIEWS[view]
        token = object()
        with self.lock:
            self.subscriptions[view] = token

        def receive(message):
            with self.lock:
                if self.subscriptions.get(view) is not token or message.pixel_format_type not in (3, 8):
                    return
                if (not message.width or not message.height or message.step < message.width * 3
                        or len(message.data) != message.height * message.step):
                    return
                if view == self.pending:
                    self.pending_frame = message
                elif view == self.view:
                    self.frame = message
                    self.ready.set()

        if not self.node.subscribe(GazeboImage, topic, receive):
            with self.lock:
                self.subscriptions.pop(view, None)
            raise RuntimeError(f"Could not subscribe to driving camera {topic}.")

    def unsubscribe(self, view):
        with self.lock:
            token = self.subscriptions.pop(view, None)
        if token:
            self.node.unsubscribe(VIEWS[view])

    def select(self, view):
        with self.operations:
            self.cancel()
            if self.closed or view == self.view:
                return
            with self.lock:
                self.pending = view
            try:
                self.subscribe(view)
            except RuntimeError:
                self.cancel()
                raise

    def finish(self):
        with self.operations:
            with self.lock:
                message = self.pending_frame
                if message is None:
                    return False
                old, self.view = self.view, self.pending
                self.frame = message
                self.pending = self.pending_frame = None
            self.unsubscribe(old)
            return True

    def cancel(self):
        with self.operations:
            with self.lock:
                pending = self.pending
                self.pending = self.pending_frame = None
            if pending:
                self.unsubscribe(pending)

    def close(self):
        with self.operations:
            self.closed = True
            self.cancel()
            self.unsubscribe(self.view)


class DrivingWindow:
    def __init__(self, root, session, resources, worker):
        self.root, self.session = root, session
        cv2.setNumThreads(1)
        self.resources = resources
        self.worker = worker
        self.framing = None
        self.video = session.driving_video
        self.atmosphere = Atmosphere(session.transport.node)
        self.image = self.last_frame = None
        self.last_frame_at = 0.
        self.presentation_times = deque()
        self.last_control_at = time.monotonic()
        self.last_hud_at = 0.
        self.held = set()
        self.key_releases = {}
        self.server_exited = False
        self.steering = self.throttle = 0.
        self.view = self.video.view
        self.switch_deadline = 0.
        self.notice_expires = 0.
        self.hud_visible = True
        self.telemetry_visible = True
        self.physics_sample = None
        self.real_time_factor = 0.
        self.closed = False
        self.timer = None
        root.geometry("1080x675")
        root.minsize(650, 420)
        root.configure(bg=BACKGROUND)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.build()
        self.tick()

    def build(self):
        toolbar = tk.Frame(self.root, bg="#21352d", padx=14, pady=6)
        toolbar.pack(fill="x")
        self.label(toolbar, "ASURT  /  Driving", 13, True).pack(side="left")
        self.view_button = tk.Button(toolbar, text=f"{self.view} ▸", command=self.next_view,
                                     bg="#3a594a", fg=TEXT, relief="flat", padx=9)
        self.view_button.pack(side="right", padx=(8, 0))
        self.ros_button = tk.Button(toolbar, text="Enable ROS", command=self.enable_ros,
                                    bg="#3a594a", fg=TEXT, relief="flat", padx=9)
        self.ros_button.pack(side="right", padx=(8, 0))
        self.mode_button = tk.Button(toolbar, text="Enable keyboard", command=self.toggle_authority,
                                     bg=GREEN, fg=BACKGROUND, relief="flat", padx=9)
        self.mode_button.pack(side="right")
        self.screen = tk.Canvas(self.root, bg=BACKGROUND, highlightthickness=0, takefocus=True)
        self.screen.pack(fill="both", expand=True)
        self.scene = self.screen.create_image(0, 0, anchor="center")
        self.status = self.screen.create_text(16, 16, anchor="nw", fill=TEXT,
                                              font=("DejaVu Sans", 12, "bold"))
        telemetry_box = tk.Frame(self.screen, bg="#21352d")
        self.telemetry = tk.Label(telemetry_box, bg="#21352d", fg=TEXT, justify="left",
                                  font=("DejaVu Sans Mono", 9), padx=11, pady=8)
        self.telemetry.pack(anchor="w")
        self.bars = tk.Canvas(telemetry_box, width=218, height=60, bg="#21352d", highlightthickness=0)
        self.bars.pack(anchor="w", padx=11, pady=(0, 7))
        self.gauges = []
        for index, (title, fill) in enumerate((("Throttle", GREEN), ("Steer", "#a2cfec"), ("Brake", "#f7a881"))):
            y = 9 + index * 20
            self.bars.create_text(0, y, text=title, fill=TEXT, anchor="w", font=("DejaVu Sans Mono", 9))
            self.bars.create_rectangle(80, y-5, 213, y+5, outline="#8aa99d", fill=BACKGROUND)
            self.gauges.append(self.bars.create_rectangle(81, y-4, 81, y+4, outline="", fill=fill))
            if index == 1:
                self.bars.create_line(146, y-7, 146, y+7, fill=TEXT)
        self.telemetry_panel = self.screen.create_window(16, 44, window=telemetry_box, anchor="nw")
        self.screen.bind("<Configure>", self.resize)
        self.screen.bind("<Button-1>", lambda _: self.screen.focus_set())
        self.screen.bind("<KeyPress>", self.press)
        self.screen.bind("<KeyRelease>", self.release_key)
        self.screen.bind("<FocusOut>", self.leave_focus)
        footer = tk.Frame(self.root, bg="#21352d", padx=14, pady=7)
        footer.pack(fill="x")
        self.notice = tk.StringVar(master=self.root, value="Waiting for the Gazebo camera…")
        self.notice_line = tk.Label(footer, textvariable=self.notice, bg="#21352d", fg=TEXT,
                                    anchor="w", justify="left", font=("DejaVu Sans", 10, "bold"))
        self.notice_line.pack(fill="x", pady=(0, 4))
        self.label(footer, "W/S throttle/brake  ·  A/D steer  ·  Q reverse  ·  Space latch  ·  B authority  ·  Tab view  ·  F1 HUD  ·  F2 telemetry", 9).pack(anchor="w")
        self.resource_line = self.label(footer, "", 9)
        self.resource_line.pack(anchor="w", pady=(3, 0))
        self.root.after_idle(self.screen.focus_set)

    @staticmethod
    def label(parent, text, size, bold=False):
        return tk.Label(parent, text=text, bg=parent.cget("bg"), fg=TEXT,
                        font=("DejaVu Sans", size, "bold" if bold else "normal"))

    def resize(self, event):
        self.screen.coords(self.scene, event.width / 2, event.height / 2)
        self.notice_line.configure(wraplength=max(1, event.width - 28))
        self.draw_frame(time.monotonic(), resized=True)

    def next_view(self):
        views = list(VIEWS)
        self.select_view(views[(views.index(self.video.pending or self.view) + 1) % len(views)])
        self.screen.focus_set()

    def select_view(self, view):
        self.notice_expires = 0.
        if self.framing is not None:
            self.framing.cancel()
            self.framing = None
        try:
            self.video.select(view)
            if self.video.pending == "Overhead" and (course := self.session.course or self.session.fixed_cones):
                self.framing = self.worker.submit(self.session.transport.frame_course, tuple(course))
        except RuntimeError as exc:
            self.switch_deadline = 0.
            self.notice.set(str(exc))
            return
        self.switch_deadline = time.monotonic() + CAMERA_TIMEOUT if self.video.pending else 0.
        self.notice.set(f"Switching to {view}…" if self.switch_deadline else "")

    def update_camera_switch(self, now):
        if self.notice_expires and now >= self.notice_expires:
            self.notice_expires = 0.
            self.notice.set("")
        if not self.switch_deadline:
            return
        if self.framing is not None and self.framing.done():
            # A frame received during repositioning may show the previous course.
            error = self.framing.exception()
            self.framing = None
            if error is None:
                with self.video.lock:
                    self.video.pending_frame = None
        if self.framing is None and self.video.finish():
            self.view = self.video.view
            self.presentation_times.clear()
            self.view_button.configure(text=f"{self.view} ▸")
            self.notice.set("")
            self.switch_deadline = 0.
        elif now >= self.switch_deadline:
            failed = self.video.pending
            if self.framing is not None:
                self.framing.cancel()
                self.framing = None
            self.video.cancel()
            self.notice.set(f"{failed} camera unavailable. Keeping {self.view}.")
            self.switch_deadline = 0.
            self.notice_expires = now + 3.

    def toggle_authority(self):
        self.notice_expires = 0.
        bridge = self.session.bridge
        if not bridge or not self.session.running:
            return
        try:
            self.clear_keys()
            if bridge.autonomous:
                bridge.hold()
                bridge.release(False)
            elif bridge.braked:
                bridge.release(False)
            else:
                self.enable_ros()
                return
            self.notice.set("")
        except RuntimeError as exc:
            self.notice.set(str(exc))
        self.screen.focus_set()

    def enable_ros(self):
        bridge = self.session.bridge
        if not bridge or not self.session.running:
            return
        self.notice_expires = 0.
        self.clear_keys()
        try:
            # Release checks the accepted path and resets the command watchdog.
            # Calling hold first clears path freshness before that check.
            bridge.release(True)
            self.notice.set("")
        except RuntimeError as exc:
            bridge.hold()
            self.notice.set(str(exc))
        self.screen.focus_set()

    def clear_keys(self):
        for timer in self.key_releases.values():
            self.root.after_cancel(timer)
        self.key_releases.clear()
        self.held.clear()

    def leave_focus(self, _event=None):
        self.clear_keys()
        self.throttle = self.steering = 0.
        bridge = self.session.bridge
        if bridge and not bridge.autonomous and not bridge.braked:
            bridge.manual_input(0., 1., 0.)

    def release_key(self, event):
        key = event.keysym.lower()
        if key in self.held and key not in self.key_releases:
            # X11 autorepeat delivers a release followed by a press. Keep the
            # command held until the matching press has had time to arrive.
            def confirm_release():
                self.key_releases.pop(key, None)
                self.held.discard(key)

            self.key_releases[key] = self.root.after(18, confirm_release)
        return "break"

    def press(self, event):
        key = event.keysym.lower()
        if timer := self.key_releases.pop(key, None):
            self.root.after_cancel(timer)
        if key in {"w", "a", "s", "d", "up", "left", "down", "right"}:
            self.held.add(key)
        elif key in {"space", "b", "q", "tab", "f1", "f2"} and key not in self.held:
            if key == "space" and self.session.bridge:
                self.session.bridge.hold()
                self.clear_keys()
            elif key == "b":
                self.toggle_authority()
            elif key == "q" and self.session.running:
                self.notice_expires = time.monotonic() + 3.
                try:
                    if self.held & {"w", "up"}:
                        raise RuntimeError("Release the throttle before changing direction.")
                    self.session.bridge.toggle_manual_reverse()
                    self.throttle = 0.
                    self.notice.set("Reverse selected." if self.session.bridge.manual_reverse else "Forward selected.")
                except RuntimeError as exc:
                    self.notice.set(str(exc))
            elif key == "tab":
                self.next_view()
            elif key == "f1":
                self.hud_visible = not self.hud_visible
            elif key == "f2":
                self.telemetry_visible = not self.telemetry_visible
            self.held.add(key)
        return "break"

    def draw_frame(self, now, resized=False):
        with self.video.lock:
            frame = self.video.frame
        if frame is None or (frame is self.last_frame and not resized):
            if not self.switch_deadline and self.last_frame_at and now - self.last_frame_at > 3:
                notice = "Gazebo camera stream has paused."
                if self.notice.get() != notice:
                    self.notice.set(notice)
            return
        width, height = self.screen.winfo_width(), self.screen.winfo_height()
        if min(width, height) <= 1:
            return
        data = frame.data
        if len(data) != frame.height * frame.step:
            return
        raw = np.frombuffer(data, dtype=np.uint8).reshape(frame.height, frame.step)
        pixels = raw[:, :frame.width * 3].reshape(frame.height, frame.width, 3)
        if frame.pixel_format_type == 8:
            pixels = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
        fog, dust, _ = self.session.transport.atmosphere
        pixels = self.atmosphere.apply(pixels, VIEWS[self.view] + "/depth", fog, dust)
        ratio = min(width / frame.width, height / frame.height)
        size = (max(1, round(frame.width * ratio)), max(1, round(frame.height * ratio)))
        if (frame.width, frame.height) != size:
            pixels = cv2.resize(pixels, size, interpolation=cv2.INTER_LINEAR)
        image = Image.fromarray(pixels)
        if self.image and size == (self.image.width(), self.image.height()):
            self.image.paste(image)
        else:
            self.image = ImageTk.PhotoImage(image, master=self.root)
            self.screen.itemconfigure(self.scene, image=self.image)
        if self.notice.get() in ("Waiting for the Gazebo camera…", "Gazebo camera stream has paused."):
            self.notice.set("")
        if frame is not self.last_frame:
            presented = time.monotonic()
            self.presentation_times.append(presented)
            self.last_frame, self.last_frame_at = frame, presented

    def tick(self):
        self.timer = None
        now = time.monotonic()
        period_ms = FRAME_POLL_MS
        try:
            bridge = self.session.bridge
            if bridge is None or self.session.driving_video is not self.video:
                self.close()
                return
            if not self.session.running:
                period_ms = 250
                if not self.server_exited:
                    self.server_exited = True
                    self.clear_keys()
                    self.notice.set(f"Gazebo exited. See {self.session.run / 'gazebo.log'}.")
                    for button in (self.view_button, self.ros_button, self.mode_button):
                        button.configure(state="disabled")
                return
            if now - self.last_control_at >= CONTROL_INTERVAL:
                self.update_controls(bridge, now)
            self.update_camera_switch(now)
            try:
                self.draw_frame(now)
            except (ValueError, cv2.error, tk.TclError):
                self.notice.set("Camera frame could not be displayed.")
            if now - self.last_hud_at >= HUD_INTERVAL:
                self.update_hud(bridge, now)
        finally:
            if not self.closed:
                elapsed_ms = round((time.monotonic() - now) * 1000)
                self.timer = self.root.after(max(1, period_ms - elapsed_ms), self.tick)

    def update_controls(self, bridge, now):
        dt = min(now - self.last_control_at, .1)
        self.last_control_at = now
        # Native Tk dialogs can own focus without a corresponding Tkinter widget.
        focused = str(self.screen.tk.call("focus", "-displayof", self.screen)) == str(self.screen)
        with bridge.lock:
            if not bridge.braked and not bridge.autonomous:
                left, right = bool(self.held & {"a", "left"}), bool(self.held & {"d", "right"})
                accelerating = bool(self.held & {"w", "up"})
                brake = float(bool(self.held & {"s", "down"}))
                target = BICYCLE_LOCK_RAD * (left - right)
                if target * self.steering < 0.:
                    target = 0.
                # Match the CARLA keyboard turn-in time, retaining quick centering.
                rate = BICYCLE_LOCK_RAD / KEYBOARD_LOCK_TIME_S if target else 2.
                self.steering += max(-dt * rate, min(dt * rate, target - self.steering))
                self.throttle = min(1., self.throttle + dt * 4) if accelerating and not brake else 0.
                if now - self.last_frame_at < 1. and focused:
                    bridge.manual_input(self.throttle, brake, self.steering)
            else:
                self.throttle = self.steering = 0.

    def update_hud(self, bridge, now):
        self.last_hud_at = now
        with bridge.lock:
            mode = "Brake latched" if bridge.braked else ("ROS authority" if bridge.autonomous else "Keyboard authority")
            speed, laps = abs(bridge.speed()) * 3.6, bridge.laps
            odom, sim_ns = bridge.odom, bridge.last_sim_ns
            reverse = (self.session.transport.command_direction < 0 if bridge.autonomous else bridge.manual_reverse)
        while self.presentation_times and self.presentation_times[0] < now - 2.:
            self.presentation_times.popleft()
        count = len(self.presentation_times)
        duration = self.presentation_times[-1] - self.presentation_times[0] if count > 1 else 0.
        frame_rate = f"{(count - 1) / duration:.0f}" if duration > 0 else "—"
        direction = "R · Reverse" if reverse else "D · Forward"
        hud = f"{speed:05.1f} km/h    {direction}    {mode}    {laps} laps    {frame_rate} FPS"
        self.mode_button.configure(text={"Brake latched": "Enable keyboard", "ROS authority": "Take over",
                                         "Keyboard authority": "Release to ROS"}[mode])
        self.ros_button.configure(state="disabled" if mode == "ROS authority" else "normal")
        self.screen.itemconfigure(self.status, text=hud if self.hud_visible else "")
        self.screen.itemconfigure(self.telemetry_panel, state="normal" if self.telemetry_visible else "hidden")
        if self.telemetry_visible:
            self.update_telemetry(now, odom, sim_ns, speed, f"{mode} · {direction}", laps, frame_rate)
        if self.resource_line.cget("text") != self.resources.text:
            self.resource_line.configure(text=self.resources.text)

    def update_telemetry(self, now, odom, sim_ns, speed, mode, laps, frame_rate):
        if odom is None or sim_ns is None:
            return
        sim = sim_ns / 1.e9
        if self.physics_sample is None:
            self.physics_sample = (now, sim)
        old_wall, old_sim = self.physics_sample
        if now - old_wall >= .5:
            self.real_time_factor = max(0., (sim - old_sim) / (now - old_wall))
            self.physics_sample = (now, sim)
        pose = odom.pose.pose
        p, q = pose.position, pose.orientation
        heading = round(math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))) % 360
        lines = [f"Gazebo  {self.real_time_factor:.2f}× real time", f"Display {frame_rate} FPS",
                 "", "ASURT FSAI", self.session.selection.replace("_", " ").title(),
                 f"Time    {timedelta(seconds=int(sim))}", f"Speed   {speed:.1f} km/h",
                 f"Heading {heading:.0f}° from map +X", f"XY      {p.x:.1f}, {p.y:.1f} m",
                 f"Height  {p.z:.2f} m", f"Laps    {laps}"]
        sensors = self.session.sensors
        imu = sensors.inertial_data.get("/imu") if sensors else None
        gps = sensors.inertial_data.get("/gps/fix") if sensors else None
        if imu:
            a, g = imu.linear_acceleration, imu.angular_velocity
            lines.extend((f"Accel   {a.x:.1f}, {a.y:.1f}, {a.z:.1f} m/s²",
                          f"Gyro    {g.x:.1f}, {g.y:.1f}, {g.z:.1f} rad/s"))
        if gps:
            lines.append(f"GNSS    {gps.latitude:.5f}, {gps.longitude:.5f}")
        lines.extend(("", mode))
        transport = self.session.transport
        wetness, water, air, asphalt = transport.road_conditions
        lines.extend((f"Road     {wetness:.0%} wet · {water:.0%} water",
                      f"Air      {air:.1f} °C", f"Asphalt  {asphalt:.1f} °C (est.)"))
        report = transport.drive_report
        if report:
            rpm, _, throttle, brake, steer, grip, _ = report[:7]
            measured, brake_fraction = report[7:9] if len(report) >= 9 else (steer, float(brake > 0))
            if len(report) >= 10:
                lines.append(f"Tyres    {report[9]:.1f} °C (est.)")
            if len(report) >= 13:
                front_left, front_right = map(math.degrees, report[11:13])
                lines.append(f"Front L/R {front_left:+.1f}° / {front_right:+.1f}°")
            lines.extend((f"Steer    {math.degrees(measured):+.1f}°", f"Motor    {rpm:.0f} RPM", f"Road grip {grip:.2f} μ"))
            self.set_bars(throttle, measured, brake_fraction)
        self.telemetry.configure(text="\n".join(lines))

    def set_bars(self, throttle, steering, brake):
        self.bars.coords(self.gauges[0], 81, 5, 81 + throttle * 131, 13)
        center = 146
        steer = max(-1., min(1., steering / BICYCLE_LOCK_RAD))
        edge = center + steer * 65
        self.bars.coords(self.gauges[1], min(center, edge), 25, max(center, edge), 33)
        self.bars.coords(self.gauges[2], 81, 45, 81 + brake * 131, 53)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.clear_keys()
        self.atmosphere.close()
        if self.timer:
            self.root.after_cancel(self.timer)
            self.timer = None
        if self.framing is not None:
            self.framing.cancel()
        self.video.cancel()
        bridge = self.session.bridge
        try:
            if bridge and self.session.driving_video is self.video:
                bridge.hold()
        finally:
            self.root.destroy()
