"""Control RViz companion: stage weights for the next controller process."""
import json
import math
import time
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.qos import qos_profile_sensor_data
import mpc_tuning as tuning

class Panel:
    def __init__(self, root, node):
        self.root, self.node = root, node
        root.title("Tune MPC — apply on restart")
        root.minsize(720, 620)
        self.store = tuning.settings_root()
        self.default = tuning.read_json(tuning.default_path())
        try:
            speed_cap = tuning.read_json(tuning.default_path().with_name("bounds.json"))["v_max"]
            speed_note = f"Bundled speed bound: {speed_cap:g} m/s. Higher reference speeds are capped."
        except (OSError, ValueError, KeyError, TypeError):
            speed_note = "Reference speed is capped by the controller's configured bounds."
        self.active, self.received = None, 0.0
        self.feedback = {}
        self.draft, self.current = {}, {}
        self.status = tk.StringVar(value="Waiting for bundled Team MPC in this ROS domain.")
        self.metrics = tk.StringVar(value="No fresh telemetry.")
        self.pending = tk.StringVar()
        frame = ttk.Frame(root, padding=12)
        frame.pack(fill="both", expand=True)
        ttk.Label(frame, textvariable=self.status, wraplength=610).pack(anchor="w")
        ttk.Label(frame, textvariable=self.metrics, wraplength=610).pack(anchor="w", pady=6)
        ttk.Label(frame, textvariable=self.pending, wraplength=610).pack(anchor="w", pady=4)
        table = ttk.Frame(frame)
        table.pack(fill="x")
        for col, text in enumerate(("Parameter", "Active (read-only)", "Draft")):
            ttk.Label(table, text=text).grid(row=0, column=col, sticky="w", padx=6)
        for row, (key, label) in enumerate(tuning.FIELDS.items(), 1):
            ttk.Label(table, text=f"{key} — {label}").grid(row=row, column=0, sticky="w", padx=6)
            self.current[key] = tk.StringVar(value="—")
            self.draft[key] = tk.StringVar(value=str(self.default[key]))
            ttk.Label(table, textvariable=self.current[key], width=18).grid(row=row,column=1)
            ttk.Entry(table, textvariable=self.draft[key], width=18).grid(row=row,column=2)
        ttk.Label(frame, text=speed_note + " 0 uses the speed bound. Legacy weights are saved but do not affect the pinned solver.",
                  wraplength=690).pack(anchor="w", pady=(5, 0))
        buttons = ttk.Frame(frame)
        buttons.pack(fill="x", pady=8)
        self.apply = ttk.Button(buttons, text="Stage for next restart", command=self.stage, state="disabled")
        self.apply.grid(row=0,column=0,padx=3,pady=3)
        for index,(label, action) in enumerate((
            ("Load active", self.load_active), ("Load defaults", lambda: self.fill(tuning.weights(self.default))),
            ("Paste JSON", self.bulk), ("Save preset", self.save), ("Load preset", self.load),
            ("Load staged", self.load_staged),
            ("Clear staged (defaults)", self.clear),
        ), 1):
            ttk.Button(buttons, text=label, command=lambda a=action: self.guard(a)).grid(
                row=index//3,column=index%3,padx=3,pady=3)
        self.name = tk.StringVar()
        self.selector = ttk.Combobox(frame, textvariable=self.name, state="readonly")
        self.selector.pack(fill="x")
        ttk.Label(frame, text="Presets do not activate themselves. Stage, stop MPC in System Manager, then start it again.", wraplength=610).pack(anchor="w", pady=8)
        self.refresh_presets()
        node.create_subscription(String, "/mpc/tuning_state", self.receive, 10)
        node.create_subscription(AckermannDriveStamped, "/mpc/command_preview", self.command, qos_profile_sensor_data)
        node.create_subscription(Float32, "/sim/feedback/speed", lambda msg: self.sample("speed", msg.data), qos_profile_sensor_data)
        node.create_subscription(Float32, "/sim/feedback/steering_angle", lambda msg: self.sample("steer", msg.data), qos_profile_sensor_data)
        root.after(100, self.tick)
    def guard(self, action):
        try:
            action()
        except (OSError, ValueError, KeyError, TypeError) as error:
            messagebox.showerror("MPC tuning", str(error), parent=self.root)
    def fill(self, values):
        for key, value in tuning.validate(values).items():
            self.draft[key].set(str(value))
    def values(self):
        return tuning.validate({k: float(v.get()) for k,v in self.draft.items()})
    def connected(self):
        return (self.active is not None and time.monotonic()-self.received < 2
                and self.node.count_publishers("/mpc/tuning_state") == 1
                and self.active["controller"] == tuning.CONTROLLER
                and self.active["revision"] == tuning.digest(self.active["cost"]))
    def receive(self, message):
        try:
            data = json.loads(message.data)
            if data.get("schema") != tuning.TELEMETRY_SCHEMA:
                return
            if not {"controller", "revision", "pid", "status", "cost"} <= data.keys():
                return
            tuning.validate(tuning.weights(data["cost"]))
            self.active, self.received = data, time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.active = None
    def sample(self,key,value):
        self.feedback[key] = (value,time.monotonic())
    def command(self,msg):
        self.sample("request_speed",msg.drive.speed)
        self.sample("request_steer",math.degrees(msg.drive.steering_angle))
    def metric(self,key):
        value,stamp = self.feedback.get(key,(None,0))
        return f"{value:.2f}" if value is not None and math.isfinite(value) and time.monotonic()-stamp<2 else "—"
    def tick(self):
        for _ in range(12):
            rclpy.spin_once(self.node, timeout_sec=0)
        ok = self.connected()
        self.apply.configure(state="normal" if ok else "disabled")
        if ok:
            a = self.active
            for key in self.current:
                self.current[key].set(str(a["cost"][key]))
            self.status.set(f"Active PID {a['pid']} | revision {a['revision'][:12]} | {a['status']}")
            self.metrics.set(f"Solve: {a.get('solve_ms')} ms | CTE: {a.get('cross_track_error_m')} m | "
                             f"speed req/meas {self.metric('request_speed')}/{self.metric('speed')} m/s | "
                             f"steering req/meas {self.metric('request_steer')}/{self.metric('steer')} deg")
        else:
            for v in self.current.values(): v.set("—")
            self.status.set("No unique fresh compatible bundled MPC. Staging disabled.")
            self.metrics.set("No fresh controller telemetry.")
        try:
            staged = self.store/"next-run.json"
            if staged.exists():
                cost = dict(self.default, **tuning.check_record(self.default,tuning.read_json(staged)))
                rev = tuning.digest(cost)
                self.pending.set("Next restart: "+rev[:12]+(" (already active)" if ok and self.active["revision"]==rev else " (pending)"))
            else:
                self.pending.set("Next restart: bundled defaults")
        except (OSError,ValueError,KeyError,TypeError) as error:
            self.pending.set("Invalid staged configuration: "+str(error))
        self.root.after(100,self.tick)
    def stage(self):
        def do():
            if not self.connected(): raise ValueError("No unique compatible active controller.")
            tuning.stage(self.store,self.default,self.values())
        self.guard(do)
    def load_active(self):
        if not self.connected(): raise ValueError("No unique compatible active controller.")
        self.fill(tuning.weights(self.active["cost"]))
    def bulk(self):
        value = simpledialog.askstring("Bulk parameters","Paste a complete JSON object of the editable parameters:",parent=self.root)
        if value: self.fill(json.loads(value))
    def refresh_presets(self):
        self.selector.configure(values=sorted(p.stem for p in (self.store/"named").glob("*.json")))
    def save(self):
        name = simpledialog.askstring("Save preset","Name:",parent=self.root)
        if name:
            target = tuning.preset_path(self.store,name)
            if target.exists() and not messagebox.askyesno("Overwrite preset",f"Replace {name}?",parent=self.root): return
            tuning.save_preset(self.store,self.default,self.values(),name)
            self.refresh_presets()
            self.name.set(name)
    def load(self):
        self.fill(tuning.check_record(self.default,tuning.read_json(tuning.preset_path(self.store,self.name.get()))))
    def load_staged(self):
        self.fill(tuning.check_record(self.default,tuning.read_json(self.store/"next-run.json")))
    def clear(self):
        if messagebox.askyesno("Restore defaults","Use defaults on next restart?",parent=self.root):
            (self.store/"next-run.json").unlink(missing_ok=True)
            self.fill(tuning.weights(self.default))
def main():
    root = tk.Tk()
    rclpy.init()
    node = Node("asurt_mpc_tuning_panel")
    try:
        Panel(root,node)
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
if __name__ == "__main__": main()
