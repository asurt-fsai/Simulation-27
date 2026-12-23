"""Form-based ASURT module and simulator settings for Gazebo."""
from dataclasses import replace
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

from .session import CAMERA_MODELS, PERCEPTION, REFERENCE, VEHICLE_REFERENCE, Module, json_get, json_save
from .sim_settings import MODES, SPAWN_KEYS

FIELDS = {
    "id": "Module ID",
    "label": "Name",
    "group": "Group",
    "topic": "Published ROS topic",
    "command_output": "Drive command output (AckermannDriveStamped)",
    "planner_input": "Original planner input topic",
    "dependencies": "Dependencies (comma-separated IDs)",
    "binary": "Local executable",
    "setup": "ROS workspace setup script (optional)",
    "arguments": "Command arguments (optional)",
}


class ModuleSettings:
    def __init__(self, window, manager):
        self.window, self.manager, self.session = window, manager, manager.session
        window.geometry("830x730")
        window.minsize(800, 700)
        self.selected = ""
        self.editing = False
        self.remaps = {}
        self.status = tk.StringVar(window)
        notebook = ttk.Notebook(window)
        notebook.pack(fill="both", expand=True, padx=10, pady=10)
        modules = ttk.Frame(notebook, padding=10)
        notebook.add(modules, text="Modules")
        sim = ttk.Frame(notebook, padding=10)
        notebook.add(sim, text="Sim Settings")
        camera = ttk.Frame(notebook, padding=10)
        notebook.add(camera, text="ZED Camera")
        self.module_panel(modules)
        self.sim_panel(sim)
        self.camera_panel(camera)
        updates = ttk.Frame(notebook, padding=12)
        notebook.add(updates, text="Updates")
        self.update_panel(updates)
        self.refresh()

    def update_panel(self, panel):
        preference = self.session.config / "updates.json"
        tag = os.environ.get("ASURT_GAZEBO_INSTALLED_TAG", "")
        default = "Testing" if tag.startswith("gazebo-testing-") else "Release"
        stored = json_get(preference, {}).get("channel", default)
        channel = tk.StringVar(panel, value=stored if stored in {"Testing", "Release"} else default)
        status = tk.StringVar(panel, value=f"Installed {tag}" if tag else "Updates are available from an installer-managed copy.")
        launcher = os.environ.get("ASURT_GAZEBO_LAUNCHER")
        host = shutil.which("distrobox-host-exec") if os.environ.get("ASURT_GAZEBO_IN_DISTROBOX") else None
        command = ([host] if host else []) + ([launcher] if launcher else [])
        available = None

        ttk.Label(panel, text="Update channel").pack(anchor="w")
        picker = ttk.Combobox(panel, textvariable=channel, values=("Testing", "Release"), state="readonly")
        picker.pack(anchor="w", pady=(5, 12))
        actions = ttk.Frame(panel)
        actions.pack(anchor="w")
        ttk.Label(panel, textvariable=status, wraplength=665).pack(anchor="w", pady=(12, 0))

        def run_update(*args):
            output = subprocess.run([*command, *args], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    timeout=60)
            if output.returncode:
                last_line = output.stdout.strip().splitlines()[-1:] or ["Gazebo updater failed."]
                raise RuntimeError(last_line[0])
            return json.loads(output.stdout)

        def set_channel(_event):
            nonlocal available
            json_save(preference, {"channel": channel.get()})
            available = None
            install.configure(state="disabled")
            status.set(f"{channel.get()} channel saved.")

        def checked(result):
            nonlocal available
            if not panel.winfo_exists() or channel.get().lower() != result["channel"]:
                return
            available = result["available"]
            if available:
                status.set(f"{available} is available on {channel.get()}. Installed {result['installed']}.")
                install.configure(state="normal")
            else:
                status.set(f"Installed {result['installed']}. No update is available on {channel.get()}.")

        def check():
            install.configure(state="disabled")
            selected = channel.get().lower()
            self.manager.task(lambda: run_update("--check-update", "--channel", selected, "--json"),
                              on_complete=checked, status=status)

        def install_update():
            if available:
                args = ("--update", "--channel", channel.get().lower(), "--expect-tag", available)
                log = self.session.state / "update.log"
                try:
                    with log.open("w") as output:
                        process = subprocess.Popen([*command, *args], stdin=subprocess.DEVNULL, stdout=output,
                                                   stderr=subprocess.STDOUT, start_new_session=True)
                except OSError as exc:
                    status.set(str(exc))
                    return
                for widget in (install, check_button, picker):
                    widget.configure(state="disabled")
                status.set(f"Preparing the update. Gazebo will close after validation. Log: {log}")

                def watch_install():
                    if process.poll() is None:
                        panel.after(500, watch_install)
                    elif panel.winfo_exists():
                        check_button.configure(state="normal")
                        picker.configure(state="readonly")
                        install.configure(state="normal")
                        detail = log.read_text(errors="replace").strip().splitlines()[-1:]
                        status.set(detail[0] if detail else f"Update ended. See {log}.")

                panel.after(500, watch_install)

        picker.bind("<<ComboboxSelected>>", set_channel)
        check_button = ttk.Button(actions, text="Check for updates", command=check,
                                  state="normal" if launcher else "disabled")
        check_button.pack(side="left")
        install = ttk.Button(actions, text="Install update", command=install_update, state="disabled")
        install.pack(side="left", padx=(8, 0))

    def camera_panel(self, panel):
        modes = {"YOLO26": "yolo26", "HSV color detection": "hsv", "Off (RGB only)": "off"}
        presets = {label: str(PERCEPTION / "Models" / name) for label, name in CAMERA_MODELS.items()}
        settings = self.session.camera
        mode = tk.StringVar(panel, value=next(label for label, key in modes.items() if key == settings["backend"]))
        model = tk.StringVar(panel, value=self.session.camera_model_path)
        preset = tk.StringVar(panel, value=next((label for label, path in presets.items() if path == model.get()), "Custom ONNX"))
        confidence = tk.StringVar(panel, value=str(settings["confidence"]))
        status = tk.StringVar(panel)
        profile = ttk.LabelFrame(panel, text="ZED 2i profile", padding=10)
        profile.pack(fill="x", pady=(0, 10))
        ttk.Label(profile, text="640 × 360 per eye at 6 Hz · 110° horizontal FOV · 120 mm baseline").pack(anchor="w")
        ttk.Label(profile, text="Camera center (0.484, 0.037, 0.727) m in base_link · tilted down 15°").pack(anchor="w", pady=(4, 0))
        detector = ttk.LabelFrame(panel, text="Cone detection", padding=10)
        detector.pack(fill="x")
        detector.columnconfigure(1, weight=1)
        ttk.Label(detector, text="Detection mode").grid(row=0, column=0, sticky="w", padx=(0, 10))
        ttk.Combobox(detector, textvariable=mode, values=tuple(modes), state="readonly").grid(row=0, column=1, sticky="ew")
        ttk.Label(detector, text="YOLO26 model").grid(row=1, column=0, sticky="w", pady=(8, 0))
        models = ttk.Combobox(detector, textvariable=preset, values=(*presets, "Custom ONNX"), state="readonly")
        models.grid(row=1, column=1, sticky="ew", pady=(8, 0))
        models.bind("<<ComboboxSelected>>", lambda _: model.set(presets.get(preset.get(), "")))
        ttk.Entry(detector, textvariable=model).grid(row=2, column=1, sticky="ew", pady=(4, 0))

        def browse():
            chosen = filedialog.askopenfilename(parent=self.window, filetypes=[("ONNX model", "*.onnx")])
            if chosen:
                model.set(chosen)
                preset.set(next((label for label, path in presets.items() if path == chosen), "Custom ONNX"))

        ttk.Button(detector, text="Browse…", command=browse).grid(row=2, column=2, padx=(5, 0))
        ttk.Label(detector, text="YOLO confidence").grid(row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(detector, textvariable=confidence, width=8).grid(row=3, column=1, sticky="w", pady=(8, 0))

        def save():
            try:
                cutoff = float(confidence.get())
            except ValueError:
                status.set("Enter a numeric YOLO confidence.")
                return
            path = model.get().strip()
            if modes[mode.get()] == "yolo26" and not path:
                status.set("Choose a bundled model or browse to an ONNX file.")
                return
            if path == next(iter(presets.values())):
                path = ""
            self.manager.task(self.session.save_camera, modes[mode.get()], path, cutoff, status=status)

        ttk.Button(panel, text="Apply camera settings", command=save).pack(anchor="w", pady=10)
        ttk.Label(panel, textvariable=status, wraplength=690).pack(anchor="w")

    def module_panel(self, panel):
        panel.columnconfigure(1, weight=1)
        panel.rowconfigure(0, weight=1)
        catalog = ttk.Frame(panel)
        catalog.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
        self.catalog = tk.Listbox(catalog, exportselection=False, width=30)
        scroll = ttk.Scrollbar(catalog, command=self.catalog.yview)
        self.catalog.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.catalog.pack(side="left", fill="both", expand=True)
        self.catalog.bind("<<ListboxSelect>>", self.select)

        right = ttk.Frame(panel)
        right.grid(row=0, column=1, sticky="nsew")
        self.heading = tk.StringVar(self.window)
        ttk.Label(right, textvariable=self.heading, wraplength=480).pack(anchor="w", pady=(0, 6))
        views = ttk.Notebook(right)
        views.pack(fill="both", expand=True)
        form = ttk.Frame(views, padding=8)
        views.add(form, text="Module details")
        inputs = ttk.Frame(views, padding=8)
        views.add(inputs, text="Inputs")
        form.columnconfigure(0, weight=1)
        self.values, self.entries = {}, {}
        for row, (key, label) in enumerate(FIELDS.items()):
            ttk.Label(form, text=label).grid(row=row*2, column=0, sticky="w")
            self.values[key] = variable = tk.StringVar(self.window)
            if key == "group":
                entry = ttk.Combobox(form, textvariable=variable,
                                     values=("Perception", "Mapping", "Planning", "Control", "Other"))
            else:
                entry = ttk.Entry(form, textvariable=variable)
            self.entries[key] = entry
            entry.grid(row=row*2+1, column=0, sticky="ew", pady=(0, 4))
            if key in {"binary", "setup"}:
                ttk.Button(form, text="Browse…", command=lambda item=key: self.browse(item)).grid(
                    row=row*2+1, column=1, padx=(6, 0), sticky="n")
        self.configure_inputs(inputs)

        footer = ttk.Frame(panel)
        footer.grid(row=1, columnspan=2, sticky="ew", pady=(8, 0))
        self.actions = {}
        for title, action in (("Add module", self.add), ("Update module", self.update),
                              ("Save", self.save), ("Use bundled build", self.restore),
                              ("Remove module", self.remove), ("Close", self.window.destroy)):
            button = ttk.Button(footer, text=title, command=action)
            button.pack(side="left", padx=(0, 5))
            self.actions[title] = button
        tools = ttk.Frame(panel)
        tools.grid(row=2, columnspan=2, sticky="ew", pady=(6, 0))
        ttk.Button(tools, text="Restart selected module", command=self.restart).pack(side="left", padx=(0, 5))
        ttk.Label(panel, textvariable=self.status, wraplength=740).grid(row=3, columnspan=2, sticky="w", pady=3)

    def configure_inputs(self, panel):
        ttk.Label(panel, text="ROS input remaps").pack(anchor="w", pady=(0, 5))
        self.inputs = ttk.Treeview(panel, columns=("from", "to"), show="headings", height=10)
        for col, label in (("from", "Original subscription"), ("to", "Selected input topic")):
            self.inputs.heading(col, text=label)
            self.inputs.column(col, width=180)
        self.inputs.pack(fill="both", expand=True)
        buttons = ttk.Frame(panel)
        buttons.pack(anchor="w", pady=8)
        for label, command in (("Add input", self.add_remap), ("Change", self.change_remap), ("Remove", self.remove_remap)):
            ttk.Button(buttons, text=label, command=command).pack(side="left", padx=(0, 5))

    def refresh(self, key=None):
        if not self.window.winfo_exists():
            return
        self.ids = sorted(self.session.modules)
        self.catalog.delete(0, "end")
        for ident in self.ids:
            source = "local" if self.session.is_local(ident) else "bundled"
            self.catalog.insert("end", f"{ident} · {source}")
        if self.ids:
            index = self.ids.index(key) if key in self.ids else 0
            self.catalog.selection_set(index)
            self.catalog.see(index)
            self.select()
        self.refresh_planners()

    def refresh_planners(self):
        self.planners = {"Automatic (one live planner)": ""}
        self.planners.update({f"{module.label} · {module.topic}": ident
                              for ident, module in self.session.modules.items() if module.group == "Planning"})
        self.planner.configure(values=tuple(self.planners))
        self.planner.set(next((label for label, ident in self.planners.items()
                               if ident == self.session.selected), next(iter(self.planners))))

    def select(self, _event=None):
        row = self.catalog.curselection()
        if row:
            key = self.ids[row[0]]
            self.fill(key, self.session.modules[key], editing=False)

    def fill(self, ident, module, editing):
        self.selected = ident
        self.editing = editing
        self.heading.set(module.label or "New module")
        self.remaps = dict(module.remaps)
        values = {"id": ident, "label": module.label, "group": module.group, "topic": module.topic,
                  "command_output": module.command_output, "planner_input": module.planner_input,
                  "dependencies": ", ".join(module.dependencies), "binary": module.argv[0] if module.argv else "",
                  "setup": module.setup, "arguments": shlex.join(module.argv[1:])}
        for key, value in values.items():
            self.values[key].set(value)
            self.entries[key].configure(state=("readonly" if (not editing or key == "id" and ident)
                                              else ("readonly" if key == "group" else "normal")))
        self.actions["Save"].configure(state="normal" if editing else "disabled")
        self.actions["Update module"].configure(state="normal" if module.argv and ident and not editing else "disabled")
        self.actions["Use bundled build"].configure(
            state="normal" if ident in self.session.local and ident in self.session.bundled else "disabled")
        self.actions["Remove module"].configure(
            state="normal" if ident in self.session.local and ident not in self.session.bundled else "disabled")
        self.refresh_inputs()

    def browse(self, key):
        if not self.editing:
            return
        filename = filedialog.askopenfilename(parent=self.window)
        if filename:
            self.values[key].set(filename)

    def add(self):
        self.catalog.selection_clear(0, "end")
        self.fill("", Module("", "Planning", ""), editing=True)
        self.entries["id"].focus_set()

    def update(self):
        if self.selected:
            self.fill(self.selected, self.session.modules[self.selected], editing=True)

    def save(self):
        if not self.editing:
            return
        values = {key: var.get().strip() for key, var in self.values.items()}
        try:
            if not values["label"] or not values["binary"]:
                raise ValueError("Enter a module name and select its executable.")
            original = self.session.modules.get(self.selected)
            binary = values["binary"]
            if binary != "bash" or not original or not original.using_asurt:
                binary = str(Path(binary).expanduser())
            module = replace(original or Module("", "", ""), label=values["label"], group=values["group"],
                topic=values["topic"], argv=[binary, *shlex.split(values["arguments"])],
                setup=str(Path(values["setup"]).expanduser()) if values["setup"] else "",
                dependencies=[item.strip() for item in values["dependencies"].split(",") if item.strip()],
                remaps=dict(self.remaps), planner_input=values["planner_input"], command_output=values["command_output"])
            ident = values["id"]
            self.manager.task(self.session.save_module, ident, module, bool(self.selected), status=self.status,
                              on_complete=lambda _: self.refresh(ident))
        except ValueError as exc:
            self.status.set(str(exc))

    def remove(self):
        if messagebox.askyesno("Remove module", f"Unregister {self.selected}?", parent=self.window):
            self.manager.task(self.session.unregister, self.selected, status=self.status, on_complete=lambda _: self.refresh())

    def restore(self):
        ident = self.selected
        self.manager.task(self.session.restore_module, ident, status=self.status, on_complete=lambda _: self.refresh(ident))

    def restart(self):
        ident = self.selected
        if not ident:
            return

        def restart():
            self.session.require_running()
            self.session.stop_module(ident)
            self.session.reconcile()
            return f"{ident} settings reapplied."
        self.manager.task(restart, status=self.status)

    def refresh_inputs(self):
        self.inputs.delete(*self.inputs.get_children())
        module = self.session.modules.get(self.selected)
        rows = dict(self.remaps)
        if module:
            for topic in module.known_topics:
                rows.setdefault(topic, topic)
            if module.group in {"Planning", "Control"}:
                rows.setdefault("/odom", "/odom")
            if module.group == "Planning" and "fake_map" in module.dependencies:
                rows.setdefault("/map/global_cones", "/map/global_cones")
            if module.group == "Control":
                legacy = self.session.uses_fs26_executable(self.selected)
                rows[module.planner_input] = VEHICLE_REFERENCE if legacy else REFERENCE
        for source, target in sorted(rows.items()):
            self.inputs.insert("", "end", iid=source, values=(source, target))

    def add_remap(self):
        if self.editing:
            source = simpledialog.askstring("Add input", "Original ROS subscription topic", parent=self.window)
            if source and source.strip():
                self.set_remap(source.strip())

    def change_remap(self):
        if self.editing and self.inputs.selection():
            self.set_remap(self.inputs.selection()[0])

    def set_remap(self, source):
        module = self.session.modules.get(self.selected)
        if module and module.group == "Control" and source == module.planner_input:
            self.status.set("Choose the controller's planner in Sim Settings → Autonomous planner.")
            return
        target = simpledialog.askstring("Input topic", "Select the replacement ROS topic",
                                        initialvalue=self.remaps.get(source, ""), parent=self.window)
        if target and target.strip():
            self.remaps[source] = target.strip()
            self.refresh_inputs()

    def remove_remap(self):
        if self.editing and self.inputs.selection():
            self.remaps.pop(self.inputs.selection()[0], None)
            self.refresh_inputs()

    def sim_panel(self, panel):
        values = {}
        noise = ttk.LabelFrame(panel, text="SLAM position noise", padding=10)
        noise.pack(fill="x")
        ttk.Label(noise, text="Horizontal standard deviation per axis in metres. Use 0 for exact positions.").grid(
            row=0, columnspan=4, sticky="w")
        for col, label in enumerate(("Position SD (m)", "Missing (%)", "Ghost (%)"), 1):
            ttk.Label(noise, text=label).grid(row=1, column=col, sticky="w")
        for row, (key, label) in enumerate(zip(MODES, ("FakeMAP", "FakeSLAM")), 2):
            ttk.Label(noise, text=label, width=12).grid(row=row, column=0, sticky="w")
            for col, field in enumerate((key, key+"_missing_pct", key+"_ghost_pct"), 1):
                values[field] = tk.StringVar(self.window, value=str(self.session.sim_settings[field]))
                ttk.Entry(noise, textvariable=values[field], width=15).grid(row=row, column=col, padx=(0, 7), pady=(3, 0))
        ttk.Label(noise, text="Faults remain fixed while mapping a course. Ghosts are virtual only.").grid(
            row=4, columnspan=4, sticky="w", pady=(5, 0))
        spawn = ttk.LabelFrame(panel, text="Initial car spawn noise", padding=10)
        spawn.pack(fill="x", pady=(10, 0))
        ttk.Label(spawn, text="Random symmetric limits, sampled again on each spawn or Place Car. Zero disables an axis.").grid(
            row=0, columnspan=3, sticky="w")
        for col, (key, label) in enumerate(zip(SPAWN_KEYS, ("Forward +/- cm", "Lateral +/- cm", "Yaw +/- degrees"))):
            values[key] = tk.StringVar(self.window, value=str(self.session.sim_settings[key]))
            ttk.Label(spawn, text=label).grid(row=1, column=col, sticky="w", pady=(5, 0))
            ttk.Entry(spawn, textvariable=values[key], width=15).grid(row=2, column=col, sticky="w", padx=(0, 15))
        planner = ttk.LabelFrame(panel, text="Autonomous planner", padding=10)
        planner.pack(fill="x", pady=(10, 0))
        ttk.Label(planner, text="Path source for bundled controllers and configured local controllers.").pack(anchor="w")
        self.planner = ttk.Combobox(planner, state="readonly")
        self.planner.pack(fill="x", pady=(5, 0))
        status = tk.StringVar(self.window)
        ttk.Button(panel, text="Save sim settings",
                   command=lambda: self.manager.task(self.session.save_sim_settings,
                   {key: var.get() for key, var in values.items()}, self.planners[self.planner.get()],
                   status=status)).pack(anchor="w", pady=(10, 0))
        ttk.Label(panel, textvariable=status, wraplength=700).pack(anchor="w")
