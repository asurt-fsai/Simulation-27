"""Manage bundled and local modules and simulator preferences."""

from pathlib import Path
from queue import Empty, Queue
from threading import Thread
import json
import os
import shlex
import shutil
import subprocess
import tempfile
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
import xml.etree.ElementTree as ET

import github_modules
import module_control
import module_inputs
import slam_settings


class ModuleSettings:
    fields = {
        "id": "Module ID",
        "label": "Name",
        "group": "Group",
        "topic": "Published ROS topic",
        "drive_topic": "Drive command output (AckermannDriveStamped)",
        "planner_input_topic": "Original planner input override (leave blank for auto)",
        "dependencies": "Dependencies (comma-separated IDs)",
        "binary": "Local executable or imported ROS launch file",
        "setup": "ROS workspace setup script (optional)",
        "arguments": "Command arguments (imported planners default to simulation time)",
    }

    def __init__(self, parent, changed):
        self.changed = changed
        self.busy = False
        self.workspace = Path(os.environ.get("ASURT_WORKSPACE", module_control.ROOT))
        self.catalog = {module.name: module for module in module_control.shipped_modules(include_retired=True)}
        self.window = tk.Toplevel(parent)
        self.window.title("Module Settings")
        self.window.transient(parent)
        self.window.grab_set()
        self.window.minsize(800, 580)
        self.window.protocol("WM_DELETE_WINDOW", self.close)

        notebook = ttk.Notebook(self.window)
        notebook.pack(fill="both", expand=True, padx=10, pady=10)
        panel = ttk.Frame(notebook, padding=10)
        notebook.add(panel, text="Modules")
        sim = ttk.Frame(notebook, padding=10)
        notebook.add(sim, text="Sim Settings")
        panel.columnconfigure(1, weight=1)
        panel.rowconfigure(0, weight=1)
        catalog = ttk.Frame(panel)
        catalog.grid(row=0, column=0, sticky="nsew", padx=(0, 14))
        self.list = tk.Listbox(catalog, exportselection=False, width=30)
        scroll = ttk.Scrollbar(catalog, command=self.list.yview)
        self.list.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.list.pack(side="left", fill="both", expand=True)
        self.list.bind("<<ListboxSelect>>", self.select)
        right = ttk.Frame(panel)
        right.grid(row=0, column=1, sticky="nsew")
        self.module_heading = tk.StringVar(self.window)
        ttk.Label(right, textvariable=self.module_heading, wraplength=480).pack(anchor="w", pady=(0, 6))
        self.views = ttk.Notebook(right)
        self.views.pack(fill="both", expand=True)
        form = ttk.Frame(self.views, padding=8)
        self.details_tab = form
        self.views.add(form, text="Module details")
        self.inputs_tab = ttk.Frame(self.views, padding=8)
        self.views.add(self.inputs_tab, text="Inputs")
        self.configure_inputs_tab(self.inputs_tab)
        self.runtime_tab = ttk.Frame(self.views, padding=10)
        self.views.add(self.runtime_tab, text="Runtime")
        self.manual_source = tk.StringVar(self.window)
        self.runtime_summary = tk.StringVar(self.window)
        ttk.Label(self.runtime_tab, text="External source folder (optional; not modified)").pack(anchor="w")
        source_row = ttk.Frame(self.runtime_tab)
        source_row.pack(fill="x", pady=(4, 8))
        self.source_entry = ttk.Entry(source_row, textvariable=self.manual_source)
        self.source_entry.pack(side="left", fill="x", expand=True)
        self.source_browse = ttk.Button(source_row, text="Browse…", command=self.choose_manual_source)
        self.source_browse.pack(side="left", padx=(4, 0))
        self.review_dependencies = ttk.Button(self.runtime_tab, text="Scan and review Python dependencies…", command=self.review_manual_dependencies)
        self.review_dependencies.pack(anchor="w", pady=(0, 5))
        self.configure_parameter = ttk.Button(self.runtime_tab, text="Set ROS parameter / model file…", command=self.configure_runtime_parameter)
        self.configure_parameter.pack(anchor="w", pady=(0, 5))
        self.rollback_version = ttk.Button(self.runtime_tab, text="Restore previous version…", command=self.rollback_runtime)
        self.rollback_version.pack(anchor="w", pady=(0, 8))
        ttk.Label(self.runtime_tab, textvariable=self.runtime_summary, wraplength=480).pack(anchor="w")
        self.model_tab = ttk.Frame(self.views, padding=10)
        self.views.add(self.model_tab, text="Detection model")
        self.views.hide(self.model_tab)
        self.model_path = tk.StringVar(self.window)
        ttk.Label(self.model_tab, text="ZED cone detection model").pack(anchor="w")
        ttk.Entry(self.model_tab, textvariable=self.model_path, state="readonly").pack(fill="x", pady=(4, 8))
        models = ttk.Frame(self.model_tab)
        models.pack(anchor="w")
        self.choose_model = ttk.Button(models, text="Choose ONNX…", command=self.browse_model)
        self.choose_model.pack(side="left", padx=(0, 6))
        self.reset_model = ttk.Button(models, text="Use bundled model",
                                      command=lambda: self.save_model(self.selected, ""))
        self.reset_model.pack(side="left")
        ttk.Label(self.model_tab, text="Choose a standard or end-to-end YOLO26 FSOCO export.",
                  wraplength=430).pack(anchor="w", pady=(8, 0))
        form.columnconfigure(0, weight=1)
        self.variables, self.entries, self.labels = {}, {}, {}
        self.planner_choices = {}
        for row, (key, label) in enumerate(self.fields.items()):
            self.labels[key] = ttk.Label(form, text=label)
            self.labels[key].grid(row=row * 2, column=0, sticky="w")
            variable = self.variables[key] = tk.StringVar(self.window)
            field = self.entries[key] = ttk.Entry(form, textvariable=variable)
            field.grid(row=row * 2 + 1, column=0, sticky="ew", pady=(0, 4))
            if key in ("binary", "setup"):
                ttk.Button(form, text="Browse…", command=lambda k=key: self.browse(k)).grid(
                    row=row * 2 + 1, column=1, padx=(6, 0), sticky="n")
        self.variables["group"].trace_add("write", lambda *_: self.update_controller_fields())
        self.views.bind("<<NotebookTabChanged>>", self.show_inputs)

        footer = ttk.Frame(panel)
        footer.grid(row=1, columnspan=2, sticky="ew", pady=(8, 0))
        self.actions = {}
        for title, action in (
            ("Add module", self.add), ("Update module", self.update), ("Save", self.save),
            ("Use bundled build", self.restore), ("Remove module", self.remove), ("Close", self.close),
        ):
            button = self.actions[title] = ttk.Button(footer, text=title, command=action)
            button.pack(side="left", padx=(0, 5))
        row = ttk.Frame(panel)
        row.grid(row=2, columnspan=2, sticky="ew", pady=(6, 0))
        ttk.Button(row, text="Open selected source", command=self.open_source).pack(side="left", padx=(0, 5))
        self.actions["Build"] = ttk.Button(row, text="Build", command=self.build)
        self.actions["Build"].pack(side="left")
        self.status = tk.StringVar(self.window)
        ttk.Label(panel, textvariable=self.status, wraplength=740).grid(row=3, columnspan=2, sticky="w", pady=3)
        if os.environ.get("ASURT_PORTABLE"):
            from release_update import open_channel_settings
            updates = ttk.Frame(panel)
            updates.grid(row=4, columnspan=2, sticky="ew", pady=(6, 0))
            ttk.Button(updates, text="Update Channel", command=lambda: open_channel_settings(self.window)).pack(
                side="left", padx=(0, 5))
            ttk.Button(updates, text="Check for updates", command=lambda: open_channel_settings(
                self.window, check_now=True)).pack(side="left")
        self.sim_settings(sim)
        self.refresh()

    def close(self):
        if self.busy:
            self.status.set("Wait for the current build to finish.")
        else:
            self.window.destroy()

    def sim_settings(self, panel):
        noise = ttk.LabelFrame(panel, text="SLAM position noise", padding=10)
        noise.pack(fill="x")
        ttk.Label(noise, text="Horizontal standard deviation per axis in metres. Use 0 for exact positions.").pack(anchor="w")
        try:
            current = slam_settings.read_sim_settings()
        except (OSError, ValueError):
            current = dict.fromkeys(slam_settings.KEYS, 0.0)
        values = {}
        headings = ttk.Frame(noise)
        headings.pack(fill="x")
        ttk.Label(headings, text="", width=12).pack(side="left")
        for label in ("Position SD (m)", "Missing (%)", "Ghost (%)"):
            ttk.Label(headings, text=label, width=18).pack(side="left")
        for key, label in zip(slam_settings.MODES, ("FakeMAP", "FakeSLAM")):
            row = ttk.Frame(noise)
            row.pack(fill="x", pady=(5, 0))
            ttk.Label(row, text=label, width=12).pack(side="left")
            for field in (key, key + "_missing_pct", key + "_ghost_pct"):
                values[field] = tk.StringVar(self.window, value=str(current[field]))
                ttk.Entry(row, textvariable=values[field], width=15).pack(side="left", padx=(0, 7))
        ttk.Label(noise, text="Faults remain fixed while mapping a course; ghosts are virtual only.",
                  wraplength=700).pack(anchor="w", pady=(5, 0))

        spawn = ttk.LabelFrame(panel, text="Initial car spawn noise", padding=10)
        spawn.pack(fill="x", pady=(10, 0))
        ttk.Label(spawn, text="Random symmetric limits, sampled again on each spawn or Place Car. Zero disables an axis.",
                  wraplength=700).pack(anchor="w")
        row = ttk.Frame(spawn)
        row.pack(fill="x", pady=(5, 0))
        for key, label in zip(slam_settings.SPAWN_KEYS, ("Forward +/- cm", "Lateral +/- cm", "Yaw +/- degrees")):
            cell = ttk.Frame(row)
            cell.pack(side="left", padx=(0, 15))
            ttk.Label(cell, text=label).pack(anchor="w")
            values[key] = tk.StringVar(self.window, value=str(current[key]))
            ttk.Entry(cell, textvariable=values[key], width=15).pack(anchor="w")

        planner = ttk.LabelFrame(panel, text="Autonomous planner", padding=10)
        planner.pack(fill="x", pady=(10, 0))
        ttk.Label(planner, text="Path source for bundled controllers and local controllers with a detected or configured planner input.",
                  wraplength=700).pack(anchor="w")
        self.planner_choice = ttk.Combobox(planner, state="readonly", width=64)
        self.planner_choice.pack(fill="x", pady=(5, 0))
        status = tk.StringVar(self.window)

        def save():
            try:
                configuration = slam_settings.validate_settings({key: float(value.get()) for key, value in values.items()})
                topic = self.planner_choices[self.planner_choice.get()]
                if topic != module_control.autonomous_planner():
                    module_control.save_autonomous_planner(topic)
                slam_settings.save_settings(configuration)
            except (OSError, KeyError, ValueError) as error:
                messagebox.showerror("Sim Settings", str(error), parent=self.window)
            else:
                status.set("Sim settings saved.")

        ttk.Button(panel, text="Save sim settings", command=save).pack(anchor="w", pady=(10, 0))
        ttk.Label(panel, textvariable=status).pack(anchor="w")

    def refresh_planner(self):
        try:
            selected = module_control.autonomous_planner()
            planners = module_control.autonomous_planners(include_explicit=True)
        except (OSError, ValueError, KeyError, TypeError):
            return
        choices = {"Automatic (one live planner)": ""}
        choices.update({f"{label} — {topic}": topic for topic, label in planners.items()})
        if selected not in choices.values():
            choices[f"Unavailable — {selected}"] = selected
        self.planner_choices = choices
        self.planner_choice.configure(values=list(choices))
        self.planner_choice.set(next(label for label, topic in choices.items() if topic == selected))

    def refresh(self, selection=None):
        self.sources = module_control.module_sources()
        aliased = {settings["bundled_id"] for settings in self.sources.values() if settings.get("bundled_id")}
        self.names = sorted((set(self.catalog) | self.sources.keys()) - aliased)
        self.names = [name for name in self.names if name in self.sources or not self.catalog[name].retired]
        self.list.delete(0, "end")
        for name in self.names:
            entry = self.sources.get(name, {})
            status = "removed" if entry.get("hidden") else "local" if entry.get("binary") else "bundled"
            self.list.insert("end", f"{name}  ·  {status}")
        if self.names:
            index = self.names.index(selection) if selection in self.names else 0
            self.list.selection_set(index)
            self.list.see(index)
            self.select()
        else:
            self.fill({}, None, editable=False)
        self.refresh_planner()

    def stock(self, name):
        return self.catalog.get(self.sources.get(name, {}).get("bundled_id", name))

    def form_values(self, name):
        entry = dict(self.sources.get(name, {}), id=name)
        stock = self.stock(name)
        if stock and not entry.get("edited"):
            entry.update(label=stock.label, group=stock.group, topic=stock.topic,
                         dependencies=", ".join(stock.dependencies))
        entry["arguments"] = shlex.join(entry.get("arguments", []))
        return entry

    def select(self, _event=None):
        if self.busy or not self.list.curselection():
            return
        name = self.names[self.list.curselection()[0]]
        self.fill(self.form_values(name), name, editable=False)
        self.status.set("")

    def fill(self, values, selected, *, editable):
        self.selected = selected
        self.editable = editable
        self.pending_import = {kind: values[kind] for kind in ("github", "zip") if values.get(kind)}
        self.pending_manual_runtime = values.get("manual_runtime", {})
        self.manual_source.set(values.get("source", self.pending_manual_runtime.get("source", "")))
        self.refresh_runtime_summary()
        self.input_selection = {key: dict(value) for key, value in values.get("input_settings", {}).items()}
        for source, target in self.input_selection.get("topics", {}).items():
            self.input_selection["topics"][source] = module_inputs.public_input_topic(target)
        self.input_modes = dict(values.get("input_modes", {}))
        self.scanned_inputs = values.get("scanned_inputs", {})
        self.detected_planner_input = values.get("detected_planner_input", "")
        for key, variable in self.variables.items():
            variable.set(values.get(key, ""))
            self.entries[key].configure(state="normal" if editable else "readonly")
        self.module_heading.set(values.get("label") or selected or ("New module" if editable else ""))
        self.update_controller_fields()
        self.views.select(self.details_tab)
        stock = self.stock(selected)
        if stock and stock.name == "zed2i" and not values.get("hidden"):
            self.model_path.set(values.get("yolo_model_path") or "Bundled YOLO26n (FSOCO)")
            self.views.add(self.model_tab, text="Detection model")
        else:
            self.views.hide(self.model_tab)
        self.load_inputs()
        self.update_actions()

    def update_actions(self):
        stock = self.stock(self.selected)
        configured = self.sources.get(self.selected, {}).get("binary")
        selected_settings = self.sources.get(self.selected, {})
        manual_external = (selected_settings.get("manual_runtime") or
                           (selected_settings.get("manual_custom") and not stock)) and not self.pending_import
        buildable = bool(self.pending_import or (not manual_external and (stock or configured)
                                                  and (module_control.ROOT / "bin/dev-build").is_file()))
        enabled = {
            "Add module": True, "Update module": bool(self.selected), "Save": self.editable or self.inputs_dirty,
            "Use bundled build": bool(stock), "Remove module": bool(self.selected), "Build": buildable,
            "Close": True,
        }
        for name, button in self.actions.items():
            button.configure(state="normal" if enabled[name] and not self.busy else "disabled")
        model_enabled = not (self.busy or self.editable or self.inputs_dirty)
        self.choose_model.configure(state="normal" if model_enabled else "disabled")
        self.reset_model.configure(state="normal" if model_enabled and self.sources.get(self.selected, {}).get(
            "yolo_model_path") else "disabled")
        self.list.configure(state="disabled" if self.busy else "normal")
        manual_edit = self.editable and not self.pending_import and not self.busy
        self.source_entry.configure(state="normal" if manual_edit else "readonly")
        self.source_browse.configure(state="normal" if manual_edit else "disabled")
        self.review_dependencies.configure(state="normal" if manual_edit else "disabled")
        self.configure_parameter.configure(state="normal" if self.editable and not self.busy else "disabled")
        self.rollback_version.configure(state="normal" if self.selected and not self.editable and not self.busy
                                        and self.sources.get(self.selected, {}).get("previous_versions") else "disabled")
        configure_inputs = bool(self.selected or self.editable) and not self.busy
        self.add_subscription.configure(state="normal" if configure_inputs else "disabled")
        self.refresh_topics.configure(state="normal" if configure_inputs and not self.input_scan_running else "disabled")
        for widget in (*self.mode_pickers, *self.topic_pickers.values()):
            widget.configure(state="readonly" if configure_inputs else "disabled")
        for button in self.remove_input_buttons:
            button.configure(state="normal" if configure_inputs else "disabled")

    def configure_inputs_tab(self, panel):
        self.input_generation = 0
        self.input_scan_generation = None
        self.input_scan_job = None
        self.input_scan_running = False
        canvas = tk.Canvas(panel, highlightthickness=0, borderwidth=0,
                           background=ttk.Style(panel).lookup("TFrame", "background"))
        self.input_rows = ttk.Frame(canvas)
        window = canvas.create_window((0, 0), window=self.input_rows, anchor="nw")
        self.input_rows.columnconfigure(1, weight=1)
        self.input_rows.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda event: canvas.itemconfigure(window, width=event.width))
        scroll = ttk.Scrollbar(panel, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=scroll.set)
        canvas.grid(row=0, column=0, sticky="nsew")
        scroll.grid(row=0, column=1, sticky="ns")
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(0, weight=1)
        actions = ttk.Frame(panel)
        actions.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        self.add_subscription = ttk.Button(actions, text="Add remap row…", command=self.add_input_topic)
        self.add_subscription.pack(side="left", padx=(0, 6))
        self.refresh_topics = ttk.Button(actions, text="Refresh ROS topics", command=self.queue_input_scan)
        self.refresh_topics.pack(side="left")
        self.input_status = tk.StringVar(panel)
        ttk.Label(actions, textvariable=self.input_status, wraplength=230).pack(side="right", padx=(6, 0))

    def input_context(self):
        settings = dict(self.sources.get(self.selected, {}), **self.pending_import)
        if not self.pending_import and self.editable:
            settings["source"] = self.manual_source.get().strip()
            settings.pop("github", None)
            settings.pop("zip", None)
        settings.update({key: self.variables[key].get().strip() for key in ("topic", "drive_topic", "group")})
        settings.update(input_modes=self.input_modes, input_settings=self.input_selection)
        return settings

    def is_controller(self):
        stock = self.stock(self.selected)
        return (self.variables["group"].get().strip().casefold() == "control"
                or bool(self.variables["drive_topic"].get().strip()) or bool(stock and stock.drives_vehicle))

    def update_controller_fields(self):
        controller = self.is_controller()
        hint = self.fields["planner_input_topic"]
        if self.detected_planner_input:
            hint += f"\nDetected from source: {self.detected_planner_input}"
        self.labels["planner_input_topic"].configure(text=hint)
        for key in ("drive_topic", "planner_input_topic"):
            for field in (self.labels[key], self.entries[key]):
                field.grid() if controller else field.grid_remove()

    def show_inputs(self, _event):
        if hasattr(self, "input_slots") and self.views.select() == str(self.inputs_tab):
            topic = self.variables["planner_input_topic"].get().strip() or self.detected_planner_input
            if self.is_controller() and module_inputs.TOPIC.fullmatch(topic):
                self.input_slots[topic] = module_inputs.PATH
                self.detected_input_slots.add(topic)
            self.render_inputs()
            self.update_actions()
            if (self.selected or self.pending_import) and self.input_scan_generation != self.input_generation:
                self.queue_input_scan()

    def load_inputs(self):
        self.input_generation += 1
        self.input_publishers = {}
        self.inputs_dirty = False
        stock = self.stock(self.selected)
        stock_id = stock.name if stock else None
        settings = self.input_context()
        builtin = stock_id if not (settings.get("standalone") or self.pending_import) else None
        builtin_inputs = module_inputs.BUILTIN_TOPICS.get(builtin, {})
        self.detected_input_slots = set(builtin_inputs)
        self.input_slots = dict(builtin_inputs, **self.scanned_inputs)
        if topic := self.variables["planner_input_topic"].get().strip() or self.detected_planner_input:
            self.input_slots[topic] = module_inputs.PATH
            self.detected_input_slots.add(topic)
        for topic in self.input_selection.get("topics", {}):
            self.input_slots.setdefault(topic, "")
        self.render_inputs()
        self.input_status.set("")

    def render_inputs(self):
        settings = self.input_context()
        stock = self.stock(self.selected)
        modes = module_inputs.capabilities(stock.name if stock else None, settings)
        for child in self.input_rows.winfo_children():
            child.destroy()
        self.topic_pickers = {}
        self.mode_pickers = []
        self.remove_input_buttons = []
        row = 0
        for parameter, mode in modes.items():
            labels = dict(mode["choices"])
            custom_cones = mode is module_inputs.CONE_MODES["input_source"]
            if custom_cones and (topic := self.input_selection.get("topics", {}).get("/map/global_cones")):
                labels["map"] = f"Global cones ({topic})"
            choices = {"Use module default": "", **{label: option for option, label in labels.items()}}
            selected = self.input_selection.get("modes", {}).get(parameter, "")
            options = (*choices, "Custom global cones…") if custom_cones else tuple(choices)
            combo = ttk.Combobox(self.input_rows, values=options, state="readonly")
            combo.set(next((label for label, option in choices.items() if option == selected), "Use module default"))
            ttk.Label(self.input_rows, text=mode["label"]).grid(row=row, column=0, sticky="w", padx=(0, 10), pady=4)
            combo.grid(row=row, column=1, sticky="ew", pady=4)
            combo.bind("<<ComboboxSelected>>",
                       lambda _event, key=parameter, widget=combo, options=choices:
                       self.choose_input_mode(key, widget.get(), options))
            self.mode_pickers.append(combo)
            row += 1
        for source, kind in sorted(self.input_slots.items()):
            if source in (settings["topic"], settings["drive_topic"]):
                continue
            label = module_inputs.INPUT_LABELS.get(source, source)
            ttk.Label(self.input_rows, text=label, wraplength=195).grid(
                row=row, column=0, sticky="w", padx=(0, 10), pady=(4, 0))
            combo = ttk.Combobox(self.input_rows, state="readonly")
            combo.grid(row=row, column=1, sticky="ew", pady=(4, 0))
            if kind:
                ttk.Label(self.input_rows, text=kind, wraplength=380).grid(
                    row=row + 1, column=1, sticky="w", pady=(0, 4))
            self.topic_pickers[source] = combo
            combo.bind("<<ComboboxSelected>>", lambda _event, topic=source: self.choose_input_topic(topic))
            if source not in self.detected_input_slots:
                button = ttk.Button(self.input_rows, text="Remove",
                                    command=lambda topic=source: self.remove_input_topic(topic))
                button.grid(row=row, column=2, padx=(6, 0), sticky="e")
                self.remove_input_buttons.append(button)
            row += 2
        if not row:
            message = "No ROS subscriptions detected." if self.selected or self.editable else "Select a module."
            ttk.Label(self.input_rows, text=message).grid(row=0, column=0, sticky="w")
        for source in self.topic_pickers:
            self.update_topic_picker(source)

    def update_topic_picker(self, source):
        picker = self.topic_pickers[source]
        native = f"Default ({source})"
        selected = self.input_selection.get("topics", {}).get(source)
        outputs = tuple(self.variables[key].get().strip() for key in ("topic", "drive_topic"))
        choices = module_inputs.topic_choices(source, self.input_slots[source], self.input_publishers,
                                             outputs=outputs, controller=self.is_controller())
        extra = (selected,) if selected and selected != source and selected not in choices else ()
        picker.configure(values=(native, *choices, *extra, "Custom topic…"))
        picker.set(selected if selected and selected != source else native)

    def set_input(self, category, key, value):
        choices = self.input_selection.setdefault(category, {})
        if value:
            choices[key] = value
        else:
            choices.pop(key, None)
        self.inputs_dirty = True
        self.update_actions()

    def ask_input_topic(self, source, title, prompt):
        current = self.input_selection.get("topics", {}).get(source, "")
        value = simpledialog.askstring(title, prompt, initialvalue=current, parent=self.window)
        if value is not None:
            value = value.strip()
            if not module_inputs.TOPIC.fullmatch(value):
                messagebox.showerror("Module inputs", "Enter an absolute ROS topic such as /test/landmarks.", parent=self.window)
                return None
            value = module_inputs.public_input_topic(value)
        return value

    def choose_input_mode(self, parameter, label, choices):
        if label in choices:
            self.set_input("modes", parameter, choices[label])
            return
        source = "/map/global_cones"
        topic = self.ask_input_topic(source, "Custom global cones", "Topic publishing cones in the map frame")
        if topic is not None:
            self.set_input("topics", source, "" if topic == source else topic)
            self.set_input("modes", parameter, "map")
        self.render_inputs()
        self.update_actions()

    def choose_input_topic(self, source):
        value = self.topic_pickers[source].get()
        if value == "Custom topic…":
            value = self.ask_input_topic(source, "Custom topic", "Topic to subscribe to")
            if value is None:
                self.update_topic_picker(source)
                return
        self.set_input("topics", source, "" if value == source or value.startswith("Default (") else value)
        self.render_inputs()
        self.update_actions()

    def add_input_topic(self):
        source = simpledialog.askstring("Add remap row", "Original topic the module already subscribes to",
                                        parent=self.window)
        if source is None:
            return
        source = source.strip()
        if not module_inputs.TOPIC.fullmatch(source) or source in tuple(
                self.variables[key].get().strip() for key in ("topic", "drive_topic")):
            messagebox.showerror("Module inputs", "Enter an absolute subscription topic.", parent=self.window)
            return
        self.input_slots.setdefault(source, self.input_publishers.get(source, module_inputs.BUILTIN_PUBLISHERS.get(source, "")))
        self.inputs_dirty = True
        self.render_inputs()
        self.update_actions()
        self.topic_pickers[source].focus_set()

    def remove_input_topic(self, source):
        self.input_slots.pop(source, None)
        self.set_input("topics", source, "")
        self.render_inputs()
        self.update_actions()

    def queue_input_scan(self):
        self.input_scan_generation = self.input_generation
        self.input_scan_job = self.input_generation
        self.input_status.set("Looking for ROS topics…")
        self.start_input_scan()

    def start_input_scan(self):
        if self.input_scan_running or self.input_scan_job != self.input_generation:
            return
        generation = self.input_scan_job
        self.input_scan_job = None
        self.input_scan_running = True
        self.refresh_topics.configure(state="disabled")
        settings = self.input_context()
        selected = self.selected
        imported = settings.get("github") or settings.get("zip") or {}
        source = imported.get("package_source") or imported.get("source") or settings.get("source")
        binary = self.variables["binary"].get().strip()
        results = Queue()

        def work():
            scanned, modes, outputs, live, publishers, process = {}, {}, {}, {}, {}, {}
            metadata = {}
            try:
                folder = Path(source) if source else None
                if folder is None and binary:
                    roots, installed = github_modules.manual_package_locations(binary)
                    folder = next((path for path in [*roots, *installed] if (path / "package.xml").is_file()), None)
                if folder and (folder / "package.xml").is_file():
                    scanned, modes, outputs = module_inputs.scan_topics(folder)
                    metadata = github_modules.module_metadata(folder)
            except (OSError, TypeError, ValueError):
                pass
            try:
                from session import running_session

                active = running_session()
                domain = int(active.get("ros_domain_id", os.environ.get("ROS_DOMAIN_ID", "46"))
                             if active else os.environ.get("ROS_DOMAIN_ID", "46"))
                if active and selected:
                    report = Path(active["log"]) / "module-status.json"
                    if report.is_file():
                        process = json.loads(report.read_text()).get(selected, {})
                routed_drive = ""
                if process.get("group") and settings["drive_topic"]:
                    routed_drive = process.get("drive_output", "/drive")
                live, publishers = module_inputs.live_inputs(settings["topic"], settings["drive_topic"], domain,
                                                            routed_drive=routed_drive)
            except Exception:
                results.put((scanned, modes, outputs, metadata, live, publishers, process, "Live ROS topics unavailable."))
            else:
                results.put((scanned, modes, outputs, metadata, live, publishers, process, ""))

        def finish():
            try:
                scanned, modes, outputs, metadata, live, publishers, process, error = results.get_nowait()
            except Empty:
                self.window.after(100, finish)
                return
            self.input_scan_running = False
            if generation == self.input_generation:
                if self.editable:
                    for key in ("topic", "drive_topic", "planner_input_topic"):
                        declared = metadata.get(key, "")
                        if module_inputs.TOPIC.fullmatch(declared) and not self.variables[key].get().strip():
                            self.variables[key].set(declared)
                    topic, drive = module_inputs.output_defaults(outputs)
                    if self.variables["group"].get().strip().casefold() == "custom":
                        if drive:
                            self.variables["group"].set("Control")
                        elif outputs.get(topic) == module_inputs.PATH:
                            self.variables["group"].set("PathPlanning")
                    if self.is_controller() and drive and not self.variables["drive_topic"].get().strip():
                        self.variables["drive_topic"].set(drive)
                    if topic and not self.variables["topic"].get().strip():
                        self.variables["topic"].set(topic if self.is_controller() or topic != "/drive" else drive)
                if scanned:
                    detected = module_inputs.planner_subscription(scanned)
                    if detected != self.detected_planner_input and selected and not self.editable:
                        self.inputs_dirty = True
                    self.detected_planner_input = detected
                self.update_controller_fields()
                saved = self.sources.get(self.selected, {}).get("input_settings", {})
                original = {target: source for source, target in saved.get("topics", {}).items()}
                source_path = self.variables["planner_input_topic"].get().strip() or self.detected_planner_input
                if source_path and process.get("path_topic"):
                    original.setdefault(process["path_topic"], source_path)
                live = {original.get(topic, topic): kind for topic, kind in live.items()}
                self.detected_input_slots.update(scanned)
                self.detected_input_slots.update(live)
                self.input_slots.update(scanned)
                self.input_slots.update(live)
                self.input_modes.update(modes)
                self.input_publishers = publishers
                self.render_inputs()
                self.input_status.set(error)
                self.update_actions()
            self.start_input_scan()

        Thread(target=work, daemon=True).start()
        self.window.after(100, finish)

    def input_fields(self):
        values = {key: value for key, value in self.input_selection.items() if value}
        stock = self.stock(self.selected)
        module_inputs.selections(dict(self.input_context(), input_settings=values), stock.name if stock else None)
        publishers = dict(module_inputs.BUILTIN_PUBLISHERS, **self.input_publishers)
        for source, target in values.get("topics", {}).items():
            kind = self.input_slots.get(source, "")
            if "/msg/" in kind and target in publishers and publishers[target] != kind:
                raise ValueError(f"{target} publishes {publishers[target]}. {source} needs {kind}.")
        return {"input_settings": values, "input_modes": self.input_modes, "scanned_inputs": self.input_slots,
                "detected_planner_input": self.detected_planner_input}

    def save_inputs(self):
        try:
            entry = dict(self.sources.get(self.selected, {}))
            for key, value in self.input_fields().items():
                if value:
                    entry[key] = value
                else:
                    entry.pop(key, None)
        except (OSError, ValueError, KeyError, TypeError) as error:
            messagebox.showerror("Module inputs", str(error), parent=self.window)
            return
        saved = self.commit(dict(self.sources, **{self.selected: entry}), self.selected)
        if saved:
            self.views.select(self.inputs_tab)
        return saved

    def choose_workflow(self, title):
        dialog = tk.Toplevel(self.window)
        dialog.title(title)
        dialog.transient(self.window)
        panel = ttk.Frame(dialog, padding=12)
        panel.pack(fill="both", expand=True)
        choice = None

        def select(value):
            nonlocal choice
            choice = value
            dialog.destroy()

        for label in ("Manually", "GitHub link", "ZIP file", "Cancel"):
            ttk.Button(panel, text=label, command=lambda value=label: select(value)).pack(side="left", padx=4)
        dialog.grab_set()
        self.window.wait_window(dialog)
        self.window.grab_set()
        return choice

    def add(self):
        method = self.choose_workflow("Add module")
        if method == "Manually":
            self.list.selection_clear(0, "end")
            self.fill({"group": "Custom"}, None, editable=True)
            self.entries["id"].focus_set()
        elif method == "GitHub link":
            self.github(None)
        elif method == "ZIP file":
            self.choose_zip(None)

    def update(self):
        name = self.selected
        method = self.choose_workflow("Update module")
        if method == "Manually":
            self.fill(self.form_values(name), name, editable=True)
            self.entries["id"].focus_set()
        elif method == "GitHub link":
            self.github(name)
        elif method == "ZIP file":
            self.choose_zip(name)

    def browse(self, key):
        if not self.editable or self.busy:
            return
        path = filedialog.askopenfilename(parent=self.window, initialdir=self.workspace)
        if path:
            old_binary = self.variables[key].get()
            changed_binary = key == "binary" and path != old_binary
            self.variables[key].set(path)
            if changed_binary:
                prior_setup = module_inputs.executable_setup(old_binary) if old_binary else None
                active_setup = self.variables["setup"].get()
                if not active_setup or active_setup == str(prior_setup):
                    setup = module_inputs.executable_setup(path)
                    self.variables["setup"].set(str(setup) if setup else "")
                self.pending_import = {}
                self.pending_manual_runtime = {}
                self.manual_source.set("")
                self.refresh_runtime_summary()
                self.scanned_inputs = {}
                self.detected_planner_input = ""
                self.update_controller_fields()
                self.load_inputs()
                self.queue_input_scan()
                self.update_actions()
            elif key == "setup" and path != old_binary:
                self.pending_manual_runtime = {}
                self.refresh_runtime_summary()

    def refresh_runtime_summary(self):
        imported = next(iter(self.pending_import.values()), {})
        runtime = self.pending_manual_runtime or imported.get("runtime", {})
        if runtime:
            self.runtime_summary.set(f"Profile: {runtime.get('dependency_profile', 'default')}\n"
                                     f"Virtual environment: {runtime.get('venv', 'not available')}\n"
                                     f"Build: {runtime.get('build', '')}\n"
                                     f"Runtime setup: {runtime.get('setup', '')}\n"
                                     f"Log: {runtime.get('log', '')}\n"
                                     "Private dependencies take precedence over bundled torch.")
        else:
            self.runtime_summary.set("Save scans the source and installed package and opens mandatory dependency review when the private virtual environment is missing or stale. Import names are hints only. External builds remain user-owned; choose a new executable via Update module.")

    def choose_manual_source(self):
        folder = filedialog.askdirectory(parent=self.window, initialdir=self.manual_source.get() or self.workspace)
        if folder:
            self.manual_source.set(folder)
            self.pending_manual_runtime = {}
            self.refresh_runtime_summary()
            self.queue_input_scan()

    def review_manual_dependencies(self, *, scan=None, save_after=False):
        binary = self.variables["binary"].get().strip()
        setup = self.variables["setup"].get().strip()
        original_source = self.manual_source.get().strip()
        source = original_source
        if not binary or not Path(binary).is_file():
            messagebox.showerror("Dependencies", "Choose the module executable first.", parent=self.window)
            return
        try:
            if scan is None:
                scan = github_modules.scan_manual_dependencies(binary, source)
            if not source and scan["sources"]:
                source = scan["sources"][0]
                scan = github_modules.scan_manual_dependencies(binary, source)
            signature = github_modules.manual_runtime_signature(binary, setup, source, scan)
        except (OSError, ValueError) as error:
            messagebox.showerror("Dependencies", str(error), parent=self.window)
            return
        dialog = tk.Toplevel(self.window)
        dialog.title("Review module dependencies")
        dialog.transient(self.window)
        panel = ttk.Frame(dialog, padding=12)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="Safe declared base requirements are preselected for your review. Optional profiles and extras are not selected automatically. Import-name hints never become install requests. Pip resolves selected wheels and transitive dependencies. A fresh private venv preserves the external source and previous runtime; Cancel leaves the current registration unchanged.", wraplength=660).pack(anchor="w")
        choices = tk.Listbox(panel, selectmode="multiple", exportselection=False, width=88, height=9)
        choices.pack(fill="both", expand=True, pady=6)
        prior = self.pending_manual_runtime or self.sources.get(self.selected, {}).get("manual_runtime", {})
        previous = prior.get("requirements", [])
        candidates = sorted(set(scan["requirements"]) | set(previous))
        for index, req in enumerate(candidates):
            origins = scan["requirements"].get(req, ["previous private runtime"])
            choices.insert("end", f"{req}  —  {', '.join(origins)}")
            if req in scan["base_requirements"]:
                choices.selection_set(index)
        ttk.Label(panel, text="Additional explicitly reviewed PEP 508 requirements (one per line; no URLs or pip flags)").pack(anchor="w")
        extra = tk.Text(panel, height=3, width=88)
        extra.pack(fill="x")
        ttk.Label(panel, text="Dependency profile").pack(anchor="w")
        profile = ttk.Combobox(panel, values=("default", "cpu", "gpu"), state="readonly")
        profile.set(prior.get("dependency_profile", "default"))
        profile.pack(anchor="w")
        detail = tk.Text(panel, height=9, width=88, wrap="word")
        detail.pack(fill="both", expand=True, pady=6)
        detail.insert("1.0", "Sources: " + ", ".join(scan["sources"]) + "\nInstalled package: " + ", ".join(scan["installed"])
                      + "\nStatic imports (informational): " + ", ".join(scan["imports"])
                      + "\nModels: " + ", ".join(scan["models"]) + "\n" + "\n".join(scan["warnings"]))
        detail.configure(state="disabled")
        selected = None

        def approve():
            nonlocal selected
            try:
                requirements = [candidates[index] for index in choices.curselection()]
                requirements.extend(github_modules.validated_requirement(line) for line in extra.get("1.0", "end").splitlines() if line.strip())
            except ValueError as error:
                messagebox.showerror("Dependencies", str(error), parent=dialog)
                return
            selected = (requirements, profile.get())
            dialog.destroy()

        ttk.Button(panel, text="Prepare selected requirements and check runtime", command=approve).pack(anchor="e")
        ttk.Button(panel, text="Cancel", command=dialog.destroy).pack(anchor="e")
        dialog.grab_set()
        self.window.wait_window(dialog)
        self.window.grab_set()
        if selected is None:
            return
        requirements, device = selected
        log_dir = self.workspace / "build" / "manual-runtime"
        log_dir.mkdir(parents=True, exist_ok=True)
        log = log_dir / f"runtime-{time.time_ns()}.log"

        def complete(result):
            if (self.variables["binary"].get().strip(), self.variables["setup"].get().strip(), self.manual_source.get().strip()) != (binary, setup, original_source):
                self.status.set("Module fields changed during preparation. Previous registration remains unchanged; Save to review again.")
                return
            latest = github_modules.scan_manual_dependencies(binary, source)
            if not github_modules.manual_runtime_current(result, binary, setup, source, latest):
                self.status.set("Module source or build changed during preparation. Previous registration remains unchanged; Save to review again.")
                return
            self.pending_manual_runtime = result
            self.manual_source.set(source)
            self.refresh_runtime_summary()
            if save_after:
                self.save()
            else:
                self.status.set(f"Private venv checked. Save to select it: {log}")

        self.background("Preparing private module dependencies…", log,
                        lambda: github_modules.prepare_manual_runtime(module_control.ROOT, self.workspace, binary, setup,
                                                                      source, requirements, device, log, hints=scan["imports"], signature=signature),
                        complete, title="Module dependencies")

    def configure_runtime_parameter(self):
        name = simpledialog.askstring("ROS parameter", "Exact parameter name used by the module (e.g. model_path)", parent=self.window)
        if not name:
            return
        if not module_inputs.PARAMETER.fullmatch(name):
            messagebox.showerror("ROS parameter", "Enter a valid ROS parameter name.", parent=self.window)
            return
        if messagebox.askyesno("ROS parameter", "Select a model or other parameter file?", parent=self.window):
            path = filedialog.askopenfilename(parent=self.window, initialdir=self.manual_source.get() or self.workspace)
            if not path:
                return
            runtime = next(iter(self.pending_import.values()), {}).get("runtime", {})
            value = path if runtime.get("entrypoint_kind") == "launch" else json.dumps(path)
        else:
            value = simpledialog.askstring("ROS parameter", "Parameter value (ROS YAML scalar, e.g. true, 12, or a quoted string)", parent=self.window)
            if value is None:
                return
        try:
            args = shlex.split(self.variables["arguments"].get())
        except ValueError as error:
            messagebox.showerror("ROS parameter", str(error), parent=self.window)
            return
        if any(arg.startswith(name + ":=") or (":" + name + ":=") in arg for arg in args):
            messagebox.showerror("ROS parameter", "This parameter is already in Command arguments; edit its existing value there.", parent=self.window)
            return
        runtime = next(iter(self.pending_import.values()), {}).get("runtime", {})
        if runtime.get("entrypoint_kind") == "launch":
            args.append(f"{name}:={value}")
        else:
            args.extend(["--ros-args", "-p", f"{name}:={value}", "--"])
        self.variables["arguments"].set(shlex.join(args))

    def rollback_runtime(self):
        name = self.selected
        current = self.sources.get(name, {})
        history = current.get("previous_versions", [])
        if not history:
            return
        choices = "\n".join(f"{i + 1}: {entry.get('binary', 'Bundled')} | {entry.get('setup', '')}" for i, entry in enumerate(history))
        selected = simpledialog.askinteger("Restore module version", choices + "\nChoose version number", minvalue=1, maxvalue=len(history), parent=self.window)
        if selected is None:
            return
        restored = dict(history[selected - 1])
        restored["previous_versions"] = github_modules.version_history(current, history[:selected - 1] + history[selected:])
        restored["revision"] = time.time_ns()
        if messagebox.askyesno("Restore module version", "Restore this saved registration? External files are not copied or changed.", parent=self.window):
            self.commit(dict(self.sources, **{name: restored}), name)

    def browse_model(self):
        name = self.selected
        stock = self.stock(name)
        previous = self.sources.get(name, {}).get("yolo_model_path")
        initial = Path(previous).parent if previous else Path.home() / "Downloads"
        path = filedialog.askopenfilename(
            parent=self.window, title="Choose ZED detection model",
            initialdir=initial if initial.is_dir() else self.workspace,
            filetypes=[("ONNX models", ("*.onnx", "*.ONNX"))],
        )
        if not path:
            return
        directory = self.workspace / "build/zed-model"
        log = directory / f"verify-{time.time_ns()}.log"

        def verify():
            candidate = Path(path).expanduser()
            if not candidate.is_file() or candidate.suffix.lower() != ".onnx":
                raise ValueError("Choose an ONNX model file.")
            directory.mkdir(parents=True, exist_ok=True)
            with log.open("w", encoding="utf-8") as output:
                subprocess.run(["bash", stock.script, "--verify-model", candidate],
                               stdout=output, stderr=subprocess.STDOUT, check=True, timeout=60)
            return str(candidate)

        self.background("Checking the ZED detection model…", log, verify,
                        lambda model: self.save_model(name, model), title="Model check")

    def save_model(self, name, path):
        entry = dict(self.sources.get(name, {}))
        if path:
            entry.update(yolo_model_path=path, revision=time.time_ns())
        else:
            entry.pop("yolo_model_path", None)
            if entry.keys() == {"revision"}:
                entry.clear()
        sources = dict(self.sources)
        if entry:
            sources[name] = entry
        else:
            sources.pop(name, None)
        if self.commit(sources, name):
            self.views.select(self.model_tab)
            self.status.set("Detection model saved. ZED will reload it if running.")

    @staticmethod
    def moved_dependencies(sources, old, new):
        updated = {}
        for key, entry in sources.items():
            depends = [value.strip() for value in entry.get("dependencies", "").split(",")]
            if old in depends:
                entry = dict(entry, dependencies=", ".join(new if value == old else value for value in depends))
            updated[key] = entry
        return updated

    def save(self):
        if self.busy:
            return
        if not self.editable:
            return self.save_inputs()
        values = {key: field.get().strip() for key, field in self.variables.items()}
        name = values.pop("id")
        previous = self.selected
        stock = self.stock(previous)
        if name != previous and (name in self.names or (name in self.catalog and (not stock or stock.name != name))):
            messagebox.showerror("Module Settings", "That module ID already exists.", parent=self.window)
            return
        try:
            values["arguments"] = shlex.split(values["arguments"])
            values.update({key: value for key, value in self.input_fields().items() if value})
        except (ValueError, KeyError, TypeError) as error:
            messagebox.showerror("Module Settings", str(error), parent=self.window)
            return
        values.update(revision=time.time_ns(), edited=True)
        if stock and stock.name != name:
            values["bundled_id"] = stock.name
        previous_settings = self.sources.get(previous, {})
        if stock and stock.name == "zed2i" and previous_settings.get("yolo_model_path"):
            values["yolo_model_path"] = previous_settings["yolo_model_path"]
        if values["binary"] == previous_settings.get("binary"):
            for field in ("source", "standalone"):
                if field in previous_settings:
                    values[field] = previous_settings[field]
        if values["binary"]:
            for imported in self.pending_import.values():
                runtime = imported.get("runtime", {})
                if runtime.get("entrypoints") and (runtime["entrypoints"].get(runtime.get("entrypoint")) != values["binary"]
                        or runtime.get("setup") != values["setup"]):
                    messagebox.showerror("Module Settings", "This imported build's entrypoint/setup has changed. Use Browse to switch to a manual executable, or reimport the source.", parent=self.window)
                    return
            values.update(self.pending_import)
            if "zip" in self.pending_import:
                values["standalone"] = True
            if not self.pending_import:
                values["manual_custom"] = True
                source = self.manual_source.get().strip()
                if source:
                    if not Path(source).is_absolute() or not Path(source).is_dir():
                        messagebox.showerror("Module Settings", "Choose an existing absolute source folder.", parent=self.window)
                        return
                    values["source"] = source
                else:
                    values.pop("source", None)
                runtime = self.pending_manual_runtime
                try:
                    binary_path = Path(values["binary"])
                    if not binary_path.is_absolute() or not binary_path.is_file() or not os.access(binary_path, os.X_OK):
                        raise ValueError("Choose an existing absolute module executable.")
                    if values["setup"] and (not Path(values["setup"]).is_absolute() or not Path(values["setup"]).is_file()):
                        raise ValueError("Choose an existing absolute ROS setup script.")
                    scan = github_modules.scan_manual_dependencies(values["binary"], source)
                    if not github_modules.manual_runtime_current(runtime, values["binary"], values["setup"], source, scan):
                        # Nothing is written to module-sources until a reviewed, checked
                        # candidate exists. Cancel/failure therefore preserves the old config.
                        self.review_manual_dependencies(scan=scan, save_after=True)
                        return
                except (OSError, ValueError) as error:
                    messagebox.showerror("Module dependencies", str(error), parent=self.window)
                    return
                values["manual_runtime"] = runtime
        previous_history = previous_settings.get("previous_versions", [])
        if previous_settings and previous == name and any(previous_settings.get(key) != values.get(key)
                for key in ("binary", "setup", "manual_runtime", "github", "zip")):
            values["previous_versions"] = github_modules.version_history(previous_settings)
        elif previous_history and previous == name:
            values["previous_versions"] = previous_history
        sources = self.sources.copy()
        rename = (previous, name) if previous and previous != name else None
        if rename:
            sources.pop(previous, None)
        sources[name] = values
        if rename:
            sources = self.moved_dependencies(sources, *rename)
        self.commit(sources, name, rename=rename)

    def remove(self):
        name = self.selected
        if not messagebox.askyesno("Remove module", f"Remove {name} from System Manager?", parent=self.window):
            return
        sources = self.sources.copy()
        sources.pop(name, None)
        stock = self.stock(name)
        if stock and not stock.retired:
            sources[stock.name] = {"hidden": True}
        self.commit(sources, stock.name if stock else None)

    def restore(self):
        stock = self.stock(self.selected)
        if stock:
            sources = self.sources.copy()
            sources.pop(self.selected, None)
            modes = module_inputs.capabilities(stock.name, {})
            topics = module_inputs.BUILTIN_TOPICS.get(stock.name, {})
            saved = self.input_selection
            inputs = {
                "modes": {name: value for name, value in saved.get("modes", {}).items()
                          if value in modes.get(name, {}).get("choices", {})},
                "topics": {name: value for name, value in saved.get("topics", {}).items() if name in topics},
            }
            if any(inputs.values()):
                sources[stock.name] = {"input_settings": inputs}
            model = self.sources.get(self.selected, {}).get("yolo_model_path")
            if stock.name == "zed2i" and model:
                sources.setdefault(stock.name, {})["yolo_model_path"] = model
            rename = (self.selected, stock.name) if self.selected != stock.name else None
            if rename:
                sources = self.moved_dependencies(sources, *rename)
            self.commit(sources, stock.name, rename=rename)

    def commit(self, sources, selection, *, rename=None):
        try:
            module_control.save_module_sources(sources, expected=self.sources, rename=rename)
        except (OSError, TypeError, ValueError, KeyError) as error:
            messagebox.showerror("Module Settings", str(error), parent=self.window)
            return False
        self.refresh(selection)
        self.changed(schedule=False)
        self.status.set("Module settings saved.")
        return True

    def source_folder(self):
        name = self.selected
        settings = self.sources.get(name, {})
        if self.editable and self.manual_source.get().strip():
            folder = Path(self.manual_source.get().strip())
            if folder.is_dir():
                return folder
        imported = (self.pending_import.get("github") or self.pending_import.get("zip")
                    or settings.get("github") or settings.get("zip"))
        if imported:
            source = Path(imported["source"])
            package = Path(imported.get("package_source", source))
            return package if package.is_dir() else source
        if settings.get("source"):
            folder = Path(settings["source"])
            if folder.is_dir():
                return folder
        stock = self.stock(name)
        executable = Path(settings.get("binary") or (stock.binary if stock else ""))
        if executable.is_absolute():
            resolved = executable.resolve()
            for folder in resolved.parents:
                if (folder / "package.xml").is_file():
                    return folder
            parts = executable.parts
            if len(parts) > 3 and parts[-3] == "lib":
                package = parts[-2]
                systems = self.workspace / "Simulation/Systems"
                roots = [systems / area for area in ("Perception", "SLAM", "PathPlanning", "Control")]
                for parent in executable.parents:
                    if parent.name == "install":
                        roots.insert(0, parent.parent / "src")
                        break
                for root in roots:
                    for manifest in root.rglob("package.xml"):
                        try:
                            if ET.parse(manifest).findtext("name") == package:
                                return manifest.parent
                        except (OSError, ET.ParseError):
                            continue
        if stock:
            try:
                folder = (self.workspace / stock.script.relative_to(module_control.ROOT)).parent
                if folder.is_dir():
                    return folder
            except ValueError:
                pass
        if executable.is_absolute():
            if repo := next((parent for parent in executable.resolve().parents if (parent / ".git").exists()), None):
                return repo
            if executable.parent.is_dir():
                return executable.parent
        raise ValueError("No source folder found for the selected module.")

    def open_source(self):
        try:
            directory = self.source_folder()
            if os.environ.get("ASURT_PROFILE") == "windows" and os.environ.get("DISPLAY") in (":1", ":1.0"):
                subprocess.Popen(["thunar", str(directory)])
            elif (os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP")
                    or os.environ.get("ASURT_PROFILE") == "windows"):
                path = subprocess.check_output(["wslpath", "-w", str(directory)], text=True, timeout=5).strip()
                explorer = shutil.which("explorer.exe")
                if not explorer:
                    root = os.environ.get("SystemRoot", r"C:\Windows")
                    explorer = subprocess.check_output(["wslpath", "-u", root + r"\explorer.exe"],
                                                       text=True, timeout=5).strip()
                subprocess.Popen([explorer, path])
            else:
                subprocess.Popen(["xdg-open", str(directory)])
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            messagebox.showerror("Open selected source", str(error), parent=self.window)

    def github(self, name):
        previous = self.sources.get(name, {}).get("github")
        value = simpledialog.askstring("GitHub module", "GitHub repository link",
                                       initialvalue=previous["link"] if previous else "", parent=self.window)
        if value:
            self.build_github(name, value, previous)

    def build_github(self, name, value, previous, *, rebuild=False):
        profile = (previous or {}).get("runtime", {}).get("dependency_profile", "default")
        if not rebuild:
            profile = self.choose_dependency_profile(profile)
            if profile is None:
                return
        log_dir = self.workspace / "build" / "github"
        log_dir.mkdir(parents=True, exist_ok=True)
        log = log_dir / f"build-{time.time_ns()}.log"
        self.background(
            "Fetching source, checking dependencies and building…", log,
            lambda: github_modules.import_module(module_control.ROOT, self.workspace, value, log, previous,
                                                 rebuild=rebuild, dependency_profile=profile),
            lambda result: self.review_import(name, result, log, "github", rebuild=rebuild),
        )

    def choose_zip(self, name):
        initial = Path.home() / "Downloads"
        windows_users = Path("/mnt/c/Users")
        if (os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP")) and windows_users.is_dir():
            initial = windows_users
        archive = filedialog.askopenfilename(
            parent=self.window, title="Choose module ZIP file",
            initialdir=initial if initial.is_dir() else self.workspace,
            filetypes=[("ZIP archives", ("*.zip", "*.ZIP"))],
        )
        if archive:
            self.build_zip(name, archive)

    def build_zip(self, name, archive=None):
        rebuild = archive is None
        previous = self.pending_import.get("zip") if rebuild else None
        profile = (previous or self.sources.get(name, {}).get("zip", {})).get("runtime", {}).get("dependency_profile", "default")
        if not rebuild:
            profile = self.choose_dependency_profile(profile)
            if profile is None:
                return
        log_dir = self.workspace / "build" / "zip"
        log_dir.mkdir(parents=True, exist_ok=True)
        log = log_dir / f"build-{time.time_ns()}.log"
        status = ("Checking dependencies and building…" if rebuild
                  else "Extracting ZIP, checking dependencies and building…")
        self.background(
            status, log,
            lambda: github_modules.import_zip(module_control.ROOT, self.workspace, archive, log, previous=previous,
                                               dependency_profile=profile),
            lambda result: self.review_import(name, result, log, "zip", rebuild=rebuild),
        )

    def choose_dependency_profile(self, initial):
        dialog = tk.Toplevel(self.window)
        dialog.title("Module Python dependencies")
        dialog.transient(self.window)
        panel = ttk.Frame(dialog, padding=12)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="Use the module's default requirements, explicitly select CPU, or choose GPU if the module provides GPU requirements.",
                  wraplength=420).pack(anchor="w", pady=(0, 8))
        choice = ttk.Combobox(panel, values=("default", "cpu", "gpu"), state="readonly")
        choice.set(initial if initial in ("default", "cpu", "gpu") else "default")
        choice.pack(fill="x")
        selected = None

        def confirm():
            nonlocal selected
            selected = choice.get()
            dialog.destroy()

        ttk.Button(panel, text="Build", command=confirm).pack(anchor="e", pady=(8, 0))
        dialog.grab_set()
        self.window.wait_window(dialog)
        self.window.grab_set()
        return selected

    def review_import(self, name, result, log, source_kind, *, rebuild):
        executables = result["executables"]
        existing = self.form_values(name) if name else {}
        runtime = result.get("runtime", {})
        old_runtime = existing.get(source_kind, {}).get("runtime", {})
        old_binary = Path(existing.get("binary", ""))
        preferred = "/".join((old_binary.parent.name, old_binary.name))
        if name and not existing.get("binary") and self.stock(name):
            old_binary = Path(self.stock(name).binary)
            preferred = "/".join((old_binary.parent.name, old_binary.name))
        prior_entrypoint = old_runtime.get("entrypoint", preferred)
        key = prior_entrypoint if prior_entrypoint in executables else None
        if not key and runtime.get("preferred_entrypoint") in executables:
            key = runtime["preferred_entrypoint"]
        if not key and len(executables) == 1:
            key = next(iter(executables))
        if not key:
            key = self.choose_executable(executables)
        if not key:
            self.status.set(f"The build is available. Executable selection cancelled. See {log}")
            return
        binary, folder = executables[key]
        fields = {field: existing.get(field, "") for field in self.fields} if name else (
            github_modules.inferred_fields(key.split("/", 1)[0], folder))
        if not name and fields["id"] in self.names:
            original = fields["id"]
            index = 2
            while f"{original}_{index}" in self.names:
                index += 1
            fields["id"] = f"{original}_{index}"
        fields.update(binary=str(binary), setup=str(result["setup"]))
        fields[source_kind] = dict(result[source_kind], package_source=str(folder), runtime=dict(
            runtime, entrypoint=key, entrypoint_kind="launch" if "/launch/" in key else "executable",
            launch_sim_time=key in runtime.get("launch_sim_time", [])))
        fields["scanned_inputs"], fields["input_modes"], outputs = module_inputs.scan_topics(folder)
        if "/launch/" in key and "ackermann_msgs/msg/AckermannDriveStamped" in outputs.values():
            raise ValueError("The selected package publishes a drive command. Choose an executable so controller safety remaps can be applied.")
        if not name:
            topic, drive = module_inputs.output_defaults(outputs)
            if fields.get("group", "").casefold() == "custom" and outputs.get(topic) == module_inputs.PATH:
                fields["group"] = "PathPlanning"
            if fields.get("group", "").casefold() == "control":
                fields["drive_topic"] = fields.get("drive_topic") or drive
            if not fields.get("topic"):
                fields["topic"] = topic if fields.get("drive_topic") or topic != "/drive" else drive
        fields["detected_planner_input"] = module_inputs.planner_subscription(fields["scanned_inputs"])
        if rebuild and not fields["input_modes"]:
            fields["input_modes"] = existing.get("input_modes", {})
        choices = dict(existing.get("input_settings", {}))
        choices["modes"] = {key: value for key, value in choices.get("modes", {}).items()
                            if value in fields["input_modes"].get(key, {}).get("choices", {})}
        fields["input_settings"] = {key: value for key, value in choices.items() if value}
        if name is None:
            self.list.selection_clear(0, "end")
        self.fill(fields, name, editable=True)
        self.status.set(f"Build complete. Review the module fields and save. Log at {log}")
        if result["changes"]:
            messagebox.showinfo("GitHub changes", result["changes"][-2800:], parent=self.window)
        if rebuild and name and key == prior_entrypoint:
            self.save()

    def choose_executable(self, executables):
        dialog = tk.Toplevel(self.window)
        dialog.title("Choose ROS entrypoint")
        dialog.transient(self.window)
        panel = ttk.Frame(dialog, padding=12)
        panel.pack(fill="both", expand=True)
        choice = ttk.Combobox(panel, values=list(executables), state="readonly", width=55)
        preferred = next((key for key in executables if key.split("/", 1)[1] == key.split("/", 1)[0] + "_node"),
                         next(iter(executables)))
        choice.set(preferred)
        choice.pack(fill="x")
        selection = None

        def use_selection():
            nonlocal selection
            selection = choice.get()
            dialog.destroy()

        ttk.Button(panel, text="Use entrypoint", command=use_selection).pack(anchor="e", pady=(8, 0))
        dialog.grab_set()
        self.window.wait_window(dialog)
        self.window.grab_set()
        return selection

    def build(self):
        if self.inputs_dirty and not self.editable and not self.save_inputs():
            return
        stock = self.stock(self.selected)
        if git := self.pending_import.get("github"):
            self.build_github(self.selected, git["link"], git, rebuild=True)
            return
        if "zip" in self.pending_import:
            self.build_zip(self.selected)
            return
        try:
            folder = self.source_folder()
            manifest = folder / "package.xml"
            if not manifest.is_file() and stock and stock.name == "planning_goal_pose":
                self.build_goal_pose(folder / "classical_goal.py")
                return
            package = ET.parse(manifest).findtext("name", "").strip()
            if not package:
                raise ValueError(f"No ROS package name was found in {manifest}.")
        except (OSError, ValueError, ET.ParseError, SyntaxError) as error:
            messagebox.showerror("Module build", str(error), parent=self.window)
            return
        root = module_control.ROOT
        log = self.workspace / "build" / package / "build-output.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        if os.environ.get("ASURT_PORTABLE"):
            command = ["bash", str(root / "bin/asurt"), "dev-build"]
        else:
            command = ["bash", str(root / "Simulation/CARLA/Launchers/ros-parity-env.sh"),
                       "bash", str(root / "bin/dev-build")]
        name = self.selected

        def work():
            with log.open("w", encoding="utf-8") as output:
                github_modules.run_command([*command, "--source", str(folder), package, name], output,
                    env=dict(os.environ, ASURT_ROOT=str(root), ASURT_WORKSPACE=str(self.workspace)))

        def complete(_result):
            self.refresh(name)
            self.changed(schedule=False)
            self.status.set(f"Using the local build for {name}.")

        self.background(f"Building {package}…", log, work, complete)

    def build_goal_pose(self, source):
        compile(source.read_bytes(), str(source), "exec")
        name = self.selected
        builds = self.workspace / "build" / name
        builds.mkdir(parents=True, exist_ok=True)
        binary = Path(tempfile.mkdtemp(prefix="build-", dir=builds)) / "classical_goal"
        shutil.copyfile(source, binary)
        binary.chmod(0o755)
        current = self.sources.get(name, {})
        settings = dict(current, binary=str(binary), source=str(source.parent), standalone=True,
                        revision=time.time_ns(), setup="", arguments=current.get("arguments") or
                        ["--ros-args", "-p", "use_sim_time:=true"])
        settings.pop("hidden", None)
        self.commit(dict(self.sources, **{name: settings}), name)

    def background(self, status, log, work, complete, *, title="Module build"):
        if self.busy:
            return
        self.busy = True
        self.update_actions()
        self.status.set(status)
        results = Queue()

        def run():
            try:
                results.put((work(), None))
            except Exception as error:
                results.put((None, error))

        def finish():
            try:
                result, error = results.get_nowait()
            except Empty:
                self.window.after(200, finish)
                return
            self.busy = False
            self.update_actions()
            try:
                if error:
                    raise error
                complete(result)
            except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError) as failure:
                self.status.set(f"{title} failed. See {log}" if log.is_file() else f"{title} failed.")
                detail = str(failure)
                if log.is_file():
                    tail = log.read_text(encoding="utf-8", errors="replace").splitlines()[-10:]
                    if tail:
                        detail += "\n\n" + "\n".join(tail)
                messagebox.showerror(title, detail, parent=self.window)

        Thread(target=run, daemon=True).start()
        self.window.after(200, finish)
