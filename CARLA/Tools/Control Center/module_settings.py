"""Manage bundled and local modules and simulator preferences."""

from pathlib import Path
from queue import Empty, Queue
from threading import Thread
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
        "topic": "ROS topic",
        "drive_topic": "Controller command topic (AckermannDriveStamped, optional)",
        "planner_input_topic": "Controller planner input topic (nav_msgs/Path, optional)",
        "dependencies": "Dependencies (comma-separated IDs)",
        "binary": "Local executable",
        "setup": "ROS workspace setup script (optional)",
        "arguments": "Command arguments (optional)",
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
        form = ttk.Frame(panel)
        form.grid(row=0, column=1, sticky="nsew")
        form.columnconfigure(0, weight=1)
        self.variables, self.entries = {}, {}
        self.planner_choices = {}
        for row, (key, label) in enumerate(self.fields.items()):
            ttk.Label(form, text=label).grid(row=row * 2, column=0, sticky="w")
            variable = self.variables[key] = tk.StringVar(self.window)
            field = self.entries[key] = ttk.Entry(form, textvariable=variable)
            field.grid(row=row * 2 + 1, column=0, sticky="ew", pady=(0, 4))
            if key in ("binary", "setup"):
                ttk.Button(form, text="Browse…", command=lambda k=key: self.browse(k)).grid(
                    row=row * 2 + 1, column=1, padx=(6, 0), sticky="n")
            if key == "arguments":
                inputs = ttk.Button(form, text="Inputs…", command=self.edit_inputs)
                inputs.grid(row=row * 2, column=1, rowspan=2, padx=(6, 0), sticky="s")

        footer = ttk.Frame(panel)
        footer.grid(row=1, columnspan=2, sticky="ew", pady=(8, 0))
        self.actions = {"Inputs": inputs}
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
            current = slam_settings.read_settings()
        except (OSError, ValueError):
            current = dict.fromkeys(slam_settings.MODES, 0.0)
        values = {}
        for key, label in zip(slam_settings.MODES, ("FakeMAP", "FakeSLAM")):
            row = ttk.Frame(noise)
            row.pack(fill="x", pady=(5, 0))
            ttk.Label(row, text=label, width=12).pack(side="left")
            values[key] = tk.StringVar(self.window, value=str(current[key]))
            ttk.Entry(row, textvariable=values[key], width=12).pack(side="left")

        planner = ttk.LabelFrame(panel, text="Autonomous planner", padding=10)
        planner.pack(fill="x", pady=(10, 0))
        ttk.Label(planner, text="Path source for bundled controllers and local controllers with a detected or configured planner input.",
                  wraplength=700).pack(anchor="w")
        self.planner_choice = ttk.Combobox(planner, state="readonly", width=64)
        self.planner_choice.pack(fill="x", pady=(5, 0))
        status = tk.StringVar(self.window)

        def save():
            try:
                configuration = {key: slam_settings.validate_noise(float(value.get())) for key, value in values.items()}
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
        self.input_selection = values.get("input_settings", {})
        self.input_modes = values.get("input_modes", {})
        self.scanned_inputs = values.get("scanned_inputs", {})
        for key, variable in self.variables.items():
            variable.set(values.get(key, ""))
            self.entries[key].configure(state="normal" if editable else "readonly")
        self.update_actions()

    def update_actions(self):
        stock = self.stock(self.selected)
        configured = self.sources.get(self.selected, {}).get("binary")
        buildable = bool(self.pending_import or ((stock or configured) and (module_control.ROOT / "bin/dev-build").is_file()))
        enabled = {
            "Add module": True, "Update module": bool(self.selected), "Save": self.editable,
            "Use bundled build": bool(stock), "Remove module": bool(self.selected), "Build": buildable,
            "Close": True,
            "Inputs": bool(self.selected or self.editable),
        }
        for name, button in self.actions.items():
            button.configure(state="normal" if enabled[name] and not self.busy else "disabled")
        self.list.configure(state="disabled" if self.busy else "normal")

    def edit_inputs(self):
        name = self.selected
        stock = self.stock(name)
        stock_id = stock.name if stock else None
        settings = dict(self.sources.get(name, {}), **self.pending_import,
                        input_modes=self.input_modes, input_settings=self.input_selection)
        settings.update({key: self.variables[key].get().strip() for key in ("topic", "drive_topic", "group")})
        builtin = stock_id if not (settings.get("standalone") or self.pending_import) else None
        detected = dict(module_inputs.BUILTIN_TOPICS.get(builtin, {}), **self.scanned_inputs)
        if topic := self.variables["planner_input_topic"].get().strip():
            detected[topic] = module_inputs.PATH
        try:
            if self.pending_import or self.sources.get(name, {}).get("binary"):
                try:
                    folder = self.source_folder()
                except ValueError:
                    folder = None
                if folder and (folder / "package.xml").is_file():
                    topics, declared_modes = module_inputs.scan_inputs(folder)
                    detected.update(topics)
                    settings["input_modes"] = dict(settings["input_modes"], **declared_modes)
            modes = module_inputs.capabilities(stock_id, settings)
            parameters, existing = module_inputs.selections(settings, stock_id)
        except (OSError, ValueError) as error:
            messagebox.showerror("Module inputs", str(error), parent=self.window)
            return

        changes = existing.copy()
        detected.update({topic: detected.get(topic, "") for topic in changes})
        for topic in (settings["topic"], settings["drive_topic"]):
            detected.pop(topic, None)
        dialog = tk.Toplevel(self.window)
        dialog.title(f"Inputs · {self.variables['label'].get() or name or 'New module'}")
        dialog.transient(self.window)
        dialog.minsize(640, 350)
        panel = ttk.Frame(dialog, padding=12)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(1, weight=1)
        selectors = {}
        default = "Use module default"
        for row, (parameter, mode) in enumerate(modes.items()):
            ttk.Label(panel, text=mode["label"]).grid(row=row, column=0, sticky="w", padx=(0, 8))
            choices = {default: "", **{label: option for option, label in mode["choices"].items()}}
            entry = ttk.Combobox(panel, values=list(choices), state="readonly")
            entry.set(next(label for label, choice in choices.items() if choice == parameters.get(parameter, "")))
            entry.grid(row=row, column=1, columnspan=2, sticky="ew", pady=(0, 6))
            selectors[parameter] = entry, choices

        row = len(selectors)
        table = ttk.Treeview(panel, columns=("type", "source"), selectmode="browse", height=7)
        table.heading("#0", text="Module input")
        table.heading("type", text="ROS message type")
        table.heading("source", text="Read from")
        for column, width in (("#0", 205), ("type", 180), ("source", 205)):
            table.column(column, width=width)
        table.grid(row=row, column=0, columnspan=2, sticky="nsew")
        scroll = ttk.Scrollbar(panel, orient="vertical", command=table.yview)
        table.configure(yscrollcommand=scroll.set)
        scroll.grid(row=row, column=2, sticky="ns")
        panel.rowconfigure(row, weight=1)

        target = ttk.Combobox(panel, state="disabled")
        ttk.Label(panel, text="Read selected input from").grid(row=row + 1, column=0, sticky="w", pady=(8, 0))
        target.grid(row=row + 1, column=1, columnspan=2, sticky="ew", pady=(8, 0))
        status = tk.StringVar(dialog)
        ttk.Label(panel, textvariable=status, wraplength=600).grid(row=row + 2, columnspan=3, sticky="w", pady=5)
        publishers = {}
        current = ""

        def render():
            table.delete(*table.get_children())
            for topic, kind in sorted(detected.items()):
                table.insert("", "end", iid=topic, text=topic, values=(kind, changes.get(topic, topic)))

        def remember():
            if current:
                value = target.get().strip()
                if value and value != current:
                    changes[current] = value
                else:
                    changes.pop(current, None)
                if table.exists(current):
                    table.set(current, "source", changes.get(current, current))

        def select(_event=None):
            nonlocal current
            remember()
            current = next(iter(table.selection()), "")
            kind = detected.get(current)
            target.configure(state="normal" if current else "disabled",
                             values=sorted({current} | {name for name, value in publishers.items()
                                                        if kind and value == kind and name not in module_inputs.GRAPH_INTERNALS}))
            target.set(changes.get(current, current))

        def add_topic():
            topic = simpledialog.askstring("Add ROS input", "Original subscription topic", parent=dialog)
            if topic is None:
                return
            topic = topic.strip()
            if not module_inputs.TOPIC.fullmatch(topic) or topic in (settings["topic"], settings["drive_topic"]):
                messagebox.showerror("Module inputs", "Enter an absolute subscription topic.", parent=dialog)
                return
            if not table.exists(topic):
                detected[topic] = ""
                table.insert("", "end", iid=topic, text=topic, values=("", topic))
            table.selection_set(topic)
            table.see(topic)
            select()
            target.focus_set()

        def scan():
            scan_button.configure(state="disabled")
            status.set("Scanning the ROS graph…")
            result = Queue()

            def work():
                try:
                    domain = int(os.environ.get("ROS_DOMAIN_ID", "46"))
                    result.put((module_inputs.live_inputs(settings["topic"], settings["drive_topic"], domain), ""))
                except Exception as error:
                    result.put((({}, {}), str(error)))

            def finish():
                try:
                    (live, outputs), error = result.get_nowait()
                except Empty:
                    dialog.after(100, finish)
                    return
                remember()
                publishers.update(outputs)
                known_targets = {value: key for key, value in existing.items()}
                detected.update({known_targets.get(topic, topic): kind for topic, kind in live.items()
                                 if topic not in (settings["topic"], settings["drive_topic"])})
                render()
                if table.exists(current):
                    table.selection_set(current)
                    select()
                scan_button.configure(state="normal")
                status.set(error or (f"Found {len(live)} active subscriptions." if live
                                     else "No running node could be matched to the registered output."))

            Thread(target=work, daemon=True).start()
            dialog.after(100, finish)

        def save_inputs():
            remember()
            chosen = {key: choices[widget.get()] for key, (widget, choices) in selectors.items()
                      if choices[widget.get()]}
            saved = {key: value for key, value in (("modes", chosen), ("topics", changes)) if value}
            try:
                module_inputs.selections(dict(settings, input_settings=saved), stock_id)
                for source, topic in changes.items():
                    if detected[source] and topic in publishers and "/" in detected[source] and publishers[topic] != detected[source]:
                        raise ValueError(f"{topic} publishes {publishers[topic]}. {source} needs {detected[source]}.")
                if self.editable:
                    self.input_selection = saved
                    self.input_modes = settings["input_modes"]
                    self.scanned_inputs = detected
                else:
                    entry = dict(self.sources.get(name, {}))
                    for key, value in (("input_settings", saved), ("input_modes", settings["input_modes"]),
                                       ("scanned_inputs", detected)):
                        if value:
                            entry[key] = value
                        else:
                            entry.pop(key, None)
                    sources = dict(self.sources, **{name: entry})
                    module_control.save_module_sources(sources, expected=self.sources)
            except (OSError, ValueError, KeyError, TypeError) as error:
                messagebox.showerror("Module inputs", str(error), parent=dialog)
                return
            dialog.destroy()
            if self.editable:
                self.status.set("Save the module to apply these inputs.")
            else:
                self.refresh(name)
                self.changed(schedule=False)
                self.status.set("Module inputs saved.")

        buttons = ttk.Frame(panel)
        buttons.grid(row=row + 3, columnspan=3, sticky="ew")
        ttk.Button(buttons, text="Add input…", command=add_topic).pack(side="left", padx=(0, 6))
        scan_button = ttk.Button(buttons, text="Scan running module", command=scan)
        scan_button.pack(side="left")
        ttk.Button(buttons, text="Save", command=save_inputs).pack(side="right")
        ttk.Button(buttons, text="Cancel", command=dialog.destroy).pack(side="right", padx=(0, 6))
        table.bind("<<TreeviewSelect>>", select)
        target.bind("<FocusOut>", lambda _event: remember())
        render()
        if table.get_children():
            table.selection_set(table.get_children()[0])
            select()
        dialog.grab_set()
        self.window.wait_window(dialog)
        self.window.grab_set()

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
            self.variables[key].set(path)
            if key == "binary" and not self.variables["setup"].get():
                for directory in Path(path).parents:
                    setup = directory / "local_setup.bash"
                    if setup.is_file():
                        self.variables["setup"].set(str(setup))
                        break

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
        values = {key: field.get().strip() for key, field in self.variables.items()}
        name = values.pop("id")
        previous = self.selected
        stock = self.stock(previous)
        if name != previous and (name in self.names or (name in self.catalog and (not stock or stock.name != name))):
            messagebox.showerror("Module Settings", "That module ID already exists.", parent=self.window)
            return
        try:
            values["arguments"] = shlex.split(values["arguments"])
        except ValueError as error:
            messagebox.showerror("Module Settings", str(error), parent=self.window)
            return
        values.update(revision=time.time_ns(), edited=True)
        for field, value in (("input_settings", self.input_selection), ("input_modes", self.input_modes),
                             ("scanned_inputs", self.scanned_inputs)):
            if value:
                values[field] = value
        if stock and stock.name != name:
            values["bundled_id"] = stock.name
        previous_settings = self.sources.get(previous, {})
        if values["binary"] == previous_settings.get("binary"):
            for field in ("source", "standalone"):
                if field in previous_settings:
                    values[field] = previous_settings[field]
        if values["binary"]:
            values.update(self.pending_import)
            if "zip" in self.pending_import:
                values["standalone"] = True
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
            rename = (self.selected, stock.name) if self.selected != stock.name else None
            if rename:
                sources = self.moved_dependencies(sources, *rename)
            self.commit(sources, stock.name, rename=rename)

    def commit(self, sources, selection, *, rename=None):
        try:
            module_control.save_module_sources(sources, expected=self.sources, rename=rename)
        except (OSError, TypeError, ValueError, KeyError) as error:
            messagebox.showerror("Module Settings", str(error), parent=self.window)
            return
        self.refresh(selection)
        self.changed(schedule=False)
        self.status.set("Module settings saved.")

    def source_folder(self):
        name = self.selected
        settings = self.sources.get(name, {})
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
            if (os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP")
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
        log_dir = self.workspace / "build" / "github"
        log_dir.mkdir(parents=True, exist_ok=True)
        log = log_dir / f"build-{time.time_ns()}.log"
        self.background(
            "Fetching source, checking dependencies and building…", log,
            lambda: github_modules.import_module(module_control.ROOT, self.workspace, value, log, previous,
                                                 rebuild=rebuild),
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
        log_dir = self.workspace / "build" / "zip"
        log_dir.mkdir(parents=True, exist_ok=True)
        log = log_dir / f"build-{time.time_ns()}.log"
        status = ("Checking dependencies and building…" if rebuild
                  else "Extracting ZIP, checking dependencies and building…")
        self.background(
            status, log,
            lambda: github_modules.import_zip(module_control.ROOT, self.workspace, archive, log, previous=previous),
            lambda result: self.review_import(name, result, log, "zip", rebuild=rebuild),
        )

    def review_import(self, name, result, log, source_kind, *, rebuild):
        executables = result["executables"]
        existing = self.form_values(name) if name else {}
        old_binary = Path(existing.get("binary", ""))
        preferred = "/".join((old_binary.parent.name, old_binary.name))
        if name and not existing.get("binary") and self.stock(name):
            old_binary = Path(self.stock(name).binary)
            preferred = "/".join((old_binary.parent.name, old_binary.name))
        key = preferred if preferred in executables else None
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
        if not name and fields.get("group", "").casefold() == "control":
            fields["drive_topic"] = fields.get("drive_topic") or "/drive"
            if not fields.get("arguments"):
                fields["arguments"] = "--ros-args -p use_sim_time:=true"
        fields.update(binary=str(binary), setup=str(result["setup"]))
        fields[source_kind] = dict(result[source_kind], package_source=str(folder))
        fields["scanned_inputs"], fields["input_modes"] = module_inputs.scan_inputs(folder)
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
        if rebuild and name:
            self.save()

    def choose_executable(self, executables):
        dialog = tk.Toplevel(self.window)
        dialog.title("Choose ROS executable")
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

        ttk.Button(panel, text="Use executable", command=use_selection).pack(anchor="e", pady=(8, 0))
        dialog.grab_set()
        self.window.wait_window(dialog)
        self.window.grab_set()
        return selection

    def build(self):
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

    def background(self, status, log, work, complete):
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
                self.status.set(f"Build failed. See {log}")
                detail = str(failure)
                if log.is_file():
                    tail = log.read_text(encoding="utf-8", errors="replace").splitlines()[-10:]
                    if tail:
                        detail += "\n\n" + "\n".join(tail)
                messagebox.showerror("Module build", detail, parent=self.window)

        Thread(target=run, daemon=True).start()
        self.window.after(200, finish)
