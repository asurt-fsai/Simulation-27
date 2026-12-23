"""The ASURT Control Center layout with a Gazebo session backend."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
import tkinter as tk
from tkinter import messagebox, ttk

from .installation import UpdateClient
from .module_settings import ModuleSettings
from .mcp_server import ManagerEndpoint
from .resources import SystemResources
from .session import PRESETS, Session, json_get, json_save
from .sim_settings import KEYS as SIM_SETTING_KEYS
from .track_importer import TrackImporter
from .tracks import Placement, load_cones, recommended_mirror
from .updates import Updates
from .weather import WeatherPanel

BG, PANEL, CARD = "#142421", "#213530", "#192d27"
FG, DIM, TEAL, GREEN, GOLD = "#f3f8f4", "#adc3b8", "#75dab0", "#65d2a7", "#f5b875"
BUTTON = "#39584d"
TOOLS = ("Tune MPC", "Map Switcher", "ROS Bags", "Track Importer", "Weather Editor", "Trackdraw")
OVERVIEW_VIEWS = {"Perception": "Perception", "SLAM": "Mapping", "Planning": "Planning", "Control": "Control"}
WORLDS = {"Empty Asphalt": "empty", "Skidpad": "skidpad", "Acceleration": "acceleration"}


def window_title(name):
    release = os.environ.get("ASURT_GAZEBO_INSTALLED_TAG")
    return f"{name} · {release.removeprefix('gazebo-')}" if release else name


class Manager:
    def __init__(self, root, session, update_client=None):
        self.root, self.session = root, session
        self.update_client = update_client
        root.title(window_title("Gazebo System Manager"))
        root.geometry("950x740")
        root.minsize(760, 540)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        ttk.Style(root).theme_use("clam")
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.resources = SystemResources()
        self.future = self.after_task = self.task_status = None
        self.rpc_reply = None
        self.rpc_status = tk.StringVar(root)
        self.endpoint = ManagerEndpoint(session.state, session.domain)
        self.closing = False
        self.updates = Updates(root, session, lambda: self.closing)
        self.windows = {}
        self.tool_buttons, self.cards = {}, {}
        self.group_buttons = []
        self.group_action_buttons, self.group_headers, self.group_bodies, self.group_summaries = {}, {}, {}, {}
        self.module_headers, self.module_details = {}, {}
        self.view_state = session.config / "control-center-view.json"
        saved = self.load_view_state()
        self.group_expanded, self.module_expanded = saved.get("groups", {}), saved.get("modules", {})
        self.signature = ()
        self.info = tk.StringVar(root, value="Module switches persist across restarts.")
        self.connection = tk.StringVar(root, value="No Gazebo simulator session is active")
        self.layout()
        self.poll()

    def load_view_state(self):
        try:
            value = json_get(self.view_state, {})
            return {key: {name: visible for name, visible in value.get(key, {}).items()
                          if isinstance(name, str) and type(visible) is bool}
                    for key in ("groups", "modules")}
        except (OSError, ValueError, AttributeError, TypeError):
            return {}

    def save_view_state(self):
        try:
            json_save(self.view_state, {"groups": self.group_expanded, "modules": self.module_expanded})
        except OSError as exc:
            self.info.set(f"Could not save panel layout: {exc}")

    def label(self, parent, value, size=10, color=FG, bold=False):
        return tk.Label(parent, text=value, bg=parent.cget("bg"), fg=color,
                        font=("DejaVu Sans", size, "bold" if bold else "normal"),
                        anchor="w", justify="left")

    def button(self, parent, title, action):
        return tk.Button(parent, text=title, command=action, bg=BUTTON, fg=FG,
                         activebackground=TEAL, activeforeground=BG, relief="flat",
                         borderwidth=0, cursor="hand2", padx=11, pady=8,
                         font=("DejaVu Sans", 10, "bold"))

    def section_button(self, parent, title, command, color=TEAL):
        """Borderless, keyboard-accessible disclosure control, not a switch."""
        return tk.Button(parent, text=title, command=command, anchor="w",
                         bg=parent.cget("bg"), fg=color,
                         activebackground=parent.cget("bg"),
                         activeforeground=FG, relief="flat", borderwidth=0,
                         highlightthickness=0, overrelief="flat", takefocus=True,
                         cursor="hand2", padx=5, pady=5,
                         font=("DejaVu Sans", 11, "bold"))

    def toggle_section(self, group):
        expanded = not self.group_expanded.get(group, True)
        self.group_expanded[group] = expanded
        self.show_section(group)
        self.update_module_scroll()
        self.save_view_state()

    def set_all_sections(self, expanded):
        """Fold/unfold only the group bodies; leave module switches untouched."""
        for group in self.group_headers:
            self.group_expanded[group] = bool(expanded)
            self.show_section(group)
        for ident in self.module_headers:
            self.module_expanded[ident] = bool(expanded)
            self.show_details(ident)
        self.update_module_scroll()
        self.save_view_state()

    def show_section(self, group):
        expanded = self.group_expanded.get(group, True)
        header = self.group_headers[group]
        header.configure(text=f"{'▾' if expanded else '▸'} {group}",
                         # Express the visibility state to screen readers.
                         takefocus=True)
        body = self.group_bodies[group]
        if expanded:
            body.pack(fill="x", pady=(3, 0))
        else:
            body.pack_forget()

    def toggle_details(self, ident):
        expanded = not self.module_expanded.get(ident, True)
        self.module_expanded[ident] = expanded
        self.show_details(ident)
        self.update_module_scroll()
        self.save_view_state()

    def show_details(self, ident):
        expanded = self.module_expanded.get(ident, True)
        button, label = self.module_headers[ident]
        button.configure(text=f"{'▾' if expanded else '▸'} {label}")
        body = self.module_details[ident]
        if expanded:
            body.pack(fill="x", pady=(4, 0))
        else:
            body.pack_forget()

    def layout(self):
        header = tk.Frame(self.root, bg=BG, padx=22, pady=17)
        header.pack(fill="x")
        self.label(header, "ASURT", 12, TEAL, True).pack(anchor="w")
        title_row = tk.Frame(header, bg=BG)
        title_row.pack(fill="x")
        self.button(title_row, "Module Settings", self.open_module_settings).pack(side="right")
        self.weather_status = self.button(title_row, "Weather Status", lambda: self.launch_tool("Weather Status"))
        self.weather_status.pack(side="right", padx=(0, 8))
        self.tool_buttons["Weather Status"] = self.weather_status
        self.label(title_row, "Gazebo System Manager", 23, FG, True).pack(side="left")
        self.online = self.label(header, "", 10, DIM)
        self.online.configure(textvariable=self.connection)
        self.online.pack(anchor="w", pady=(3, 0))
        main = tk.Frame(self.root, bg=BG, padx=18)
        main.pack(expand=True, fill="both")
        main.columnconfigure(0, weight=5)
        main.columnconfigure(1, weight=3)
        main.rowconfigure(0, weight=1)
        left = tk.Frame(main, bg=PANEL, padx=13, pady=12)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 7))
        heading = tk.Frame(left, bg=PANEL)
        heading.pack(fill="x")
        self.label(heading, "Modules", 15, FG, True).pack(side="left")
        for title, expanded in (("Expand All", True), ("Collapse All", False)):
            control = self.button(heading, title,
                                  lambda visible=expanded: self.set_all_sections(visible))
            control.configure(font=("DejaVu Sans", 9), padx=7, pady=5)
            control.pack(side="right", padx=(5, 0))
        viewer = tk.Frame(left, bg=PANEL)
        viewer.pack(fill="both", expand=True, pady=(10, 0))
        canvas = tk.Canvas(viewer, bg=PANEL, highlightthickness=0)
        scrollbar = tk.Scrollbar(viewer, orient="vertical", command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.pack(side="left", fill="both", expand=True)
        self.items = tk.Frame(canvas, bg=PANEL)
        window = canvas.create_window((0, 0), window=self.items, anchor="nw")
        def update_scroll_region(_event=None):
            width, height = canvas.winfo_width(), self.items.winfo_reqheight()
            viewport = canvas.winfo_height()
            canvas.configure(scrollregion=(0, 0, width, max(height, viewport)))
            if height > viewport:
                if not scrollbar.winfo_manager():
                    scrollbar.pack(before=canvas, side="right", fill="y")
            else:
                canvas.yview_moveto(0)
                scrollbar.pack_forget()

        def sync_scroll_region():
            # Tk can leave an off-screen canvas window at its previous size
            # without delivering Configure, even though its requested size changed.
            canvas.update_idletasks()
            update_scroll_region()

        self.update_module_scroll = sync_scroll_region

        def resize_view(event):
            canvas.itemconfigure(window, width=event.width)
            update_scroll_region()

        self.items.bind("<Configure>", update_scroll_region)
        canvas.bind("<Configure>", resize_view)

        def scroll(units):
            if scrollbar.winfo_manager():
                canvas.yview_scroll(units, "units")

        def bind_wheel(_event):
            canvas.bind_all("<MouseWheel>", lambda event: scroll(int(-event.delta / 120)))
            canvas.bind_all("<Button-4>", lambda event: scroll(-3))
            canvas.bind_all("<Button-5>", lambda event: scroll(3))

        def unbind_wheel(_event):
            for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                canvas.unbind_all(sequence)

        canvas.bind("<Enter>", bind_wheel)
        canvas.bind("<Leave>", unbind_wheel)
        right = tk.Frame(main, bg=BG)
        right.grid(row=0, column=1, sticky="nsew", padx=(7, 0))
        for section, names in (
            ("Simulator", ("Quit Gazebo", "Release ROS brake")),
            ("Tools", tuple(TOOLS)),
        ):
            frame = tk.Frame(right, bg=PANEL, padx=14, pady=14)
            frame.pack(fill="x", pady=(0, 12))
            self.label(frame, section, 14, FG, True).pack(anchor="w", pady=(0, 10))
            if section == "Tools":
                overview = tk.Menubutton(frame, text="RViz Preset", indicatoron=True,
                                         bg=BUTTON, fg=FG, relief="flat", takefocus=True,
                                         activebackground=TEAL, activeforeground=BG, pady=5)
                views = tk.Menu(overview, tearoff=False)
                for name in OVERVIEW_VIEWS:
                    views.add_command(label=name, command=lambda n=name: self.launch_tool(n))
                overview.configure(menu=views)
                overview.pack(fill="x", padx=2, pady=(0, 6))
            buttons = tk.Frame(frame, bg=PANEL)
            buttons.pack(fill="x")
            buttons.columnconfigure((0, 1), weight=1, uniform="tools")
            if section == "Simulator":
                self.control_text = self.label(frame, "", 9, DIM)
                self.control_text.configure(wraplength=320)
                self.control_text.pack(side="bottom", anchor="w", pady=(6, 0))
                self.simulator_extra = tk.Frame(frame, bg=PANEL)
                self.button(self.simulator_extra, "Driving Window", self.open_driving_window).pack(
                    side="left", expand=True, fill="x", padx=2, pady=2)
                self.button(self.simulator_extra, "Latch brake", self.latch_brake).pack(
                    side="left", expand=True, fill="x", padx=2, pady=2)
            for index, name in enumerate(names):
                action = {"Quit Gazebo": self.confirm_quit, "Release ROS brake": self.release_brake}.get(
                    name, lambda n=name: self.launch_tool(n))
                button = self.button(buttons, name, action)
                self.tool_buttons[name] = button
                button.configure(padx=5, pady=5, wraplength=130,
                                 font=("DejaVu Sans", 9, "bold"))
                button.grid(row=index // 2, column=index % 2, sticky="ew", padx=2, pady=2)
        footer = tk.Frame(self.root, bg=BG, padx=22, pady=12)
        footer.pack(fill="x")
        feedback = self.label(footer, "", 9, DIM)
        feedback.configure(textvariable=self.info, wraplength=700)
        feedback.pack(anchor="w")
        self.resource_line = self.label(footer, "", 9, DIM)
        self.resource_line.pack(anchor="w", pady=(3, 0))

    def populate(self, modules):
        signature = tuple((m["id"], m["label"], m["group"], m.get("source")) for m in modules)
        if signature == self.signature:
            return
        self.signature = signature
        self.cards.clear()
        self.group_buttons.clear()
        self.group_action_buttons.clear()
        self.group_headers.clear()
        self.group_bodies.clear()
        self.group_summaries.clear()
        self.module_headers.clear()
        self.module_details.clear()
        for widget in self.items.winfo_children():
            widget.destroy()
        groups = {}
        for item in modules:
            group = item["group"]
            if group not in groups:
                parent = tk.Frame(self.items, bg=PANEL)
                parent.pack(fill="x", pady=(0, 5))
                row = tk.Frame(parent, bg=PANEL)
                row.pack(fill="x")
                # Keep bulk controls outside the collapsible body so they
                # remain available when only the module cards are hidden.
                actions = tk.Frame(row, bg=PANEL)
                actions.pack(side="right", padx=(0, 4))
                buttons = {}
                for title, value in (("All Off", False), ("All On", True)):
                    control = self.button(
                        actions, title,
                        lambda g=group, v=value: self.toggle_group(g, v))
                    control.configure(font=("DejaVu Sans", 9, "bold"),
                                      width=7, padx=3, pady=5, highlightthickness=0)
                    control.pack(side="right", padx=(3, 0))
                    self.group_buttons.append(control)
                    buttons[title] = control
                self.group_action_buttons[group] = buttons
                summary = self.label(row, "", 9, DIM)
                summary.pack(side="right", padx=(4, 6))
                toggle = self.section_button(
                    row, "", lambda g=group: self.toggle_section(g))
                toggle.pack(side="left", expand=True, fill="x")
                body = tk.Frame(parent, bg=PANEL)
                groups[group] = body
                self.group_headers[group] = toggle
                self.group_bodies[group] = body
                self.group_summaries[group] = summary
                self.show_section(group)
            card = tk.Frame(groups[group], bg=CARD, padx=10, pady=8)
            card.pack(fill="x", pady=3)
            top = tk.Frame(card, bg=CARD)
            top.pack(fill="x")
            label = item["label"]
            detail_toggle = self.section_button(
                top, "", lambda ident=item["id"]: self.toggle_details(ident), FG)
            detail_toggle.configure(font=("DejaVu Sans", 10, "bold"))
            detail_toggle.pack(side="left", expand=True, fill="x")
            control = self.button(top, "Turn Off", lambda ident=item["id"]: self.toggle(ident))
            control.pack(side="right")
            status = self.label(card, "Checking...", 9, DIM)
            status.pack(fill="x", pady=(4, 0))
            details = tk.Frame(card, bg=CARD)
            source = item.get("source", "Bundled")
            self.label(details, f"{source} · {item['topic']}", 8, DIM).pack(fill="x")
            self.cards[item["id"]] = (control, status)
            self.module_headers[item["id"]] = (detail_toggle, label)
            self.module_details[item["id"]] = details
            self.show_details(item["id"])
        self.update_module_scroll()

    def task(self, action, *args, on_complete=None, status=None):
        feedback = status or self.info
        if self.closing:
            return
        if self.future:
            feedback.set("Wait for the current operation to finish.")
            return
        self.task_status = feedback
        self.after_task = on_complete
        self.future = self.worker.submit(action, *args)
        feedback.set("Working…")

    def toggle(self, ident):
        self.task(self.session.toggle, ident)

    def toggle_group(self, group, enabled):
        self.task(self.session.toggle_group, {"SLAM": "Mapping", "PathPlanning": "Planning"}.get(group, group), enabled)

    def poll(self):
        if not self.closing and self.update_client and self.update_client.requested():
            self.close()
        if self.resource_line.cget("text") != self.resources.text:
            self.resource_line.configure(text=self.resources.text)
        if self.future and self.future.done():
            try:
                result = self.future.result()
                self.task_status.set(result or "Done")
                if self.after_task and not self.closing:
                    self.after_task(result)
                if self.rpc_reply:
                    self.rpc_reply.set_result(result)
            except Exception as exc:
                self.task_status.set(str(exc))
                if self.rpc_reply:
                    self.rpc_reply.set_exception(exc)
            finally:
                self.future = self.after_task = self.task_status = self.rpc_reply = None
        if self.closing:
            if not self.future:
                self.root.withdraw()
                self.endpoint.close()
                self.worker.submit(self.session.close)
                self.worker.shutdown()
                self.root.destroy()
                return
        elif not self.future:
            self.refresh()
            self.poll_mcp()
        self.root.after(200, self.poll)

    def poll_mcp(self):
        request = self.endpoint.take()
        if not request:
            return
        name, args, reply = request
        if not reply.set_running_or_notify_cancel():
            return
        self.rpc_reply = reply
        on_complete = None
        if name == "start_simulator":
            world, headless = args.get("world", "empty"), args.get("headless", False)
            if self.session.running and self.session.selection == world and bool(self.session.driving_video) != headless:
                reply.set_result(self.control_state())
                self.rpc_reply = None
                return
            self.close_driving_window()
            on_complete = lambda _: self.open_driving_window() if self.session.driving_video else None
        if name == "stop_simulator":
            self.close_driving_window()
        self.task(self.run_mcp_tool, name, args, status=self.rpc_status, on_complete=on_complete)

    def control_state(self):
        session = self.session
        result = {"running": session.running, "world": session.selection, "ros_domain": session.domain,
                  "planner_selection": session.selected, "run_directory": str(session.run) if session.run else None}
        if session.running:
            bridge = session.bridge
            with bridge.lock:
                result.update(planner_topic=bridge.planner_topic, controller=bridge.controller[0],
                              brake_latched=bridge.braked, ros_authority=bridge.autonomous,
                              speed_mps=bridge.speed(), cones=len(session.owned_cones or session.fixed_cones),
                              path_problem=bridge.path_problem(), controller_problem=bridge.controller_problem())
        return result

    def run_mcp_tool(self, name, args):
        s = self.session
        actions = {
            "simulator_status": self.control_state,
            "list_maps": lambda: WORLDS,
            "start_simulator": lambda: s.start_driving_session(args.get("world", "empty"), "testing61",
                                                               args.get("headless", False), s.config / "meshes"),
            "stop_simulator": s.stop,
            "list_modules": lambda: {key: {"label": module.label, "topic": module.topic,
                    "enabled": key in s.enabled, "status": s.module_status(key),
                    "ram_mib": self.resources.module_usage.get(key, (None, None))[1]}
                    for key, module in s.modules.items()},
            "select_planner": lambda: s.select(args["id"]),
            "get_sim_settings": lambda: {"values": s.sim_settings, "planner": s.selected},
            "clear_imported_track": s.clear_track,
            "place_car_at_start": lambda: s.place_car(start_offset=args.get("offset", -2.)),
            "weather_status": s.weather_state,
            "set_weather_preset": lambda: s.weather_preset_state(args["preset"]),
            "set_weather": lambda: s.set_weather(args["changes"]),
            "list_ros_topics": lambda: dict(s.bridge.get_topic_names_and_types()) if s.running else {},
            "open_rviz": lambda: s.tool("rviz", args["preset"]),
            "open_ros_bags": lambda: s.tool("bags"),
        }
        if name in actions:
            return actions[name]()
        if name == "set_module_enabled":
            ident = args["id"]
            if ident not in s.modules:
                raise ValueError(f"Unknown module {ident!r}.")
            if (ident in s.enabled) != args["enabled"]:
                s.toggle(ident)
            return {"id": ident, "enabled": ident in s.enabled, "status": s.module_status(ident)}
        if name == "set_sim_settings":
            values = args["values"]
            if set(values) - set(SIM_SETTING_KEYS):
                raise ValueError("Unknown simulator settings field.")
            return s.save_sim_settings(dict(s.sim_settings, **values), s.selected)
        if name == "import_cone_track":
            path = Path(args["path"]).expanduser()
            cones = load_cones(path)
            mirror = args["mirror_y"] if "mirror_y" in args else recommended_mirror(path, cones)
            placement = Placement(x=args.get("x", 0.), y=args.get("y", 0.), yaw=args.get("yaw", 0.),
                                  mirror_y=mirror, scale=args.get("scale", 1.))
            return s.spawn_track(cones, placement)
        if name == "set_brake":
            s.require_running()
            if args["engaged"]:
                s.bridge.hold()
            else:
                s.bridge.release(True)
            return self.control_state()
        raise ValueError(f"Unknown Gazebo tool {name!r}.")
    def refresh(self):
        running = self.session.running
        self.resources.module_pids = {key: process.pid for key, process in self.session.processes.items()
                                      if key in self.session.modules and process.poll() is None}
        if not running:
            self.close_driving_window()
        world = next((label for label, key in WORLDS.items() if key == self.session.selection), "")
        label = f"{world} · ROS domain {self.session.domain}" if running else "No Gazebo simulator session is active"
        self.connection.set(label)
        start = self.tool_buttons["Quit Gazebo"]
        start.configure(text="Quit Gazebo" if running else "Start Gazebo",
                        command=self.confirm_quit if running else self.start_gazebo)
        if running and not self.simulator_extra.winfo_manager():
            self.simulator_extra.pack(fill="x", pady=(3, 0))
        elif not running and self.simulator_extra.winfo_manager():
            self.simulator_extra.pack_forget()
        if running:
            bridge = self.session.bridge
            with bridge.lock:
                state = bridge.path_problem() or bridge.controller_problem()
                if not state:
                    state = "ROS authority active" if bridge.autonomous else "Planner and controller ready. Release ROS brake to drive."
            self.control_text.configure(text=state)
        else:
            self.control_text.configure(text="")
        self.online.configure(fg=TEAL if running else GOLD)
        names = {"Mapping": "SLAM", "Planning": "PathPlanning"}
        modules = self.session.modules
        order = {"Perception": 0, "Mapping": 1, "Planning": 2, "Control": 3}
        self.populate([{"id": key, "label": module.label, "group": names.get(module.group, module.group),
                        "topic": module.topic, "source": "Local" if self.session.is_local(key) else "Bundled"}
                       for key, module in sorted(modules.items(), key=lambda item: order.get(item[1].group, 4))])
        counts = {}
        for key, (button, status) in self.cards.items():
            module = modules[key]
            group = names.get(module.group, module.group)
            live, total = counts.get(group, (0, 0))
            state = self.session.module_status(key)
            enabled = key in self.session.active_modules
            counts[group] = (live + int(state == "Publishing data"), total + 1)
            text = {"Off": "Disabled", "Enabled for next run": "Simulator offline"}.get(state, state)
            usage = self.resources.module_usage.get(key)
            if usage and usage[0] == self.resources.module_pids.get(key):
                text += f" · {usage[1]} MiB RAM"
            elif state == "Publishing data" and not self.resources.module_pids.get(key):
                text += " · Shared simulator process"
            status.configure(text=text)
            button.configure(text="Turn Off" if enabled else "Turn On", bg=GOLD if enabled else GREEN, fg=BG)
        for group, (live, total) in counts.items():
            self.group_summaries[group].configure(text=f"{live}/{total} running")
            if group in {"SLAM", "Control"}:
                self.group_action_buttons[group]["All On"].configure(state="disabled")
        for name in ("Release ROS brake", "Weather Editor", "Weather Status"):
            self.tool_buttons[name].configure(state="normal" if running else "disabled")

    def window(self, name, title, populate):
        existing = self.windows.get(name)
        if existing and existing.winfo_exists():
            existing.deiconify()
            existing.lift()
            existing.focus_set()
            return
        window = tk.Toplevel(self.root)
        window.title(title)
        self.windows[name] = window
        populate(window)

    def open_module_settings(self):
        self.window("modules", "Module Settings", lambda win: ModuleSettings(win, self))

    def launch_tool(self, name):
        if name in OVERVIEW_VIEWS:
            self.task(self.session.tool, "rviz", OVERVIEW_VIEWS[name])
        elif name == "Track Importer":
            self.window("track", window_title("ASURT | Gazebo Cone Track Importer"), lambda win: TrackImporter(win, self))
        elif name == "Map Switcher":
            self.window("maps", "ASURT | Gazebo Map Switcher", self.map_switcher)
        elif name == "Weather Editor":
            self.window("weather", "ASURT | Gazebo Weather Editor", self.weather_editor)
        elif name == "Weather Status":
            self.window("weather-status", "Gazebo Weather Status", self.weather_status_window)
        elif name == "ROS Bags":
            self.task(self.session.tool, "bags")
        else:
            self.task(self.session.tool, {"Tune MPC": "mpc", "Trackdraw": "trackdraw"}[name])

    def start_gazebo(self):
        self.task(self.session.start_driving_session, self.session.selection or "empty", "testing61", False,
                  None, on_complete=lambda _: self.open_driving_window())

    def open_driving_window(self):
        if not self.session.driving_video:
            self.info.set("Start a world with the driving window enabled.")
            return
        from .driving import DrivingWindow
        existing = self.windows.get("driving")
        if existing and existing.winfo_exists() and getattr(existing, "video", None) is not self.session.driving_video:
            self.close_driving_window()

        def create(window):
            window.video = self.session.driving_video
            window.driver = DrivingWindow(window, self.session, self.resources, self.worker)
        self.window("driving", window_title("ASURT | Gazebo Driving"), create)

    def keep_driving_window(self):
        if not self.session.running or not self.session.driving_video:
            return
        window = self.windows.get("driving")
        if not window or not window.winfo_exists():
            self.open_driving_window()

    def close_driving_window(self):
        window = self.windows.pop("driving", None)
        if window and window.winfo_exists():
            window.driver.close()

    def view_course(self, mode):
        window = self.windows.get("driving")
        if window and window.winfo_exists() and window.video is self.session.driving_video:
            window.driver.select_view(mode)
            window.lift()

    def map_switcher(self, window):
        panel = ttk.Frame(window, padding=16)
        panel.pack(fill="both", expand=True)
        current = next((label for label, key in WORLDS.items() if key == self.session.selection), "Empty Asphalt")
        selected = tk.StringVar(window, value=current)
        headless = tk.BooleanVar(window, value=False)
        status = tk.StringVar(window)
        ttk.Label(panel, text="Map").pack(anchor="w")
        ttk.Combobox(panel, textvariable=selected, values=tuple(WORLDS), state="readonly", width=28).pack(
            fill="x", pady=(3, 9))
        ttk.Checkbutton(panel, text="Headless", variable=headless).pack(anchor="w")
        row = ttk.Frame(panel)
        row.pack(fill="x", pady=(10, 0))

        def start():
            running = self.session.running
            if running and not messagebox.askyesno("Switch world", "Reload Gazebo and clear the active cone layout?", parent=window):
                return
            if not self.future:
                self.close_driving_window()
            self.task(self.session.start_driving_session, WORLDS[selected.get()], "testing61",
                      headless.get(), None, status=status,
                      on_complete=lambda _: self.open_driving_window() if self.session.driving_video else None)
        ttk.Button(row, text="Switch map" if self.session.running else "Start world", command=start).pack(side="left")
        ttk.Button(row, text="Close", command=window.destroy).pack(side="right")
        ttk.Label(panel, textvariable=status, wraplength=360).pack(anchor="w", pady=(8, 0))

    def weather_status_window(self, window):
        WeatherPanel(window, self, PRESETS, status_only=True)

    def weather_editor(self, window):
        WeatherPanel(window, self, PRESETS)

    def latch_brake(self):
        if self.session.bridge:
            self.session.bridge.hold()
            self.info.set("Brake latched.")

    def confirm_quit(self):
        if self.future:
            self.info.set("Wait for the current operation to finish.")
            return
        if self.session.running and messagebox.askyesno("Quit Gazebo", "Close the driving window and stop Gazebo?", parent=self.root):
            self.close_driving_window()
            self.task(self.session.stop)

    def release_brake(self):
        self.task(self.release_ros)

    def release_ros(self):
        self.session.require_running()
        self.session.bridge.release(True)
        return "ROS authority active."

    def close(self):
        self.closing = True
        self.resources.stop.set()
        self.close_driving_window()
        if self.session.bridge:
            self.session.bridge.hold()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", default=87, type=int)
    args = parser.parse_args()
    root = tk.Tk()
    try:
        with UpdateClient() as client:
            session = Session(domain=args.domain)
            manager = Manager(root, session, update_client=client)
            root.after(400, lambda: manager.updates.check(startup=True))
            root.mainloop()
    except (OSError, RuntimeError, ValueError) as exc:
        root.withdraw()
        messagebox.showerror(window_title("Gazebo System Manager"), str(exc), parent=root)
        root.destroy()


if __name__ == "__main__":
    main()
