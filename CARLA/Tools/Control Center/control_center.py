#!/usr/bin/env python3
"""ASURT simulation and expandable module control panel."""
from pathlib import Path
import json
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import tkinter as tk
from tkinter import filedialog, messagebox
from uuid import uuid4

ROOT = Path(os.environ.get("ASURT_ROOT", Path(__file__).resolve().parents[2]))
LAUNCH = ROOT / "Simulation/CARLA/Launchers" if os.environ.get("ASURT_PORTABLE") else Path("/mnt/e/ASURT/Simulation/CARLA/Launchers")
RVIZ = ROOT / "tools/RViz"
BUNDLED_RVIZ = ROOT / "libexec/asurt-stock-tools/RViz"
if os.environ.get("ASURT_PORTABLE") and BUNDLED_RVIZ.is_dir():
    RVIZ = BUNDLED_RVIZ
sys.path[:0] = [str(RVIZ), str(LAUNCH)]
import module_control
from lap_counter import read_lap_status
from module_settings import ModuleSettings
from session import (LOG_ROOT, MAP_LABELS, PROFILES, RVIZ_PRESETS, SESSION_REQUIRED_TOOLS,
                     last_session_failure, launch_error, running_session)

MANAGER = RVIZ / "manage.py"
VIEW_STATE = module_control.CONFIG / "control-center-view.json"
TOOLS = {
    "Tune MPC": "tune-mpc",
    "Map Switcher": "map-packs",
    "ROS Bags": "ros-bags",
    "Track Importer": "track",
    "Weather Editor": "weather",
    "Trackdraw": "trackdraw",
}
OVERVIEW_VIEWS = {
    "Perception": "rviz",
    "SLAM": "slam-rviz",
    "Planning": "planning-rviz",
    "Control": "control-rviz",
}
BG, PANEL, CARD = "#14202e", "#223043", "#1a2737"
FG, DIM, TEAL, GREEN, GOLD = "#f3f6fb", "#b0bed1", "#75dae8", "#65d2a7", "#f5b875"


class ControlCenter:
    def __init__(self, root):
        self.root = root
        title = "CARLA System Manager"
        if os.environ.get("ASURT_PORTABLE"):
            from release_update import receipt
            try:
                installed = receipt(Path(os.environ["ASURT_STATE_ROOT"]))
            except (KeyError, OSError, ValueError):
                installed = None
            if installed and installed.get("tag"):
                title += f" · {installed['tag']}"
        root.title(title)
        root.geometry("950x740")
        root.minsize(760, 540)
        root.configure(bg=BG)
        self.busy = False
        self.messages = queue.Queue()
        self.diagnostic_results = queue.Queue()
        self.diagnostic_busy = False
        self.tool_buttons = {}
        self.tool_processes = {}
        self.cards = {}
        self.group_buttons = []
        self.group_action_buttons = {}
        self.group_headers = {}
        self.group_bodies = {}
        self.group_summaries = {}
        self.module_headers = {}
        self.module_details = {}
        saved = self.load_view_state()
        self.group_expanded = saved.get("groups", {})
        self.module_expanded = saved.get("modules", {})
        self.signature = ()
        self.snapshot = {}
        self.info = tk.StringVar(value="Module switches persist across restarts.")
        self.connection = tk.StringVar(value="Checking simulator...")
        self.run_metrics = tk.StringVar(value="No run statistics")
        self.layout()
        self.refresh()
        root.after(250, self.poll)

    def label(self, parent, value, size=10, color=FG, bold=False):
        return tk.Label(parent, text=value, bg=parent.cget("bg"), fg=color,
                        font=("DejaVu Sans", size, "bold" if bold else "normal"),
                        anchor="w", justify="left")

    def button(self, parent, title, action):
        return tk.Button(parent, text=title, command=action, bg="#405169", fg=FG,
                         activebackground=TEAL, activeforeground=BG, relief="flat",
                         borderwidth=0, cursor="hand2", padx=11, pady=8,
                         font=("DejaVu Sans", 10, "bold"))

    @staticmethod
    def load_view_state():
        """Only UI visibility is saved here, never module enablement."""
        try:
            value = json.loads(VIEW_STATE.read_text(encoding="utf-8"))
            if not isinstance(value, dict):
                return {}
            return {
                key: {name: visible for name, visible in
                      (value.get(key) if isinstance(value.get(key), dict) else {}).items()
                      if isinstance(name, str) and type(visible) is bool}
                for key in ("groups", "modules")
            }
        except (OSError, ValueError, TypeError):
            return {}

    def save_view_state(self):
        """Atomic, independent preference file; no calls into module_control."""
        try:
            VIEW_STATE.parent.mkdir(parents=True, exist_ok=True)
            descriptor, path = tempfile.mkstemp(prefix=".control-center-view-",
                                               dir=VIEW_STATE.parent)
            try:
                with os.fdopen(descriptor, "w", encoding="utf-8") as out:
                    json.dump({"groups": self.group_expanded,
                               "modules": self.module_expanded}, out)
                    out.write("\n")
                os.replace(path, VIEW_STATE)
            finally:
                if os.path.exists(path):
                    os.unlink(path)
        except OSError as exc:
            self.info.set(f"Could not save panel layout: {exc}")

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
        self.wslg_download = self.button(header, "Download WSLg", self.download_wslg)
        self.label(title_row, "CARLA System Manager", 23, FG, True).pack(side="left")
        self.online = self.label(header, "", 10, DIM)
        self.online.configure(textvariable=self.connection)
        self.online.pack(anchor="w", pady=(3, 0))
        stats = tk.Frame(header, bg=BG)
        stats.pack(fill="x", pady=(6, 0))
        self.label(stats, "", 9, DIM).pack(side="left", fill="x", expand=True)
        stats.winfo_children()[-1].configure(textvariable=self.run_metrics, wraplength=670)
        self.button(stats, "Run history", self.show_run_history).pack(side="right", padx=3)
        self.button(stats, "New run", self.reset_run).pack(side="right", padx=3)
        self.button(stats, "ROS terminal", self.ros_terminal).pack(side="right", padx=3)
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
            ("Simulator", ("Quit CARLA", "Release ROS brake")),
            ("Tools", tuple(TOOLS)),
        ):
            frame = tk.Frame(right, bg=PANEL, padx=14, pady=14)
            frame.pack(fill="x", pady=(0, 12))
            self.label(frame, section, 14, FG, True).pack(anchor="w", pady=(0, 10))
            if section == "Tools":
                overview = tk.Menubutton(frame, text="RViz Preset", indicatoron=True,
                                         bg="#405169", fg=FG, relief="flat", takefocus=True,
                                         activebackground=TEAL, activeforeground=BG, pady=5)
                views = tk.Menu(overview, tearoff=False)
                for name in OVERVIEW_VIEWS:
                    views.add_command(label=name, command=lambda n=name: self.launch_tool(n))
                overview.configure(menu=views)
                overview.pack(fill="x", padx=2, pady=(0, 6))
            buttons = tk.Frame(frame, bg=PANEL)
            buttons.pack(fill="x")
            buttons.columnconfigure((0, 1), weight=1, uniform="tools")
            for index, name in enumerate(names):
                action = {"Quit CARLA": self.confirm_quit, "Release ROS brake": self.release_brake}.get(
                    name, lambda n=name: self.launch_tool(n))
                button = self.button(buttons, name, action)
                self.tool_buttons[name] = button
                button.configure(padx=5, pady=5, wraplength=130,
                                 font=("DejaVu Sans", 9, "bold"))
                button.grid(row=index // 2, column=index % 2, sticky="ew", padx=2, pady=2)
        footer = tk.Frame(self.root, bg=BG, padx=22, pady=12)
        footer.pack(fill="x")
        self.label(footer, "", 9, DIM).pack(anchor="w")
        footer.winfo_children()[-1].configure(textvariable=self.info, wraplength=870)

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
            self.button(details, "Inspect ROS and logs", lambda ident=item['id']: self.inspect_module(ident)).pack(anchor="w", pady=(3, 0))
            self.cards[item["id"]] = (control, status)
            self.module_headers[item["id"]] = (detail_toggle, label)
            self.module_details[item["id"]] = details
            self.show_details(item["id"])
        self.update_module_scroll()

    def active_session(self):
        active = running_session()
        if active and os.environ.get("DISPLAY") in (":1", ":1.0") and "novnc" in PROFILES:
            return active if active["profile"] == "novnc" else None
        return active

    def refresh(self, *, schedule=True):
        try:
            active = self.active_session()
            ready = bool(active and active["phase"] == "ready")
            self.weather_status.configure(state="normal" if ready else "disabled")
            self.tool_buttons["Quit CARLA"].configure(state="normal" if active else "disabled")
            self.tool_buttons["Release ROS brake"].configure(state="normal" if ready else "disabled")
            for name, action in TOOLS.items():
                if action in SESSION_REQUIRED_TOOLS:
                    self.tool_buttons[name].configure(state="normal" if ready else "disabled")
            self.snapshot = module_control.live_states(active)
            on = self.snapshot["carla_listening"]
            session = self.snapshot.get("session")
            if session and session["phase"] != "failed":
                state = session["phase"]
                profile = PROFILES.get(session["profile"], session["profile"])
                track = MAP_LABELS.get(session["map_key"], session["map_key"])
                connection = f"{profile} · {track} · {session['host']}:{session['port']} · {state}"
            else:
                failure = last_session_failure()
                connection = (f"CARLA stopped · {failure['message']}" if failure
                              else "No ASURT simulator session is active")
            self.connection.set(connection)
            stats = read_lap_status(active)
            def seconds(value):
                return '--' if not isinstance(value, (int, float)) else f'{int(value)//60:02d}:{value%60:06.3f}'
            def number(key, scale=1.):
                value = stats.get(key)
                return '--' if not isinstance(value, (int, float)) else f'{value*scale:.1f}'
            laps = stats if stats.get('available') else {}
            motion_note = ' (partial)' if stats.get('run_available') and not stats.get('motion_complete') else ''
            self.run_metrics.set(
                f"Laps {laps.get('lap_count', '--')}  ·  Current {seconds(laps.get('current_lap_time_s'))}  ·  "
                f"Last {seconds(laps.get('last_lap_time_s'))}  ·  Best {seconds(laps.get('best_lap_time_s'))}  ·  "
                f"Cones hit {stats.get('distinct_cones_hit') if stats.get('distinct_cones_hit') is not None else '--'}\n"
                f"Run {seconds(stats.get('run_elapsed_s'))}  ·  {number('distance_m')} m{motion_note}  ·  "
                f"Max/avg {number('max_speed_mps', 3.6)}/{number('avg_speed_mps', 3.6)} km/h  ·  "
                f"Contacts {stats.get('total_collision_events') if stats.get('total_collision_events') is not None else '--'}"
                if active else 'No run statistics')
            self.online.configure(fg=GREEN if on else GOLD)
            if (os.environ.get("ASURT_PROFILE") == "windows"
                    and not (LAUNCH.parent / "Runtime/Active/asurt-linux-flat").is_dir()):
                if not self.wslg_download.winfo_manager():
                    self.wslg_download.pack(anchor="w", pady=(6, 0))
            elif self.wslg_download.winfo_manager():
                self.wslg_download.pack_forget()
            self.populate(self.snapshot["modules"])
            group_counts = {}
            for item in self.snapshot["modules"]:
                counts = group_counts.setdefault(item["group"], [0, 0])
                counts[0] += 1
                counts[1] += bool(item["pids"])
                control, status = self.cards[item["id"]]
                enabled = item["enabled"]
                message = item["status"]
                status.configure(text=message[:1].upper() + message[1:] +
                                 (f" · {item['memory_mib']:.0f} MiB RAM" if item["pids"] else ""),
                                 wraplength=max(220, status.master.winfo_width() - 20),
                                 fg=GREEN if enabled and item["pids"] else DIM)
                control.configure(text="Turn Off" if enabled else "Turn On",
                                  bg=GOLD if enabled else GREEN, fg=BG,
                                  state="disabled" if self.busy else "normal")
            for group, (total, running) in group_counts.items():
                self.group_summaries[group].configure(
                    text=f"{running}/{total} running")
            for control in self.group_buttons:
                control.configure(state="disabled" if self.busy else "normal")
        except Exception as exc:
            self.info.set(f"Could not refresh module status: {exc}")
        if schedule:
            self.root.after(3000, self.refresh)

    def task(self, action, target):
        if self.busy:
            return
        self.busy = True
        self.info.set(f"Applying {action} to {target}...")
        def run():
            try:
                result = subprocess.run([sys.executable, str(MANAGER), action, target],
                                        text=True, capture_output=True, timeout=90)
                output = (result.stdout + result.stderr).strip()
                self.messages.put((result.returncode == 0, output or "Complete"))
            except Exception as exc:
                self.messages.put((False, str(exc)))
        threading.Thread(target=run, daemon=True).start()

    def toggle(self, ident):
        item = next((m for m in self.snapshot.get("modules", []) if m["id"] == ident), None)
        if item:
            self.task("--disable" if item["enabled"] else "--enable", ident)

    def open_module_settings(self):
        ModuleSettings(self.root, self.refresh)

    def ros_terminal(self):
        active = self.active_session()
        domain = str((active or {}).get('ros_domain_id', os.environ.get('ROS_DOMAIN_ID', '46')))
        terminal = shutil.which('xterm')
        if not terminal:
            self.info.set('Install xterm to open the ASURT ROS terminal.')
            return
        try:
            subprocess.Popen([terminal, '-T', f'ASURT ROS domain {domain}', '-e',
                              'bash', '--noprofile', '--norc', '-i'],
                             env=dict(os.environ, ROS_DOMAIN_ID=domain, ASURT_ROS_DOMAIN_ID=domain),
                             start_new_session=True)
        except OSError as exc:
            self.info.set(str(exc))

    def show_text(self, title, text):
        window = tk.Toplevel(self.root)
        window.title(title)
        window.geometry('800x560')
        body = tk.Text(window, wrap='word', padx=12, pady=12)
        scroll = tk.Scrollbar(window, command=body.yview)
        body.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        body.pack(fill='both', expand=True)
        body.insert('1.0', text)
        body.configure(state='disabled')
        return window

    def inspect_module(self, ident):
        if self.diagnostic_busy:
            self.info.set('A ROS diagnostic sample is already running.')
            return
        active = self.active_session()
        item = next((m for m in self.snapshot.get('modules', []) if m['id'] == ident), None)
        if not active or not item or active.get('phase') != 'ready':
            self.info.set('Start the simulator to inspect live module topics.')
            return
        config = module_control.module_sources(Path(active['module_config']) / 'module-sources.json')
        settings = config.get(ident, {})
        inputs = settings.get('scanned_inputs', {})
        if not isinstance(inputs, dict):
            inputs = {}
        remaps = settings.get('input_settings', {}).get('topics', {})
        inputs = {remaps.get(topic, topic): kind for topic, kind in inputs.items()}
        request = dict(output=item['topic'], drive=settings.get('drive_topic', ''),
                       domain=int(active.get('ros_domain_id', 46)), inputs=inputs)
        self.diagnostic_busy = True
        self.info.set(f"Sampling {item['label']} ROS inputs and output…")
        def read():
            directory = Path(active['log'])
            report = {'module': item, 'source_registration': settings}
            try:
                report['supervisor'] = json.loads((directory / 'module-status.json').read_text()).get(ident, {})
                log = directory / f'{ident}.log'
                with log.open('rb') as stream:
                    stream.seek(max(0, log.stat().st_size - 18000))
                    report['log_tail'] = stream.read().decode('utf-8', errors='replace')
            except (OSError, ValueError):
                pass
            try:
                command = [sys.executable, str(RVIZ / 'module_inputs.py'), json.dumps(request)]
                setup = item.get('runtime', {}).get('setup')
                # Custom message interfaces may exist only in this module's overlay.
                # Source it in the diagnostic subprocess, never in the manager.
                if setup and Path(setup).is_file():
                    command = ['bash', '-c', 'set -e; source "$1"; shift; exec "${ASURT_MODULE_VENV_PYTHON:-$1}" "${@:2}"',
                               'asurt-module-probe', setup, *command]
                result = subprocess.run(command,
                                        env=dict(os.environ, ROS_DOMAIN_ID=str(request['domain'])),
                                        capture_output=True, text=True, timeout=12, check=True)
                report['live_ros'] = json.loads(result.stdout)
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                report['probe_error'] = str(exc)
            self.diagnostic_results.put((f"{item['label']} · ROS diagnostics", json.dumps(report, indent=2)))
        threading.Thread(target=read, daemon=True).start()

    def show_run_history(self):
        active = self.active_session()
        status = read_lap_status(active)
        window = self.show_text('Run performance', json.dumps(status, indent=2))
        path = status.get('lap_history_csv')
        if active and path and Path(path).is_file() and Path(path).resolve().is_relative_to(Path(active['log']).resolve()):
            def export():
                destination = filedialog.asksaveasfilename(parent=window, defaultextension='.csv',
                                                           filetypes=[('CSV', '*.csv')])
                if destination:
                    try:
                        shutil.copyfile(path, destination)
                    except OSError as exc:
                        messagebox.showerror('Export run history', str(exc), parent=window)
            self.button(window, 'Export lap history CSV', export).pack(side='bottom', fill='x')

    def reset_run(self):
        active = self.active_session()
        if not active or active.get('phase') != 'ready':
            return
        if not messagebox.askyesno('New run', 'Reset current run statistics? Previous lap history is preserved.', parent=self.root):
            return
        if self.active_session() != active:
            return
        path = Path(active['log']) / 'run-reset.json'
        try:
            with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
                temporary = Path(stream.name)
                json.dump({'id': uuid4().hex}, stream)
            temporary.replace(path)
        except OSError as exc:
            self.info.set(str(exc))

    def download_wslg(self):
        from release_update import launch_terminal

        if not messagebox.askyesno("Install WSLg", "Download the optional WSLg renderer? "
                                  "The installer will close the simulator and open a terminal.", parent=self.root):
            return
        try:
            launch_terminal(ROOT, "windows", add_wslg=True)
            self.info.set("WSLg installer opened. Follow its progress in the terminal.")
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            self.info.set(f"Could not start the WSLg installer: {exc}")

    def toggle_group(self, group, enabled):
        self.task("--enable-group" if enabled else "--disable-group", group)

    def launch_tool(self, name):
        active = self.active_session()
        running = self.tool_processes.get(name)
        if running and running[0].poll() is None:
            self.info.set(f"{name} is already open.")
            return
        if name == "Quit CARLA":
            if not active:
                return
            args = [active["profile"], "stop", "--session-state", active["state"]]
        elif name == "Weather Status":
            if not active or active["phase"] != "ready":
                self.info.set("Start a simulator to view live weather.")
                return
            args = ["auto", "weather-status", "--session-state", active["state"]]
        else:
            action = OVERVIEW_VIEWS[name] if name in OVERVIEW_VIEWS else TOOLS[name]
            if action in SESSION_REQUIRED_TOOLS and (not active or active["phase"] != "ready"):
                self.info.set(f"Start a simulator before opening {name}.")
                return
            if action == "map-packs" and "novnc" in PROFILES and os.environ.get("DISPLAY") in (":1", ":1.0"):
                args = ["novnc", action]
            else:
                args = ["auto", action]
            if active and action not in ("trackdraw", "ros-bags"):
                args.extend(["--session-state", active["state"]])
        command = [sys.executable, LAUNCH / "session.py", *args]
        if args[1] in (*RVIZ_PRESETS, "tune-mpc", "cancel-goal", "ros-bags"):
            command = ["bash", LAUNCH / "ros-parity-env.sh", *command]
        log = LOG_ROOT / "tools" / f"system-manager-{args[1]}.log"
        try:
            log.parent.mkdir(parents=True, exist_ok=True)
            with log.open("ab") as stream:
                offset = stream.tell()
                process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream,
                                           stderr=subprocess.STDOUT, start_new_session=True)
            self.tool_processes[name] = process, log, offset
        except OSError as exc:
            self.info.set(f"Could not launch {name}: {exc}")

    def confirm_quit(self):
        if messagebox.askyesno("Quit CARLA", "Stop the current CARLA simulator?",
                               parent=self.root):
            self.launch_tool("Quit CARLA")

    def release_brake(self):
        active = self.active_session()
        if not active or active["phase"] != "ready" or self.busy:
            return
        if not messagebox.askyesno("Release simulator brake", "Release the ROS brake? The simulated car may move immediately.",
                                   parent=self.root):
            return
        self.busy = True
        self.info.set("Releasing the simulator’s ROS brake…")

        def send():
            try:
                latest = self.active_session()
                if not latest or latest["state"] != active["state"]:
                    self.messages.put((False, "The simulator session changed."))
                    return
                domain = str(latest.get("ros_domain_id", os.environ.get("ROS_DOMAIN_ID", "46")))
                result = subprocess.run(["ros2", "topic", "pub", "--once", "-w", "1", "/sim/control/brake",
                                         "std_msgs/msg/Bool", "{data: false}"],
                                        env=dict(os.environ, ROS_DOMAIN_ID=domain), capture_output=True, text=True, timeout=8)
                self.messages.put((result.returncode == 0, "ROS brake release sent." if not result.returncode
                                   else result.stderr.strip() or "Could not release the ROS brake."))
            except (OSError, subprocess.TimeoutExpired) as error:
                self.messages.put((False, str(error)))

        threading.Thread(target=send, daemon=True).start()

    def poll(self):
        while not self.diagnostic_results.empty():
            title, text = self.diagnostic_results.get_nowait()
            self.diagnostic_busy = False
            self.show_text(title, text)
            self.info.set('ROS diagnostic sample complete.')
        for name, (process, log, offset) in tuple(self.tool_processes.items()):
            if (code := process.poll()) is not None:
                del self.tool_processes[name]
                if code:
                    self.info.set(f"Could not open {name}. {launch_error(log, offset, code)}")
        while not self.messages.empty():
            ok, output = self.messages.get_nowait()
            self.busy = False
            self.info.set(output if ok else f"Action failed: {output}")
            self.refresh(schedule=False)
        self.root.after(250, self.poll)


if __name__ == "__main__":
    app = tk.Tk()
    ControlCenter(app)
    app.mainloop()
