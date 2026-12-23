"""CARLA-style cone importer for the managed Gazebo asphalt world."""
import math
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk

from .assets import WORLDS, WORLDS_BY_ID
from .tracks import Placement, load_cones, recommended_mirror, start_gate, unsupported_cones

COMPETITION_TRACKS = {f"2027 {label}": WORLDS / "competition" / f"{key}_2027_cones.csv"
                      for key, label in (("acceleration", "Acceleration"), ("skidpad", "Skidpad"))}


class TrackImporter:
    def __init__(self, root, manager):
        self.root, self.manager, self.session = root, manager, manager.session
        root.geometry("920x760")
        root.minsize(780, 650)
        self.cones = []
        self.invalid_indices = set()
        self.buttons = []
        self.path = tk.StringVar(root)
        self.loaded_path = ""
        self.ox, self.oy, self.oz, self.yaw = (tk.StringVar(root, value="0") for _ in range(4))
        self.forward = tk.StringVar(root, value="0")
        self.scale = tk.StringVar(root, value="1.0")
        self.start_forward = tk.StringVar(root, value="0")
        self.invert_y = tk.BooleanVar(root, value=True)
        self.ground = tk.StringVar(root, value="project")
        self.summary = tk.StringVar(root, value="Choose a CSV or JSON file to begin.")
        self.feedback = tk.StringVar(root, value="Ready")
        self.layout()
        self.draw_map()

    def layout(self):
        root = self.root
        style = ttk.Style()
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("Heading.TLabel", font=("DejaVu Sans", 17, "bold"))
        style.configure("Caption.TLabel", font=("DejaVu Sans", 9))
        style.configure("Action.TButton", padding=(10, 8))
        style.configure("Launch.TButton", padding=(12, 12), font=("DejaVu Sans", 11, "bold"))

        scroller = tk.Canvas(root, highlightthickness=0, borderwidth=0)
        scroller.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar = ttk.Scrollbar(root, orient=tk.VERTICAL, command=scroller.yview)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        scroller.configure(yscrollcommand=scrollbar.set)
        body = ttk.Frame(scroller, padding=12)
        frame_window = scroller.create_window((0, 0), window=body, anchor="nw")
        body.bind("<Configure>", lambda _: scroller.configure(scrollregion=scroller.bbox("all")))
        scroller.bind("<Configure>", lambda e: scroller.itemconfigure(frame_window, width=e.width))
        ttk.Label(body, text="ASURT  /  Cone Track Importer", style="Heading.TLabel").pack(anchor="w")
        ttk.Label(body, text="Load a Formula Student CSV/JSON course, preview it in Gazebo, place cones and position the FSAI car.",
                  style="Caption.TLabel").pack(anchor="w", pady=(2, 12))

        file_box = ttk.LabelFrame(body, text="Track file", padding=10)
        file_box.pack(fill=tk.X)
        file_row = ttk.Frame(file_box)
        file_row.pack(fill=tk.X)
        file_entry = ttk.Entry(file_row, textvariable=self.path)
        file_entry.pack(side=tk.LEFT, fill=tk.X, expand=True)
        file_entry.bind("<Return>", lambda _: self.load_file())
        ttk.Button(file_row, text="Choose CSV / JSON", command=self.choose_file).pack(side=tk.LEFT, padx=(8, 0))
        presets = ttk.Frame(file_box)
        presets.pack(fill=tk.X, pady=(6, 0))
        ttk.Label(presets, text="Formula Student UK 2027:").pack(side=tk.LEFT, padx=(0, 8))
        for title in COMPETITION_TRACKS:
            ttk.Button(presets, text=title,
                       command=lambda name=title: self.load_competition_track(name)).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Label(file_box, textvariable=self.summary).pack(anchor="w", pady=(7, 0))
        dimensions = ttk.Frame(file_box)
        dimensions.pack(fill="x", pady=(6, 0))
        ttk.Label(dimensions, text="Track scale ×").pack(side="left")
        scale = ttk.Entry(dimensions, textvariable=self.scale, width=7)
        scale.pack(side="left", padx=6)
        scale.bind("<Return>", lambda _: self.draw_map())
        scale.bind("<KeyRelease>", lambda _: self.draw_map())
        ttk.Button(dimensions, text="2×", command=self.double_track).pack(side="left")
        self.dimensions = tk.StringVar(self.root)
        ttk.Label(dimensions, textvariable=self.dimensions).pack(side="left", padx=10)

        actions = ttk.LabelFrame(body, text="Gazebo actions", padding=8)
        actions.pack(fill=tk.X, pady=(8, 0))
        row = ttk.Frame(actions)
        row.pack(fill=tk.X)
        self.action(row, "Preview cones", "preview")
        self.action(row, "Spawn physical cones", "spawn")
        self.action(row, "Remove my cones", "clear")
        self.action(row, "Check status", "status")
        row2 = ttk.Frame(actions)
        row2.pack(fill=tk.X, pady=(6, 0))
        self.action(row2, "Find ground-supported placement", "find-placement")
        self.action(row2, "Preview car start", "car-preview")
        row3 = ttk.Frame(actions)
        row3.pack(fill=tk.X, pady=(6, 0))
        self.action(row3, "POSITION EXISTING FSAI CAR AT TRACK START", "place-car", emphasis=True)

        ttk.Label(actions, textvariable=self.feedback, wraplength=820).pack(anchor="w", pady=(7, 0))
        self.canvas = tk.Canvas(body, height=280, background="#f8fafc", highlightthickness=1,
                                highlightbackground="#cbd5e1")
        self.canvas.pack(fill=tk.X, pady=(10, 10))
        self.canvas.bind("<Configure>", lambda _: self.draw_map())

        cfg = ttk.LabelFrame(body, text="World placement (metres) — fixed course origin", padding=10)
        cfg.pack(fill=tk.X)
        first = ttk.Frame(cfg)
        first.pack(fill=tk.X)
        for label, variable, width in (
            ("X", self.ox, 12), ("Y", self.oy, 12),
            ("Z", self.oz, 9), ("Yaw °", self.yaw, 9)
        ):
            cell = ttk.Frame(first)
            cell.pack(side=tk.LEFT, padx=(0, 9))
            ttk.Label(cell, text=label).pack(anchor="w")
            ttk.Entry(cell, textvariable=variable, width=width).pack()
        ttk.Button(cfg, text="Use current FSAI position as origin", command=self.capture_hero).pack(anchor="w", pady=(9, 0))

        second = ttk.Frame(cfg)
        second.pack(fill=tk.X, pady=(8, 0))
        ttk.Checkbutton(second, text="Mirror Y (correct Trackdraw image coordinates)",
                        variable=self.invert_y, command=self.draw_map).pack(side=tk.LEFT)
        ttk.Label(second, text="Forward shift (m):").pack(side=tk.LEFT, padx=(20, 5))
        ttk.Entry(second, textvariable=self.forward, width=8).pack(side=tk.LEFT)
        ttk.Label(second, text="Car start offset (m):").pack(side=tk.LEFT, padx=(15, 5))
        start_entry = ttk.Entry(second, textvariable=self.start_forward, width=7)
        start_entry.pack(side=tk.LEFT)
        start_entry.bind("<KeyRelease>", lambda _: self.draw_map())
        third = ttk.Frame(cfg)
        third.pack(fill=tk.X, pady=(5, 0))
        ttk.Label(third, text="Height mode:").pack(side=tk.LEFT, padx=(0, 8))
        ttk.Radiobutton(third, text="Project onto asphalt", variable=self.ground,
                        value="project").pack(side=tk.LEFT)
        ttk.Radiobutton(third, text="Fixed Z (flat surface only)", variable=self.ground,
                        value="fixed").pack(side=tk.LEFT, padx=(12, 0))
        ttk.Label(cfg, text="Forward shift moves the WHOLE course; Car start offset moves ONLY the car along the first gate direction (0 = gate centre).",
                  style="Caption.TLabel", wraplength=825).pack(anchor="w", pady=(5, 0))
        ttk.Label(cfg, text="Find ground-supported placement checks the course footprint against the asphalt. "
                  "It changes the GUI fields only after all cone positions pass ground checks; "
                  "always preview the suggestion before spawning.",
                  style="Caption.TLabel", wraplength=825).pack(anchor="w")


        self.log = scrolledtext.ScrolledText(body, height=5, font=("DejaVu Sans Mono", 9),
                                            state=tk.DISABLED, wrap=tk.WORD)
        self.log.pack(fill=tk.BOTH, expand=True)
        ttk.Button(body, text="Place car by pose…", command=self.manual_pose).pack(anchor="w", pady=(8, 0))

        scroller.bind("<Enter>", lambda _: scroller.bind_all("<Button-4>", lambda _: scroller.yview_scroll(-3, "units")))
        scroller.bind("<Enter>", lambda _: scroller.bind_all("<Button-5>", lambda _: scroller.yview_scroll(3, "units")), add="+")
        scroller.bind("<Leave>", lambda _: (scroller.unbind_all("<Button-4>"), scroller.unbind_all("<Button-5>")))
        self.write_log("Use Choose CSV / JSON or load a competition preset.")

    def action(self, parent, label, mode, emphasis=False):
        button = ttk.Button(parent, text=label, command=lambda: self.perform(mode),
                            style="Launch.TButton" if emphasis else "Action.TButton")
        if emphasis:
            button.pack(fill="x")
        else:
            button.pack(side="left", padx=(0, 7))
        self.buttons.append(button)

    def write_log(self, message):
        self.log.configure(state="normal")
        self.log.insert("end", f"{message}\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def double_track(self):
        self.scale.set("2.0")
        self.draw_map()

    def choose_file(self):
        bundled = WORLDS / "track_examples"
        initial = Path(self.path.get()).expanduser().parent if self.path.get() else bundled
        path = filedialog.askopenfilename(parent=self.root, initialdir=initial if initial.is_dir() else Path.home(),
                                          filetypes=[("Cone tracks", "*.csv *.json")])
        if path:
            self.path.set(path)
            self.load_file()

    def load_competition_track(self, name):
        self.path.set(str(COMPETITION_TRACKS[name]))
        self.load_file()

    def load_file(self):
        try:
            path = Path(self.path.get()).expanduser()
            self.cones = load_cones(path)
            self.loaded_path = self.path.get()
            self.invert_y.set(recommended_mirror(path, self.cones))
            counts = [(sum(c.color == color for c in self.cones), color)
                      for color in ("blue", "yellow", "orange", "orange_big", "unknown")]
            summary = f"{len(self.cones)} cones" + "".join(f"  •  {count} {label}" for count, label in counts if count)
            try:
                gate = start_gate([Placement(mirror_y=self.invert_y.get()).transform(c) for c in self.cones])
                summary += f" | First gate {gate[3]:.2f} m"
            except ValueError:
                summary += " | Start needs an ordered blue/yellow gate"
            self.summary.set(summary)
            self.invalid_indices.clear()
            self.draw_map()
            self.write_log(f"Loaded {path.name}. Mirror Y: {'on' if self.invert_y.get() else 'off'}.")
            return True
        except (OSError, ValueError) as exc:
            self.cones = []
            self.summary.set(str(exc))
            self.draw_map()
            self.write_log(str(exc))
            return False

    def placement(self):
        return Placement(float(self.ox.get()), float(self.oy.get()), float(self.yaw.get()),
                         self.invert_y.get(), float(self.forward.get()),
                         float(self.oz.get()) if self.ground.get() == "fixed" else None,
                         float(self.scale.get()))

    def capture_hero(self):
        bridge = self.session.bridge
        if not bridge or not self.session.running:
            self.feedback.set("Start a Gazebo world to read the car pose.")
            return
        with bridge.lock:
            if not bridge.odom:
                self.feedback.set("Waiting for Gazebo odometry.")
                return
            pose = bridge.odom.pose.pose
            q = pose.orientation
            heading = math.degrees(math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)))
            for field, value in zip((self.ox, self.oy, self.oz, self.yaw),
                                    (pose.position.x, pose.position.y, pose.position.z, heading)):
                field.set(f"{value:.3f}")
        self.feedback.set("Course origin set from the current car pose.")

    def manual_pose(self):
        dialog = tk.Toplevel(self.root)
        dialog.title("Place car by pose")
        form = ttk.Frame(dialog, padding=12)
        form.pack(fill="both", expand=True)
        fields = [tk.StringVar(dialog, value="0") for _ in range(3)]
        for column, (label, value) in enumerate(zip(("X (m)", "Y (m)", "Yaw °"), fields)):
            ttk.Label(form, text=label).grid(row=0, column=column, sticky="w")
            ttk.Entry(form, textvariable=value, width=10).grid(row=1, column=column, padx=(0, 8))

        def place():
            try:
                pose = tuple(float(field.get()) for field in fields)
            except ValueError:
                messagebox.showerror("Place car", "Enter numeric coordinates and a heading.", parent=dialog)
                return
            def placed(_):
                if dialog.winfo_exists():
                    dialog.destroy()
                self.manager.keep_driving_window()

            self.manager.task(self.session.place_car, pose, status=self.feedback,
                              on_complete=placed)
        ttk.Button(form, text="Place car", command=place).grid(row=2, columnspan=3, sticky="e", pady=(8, 0))

    def perform(self, mode):
        if mode == "clear":
            self.manager.task(self.session.clear_track, status=self.feedback, on_complete=self.write_log)
            return
        if mode == "status":
            state = f"{self.session.world.name} · {len(self.session.owned_cones)} importer-owned cones" if self.session.running else "Gazebo is offline."
            self.feedback.set(state)
            self.write_log(state)
            return
        if (not self.cones or self.path.get() != self.loaded_path) and not self.load_file():
            return
        try:
            placement = self.placement()
            bounds = WORLDS_BY_ID[self.session.selection or "empty"].bounds
            if mode == "find-placement":
                suggestion = self.session.supported_placement(self.cones, placement)
                self.ox.set(f"{suggestion.x:.4f}")
                self.oy.set(f"{suggestion.y:.4f}")
                self.oz.set("0")
                self.ground.set("project")
                self.invalid_indices.clear()
                self.draw_map()
                self.feedback.set("Ground-supported placement found. Preview it before spawning.")
                self.write_log(f"Course origin: X {suggestion.x:.2f}, Y {suggestion.y:.2f}, yaw {suggestion.yaw:.1f}°.")
                return
            placed = [placement.transform(c) for c in self.cones]
            self.invalid_indices = unsupported_cones(placed, bounds)
            self.draw_map()
            placed = self.session.preview(self.cones, placement)
            if mode == "spawn":
                self.manager.task(self.session.spawn_track, self.cones, placement,
                                  status=self.feedback,
                                  on_complete=self.write_log)
            elif mode == "preview":
                if self.session.running:
                    self.manager.task(self.preview_in_world, placed, status=self.feedback, on_complete=self.write_log)
                else:
                    self.feedback.set(f"Previewed {len(placed)} cones in the layout.")
            else:
                offset = float(self.start_forward.get())
                start, _ = self.session.preview_car_start(start_offset=offset, course=placed)
                x, y, _, yaw = start
                if mode == "car-preview":
                    text = f"Car start: X {x:.2f} m, Y {y:.2f} m, yaw {math.degrees(yaw):.1f}°."
                    if self.session.running:
                        self.manager.task(self.preview_in_world, placed, start,
                                          status=self.feedback, on_complete=self.write_log)
                    else:
                        self.feedback.set(text)
                    self.write_log(text)
                elif mode == "place-car":
                    self.manager.task(lambda: self.session.place_car(start_offset=offset, expected_course=placed),
                                      status=self.feedback, on_complete=self.placement_complete)
        except (OSError, ValueError, RuntimeError) as exc:
            self.feedback.set(str(exc))
            self.write_log(str(exc))

    def placement_complete(self, message):
        self.write_log(message)
        self.manager.keep_driving_window()

    def preview_in_world(self, cones, start=None):
        if self.session.driving_video:
            return f"Previewed {len(cones)} cones in the layout. Spawn physical cones to see them in the driving window."
        try:
            self.session.transport.preview_layout(cones, start)
        except RuntimeError:
            return "Layout preview ready. Open the Gazebo viewer for in-world markers."
        return f"Previewed {'the car start and ' if start else ''}{len(cones)} cones in Gazebo."

    def draw_map(self) -> None:
        self.canvas.delete("all")
        width = max(self.canvas.winfo_width(), 720)
        height = max(self.canvas.winfo_height(), 280)
        if not self.cones:
            self.canvas.create_text(width / 2, height / 2, text="Blue/yellow cone layout appears here when you choose a track",
                                    fill="#64748b", font=("DejaVu Sans", 11))
            return
        try:
            scale = float(self.scale.get())
            if not .1 <= scale <= 8:
                raise ValueError()
        except ValueError:
            self.dimensions.set("Enter a scale between 0.1× and 8×.")
            return
        local = [Placement(mirror_y=self.invert_y.get(), scale=scale).transform(cone) for cone in self.cones]
        pts = [(cone.x, -cone.y, cone.color) for cone in local]
        min_x, max_x = min(p[0] for p in pts), max(p[0] for p in pts)
        min_y, max_y = min(p[1] for p in pts), max(p[1] for p in pts)
        self.dimensions.set(f"{max_x-min_x:.1f} × {max_y-min_y:.1f} m")
        spread_x, spread_y = max(max_x - min_x, 2), max(max_y - min_y, 2)
        scale = min((width - 68) / spread_x, (height - 60) / spread_y)
        offset_x = (width - spread_x * scale) / 2
        offset_y = (height - spread_y * scale) / 2

        def screen(x, y):
            return offset_x + (x - min_x) * scale, offset_y + (y - min_y) * scale

        for color, line_color in (("blue", "#2563eb"), ("yellow", "#eab308")):
            line = [screen(x, y) for x, y, c in pts if c == color]
            if len(line) > 1:
                coords = [n for point in line for n in point]
                self.canvas.create_line(*coords, fill=line_color, width=1.3)
            for x, y in line:
                self.canvas.create_oval(x - 2.3, y - 2.3, x + 2.3, y + 2.3,
                                        fill=line_color, outline="")
        for color, shade in (("orange", "#f97316"), ("orange_big", "#ea580c"), ("unknown", "#64748b")):
            for x, y, c in pts:
                if c == color:
                    sx, sy = screen(x, y)
                    radius = 4.5 if color == "orange_big" else 2.8
                    self.canvas.create_oval(sx-radius, sy-radius, sx+radius, sy+radius,
                                            fill=shade, outline="")
        for index in self.invalid_indices:
            if index >= len(pts):
                continue
            x, y, _ = pts[index]
            sx, sy = screen(x, y)
            self.canvas.create_line(sx-6, sy-6, sx+6, sy+6, fill="#dc2626", width=2)
            self.canvas.create_line(sx-6, sy+6, sx+6, sy-6, fill="#dc2626", width=2)
        try:
            x, y, theta, _ = start_gate(local)
            offset = float(self.start_forward.get())
            if math.isfinite(offset):
                x += offset * math.cos(theta)
                y += offset * math.sin(theta)
            sx, sy = screen(x, -y)
            self.canvas.create_oval(sx - 5, sy - 5, sx + 5, sy + 5,
                                    fill="#10b981", outline="#14532d", width=1)
            self.canvas.create_line(sx, sy, sx + 25 * math.cos(theta),
                                    sy - 25 * math.sin(theta), fill="#15803d", width=3, arrow=tk.LAST)
            self.canvas.create_text(sx + 10, sy - 14, text="START", fill="#166534",
                                    font=("DejaVu Sans", 9, "bold"))
        except ValueError:
            pass
        self.canvas.create_text(14, 14, anchor="w",
                                text="Blue left • Yellow right • Orange start/finish • Grey unclassified • Red X no ground",
                                fill="#475569", font=("DejaVu Sans", 9))
