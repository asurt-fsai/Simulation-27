"""Live Gazebo weather controls backed by the world's native weather service."""
import math
import re
import tkinter as tk
from tkinter import ttk

NUMERIC = {
    "sun_bearing": ("Sun azimuth (°)", 0, 360),
    "sun_elevation": ("Sun altitude (°)", 2, 90),
    "intensity": ("Sun intensity", 0, 2),
    "spin": ("Sun rotation (°/s)", -60, 60),
    "sweep": ("Sun sweep (°/s)", 0, 30),
    "air_c": ("Air temperature (°C)", -20, 55),
    "cloud_base": ("Cloud cover target (%)", 0, 100),
    "rain_rate": ("Rain particles/s", 0, 5000),
    "fog_visibility": ("Fog visibility (m)", 8, 300),
    "dust": ("Airborne dust (%)", 0, 100),
    "wetness_pct": ("Road wetness (%)", 0, 100),
    "standing_water_pct": ("Standing water (%)", 0, 100),
    "fog_rate": ("Fog particles/s", 0, 500),
    "road_grip": ("Dry grip baseline (μ)", .65, 1.),
}
SWITCHES = {"auto": "Automatic sun lighting", "night": "Night", "shadows": "Shadows",
            "rain": "Rain", "fog": "Fog"}


def parse_weather(reply):
    fields = dict(re.findall(r"(\w+)=([\w.+-]+)", reply))
    values = {key: float(fields[key]) for key in ("sun_bearing", "sun_elevation", "intensity", "spin", "sweep", "light")}
    values.update({key: fields[key] == "on" for key in ("auto", "night", "shadows")})
    for kind in ("rain", "fog"):
        condition, rate = re.search(rf"\b{kind} (on|off) rate=([\d.eE+-]+)", reply).groups()
        values[kind] = condition == "on"
        values[f"{kind}_rate"] = float(rate)
    values.update({key: float(fields.get(key, fallback))
                   for key, fallback in (("wetness", 0.), ("standing_water", 0.), ("surface_grip", 1.),
                                         ("air_c", 22.), ("asphalt_c", 22.),
                                         ("cloud_base", 0.), ("cloud_cover", 0.),
                                         ("fog_visibility", 65.), ("dust", 0.))})
    values["wetness_pct"] = 100 * values["wetness"]
    values["standing_water_pct"] = 100 * values["standing_water"]
    return values


def validated_weather(changes):
    result = {}
    for key, raw in changes.items():
        if key in SWITCHES and isinstance(raw, bool):
            result[key] = raw
        elif key in NUMERIC:
            value = float(raw)
            label, low, high = NUMERIC[key]
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"{label} must be between {low} and {high}.")
            result[key] = value
        else:
            raise ValueError(f"Invalid weather field {key!r}.")
    return result


class WeatherPanel:
    def __init__(self, root, manager, presets, status_only=False):
        self.root, self.manager, self.session = root, manager, manager.session
        self.status_only = status_only
        self.feedback = tk.StringVar(root, value="Connecting to Gazebo…")
        self.readout = tk.StringVar(root)
        self.values, self.loaded = {}, {}
        self.rain_timer = None
        self.status_timer = None
        root.geometry("425x390" if status_only else "950x735")
        root.minsize(*((390, 360) if status_only else (920, 670)))
        root.protocol("WM_DELETE_WINDOW", self.close)
        body = ttk.Frame(root, padding=16)
        body.pack(fill="both", expand=True)
        header = ttk.Frame(body)
        header.pack(fill="x")
        ttk.Label(header, text="Weather Status" if status_only else "Gazebo Weather Studio",
                  font=("DejaVu Sans", 17, "bold")).pack(side="left")
        ttk.Button(header, text="Read Gazebo", command=self.refresh).pack(side="right")
        if not status_only:
            self.controls(body, presets)
        ttk.Label(body, textvariable=self.readout, justify="left", wraplength=365 if status_only else 840).pack(
            anchor="w", pady=(10, 2))
        if not status_only:
            ttk.Label(body, text="Set wetness and standing water for the current surface. Rain and drainage continue afterward.",
                      wraplength=840).pack(anchor="w", pady=(1, 0))
        ttk.Label(body, textvariable=self.feedback, wraplength=365 if status_only else 800).pack(anchor="w", pady=4)
        self.style(body)
        self.refresh()
        if status_only:
            self.status_timer = root.after(2000, self.refresh_status)

    def style(self, body):
        style = ttk.Style(self.root)
        background, card, text, accent = "#142421", "#213530", "#f3f8f4", "#75dab0"
        for name in ("TFrame", "TLabel", "TLabelframe", "TCheckbutton", "Horizontal.TScale"):
            style.configure(f"Weather.{name}", background=card, foreground=text)
        style.configure("Weather.TLabelframe.Label", background=card, foreground=accent,
                        font=("DejaVu Sans", 10, "bold"))
        style.configure("Weather.TButton", background="#39584d", foreground=text, padding=(7, 5))
        style.map("Weather.TButton", background=[("active", "#497461")])
        style.configure("Weather.TEntry", fieldbackground=background, foreground=text, insertcolor=text)
        style.configure("Weather.Horizontal.TScale", troughcolor=background)

        def apply(widget):
            name = widget.winfo_class()
            widget.configure(style="Weather.Horizontal.TScale" if name == "TScale" else f"Weather.{name}")
            for child in widget.winfo_children():
                apply(child)

        self.root.configure(bg=background)
        apply(body)

    def close(self):
        for timer in (self.rain_timer, self.status_timer):
            if timer:
                self.root.after_cancel(timer)
        self.root.destroy()

    def controls(self, body, presets):
        columns = ttk.Frame(body)
        columns.pack(fill="both", expand=True, pady=(12, 4))
        groups = (("Sun & sky", ("sun_bearing", "sun_elevation", "intensity", "air_c", "cloud_base",
                                 "spin", "sweep", "auto", "night", "shadows")),
                  ("Weather & surface", ("rain_rate", "fog_visibility", "dust", "wetness_pct",
                                         "standing_water_pct", "road_grip", "rain", "fog")))
        for index, (title, fields) in enumerate(groups):
            group = ttk.LabelFrame(columns, text=title, padding=12)
            group.grid(row=0, column=index, padx=(0, 8) if not index else (0, 0), sticky="nsew")
            columns.columnconfigure(index, weight=1, uniform="weather")
            for key in fields:
                if key in NUMERIC:
                    label, low, high = NUMERIC[key]
                    row = ttk.Frame(group)
                    row.pack(fill="x", pady=3)
                    ttk.Label(row, text=label).pack(side="left")
                    var = self.values[key] = tk.DoubleVar(self.root, value=low)
                    ttk.Entry(row, width=9, textvariable=var).pack(side="right")
                    ttk.Scale(group, from_=low, to=high, variable=var, orient="horizontal").pack(fill="x")
                else:
                    var = self.values[key] = tk.BooleanVar(self.root)
                    ttk.Checkbutton(group, text=SWITCHES[key], variable=var).pack(anchor="w", pady=(3, 0))
            if not index:
                row = ttk.Frame(group)
                row.pack(fill="x", pady=(8, 0))
                ttk.Button(row, text="Sun toward car", command=lambda: self.align_sun(False)).pack(side="left")
                ttk.Button(row, text="Sun behind car", command=lambda: self.align_sun(True)).pack(side="right")
            else:
                row = ttk.Frame(group)
                row.pack(fill="x", pady=(10, 0))
                self.rain_seconds = tk.StringVar(self.root, value="60")
                ttk.Entry(row, textvariable=self.rain_seconds, width=6).pack(side="left")
                ttk.Label(row, text="seconds").pack(side="left", padx=(4, 8))
                ttk.Button(row, text="Timed rain", command=self.timed_rain).pack(side="left")
        actions = ttk.Frame(body)
        actions.pack(fill="x", pady=(7, 0))
        for preset in presets:
            ttk.Button(actions, text=preset, command=lambda name=preset: self.apply_preset(name)).pack(side="left", padx=(0, 4))
        buttons = ttk.Frame(body)
        buttons.pack(fill="x", pady=(5, 0))
        ttk.Button(buttons, text="Apply sliders", command=self.apply).pack(side="right")
        ttk.Button(buttons, text="Restore launch weather", command=self.restore).pack(side="right", padx=(0, 5))

    def timed_rain(self):
        try:
            seconds = float(self.rain_seconds.get())
            if not 1 <= seconds <= 3600:
                raise ValueError
        except ValueError:
            self.feedback.set("Enter between 1 and 3600 seconds of rain.")
            return
        if self.rain_timer:
            self.root.after_cancel(self.rain_timer)

        def start_timer(state):
            self.show(state)
            active = self.session.run

            def stop_rain():
                self.rain_timer = None
                if self.session.running and self.session.run == active:
                    if self.manager.future:
                        self.rain_timer = self.root.after(200, stop_rain)
                    else:
                        self.manager.task(self.session.set_weather, {"rain": False},
                                          on_complete=self.show, status=self.feedback)

            if self.root.winfo_exists():
                self.rain_timer = self.root.after(round(seconds * 1000), stop_rain)
                self.feedback.set(f"Rain timer running for {seconds:g} seconds.")

        self.manager.task(self.session.set_weather, {"rain": True}, on_complete=start_timer, status=self.feedback)

    def restore(self):
        self.manager.task(self.session.restore_weather, on_complete=self.show, status=self.feedback)

    def refresh_status(self):
        if not self.manager.future and self.session.running:
            self.refresh()
        elif not self.session.running:
            self.feedback.set("Gazebo session offline.")
        self.status_timer = self.root.after(2000, self.refresh_status)

    def refresh(self):
        self.manager.task(self.session.weather_state, on_complete=self.show, status=self.feedback)

    def show(self, state):
        if not self.root.winfo_exists():
            return
        self.loaded = state
        for key, var in self.values.items():
            var.set(round(state[key], 3) if key in NUMERIC else state[key])
        applied = state["applied_grip"]
        grip = f"{applied:.2f} μ" if applied is not None else "Awaiting car telemetry"
        tyres = f"{state['tyre_c']:.1f} °C" if state["tyre_c"] is not None else "Awaiting car telemetry"
        rain, fog = ("On" if state[key] else "Off" for key in ("rain", "fog"))
        text = (f"{state['world']} · {state['preset']}\n"
                f"Rain {rain} ({state['rain_rate']:g} particles/s)\n"
                f"Fog {fog} · Visibility {state['fog_visibility']:g} m · Dust {state['dust']:g}%\n"
                f"Cloud cover {state['cloud_cover']:.0f}%\n"
                f"Air {state['air_c']:.1f} °C · Asphalt {state['asphalt_c']:.1f} °C (est.)\n"
                f"Tyres {tyres} (est.)\n"
                f"Road wetness {state['wetness']:.0%} · Standing water {state['standing_water']:.0%}\n"
                f"Sun {state['sun_bearing']:g}° azimuth · {state['sun_elevation']:g}° altitude\n"
                f"Road grip target {state['grip_target']:.2f} μ · applied {grip}")
        self.readout.set(text if self.status_only else text.replace("\n", "   ·   "))
        self.feedback.set("Live · Gazebo weather available")

    def apply_preset(self, preset):
        self.manager.task(self.session.weather_preset_state, preset, on_complete=self.show, status=self.feedback)

    def apply(self):
        try:
            changes = {key: var.get() for key, var in self.values.items()
                       if key not in self.loaded or var.get() != round(self.loaded[key], 3)}
        except tk.TclError:
            self.feedback.set("Enter a number for each weather slider.")
            return
        self.manager.task(self.session.set_weather, changes, on_complete=self.show, status=self.feedback)

    def align_sun(self, behind):
        bridge = self.session.bridge
        odom = bridge.odom if bridge else None
        if odom is None:
            self.feedback.set("Waiting for the vehicle heading.")
            return
        q = odom.pose.pose.orientation
        angle = math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        self.values["sun_bearing"].set((angle + (180 if behind else 0)) % 360)
        self.apply()
