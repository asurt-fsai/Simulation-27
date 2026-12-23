"""Nonblocking update checks and installer progress for the System Manager."""
import json
import os
import shutil
import subprocess
import time
import tkinter as tk
from tkinter import messagebox

from .session import json_get, json_save

CHANNELS = ("Testing", "Release")
PHASE_PREFIX = "Gazebo update: "


class Updates:
    def __init__(self, root, session, is_closing):
        self.root, self.is_closing = root, is_closing
        self.preference = session.config / "updates.json"
        self.log = session.state / "update.log"
        self.tag = os.environ.get("ASURT_GAZEBO_INSTALLED_TAG", "")
        default = "Testing" if self.tag.startswith("gazebo-testing-") else "Release"
        try:
            channel = json_get(self.preference, {}).get("channel", default)
        except (AttributeError, OSError, ValueError):
            channel = default
        self.channel = tk.StringVar(root, value=channel if channel in CHANNELS else default)
        self.status = tk.StringVar(root, value=f"Installed {self.tag}" if self.tag else
                                   "Updates are available from an installer-managed copy.")
        self.state = tk.StringVar(root, value="idle")
        launcher = os.environ.get("ASURT_GAZEBO_LAUNCHER")
        host = shutil.which("distrobox-host-exec") if os.environ.get("ASURT_GAZEBO_IN_DISTROBOX") else None
        self.command = ([host] if host else []) + [launcher] if launcher else []
        self.available = None

    def set_channel(self, _event=None):
        self.available = None
        self.state.set("idle")
        try:
            json_save(self.preference, {"channel": self.channel.get()})
        except OSError as exc:
            self.status.set(f"Could not save the update channel. {exc}")
            return
        self.status.set(f"{self.channel.get()} channel saved.")

    def check(self, startup=False):
        if not self.command or self.is_closing() or self.state.get() in {"checking", "installing"}:
            return
        self.available = None
        channel = self.channel.get()
        self.state.set("checking")
        self.status.set(f"Checking the {channel} channel…")
        try:
            process = subprocess.Popen([*self.command, "--check-update", "--channel", channel.lower(), "--json"],
                                       text=True, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                       stderr=subprocess.STDOUT)
        except OSError as exc:
            self.state.set("idle")
            self.status.set(f"Could not check for updates. {exc}")
            return
        deadline = time.monotonic() + 40

        def finish():
            if process.poll() is None:
                if time.monotonic() >= deadline or self.is_closing():
                    process.kill()
                    process.communicate()
                    self.status.set("Update check timed out. Try again from Module Settings.")
                    self.state.set("idle")
                else:
                    self.root.after(200, finish)
                return
            output, _ = process.communicate()
            try:
                if process.returncode:
                    detail = output.strip().splitlines()
                    raise ValueError(detail[-1] if detail else f"Updater exited with code {process.returncode}.")
                result = json.loads(output)
                tag = result["available"]
                if result["channel"] != channel.lower() or (tag is not None and not isinstance(tag, str)):
                    raise ValueError("The updater returned an unexpected response.")
            except (ValueError, KeyError, TypeError) as exc:
                self.status.set(f"Could not check for updates. {exc}")
                self.state.set("idle")
                return
            self.available = tag
            installed = result.get("installed", self.tag)
            self.status.set(f"{tag} is available on {channel}. Installed {installed}." if tag else
                            f"Installed {installed}. No update is available on {channel}.")
            self.state.set("idle")
            if startup and tag and not self.is_closing() and messagebox.askyesno(
                    "Gazebo update available",
                    f"{tag} is available on {channel}. You have {installed}.\n\n"
                    "Install now? Gazebo will close once the update is ready. Reopen it from the desktop shortcut.",
                    default="no", parent=self.root):
                if self.channel.get() == channel and self.available == tag:
                    self.install()

        self.root.after(150, finish)

    def install(self):
        if not self.available or self.is_closing() or self.state.get() != "idle":
            return
        command = [*self.command, "--update", "--channel", self.channel.get().lower(),
                   "--expect-tag", self.available]
        try:
            with self.log.open("w") as output:
                process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=output,
                                           stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as exc:
            self.status.set(f"Could not start the update. {exc}")
            return
        self.state.set("installing")
        started = time.monotonic()
        phase = "Checking the release manifest…"
        self.status.set(phase)

        def watch():
            nonlocal phase
            try:
                with self.log.open("rb") as log:
                    log.seek(max(0, log.seek(0, os.SEEK_END) - 16384))
                    lines = log.read().decode(errors="replace").splitlines()
            except OSError:
                lines = []
            phase = next((line[len(PHASE_PREFIX):] for line in reversed(lines) if line.startswith(PHASE_PREFIX)), phase)
            result = process.poll()
            if result is None:
                elapsed = int(time.monotonic() - started)
                self.status.set(f"{phase} ({elapsed}s)\nLog: {self.log}")
                self.root.after(500, watch)
                return
            self.available = None
            if result:
                last = next((line for line in reversed(lines) if line.strip()), "Update failed.")
                self.status.set(f"{last}\nLog: {self.log}")
            else:
                self.status.set(f"Update finished. Reopen Gazebo to use the new version.\nLog: {self.log}")
            self.state.set("idle")

        self.root.after(500, watch)
