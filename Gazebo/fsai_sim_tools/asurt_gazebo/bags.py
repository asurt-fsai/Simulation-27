"""Run the installed ASURT ROS Bags window against a Gazebo session receipt."""
import os
from pathlib import Path
import signal
import sys
import tkinter as tk
from types import ModuleType

from .session import ASURT, STOCK, json_get


def main():
    receipt, settings = map(Path, sys.argv[1:])
    os.environ["ASURT_ROOT"] = str(ASURT)
    sys.path.insert(0, str(STOCK / "ROS Bags"))
    def running():
        state = json_get(receipt, None)
        if state:
            try:
                os.kill(state["server_pid"], 0)
            except ProcessLookupError:
                return None
        return state

    def live_domain(state):
        if not state or state["phase"] != "ready":
            raise ValueError("Start Gazebo and wait for its session to be ready.")
        return state["ros_domain_id"]

    # The stock window imports these two session hooks before building its UI.
    # Supply Gazebo's hooks within this dedicated process.
    session_hooks = ModuleType("session")
    session_hooks.LOG_ROOT = settings
    session_hooks.running_session = running
    sys.modules["session"] = session_hooks
    import bag_backend
    import ros_bags

    ros_bags.live_domain = bag_backend.live_domain = live_domain
    ros_bags.PREFERENCES = settings / "bag-topics.json"
    data = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local/share"))
    ros_bags.RECORDINGS = Path(os.environ.get("ASURT_GAZEBO_RECORDINGS", data / "asurt-gazebo/recordings"))
    ros_bags.SYNC = (*ros_bags.SYNC[:-2], "/imu", "/gps/fix")
    ros_bags.PRESETS["SLAM fusion"] = ros_bags.RAW + ros_bags.SYNC
    ros_bags.PRESETS["Gazebo control"] = (
        "/clock", "/tf", "/tf_static", "/odom", "/drive", "/sim/feedback/autonomous_mode",
        "/sim/feedback/brake_engaged", "/map/global_cones", "/map/global_cones_markers",
        "/asurt/control/reference_path", "/asurt/control/controller_command")
    root = tk.Tk()
    panel = ros_bags.BagWindow(root)
    root.title("ASURT | Gazebo ROS Bags")
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(panel, "shutdown_signal", True))
    root.mainloop()


if __name__ == "__main__":
    main()
