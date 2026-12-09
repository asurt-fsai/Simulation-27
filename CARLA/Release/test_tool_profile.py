"""Verify UI profile and ROS-domain routing without starting CARLA."""

import fcntl
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Simulator/Launchers"))
with patch.dict(sys.modules, {"carla": SimpleNamespace(), "yaml": SimpleNamespace()}):
    import session


class ToolProfileTest(unittest.TestCase):
    def test_portable_stock_tool_does_not_use_stale_workspace_file(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            relative = Path("RViz/mpc_tuning_panel.py")
            workspace = root / "tools" / relative
            bundled = root / "libexec/asurt-stock-tools" / relative
            for path, text in ((workspace, "stale"), (bundled, "release")):
                path.parent.mkdir(parents=True)
                path.write_text(text)
            with patch.object(session, "ROOT", root), patch.object(session, "TOOLS", root / "tools"), \
                 patch.dict(os.environ, ASURT_PORTABLE="1"):
                self.assertEqual(session.stock_tool(relative), bundled)
                bundled.unlink()
                with self.assertRaises(FileNotFoundError):
                    session.stock_tool(relative)
                os.environ.pop("ASURT_PORTABLE")
                self.assertEqual(session.stock_tool(relative), workspace)

    def test_portable_supervisor_prefers_the_same_bundled_registry_as_manager(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            tools = root / "tools"
            stale = tools / "RViz"
            bundled = root / "libexec/asurt-stock-tools/RViz"
            stale.mkdir(parents=True)
            bundled.mkdir(parents=True)
            (stale / "modules.conf").write_text("old registry")
            (bundled / "modules.conf").write_text("control_team_mpc")
            with patch.object(session, "ROOT", root), patch.object(session, "TOOLS", tools), \
                 patch.dict(os.environ, ASURT_PORTABLE="1"):
                self.assertEqual(session.module_registry_directory(), bundled)
                os.environ.pop("ASURT_PORTABLE")
                self.assertEqual(session.module_registry_directory(), stale)

    def test_tune_mpc_opens_independently_in_active_domain(self):
        active = {"profile": "windows", "phase": "ready", "display": ":0", "host": "127.0.0.1",
                  "port": 2000, "state": "/tmp/fixture/state.json", "ros_domain_id": 173}
        with TemporaryDirectory() as directory, \
             patch.dict(os.environ, DISPLAY=":1", ROS_DOMAIN_ID="46"), \
             patch.object(session, "LOG_ROOT", Path(directory)), \
             patch.object(session, "running_session", return_value=active), \
             patch.object(session, "tool_path", side_effect=lambda action, path: path), \
             patch.object(session, "run_session_tool") as run:
            session.tool("auto", "tune-mpc", [], expected_session=active["state"])
        cmd, env, _, state, action = run.call_args.args
        self.assertEqual(Path(cmd[1]).name, "mpc_tuning_panel.py")
        self.assertEqual(env["ROS_DOMAIN_ID"], "173")
        self.assertEqual(env["DISPLAY"], ":0")
        self.assertEqual(state, active["state"])
        self.assertEqual(action, "tune-mpc")

    def test_tune_mpc_can_open_without_simulator(self):
        with TemporaryDirectory() as directory, \
             patch.dict(os.environ, DISPLAY=":0", ASURT_PROFILE="windows"), \
             patch.object(session, "LOG_ROOT", Path(directory)), \
             patch.object(session, "running_session", return_value=None), \
             patch.object(session, "tool_path", side_effect=lambda action, path: path), \
             patch.object(session, "run_session_tool") as run:
            session.tool("auto", "tune-mpc", [])
        self.assertEqual(Path(run.call_args.args[0][1]).name, "mpc_tuning_panel.py")
        self.assertIsNone(run.call_args.args[3])

    def test_rviz_uses_the_simulators_ros_domain(self):
        active = {"profile": "novnc", "phase": "ready", "display": ":1", "host": "127.0.0.1",
                  "port": 2000, "state": "/tmp/fixture/state.json", "ros_domain_id": 173}
        with TemporaryDirectory() as directory, \
             patch.dict(os.environ, DISPLAY=":1", ROS_DOMAIN_ID="46", ASURT_ROS_DOMAIN_ID="46"), \
             patch.object(session, "LOG_ROOT", Path(directory)), \
             patch.object(session, "running_session", return_value=active), \
             patch.object(session, "tool_path", side_effect=lambda action, path: path), \
             patch.object(session, "run_session_tool") as run:
            session.tool("novnc", "rviz", [])
        env = run.call_args.args[1]
        self.assertEqual(env["ROS_DOMAIN_ID"], "173")
        self.assertEqual(env["ASURT_ROS_DOMAIN_ID"], "173")

    def test_novnc_manager_opens_beside_a_locked_windows_manager(self):
        with TemporaryDirectory() as directory, \
             patch.object(session, "LOG_ROOT", Path(directory)), \
             patch.object(session, "running_session", return_value=None), \
             patch.object(session, "tool_path", side_effect=lambda action, path: path), \
             patch.object(session, "wake_novnc", return_value={"DISPLAY": ":1"}), \
             patch.object(session, "run_session_tool") as run:
            tools = Path(directory) / "tools"
            tools.mkdir()
            with (tools / "manager-windows.lock").open("a") as native_manager, \
                 (tools / "manager.lock").open("a") as old_manager:
                for lock in (native_manager, old_manager):
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                session.tool("novnc", "manager", [])
            run.assert_called_once()
            self.assertTrue((tools / "manager-novnc.lock").is_file())

    def test_reopening_active_map_does_not_start_a_duplicate_supervisor(self):
        active = {"map_key": "flat-asphalt", "profile": "novnc", "phase": "ready", "state": "/tmp/fixture/state.json"}
        with patch.object(sys, "argv", ["session.py", "novnc", "open-map", "--map", "flat-asphalt"]), \
             patch.object(session, "running_session", return_value=active), \
             patch.object(session, "supervisor") as supervisor:
            session.main()
        supervisor.assert_not_called()
