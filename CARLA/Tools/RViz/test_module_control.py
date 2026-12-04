"""Module enablement tests without touching the running simulator."""
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
import unittest
from unittest import mock

import module_control as mod
import module_inputs
import slam_settings


class ModuleSwitchTests(unittest.TestCase):
    def test_bundled_controller_accepts_drive_output_and_explicit_output_enable(self):
        base = next(module for module in mod.shipped_modules() if module.name == "control_fs26_simple")
        entry = {"label": base.label, "group": base.group, "topic": base.topic,
                 "drive_topic": "/control/acceleration/command", "edited": True,
                 "arguments": ["--ros-args", "-p", "output_enabled:=true"]}
        controller = next(m for m in mod.definitions({base.name: entry}) if m.name == base.name)
        self.assertFalse(controller.local)
        self.assertIn("output_enabled:=true", controller.command())
        self.assertIn("/control/acceleration/command:=/drive", controller.command())

    def test_zed_detection_model_is_a_quoted_ros_parameter(self):
        selected = "/mnt/c/Users/Team/Models/my export.onnx"
        entries = mod.definitions({"zed2i": {"yolo_model_path": selected},
                                   "velodyne": {"yolo_model_path": selected}})
        modules = {entry.name: entry for entry in entries}
        option = f"yolo_model_path:={json.dumps(selected)}"
        self.assertIn(option, modules["zed2i"].command())
        self.assertNotIn(option, modules["velodyne"].command())
        bundled = next(entry for entry in mod.definitions({}) if entry.name == "zed2i")
        self.assertNotIn(option, bundled.command())

    def test_mpc_uses_geometry_override_without_editing_the_installed_model(self):
        with tempfile.TemporaryDirectory() as temporary, mock.patch.dict(
                os.environ, {"XDG_CACHE_HOME": temporary}):
            root = Path(temporary)
            executable = root / "lib/mpc_controller/mpc_controller_node"
            executable.parent.mkdir(parents=True)
            executable.write_bytes(b"model_path\0")
            model = root / "share/mpc_controller/config/model.json"
            model.parent.mkdir(parents=True)
            model.write_text('{"wheelbase": 1.575, "dt": 0.05}')
            args = mod.mpc_model_arguments(str(executable), ())
            generated = Path(json.loads(args[2].removeprefix("model_path:=")))
            self.assertEqual(json.loads(generated.read_text()), {"wheelbase": 1.53, "dt": 0.05})
            self.assertEqual(json.loads(model.read_text())["wheelbase"], 1.575)
            self.assertEqual(mod.mpc_model_arguments(str(executable), ("-p", "model_path:=custom")), ())
            model.write_text('{"wheelbase": 1.6}')
            self.assertEqual(mod.mpc_model_arguments(str(executable), ()), ())

    def test_topic_dropdowns_offer_bundled_and_live_compatible_publishers(self):
        publishers = {"/bag/points": module_inputs.CLOUD, "/bag/image": "sensor_msgs/msg/Image",
                      "/lidar/private_output": module_inputs.CLOUD}
        cloud = module_inputs.topic_choices("/velodyne_points", module_inputs.CLOUD, publishers,
                                           outputs=("/lidar/private_output",))
        self.assertEqual(cloud, ("/bag/points", "/filtered_points"))
        self.assertEqual(module_inputs.topic_choices("/perception_landmarks", module_inputs.LANDMARKS,
                                                     {"/bag/local_cones": module_inputs.LANDMARKS}),
                         ("/bag/local_cones",))
        internal = "/asurt/planner_output/planning/classical/path"
        paths = module_inputs.topic_choices("/path", module_inputs.PATH, {
            "/asurt/control/reference_path": module_inputs.PATH, internal: module_inputs.PATH,
            **{topic: module_inputs.PATH for topic in module_inputs.CONTROLLER_PREVIEWS},
        }, controller=True)
        self.assertIn("/planning/skidpad/path", paths)
        self.assertNotIn("/asurt/control/reference_path", paths)
        self.assertNotIn(internal, paths)
        self.assertTrue(module_inputs.CONTROLLER_PREVIEWS.isdisjoint(paths))
        _, remaps = module_inputs.selections({"input_settings": {"topics": {"/path": internal}}})
        self.assertEqual(remaps, {"/path": "/planning/classical/path"})

    def test_cone_source_switches_the_dependency_and_ros_parameter(self):
        def planner(mode, topics=None):
            entries, _, enabled = mod.module_plan(mod.definitions({
                "planning_classical": {"input_settings": {"modes": {"input_source": mode}, "topics": topics or {}}},
            }), {"planning_classical": True, "slam_cone_map": False, "zed_converter": False})
            return next(module for module in entries if module.name == "planning_classical"), enabled

        mapped, enabled = planner("map")
        self.assertEqual(mapped.dependencies, ("slam_cone_map",))
        self.assertFalse(enabled["planning_classical"])
        perception, enabled = planner("perception", {"/perception_landmarks": "/test/landmarks"})
        self.assertEqual(perception.dependencies, ())
        self.assertTrue(enabled["planning_classical"])
        self.assertIn('/perception_landmarks:=/test/landmarks', perception.command())
        self.assertIn('input_source:="perception"', perception.command())
        self.assertEqual(planner("auto")[0].dependencies, ())

    def test_cone_mapper_can_run_alongside_fake_map(self):
        entries = mod.definitions({})
        enabled = {"slam_fake": True, "slam_cone_map": True, "zed_converter": True, "zed2i": True}
        _, _, effective = mod.module_plan(entries, enabled)
        self.assertTrue(effective["slam_fake"])
        self.assertTrue(effective["slam_cone_map"])

        _, _, effective = mod.module_plan(entries, dict(enabled, zed_converter=False))
        self.assertTrue(effective["slam_fake"])
        self.assertFalse(effective["slam_cone_map"])

    def test_new_controller_keeps_independent_input_remaps_and_routes_selected_path(self):
        entries = mod.definitions({
            "team_controller": {"binary": "/tmp/team_controller", "label": "Team Controller",
                                "group": "Control", "topic": "/team/status", "drive_topic": "/drive",
                                "planner_input_topic": "/reference",
                                "input_settings": {"topics": {"/reference": "/test/path", "/odom": "/test/odom"}}},
        })
        plan, _, _ = mod.module_plan(entries, {"team_controller": True}, automatic_planner=lambda _: "",
                                     relay_controller=True)
        controller = next(module for module in plan if module.name == "team_controller")
        self.assertEqual(controller.planner_topic, "/test/path")
        self.assertEqual(controller.command()[7], f"/reference:={mod.CONTROL_REFERENCE_TOPIC}")
        self.assertIn("/odom:=/test/odom", controller.command())
        self.assertNotIn("/reference:=/test/path", controller.command())

    def test_discovery_reads_ros_inputs_and_modes_without_running_source(self):
        with tempfile.TemporaryDirectory() as directory:
            package = Path(directory)
            (package / "example.py").write_text("""
from nav_msgs.msg import Odometry as Odom
from asurt_msgs.msg import LandmarkArray
raise RuntimeError("This source must never be executed")
class Consumer:
    def create(self):
        self.declare_parameter('cone_topic', '/cones')
        self.source = str(self.get_parameter('cone_source').value)
        if self.source not in ('front', 'rear'):
            raise ValueError('unsupported source')
        self.create_subscription(LandmarkArray, self.get_parameter('cone_topic').value, self.cones, 10)
        self.create_subscription(Odom, '/odom', self.odom, 10)
""")
            (package / "other.cpp").write_text("""
// node->create_subscription<nav_msgs::msg::Path>("/comment", 10, cb);
node->create_subscription<nav_msgs::msg::Path>("/tracking_path", 10, cb);
""")
            (package / "asurt-module.json").write_text(
                '{"input_topics":{"/extra":"sensor_msgs/msg/Image"}}')
            found, modes = module_inputs.scan_inputs(package)
        self.assertEqual(found, {"/odom": "nav_msgs/msg/Odometry", "/cones": "asurt_msgs/msg/LandmarkArray",
                                 "/tracking_path": "nav_msgs/msg/Path", "/extra": "sensor_msgs/msg/Image"})
        self.assertEqual(modes["cone_source"]["choices"], {"front": "Front", "rear": "Rear"})

    def test_detected_mpc_subscription_resolves_native_topic_before_remapping(self):
        with tempfile.TemporaryDirectory() as directory:
            package = Path(directory)
            (package / "config").mkdir()
            (package / "config/nodes.json").write_text('{"topics":{"reference_path":"/skidpad_2027/path"}}')
            (package / "mpc.cpp").write_text('''
const auto config = loadJson("nodes.json");
const auto topics = config.value("topics", json{});
const auto path = topics.value("reference_path", "/path");
reference = create_subscription<nav_msgs::msg::Path>(path, 10, callback);
''')
            inputs, _ = module_inputs.scan_inputs(package)
        self.assertEqual(inputs, {"/skidpad_2027/path": module_inputs.PATH})
        detected = module_inputs.planner_subscription(inputs)
        controller = {"binary": "/tmp/mpc", "label": "MPC", "group": "Control", "topic": "/mpc/status",
                      "drive_topic": "/drive", "detected_planner_input": detected}
        entries = mod.definitions({"team_controller": controller})
        driver = next(module for module in entries if module.name == "team_controller")
        self.assertEqual(driver.planner_input_topic, "/skidpad_2027/path")
        plan, _, _ = mod.module_plan(entries, {"team_controller": True},
                                     automatic_planner=lambda _: "/planning/classical/path", relay_controller=True)
        selected = next(module for module in plan if module.name == "team_controller")
        self.assertEqual(selected.planner_topic, "/planning/classical/path")
        self.assertIn(f"/skidpad_2027/path:={mod.CONTROL_REFERENCE_TOPIC}", selected.command())
        self.assertEqual(module_inputs.planner_subscription(dict(inputs, **{"/other": module_inputs.PATH})), "")

    def test_imported_controller_uses_the_original_command_topic_for_remapping(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            executable = root / "lib/example/example_node"
            executable.parent.mkdir(parents=True)
            executable.touch()
            package = root / "share/example"
            package.mkdir(parents=True)
            (package / "package.xml").touch()
            (package / "controller.py").write_text("""
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Path
self.create_subscription(Path, '/input_path', self.receive, 10)
self.create_publisher(AckermannDriveStamped, '/ackr', 10)
""")
            self.assertEqual(module_inputs.executable_package(executable), package)
            inputs, _, outputs = module_inputs.scan_topics(package)
        self.assertEqual(module_inputs.planner_subscription(inputs), "/input_path")
        self.assertEqual(module_inputs.output_defaults(outputs), ("/drive", "/ackr"))
        ambiguous = dict(outputs, **{"/command_preview": outputs["/ackr"]})
        self.assertEqual(module_inputs.output_defaults(ambiguous), ("", ""))

    def test_switching_to_a_local_build_keeps_saved_input_settings(self):
        settings = {"modes": {"input_source": "perception"}, "topics": {"/odom": "/test/odometry"}}
        with tempfile.TemporaryDirectory() as directory, mock.patch.multiple(
                mod, CONFIG=Path(directory), STATE_LOCK=Path(directory) / "lock",
                SOURCES=Path(directory) / "module-sources.json"):
            install = Path(directory) / "install"
            binary = install / "asurt_classical_planning/lib/asurt_classical_planning/classical_planner_node"
            binary.parent.mkdir(parents=True)
            binary.touch(mode=0o755)
            (install / "local_setup.bash").touch()
            mod.save_module_sources({"planning_classical": {"input_settings": settings}})
            mod.select_developer_build("planning_classical", install)
            saved = mod.module_sources()["planning_classical"]
            self.assertEqual(saved["input_settings"], settings)
            entry = next(module for module in mod.definitions() if module.name == "planning_classical")
            self.assertTrue(entry.local)
            self.assertIn("/odom:=/test/odometry", entry.command())

    def test_bundled_alias_preserves_launcher_and_dependent_switch(self):
        entries = mod.definitions({"team_lidar": {"bundled_id": "velodyne", "edited": True,
                                                   "label": "Team LiDAR", "group": "Sensors",
                                                   "topic": "/velodyne_points"}})
        by_name = {module.name: module for module in entries}
        self.assertNotIn("velodyne", by_name)
        self.assertEqual(by_name["team_lidar"].stock_id, "velodyne")
        self.assertTrue(by_name["team_lidar"].script.is_file())
        self.assertEqual(by_name["lidar_cones"].dependencies, ("team_lidar",))
        _, effective = mod.effective_states(entries, {"team_lidar": False})
        self.assertFalse(effective["lidar_cones"])

    def test_local_drive_output_is_remapped_and_exclusive(self):
        with tempfile.TemporaryDirectory() as directory, \
             mock.patch.object(mod, "CONFIG", Path(directory)), \
             mock.patch.object(mod, "STATE", Path(directory) / "modules.json"), \
             mock.patch.object(mod, "SOURCES", Path(directory) / "module-sources.json"), \
             mock.patch.object(mod, "STATE_LOCK", Path(directory) / "modules.lock"):
            binary = Path(directory) / "controller"
            binary.write_text("#!/bin/sh\n")
            binary.chmod(0o755)
            mod.save_module_sources({"team_drive": {"binary": str(binary), "label": "Team drive", "group": "Control",
                                                    "topic": "", "drive_topic": "/team/commands"}})
            module = next(entry for entry in mod.definitions() if entry.name == "team_drive")
            self.assertEqual(module.command()[-3:], ["--ros-args", "-r", "/team/commands:=/drive"])
            mod.save_switches({"control_fs26_simple": True})
            _, effective = mod.save_switches({"team_drive": True})
            self.assertTrue(effective["team_drive"])
            self.assertFalse(effective["control_fs26_simple"])

    def test_defaults_and_dependency_order(self):
        modules = mod.definitions({})
        perception = [m for m in modules if m.group == "Perception"]
        slam = [m for m in modules if m.group == "SLAM"]
        self.assertEqual([m.name for m in perception],
                         ["zed2i", "velodyne", "lidar_cones", "zed_converter"])
        self.assertTrue(all(m.default_enabled for m in perception))
        self.assertEqual(len(slam), 5)
        self.assertEqual({module.label for module in slam if module.name in mod.FAKE_PROVIDERS},
                         {"FakeMAP", "FakeSLAM"})
        self.assertFalse(any(m.default_enabled for m in slam))

    def test_fusion_requires_both_sources(self):
        modules = mod.definitions({"slam_fusion": {"binary": "/tmp/local_fusion"}})
        for dep in ("zed_converter", "lidar_cones"):
            desired, effective = mod.effective_states(modules, {"slam_fusion": True, dep: False})
            self.assertTrue(desired["slam_fusion"])
            self.assertFalse(effective["slam_fusion"])
        _, effective = mod.effective_states(modules, {"slam_fusion": True})
        self.assertTrue(effective["slam_fusion"])

    def test_persisted_switch_blocks_only_related_dependents(self):
        with tempfile.TemporaryDirectory() as directory, \
             mock.patch.object(mod, "CONFIG", Path(directory)), \
             mock.patch.object(mod, "STATE", Path(directory) / "modules.json"), \
             mock.patch.object(mod, "SOURCES", Path(directory) / "module-sources.json"), \
             mock.patch.object(mod, "STATE_LOCK", Path(directory) / "modules.lock"):
            desired, effective = mod.save_switches({"velodyne": False})
            self.assertFalse(effective["velodyne"])
            self.assertFalse(effective["lidar_cones"])
            self.assertTrue(effective["zed2i"])
            self.assertTrue(effective["zed_converter"])
            self.assertTrue(desired["lidar_cones"])
            reloaded = mod.saved_overrides()
            self.assertIs(reloaded["velodyne"], False)
            _, effective = mod.save_switches({"velodyne": True})
            self.assertTrue(effective["lidar_cones"])
            mod.save_switches({"slam_fake": True})
            desired, effective = mod.save_switches({"slam_fake_slam": True})
            self.assertTrue(effective["slam_fake_slam"])
            self.assertFalse(desired["slam_fake"])
            self.assertFalse(mod.saved_overrides()["slam_fake"])
            mod.save_switches({"control_fs26_simple": True})
            desired, effective = mod.save_switches({"control_fs26_adaptive": True})
            self.assertTrue(effective["control_fs26_adaptive"])
            self.assertFalse(desired["control_fs26_simple"])
            self.assertFalse(effective["planning_goal_pose"])

    def test_only_fs26_control_is_bundled_and_retired_local_selection_survives(self):
        controls = [module.name for module in mod.definitions({}) if module.group == "Control"]
        self.assertEqual(controls, ["control_fs26_simple", "control_fs26_adaptive"])
        entries = mod.definitions({"control_stanley_auto": {"binary": "/tmp/my_stanley",
                                                           "setup": "/tmp/local_setup.bash"}})
        old = next(module for module in entries if module.name == "control_stanley_auto")
        self.assertTrue(old.local)
        self.assertEqual(old.binary, "/tmp/my_stanley")
        self.assertEqual(old.setup, "/tmp/local_setup.bash")
        entries = mod.definitions({"control_stanley": {"binary": "/tmp/my_track_stanley"}})
        self.assertIn("planning_track_goal", {module.name for module in entries})
        self.assertIn("control_stanley", {module.name for module in entries})

    def test_status_explains_disabled_and_transitive_prerequisites(self):
        entries = mod.definitions({})
        plan = mod.module_plan(entries, {"planning_classical": True, "slam_cone_map": True,
                                         "zed_converter": False})
        with mock.patch.object(mod, "module_plan", return_value=plan):
            status = {row["id"]: row for row in mod.live_states()["modules"]}
        self.assertEqual(status["slam_cone_map"]["prerequisites"], ["ZED Legacy Converter"])
        self.assertIn("FS-System-26 Cone Mapper", status["planning_classical"]["status"])
        self.assertIn("ZED Legacy Converter (disabled)", status["planning_classical"]["status"])

    def test_autonomous_planner_topics_skip_manual_and_raw_preview(self):
        entries = mod.definitions({
            "team_planner": {"binary": "/tmp/team/planner", "label": "Team planner",
                             "group": "Planning", "topic": "/team/path"},
            "preview_alias": {"binary": "/usr/bin/true", "label": "Preview alias",
                              "group": "Planning", "topic": "/planning/deep_learning/raw_path"},
        })
        with mock.patch.object(mod, "definitions", return_value=entries):
            topics = mod.autonomous_planners()
            self.assertNotIn("/planning/deep_learning/raw_path", mod.autonomous_planners(include_explicit=True))
        self.assertIn("/team/path", topics)
        self.assertIn("/planning/deep_learning/path", topics)
        self.assertNotIn("/planning/deep_learning/raw_path", topics)
        self.assertNotIn("/planning/goal_pose/path", topics)
        self.assertNotIn("/planning/track_goal/path", topics)

    def test_previous_raw_preview_preference_uses_automatic(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory)
            (config / "autonomous-control.json").write_text(
                '{"planner_topic": "/planning/deep_learning/raw_path"}', encoding="utf-8")
            self.assertEqual(mod.autonomous_planner(config), "")

    def test_autonomous_planner_preference_persists_and_can_return_to_automatic(self):
        with tempfile.TemporaryDirectory() as directory, mock.patch.object(mod, "CONFIG", Path(directory)):
            self.assertEqual(mod.autonomous_planner(), "")
            mod.save_autonomous_planner("/planning/classical/path")
            self.assertEqual(mod.autonomous_planner(), "/planning/classical/path")
            mod.save_autonomous_planner("/planning/goal_pose/path")
            self.assertEqual(mod.autonomous_planner(), "/planning/goal_pose/path")
            with self.assertRaises(ValueError):
                mod.save_autonomous_planner("/planning/track_goal/path")
            mod.save_autonomous_planner("")
            self.assertEqual(mod.autonomous_planner(), "")

    def test_configured_local_controller_follows_the_selected_planner(self):
        settings = {
            "team_planner": {"binary": "/tmp/team/planner", "label": "Team planner",
                             "group": "Planning", "topic": "/team/path"},
            "team_controller": {"binary": "/tmp/team/controller", "label": "Team controller",
                                "group": "Control", "topic": "", "drive_topic": "/team/drive",
                                "planner_input_topic": "/planning/classical/path",
                                "arguments": ["--ros-args", "-r", "/planning/classical/path:=/manual/path"]},
        }
        entries = mod.definitions(settings)
        with tempfile.TemporaryDirectory() as directory, mock.patch.object(mod, "CONFIG", Path(directory)), \
             mock.patch.object(mod, "definitions", return_value=entries):
            base = next(module for module in entries if module.name == "team_controller")
            overrides = {"team_controller": True}

            def plan():
                planned, _, effective = mod.module_plan(entries, overrides)
                self.assertTrue(effective["team_controller"])
                self.assertEqual(next(m for m in planned if m.name == "team_planner"),
                                 next(m for m in entries if m.name == "team_planner"))
                return next(module for module in planned if module.name == "team_controller")

            self.assertEqual(plan(), base)
            mod.save_autonomous_planner("/team/path")
            selected = plan()
            self.assertNotEqual(selected, base)
            self.assertEqual(selected.command()[5:9],
                             ["--ros-args", "-r", "/planning/classical/path:=/team/path", "--"])
            self.assertEqual(selected.command()[-3:], ["--ros-args", "-r", "/team/drive:=/drive"])

            mod.save_autonomous_planner("/planning/classical/path")
            self.assertEqual(plan().command()[7], "/planning/classical/path:=/planning/classical/path")
            mod.save_autonomous_planner("")
            self.assertEqual(plan(), base)

    def test_automatic_local_controller_waits_for_an_observed_planner(self):
        settings = {
            "team_planner": {"binary": "/tmp/team/planner", "label": "Team planner",
                             "group": "Planning", "topic": "/team/path"},
            "team_controller": {"binary": "/tmp/team/controller", "label": "Team controller",
                                "group": "Control", "topic": "", "drive_topic": "/drive",
                                "planner_input_topic": "/team/reference"},
        }
        entries = mod.definitions(settings)
        overrides = {"team_controller": True, "team_planner": True}
        with tempfile.TemporaryDirectory() as directory, mock.patch.object(mod, "CONFIG", Path(directory)), \
             mock.patch.object(mod, "definitions", return_value=entries):
            detect = mock.Mock(return_value="")
            planned, desired, effective = mod.module_plan(entries, overrides, automatic_planner=detect)
            self.assertTrue(desired["team_controller"])
            self.assertFalse(effective["team_controller"])
            self.assertTrue(effective["team_planner"])
            self.assertIn("/team/path", detect.call_args.args[0])
            self.assertNotIn("/planning/goal_pose/path", detect.call_args.args[0])

            relay_plan, _, effective = mod.module_plan(entries, overrides, automatic_planner=detect,
                                                       relay_controller=True)
            self.assertTrue(effective["team_controller"])
            relayed = next(module for module in relay_plan if module.name == "team_controller")
            self.assertEqual(relayed.planner_topic, "")
            self.assertEqual(relayed.command()[5:11], [
                "--ros-args", "-r", f"/team/reference:={mod.CONTROL_REFERENCE_TOPIC}",
                "-r", f"/drive:={mod.CONTROL_COMMAND_TOPIC}", "--",
            ])
            detect.return_value = "/team/path"
            started, _, effective = mod.module_plan(entries, overrides, automatic_planner=detect)
            self.assertTrue(effective["team_controller"])
            controller = next(module for module in started if module.name == "team_controller")
            self.assertEqual(controller.command()[7], "/team/reference:=/team/path")
            self.assertNotEqual(started, planned)
            relay_plan, _, _ = mod.module_plan(entries, overrides, automatic_planner=detect,
                                               relay_controller=True)
            routed = next(module for module in relay_plan if module.name == "team_controller")
            self.assertEqual(routed.planner_topic, "/team/path")
            self.assertEqual(routed.command(), relayed.command())

            detect.return_value = "/unknown/path"
            _, _, effective = mod.module_plan(entries, overrides, automatic_planner=detect)
            self.assertFalse(effective["team_controller"])

            mod.save_autonomous_planner("/planning/classical/path")
            explicit, _, effective = mod.module_plan(entries, overrides, automatic_planner=detect)
            self.assertTrue(effective["team_controller"])
            self.assertEqual(next(m for m in explicit if m.name == "team_controller").planner_topic,
                             "/planning/classical/path")
            detect.assert_called_with(())

    def test_automatic_uses_a_discovered_input_for_an_unannotated_controller(self):
        entries = mod.definitions({
            "future_controller": {"binary": "/tmp/future/controller", "label": "Future controller",
                                  "topic": "", "group": "Control", "drive_topic": "/drive"},
        })
        with tempfile.TemporaryDirectory() as directory, mock.patch.object(mod, "CONFIG", Path(directory)):
            detect_input = mock.Mock(return_value="")
            overrides = {"future_controller": True}
            _, _, effective = mod.module_plan(entries, overrides, automatic_planner=lambda topics: "",
                                               controller_input=detect_input)
            self.assertTrue(effective["future_controller"])
            detect_input.return_value = "/future/reference"
            plan, _, effective = mod.module_plan(entries, overrides,
                                                  automatic_planner=lambda topics: "/planning/classical/path",
                                                  controller_input=detect_input)
        self.assertTrue(effective["future_controller"])
        controller = next(module for module in plan if module.name == "future_controller")
        self.assertEqual(controller.command()[7], "/future/reference:=/planning/classical/path")

    def test_managed_controller_keeps_its_command_when_planner_availability_changes(self):
        sources = {
            "team_controller": {"binary": "/tmp/team/controller", "label": "Team controller",
                                "group": "Control", "topic": "", "drive_topic": "/team/drive",
                                "planner_input_topic": "/team/reference"},
        }
        entries = mod.definitions(sources)

        def plan(modules, topic, *, relay=True):
            with mock.patch.object(mod, "autonomous_planner", return_value=""):
                result, _, effective = mod.module_plan(
                    modules, {"team_controller": True}, automatic_planner=lambda _: topic,
                    relay_controller=relay)
            if relay:
                self.assertTrue(effective["team_controller"])
            return next(module for module in result if module.name == "team_controller")

        waiting = plan(entries, "")
        self.assertTrue(waiting.controller_relay)
        command = waiting.command()
        self.assertIn(f"/team/reference:={mod.CONTROL_REFERENCE_TOPIC}", command)
        self.assertIn(f"/team/drive:={mod.CONTROL_COMMAND_TOPIC}", command)
        for topic in ("/planning/classical/path", "", "/planning/acceleration/path",
                      "/planning/skidpad/path", "/planning/deep_learning/path"):
            with self.subTest(topic=topic):
                entry = plan(entries, topic)
                self.assertEqual(entry.planner_topic, topic)
                self.assertEqual(entry.command(), command)

        direct = plan(entries, "/planning/classical/path", relay=False)
        self.assertFalse(direct.controller_relay)
        self.assertIn("/team/reference:=/planning/classical/path", direct.command())
        self.assertIn("/team/drive:=/drive", direct.command())

    def test_noise_settings_persist_independently_and_reject_invalid_values(self):
        with tempfile.TemporaryDirectory() as directory, \
             mock.patch.dict("os.environ", {"XDG_CONFIG_HOME": directory}):
            self.assertEqual(slam_settings.read_settings(), {"fake_map": 0., "fake_slam": 0.})
            saved = {"fake_map": .05, "fake_slam": .12}
            slam_settings.save_settings(saved)
            self.assertEqual(slam_settings.read_settings(), saved)
            for invalid in (-.1, float("nan"), float("inf")):
                with self.assertRaises(ValueError):
                    slam_settings.save_settings(dict(saved, fake_slam=invalid))
            self.assertEqual(slam_settings.read_settings(), saved)

    def test_new_unconfigured_module_defaults_off(self):
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "launch.sh"
            script.write_text("#!/bin/bash\n")
            registry = Path(directory) / "modules.conf"
            registry.write_text(
                "future|root/tools/future/node|launch.sh|/future/output|-|"
                "Path Planning|Planner|off\n"
            )
            with mock.patch.object(mod, "REGISTRY", registry), \
                 mock.patch.object(mod, "ROOT", Path(directory)), \
                 mock.patch.object(mod, "STATE", Path(directory) / "state.json"):
                entries = mod.definitions({})
                desired, effective = mod.effective_states(entries)
            self.assertEqual(entries[0].label, "Planner")
            self.assertFalse(desired["future"])
            self.assertFalse(effective["future"])

    def test_process_match_requires_exact_entrypoint(self):
        # No signal is sent; just inspect running ROS console scripts.
        zed = mod.definitions()[0]
        for pid in mod.node_pids(zed):
            argv = (Path("/proc") / str(pid) / "cmdline").read_bytes().split(b"\0")
            self.assertIn(zed.binary.encode(), argv[:2])

    def test_status_reports_memory_for_an_exact_process_in_the_active_session(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            script = folder / "mapper.py"
            script.write_text("import sys\nsys.stdin.read()\n")
            module = mod.Module("test_mapper", str(script), None, "/test/global_cones",
                                "-", "SLAM", "Test Mapper", True)
            session = {"phase": "ready", "pid": os.getpid(), "log": directory, "module_config": directory}
            with subprocess.Popen([sys.executable, str(script)], stdin=subprocess.PIPE,
                                  env=dict(os.environ, ASURT_SESSION_LOG=directory)) as process:
                try:
                    with mock.patch.object(mod, "definitions", return_value=[module]):
                        status = mod.live_states(session)["modules"][0]
                        other_session = mod.live_states(dict(session, log=str(folder / "other")))["modules"][0]
                    self.assertEqual(status["pids"], [process.pid])
                    self.assertEqual(status["status"], "running")
                    self.assertGreater(status["memory_mib"], 0)
                    self.assertEqual(other_session["pids"], [])
                finally:
                    process.terminate()

    def test_status_follows_supervised_bundled_and_local_launchers_after_exec(self):
        bundled = mod.Module("acceleration", "/release/install/acceleration_node", None,
                             "/test/acceleration", "-", "Planning", "Acceleration", True)
        local = mod.Module("custom", "/workspace/install/custom-launcher", None,
                           "/test/custom", "acceleration", "Planning", "Custom", True, local=True)
        with tempfile.TemporaryDirectory() as directory, \
             mock.patch.object(mod, "definitions", return_value=[bundled, local]), \
             subprocess.Popen([sys.executable, "-c", "import sys; sys.stdin.read()"],
                              stdin=subprocess.PIPE, start_new_session=True) as process:
            try:
                for module in (bundled, local):
                    with self.subTest(module=module.name):
                        self.assertEqual(mod.node_pids(module, group=process.pid, supervisor=os.getpid()), [process.pid])
                        self.assertEqual(mod.node_pids(module, group=process.pid, supervisor=os.getppid()), [])
                        self.assertEqual(mod.node_pids(module), [])
                report = Path(directory) / "module-status.json"
                report.write_text(json.dumps({bundled.name: {"group": process.pid}}))
                session = {"phase": "ready", "pid": os.getpid(), "log": directory, "module_config": directory}
                acceleration, custom = mod.live_states(session)["modules"]
                self.assertEqual(acceleration["status"], "running")
                self.assertGreater(acceleration["memory_mib"], 0)
                self.assertEqual(custom["waiting_for"], [])
            finally:
                process.terminate()


if __name__ == "__main__":
    unittest.main()
