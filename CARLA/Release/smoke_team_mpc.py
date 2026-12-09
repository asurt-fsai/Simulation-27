"""Isolated ROS smoke test for a built Team MPC prefix; never attaches to CARLA."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from dataclasses import replace
from math import sin, cos
from unittest.mock import patch

# The caller provides a ROS Humble environment. This domain is isolated from ASURT.
os.environ["ROS_DOMAIN_ID"] = "197"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/RViz"))
import mpc_tuning as tuning
import module_control as modules
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath, Odometry
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock

def main(prefix):
    prefix = prefix.resolve()
    env = dict(os.environ, AMENT_PREFIX_PATH=str(prefix) + ":" + os.environ.get("AMENT_PREFIX_PATH",""),
               LD_LIBRARY_PATH=str(prefix / "lib") + ":" + os.environ.get("LD_LIBRARY_PATH",""))
    rclpy.init()
    node = Node("asurt_mpc_release_smoke")
    states = []
    sub = node.create_subscription(String, "/mpc/tuning_state", lambda msg: states.append(json.loads(msg.data)), 10)
    odom_pub = node.create_publisher(Odometry, "/odom", 10)
    path_pub = node.create_publisher(RosPath, modules.CONTROL_REFERENCE_TOPIC, 10)
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    predictions = []
    pred_sub = node.create_subscription(RosPath, "/mpc/predicted_path", lambda msg: predictions.append(len(msg.poses)), 10)
    process = None
    def stop():
        nonlocal process
        if process is not None:
            process.terminate()
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            process = None
    def start():
        nonlocal process
        process = subprocess.Popen(command, env=env, cwd=fixture)
    def tick_clock():
        clock_pub.publish(Clock(clock=node.get_clock().now().to_msg()))
    def wait_state(predicate, timeout=15):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            if process.poll() is not None:
                raise RuntimeError(f"MPC exited {process.returncode}")
            tick_clock()
            rclpy.spin_once(node, timeout_sec=.1)
            if states and predicate(states[-1]):
                return states[-1]
        raise RuntimeError("Timed out waiting for MPC state")
    def publish_input():
        path = RosPath()
        path.header.frame_id="map"
        path.header.stamp=node.get_clock().now().to_msg()
        for i in range(80):
            theta=i*.03
            p=PoseStamped(header=path.header)
            p.pose.position.x=25*sin(theta)
            p.pose.position.y=25*(1-cos(theta))
            p.pose.orientation.z=sin(theta/2)
            p.pose.orientation.w=cos(theta/2)
            path.poses.append(p)
        odom=Odometry(header=path.header, child_frame_id="base_link")
        odom.pose.pose.orientation.w=1.0
        odom.twist.twist.linear.x=2.0
        odom_pub.publish(odom)
        path_pub.publish(path)
    try:
        with tempfile.TemporaryDirectory() as temp:
            fixture=Path(temp)
            installed=fixture/"installed"
            (installed/"libexec").mkdir(parents=True)
            (installed/"libexec/asurt-mpc").symlink_to(prefix, target_is_directory=True)
            # Simulate an older, stale editable workspace on the Legion.
            (installed/"tools/RViz").mkdir(parents=True)
            (installed/"tools/RViz/run_bundled_mpc.sh").write_text("exit 99\n")
            (installed/"tools/RViz/mpc_tuning.py").write_text("raise RuntimeError('stale workspace')\n")
            (installed/"libexec/asurt-stock-tools").mkdir()
            bundled = installed/"libexec/asurt-stock-tools/RViz"
            bundled.symlink_to(Path(tuning.__file__).resolve().parent, target_is_directory=True)
            config=fixture/"config"
            root=config/"asurt/mpc-presets"
            env.update(ASURT_ROOT=str(installed), ASURT_PORTABLE="1", XDG_CONFIG_HOME=str(config),
                       XDG_CACHE_HOME=str(fixture/"cache"))
            # Exercise the packaged registry entry and the production launch
            # command, including both relay remaps and the startup snapshot.
            registry=fixture/"modules.conf"
            registry.write_text(next(line for line in modules.REGISTRY.read_text().splitlines()
                                     if line.startswith("control_team_mpc|"))+"\n")
            with patch.object(modules, "ROOT", installed), patch.object(modules, "REGISTRY", registry), \
                 patch.dict(os.environ, ASURT_PORTABLE="1", XDG_CACHE_HOME=str(fixture/"cache")):
                selected, = modules.shipped_modules()
                command=replace(selected, controller_relay=True,
                                arguments=("--ros-args", "-p", "csv_enabled:=false", "--")).command()
            assert modules.CONTROL_REFERENCE_TOPIC in " ".join(command)
            assert modules.CONTROL_COMMAND_TOPIC in " ".join(command)
            assert str(bundled/"run_bundled_mpc.sh") in command
            default=tuning.read_json(prefix/"share/mpc_controller/config/cost.json")
            path,rev=tuning.startup_snapshot(root,default)
            start()
            baseline=wait_state(lambda s:s["revision"]==rev)
            assert baseline["cost"]==tuning.read_json(path)
            assert node.count_publishers("/drive")==0
            values=tuning.weights(default)
            values["q_c"]*=1.25
            values["r_dDelta"]*=1.2
            values.update(weight_state=2.0, weight_control=3.0,
                          weight_slack=2e9, ref_velocity=12.0)
            tuning.stage(root,default,values)
            count=len(states)
            after=wait_state(lambda s:len(states)>count)
            assert after["pid"]==baseline["pid"] and after["revision"]==rev
            assert after["cost"]==baseline["cost"]
            stop()
            states.clear()
            path2,rev2=tuning.startup_snapshot(root,default)
            start()
            changed=wait_state(lambda s:s["revision"]==rev2)
            assert changed["pid"]!=baseline["pid"] and rev2!=rev
            assert changed["cost"]==tuning.read_json(path2)
            assert changed["cost"]["q_c"]==values["q_c"]
            assert changed["cost"]["r_dDelta"]==values["r_dDelta"]
            for key in tuning.ADDED_FIELDS:
                assert changed["cost"][key] == values[key]
            assert node.count_publishers("/drive")==0
            # Stimulate the actual compiled solver with a curved path in this isolated
            # domain. Report status separately from closed-loop CARLA acceptance.
            publish_input()
            deadline=time.monotonic()+8
            while time.monotonic()<deadline:
                tick_clock()
                rclpy.spin_once(node,timeout_sec=.1)
                if process.poll() is not None: raise RuntimeError("MPC exited during solve")
                if states and states[-1]["status"] in ("solved","solver_degraded") and predictions:
                    break
                if not predictions:
                    publish_input()
            if not predictions or states[-1]["status"] not in ("solved","solver_degraded"):
                raise RuntimeError("No solver prediction produced")
            assert node.count_publishers("/drive")==0
            assert node.count_publishers(modules.CONTROL_COMMAND_TOPIC)==1
            print("MPC restart smoke verified:",json.dumps({"baseline":rev,"changed":rev2,
                "status":states[-1]["status"],"solver_status":states[-1]["solver_status"],
                "prediction_points":predictions[-1],"managed_launcher":True}))
    finally:
        stop()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=="__main__":
    main(Path(sys.argv[1]))
