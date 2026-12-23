"""RViz displays wired to the Gazebo bridge's ROS topics and QoS."""
import yaml


def display(plugin, name, topic=None, *, transient=False, **settings):
    value = {"Class": f"rviz_default_plugins/{plugin}", "Enabled": True, "Name": name, **settings}
    if topic:
        value["Topic"] = {"Value": topic, "History Policy": "Keep Last", "Depth": 1,
                          "Reliability Policy": "Reliable" if transient else "Best Effort",
                          "Durability Policy": "Transient Local" if transient else "Volatile"}
    return value


def config(view, planner_topic=""):
    grid = display("Grid", "Ground grid", **{"Plane Cell Count": 50, "Cell Size": 1})
    odom = display("Odometry", "Vehicle odometry", "/odom", Keep=1, **{"Position Tolerance": .1})
    cone_map = display("MarkerArray", "Global cone map", "/map/global_cones_markers", transient=True)
    reference = display("Path", "Managed controller reference", "/asurt/control/reference_path", Color="90; 235; 160")
    if view == "Perception":
        panels = [display("Image", "ZED cone overlay", "/zed/zed_node/rgb/cones_overlay"),
                  display("Image", "ZED left RGB", "/zed/zed_node/left/image_rect_color", Enabled=False),
                  display("Image", "ZED right RGB", "/zed/zed_node/right/image_rect_color", Enabled=False),
                  display("PointCloud2", "Raw Velodyne VLP-32C", "/velodyne_points", Style="Points", Enabled=False,
                          **{"Color Transformer": "AxisColor", "Axis": "Z", "Size (Pixels)": 1, "Decay Time": 0}),
                  display("PointCloud2", "LiDAR cone returns", "/filtered_points"),
                  display("MarkerArray", "ZED detected cones", "/zed/zed_node/cone_markers"),
                  display("MarkerArray", "Converted ZED cones", "/perception_markers", Enabled=False),
                  display("TF", "Sensor frames", **{"Show Names": False})]
    elif view == "Mapping":
        panels = [cone_map, odom]
    elif view == "Planning":
        path = display("Path", "Selected planner path" if planner_topic else "Managed planner path",
                       planner_topic or "/asurt/control/reference_path", Color="90; 235; 160")
        panels = [cone_map, path, odom]
    elif view == "Control":
        panels = [cone_map, reference, display("Path", "MPC predicted path", "/mpc/predicted_path", Color="249; 167; 84"),
                  display("Marker", "Simple Pure Pursuit target", "/marker_viz"), odom]
    else:
        raise ValueError(f"Unknown RViz preset: {view}")
    frame = "base_link" if view == "Perception" else "map"
    return {
        "Panels": [{"Class": "rviz_common/Displays", "Name": "Displays"},
                   {"Class": "rviz_common/Views", "Name": "Views"}],
        "Visualization Manager": {
            "Class": "", "Displays": [grid, *panels], "Enabled": True, "Name": "root",
            "Global Options": {"Background Color": "37; 46; 46", "Fixed Frame": frame, "Frame Rate": 15},
            "Tools": [{"Class": "rviz_default_plugins/Interact"},
                      {"Class": "rviz_default_plugins/MoveCamera"}],
            "Views": {"Current": {"Class": "rviz_default_plugins/Orbit", "Distance": 11 if view == "Perception" else 36,
                                  "Pitch": .85 if view == "Perception" else 1.27, "Yaw": 0.55,
                                  "Target Frame": "<Fixed Frame>"}, "Saved": None},
        },
        "Window Geometry": {"Width": 1100, "Height": 730, "Hide Left Dock": False, "Hide Right Dock": False},
    }


def write_preset(path, view, planner_topic=""):
    path.write_text(yaml.safe_dump(config(view, planner_topic), sort_keys=False))
