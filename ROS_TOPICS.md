# ASURT CARLA ROS 2 topic reference

This reference covers the public topics shipped in Release `v0.1.70-flat` and
current routing on Windows and Ubuntu, including the Windows noVNC profile.
A fresh install starts the CARLA bridge, ZED 2i, Velodyne LiDAR, LiDAR Cone Detection,
and ZED Legacy Converter. SLAM, planning, and control modules start off.
Saved module switches, local builds, and parameters can change the graph.
[Shipped module defaults](CARLA/Tools/RViz/modules.conf)

Open **System Manager → Tools → ROS Bags → Record** and select **Refresh live topics**
to see the names, types and publisher counts in the active simulator's ROS domain.
A count above zero means the topic has a publisher. To inspect the same graph
from an Ubuntu or WSL shell, set `domain` to the value shown by ROS Bags.

```bash
ASURT_ROS_DOMAIN_ID="$domain" ~/.local/share/asurt/current/bin/asurt exec ros2 topic list -t
```

## Default publishers

| Publisher | Topics |
| --- | --- |
| Bridge timing and frames | `/clock`, `/odom`, `/tf`, `/tf_static` |
| Bridge vehicle feedback | `/sim/feedback/autonomous_mode`, `/sim/feedback/battery/state`, `/sim/feedback/collision`, `/sim/feedback/gps`, `/sim/feedback/gps_vel`, `/sim/feedback/imu`, `/sim/feedback/motors`, `/sim/feedback/speed`, `/sim/feedback/steering_angle`, `/sim/feedback/steering_angles`, `/sim/feedback/tire_forces`, `/sim/feedback/vehicle_physics`, `/sim/feedback/vehicle_state` |
| Simulator lap observer (development) | `/sim/feedback/lap_count` (`std_msgs/msg/UInt32`), `/sim/feedback/lap_status` (`std_msgs/msg/String`, JSON) |
| Bridge diagnostics | `/ASU_RT_Carla_Telemetry_Node/transition_event`, `/carla_system_manager_node/component_health`, `/sim/ground_truth/boxes` |
| ZED 2i | `/zed/zed_node/cone_markers`, `/zed/zed_node/left/camera_info`, `/zed/zed_node/left/image_rect_color`, `/zed/zed_node/obj_det/objects`, `/zed/zed_node/odom`, `/zed/zed_node/pose`, `/zed/zed_node/rgb/cones_overlay`, `/zed/zed_node/right/camera_info`, `/zed/zed_node/right/image_rect_color` |
| Velodyne LiDAR | `/velodyne_points` |
| LiDAR Cone Detection | `/cluster_markers`, `/filtered_points`, `/lidar/cones` |
| ZED Legacy Converter | `/diagnostics/comp_time/perception`, `/perception/isOrangeCone`, `/perception_landmarks`, `/perception_markers`, `/status/perception_camera_node` |
| ROS 2 infrastructure | `/parameter_events`, `/rosout` |

The bridge advertises `/sim/feedback/collision` at startup and publishes
messages on contact. The ZED adapter uses the `/zed/zed_node` namespace.
It publishes `/zed/zed_node/odom`
(`nav_msgs/msg/Odometry`) and `/zed/zed_node/pose` (`geometry_msgs/msg/PoseStamped`)
from the same accepted bridge `/odom` sample. The odometry topic preserves
twist and covariances. `publish_legacy_motion_topics` controls both topics.
[Bridge publishers](CARLA/Simulator/Bridge/src/ros_apps/carla_telemetry_cpp/src/ros2_backend.cpp) · [Bundled ZED configuration](CARLA/Modules/Perception/Adapters/CARLA/Camera/asurt_zed2i_sim/config/zed2i.yaml)

The simulator lap observer uses the Track Importer placement and first paired
blue/yellow cone width to define an oriented square at the starting vehicle pose.
After leaving and rearming (at least 20 m or three square widths travelled,
whichever is greater, and at least three simulation seconds), a forward return
through the rear edge and center timing line increments the counter. The HUD,
MCP `simulator_status.lap`, ROS and MPC scenario reports share this observer's
state. Check `available` in `lap_status` before using the count; a zero on the
integer topic alone does not prove a valid gate is configured. Repositioning,
clearing the course, invalid observations and a new session invalidate or reset
the gate. This is a geometric start/finish detector, not a full-course or
competition penalty validator. The observer never ticks the world or commands
the vehicle. Both lap topics are included in MCP scenario bag presets.

## Follow an autonomous run

| Stage | Follow these topics |
| --- | --- |
| Timing and vehicle pose | The bridge publishes `/clock` (`rosgraph_msgs/Clock`), `/odom` (`nav_msgs/Odometry`) and `/tf` and `/tf_static` (`tf2_msgs/TFMessage`). Sensor timestamps and path frames use this context. |
| Camera perception | ZED 2i publishes `/zed/zed_node/obj_det/objects` to the ZED Legacy Converter. The converter publishes `/perception_landmarks` (`asurt_msgs/msg/LandmarkArray`, `base_link`) to the cone mapper and to planners in perception mode. |
| LiDAR perception | Velodyne publishes `/velodyne_points` (`sensor_msgs/msg/PointCloud2`, `velodyne`) to LiDAR Cone Detection and optional LeGO-LOAM LiDAR SLAM. LiDAR Cone Detection publishes the Velodyne cone landmarks on `/lidar/cones` (`asurt_msgs/msg/LandmarkArray`, `velodyne`). The legacy Fusion module can consume those landmarks. |
| Cone map | The FS-System-26 Cone Mapper uses `/perception_landmarks` and `/odom`. It publishes `/map/global_cones` (`asurt_msgs/msg/LandmarkArray`, `map`) to the geometric planners. FakeMAP and FakeSLAM can provide the same map topic. Deep Learning defaults to camera landmarks. |
| Planner | The selected autonomous planner publishes `/planning/<planner>/path` (`nav_msgs/Path`) and `/planning/<planner>/status` (`std_msgs/String`). The bundled planner IDs are `classical`, `acceleration`, `skidpad` and `deep_learning`. Deep Learning also publishes `/planning/deep_learning/raw_path` for comparison with the validated path. |
| Drive control | The active controller or its adapter reads the selected planner path. Controllers can use `/odom`, `/clock`, and `/sim/feedback/autonomous_mode` as required by their implementation. The controller publishes `/drive` (`ackermann_msgs/msg/AckermannDriveStamped`) to the bridge. |
| Vehicle response | Capture `/sim/feedback/speed`, `/sim/feedback/steering_angle`, `/sim/feedback/imu` and `/odom` to compare actual motion against `/drive`. `/sim/feedback/collision` carries contact events. |

The **Autonomous run** recording preset matches the live topics against a
predefined list of timing, landmark, map, path, controller and feedback streams.
Add the raw camera, LiDAR and calibration topics if you intend to rerun
perception or fusion. Add `/sim/feedback/collision` to capture impacts during
the run.
For a team planner, add its configured path and status topics after checking the
graph. In playback, **All recorded topics** can replay `/drive` on the isolated
domain used by the player and RViz.

## Connect a team module

In **Module Settings → Add module**, choose **GitHub link**, **ZIP file**, or
**Manually**. For a manual build, select the node executable and its ROS setup
script. Use the module's original topic names when configuring its inputs and
outputs. The **Inputs** tab shows discovered subscriptions and offers compatible
sources, including live publishers in the simulator's ROS domain.

| Module role | ASURT handoff |
| --- | --- |
| Perception | Publish camera cone detections to `/perception_landmarks` in `base_link` or LiDAR cone detections to `/lidar/cones` in `velodyne`. Both use `asurt_msgs/msg/LandmarkArray`. |
| SLAM or mapping | Publish the selected cone map to `/map/global_cones` using `asurt_msgs/msg/LandmarkArray` in `map`. |
| Planning | Register the module's driveable `nav_msgs/msg/Path` output. Bundled planners use `/planning/<planner>/path`. Select the registered path in **Sim Settings → Autonomous planner**. |
| Control | Enter the controller's original Ackermann command output, such as `/ackr` or `/drive`. System Manager routes `ackermann_msgs/msg/AckermannDriveStamped` to the bridge on `/drive`. If the controller's original path input is `/skidpad_2027/path`, that is the source to remap to a planner output such as `/planning/classical/path`. |

Module authors can provide `asurt-module.json` with `topic`, `drive_topic`,
`planner_input_topic`, and an `input_topics` mapping of original names to message
types. Use it for topic names that a source scan cannot resolve, or when the
package publishes multiple command or path streams. Verify the effective ROS
names after enabling the module. [Module registration guide](CARLA/Release/README.md#edit-a-module-or-tool)

## Weather and tyre grip

Weather Editor, MCP `set_weather`, and CARLA API changes apply to an active
FlatAsphalt or Silverstone Split session. Open **System Manager → Weather Status**
or call MCP `weather_status` to read the current weather and wheel grip.
**Start Rain** uses the selected rainfall intensity. Enable **Timer** to choose
when rainfall stops. Light rain builds a water film slowly. Heavy rain wets
the road faster and can collect standing water. When rain
stops, the sky moves back toward the selected cloud cover. Clear Noon clears
the sky and leaves the road to dry. **Clear Rain** stops the rain and dries the
road immediately. Sunlight, higher asphalt temperature, and
wind speed up drying. The estimated rubber temperature follows air and asphalt
temperature and adjusts grip around a generic operating band. At zero wetness
and standing water, the vehicle returns to its temperature-adjusted dry grip.

The tyre solver resolves contact, suspension, slip, and the local physical
material at each wheel. Use `/sim/feedback/tire_forces` while rolling to observe
slip ratio, the effective coefficient, and wheel loads. The manual tyre-friction
service takes priority while its friction trigger is present. The thermal and
wet-grip curves approximate the FSAI tyres pending measured compound data.

Fog and dust reduce contrast with scene distance on both ZED image topics and
in the driving window. Lens droplets fade after rain stops and dry faster in
sunlight. Wet asphalt has darker diffuse shading and more sky reflection at
shallow angles.
The adapter uses low-resolution CARLA depth for both effects and temporarily
falls back to uniform haze when depth is unavailable. Rain, fog and dust attenuate
LiDAR intensity, can drop weak returns and can produce sparse near-field returns
in `/velodyne_points`. These optical effects are approximate. The LiDAR topics,
timestamps and `PointCloud2` fields retain their usual format.

## Bridge and vehicle

| Topic | Publisher | Consumers or purpose |
| --- | --- | --- |
| `/clock` | CARLA telemetry bridge | Simulation time for ASURT modules, RViz and bag recording. ZED and Velodyne subscribe directly. |
| `/odom` | CARLA telemetry bridge | `nav_msgs/Odometry`, `map` → `base_link`. Required by the planners, controllers, cone mapper, trajectory, camera SLAM, LiDAR SLAM guard and alignment, fusion, and ZED camera adapter. |
| `/tf` | Bridge and enabled TF broadcasters | Dynamic transforms for RViz and ROS frame consumers. The bridge owns the vehicle pose. |
| `/tf_static` | Bridge/static TF broadcasters and ZED adapter | Sensor mounting transforms for RViz and ROS frame consumers. |
| `/drive` | One selected Control module, or the MCP reference driver in its own run | `ackermann_msgs/AckermannDriveStamped` consumed by the bridge in ROS driving mode. Speed is m/s and positive steering is left. |
| `/sim/feedback/autonomous_mode` | Bridge | ROS/manual mode (`std_msgs/msg/Bool`) for controllers and tools that monitor it. |
| `/sim/control/brake` | ROS operator or safety tools | `std_msgs/Bool` emergency brake consumed by the bridge. |
| `/sim/control/steering_angle_deg`, `/sim/control/velocity_rpm` | Legacy ROS control clients | Bridge inputs when configured for legacy vehicle-interface control. |
| `/sim/control/drag_coefficient` | Runtime tuning tools | Bridge input for drag coefficient. |
| `/sim/spawn_point`, `/sim/start`, `/sim/stop` | ROS operator tools | Bridge inputs for a spawn pose (`Pose2D`) and simulation start/stop (`Empty`). |
| `/sim/feedback/gps`, `/sim/feedback/gps_vel`, `/sim/feedback/imu` | Bridge | GPS fix, GPS velocity and IMU measurements for telemetry and recording. |
| `/sim/feedback/speed`, `/sim/feedback/steering_angle`, `/sim/feedback/steering_angles` | Bridge | Speed in m/s, steering in degrees and wheel joint angles. |
| `/sim/feedback/battery/state`, `/sim/feedback/motors` | Bridge | Battery and motor telemetry. |
| `/sim/feedback/tire_forces`, `/sim/feedback/vehicle_physics`, `/sim/feedback/vehicle_state` | Bridge | Wheel forces, physics settings and vehicle state for diagnostics. |
| `/sim/feedback/collision` | Bridge | `carla_msgs/msg/CarlaCollisionEvent` consumed by tests and MCP bag scoring. Messages are event-driven. |
| `/sim/ground_truth/boxes` | Bridge | Ground-truth marker boxes for visualization. |
| `/carla_system_manager_node/component_health`, `/ASU_RT_Carla_Telemetry_Node/transition_event` | Bridge lifecycle node | Component health and lifecycle events. |
| `/parameter_events`, `/rosout` | ROS 2 nodes | ROS parameter events and logging. |
| `/clicked_point`, `/initialpose` | RViz point and initial-pose tools | Point inspection and external localization integrations. |

`/drive`, `/sim/control/brake`, `/sim/control/drag_coefficient`,
`/sim/spawn_point`, `/sim/start`, and `/sim/stop` are bridge subscriptions.
The corresponding controller or operator tool supplies the publisher.
The **Release ROS brake** button explicitly clears the simulator's latched
`/sim/control/brake` command.

The [bridge configuration](CARLA/Simulator/Bridge/config/carla_interface_config.yaml) also
defines optional camera, LiDAR and feedback topics for sensor setups outside the
default ASURT profiles. Service names, including `/sim/control/force_manual_control`,
are listed separately there.

If the simulated VCU handshake is enabled, the bridge publishes
`/sim/vcu/handshake/challenge` (`std_msgs/msg/Bool`) and
`/sim/vcu/handshake/state` (`std_msgs/msg/String`). The AI-side responder
publishes `/sim/vcu/handshake/response` (`std_msgs/msg/Bool`) to the bridge.

## Perception and SLAM

Inputs below are in addition to `/clock` for sim-time nodes. Only one provider
publishes `/map/global_cones` and `/map/global_cones_markers` in a run. FakeMAP
and FakeSLAM read the managed cone placements and the CARLA world through the
simulator API. They also publish `/slam/cone_map_status`.

| Module | Inputs | Outputs and consumers |
| --- | --- | --- |
| ZED 2i Stereo Camera | CARLA stereo camera, `/odom` | `/zed/zed_node/left/image_rect_color`, `/zed/zed_node/right/image_rect_color`, `/zed/zed_node/left/camera_info`, `/zed/zed_node/right/camera_info` for recording and camera tools. `/zed/zed_node/rgb/cones_overlay`, `/zed/zed_node/cone_markers` for RViz. `/zed/zed_node/obj_det/objects` to the ZED Legacy Converter. `/zed/zed_node/odom`, `/zed/zed_node/pose` for consumers of ZED motion. Static camera TF on `/tf_static`. |
| Velodyne LiDAR | CARLA LiDAR | `/velodyne_points` (`PointCloud2`) to LiDAR Cone Detection and LeGO-LOAM. |
| LiDAR Cone Detection | `/velodyne_points` | `/filtered_points` and `/cluster_markers` for RViz. `/lidar/cones` contains the Velodyne cone landmarks (`asurt_msgs/msg/LandmarkArray`, `velodyne`) for consumers such as Camera + LiDAR Fusion. |
| ZED Legacy Converter | `/zed/zed_node/obj_det/objects`, optional `/slam/distance` for orange-gate deduplication | `/perception_landmarks` (`LandmarkArray`, `base_link`) to Cone Landmark Mapper, Camera Landmark SLAM, Camera + LiDAR Fusion and Deep Learning. Map/perception configurations of the three geometric planners can also use it. `/perception_markers`, `/perception/isOrangeCone`, `/diagnostics/comp_time/perception`, `/status/perception_camera_node` for visualization and diagnostics. |
| Vehicle Trajectory (Odom) | `/odom` | `/slam/path`, `/slam/pose` to viewers, `/slam/distance` to the ZED Legacy Converter. |
| FS-System-26 Cone Mapper | `/perception_landmarks`, `/odom`. Optional ZED loop-closure inputs are `/zed/zed_node/path_map` and `/zed/zed_node/pose/status`. | `/map/global_cones` (`LandmarkArray`, `map`) to Classical, Acceleration and Skidpad. `/map/global_cones_markers` to RViz. `/diagnostics/comp_time/slam` for timing. |
| Cone Landmark Mapper (earlier ASURT build) | `/perception_landmarks`, `/odom` | `/map/global_cones`, `/map/global_cones_markers`, `/slam/cone_map_status`. |
| FakeMAP | Imported cone placements and actor ownership | `/map/global_cones`, `/map/global_cones_markers`, `/slam/cone_map_status`. |
| FakeSLAM | Imported cone placements, actor ownership and current CARLA hero pose | FakeMAP's three outputs plus `/slam/fake_slam_status`. |
| Camera Landmark SLAM (retired) | `/perception_landmarks`, `/odom`, optional external `/slam/camera/map_id` | `/slam/camera/pose`, `/slam/camera/map`, `/slam/camera/map_markers`, `/slam/camera/path`, `/slam/camera/status` for localization diagnostics. |
| LeGO-LOAM LiDAR SLAM | `/velodyne_points`, `/odom` guard | `/slam/lidar/odom`, `/slam/lidar/mapped_adjusted` and the streams listed below. The alignment module consumes `/slam/lidar/mapped_adjusted`. |
| LiDAR Odometry Alignment (retired) | `/slam/lidar/mapped_adjusted`, `/odom` | `/slam/lidar/normalized_odom` to fusion, `/slam/lidar/normalization_status` to diagnostics. |
| Camera + LiDAR Fusion (retired) | `/perception_landmarks`, `/lidar/cones`, `/odom`, optional `/slam/lidar/normalized_odom` | `/slam/fusion/landmarks`, `/slam/fusion/markers`, `/slam/fusion/global_cones`, `/slam/fusion/global_cones_markers`, `/slam/fusion/pose`, `/slam/fusion/status` for diagnostics. |

LeGO-LOAM's default VLP-32C configuration uses the following pipeline topics.

| Producer | Inputs | Other outputs |
| --- | --- | --- |
| Image projection | `/velodyne_points` | `/slam/lidar/full_cloud_projected`, `/slam/lidar/full_cloud_info`, `/slam/lidar/ground_cloud`, `/slam/lidar/segmented_cloud`, `/slam/lidar/segmented_cloud_pure`, `/slam/lidar/segmented_cloud_info`, `/slam/lidar/outlier_cloud`, `/slam/lidar/cone_cloud`, `/slam/lidar/cone_cloud_marker` |
| Feature association | Segmented cloud, segmented cloud info and outlier cloud from projection | `/slam/lidar/laser_cloud_sharp`, `/slam/lidar/laser_cloud_less_sharp`, `/slam/lidar/laser_cloud_flat`, `/slam/lidar/laser_cloud_less_flat`, `/slam/lidar/laser_cloud_corner_last`, `/slam/lidar/laser_cloud_surf_last`, `/slam/lidar/outlier_cloud_last`, `/slam/lidar/odom_raw` |
| Map optimization | Last corner, surface and outlier clouds, cone cloud and raw odometry | `/slam/lidar/key_poses`, `/slam/lidar/local_map`, `/slam/lidar/mapped_odom`, `/slam/lidar/history_cloud`, `/slam/lidar/corrected_cloud`, `/slam/lidar/recent_cloud`, `/slam/lidar/mapped_adjusted`, `/slam/lidar/loop_closure`, `/slam/lidar/laps`, `/slam/lidar/cone_map`, `/slam/lidar/cone_map_marker`, `/loop_detected_odom` |
| Transform fusion | `/slam/lidar/odom_raw`, `/slam/lidar/mapped_odom` | `/slam/lidar/odom` |

See the [LeGO-LOAM topic configuration](CARLA/Modules/SLAM/Modules/LiDARMapping/LeGO-LOAM/config/asurt_vlp32c.yaml).

## PathPlanning and Control

| Planner | Inputs in bundled profile | Outputs |
| --- | --- | --- |
| Classical Cone Path Planner | `/map/global_cones`, `/odom` | `/planning/classical/path`, `/planning/classical/markers`, `/planning/classical/status` |
| Acceleration Path Planner | `/map/global_cones`, `/odom` | `/planning/acceleration/path`, `/planning/acceleration/markers`, `/planning/acceleration/status` |
| Skidpad Path Planner | `/map/global_cones`, `/odom` | `/planning/skidpad/path`, `/planning/skidpad/markers`, `/planning/skidpad/status` |
| Deep Learning Cone Planner | `/perception_landmarks`, `/odom` | `/planning/deep_learning/path` contains the validated portion of the prediction through the last observed paired gate, stamped at the cone observation. `/planning/deep_learning/raw_path` is the full RViz prediction. `/planning/deep_learning/status` reports clipping and readiness. `/planning/deep_learning/inference_ms` reports model latency. |
| RViz Goal Pose (Classical cones) | `/goal_pose` from RViz, `/planning/classical/path`, `/planning/goal_pose/cancel` | `/planning/goal_pose/path`, `/planning/goal_pose/goal_marker` |
| RViz Goal Pose (earlier Dubins build) | `/goal_pose` from RViz, `/odom`, `/planning/goal_pose/cancel` | `/planning/goal_pose/path`, `/planning/goal_pose/status`, `/planning/goal_pose/goal_marker` |
| SLAM Track Goal (retired) | `/goal_pose` from RViz, `/map/global_cones`, `/slam/cone_map_status`, `/odom`, `/planning/track_goal/cancel` | `/planning/track_goal/path`, `/planning/track_goal/status`, `/planning/track_goal/goal_marker` |

The installed `asurt cancel-goal` command publishes the planner-specific cancel topics.
System Manager's **Tune MPC** button opens the independent restart-tuning panel.
For autonomous driving, choose a bundled planner path or the primary
`nav_msgs/msg/Path` topic of a registered team planner in **Module Settings →
Sim Settings → Autonomous planner**. The bundled FS-System-26 Simple and
Adaptive Pure Pursuit controllers take the selected planner path through their
adapter and publish `/drive`. The adapter uses `/odom` as the default odometry
source for Adaptive Pure Pursuit and passes paths to the controllers in
`base_link` on `/asurt/fs26/control/path`. It forwards odometry on
`/asurt/fs26/control/odom`. The bundled controllers report status on
`/status/simple_pure_pursuit` and `/status/adaptive_pure_pursuit`.
[FS-System-26 adapter](CARLA/Modules/Control/Launch/fs26_control_pair.py)

For a configured local controller, System Manager uses a relay with stable
topics as planner availability changes. The relay publishes
`/asurt/control/reference_path` to the controller. The controller sends commands
on `/asurt/control/controller_command`, and the relay forwards them to `/drive`
while a valid path is available. The managed Classical, Acceleration, and
Skidpad planners also buffer their public path topics for direct subscribers.
Brief publishing gaps reuse the last valid path for up to one second with its
original timestamp. An explicit empty path clears the buffer immediately.
[Module routing](CARLA/Tools/RViz/module_control.py) · [Planner path buffer](CARLA/Simulator/Launchers/planner_path_buffer.py)

### Proposed shared planner topic

`/planning/path` is a proposed team interface for the selected planner's
`nav_msgs/msg/Path` in `map`. Route one selected planner to it. The geometric
planners already emit `map` paths. A Deep Learning adapter would transform its
validated `base_link` path to `map` using the observation timestamp. Keep the
planner-specific paths available for recording and debugging.

### Legacy control topics

The following modules are retired in the `v0.1.69-flat` registry. These topic
names apply to older installs, bags, and local builds that still use them.

| Legacy controller | Inputs in addition to `/odom` and `/sim/feedback/autonomous_mode` | Outputs in addition to `/drive` |
| --- | --- | --- |
| Pure Pursuit (Goal Pose) | `/planning/goal_pose/path` | `/control/pure_pursuit/status`, `/control/pure_pursuit/command_preview`, `/control/pure_pursuit/target`, `/control/pure_pursuit/driven_path`, `/control/pure_pursuit/diagnostic_marker` |
| Stanley High-Speed Track | `/planning/track_goal/path`, `/planning/track_goal/status` | `/control/stanley/status`, `/control/stanley/command_preview`, `/control/stanley/target`, `/control/stanley/driven_path`, `/control/stanley/diagnostic_marker` |
| Pure Pursuit Autonomous | One active autonomous planner path | `/control/pure_pursuit_auto/status`, `/control/pure_pursuit_auto/command_preview` |
| Stanley High-Speed Autonomous | One active autonomous planner path | `/control/stanley_auto/status`, `/control/stanley_auto/command_preview` |

Path topics use `nav_msgs/Path`. Use `map` for fixed world points or `base_link`
with the observation timestamp for vehicle-relative points. These legacy controllers
require fresh simulation time and odometry. A blank or stale path stops the
controller, and the status topic names the missing prerequisite. Status topics
use JSON in `std_msgs/String`. Command previews use the Ackermann message and
are available for diagnostics and recording.
