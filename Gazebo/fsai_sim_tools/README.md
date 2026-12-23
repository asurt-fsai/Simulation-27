# ASURT Gazebo System Manager

The manager runs an owned Gazebo Harmonic session under ROS 2 Humble. It uses a
private Gazebo Transport partition and its own ROS domain, module registrations,
MPC settings, and run logs.

## Install and update

Download the installer from a `gazebo-v…` or `gazebo-testing-…` release in
Simulation-27. Both installers download and verify the matching Gazebo archive.

- **Ubuntu x86-64.** Run `bash Install-ASURT-Gazebo.sh`. Ubuntu 22.04 uses the
  native ROS 2 Humble and Gazebo Harmonic packages. Ubuntu 24.04 and 26.04
  run the same Jammy runtime in Distrobox with Podman or Docker. `--container`
  also selects Distrobox on 22.04.
- **Windows x64.** Run `powershell -NoProfile -ExecutionPolicy Bypass -File .\Install-ASURT-Gazebo.ps1`
  from Windows. The installer checks WSL 2 and WSLg, sets up Ubuntu 22.04
  when needed, and installs Gazebo inside that distro. Complete Ubuntu's
  first-run account setup when prompted. Use `-Distribution` to select an
  existing Ubuntu 22.04 distro and `-CheckOnly` to rerun the prerequisite checks.

Gazebo owns the vehicle assets and shared ROS modules in its release archive.
It installs and runs without a CARLA installation, download, client, or bridge.
The default installation is `~/.local/share/asurt-gazebo/`. The installer checks
Gazebo plugins, ROS interfaces, shared libraries, executable modules, planner
configuration and both ZED models before activating the build. The Windows
installer also tests Tk and Qt through WSLg. Desktop and menu shortcuts open the
Gazebo System Manager.

```bash
~/.local/share/asurt-gazebo/bin/asurt-gazebo --check
~/.local/share/asurt-gazebo/bin/asurt-gazebo --check-update --channel testing
~/.local/share/asurt-gazebo/bin/asurt-gazebo --update --channel release
```

In **Module Settings → Updates**, choose **Testing** or **Release**, then click
**Check for updates**. The manager saves this preference and offers **Install update**
if the selected channel has a candidate. CLI commands without `--channel` use the saved
preference. The updater prepares and checks the candidate before closing the
Gazebo manager, simulator, and tools it owns. Reopen the desktop shortcut when
installation finishes. Update output from the manager is saved in
`~/.local/state/asurt-gazebo/update.log`.

Gazebo Testing selects `gazebo-testing-N`. Gazebo Release selects `gazebo-vX.Y.Z`.
Both require the Gazebo manifest and publish with `--prerelease --latest=false`.
CARLA continues to use GitHub's Latest release and `testing-N` tags. The Gazebo
installer builds and verifies a new generation before switching its own `current`
link. It applies the stack version specified by that generation. Gazebo keeps
local modules, overrides and enablement in its settings directory. An executable
explicitly selected for a local module stays in use until you change it. Edits to
module settings that retain the bundled command follow the next bundled build.
Use **Use bundled build** to remove a local override.
After validation and activation, the installer removes superseded generations
that are idle and unreferenced by local overrides. Active generations are kept
until a subsequent install can remove them. Workspace files, recordings, and
local settings are stored separately.

## Run from source

On Ubuntu 22.04, install Gazebo Harmonic, ROS 2 Humble, the Gazebo Python
bindings (`python3-gz-transport13`, `python3-gz-msgs10`), the Gazebo Sim 8
development package (`libgz-sim8-dev`), Tk (`python3-tk`), Pillow with Tk support
(`python3-pil.imagetk`), NumPy (`python3-numpy`), OpenCV (`python3-opencv`) and
psutil (`python3-psutil`). The Gazebo bundle supplies the `asurt_msgs` underlay,
ZED detectors and models, legacy converter, LiDAR cone detection, external
planners, Trackdraw, and bundled MPC. Install the ROS Humble
`ackermann_msgs`, `rviz2`, and `rosbag2` packages for their corresponding tools.

From the `Gazebo` directory:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to fsai_sim_tools
source install/setup.bash
ros2 run fsai_sim_tools system-manager --domain 87
```

`fsai_sim_tools/system-manager --domain 87` also works from source after
building. For an out-of-tree plugin build, export `ASURT_GZ_PLUGIN_DIR` to the
directory containing `libasurt-gazebo-drive.so` and
`libweather-controller-system.so` along with `libasurt-gazebo-ultra-puck.so`.
For source development, set `ASURT_GAZEBO_MODULE_ROOT` to the extracted
`modules` directory and `ASURT_GAZEBO_VEHICLE_MESHES` to the bundled vehicle
visuals. `packaging/stage-ros-modules.py` refreshes the module archive from an
ASURT module export with an explicit allowlist.

## Operate

1. Select **Start Gazebo** to open the **ASURT Driving** window on Empty Asphalt.
   The simulator runs as a Gazebo server. Use **Map Switcher** for Skidpad and
   Acceleration, with their authored cones and start areas. Enable **Headless**
   in the map switcher when you only need the simulation and ROS 2 streams.
2. Open **Track Importer** from the Tools panel and choose an ASURT cone CSV or JSON. The map preview uses
   metres and +Y left. The manager estimates the mirror setting from file
   metadata or an ordered blue/yellow start gate. Toggle **Mirror Y** when
   checking datasets with a different frame or cone order. **Find ground-supported
   placement** finds a footprint within the asphalt and clear of the car. The
   **Track scale** field shows the footprint in metres and **2×** doubles both
   dimensions. Use 1× to retain the file's course dimensions. **Preview cones**
   validates the layout and **Preview car start** reports the planned pose before
   moving the car.
3. **Spawn physical cones** creates collidable cones in the running empty world.
   Select Overhead manually to see the fitted layout. Changing or clearing
   the layout acts only on importer-owned entities. A spawn that
   overlaps the parked car is rejected. Move the layout or use **Place car by
   pose**. **Place car at start** derives heading from an ordered entry gate and
   resets the planner frame and lap gate. For unordered datasets, use an
   explicit spawn pose.
4. In **Modules**, enable **FakeMAP** or **FakeSLAM**, the desired planner, and
   one controller. **Module Settings** opens the executable and input-remap forms.
   **Sim Settings** controls virtual cone faults and spawn noise. **Automatic** selects a planner when exactly one is enabled.
   If only the bundled Acceleration planner is enabled, importing an ordered circuit uses the bundled Classical Cone Path Planner for that course. The saved module switches are kept. Car placement keeps the brake latched until you enable keyboard or ROS driving.
   You can also select a planner explicitly. **Add module** registers an
   existing local executable, setup file, dependencies, and ROS remaps.
   **Remove registration** leaves its source and build on disk. Changes to
   the active pipeline latch the brake.
5. Click **Enable keyboard** in the driving window and use W/A/S/D. Release the
   throttle and stop the car before pressing **Q** to toggle forward or reverse.
   The HUD shows **D · Forward** or **R · Reverse**. Tab cycles
   Chase, Cockpit and Overhead. Space latches the brake. To use autonomous
   driving, enable FakeMAP or FakeSLAM, a compatible path planner, and one
   controller. **Control** includes Team MPC and both FS-System-26 Pure Pursuit
   variants. **Enable ROS** in the driving window and **Release ROS brake** in
   the manager use the same checks for a stopped car and a fresh path. The
   relay forwards commands only when it sees a single
   publisher on the selected path, controller command, and `/drive` topics.
   **Release to keyboard** uses the focused control panel. Space or **Latch
   brake** revokes motion authority. A stale path, command, odometry stream,
   keyboard heartbeat, or native command causes the car to brake.
6. **Switch map** stops the vehicle and replaces the owned Gazebo server.
   Cone layout import and removal, module changes, car placement, and
   weather operate without restarting the server.
7. **Quit Gazebo** closes the driving window and stops the owned session and
   its tools. Start another session from the same manager. The footers show
   system CPU, RAM, swap, NVIDIA GPU load and VRAM when available. The driving
   HUD shows the displayed frame rate. F2 toggles the detailed panel with
   measured steering, throttle and brake bars, road conditions and estimated
   temperatures. Enable the inertial module for accelerometer, gyro and GNSS
   readings. Module cards show process-tree RSS where a module has its own
   process. Native modules share the simulator process.

The configuration lives in `~/.config/asurt-gazebo/`; run artifacts default to
`~/.local/state/asurt-gazebo/`. A run includes generated SDF/URDF, its configuration
receipt, logs, and any recorded ROS bags.

## Perception

Enable **ZED 2i Stereo Camera** to publish calibrated Gazebo stereo images,
the cone overlay and detections. In **Module Settings → ZED Camera**, choose
YOLO26, HSV or RGB only. YOLO26 offers both installed FSOCO models, a custom
compatible ONNX export, and confidence adjustment. The detector runs on CPU
using the installed ASURT perception code and Gazebo image pairs.

Enable **ZED Legacy Converter** separately to convert
`/zed/zed_node/obj_det/objects` into `/perception_landmarks`. Enable
**Velodyne VLP-32C Ultra Puck** for `/velodyne_points` and **LiDAR Cone
Detection** for `/filtered_points`. The Perception RViz preset opens with the
ZED overlay, detection markers, the Velodyne cloud and sensor TF. Converted
landmark markers can be enabled in the same preset.

The camera and LiDAR mounts match the installed ASURT reference profiles. The
VLP-32C samples the closest GPU rays to the sensor's 32 nominal channel angles
inside Gazebo and reports the hardware laser ID in `ring`. Gazebo supplies the
full-sweep timing. The relay applies the reference atmospheric attenuation
and a range-dependent return intensity and loss model. Both ZED eyes use
matching depth for fog and dust, plus the reference image noise setting.
IMU and GNSS stay on the current car after respawning. The IMU uses Gazebo
body kinematics and gravity. GNSS applies the FlatAsphalt georeference to the
current Gazebo pose.

## Vehicle and weather

The supplied Testing 61 URDF variants keep their original files. Runtime
generation uses their inertias, links, tire dimensions, and suspension, and
provides a native Gazebo torque/steering/braking system. The default uses the
13-point, single-motor curve. `testing61_parity` uses the eight-point CARLA
runtime compatibility curve. Both use a 325 kg mass, 1.530 m wheelbase, 1.200 m
track, 3.5:1 reduction, 5.5 ms step, and a 30 m/s request limit.

The driving window requires the FSAI visual meshes. Put the original team OBJ
bundle in `~/.config/asurt-gazebo/meshes/`, or export the installed CARLA FSAI
skeletal mesh to glTF and export its `asurt` and `arl` PNG textures. Convert them with
`asset_tools/convert_carla_fsai.py input.gltf ~/.config/asurt-gazebo/carla-meshes/white-livery --decals extracted-assets`.
The converter uses the five placements from the installed `fasi_asu`
blueprint for the white body and both team logos.
The local CARLA export supplies the body, suspension visuals, and four rotating
wheel meshes. Gazebo materials are assigned during conversion. The simplified
collision geometry and the URDF's drivetrain and tire physics are used with the
exported visuals. Powertrain and tire behavior still require correlation across
physics engines. The 30° physical rack stop applies to the inner front
wheel. The steering bar uses the equivalent bicycle angle, with separate
front-wheel angles in the telemetry panel. W ramps to full throttle.

**Weather Editor** controls the live sun, cloud cover, rain, fog visibility,
dust, air temperature and dry grip baseline. Road wetness and standing water can
be set independently. Rain, drainage and drying continue from the values you
apply. Presets include Dust and Wet road. **Weather Status** shows live
wetness, standing water, applied grip and the estimated asphalt and tyre
temperatures.

Rain uses Gazebo particles near the car. Fog and dust use distance-dependent
extinction from Gazebo depth images, subscribed only while needed. The wheel
contact model receives a gradually updated coefficient derived from the simulated water film and standing water. The
asphalt darkens and its material becomes less rough as it wets. Surface water
persists after precipitation stops and drains in simulation time. Standing
water reveals a single shallow ground mesh with a shared sky reflection
texture. The thermal values are estimates driven by weather and vehicle state.

Imported cones and the two bundled layouts use the team's FBX visuals from
`/home/hassan/ASURT/Assets`, converted into lightweight OBJ meshes. The
`fsai_sim_tests/check_competition_geometry.py` audit checks cone dimensions
and the core Acceleration and Skidpad geometry against the supplied rulebooks.

The release includes the exported ASURT FSAI meshes and white livery. The
packaged files are generated from the installed CARLA FSAI model and its
team decal textures. The checksummed mesh archive is in `Gazebo/packaging`.

## ROS Bags and MCP

**Tools → ROS Bags** opens the installed ASURT recorder and isolated playback
window with topic discovery, presets, destination selection, metadata inspection
and stop/finalize. It resolves topics from the manager's ROS domain.

Launch the manager before using the `asurt-gazebo` MCP server. Its stdio launcher
is `fsai_sim_tools/gazebo-mcp --domain 87` from this checkout. All tool calls
use the owning manager for world and track operations, modules, motion
authority, settings, weather, ROS topics, RViz and bags. The local socket is
owner-only.

```bash
codex mcp add asurt-gazebo -- "$PWD/fsai_sim_tools/gazebo-mcp" --domain 87
```

[Salma’s source branch](https://github.com/hassanradwannn/ASURTSIM/tree/d6d1a2bcbf125c9f6e32c2a876536b3d3e7a4ae3)
