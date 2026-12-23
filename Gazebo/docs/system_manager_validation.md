# Gazebo System Manager validation

Validation used Gazebo Sim 8.16.0, DART, ROS 2 Humble, Ubuntu 22.04 x86-64 and
private Gazebo partitions with separate ROS domains for each test. The repository
baseline was `416a2d76fae0707ed12ed8d8b56f6bd25c8abb42`. The CARLA comparison
used the installed `v0.1.89-flat` contracts and the team's December 5
CARLA-to-Gazebo physics specification as the Testing 61 reference.

## Reproduce

Build the manager as described in [the operator guide](../fsai_sim_tools/README.md),
source the Gazebo, ROS and ASURT environment, and run from `Gazebo/`.

```bash
PYTHONPATH="$PWD/fsai_sim_tools:${PYTHONPATH:-}" \
  python3 fsai_sim_tests/manager_smoke.py \
  "$HOME/.local/share/asurt/workspace/Assets/Maps/Competition2027/skidpad/skidpad_2027_cones.json"
```

The script prints its isolated run directory. Inspect `results.json`, the
generated world and model, `session.json`, module logs, layout receipt and bag
metadata. Use a free ROS domain with `--domain` if the default test domain, 176,
is already in use.

## Observed results

| Test | Result |
| --- | --- |
| Empty Asphalt | Native simulator and drivetrain boot. Gazebo confirmed all 81 imported cones in the running world, staged the car, and later confirmed removal of all importer-owned cones while retaining the ground and car. Tested the same competition fixture in CSV and JSON. |
| Authored worlds | Skidpad booted with 62 standalone authored cones. Acceleration booted with 54. World and asset files came from Salma's tested dynamic weather packages at `d6d1a2b`. The manager generates a portable runtime copy. |
| Managed autonomy | One publisher on each of `/clock`, `/odom`, `/drive`, `/map/global_cones`, the RANSAC path and MPC tuning state. Team MPC received a valid map-frame reference, moved the car in a short closed-loop trial, and was brought to a stop by manual takeover. A full skidpad mission remains unverified. |
| Dry 75 m acceleration | From rest at full throttle, **9.603 sim seconds** at **48.74 km/h**. The Testing 61 reference records 9.54 s at 49.2 km/h. This test used the full 13-point curve and fallback body visuals/collision hull. |
| Brake and steering | Service-brake stop of **9.40 m** from **48.74 km/h**, to less than 0.10 m/s. A positive 0.25 rad steering request turned left and the keyboard heartbeat timeout stopped the car after input ceased. The brake test used its own start speed and does not establish parity at the reference's 40 and 60 km/h test points. |
| Wet grip | Heavy Rain transitioned tire/asphalt contact friction from 1.00 towards 0.65 and Clear restored it. More than 10,000 DART contact samples passed through the handler. This verifies applied contact parameters, with wet lap performance still unmeasured. |
| Rendering | A separate headless OGRE2 run delivered both 640 × 360 ROS stereo image streams, CameraInfo, and a 1875 × 32 PointCloud2. |
| ROS bag | Started, recorded available topics and finalized metadata through the manager process supervisor. |

## Remaining parity

The manager's external module registry starts, stops, remaps, and unregisters
local builds. CARLA's ZIP/GitHub module import and build workflow,
the standalone bag browser/playback interface, scenario/MPC search MCP tools,
and the CARLA-specific perception processors are outside the implemented
Gazebo workflows. Gazebo supplies native stereo/LiDAR streams and ROS message
contracts for external consumers. CARLA-only nodes that attach to its Python
client require Gazebo-native adapters.

This validation covers a simulator build and bounded tests. The original ZIP
does not include the body/rim OBJ meshes or the old drivetrain binary. The
runtime uses the new Gazebo plugin with the supplied inertial data and can load
the original meshes when supplied. Full closed-loop mission timing, real-car
correlation, and the effect of rain on detector accuracy were not measured.

## Desktop parity and viewer recovery

The Gazebo manager now uses the ASURT CARLA v0.1.89-flat Control Center layout,
with a green palette and separate Track Importer and Module Settings windows.
The isolated X11 check rendered all three windows, reproduced the 100-cone
reference preview and its 3.50 m starting gate, and exercised native markers,
spawn, car placement and removal. The parallel desktop viewer check verified
the loaded scene manager, the GUI camera topic and the green car visible on
Empty Asphalt at launch. The relocated Harmonic runtime requires the explicit
GUI config and both its Gazebo GUI and Gazebo Sim plugin directories.

## Dedicated driving window and FSAI visuals

The normal manager launch runs the Gazebo server with EGL rendering and opens an
ASURT driving window with the native camera stream. In the isolated desktop run
(ROS domain 188), the process set had no Gazebo editor. Chase and Overhead
delivered 960 × 540 images. The car drove on keyboard input and stopped on the
brake. At the start of the verification the operator's existing domain 87
Gazebo session was left running.

The visual asset was exported locally from Stable v0.1.89-flat:
`Carla/Static/Car/4Wheeled/fs-ai/FSAI.uasset` and `FSAI.uexp`.
Their SHA-256 digests are
`f229e979c3cd9229884cf6c38611069379d725b9dc227cf6b8801fa3e7846b69` and
`bd1683d573f71afe952cd44aafa93c9769807c3313b39598d8441f2fb28662cd`.
UE Viewer revision `a0bfb468d42be831b126632fd8a0ae6b3614f981` exported the
skeletal mesh as glTF with `-export -gltf -game=ue4.26`. The tracked converter
separates the chassis and four wheel sections and maps axes to the existing
URDF. The resulting OBJ files and Gazebo materials live in the local
`~/.config/asurt-gazebo/carla-meshes` directory.

The exact `test1_3m_clear.csv` from the operator's screenshot spawned 100
physical cones at 1×, supported staging at the start, and cleared only the
importer's actors. At 2×, the footprint was 130.2 × 104.6 m and all 100 cones
again spawned and cleared. The fitted overhead camera covered the 1× course.
The old session receipt also contained 100 cone entities after a successful
placement search. Its original 12 m forward shift intersected the parked car.
The new default shift is zero and the importer reports a blocked spawn alongside
its action buttons.

## Imported-cone frame rate and native RViz presets

The operator's live run with `test1_3m_clear.csv` was rendering on the GTX 1050
but delivered 3.43 camera frames per wall second, with Gazebo advancing at
0.136 simulation seconds per wall second. The read-only probe subscribed to
`/asurt/driving/chase` and `/world/empty/stats` on the existing Gazebo partition.

An isolated comparison used the same 100-cone Empty Asphalt course, the 960×540
Chase stream, 5.5 ms physics and 25 Hz simulated camera cadence. After
settling, the five-second samples were:

| Imported cone collision | Camera FPS | Simulation / wall |
| --- | ---: | ---: |
| Original DART triangle-mesh cone | 3.60 | 0.143 |
| Original cone with DART PGS solver | 2.20 | 0.094 |
| Cylinder contact proxy | 12.19 | 0.491 |
| Spherical base contact proxy | 24.98 | 1.000 |

The implemented shape keeps the movable cone, colour, dimensions, mass and
inertia, and replaces only the collision geometry with a sphere at its base.
Impact behavior is therefore an approximation. Empty-world baseline ran at
24.98 FPS. In the final desktop test with 100 cones, stereo, LiDAR, FakeMAP and
the Perception RViz preset, the Chase stream averaged 24.64 FPS and the
simulation advanced at 0.987 real time. These are short measurements on the
current machine with the tested scene and settings.

All four native RViz presets opened and subscribed to their Gazebo-facing
topics. Perception displayed both ZED RGB feeds and the Velodyne cloud together.
The other presets use the cone-map markers, selected planner path, managed
reference and MPC prediction, according to which corresponding modules publish.
The manager now reports `Publishing data`, `Waiting for publisher`,
`Waiting for data`, and `Data stalled` by observed message arrival, including
native sensor relays and monitored external ROS publishers.

## Driving window shutdown and CARLA perception profiles

The comparison used Gazebo Harmonic 8.16.0, ROS 2 Humble, the GTX 1050 and
the installed ASURT Stable v0.1.89-flat perception workspace. The operator's
domain 87 session remained active. Validation used independent domain 194
for Tk driving-window runs and 197 for the perception checks, with a separate
Gazebo Transport partition and Xvfb display.

The 100-cone `test1_3m_clear.csv` course ran on Empty Asphalt. Frame rates
counted distinct frames put into the Tk canvas over wall-clock intervals.
The baseline forced the old 25 Hz camera cadence on the same 640 × 360
stream and presenter. The renderer was configured for 65 Hz for the candidate.

| Run | Displayed FPS | Simulation / wall |
| --- | ---: | ---: |
| Chase with 25 Hz camera | 24.8 | 0.992 |
| Chase with 65 Hz camera | 59.2 | 0.970 |
| Cockpit with 65 Hz camera | 51.6 | 0.880 |
| Chase with VLP-32C | 44.8 | 0.704 |
| Chase with VLP-32C, ZED stereo and YOLO26 | 33.1 | 0.534 |
| Chase with VLP-32C, ZED stereo and YOLO26, and RViz Perception | 25.5 | 0.417 |

The change uses OpenCV for resize, preserves the driving image object between
frames, and schedules the camera, controls and HUD independently. The native
LiDAR system compacts Gazebo's dense ray grid before crossing into the ROS
bridge. The four Chase candidate runs were taken in sequence using five-second
samples. The 25 Hz baseline used six seconds and the Cockpit run used seven.
The loaded run includes RViz on the isolated display while the operator's
separate Gazebo and RViz were active. The confirmed **Quit Gazebo** button
destroyed the driving window immediately, reaped the Gazebo and RViz processes
in 1.52 s, and restored **Start Gazebo** in the still-open manager. Cancelling
the confirmation left both windows running.

The installed reference files were
`Simulation/Systems/Perception/Workspace/autonomy_integration/src/asurt_zed2i_sim/config/zed2i.yaml`
and `src/asurt_velodyne_sim/config/vlp32c.yaml` in the same perception workspace.
The ZED camera center is (0.484, 0.037, 0.727) m in `base_link`, with a 120 mm
baseline and 15° downward tilt. The LiDAR optical origin is
(0.774, 0.037, 0.489) m. The new VLP-32C cloud has XYZ, intensity and hardware
laser IDs. An imported-course sample had 37,952 finite returns, a nearest
return of 1.054 m and a maximum measured vertical angle error of 0.157° against
the nominal beam table. The car had been repositioned through the track-start
action before sampling.

The native Gazebo stereo pair produced six detections and six converted
landmarks with YOLO26n FSOCO end-to-end, two with HSV and eight with YOLO26n
FSOCO standard in the sampled frames. The installed LiDAR cone node also
published filtered returns. Switching modes restarted the detector within
the existing session. RGB-only mode continued the camera preview and paused
the converter. The right `CameraInfo` projection encoded the 120 mm baseline.
The CPU, RAM, swap, GPU and VRAM readouts were sampled in the same desktop run.
The headless entry point published ZED cone markers and the calibrated VLP-32C
cloud on domain 198. The desktop smoke run on domain 188 exercised keyboard
motion, brake, camera switching, car placement, plus repeated 1× and 2× cone
imports and cleanup.

## Controller, camera and operator tools

A read-only probe of the reported domain 87 session found a valid 41-point
Classical reference and a single MPC command publisher. ROS authority was
false. The driving window previously called hold before requesting ROS
authority, clearing the accepted path it needed to release the brake. It now
requests ROS authority directly, with the stationary, fresh-path and
publisher-ownership checks in the bridge.

In isolated domain 204, Team MPC, Simple Pure Pursuit and Adaptive Pure Pursuit
each advanced the FSAI car over 1 m on the imported FSUK 2027 Acceleration
course using the Classical planner. Each test observed exactly one publisher
on clock, odometry, the managed command topic and the public drive topic.
The tests latched the brake and checked that the car stopped between runs.
The two FS-System-26 variants run the installed release executables with a
vehicle-frame path. The Simple controller's unstamped commands are accepted
only against a fresh validated reference and one command publisher. FakeMAP
and FakeSLAM now publish sized cylinders to RViz.

Domain 205 exercised the MCP stdio endpoint through startup, import, placement,
module switches, native weather changes and shutdown. It switched five real
camera views after replacing the car. An unavailable camera timed out while
Chase continued to deliver frames. The installed ROS Bags Record and Play UI
opened on the Gazebo domain. Its recording backend recorded clock and odometry
and finalized the bag with readable metadata.

## Weather, steering and standing water

The model uses separate precipitation, wet film and standing-water states,
following the structure of the installed CARLA `road_weather.py` and
`weather_grip.py`. Rain uses feathered native particle sprites and follows the
car. Wet road shading and roughness follow the film state. Standing water
reveals shallow basins in one shared visual mesh and samples a static sky
reflection probe. This uses a single material without a second scene render.
Asphalt and tyre temperatures are estimates. The steering gauge uses the
measured mean angle of the front steering joints.

A domain 206 visual run using the 87-cone Acceleration import on Empty Asphalt
held sun settings constant. After about 30 simulation seconds of heavy rain,
wetness was 56%, standing water 11.5% and applied grip 0.835. Three simulation
seconds after the rain stopped, wetness was about 55%, standing water about
10.3% and grip about 0.839. The dry and wet screenshots used the same car
pose. The final five-second comparison with the ASURT cone meshes delivered
53.8 FPS dry and 54.3 FPS with visible puddles. This was a driving-only measurement with perception
modules off. Measured steering moved to 10.7° and displaced the gauge from
its neutral position.

## Competition references and geometry audit

Source references are the supplied
`Docs/ASURT_FSAI_KNOWLEDGE_PDFS/fs-ai-2027-rules.pdf` (PDF pages 36–39,
printed 35–38) and
`fs-ai-dynamic-events-setup-and-cones-specification.pdf` (DE6.3 and Table 2,
PDF pages 1–2). The latter is the supplied 2021 cone handbook referenced by
the cone specification. Check the event-issued handbook before treating the
simulation as an exact representation of the event.

- The four original FBX visual meshes are from `ASURT/Assets`.
  The converter preserves one white stripe on blue and small orange, a black
  stripe on yellow, and two white stripes on large orange. Used dimensions
  are 228 × 228 × 325 mm and 285 × 285 × 505 mm from Table 2. Imported cones
  use 0.45 kg and 1.05 kg respectively with lightweight collision proxies.
  Authored track collision and inertial data are preserved.
- D4.1.2–D4.1.3 match the bundled Skidpad ring geometry. The centres are
  18.25 m apart and each side has 16 inner cones at 15.25 m diameter and
  13 outer cones at 21.25 m diameter.
- D5.1.1 matches the bundled Acceleration's 75 m timed span and 5 m
  longitudinal cone spacing. The gate cone centres are 3 m apart. The
  authored course marks 50 m beyond the finish. The 2027 reference CSV in
  the installed ASURT workspace provides the longer 100 m exit layout
  described by D5.3.6.
- D3.1.1–D3.1.4 describe officials deciding actual Dry, Damp and Wet event
  operating conditions, including limits that can apply to shared ADS-DVs.
  The simulated weather controls represent practice conditions.
- D4.3.5–D4.3.6 specify the right-right-left-left Skidpad sequence and
  full stop within the marked exit. The geometry audit covers dimensions
  and counts. Mission scoring and the real AS state procedure are separate.

Run `/usr/bin/python3 fsai_sim_tests/check_competition_geometry.py` from the
Gazebo checkout to repeat the mesh and map geometry checks.

## 2026-12-22 full-throttle and placement checks

Used the installed CARLA build `b8475391d-dirty` and launch receipt
`20261222-003123-linux-flat-asphalt-163805` as the physics reference. The
native CARLA hero reported 325 kg, a 3.5:1 final drive, 0.467 drag coefficient,
25.83684 cm Toyo rolling radius, 30° front wheel lock and the single Saietta
13-point torque curve. Gazebo uses the same curve, reduction, mass and wheel
geometry with its own contact solver.

For the 75 m check, import the installed `acceleration_2027_cones.csv` with
the usual Y mirror. Stage the nose 0.30 m behind the first gate per D5.3.3,
settle the braked car on dry asphalt, then apply full throttle with zero
steer. Record the speed as the nose crosses each gate and measure the elapsed
simulation time between the crossings. CARLA used its 0.033 s fixed step and
Gazebo used its 0.0055 s step and 50 Hz odometry. Each run spawned 87 cones in
its own simulator session.

| Simulator | Time between gates | Finish speed | Distance past start gate at 54 km/h |
| --- | ---: | ---: | ---: |
| Installed CARLA FlatAsphalt | 8.84 s | 49.3 km/h | 99.9 m |
| Gazebo Empty Asphalt, Testing 61 | 9.04 s | 48.7 km/h | 102.4 m |

The CARLA gate observations were sampled at simulation ticks. Staged
full-throttle runs on an unmarked straight also measured 49.2 km/h in 9.54 s
for CARLA and 48.7 km/h in 9.58 s for Gazebo over 75 m from rest. These are
simulator checks, without measured real-car traction or lap data.

A separate keyboard check verified full throttle and acceleration from rest.
Both steering directions reached 30.0° at the inner front wheel, 21.7° at the
outer front wheel and 25.23° equivalent bicycle angle. The camera remained
in Chase through track spawning and car placement. Chase, Cockpit and
manual Overhead switching were exercised separately.

Fog and dust are computed from Gazebo scene depth. During an isolated
sensor run, the ZED camera feeds, HSV, YOLO26, and legacy landmark conversion
produced output. The 32-channel scan used the calibrated ring geometry
with a measured maximum elevation error of 0.157°. At the same pose, LiDAR
reported 37,191 returns in clear conditions and 27,438 with 18 m fog
visibility and 65% dust. These optical effects and range returns are
simulation models. Standing water uses the existing shared sky reflection
texture. Across two additional car placements the IMU settled to 9.80 m/s²
vertical specific force and GNSS followed the new positions. A subsequent
turn produced positive yaw rate and longitudinal acceleration.

## Gazebo installer and camera switching

The installation candidate is `gazebo-v0.1.0` for Simulation-27. Its
Gazebo-only update manifest is `asurt-gazebo-release.json`. The local
updater queries only `gazebo-v` Git tag refs and verifies that the matching
release is a published prerelease before downloading any installer.
CARLA Stable still resolves to `v0.1.89-flat`, and CARLA Testing selects
only `testing-N` tags. No CARLA installer, tag, release or updater changes
are needed.

The checksum-verified Gazebo archive installed on Jammy with the existing
Harmonic/ROS 2 base and independently staged ASURT module archives. The
dependency checks passed for the built plugins, ROS interfaces, planners,
controllers, LiDAR profiles, ZED converters and both CPU ONNX models.
Desktop and application menu shortcuts validate as desktop entries. Native
camera acceptance exercised distinct Chase, Cockpit and Overhead images,
rapid switching, continued Chase view on 87-cone import, and return to a
working stream after an unavailable camera. Headless rendering with the
bundled stereo and fast LiDAR streams remained alive and braked through
car placement.

The Distrobox command path was exercised using a driver fixture that
checked creation of an Ubuntu 22.04 guest, install delegation and launcher
delegation. A real rootless Podman boot attempt from this development
environment was blocked by its user-namespace permission policy
(`newuidmap` failed), so this is not end-to-end Distrobox hardware
validation.

## Real-time driving and release channels

The `gazebo-v0.1.1` candidate uses an 80 Hz DART step. Authored cones remain
individual dynamic bodies and use the same low-cost spherical base collider as
imported cones. The calibrated Ultra Puck reads Gazebo's range scan and adds
the 2 cm range noise and XYZ conversion to the selected beam returns. This
avoids applying both operations to unused rays in the dense scan grid. The
validated point cloud included 36,000-plus returns on Acceleration, with
0.157° maximum elevation error across the rings that hit a surface.

For the real-time check, start Acceleration on an unused ROS domain with the
driving window in Chase. Enable FakeMAP, the Acceleration planner, Team MPC,
the VLP-32C, the ZED stereo detector and the ZED Legacy Converter. Open the
Control RViz preset. Once the planner, controller and sensor publishers are
active, measure the change in `/clock` against monotonic wall time. Sample
while parked and again after releasing ROS authority. On the GTX 1050 test
host the parked sample ran for 25 seconds at 0.998×, with approximately 50
display FPS. Team MPC reached 40.1 km/h during a 12-second driving sample at
0.9998× and approximately 49 display FPS. The older installed build measured
0.511× and 32.5 display FPS in the parked comparison. These are separate
display and simulation measurements.

Run `xvfb-run -a python3 fsai_sim_tests/keyboard_controls.py` and
`xvfb-run -a python3 fsai_sim_tests/camera_switching.py` from `Gazebo/` in the
same environment as the manager smoke test. These cover held inputs through
Tk key-repeat events, reverse, focus-loss stopping, stable chase pitch and roll,
track placement with a running camera, restoration of a closed driving window,
camera switching and recovery from a missing stream.

The Gazebo Testing workflow installs its own archive on Ubuntu 22.04 and runs
both driving checks. Release promotion verifies the Testing tag, source commit
and asset hashes and carries forward the same simulator archive. The
Gazebo Release and Testing channels use separate tag families from CARLA.

## Portable update and track staging

`gazebo-v0.1.2` installs the compatible autonomy stack under Gazebo's own
installation prefix. The release selects it with `packaging/module-stack.json`.
The Skidpad RANSAC adapter is shipped from the team's upstream planner snapshot
`8604b66f3d6365f729a72c405485b1ed6f50b266`. The manager uses the bundled ROS
interfaces and remaps its topics to `/planning/skidpad_ransac/*`. The 2027
Acceleration and Skidpad course presets are assets in the Gazebo archive.

On Empty Asphalt with FakeMAP, the Acceleration planner, Team MPC, LiDAR, ZED
stereo and the converter enabled, import `test1_3m_clear.csv` at 1× and zero
origin. Drive and steer, then place the car at the start. The regression run
confirmed 100 cones and four placements with start offsets of 0, +2, −2 and 0 m.
The same car remained in the simulation, latched on the brake after each
placement. The UI camera check imports the same CSV when passed with `--track`
and verifies fresh video after placement. Gazebo's native drive system settles
the chassis under the parking brake and resets body and joint velocities when
repositioning the car. Imported cones use a low spherical contact proxy below
the chassis and retain the bundled visible competition geometry.

## Native file-picker focus

The desktop log from the user's December 23 run records
`KeyError: '__tk_filedialog'` in the driving timer while the Track Importer file
picker held focus. Gazebo continued to publish Chase images and odometry while
the driver's last displayed video frame and HUD values stayed frozen.

`fsai_sim_tests/camera_switching.py` exercises the native picker while Chase
is running. It selects a real CSV, verifies video and HUD updates while the
picker has focus, spawns the imported course, and checks for both blue and
yellow cones in the displayed Chase frame after placing the car. Run it with
`--track` to exercise a specific course. The test reproduces the focus error
on `v0.1.4`.

## 2026-12-23 dry grip, suspension and sensor motion

The comparison used the installed CARLA `b8475391d-dirty` FSAI hero on
FlatAsphalt and the Gazebo Testing 61 car on Empty Asphalt. Both test worlds
were dry, with a 12.5 ms simulation step. CARLA reported 1.429 as its tyre
scale and 1.000 as its effective wheel grip. The installed bridge configuration
specifies a 0.70 material coefficient for FlatAsphalt. Gazebo reported an
applied coefficient of 1.000. Both could sustain cornering near 1 g in the
test sweep. Gazebo could break away more abruptly under a step command that
asked for more cornering force than the tyres could supply.

| Measured equivalent steering | CARLA speed, lateral load and sideslip | Gazebo v0.1.6 speed, lateral load and sideslip |
| --- | --- | --- |
| 9.36° left | 30.5 km/h, 0.78 g, 0.27° | 30.6 km/h, 0.79 g, 2.21° |
| 9.36° left | 35.5 km/h, 0.93 g, 1.69° | 36.5 km/h, 0.92 g, 1.71° |
| 14.44° right | 32.9 km/h, 1.00 g, 1.74° | 32.1 km/h, 0.96 g, 12.44° |

The turn labels use Gazebo's convention. The CARLA tests were mirrored
owing to its opposite yaw sign. The estimates use mean speed and the
change in travel direction over the last two seconds of each steering hold.
Sideslip is the magnitude of the mean angle between the car's heading and
its velocity.

In Gazebo v0.1.5, one steady 10° command produced 8.32° average steering
with 0.82° standard deviation. All four suspension joints sat at their
25 mm compression stops even on level asphalt. Gazebo v0.1.6 uses a
rate-limited joint servo and wheel-aligned contact directions. A key hold
reaches full lock in 1.5 s, matching the CARLA keyboard ramp. DriveSystem
applies the source model's four spring preloads, rates and damping as joint
forces with the original travel limits. The dry coefficient was kept at 1.0.

On the installed v0.1.6 build, `fsai_sim_tests/handling.py --sensors`
held a 9° steering command, measured 24.8 mm extra compression at the
loaded front corner compared with the opposite front corner, and ran at
1.00× real time. Chassis roll was 1.18° with 1.18° independently fitted
from the LiDAR road returns. Peak chassis brake dive was 1.67°. In the
braking window the LiDAR measured 1.49° of pitch, and the road horizon
rose 10.7 pixels in Cockpit and 7.2 pixels in the left ZED image.
Odometry and the corresponding TF use the native simulation sample time.
The Chase camera retains its stabilized pitch and roll.

The package also completed the keyboard, camera-switching and manager
acceptance runs. The straight-line run reached 48.64 km/h at 75 m in
9.59 s and stopped in 10.50 m from that speed.

This comparison uses simulator telemetry and the team-supplied springs,
dampers and rolling radius. Selecting the closest model for a real
Toyo R888R on competition asphalt requires measured skidpad, braking
and suspension data from the ADS-DV.

## Public ADS-DV skidpad reference

Edinburgh University Formula Student's public pack 266 contains a faster
FSUK 2024 skidpad run. The team recorded cone hits on the final lap. Use
the right lap as the primary comparison and the left lap as a secondary
observation. These times are from the bag's `/laps` topic. Estimate mean
lateral acceleration from each lap period and a circle fit to `/pose`.
The median magnitude from `/imu/data` is a separate cross-check.

| Recorded lap | Lap time | Fitted radius | Estimated mean speed | Estimated mean lateral acceleration | Median lateral IMU |
| --- | ---: | ---: | ---: | ---: | ---: |
| Right, lap 2 | 8.30 s | 9.02 m | 24.58 km/h | 0.53 g | 0.53 g |
| Left, lap 4 with reported cone hits | 9.30 s | 10.01 m | 24.35 km/h | 0.47 g | 0.48 g |

The pack's pure-pursuit configuration specifies `accel_lat_max: 6.0`
m/s². On the 2027 nominal 9.125 m centreline radius, a **5–5.5 m/s²**
controller target corresponds to **24.3–25.5 km/h**. This target describes
how fast to ask the car to corner. The data do not identify the tyre
friction limit.

Gazebo v0.1.6 tracked dedicated left and right references with a 9.125 m
target radius on dry Empty Asphalt in an isolated headless session. A
pure-pursuit test driver with 4 m lookahead and a 6.825 m/s speed target
gave 8.24–8.25 s per inferred lap, 24.54–24.55 km/h, 8.94–8.95 m mean
radius and 0.53 g. Evaluating chassis heading versus travel direction at
the midpoint between the axles gave about 4.35° of sideslip. The real car's
`/pose` stream gave about 4.44° on the right lap using a 1.1 s cubic
smoothing window on the position samples. This operating point agrees
well with the current dry Gazebo build. The prior 12° slide occurred in a
different, deliberately over-limit test.

Keep the skidpad speed target separate from the tyre model. For near-limit
handling, measure both turn directions over a speed sweep and validate
front and rear tyre slip versus normal load and combined braking or
driving force before choosing new contact parameters.

[EUFS dataset catalogue](https://catalogue.eidf.ac.uk/dataset/eidf156-edinburgh-university-formula-student/resource/3c9a49d2-829c-496b-98a2-360690843bfe) ·
[Pack 266 derived telemetry](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/derived/pack_266/map_data.json) ·
[Pack 266 controller settings](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/pack_266/config/skidpad.yaml) ·
[2027 FS-AI rules, D4](https://www.imeche.org/docs/default-source/1-oscar/formula-student/2027/rules/fs-ai-2027-rules.pdf#page=37)

## Public ADS-DV Trackdrive and Sprint reference

Edinburgh's FSUK logs contain several DDT runs on the physical ADS-DV.
Pack 275 from 2024 provides five complete, mapped Trackdrive laps with
lap-counter intervals of 28.72–31.26 s. Smoothed wheel speed reached
38.4–38.5 km/h on each lap, consistent with the filtered odometry. In the
two repeatable tight right turns the car ran at 14–19 km/h at the apex,
with estimated driven-line radii of about 5–6 m. The raw IMU, smoothed
over about 0.75 s, gives 0.52–0.55 g at the 95th percentile of absolute
lateral acceleration across these laps.

Pack 294 contains a 33.79 s FSUK 2025 Sprint run. Its clearest hairpin
approach went from 34.8 km/h to 15.3 km/h over approximately 22 m of
driven path and 3.35 s. Wheel-speed differentiation gives about 0.53 g
peak braking. The smoothed longitudinal IMU reads about 0.55 g at its
lower fifth percentile in the approach window. Near the apex, the
estimated driven-line radius is 4.7 m, lateral acceleration from the
driven line and wheel speed is about 0.41 g, and the median lateral
specific force from the filtered IMU is about 0.49 g. A second Sprint
log, pack 287, gives 14.3 km/h at the apex of a tight turn with an
estimated radius of 4.5 m and about 0.46 g median lateral IMU force.

Pack 296, from FSUK 2025 Trackdrive, shows ten laps with steady lap
times around 34.5 s after the opening lap. The checked laps show about
18.4 km/h peak speed. Its Trackdrive profiles all set a 5 m/s speed
limit. The 2024 Trackdrive setup uses different profiles, including
limits as high as 14 m/s and 5.5 m/s² of lateral acceleration.

For the next dynamic Gazebo comparison, use roughly 35 km/h at the
approach to a 4.5–5 m radius hairpin, 15 km/h near the apex, and around
0.5 g braking. Compare braking distance, yaw response, apex trajectory,
and exit recovery. These speeds and loads describe the recorded
controller's operation. The tyre limit, tyre model, surface condition,
and ASURT's exact vehicle setup remain unverified by these logs.

For reproducibility, use the pack's `/laps` messages as interval
boundaries and `/ros_can/twist` as the speed channel. Resample the
position stream and wheel speed at 20 Hz, smooth derivatives with
a 21-point cubic Savitzky–Golay window, and estimate the driven-line
curvature from the position derivatives. Estimate apex values from the
samples within approximately 0.25 s of the local curvature peak.

[EUFS telemetry catalogue](https://catalogue.eidf.ac.uk/dataset/eidf156-edinburgh-university-formula-student/resource/3c9a49d2-829c-496b-98a2-360690843bfe) ·
[2024 Trackdrive data](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/derived/pack_275/map_data.json) ·
[2025 Sprint data](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/derived/pack_294/map_data.json) ·
[2025 Trackdrive controller settings](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/pack_296/config/trackdrive.yaml)

## Fixed-steering physics comparison against the ADS-DV

Gazebo v0.1.6 ran isolated on Empty Asphalt at dry grip 1.0. A throttle
and brake feedback loop held the recorded speed. Steering was ramped for
0.65 s and then held fixed. No path-following controller ran during these
measurements.

| Case | Real ADS-DV | Gazebo |
| --- | --- | --- |
| Right skidpad | 24.58 km/h, 9.02 m radius, 0.527 g | 24.79 km/h, 9.11 m radius, 0.529 g |
| Left skidpad | 24.35 km/h, 10.01 m radius, 0.466 g | 24.45 km/h, 10.01 m radius, 0.470 g |
| Sprint hairpin apex | 15.30 km/h, 4.70 m radius, 0.408 g | 15.37 km/h, 4.74 m radius, 0.394 g |

Mid-axle sideslip, measured as the angle between chassis heading and
direction of travel, was approximately −4.4° on the real right skidpad
lap and −4.32° in Gazebo. On the left lap, which included cone hits, it
was approximately +2.84° in the real position and heading estimate and
+3.87° in Gazebo. The real Sprint odometry has zero lateral velocity
in its vehicle frame, which leaves hairpin sideslip without an
independent reference. The observed lateral loads also leave peak dry
tyre grip undetermined.

Roll is the clear mismatch. Across the two skidpad directions the
measured median body-roll difference was 0.63° in the real IMU, after
comparing 30° bins of matched IMU heading. The same difference was
0.007° in stock Gazebo. The real comparison retains any road camber
difference between the circles. It does not establish absolute roll
stiffness.

The 230 mm flat rigid collision tread let the outer contact points
carry lateral load with very little suspension travel at skidpad speeds.
The Gazebo v0.1.7 wheel models use a 170 mm equivalent rigid contact
width on all four tyres. The rolling radius, wheel mass, suspension,
visual width and dry friction coefficient are carried over from v0.1.6.
This contact width is a simulator calibration for lateral load transfer.

| Same skidpad runs | Roll difference, right to left | Right sideslip | Left sideslip |
| --- | ---: | ---: | ---: |
| Real ADS-DV | 0.63° | 4.4° | 2.84° |
| Gazebo v0.1.6 | 0.007° | 4.32° | 3.87° |
| Gazebo v0.1.7 source model | 0.52° | 4.32° | 3.87° |
| CARLA installed FSAI, equivalent steering and similar lateral load | 3.08° | — | — |

An independent run of the 170 mm contact model had a 0.76° roll
difference. These isolated runs used the same source suspension
and 1.0 dry grip. Lateral acceleration stayed within 0.01 g
of the v0.1.6 results on the two circles.

The handling test now exercises a low-load right turn around 25 km/h
and checks that both chassis roll and differential front suspension
travel develop. In the separate higher-speed run the chassis rolled
1.72°, with 1.72° fitted independently from LiDAR road returns. The
chassis pitched 1.65° under braking, with the LiDAR road plane pitching
1.48° in the braking measurement window. Both the cockpit and the
left ZED image showed the horizon shift. The measured real-time factor
in that run was 1.00×.

## Dry high-load turn-in after the contact geometry change

The earlier 12.44° Gazebo and 1.74° CARLA figures came from the final two
seconds of a powered steering hold. Entry speed differed between the
two runs. The Gazebo car entered around 35.1 km/h and slowed to an
average of 32.1 km/h during the measurement window. Those figures use
the simulator-reported body velocity. They are chassis sideslip
estimates and cannot establish the relative slip of individual tyres.

To check the breakaway at the same entry speed, run a dry right turn
at 35.3 km/h on flat asphalt with both pedals released from turn-in
onward. Ramp the measured equivalent steer to 14.44° in 0.40 s
for two runs and in 0.65 s for a third. Hold the steer through 3.7 s.
The 1.53 m wheelbase would require about 1.6 g at entry to follow
the no-slip steering radius. Estimate sideslip from chassis heading
and the derivative of the simulator's reported XY position. Use
medians over 1.65–3.45 s after turn-in.

| Simulator | Sideslip over the hold, range of three medians | Speed over the hold | Lateral acceleration |
| --- | ---: | ---: | ---: |
| Gazebo v0.1.6 | 13.5–19.9° | 22.4–25.2 km/h | 0.88–0.90 g |
| Gazebo v0.1.7 source model | 3.0–3.1° | 30.6–30.9 km/h | 0.92–0.97 g |
| CARLA installed FSAI | 0.6–0.7° | 24.4–24.8 km/h | 0.81–0.84 g |

With the new contact shape, the large sustained slide in the old
Gazebo model did not recur in any of the three coast-down runs.
CARLA slowed more during the turn. The reference ADS-DV telemetry
shows about 4.4° of sideslip on the real right skidpad at 0.53 g.
It contains no matched full-load turn-in that would validate the
coast-down result or the at-limit sideslip of either simulator.

The separate line-and-speed replay used a custom driver, so its
lap times describe tracking and are not used to estimate tyre or
suspension fidelity. The Sprint replay gave 33.94 s versus 33.79 s,
and the Trackdrive replay gave 30.28 s versus 31.17 s while driving
a few metres less than the real car.

[Real skidpad telemetry](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/derived/pack_266/map_data.json) ·
[Real Sprint telemetry](https://s3.eidf.ac.uk/eidf156-edinburgh-university-formula-student/derived/pack_294/map_data.json)
