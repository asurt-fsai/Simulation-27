# ASURT FlatAsphalt installer and releases

The installer downloads the cooked simulator, the compatible CARLA client, the ROS bridge and modules, model weights, and desktop tools. A launch opens FlatAsphalt. The system manager, RViz views, Weather Editor, Track Importer, Trackdraw, and Map Packs get shortcuts.

## Install

Use Ubuntu 22.04 x86-64 with a working desktop and Vulkan driver, or Windows x64. The Windows installer provisions WSL2 and Ubuntu 22.04 for the ROS bridge and tools. A first Windows setup can require a reboot and creation of the Ubuntu user. Native Windows is the default simulator. The installer provisions the isolated Mesa Dozen driver and reports which Windows GPU models are available through it. Select the optional WSLg runtime in the installer or add it from System Manager later. On WSL NAT networks, firewall authorization is scoped to the native executable, its three RPC and streaming ports, and the current WSL address. If that address changes and connection fails, rerun the installer.

```bash
bash Install-ASURT.sh
```

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Install-ASURT.ps1
```

The release installers default to `asurt-fsai/Simulation-27` and use public HTTPS for release files and the optional map catalog. The bundled System Manager checks the same public URLs. Installers configured for a private fork use GitHub CLI sign-in. Linux installs under `~/.local/share/asurt`. Windows stores the native simulator under `%LOCALAPPDATA%\ASURT` and the WSLg runtime, ROS stack and tools under the Linux user’s installation directory.

If a CUDA-capable NVIDIA GPU is available, the installer downloads a pinned CUDA 12.8 and cuDNN 9.8 runtime plus ONNX Runtime GPU. Both YOLO26 and the deep-learning planner use CUDA. The installer runs both models and verifies that operators ran on the GPU. The first GPU installation downloads about 1.94 GB of additional wheels. Reruns reuse the installed CUDA runtime while the requirements stay the same. An existing local CUDA runtime can also be reused when the previous installation has matching requirements, the expected ONNX Runtime version, and both models pass GPU verification. If a wheel download fails, rerun the installer to reuse completed downloads.

GPU inference requires a working NVIDIA host driver. Use the Windows NVIDIA driver for Ubuntu under WSL2 and the Ubuntu NVIDIA driver for native Ubuntu. If an NVIDIA GPU is detected but CUDA is unavailable, ASURT caches the pinned GPU runtime for recovery and verifies both CPU models before activating the release. If staging the optional runtime fails, the CPU installation can still finish. ASURT verifies both GPU models before enabling CUDA. [NVIDIA CUDA on WSL](https://docs.nvidia.com/cuda/wsl-user-guide/index.html) · [Ubuntu NVIDIA driver troubleshooting](https://ubuntu.com/server/docs/how-to/graphics/install-nvidia-drivers/)

The full ASURT installer also prepares a separate, release-owned PyTorch 2.7.1 CPU runtime, plus CUDA 12.8 PyTorch when the host GPU can run the pinned configuration. The installer downloads official wheels into its reusable cache and verifies a small LSTM inference before marking each runtime available. A failed optional GPU installation falls back to the verified CPU runtime. These libraries are not installed into the operating system's Python packages, the ROS underlay, or the stock ONNX Runtime environment. Custom module runtimes can use the bundled Torch as a fallback; explicitly selected private dependencies take precedence. To retry a failed GPU runtime download, rerun the installer with the simulator stopped.

System Manager checks for CUDA again when it checks for updates after a CPU
installation. When CUDA becomes available, it offers to run the installer
and enable GPU inference even on the current release.

After `nvidia-smi` works again, stop the simulator and restore a cached ASURT
CUDA runtime with `~/.local/share/asurt/current/bin/asurt restore-cuda`.
ASURT switches back to GPU inference once both models pass validation. If
the matching runtime is missing from the cache, rerun the installer to
provision it. Rebooting Ubuntu after an NVIDIA package update loads the
new kernel module. [Ubuntu NVIDIA driver troubleshooting](https://ubuntu.com/server/docs/how-to/graphics/install-nvidia-drivers/)

**Sim Settings** (Module Settings) supports independent FakeMAP and FakeSLAM position standard deviation (metres), missing cone percentage and ghost cone percentage. Counts are rounded from the original verified course; missing cones are omitted and virtual ghosts are placed 0.5-3 m around randomly selected original cone locations. The generated faults stay stable during an episode and are reseeded on provider restart or CARLA world reset. FakeSLAM still accumulates only cones inside its forward observation footprint. Physical cones, sensors and ground truth are unchanged.

Initial car spawn noise is a separate group: maximum forward/lateral displacement in centimetres and maximum yaw deviation in degrees. Each spawn or Track Importer Place Car draws independent uniform signed offsets within the configured limits. Zero preserves exact placement. Preview remains nominal and read-only; actual placement checks the perturbed footprint and keeps the lap gate at the nominal start. Stop the car before placing it. All new settings default to zero and persist alongside the existing noise settings.

Mission and controller modules remain opt-in. Use **ASURT CARLA System Manager** for module switches and **ASURT CARLA Map Packs** for map loading.

**Trackdraw** opens from System Manager with the simulator stopped. **Track Importer** and **Weather Editor** become available when the driving session is ready. A failed optional sensor or perception module is reported in System Manager while the driving session stays available. The packaged launcher uses Ubuntu's matching NumPy, OpenCV, SciPy, and ROS libraries even if the caller has a separate Python environment.

Use **System Manager → Tools → ROS Bags** to record selected live topics into one bag or replay an existing bag with RViz. The tool opens a visible console for recorder and player output. Compressed SQLite bags are expanded into temporary disk or RAM storage for replay. See the [autonomous ROS topic reference](../Tools/RViz/ROS_TOPICS.md) for the active sensor-to-control streams and recording choices.

### Run metrics, lap history and export

The driving HUD and System Manager read the same passive run observer. The
HUD shows completed laps, current/last/best lap time, unique physical cones
hit, total collision events, run duration, distance, and maximum/average
speed. Open **Run history** in System Manager to inspect the complete current
run status, including the completed lap records and telemetry availability.

- Run duration is simulation time, not wall time. Distance is the observed
  planar travelled path; average speed is distance divided by valid observed
  simulation time, including stopped time. Maximum speed is the maximum
  sampled vehicle velocity magnitude. Missing observations and teleport
  jumps are excluded from distance and mark motion metrics as partial.
- Total collision events count distinct actor/timestamp reports from the
  existing bridge collision sensor (including non-cones). Repeated contact
  on different simulation frames is counted as separate events. Unique cones
  hit counts each importer-owned physical cone once per run; virtual
  FakeMAP/FakeSLAM ghosts cannot count. An unavailable reading is not zero.
  Events exactly at a run-reset boundary may be conservatively excluded.
- **New run** resets the statistics without moving the car or changing its
  controls. A new track/placement generation also resets them. Place the car
  at the track start before timing laps: a new run away from the valid start
  gate can still collect motion/collision statistics, but lap timing requires
  a fresh valid placement. The first lap starts when motion begins, and
  later laps are timed between valid forward gate crossings.
- In **Run history**, choose **Export lap history CSV** and select a
  destination. This exports completed lap number, lap duration (seconds),
  and completion simulation timestamp (seconds), not a full trajectory or
  a complete run telemetry recording. Each run has its own CSV in the
  session log; starting another run does not overwrite earlier CSVs.

For integrations, the existing session-local `lap-status.json` and
`/sim/feedback/lap_status` JSON carry the same flat status fields.
Check `available` for lap validity, `run_available` and `motion_complete`
for motion statistics, and `collision_events_available` /
`cone_hits_available` for contact counters. The status includes `run_id`,
`reset_id`, `lap_history`, and `lap_history_csv`; the CSV is updated
atomically on completed laps. The observer never advances CARLA ticks or
publishes a driving command.

Use **System Manager → Module Settings → Check for updates** to check the selected channel from an open System Manager. Updates are installed after you accept the prompt.
System Manager distinguishes a new release, optional maps, and CUDA recovery. The installer names the release it is preparing and confirms when it becomes active. It reuses matching downloads and applies the selected release's workspace update.
System Manager opens from the installed release and shows its version in the title. After a successful in-app update, it reopens on the new release. A new release refreshes bundled perception and CARLA workspace files and selects the shipped sensor builds and launch settings. The installer saves replaced workspace edits under `.asurt-backups` and backs up the prior sensor registrations. Sensor switches and ROS input remaps are retained, along with local builds for team control, planning, SLAM and other custom modules.

Choose **Release** or **Testing** in the update dialog to install the latest build on that channel, in either direction. On older builds without the channel picker, run the current installer with `--branch main` or `--branch testing` on Ubuntu. On Windows use `-Branch main` or `-Branch testing`.

The bundled VLP-32C uses the `reference` profile at 600,000 rays per simulated second. An explicit `ASURT_VELODYNE_PROFILE` still selects the requested density.

On native Ubuntu, the installer and launcher check for a working dedicated Vulkan GPU. The launcher uses the verified driver for the CARLA server. It honors explicit Vulkan or PRIME settings and uses the system Vulkan default when it cannot isolate a dedicated GPU. The installer prints the selected renderer.

## Edit a module or tool

Open the **ASURT Workspace** desktop shortcut. In **System Manager → Module Settings**, use **Open selected source** to open a module's workspace folder.
On Windows the shortcut is inside the **ASURT CARLA** desktop and Start menu folder. The path is
`~/.local/share/asurt/workspace` in Ubuntu or WSL. Use an editor running in Ubuntu or connected to
WSL when building a ROS package.

The default WSL install is also accessible from Windows Explorer at
`\\wsl.localhost\Ubuntu-22.04\home\<linux-user>\.local\share\asurt\workspace`.

| Workspace folder | Contents |
| --- | --- |
| `Modules/` | Editable Perception, SLAM, Planning, Control, and shared ROS source |
| `tools/` | Desktop tools and RViz configurations |
| `Assets/Maps/` | Cone CSV and JSON presets, reference paths, and road descriptions |
| `Assets/Map Packs/` | Optional maps installed through Map Packs |
| `Assets/Props/` | Editable prop exports and material revision notes |
| `Assets/Rulebooks/` | Bundled Formula Student and FS-AI rule PDFs and local event references |
| `Settings/` | Module and tool path overrides |

System Manager writes module overrides to `Settings/module-sources.json`. The stock module
catalog is `tools/RViz/modules.conf`. Edit `Settings/tool-paths.json` to point an existing tool
shortcut at a different entry file. Paths can be absolute or relative to the workspace.
For example:

```json
{
  "track": "tools/Track Importer/cone_track_gui.py",
  "planning-rviz": "/home/me/ros_ws/settings/planning.rviz"
}
```

Tool keys include `track`, `weather`, `trackdraw`, `manager`, `map-packs`, `ros-bags`, `rviz`,
`zed-rviz`, and `planning-rviz`. Reopen the tool after saving a path change.

- Standard tools and launchers are refreshed on upgrades and repairs. Keep custom tools
  in separate files and register an explicit tool path where supported; keep custom
  controller and planner builds registered in Module Settings. The stock Tune MPC
  panel and controller launcher always use release-owned code.
- In **Module Settings**, select a module and click **Open selected source**. After editing, click
  **Build** to compile from that folder. The supervisor switches that module and restarts any active
  dependent modules. Select **Use bundled build** to switch back.
- Choose **Add module** or **Update module**, then choose **Manually**, **GitHub link**, or **ZIP file**. Manual registration accepts an already-built executable under `install/<package>/lib/<package>/` and its `install/local_setup.bash`. Manual updates let you edit the ID, name, group, topics, dependencies, and launch arguments.
- Custom module runtimes have their own Python environment. Review the runtime profile, source, build, setup script, requirements and log under Module Settings. For an externally built manual executable, select its source directory if automatic discovery cannot find it. Review declared dependencies and discovered import hints before installing; an import name alone is not a reliable PyPI package name. The installer never guesses a package to download from an unrecognized Python import. Keep the existing working module selected until the replacement environment passes validation. Manual executable files remain owned by the external build; use ZIP or GitHub imports for ASURT-managed builds and source snapshots.
- Imported executable planners default to simulation time unless launch arguments or parameters explicitly override it. A supported ROS launch file can be selected when its launch contract forwards simulation time. Drive controllers use executable entrypoints so the required command/reference remaps remain under supervision. Use **Inspect ROS and logs** on a System Manager module card to sample actual topic rates, types, publishers, message frames, timestamp rewinds, planner diagnostics and the current supervisor log. Use **ROS terminal** to inspect the active session's domain. Reception rates use monotonic time, independently of the stamped simulation time.
- A GitHub import fetches the revision and its submodules, installs dependencies declared in `package.xml` with rosdep, and builds ROS 2 Humble packages with colcon under **Modules → GitHub**. If system packages need administrator access, the importer opens a terminal for the password prompt. A repository or package can also supply a `requirements.txt` for Python dependencies installed alongside that build.
- A ZIP import extracts ROS 2 source under **Modules → ZIP** and runs the same dependency installation and build. Include any required submodule files in the archive. On Windows, the picker opens under `/mnt/c/Users` when the C drive is available in WSL. Review the module fields and choose **Save**. Use **Build** to rebuild the extracted source or **Update module → ZIP file** to import a new archive.
- When an imported package declares `eufs_msgs`, the importer uses the copy in the selected source or ROS environment if present. Otherwise it downloads and verifies the pinned EUFS source and builds the message package in the same overlay.
- For other ROS dependencies distributed as source, include a Git-based `dependencies.repos` file at the project or package root. Set `ros_repositories` in `asurt-module.json` to use a different relative manifest path. The importer fetches those repositories and builds the ROS packages needed by the selected module.
- For extra setup, a repository or package can include `asurt-module.json` with a `"prepare"` path relative to that folder. The importer also looks for `build_solver.sh` or `build_solvers.sh` there and in its `scripts/` and `src/` folders. It runs preparation in a build copy before colcon, so generated files leave the editable checkout clean. Scripts can install libraries under `$ASURT_MODULE_DEPENDENCY_PREFIX` or an `install/` next to the script. The metadata can also set `"requirements"` to use a different requirements file. Importable packages install at least one executable under `lib/<package>`.
- A module can declare a relative `"prepare_fallback"` script in `asurt-module.json`. ASURT retries once in a fresh build copy if preparation fails. It also detects missing BLASFEO kernels in the Skylake-X build and tries a target supported by the host CPU.
- Imports use your configured Git credentials or an existing GitHub CLI session. Review the autofilled fields and choose **Save** to select the local build. Updates compare the Git revisions, keep your module settings, and preserve the working build if the new one fails.
- Selecting a module opens **Module details**. Switch to **Inputs** to choose compatible bundled and live topics, or use **Custom topic…** for bag replay or a test publisher using the expected message type and coordinate frame. Saving applies the settings on launch, and a rebuild keeps the choices.
- ASURT scans Python and C++ subscriptions when importing modules. Use **Refresh ROS topics** to refresh live publishers and dynamically configured subscriptions, or **Add subscription…** to enter an original subscription topic. A package can declare subscriptions and source modes in `asurt-module.json`.
- For a controller that publishes `ackermann_msgs/msg/AckermannDriveStamped`, set its **Controller command topic**. System Manager remaps it to `/drive` and keeps one configured drive controller active at a time. Use `/drive` if the node already publishes there.
- Local drive controllers follow **Sim Settings → Autonomous planner** when ASURT detects a single `nav_msgs/msg/Path` subscription on the controller's drive-publishing node. Set **Controller planner input topic** to the original subscription when the controller has several inputs or ASURT cannot identify it. Import metadata can also supply `planner_input_topic` in `asurt-module.json`. The supervisor supplies paths in the `map` frame and holds drive commands during path loss or ambiguity. **Automatic** selects one registered planner publishing a fresh path. Deep Learning's raw preview stays available for visualization.
- **Sim Settings** contains the FakeMAP and FakeSLAM position-noise controls and the autonomous planner selector. **Remove module** removes the entry from System Manager.
- For **ZED 2i Stereo Camera**, open **Detection model** and choose an ONNX file. System Manager checks the export and saves the selection, then the supervisor restarts the ZED if it is running. If you overwrite an export, choose that same file again to reload it. Use **Use bundled model** to switch back. The selection survives simulator updates. Keep the selected file at its saved path. [Supported model format](../Modules/Perception/README.md)

An imported package can supply input metadata like this. Here `source` is a string ROS parameter declared by the module.

```json
{
  "input_topics": {
    "/front/cones": "asurt_msgs/msg/LandmarkArray",
    "/rear/cones": "asurt_msgs/msg/LandmarkArray",
    "/odom": "nav_msgs/msg/Odometry"
  },
  "input_modes": {
    "source": {
      "label": "Cone source",
      "choices": {"front": "Front perception", "rear": "Rear perception"}
    }
  }
}
```

You can also build and select the Classical Planner from Ubuntu:

```bash
~/.local/share/asurt/current/bin/asurt dev-build asurt_classical_planning planning_classical
```

The workspace uses symlink installs for development builds. Saving the same local build again in
Module Settings restarts the module after a Python edit. Rebuild after changing compiled code
or package metadata. Updates preserve workspace edits. If both the workspace and release changed
the same file, review the incoming version under `workspace/.asurt-updates/`.
The standard System Manager and its shipped helpers are release-managed: updates
and repairs replace older workspace copies, backing up local edits under
`.asurt-backups`. A legacy override pointing to the standard workspace manager
is reset to the bundled entrypoint; unrelated tool overrides are retained.
The module registry and its control helpers are also release-managed. System
Manager and the portable simulator supervisor use the same bundled registry;
module settings and switches remain in the user configuration. Restart a
simulator session that was already running before installing the update.
Installer updates keep module selections and switches in `Settings/` and
leave local build directories in place. A module selected as **Local**
continues to use its selected executable after an upgrade.

## Full ASURT on Ubuntu 24.04 and 26.04

On native Ubuntu 24.04 or 26.04 x86-64, run the Linux installer normally to get the driving window, System Manager, ROS modules, and tools. The installer uses Distrobox and Podman to run the existing Ubuntu 22.04 build. Your workspace and settings are in your home directory, and the regular ASURT shortcuts enter the compatibility environment automatically. Ubuntu 26.04 uses the same compatibility container and entry point; native GPU and desktop acceptance remains to be verified. Standalone CARLA on 26.04 is not included in this compatibility change.

```bash
bash Install-ASURT.sh --maps all
```

### Ubuntu 26.04 ARM64 (experimental)

Apple Silicon virtual machines and other ARM64 Ubuntu 26.04 desktops can use the same command. The installer explicitly selects an AMD64 Ubuntu 22.04 container and probes execution before installing the existing x86-64 CARLA/ROS stack. It reuses working x86-64 translation (including Rosetta in an Apple Virtualization guest), or installs the Ubuntu qemu-user and qemu-user-binfmt packages if AMD64 execution fails with an exec-format error. No ARM-native CARLA build is included.

CPU translation does not provide Vulkan hardware acceleration. UTM's display backend and guest GPU driver must independently provide a suitable Vulkan device; software rendering can be very slow or fail. Full simulator execution, CUDA, and graphics performance on ARM64 are not yet qualified. Standalone CARLA and Windows ARM64 are not enabled. If translation fails, check the installer diagnostic instead of bypassing its architecture guard.

On translated AMD64 guests, sudo may fail with an effective-UID or nosuid error. The ARM64 installer provisions ROS and system dependencies through Podman's existing container-root execution, then installs ASURT as the normal desktop user. Rerun the updated installer to reuse an existing compatible container; no host security or mount changes are required.

For ARM64 compatibility installations, the launcher selects Mesa Lavapipe with the QEMU Nehalem CPU model for the CARLA server, after checking that a llvmpipe Vulkan device can be enumerated. This avoids the LLVM 64-bit subtarget abort reproduced in an Apple Silicon UTM guest. The compatibility entry point clears inherited host ROS overlay variables, and the desktop launchers enter Distrobox on Ubuntu 24.04 and 26.04. The software-rendering settings apply to the server and its Vulkan probe, not the normal ROS/inference environment. Advanced users with a separately verified renderer may set ASURT_ARM64_VULKAN=system to use ordinary renderer selection instead. Vulkan enumeration was verified on the UTM guest; actual CARLA rendering and performance remain unqualified.

## Standalone CARLA on Ubuntu

Use `--standalone` on native Ubuntu 22.04 or 24.04 x86-64 for the CARLA server and maps. It uses a separate installation directory. Use `--maps none` to install only the bundled map.

```bash
bash Install-ASURT.sh --standalone --maps all
~/.local/share/asurt-carla/asurt-carla
```

Open **ASURT CARLA (Standalone)** from the desktop or application menu. Use `--no-shortcuts` to skip both shortcuts.

Pass Unreal command-line options to `asurt-carla`, for example `-RenderOffScreen` or `-carla-rpc-port=2100`. The default map is Flat Asphalt. A compatible CARLA API client can select an installed map pack. Standalone mode leaves ROS, System Manager, and the Python client environment to your own setup. Run the same installer again to update.

## Publish and update

Attach `Install-ASURT.ps1`, `Install-ASURT.sh`, `asurt-release.json`, `asurt_update.py`, both `ASURT-FlatAsphalt-*.tar.gz` runtimes, and `ASURT-Stack-Ubuntu-22.04-x64.tar.gz` to the same GitHub Release in `asurt-fsai/Simulation-27`. Also attach the Linux x86-64 CARLA wheel for teammates writing Python 3.10 clients. The installed stack includes that client. Keep `asurt-maps.json` at the Git repository root. A maps-only release should leave the installer release marked Latest.

Each simulator runtime and the module/tool stack has a separate SHA-256 in `asurt-release.json`. Updating the stack reuses an unchanged simulator. Existing settings and registered maps live outside versioned installations. Stop the simulator before activating an update.

After installing a replacement simulator, the updater retires older runtime copies that match their verified cached archives. It keeps runtime directories containing local changes and leaves registered map ZIPs and editable assets in the workspace.
After an update, the updater retains the active and previous installations and their stacks and patches. It also retains copies referenced by running processes or saved tool and module settings.

A small stack update can pin the previous stack asset by release tag and supply a verified
`stack_patch` archive. The installer applies it to a new stack before activating the version.

Push to `testing` to publish a numbered `testing-N` prerelease using the released
CARLA and ROS binaries. The workflow packages launcher, tool, and editable asset
changes, including Python changes to the driving window and sensor adapters.

Testing also builds Team MPC from pinned upstream revision `90747f53b467f17886aeb0dbc4749a6b9d830b65`
on Ubuntu 22.04 ROS Humble, with portable BLASFEO/HPIPM targets and the ASURT
restart-tuning instrumentation. Select **Team MPC (Restart Tuning)** in System
Manager (the existing imported MPC remains available but is a different
controller). Select the planner as usual. Open **Tune MPC** directly from
System Manager → Tools (independent of Control RViz). Edit or paste all supported
weights, then **Stage for next restart**.
The running MPC retains its immutable snapshot. Switch Team MPC off, wait for
it to stop, then on; the new PID and revision identify the next run. A named
preset only saves a draft. **Clear staged (defaults)** restores bundled costs
on the next restart. Staged weights persist under the user's settings root
until explicitly replaced or cleared. The original cost.json is never edited.
The editor includes reference velocity (m/s), which the solver caps at the
configured velocity bound (18 m/s in the pinned bundled configuration).
Zero reference velocity uses that bound. The three legacy fields
`weight_state`, `weight_control`, and `weight_slack` are editable and persisted
for configuration parity, but the pinned upstream solver does not consume
them in its cost calculations; tune the individual q/r/slack costs instead.
Schema-1 presets load with the bundled defaults for these four added fields;
new saves use schema 2 without rewriting old presets.
Use the **MPC comparison** ROS Bags preset to record the active cost snapshot,
solver state, reference, prediction, actual motion and commands.
For a bridge-only C++ update, rebuild the telemetry node against the released
CARLA client and package it with `build_channel_release.py --bridge-binary`.
Use the Testing workflow run number for the manually packaged prerelease. The
installer verifies the replacement executable against the manifest. Later
Testing pushes can reuse that patch while the bridge source, base stack and
simulator runtimes match.
Other compiled ROS updates require a full stack build. The Testing and Release
catalogs share the published Silverstone Split ZIP. Merging source into `main`
leaves production on Release until a stable release is published.
Use `--wsl-graphics` when assembling a release that includes the pinned Mesa Dozen WSL
archive. Publish it alongside the manifest, or reference its existing production
release tag in `wsl_graphics`.

## Make a new map

1. In the editable Unreal project, duplicate **FlatAsphalt** into `/Game/ASURTMaps/<pack_id_with_underscores>/`. Give the new level a unique asset name. Keep shared CARLA assets referenced from their original paths. Keep any new map-specific meshes and materials in the pack's folder.
2. Edit the geometry and barriers. Keep the weather actors from FlatAsphalt and verify that the driving surface has collision and the intended physical material. Choose a clear FSAI spawn position. Unreal positions are in centimetres, while the pack needs CARLA coordinates in metres and yaw in degrees. Verify the pose in CARLA.
3. Prepare a matching `.xodr` road description for the level. The simulator uses it for road topology. Cone Track Importer still loads your cone layout from CSV or JSON.
4. Run `cook-map-pack.ps1` from the [map-pack authoring workflow](../Simulator/Launchers/MAP_PACKS.md) with `-Workspace` set to the ASURT Unreal build workspace. For a released map, point `-WindowsBase` at the `WindowsNoEditor` folder extracted from the release and `-LinuxBase` at the extracted Linux runtime directory. The pack records the executable and shared asset hashes from those bases. Test the ZIP with **ASURT CARLA Map Packs** before listing it.

Attach the finished map ZIP to a release, then update the root `asurt-maps.json` on the repository’s `main` branch.

```text
python CARLA/Release/add_map_to_catalog.py silverstone-national.zip --tag maps-2026-11 --catalog asurt-maps.json
```

Rerun the installer to see compatible additions. Choose each map interactively, or select `--maps all` on Linux or `-Maps all` on Windows. The installer checks the SHA-256 of the installed map, its download cache, and ZIPs in the current directory or `~/Downloads` before downloading. New downloads show transfer progress. Imported maps appear in **Map Packs**. A new map pack reuses the matching base.

## Update maps and props

- A new map or prop placed only in that level can ship in a map ZIP. Keep its new meshes and materials inside the map folder. For a compatible fix to a published map, keep the pack ID and publish the ZIP with a new release tag. Run `add_map_to_catalog.py` with `--replace` to record the previous checksums. Installer reruns update known releases and preserve custom pack ZIPs. The launcher replaces existing cooked files only when they match a known previous release. Use a new ID for a separate layout or a different set of base builds.
- A change to shipped FlatAsphalt, a shared prop such as a cone, or a new globally spawnable CARLA prop goes in the next simulator runtime archives. For a new spawnable prop, register it in the CARLA prop factory and cook its dependencies for Windows and Linux. Rerunning the installer picks up the new runtime archive by its SHA-256.
- To resize FlatAsphalt, update `Simulator/Launchers/flat-asphalt.json` and `Assets/Maps/FlatAsphalt.xodr`. Run `Simulator/Launchers/author-flat-asphalt.py` through the Unreal Editor Python commandlet, cook the map for both platforms, and place the new OpenDRIVE file beside the cooked maps under `CarlaUE4/Content/Carla/Maps/OpenDrive`.
- A map pack validates its shared asset hashes on load. If a shared prop update changes a file listed by an existing pack, recook that pack against the new release base. A CSV or JSON cone-layout change can ship with the stack or be loaded directly in Track Importer.

## Assemble

Run `CARLA/Release/build_release.py` on the Ubuntu 22.04 build host or WSL distro. Pass `--source` for the ASURT workspace containing the built ROS overlays and model weights, `--launchers CARLA/Simulator/Launchers`, and `--output` for a new output directory. Supply `--linux` and `--windows` for the staged runtime directories, or use `--reuse-runtimes-from /path/to/previous/asurt-release.json` to preserve the simulator archives through module and tool updates. Set `--tag` to the release tag. The builder embeds the Bash bootstrap in the downloadable Windows installer.

For offline checks, keep the artifacts next to their manifest and pass `--manifest /path/to/asurt-release.json` or `-Manifest C:\path\asurt-release.json`. The host still needs the platform prerequisites for a first installation.
