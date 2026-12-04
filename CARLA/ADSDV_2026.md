# ADS-DV 2026 vehicle model

The Testing setup follows IMechE's 2026 CarMaker model with one Saietta
119R-68 driving the open rear differential. The 2018 launch material
describes the earlier twin-motor four-wheel-drive design.
[2026 vehicle file](https://github.com/FS-AI/FS-AI_IMechE_ADS-DV_HiL/blob/main/Data/Vehicle/FS-AI_IMechE_ADS-DV_2026_HiL#L12-L16) ·
[2018 presentation](https://www.imeche.org/docs/default-source/1-oscar/formula-student/2019/learn-to-win-2019/learn-to-win-intro-nov-2018.pdf#page=11)

| Parameter | Testing calibration |
| --- | --- |
| Motor | 55.7 N·m peak at the shaft, 4,000 rpm, 0.01 kg·m² rotating inertia |
| Reduction | 3.5:1, yielding about 195 N·m peak axle torque before losses |
| Power | 5 kW electrical traction limit. The piecewise torque map follows the HiL curve with a 4.5 kW shaft ceiling and an assumed 90% efficiency |
| Geometry | 1.530 m wheelbase, 1.200 m track front and rear, 2.815 m length, 1.430 m width, and 325 kg derived from the HiL body, carriers and wheels |
| Rolling radius | 0.25837 m from Toyo R888R 225/45R13 at 616 rev/km. The 515 mm CAD circle defines the sensor packaging envelope |
| Speed | 4,000 ÷ 3.5 gives 1,143 wheel rpm and a gearing-only ceiling of about 111 km/h. The bridge limits requested speed to 108 km/h |
| Ideal launch | 195 N·m ÷ 0.25837 m is about 755 N total at the rear contact patches, or 2.32 m/s² at 325 kg before losses and slip |

The torque map describes the simulation. Calibration of the physical motor,
tire grip, roll, braking and vehicle mass requires loan-car measurements. The
historical 17 kW assumption is excluded from the 2026 curve.
[IMechE specifications](https://github.com/FS-AI/FS-AI_ADS-DV_Documentation/blob/main/FS-AI%20ADS-DV%20Specifications%20%26%20Dimensions.md) ·
[HiL torque map](https://github.com/FS-AI/FS-AI_IMechE_ADS-DV_HiL/blob/main/Data/Vehicle/FS-AI_IMechE_ADS-DV_2026_HiL#L319-L328) ·
[Toyo](https://www.toyotires.ca/tires/dot-competition-tire-proxes-r888r)

## Control and telemetry

- `/drive` takes the positive-left bicycle steering angle in radians.
  The bridge translates it to CARLA's inner-wheel command and derives the
  bicycle feedback from both front-wheel angles. The current 30° inner stop
  yields about 25° of bicycle steering. Use the per-wheel topic to inspect
  the individual angles.
- The supported imported MPC executable takes a runtime copy of its default
  model JSON with the wheelbase set to 1.530 m. Explicit model paths and
  locally tuned wheelbase values take precedence.
- The 2021 and 2026 DBCs specify **±21°** and **±30°** steering request ranges
  respectively. Use the selected DBC and the live `ANGLE_MAX` and axle torque
  maxima for a CAN HiL integration. The **1,250 rpm** wheel-speed signal bound
  is an encoding limit. A full CAN HiL implementation also needs separate
  hydraulic pressure demands, wheel-counter rollover and version-specific
  VCU handshake behavior.
- The modeled lead-acid pack has **50 V nominal**, a **48–52 V** reference
  range and **100 Ah** capacity. The load estimate uses measured simulated
  motor rpm and throttle. Internal resistance and auxiliary draw are model
  assumptions. ROS Humble reports battery chemistry as unknown because its
  `BatteryState` message has no lead-acid enum.

[2021 DBC](https://github.com/FS-AI/FS-AI_API/blob/main/Docs/ADSDV_2021_VCU_AI_interface_v2.dbc) ·
[2026 DBC](https://github.com/FS-AI/FS-AI_ADS-DV_Documentation/blob/main/ADS-DV_2026_CAN1.dbc) ·
[v4 software interface](https://github.com/FS-AI/FS-AI_ADS-DV_Documentation/blob/main/ADS-DV_Software_Interface_Specification_v4.0.pdf)

## Sensors

The stereo pair uses the ZED 2 reference layout with a 120 mm baseline and
15° downward pitch. The pitch is reflected in the rendered sensor poses,
static TF and cone projection. The 2026 STEP camera reference lies on the
vehicle centreline, about 1.30 m behind the nose tip and 0.58 m behind the
front axle. Its nominal height is 0.737 m above the road. On FlatAsphalt,
the road is at world Z ≈ 0.50 m and the settled actor origin is at Z ≈
0.51 m. The configured attachment offset is therefore 0.727 m above the
actor origin. The CAD sightline meets the ground about 2.75 m ahead.
Factory intrinsics and the PCAN-GPS lever arm require loan-car measurements.
[ADS-DV CAD](https://github.com/FS-AI/FS-AI_ADS-DV_CAD#side-view) ·
[PCAN-GPS location](https://github.com/FS-AI/FS-AI_Compute/issues/1#issuecomment-1697430151)

The shared ADS-DV carries the stereo camera as standard. The simulator's
VLP-16 and VLP-32C profiles represent a team mount at the centre of the 2026
CAD example plate. The CAD plate top is about 0.462 m above the road. Each
Puck's measurement origin is about 37 mm above its base, placing the scan
origin about 0.499 m above the road at CARLA actor-relative
`(0.774, 0.037, 0.489)` m in ROS forward, left and up coordinates.
The 2026 CAD defines the plate 100 mm above the internal chassis, with four M6
mounting points and a 5 mm maximum plate thickness. It also identifies the
restricted 700 × 500 mm front zone and the rulebook surface envelope.
[Sensor mounting requirements](https://github.com/FS-AI/FS-AI_ADS-DV_CAD#mounting-requirements-updated-for-2026) ·
[Organizer sensor clarification](https://github.com/FS-AI/FS-AI_Compute/issues/1#issuecomment-1219208038) ·
[VLP-16 coordinate system](https://data.ouster.io/downloads/velodyne/user-manual/vlp-16-user-manual-revf.pdf#page=58) ·
[VLP-32C coordinate system](https://data.ouster.io/downloads/velodyne/user-manual/vlp-32c-revd-user-manual.pdf#page=57)
