# Acceleration (FSUK 2027 D5) - dynamic cones, asphalt ground, sphere test (v2)

## Run (WSL / Ubuntu, Gazebo Harmonic)
```bash
mkdir -p ~/ASURTSIM/fsai_worlds
unzip -o "/mnt/c/Salma/UNI/Racing team workshop/dynamic_acceleration_gazebo_v2.zip" -d ~/ASURTSIM/fsai_worlds/
export GZ_SIM_RESOURCE_PATH=$HOME/ASURTSIM/fsai_worlds/dynamic_acceleration_gazebo/models:$GZ_SIM_RESOURCE_PATH
gz sim -r ~/ASURTSIM/fsai_worlds/dynamic_acceleration_gazebo/worlds/acceleration.sdf              # normal world
gz sim -r ~/ASURTSIM/fsai_worlds/dynamic_acceleration_gazebo/worlds/acceleration_sphere_test.sdf  # + ramp and ball
```

## Contents
- `worlds/acceleration.sdf` - ground (friction + asphalt), static markings, 54 dynamic cones.
- `worlds/acceleration_sphere_test.sdf` - same + static ramp + 2 kg ball that rolls down (gravity) and pushes one cone. Target: `cone_blue_run_035`, hit from outside the lane towards the track.
- `models/acceleration/` - static markings, cone meshes, `meshes/asphalt_ground.dae`, `materials/textures/asphalt.png`.
- `config/spawn_points.yaml` - all poses now use z = 0.35.

## Changes vs v1
- Cone models were already independent and dynamic: kept exactly (names, masses, collision proxies).
- Only changes: ground friction, asphalt ground, spawn z, sphere-test world.
- Ground friction: `mu = mu2 = 1.5` (racing-tyre level grip; the car's wheel mu is combined with this).
- Ground visual: asphalt-looking PNG (colour only, no normal map), repeated every 5 m.

## Tweaks
- Ground friction: in `worlds/*.sdf`, `ground_plane` -> `<mu>` and `<mu2>`.
- Own asphalt photo: overwrite `models/acceleration/materials/textures/asphalt.png`.

## Not verified here
Not run in Gazebo itself; files were validated by script and the ball/cone scene by an independent MuJoCo check.
