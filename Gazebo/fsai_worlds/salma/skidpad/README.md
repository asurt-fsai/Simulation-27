# Skidpad (FSUK 2027 D4) - dynamic cones, asphalt ground, sphere test (v2)

## Run (WSL / Ubuntu, Gazebo Harmonic)
```bash
mkdir -p ~/ASURTSIM/fsai_worlds
unzip -o "/mnt/c/Salma/UNI/Racing team workshop/skidpad_dynamic_gazebo_package_v2.zip" -d ~/ASURTSIM/fsai_worlds/
export GZ_SIM_RESOURCE_PATH=$HOME/ASURTSIM/fsai_worlds/skidpad_dynamic_gazebo_package/models:$GZ_SIM_RESOURCE_PATH
gz sim -r ~/ASURTSIM/fsai_worlds/skidpad_dynamic_gazebo_package/worlds/skidpad.sdf              # normal world
gz sim -r ~/ASURTSIM/fsai_worlds/skidpad_dynamic_gazebo_package/worlds/skidpad_sphere_test.sdf  # + ramp and ball
```

## Contents
- `worlds/skidpad.sdf` - ground (friction + asphalt), static markings, 62 dynamic cones.
- `worlds/skidpad_sphere_test.sdf` - same + static ramp + 2 kg ball that rolls down (gravity) and pushes one cone. Target: `right_inner_04` (yellow, inner circle), hit from the circle centre, outward.
- `models/skidpad/` - static markings, cone meshes, `meshes/asphalt_ground.dae`, `materials/textures/asphalt.png`.
- `config/spawn_points.yaml` - all poses now use z = 0.35.

## Changes vs v1
- Removed 4 redundant lane cones at (±7.5, ±1.5): each overlapped an outer-circle cone by only 0.11 m (bases are 0.228 m wide), which makes the physics engine eject both cones at t=0. They are not in D4.1.3 or Figure 8. Cone count 66 -> 62 (58 circle cones + 4 orange gate cones).
- Cones were 62 links inside ONE model (cone-to-cone collision off by SDF default, one big DART skeleton). Each cone is now its own dynamic world model.
- Track-marking model is now plain `static`.
- Ground friction: `mu = mu2 = 1.5` (racing-tyre level grip; the car's wheel mu is combined with this).
- Ground visual: asphalt-looking PNG (colour only, no normal map), repeated every 5 m.

## Tweaks
- Ground friction: in `worlds/*.sdf`, `ground_plane` -> `<mu>` and `<mu2>`.
- Own asphalt photo: overwrite `models/skidpad/materials/textures/asphalt.png`.

## Not verified here
Not run in Gazebo itself; files were validated by script and the ball/cone scene by an independent MuJoCo check.
