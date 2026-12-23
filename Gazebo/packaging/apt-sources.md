# Ubuntu 22.04 repository setup

- `ros2-apt-source-jammy.deb` is the upstream
  [ROS 2 APT source installer for Jammy, version 1.3.0](https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb).
  Upstream SHA-256 `110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76`.
- `osrf-archive-keyring.gpg` is the upstream
  [OSRF Gazebo archive signing key](https://packages.osrfoundation.org/gazebo.gpg).
  Fingerprint `D248 6D2D D83D B692 72AF E988 6717 0598 AF24 9743`.

The Gazebo archive carries these files so clean installs can configure APT
without querying the GitHub releases API. APT verifies the repository metadata
and packages with the repository keys.
