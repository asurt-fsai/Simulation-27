"""Installed ASURT VLP-32C reference geometry and Gazebo transport topics."""

LIDAR_SAMPLES = 1876  # 1,875 azimuth samples plus the duplicate endpoint.
LIDAR_VERTICAL_SAMPLES = 121
RAW_SCAN = "/asurt/velodyne/raw"
CALIBRATED_CLOUD = "/asurt/velodyne/points"

# Hardware laser ID order, (elevation, clockwise azimuth offset) in degrees.
# Matches ASURT's ultra_puck.py, sourced from the VLP-32C Rev D manual, table 9-2.
BEAMS = (
    (-25, -1.4), (-1, 4.2), (-1.667, -1.4), (-15.639, 1.4),
    (-11.31, -1.4), (0, 1.4), (-0.667, -4.2), (-8.843, 1.4),
    (-7.254, -1.4), (0.333, 4.2), (-0.333, -1.4), (-6.148, 1.4),
    (-5.333, -4.2), (1.333, 1.4), (0.667, -4.2), (-4, 1.4),
    (-4.667, -1.4), (1.667, 4.2), (1, -1.4), (-3.667, 4.2),
    (-3.333, -4.2), (3.333, 1.4), (2.333, -1.4), (-2.667, 1.4),
    (-3, -1.4), (7, 1.4), (4.667, -1.4), (-2.333, 4.2),
    (-2, -4.2), (15, 1.4), (10.333, -1.4), (-1.333, 1.4),
)
