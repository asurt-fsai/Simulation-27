"""Check the CARLA sensor profiles and their geometry references."""
import json
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml


HERE = Path(__file__).resolve()
CAMERA_SRC = HERE.parents[3] / "Camera/asurt_zed2i_sim"
LIDAR_SRC = HERE.parents[1]
URDF_DIR = Path("Simulation/Gazebo/Source/fsai_simulation/fsai_description/urdf")
REFERENCE = next((root / URDF_DIR for root in HERE.parents
                  if (root / URDF_DIR / "fsaiurdf_manifest.json").is_file()), None)
CAMERA_YAML = CAMERA_SRC / "config/zed2i.yaml"
LIDAR_YAMLS = [LIDAR_SRC / "config" / f"{model}.yaml" for model in ("vlp16", "vlp32c")]
sys.path.insert(0, str(CAMERA_SRC))
from asurt_zed2i_sim.optics import ADSDV_MOUNT_PITCH_DEG, Calibration


def params(path, node_name):
    return yaml.safe_load(path.read_text())[node_name]["ros__parameters"]


class SourceAlignedMountTests(unittest.TestCase):
    def test_zed_mount_matches_cad_in_the_settled_carla_frame(self):
        camera = params(CAMERA_YAML, "zed2i_stereo_node")
        # Local front hub X and centreline Y measured on the cooked FSAI
        # chassis. The 2026 CAD places the camera 581 mm behind the front hub.
        self.assertAlmostEqual(1.065 - camera["mount_x_m"], 0.581, delta=0.003)
        self.assertAlmostEqual(camera["mount_y_m"], 0.037, delta=0.003)
        # Nominal FlatAsphalt road and settled chassis origin in world Z.
        self.assertAlmostEqual(0.510 + camera["mount_z_m"] - 0.500, 0.737, delta=0.003)
        self.assertEqual(camera["mount_pitch_deg"], ADSDV_MOUNT_PITCH_DEG)

    @unittest.skipIf(REFERENCE is None, "The team Blender/URDF reference is outside this checkout")
    def test_team_lidar_mount_matches_its_blender_reference(self):
        geometry = json.loads((REFERENCE / "fsaiurdf_manifest.json").read_text())["geometry"]
        urdf = ET.parse(REFERENCE / "fsaiurdf.urdf").getroot()
        pose = urdf.find("./joint[@name='velodyne_joint']/origin")
        urdf_xyz = [float(value) for value in pose.attrib["xyz"].split()]
        source_xyz = geometry["velodyne_object_origin_world_m"]
        urdf_origin = geometry["base_origin_world_m"]
        for profile in LIDAR_YAMLS:
            lidar = params(profile, "asurt_velodyne_sim_node")
            for i, key in enumerate(("mount_x_m", "mount_y_m", "mount_z_m")):
                self.assertAlmostEqual(lidar[key], source_xyz[i], delta=0.00005)
                self.assertAlmostEqual(lidar[key] - urdf_origin[i], urdf_xyz[i], delta=0.00005)

    def test_sensor_profiles_use_the_same_vehicle_and_base_frame(self):
        camera = params(CAMERA_YAML, "zed2i_stereo_node")
        for profile in LIDAR_YAMLS:
            lidar = params(profile, "asurt_velodyne_sim_node")
            self.assertEqual(camera["role_name"], lidar["role_name"])
            self.assertEqual(camera["port"], lidar["port"])
            self.assertEqual(lidar["frame_id"], "velodyne")
            self.assertEqual(lidar["base_frame_id"], "base_link")

    def test_zed_fallback_calibration_agrees_with_checked_in_mount(self):
        camera = params(CAMERA_YAML, "zed2i_stereo_node")
        reference = Calibration()
        for yaml_key, default in (
            ("mount_x_m", reference.mount_x),
            ("mount_y_m", reference.mount_y),
            ("mount_z_m", reference.mount_z),
            ("baseline_m", reference.baseline_m),
            ("horizontal_fov_deg", reference.hfov_deg),
        ):
            self.assertAlmostEqual(camera[yaml_key], default, places=7)
        self.assertEqual(camera["image_width"], reference.width)
        self.assertEqual(camera["image_height"], reference.height)


if __name__ == "__main__":
    unittest.main()
