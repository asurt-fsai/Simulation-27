"""Verify that the installed Gazebo environment owns its ROS modules."""
import importlib.util
import os
from pathlib import Path

from asurt_gazebo.assets import WORLDS
from asurt_gazebo.tracks import load_cones


def main():
    root = Path(os.environ["ASURT_GAZEBO_MODULE_ROOT"]).resolve()
    assert not (root / "Simulation/CARLA").exists()
    assert not (root / "bin/asurt").exists()
    assert not (root / "client").exists()
    assert importlib.util.find_spec("carla") is None
    for launcher in ("asurt-gazebo-runtime", "Gazebo/fsai_sim_tools/system-manager"):
        script = (root.parent / launcher).read_text()
        assert "ASURT_RELEASE" not in script and ".local/share/asurt/current" not in script, launcher
    for name in ("asurt_msgs", "asurt_zed2i_sim", "asurt_classical_planning", "onnxruntime"):
        spec = importlib.util.find_spec(name)
        assert spec is not None, name
        locations = spec.submodule_search_locations or (spec.origin,)
        assert all(Path(location).resolve().is_relative_to(root) for location in locations), (name, locations)
    csv = WORLDS / "track_examples/CSV/test1_3m_clear.csv"
    assert len(load_cones(csv)) == 100
    json_tracks = sorted((WORLDS / "track_examples/JSON").rglob("*.json"))
    assert json_tracks and load_cones(json_tracks[0])
    print(f"Installed track library contains {len(json_tracks)} JSON courses and {csv.name}.")
    print(f"Gazebo owns its ROS modules at {root}.")


if __name__ == "__main__":
    main()
