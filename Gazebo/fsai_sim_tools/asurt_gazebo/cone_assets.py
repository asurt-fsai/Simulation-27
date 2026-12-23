"""Competition cone visuals converted from the team's source FBX models."""
from functools import lru_cache
from pathlib import Path

MODELS = frozenset(("blue", "yellow", "orange", "orange_big"))


@lru_cache
def cone_mesh(color):
    if color not in MODELS:
        return None
    share = Path(__file__).resolve().parents[2] / "fsai_worlds"
    if not share.is_dir():
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory("fsai_worlds"))
    return share / "cones" / f"{color}.obj"
