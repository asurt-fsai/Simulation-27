"""Exercise old generation cleanup with no changes to live installations."""
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

PRUNE = Path(__file__).resolve().parents[1] / "packaging/prune-installations.py"


def main():
    with TemporaryDirectory(prefix="asurt-gazebo-prune-") as folder:
        prefix = Path(folder)

        def generation(suffix, configuration=""):
            root = prefix / "releases" / f"gazebo-v0.1.7.{suffix}"
            root.mkdir(parents=True)
            (root / "release-tag").write_text("gazebo-v0.1.7\n")
            (root / "runtime.conf").write_text(configuration)
            (root / "asurt-gazebo-runtime").touch()
            return root

        config = prefix / "settings"
        config.mkdir()
        current = generation("NEW00000")
        stale = generation("OLD00001")
        active = generation("OLD00002")
        pinned = generation("OLD00003")
        local = generation("OLD00004")
        unrelated = prefix / "releases" / "keep"
        unrelated.mkdir()
        (prefix / "current").symlink_to(current)
        settings = config / "module-sources.json"
        settings.write_text(json.dumps({"my_module": {"argv": [str(local / "asurt-gazebo-runtime")]}}))
        stack = prefix / "modules" / "v0.1.89-flat-c54f8466fa033f89"
        stack.mkdir(parents=True)
        (stack / ".gazebo-stack-ready").touch()
        (pinned / "runtime.conf").write_text(f"gazebo_stack=modules/{stack.name}\n")
        env = dict(os.environ, ASURT_GAZEBO_CONFIG=str(config))

        with active.joinpath(".in-use").open("a") as lease:
            fcntl.flock(lease, fcntl.LOCK_SH)
            process = subprocess.Popen(["sleep", "30"], env=dict(env, ASURT_GZ_PLUGIN_DIR=str(pinned / "lib")))
            try:
                subprocess.run([sys.executable, str(PRUNE), str(prefix)], env=env, check=True)
                assert not stale.exists()
                assert all(path.exists() for path in (current, active, pinned, local, unrelated, stack, settings))
            finally:
                process.terminate()
                process.wait(timeout=5)
        subprocess.run([sys.executable, str(PRUNE), str(prefix)], env=env, check=True)
        assert all(not path.exists() for path in (active, pinned, stack))
        assert all(path.exists() for path in (current, local, unrelated, settings))
        print("Cleanup preserved current and locally referenced Gazebo files.")


if __name__ == "__main__":
    main()
