"""Exercise old generation cleanup with no changes to live installations."""
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

PRUNE = Path(__file__).resolve().parents[1] / "packaging/prune-installations.py"
sys.path.insert(0, str(PRUNE.parents[1] / "fsai_sim_tools"))
from asurt_gazebo.installation import UpdateClient, activate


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
        closing = generation("OLD00005")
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
                with subprocess.Popen(["sleep", ".5"], env=dict(env, ASURT_GZ_PLUGIN_DIR=str(closing / "lib"))):
                    subprocess.run([sys.executable, str(PRUNE), str(prefix)], env=env, check=True)
                assert not closing.exists()
                assert not stale.exists()
                assert all(path.exists() for path in (current, active, pinned, local, unrelated, stack, settings))
            finally:
                process.terminate()
                process.wait(timeout=5)
        subprocess.run([sys.executable, str(PRUNE), str(prefix)], env=env, check=True)
        assert all(not path.exists() for path in (active, pinned, stack))
        assert all(path.exists() for path in (current, local, unrelated, settings))
        print("Cleanup preserved current and locally referenced Gazebo files.")


def update_shutdown():
    with TemporaryDirectory(prefix="asurt-gazebo-update-check-") as folder:
        prefix = Path(folder)
        first = prefix / "first"
        second = prefix / "second"
        first.mkdir()
        second.mkdir()
        current = prefix / "current"
        current.symlink_to(first)
        env = dict(os.environ, ASURT_GAZEBO_INSTALL_ROOT=str(prefix))
        script = """import os, sys, time
sys.path.insert(0, sys.argv[1])
from asurt_gazebo.installation import UpdateClient
with UpdateClient() as client:
    print("ready", flush=True)
    while not client.requested():
        time.sleep(.02)
    assert os.path.realpath(sys.argv[2]).endswith("/first")
    print("closed", flush=True)
"""
        with subprocess.Popen([sys.executable, "-c", script, sys.path[0], str(current)],
                              env=env, text=True, stdout=subprocess.PIPE) as client:
            assert client.stdout.readline().strip() == "ready"
            activate(prefix, second, seconds=5.)
            assert client.stdout.readline().strip() == "closed"
            assert client.wait(timeout=5.) == 0
        assert current.resolve() == second
        with (prefix / ".update-clients.lock").open("a") as stream:
            fcntl.flock(stream, fcntl.LOCK_SH)
            try:
                activate(prefix, first, seconds=.3)
            except TimeoutError:
                assert current.resolve() == second
            else:
                raise AssertionError("Activation replaced the running installation.")
        print("Update waited for Gazebo to close and preserved the active version on timeout.")


if __name__ == "__main__":
    main()
    update_shutdown()
