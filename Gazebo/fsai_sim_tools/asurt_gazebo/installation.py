"""Coordinate activation of a verified install with Gazebo's own clients."""
import fcntl
import os
from pathlib import Path
import sys
import time


class UpdateClient:
    def __init__(self):
        prefix = os.environ.get("ASURT_GAZEBO_INSTALL_ROOT")
        self.prefix = Path(prefix) if prefix else None
        self.lease = None

    def __enter__(self):
        if self.prefix:
            with (self.prefix / ".update.lock").open("a") as gate:
                try:
                    fcntl.flock(gate, fcntl.LOCK_SH | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise RuntimeError("Gazebo is finishing an update. Reopen it when installation completes.") from error
                generation = os.environ.get("ASURT_GAZEBO_GENERATION")
                if generation and (self.prefix / "current").resolve() != Path(generation):
                    raise RuntimeError("Gazebo has been updated. Reopen it from the desktop shortcut.")
                self.lease = (self.prefix / ".update-clients.lock").open("a")
                fcntl.flock(self.lease, fcntl.LOCK_SH)
        return self

    def requested(self):
        if not self.lease:
            return False
        with (self.prefix / ".update.lock").open("a") as gate:
            try:
                fcntl.flock(gate, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                return True
        return False

    def __exit__(self, *_exc):
        if self.lease:
            self.lease.close()


def activate(prefix, generation, seconds=90.):
    with (prefix / ".update.lock").open("a") as gate:
        fcntl.flock(gate, fcntl.LOCK_EX)
        with (prefix / ".update-clients.lock").open("a") as clients:
            deadline = time.monotonic() + seconds
            while True:
                try:
                    fcntl.flock(clients, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise TimeoutError("A Gazebo window did not close. The installed version was preserved.")
                    time.sleep(.15)
            pending = prefix / f".current-{generation.name}"
            pending.symlink_to(generation)
            try:
                os.replace(pending, prefix / "current")
            finally:
                pending.unlink(missing_ok=True)


if __name__ == "__main__":
    try:
        activate(*map(Path, sys.argv[1:]))
    except (OSError, TimeoutError) as error:
        raise SystemExit(f"Gazebo update failed: {error}") from None
