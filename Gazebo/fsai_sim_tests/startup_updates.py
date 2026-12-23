"""Exercise startup checks and the accepted-update handoff with a local launcher."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import tkinter as tk
from types import SimpleNamespace
from unittest.mock import patch

from asurt_gazebo.updates import Updates


def main():
    with TemporaryDirectory(prefix="asurt-update-ui-") as temporary:
        folder = Path(temporary)
        launcher = folder / "asurt-gazebo"
        launcher.write_text("""#!/bin/sh
if test "$1" = --check-update; then
    printf '{"installed":"gazebo-v0.1.9","channel":"%s","available":%s}\\n' "$3" "$ASURT_TEST_UPDATE"
else
    printf '%s\\n' "$@"
    printf 'Gazebo update: Validating the new installation…\\n'
    sleep 1
fi
""")
        launcher.chmod(0o755)
        (folder / "updates.json").write_text(json.dumps({"channel": "Testing"}))
        os.environ.pop("ASURT_GAZEBO_IN_DISTROBOX", None)
        os.environ["ASURT_GAZEBO_LAUNCHER"] = str(launcher)
        root = tk.Tk()
        root.withdraw()

        def wait(predicate):
            deadline = time.monotonic() + 6.
            while time.monotonic() < deadline:
                root.update()
                if predicate():
                    return
                time.sleep(.01)
            raise TimeoutError(updates.status.get())

        try:
            updates = Updates(root, SimpleNamespace(config=folder, state=folder), lambda: False)
            with patch("asurt_gazebo.updates.messagebox.askyesno", return_value=True) as popup:
                os.environ["ASURT_TEST_UPDATE"] = "null"
                updates.check(startup=True)
                assert updates.state.get() == "checking"
                wait(lambda: updates.state.get() == "idle")
                popup.assert_not_called()
                os.environ["ASURT_TEST_UPDATE"] = '"gazebo-testing-99"'
                updates.check(startup=True)
                wait(lambda: "Validating" in updates.status.get())
                popup.assert_called_once()
                assert "gazebo-testing-99" in popup.call_args.args[1]
                wait(lambda: updates.state.get() == "idle")
                assert updates.log.read_text().splitlines()[:5] == [
                    "--update", "--channel", "testing", "--expect-tag", "gazebo-testing-99"]
        finally:
            root.destroy()
    print("Startup update check used the saved channel, prompted once, and displayed installer progress.")


if __name__ == "__main__":
    main()
