"""Use the R09 release checks with the candidate kernel on disposable disks."""

import os
from pathlib import Path
import shutil
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "work/prelim"))
import check_image as check

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".local/fastboot"


def main():
    os.umask(0o077)
    base = check.simulator()
    base.kernel = CACHE / "fast.bin"
    check.simulator = lambda: base
    # The release tests expect the shell after the entire hook, even in auto
    # mode. Allow the asynchronous hook to finish before reading its output.
    terminal = check.run_terminal

    def run_after_hook(args, td, recorder, command, **kwargs):
        return terminal(args, td, recorder, b"sleep 6; " + command, **kwargs)

    check.run_terminal = run_after_hook
    with tempfile.TemporaryDirectory(dir=CACHE) as folder:
        td = Path(folder)
        for name in ("manifest.json", "aka-wifi.img"):
            shutil.copyfile(check.CARD / "r09-link01" / name, td / name)
        check.guest(td, False)
        check.guest(td, True)
        check.telemetry(td)


if __name__ == "__main__":
    main()
