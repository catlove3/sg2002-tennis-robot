"""Build one R09 manual-mode snapshot, offline only. Never open a device for writing."""

import hashlib
import os
import subprocess
import tempfile
from pathlib import Path

BASE = Path(__file__).resolve().parents[1] / ".local/fastboot"
MODE = "/root/phase2-inbox/race.mode"
ORIGINAL = "649ba1bfb579cf927388787e3a47a813dddccf3448129d03dae74e14e74fbff2"
MANUAL = "00071f53b43225fce26badc1946a8883bd358cacc9097de50d4ec54a236c6d89"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def fs(f, command, write=False):
    p = subprocess.run(
        ["debugfs", *(["-w"] if write else []), "-R", command, str(f)],
        capture_output=True,
        check=True,
        env={**os.environ, "LC_ALL": "C"},
    )
    require(len(p.stderr.splitlines()) == 1, repr(p.stderr))
    return p.stdout


def main():
    os.umask(0o077)
    before, output = BASE / "inserted.ext4", BASE / "standby.ext4"
    require(before.is_file() and not before.is_symlink(), "expected the local inspection backup")
    old = before.read_bytes()
    require(hashlib.sha256(old).hexdigest() == ORIGINAL, "unexpected filesystem")
    require(fs(before, "cat " + MODE) == b"auto", "not the original mode")
    require(b"block 64, offset 0x0400" in fs(before, "imap " + MODE), "mode inode")
    require(fs(before, "blocks " + MODE).strip() == b"12293", "mode block")
    ino = 64 * 4096 + 1024
    block = 12293 * 4096
    require(old[block : block + 4096] == b"auto" + bytes(4092), "unrecognized data")
    with tempfile.TemporaryDirectory(dir=BASE) as tmp:
        after = Path(tmp) / "standby.ext4"
        after.write_bytes(old)
        fs(after, "sif " + MODE + " size 6", True)
        new = bytearray(old)
        new[block : block + 6] = b"manual"
        new[ino : ino + 256] = after.read_bytes()[ino : ino + 256]
        changed = {i for i in range(256) if old[ino + i] != new[ino + i]}
        require(changed <= {4, 124, 125, 130, 131}, "unexpected metadata change")
        require(hashlib.sha256(new).hexdigest() == MANUAL, "mode snapshot mismatch")
        after.write_bytes(new)
        require(fs(after, "cat " + MODE) == b"manual", "mode readback")
        diagnostics = []
        for p in [before, after]:
            r = subprocess.run(
                ["e2fsck", "-fn", str(p)], capture_output=True, env={**os.environ, "LC_ALL": "C"}
            )
            require(r.returncode == 4 and b"Inode 380" in r.stdout, "unexpected filesystem health")
            diagnostics.append(r.stdout)
        require(diagnostics[0] == diagnostics[1], "changed diagnostics")
        if output.exists():
            require(
                output.is_file() and not output.is_symlink() and output.read_bytes() == new,
                "existing snapshot differs, refusing overwrite",
            )
        else:
            os.link(after, output)
    print("Verified offline manual snapshot", MANUAL)


if __name__ == "__main__":
    main()
