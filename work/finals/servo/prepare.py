"""Stage the paired left-bin controller and verify the installed source manifest."""

from pathlib import Path
from hashlib import sha256
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from work.finals.assemble import assemble  # noqa: E402
from work.finals.check_candidate import hashes, require  # noqa: E402
from work.finals.onebin import check  # noqa: E402


def prepare(dest):
    check.verify()
    assemble(dest, 1, "Left")
    manifest = dest / "src.sha256"
    require(manifest.read_bytes() == (check.HERE / "src.sha256").read_bytes(), "left-bin baseline changed")
    subprocess.run(["patch", "-p1", "--batch", "--fuzz=0", "-i", HERE / "servo.patch"], cwd=dest, check=True)
    source = hashes(manifest)
    release = hashes(HERE / "src.sha256")
    expected = {"app/src/arm.rs", "app/src/robot/prelim/finals.rs", "app/tests/uart.rs"}
    require(source.keys() == release.keys() and {p for p in source if source[p] != release[p]} == expected,
            "unexpected source changes")
    for name, digest in release.items():
        require(sha256((dest / name).read_bytes()).hexdigest() == digest, "source mismatch " + name)
    manifest.write_bytes((HERE / "src.sha256").read_bytes())


if __name__ == "__main__":
    prepare(Path(sys.argv[1]))
