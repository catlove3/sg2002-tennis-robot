"""Check the new ten-ball application. QEMU uses only disposable disk copies."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

HERE = Path(__file__).resolve().parent
FAST = HERE.parents[1] / "fastboot"
BASE = HERE / "release/timing"
CANDIDATE = HERE / "candidate"
CORE = HERE.parent / "B07/kalman/decision/core/src"
sys.path.insert(0, str(HERE.parents[1]))
from work.finals.assemble import configure_entry  # noqa: E402


def require(condition, message):
    if not condition:
        raise ValueError(message)


def hashes(path):
    return {name: digest for digest, name in (row.split("  ", 1) for row in path.read_text().splitlines())}


def verify():
    old = hashes(BASE / "src.sha256")
    new = hashes(CANDIDATE / "src.sha256")
    sources = {"app/src/robot/prelim/finals.rs": HERE / "finals.rs"}
    for name in ("control", "driver", "grasp", "motion", "sphere", "tracking_tests", "verified", "vision"):
        sources[f"core/src/{name}.rs"] = CORE / f"{name}.rs"
    changed = {name for name in old.keys() | new.keys() if old.get(name) != new.get(name)}
    with tempfile.TemporaryDirectory() as folder:
        entry = Path(folder) / "prelim.rs"
        shutil.copyfile(HERE.parent / "prelim/src/prelim.rs", entry)
        configure_entry(entry)
        sources["app/src/robot/prelim.rs"] = entry
        require(changed == set(sources), "unexpected source changes")
        for name, path in sources.items():
            require(new.get(name) == sha256(path.read_bytes()).hexdigest(), "stale source " + name)
    require((BASE / "app.lock").read_bytes() == (CANDIDATE / "app.lock").read_bytes(), "dependencies changed")
    manifest = hashes(CANDIDATE / "bin.sha256")
    require(set(manifest) == {"prelim", "app.lock"}, "invalid package")
    for name, value in manifest.items():
        require(sha256((CANDIDATE / name).read_bytes()).hexdigest() == value, "checksum " + name)
    app = (CANDIDATE / "prelim").read_bytes()
    prior = (BASE / "prelim").read_bytes()
    require(app[:7] == b"\x7fELF\x02\x01\x01" and app[18:20] == b"\xf3\0", "wrong target")
    require(app[-16:-8] == b"AKARSR09" and app[-8:] > prior[-8:], "invalid revision")
    require(b"/lib/ld-musl-riscv64-prelim-r09.so.1\0" in app, "wrong loader")
    return manifest["prelim"]


def boots(digest):
    sys.path.insert(0, str(FAST))
    import check_auto
    import stage_timing as stage

    source = stage.AFTER
    kernel = stage.b.CACHE / "camera/fast.bin"
    reference = json.loads((FAST / "release/camera/smoke.json").read_text())
    require(stage.b.digest(source) == reference["source_root"], "wrong private snapshot")
    require(stage.b.digest(kernel) == reference["virtual_kernel"], "wrong QEMU kernel")
    require(stage.payload(source, stage.APP) == (BASE / "prelim").read_bytes(), "wrong installed baseline")
    with tempfile.TemporaryDirectory(dir=stage.b.CACHE) as folder:
        out = Path(folder)
        stage.OUT = check_auto.OUT = out
        disk = out / "candidate.ext4"
        stage.AFTER = check_auto.AFTER = disk
        shutil.copyfile(source, disk)
        shutil.copyfile(kernel, out / "fast.bin")
        shutil.copyfile(CANDIDATE / "prelim", out / "prelim")
        stage.fs(disk, "rm " + stage.APP, True)
        stage.fs(disk, f"write {out / 'prelim'} {stage.APP}", True)
        stage.fs(disk, f"sif {stage.APP} mode 0100755", True)
        require(sha256(stage.payload(disk, stage.APP)).hexdigest() == digest, "application readback")
        stage.check(disk)
        metadata = {"new_root": stage.b.digest(disk), "app": digest}
        (out / "staged.json").write_text(json.dumps(metadata))
        guest = out / "disk.img"
        shutil.copyfile(disk, guest)
        manual = stage.trial(guest, 1)
        check_auto.main()
        auto = json.loads((out / "auto-test.json").read_text())
    require(stage.b.digest(source) == reference["source_root"], "snapshot changed")
    print(json.dumps({"qemu_only": True, "manual": manual, "auto": auto}, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--qemu", action="store_true", help="require the private M snapshot and cached C906 kernel"
    )
    args = parser.parse_args()
    os.umask(0o077)
    digest = verify()
    if args.qemu:
        boots(digest)
    print("CANDIDATE_OK", digest)
