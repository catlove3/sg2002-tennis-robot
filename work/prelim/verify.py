"""Read-only checks of a staged, paired R09 release and its offline test records."""

import base64
import json
import re
import sys
import tempfile
from pathlib import Path
from stage import (
    AGENT,
    APP,
    BASE,
    CARD,
    GUEST,
    HERE,
    HOOK,
    KEEP,
    MODELS,
    R07,
    previous_pins, private_key,
    RUN,
    ROOT,
    console_files,
    digest,
    dump,
    names,
    need,
    rootfs,
    run,
    sha,
    verify_build,
    wifi_script,
)


def guest_record(folder, name, image_hash, markers):
    path = folder / (name + ".jsonl")
    rows = path.read_text().splitlines()
    need(json.loads(rows[0])["image_sha256"] == image_hash, name + " image mismatch")
    data = b"".join(base64.b64decode(json.loads(line)[1]) for line in rows[1:]).replace(b"\r", b"")
    boot, _, maintenance = data.partition(b"P2_DEBUG_READY R09")
    if name == "manual":
        need(b"R09_MANUAL" in boot and b"TRIAL race" not in data and b"R09_UART" not in data, "manual")
    else:
        need(b"R09_UART servo=1 bucket=1" in boot, name + " missing boot switches")
    for s in ["P2_START R09", "P2_DEBUG_READY R09", "P2_WIFI_CHECK_OK", "\nGUEST_RC=0\n"] + markers:
        need(s.encode() in data, name + " missing " + s)
    if name in ("cold", "again"):
        need(b"[R09] R09_ERROR missing /dev/cvi-tpu0" in boot, "missing live failure")
        need(b"\nR09_ERROR missing /dev/cvi-tpu0\n" in maintenance, "failure missing in file")
    if name == "uart":
        for s in (b"[servo] us=51000 ", b"[servo] CLOSE ", b"[bucket] us=74000 ", b"[bucket] OPEN "):
            need(boot.count(s) == 1 and s not in maintenance, "serial switch regression")
    for s in [b"Assertion failed", b"panicked", b"[dbg][motor]", b"RELEASE_CYCLE"]:
        need(s not in data, name + " failure")
    return digest(path)


def verify(build_id):
    need(re.fullmatch("[a-z0-9][a-z0-9-]+", build_id), "invalid build id")
    src = ROOT / ".local/prelim-build" / build_id
    build = HERE / "runs" / build_id
    folder = CARD / ("r09-" + build_id)
    verify_build(src, build)
    meta = json.loads((folder / "manifest.json").read_text())
    image = folder / "aka-wifi.img"
    h = digest(image)
    need(meta["release"] == "R09" and meta["build"] == build_id and meta["image_sha256"] == h, "release")
    need(meta["source_digest"] == digest(build / "src.sha256"), "source")
    need(meta["boot_mode"] == "manual" and not meta["automatic_motion"], "boot mode")
    parent = BASE / "aka-wifi.img"
    need(meta["parent_sha256"] == digest(parent) == R07, "parent")
    # Reconstruct exactly the byte range the installer will copy, in memory.
    before = parent.read_bytes()
    after = image.read_bytes()
    need(
        len(after) == len(before) == 164 << 20
        and before[: 61 << 20] + after[61 << 20 : 161 << 20] + before[161 << 20 :] == after,
        "bytes outside the root partition changed",
    )
    need(before[95125504:95133696] == after[95125504:95133696], "pairing changed")
    model_hashes = {f: h for h, f in (s.split() for s in (MODELS / "SHA256SUMS").read_text().splitlines())}
    expected = {
        APP: digest(build / "out/prelim"),
        AGENT: digest(build / "out/p2wifi"),
        HOOK: digest(HERE / "startup.sh"),
        RUN: digest(HERE / "run.sh"),
        GUEST + "/pilot.toml": digest(CARD / "wifi02/candidate/akars.toml"),
        GUEST + "/race.toml": digest(HERE / "params.toml"),
        GUEST + "/race.mode": sha(b"manual"),
        GUEST + "/.tls/prelim.pub":sha(private_key().public_key().public_bytes_raw()),
    }
    for key in ("02_reference", "04_near_cal", "07_near_cal"):
        name = "p2_" + key + ".cvimodel"
        expected["/root/" + name] = model_hashes[name]
    need(expected == meta["files"], "components")
    with tempfile.TemporaryDirectory(dir=folder) as d:
        t = Path(d)
        rootfs(image, t / "root.ext4")
        need(digest(t / "root.ext4") == meta["root_sha256"], "root")
        run(t, "e2fsck", "-fn", "root.ext4")
        for i, (path, want) in enumerate({**expected, **KEEP}.items()):
            need(sha(dump(t, path, "file" + str(i))) == want, path)
        need(
            not any(n in {"race.next", "race.used", "race.log", "race.stage"} for n, _ in names(t, GUEST)),
            "contains scheduled task or old diagnostic",
        )
    stage = "wifi-r09-" + h[:8]
    need((folder / "windows-folder.txt").read_text().strip() == stage, "folder")
    installer = folder / "Upgrade-R09.ps1"
    upgrade = installer.read_text()
    finish = (folder / "Finish-R09.ps1").read_text()
    for value in [stage, h, meta["root_sha256"], *previous_pins(), "PAIRED_R09_IDENTIFIED"]:
        need(value in upgrade, "installer pin")
    for value in [stage, h, digest(installer), "PRESERVED_R09_ROOT"]:
        need(value in finish, "launcher pin")
    need((folder / "Wifi-R09.ps1").read_text() == wifi_script(), "wireless client")
    for name, data in console_files().items():
        need((folder / name).read_bytes() == data, "console receiver " + name)
    tests = (build / "build.log").read_text()
    target = (build / "target.log").read_text()
    host_counts = re.findall(r"test result: ok\. (\d+) passed; 0 failed", tests)
    need(len(host_counts) == 3 and "PASS_R09" in tests, "host tests")
    decisions = re.findall(r"^test robot::prelim::tests::(\w+) \.\.\. ok$", tests, re.M)
    need(
        bool(decisions) and "PASS_TARGET" in target and target.count("CMODEL p2_") == 3
        and f"test result: ok. {len(decisions)} passed; 0 failed" in target
        and all(f"test robot::prelim::tests::{name} ... ok" in target for name in decisions),
        "target",
    )
    records = {
        "manual": ["R09_MANUAL", "\nUNCHANGED_LOG\n"],
        "uart": ["\nF 51000 ", "\nF 74000 "],
        "cold": ["TRIAL race boot-00000001 ", "R09_CONFIG model=", "EXIT "],
        "again": ["TRIAL race boot-00000002 ", "EXIT "],
        "tls": [
            "GUEST_" + m + "_OK" for m in ("TLS", "MODELS", "PRELIM", "MODE", "UPDATE", "DIRECT", "ROUTES", "OBSERVER", "RESTORE")
        ],
    }
    return dict(
        build=build_id,
        image_sha256=h,
        profile=expected[GUEST + "/race.toml"],
        prelim=expected[APP],
        host_tests=list(map(int, host_counts)),
        qemu_decision_tests=len(decisions),
        windows_folder=stage,
        guest_logs={name: guest_record(folder, name, h, markers) for name, markers in records.items()},
        installed_on_vehicle=False,
        real_world_time_s=None,
    )


if __name__ == "__main__":
    need(len(sys.argv) == 2, "build ID required")
    print(json.dumps(verify(sys.argv[1]), indent=2))
