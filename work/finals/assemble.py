"""Rebuild R09 in isolation with the Dec 17 ten-ball release as the race entry."""

import hashlib
import json
from pathlib import Path
import shutil
import sys

HERE = Path(__file__).resolve().parent
WORK = HERE.parent
ROOT = WORK.parent
DECISION = WORK / "B07/kalman/decision"
sys.path.insert(0, str(ROOT))
from work.prelim.assemble import prepare, replace  # noqa: E402


def checked(source, digest):
    if hashlib.sha256(source.read_bytes()).hexdigest() != digest:
        raise ValueError(f"wrong release input {source}")
    return source


def configure_entry(entry: Path):
    replace(entry, "let min_area = config::get().bucket.min_area_fullres;",
            "let min_area = 400;")
    replace(entry, "mod plan;", "mod plan;\nmod finals;\nmod boot_time;")
    # The paired P diagnostic is available even after a boot with no serial lead.
    # Keep the ten-ball and preflight paths free of measurement work.
    replace(entry, '        "--probe" => {', '        "--probe" => {\n            boot_time::report();')
    replace(
        entry,
        "            fs::metadata(t.file())?;",
        "            fs::metadata(t.file())?;\n            finals::preflight(t, cfg)?;",
    )
    replace(entry, 'turn={:?} count={}",', 'turn={:?} count={} ten field={} rule={:?}",')
    replace(
        entry,
        "                cfg.grab.grab_turn_count\n",
        "                cfg.grab.grab_turn_count, finals::FIELD, finals::RULE\n",
    )
    replace(
        entry,
        '        "--once-approach" | "--once-race" => {',
        '        "--once-race" => finals::race(t, cfg, start),\n        "--once-approach" => {',
    )
    replace(entry, 'let race = flag == "--once-race";', "let race = false;")


def assemble(out: Path, field: int = 1, rule: str = "Split"):
    decision = DECISION / "bench/Decision.json"
    arm = DECISION / "ten/arm.rs"
    profile = json.loads(decision.read_text())
    for chart in profile["charts"]:
        checked(DECISION / "core/data" / chart["chart"], chart["sha256"])
    chosen = next(r for r in profile["charts"] if r["field"] == field and r["rule"] == rule)
    prepare(out)
    # Sync cleaned hardware I/O layer from workspace akars over the S0 archive extraction.
    app = out / "app"
    for rel in (
        "src/serial.rs",
        "src/camera.rs",
        "src/arm.rs",
        "src/motor.rs",
        "src/motor/status.rs",
        "src/motor/protocol.rs",
        "src/motor/watchdog.rs",
        "tests/uart.rs",
    ):
        shutil.copy2(ROOT / "akars" / rel, app / rel)
    # Exactly the release branch in decision/replay/run.sh. No sweep or simulator.
    core = out / "core"
    for name in ("data", "src"):
        shutil.copytree(DECISION / "core" / name, core / name, dirs_exist_ok=True)
    for name in ("Cargo.toml", "Cargo.lock"):
        shutil.copy2(DECISION / "core" / name, core)
    shutil.copy2(arm, core / "src/arm.rs")
    replace(
        app / "Cargo.toml",
        "[dependencies]",
        '[dependencies]\ntennis_route = { package = "tennis-route-core", path = "../core" }',
    )
    replace(
        app / ".cargo/config.toml",
        "/lib/ld-musl-riscv64v0p7_xthead.so.1",
        "/lib/ld-musl-riscv64-prelim-r09.so.1",
    )
    robot = app / "src/robot"
    replace(app / "Cargo.toml", '[dev-dependencies]\nlibc = "0.2"', 'libc = "0.2"')
    configure_entry(robot / "prelim.rs")
    with (app / "src/motor/status.rs").open("a") as status:
        status.write("\n" + (HERE / "encoder/query.rs").read_text())
    dst = robot / "prelim"
    shutil.copy2(HERE / "finals.rs", dst)
    shutil.copy2(HERE / "hunt.rs", dst)
    shutil.copy2(HERE / "boot_time.rs", dst)
    p = profile["config"]
    tuning = "wait near far pickup bin aim horizon fusion retry slip stage heading delay short map".split()
    tactics = (
        "wall inward corridor away cross rim_fusion rim_offset light_bin next_wait "
        "ball_wait drive_noise turn_noise rim_wait bin_far"
    ).split()
    (dst / "release.rs").write_text(
        f"pub(super) const FIELD: u8 = {field};\npub(super) const RULE: Rule = Rule::{rule};\n"
        f'const CHART: &str = "{chosen["chart"]}";\n'
        f"const RPM: f64 = {float(p['rpm'])};\n"
        "fn install() {\n    tennis_route::tuning::install(tennis_route::tuning::Tuning {\n"
        + "".join(f"        {k}: {float(p[k])},\n" for k in tuning)
        + "    });\n    tennis_route::tactics::install(["
        + ", ".join(str(float(p[k])) for k in tactics)
        + f"]);\n    tennis_route::arcs::configure({p['arc']});\n"
        + f"    tennis_route::coast::reset({p['adapt']});\n}}\n"
    )
    shutil.copy2(HERE / "build.sh", out)
    with (out / "src.sha256").open("w") as fp:
        for base in [app, out / "kalman", core, out / "build.sh"]:
            for path in sorted(base.rglob("*")) if base.is_dir() else [base]:
                if path.is_file():
                    fp.write(
                        hashlib.sha256(path.read_bytes()).hexdigest()
                        + "  "
                        + str(path.relative_to(out))
                        + "\n"
                    )


if __name__ == "__main__":
    assemble(Path(sys.argv[1]), int(sys.argv[2]), sys.argv[3])
