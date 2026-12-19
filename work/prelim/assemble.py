"""Create a local, isolated source tree for the pilot and its maintenance service."""

import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
B08 = ROOT / "work/B08/acceptance"
R07 = ROOT / "work/A11/A11_1214_R07"
KALMAN = ROOT / "work/B07/kalman"


def replace(file, old, new):
    txt = file.read_text()
    if txt.count(old) != 1:
        raise ValueError(f"{file}: expected exactly one {old!r}")
    file.write_text(txt.replace(old, new))


def prepare(out):
    out.mkdir(mode=0o700, exist_ok=False)
    archive = ROOT / "archives/2026-12-13-0116/source.tar"
    if (
        hashlib.sha256(archive.read_bytes()).hexdigest()
        != "a0aa35df70ed754c67b7d6ee49c19283865b43233e9589ead6c6fc13661135f1"
    ):
        raise ValueError("S0 has changed")
    with tarfile.open(archive) as tar:
        tar.extractall(out, [m for m in tar if m.name.startswith("akars/")], filter="data")
    for d in [".cargo", "scripts"]:
        shutil.copytree(ROOT / "akars" / d, out / "akars" / d)
    app = out / "app"
    subprocess.run(["bash", B08 / "integrate.sh", out / "akars", app], check=True)
    # Ship only the fused scalar variant on the original kernel. See A01 R24.
    replace(app / "build.rs", "-march=rv64gc_xtheadvector", "-march=rv64gc")
    replace(app / "Cargo.toml", "[dependencies]", '[dependencies]\ncourt-predict = { path = "../kalman" }')
    replace(app / "Cargo.toml", 'lto = "thin"', 'lto = "thin"\nstrip = true\noverflow-checks = true')
    with (app / "src/bucket.rs").open("a") as dest:
        dest.write("\n" + (HERE / "grid.rs").read_text())
    shutil.copy2(ROOT / "akars/src/bucket/components.rs", app / "src/bucket/components.rs")
    with (app / "src/robot.rs").open("a") as dest:
        dest.write("\npub mod prelim;\n")
    for name in ("prelim.rs", "plan.rs", "tests.rs", "settings.rs"):
        dst = app / "src/robot"
        if name != "prelim.rs":
            dst = dst / "prelim"
            dst.mkdir(exist_ok=True)
        shutil.copy2(HERE / "src" / name, dst)
    shutil.copy2(HERE / "params.toml", app)
    (app / "src/bin").mkdir(exist_ok=True)
    shutil.copy2(HERE / "main.rs", app / "src/bin/prelim.rs")
    # Retain the exact Kalman implementation and the upstream geometry it uses.
    import tomllib

    core = KALMAN / tomllib.loads((KALMAN / "Cargo.toml").read_text())["dependencies"]["tennis_route"]["path"]
    for src, name, modules in [(KALMAN, "kalman", ["wheels", "field"]), (core, "core", ["geom", "encoder"])]:
        dst = out / name
        (dst / "src").mkdir(parents=True)
        for module in modules:
            shutil.copy2(src / "src" / f"{module}.rs", dst / "src")
        shutil.copy2(src / "Cargo.toml", dst)
    # Keep only the modules exercised by this task. Do not include any
    # ten-ball trajectory tables, offline course logic or simulation fixtures.
    old = (core / "src/lib.rs").read_text()
    fault = old[old.index("#[derive(Copy, Clone, Debug, PartialEq, Eq)]\npub enum Fault") :]
    (out / "core/src/lib.rs").write_text(
        "pub mod geom;\npub mod encoder;\n" + fault[: fault.index("\n}") + 2] + "\n"
    )
    (out / "kalman/src/lib.rs").write_text("""pub use tennis_route::{encoder, geom, Fault};
pub mod field;
pub mod wheels;
pub use field::Chassis;
pub use wheels::Dynamics;
""")
    cargo = out / "kalman/Cargo.toml"
    replace(cargo, str(core.relative_to(KALMAN)), "../core")
    # Keep the measured timing split for raw heads as well as the stock decoder.
    infer = app / "src/b08_infer.rs"
    replace(
        infer,
        "        grid: Option<&mut [u8]>,",
        "        grid: Option<&mut [u8]>,\n        timing: &mut super::InferTiming,",
    )
    replace(
        infer,
        "        use crate::b08",
        "        let begin = std::time::Instant::now();\n        use crate::b08",
    )
    replace(
        infer,
        "        let rc = unsafe",
        """        timing.preprocess_us = begin.elapsed().as_micros() as i64;
        let start = std::time::Instant::now();
        let rc = unsafe""",
    )
    replace(
        infer,
        "        let output = unsafe",
        """        timing.forward_us = start.elapsed().as_micros() as i64;
        let post = std::time::Instant::now();
        let output = unsafe""",
    )
    replace(infer, "        Ok(boxes[..n]", "        let found = boxes[..n]")
    replace(
        infer,
        "            .collect())",
        """            .collect();
        timing.postprocess_us = post.elapsed().as_micros() as i64;
        Ok(found)""",
    )
    replace(
        app / "examples/b08_frame.rs", "cfg, Some(&mut grid)", "cfg, Some(&mut grid), &mut Default::default()"
    )
    wifi = out / "wifi"
    for name in ["Cargo.toml", "Cargo.lock", "src/main.rs", "src/guest.rs", "src/observe.rs", "src/slots.rs"]:
        (wifi / name).parent.mkdir(exist_ok=True)
        shutil.copy2(R07 / name, wifi / name)
    shutil.copy2(HERE / "race.rs", wifi / "src")
    shutil.copy2(HERE / "update.rs", wifi / "src")
    service = wifi / "src/main.rs"
    replace(service, "//! Small paired maintenance service. No shell, arbitrary paths, boot changes,\n//! firmware operations, or remote execution of uploaded code.", "//! Paired robot service with signed controller updates and fixed trial commands.")
    replace(service, "debug=manual autorun=off", "debug=direct autorun=configurable")
    replace(service, "manual TLS1.3", "direct TLS1.3")
    replace(service, "mod observe;", "mod observe;\nmod race;\nmod update;")
    replace(
        service,
        "let listener = TcpListener::bind(endpoint).map_err",
        "let listener = race::wait_for_ap(endpoint, || TcpListener::bind(endpoint), std::thread::sleep).map_err",
    )
    replace(
        service,
        "    let blank = key.",
        """    if !test && matches!(action, b'H' | b'F') {
        return update::request(conn, action, key, size);
    }
    if !test && matches!(action, b'I' | b'T' | b'O' | b'U' | b'D' | b'J' | b'K') {
        return race::request(conn, action, key, size);
    }
    let blank = key.""",
    )
    replace(
        service,
        '        [s] if s == "--serve" => false,',
        """        [s] if s == "--boot" => return race::boot(),
        [s] if s == "--serve" => false,""",
    )
    replace(wifi / "src/observe.rs", "fn bounded(", "pub(super) fn bounded(")
    replace(
        wifi / "src/guest.rs",
        '    println!("GUEST_TLS_OK");',
        '    println!("GUEST_TLS_OK");\n' + (HERE / "guest.inc").read_text(),
    )
    shutil.copy2(HERE / "build.sh", out)
    # Hash the transformed tree separately from the intermediate S0 copy.
    with (out / "src.sha256").open("w") as fp:
        for path in sorted(out.rglob("*")):
            if path.is_file() and path.name != "src.sha256" and path.relative_to(out).parts[0] != "akars":
                fp.write(
                    hashlib.sha256(path.read_bytes()).hexdigest() + "  " + str(path.relative_to(out)) + "\n"
                )


if __name__ == "__main__":
    prepare(Path(sys.argv[1]))
