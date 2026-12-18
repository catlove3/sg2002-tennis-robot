"""Replay two release cores and vary one decision at a time on disposable copies."""

import hashlib
import json
from pathlib import Path
import random
import shutil

from base.generate import HEADER
from policy import write_config
from scenes import draw


def episodes(batch, count):
    rng = random.Random("kalman-decision-20261215-" + str(batch))
    namespace, part = divmod(batch, 1000)
    index = 0
    for group in ("nominal", "rows", "drift", "combined"):
        for field in (1, 2):
            for _ in range(count):
                row = draw(rng, "audit", part, index, field, group, namespace=namespace)
                yield ",".join(map(str, row))
                index += 1


def replace_one(text, old, new):
    assert text.count(old) == 1, old
    return text.replace(old, new)


def variant(name, base="current", *, drive=False, old_jaw=False, no_gap=False, skew=False):
    dst = Path(name) / "src"
    shutil.copytree(Path(base) / "src", dst)

    def edit(file, old, new):
        p = dst / file
        p.write_text(replace_one(p.read_text(), old, new))

    if drive:
        # Select only the driving, realignment and retreat branches. Keep the
        # normal arm schedule, verification, calibration and feedback monitor.
        file = dst / "control.rs"
        text = file.read_text()
        cut = text.index("if i == 0 && s.preopen")
        before = text[:cut]
        assert before.count("self.plant.sprint()") == 14
        file.write_text(before.replace("self.plant.sprint()", "true") + text[cut:])
        edit("control.rs", "s.aim_realign > 0. && self.plant.sprint()", "s.aim_realign > 0.")
        edit("control.rs", "self.plant.sprint() && crate::DROP", "true && crate::DROP")
        edit("control.rs", "let extend_early = look.", "let extend_early = false && look.")
    if old_jaw:
        edit("verified.rs", "let filtered = leg.kind == Kind::Ball && self.plant.predictive_vision();",
             "let filtered = false;")
    if no_gap:
        edit("control.rs", "let bridge = self.plant.predictive_vision()", "let bridge = false")
    if skew:
        edit("grasp.rs", "(obs.wait - frame.before - frame.after).abs() > 1e-6",
             "(obs.wait - frame.before - frame.after).abs() > 0.002")


def prepare():
    decision = json.loads(Path("Decision.json").read_text())
    for chart in decision["charts"]:
        file = Path("replay/src/core/data") / chart["chart"]
        assert hashlib.sha256(file.read_bytes()).hexdigest() == chart["sha256"]
    write_config(Path("config"), decision["config"])
    for label, batches in (("original", [(114, 4), (115, 4)]), ("extra", [(1912116, 64)])):
        rows = [",".join(HEADER)]
        for batch, n in batches:
            rows.extend(episodes(batch, n))
        Path(f"out/input-{label}.csv").write_text("\n".join(rows) + "\n")

    # Keep both plants identical. A real board observes at positive offsets
    # from the wheel snapshot. Move the stationary exposure 10 ms into its
    # existing interval and move the physics clock by exactly the same amount.
    shutil.copytree("replay/src", "shadow")
    # Two extra sensitivity checks. Keep the same seeds, stress, transient
    # optical errors, arm occlusion model and judge. Change only the nominal
    # optics in both the rendered view and the calibration given to the core.
    cases = Path("shadow/cases.hpp")
    key = "in.height=h+eh;in.pitch=pitch+ep;"
    cases.write_text(replace_one(cases.read_text(), key, key + """
    if (const char* rows_text = std::getenv("TEN_FIXED_OPTICS")) {
        int n = std::stoi(rows_text);
        assert(n == 360 || n == 480);
        DYN.forward = DYN.side = DYN.opt_yaw = DYN.fov = 0.;
        in.forward_pos = in.side_pos = in.mount_yaw = 0.;
        in.camera_cx = DYN.cx = 320.;
        in.camera_fx = in.fy = fx;
        in.rows = DYN.rows = n;
        in.cy = DYN.cy = n / 2.;
        in.height = DYN.height = .106;
        in.pitch = DYN.pitch = 0.;
    }"""))
    sim = Path("shadow/sim")
    for file, old, new in (
        ("world.hpp", "key<60000?dynamics.shutter:0.", "key<60000?dynamics.shutter:0.010"),
        ("adapter.hpp", "cmd.tag==6?DYN.shutter:0.", "cmd.tag==6?DYN.shutter:0.010"),
        ("world.hpp", "(moving_shot?dynamics.blur:0)", "(moving_shot && eid<60000?dynamics.blur:0)"),
        # The sprint monitor never waited for home. The serial monitor does.
        # Pass through just the virtual home switch from servo_read(), never
        # its possession/clearance bits. Infer these from measured joints.
        (
            "adapter.hpp",
            "JointReport::infer(r.bin,reply.z[0],reply.z[1]);",
            "JointReport::infer(r.bin,reply.z[0],reply.z[1]) | (discarded & 4);",
        ),
    ):
        p = sim / file
        p.write_text(replace_one(p.read_text(), old, new))
    # The board disables sprint, uses a maximum of 18 checks and one trim.
    # Retain the simulator's mechanical joint feedback and camera calibration.
    bridge = sim / "bridge.rs"
    src = bridge.read_text()
    for old, new in (
        ("fn sprint(&self)->bool{self.sensor>>16>=3}", "fn sprint(&self)->bool{false}"),
        ("max_frames: input.frames.try_into().map_err(|_| Fault::Calibration)?", "max_frames: 18"),
        ("trim_limit: input.trims.try_into().map_err(|_| Fault::Calibration)?", "trim_limit: 1"),
        ("let settling=if cfg.response.start", "let _settling=if cfg.response.start"),
        ("advance_m:0.055,settling,", "advance_m:0.055,settling:Settling::Images,"),
        (
            "self.mount\n            .map(Detections::from_slice(raw.points(), rep.hint as i8)?)",
            "if kind == Kind::Ball { return self.mount.map(raw); }\n"
            "        self.mount.map(Detections::from_slice(raw.points(), rep.hint as i8)?)",
        ),
    ):
        src = replace_one(src, old, new)
    bridge.write_text(src)
    (sim / "quick.rs").write_text(
        replace_one(src, "fn sprint(&self)->bool{false}", "fn sprint(&self)->bool{true}")
    )
    # Synthetic images have no detector scores. Use unit score scaling,
    # retaining the candidate's crop and overlap penalties.
    src = replace_one(
        src,
        "camera.balls(&list[..rep.n as usize], policy)?",
        "camera.scored_balls(&list[..rep.n as usize], policy, &[0.8;10][..rep.n as usize])?",
    )
    src = replace_one(
        src, "impl Backend for Plant {", "impl Backend for Plant {\n" + Path("stride.rs").read_text()
    )
    src = src.replace("ready:usize,", "ready:usize, gap: bool, prev: Option<Reading>,")
    src = src.replace("ready:0,", "ready:0, gap: false, prev: None,")
    src = replace_one(
        src,
        "tennis_route::coast::observe(row);",
        """
        if std::mem::take(&mut self.gap) {
            let base = self.prev.ok_or(Fault::BadFrame)?.latest;
            let scale = self.encoder_config().unwrap().scale;
            let check = |s: Snapshot| {
                let [l,r] = [0,1].map(|i| f64::from(s.raw[i].wrapping_sub(base.raw[i]))*scale[i]);
                if [l,r].iter().any(|d| !(-0.001..tennis_route::control::GAP_METRES).contains(d))
                    || (l-r).abs()>0.010 || s.at_us>=base.at_us+65_000 && l.min(r)<0.0003 {
                    return Err(Fault::InvalidMotion);
                }
                Ok(())
            };
            for &s in self.wheel_history()? { check(s)?; }
            check(row.latest)?;
        }
        self.prev = Some(row);
        tennis_route::coast::observe(row);""",
    )
    (sim / "filtered.rs").write_text(src)

    # Separate counterfactual. Enable only the call to stage_open() at the
    # second waypoint. Keep every stationary, grasp and feedback condition.
    variant("staged")
    staged = Path("staged/src/control.rs")
    staged.write_text(
        replace_one(
            staged.read_text(), "&& !s.no_preopen\n                && self.plant.sprint()", "&& !s.no_preopen"
        )
    )
    variant("jaw", old_jaw=True)
    variant("gap", no_gap=True)
    variant("clock", skew=True)
    variant("prior_drive", base="prior", drive=True)
    variant("current_drive", drive=True)
    variant("hybrid", drive=True, old_jaw=True, no_gap=True)


if __name__ == "__main__":
    prepare()
