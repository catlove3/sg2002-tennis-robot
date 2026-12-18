"""Record final ball checks in a thread-local buffer, without changing the controller decisions."""

from pathlib import Path
import shutil

from prepare import replace_one, variant


def edit(path, old, new):
    p = Path(path)
    p.write_text(replace_one(p.read_text(), old, new))


def instrument():
    shutil.copytree("shadow", "instrumented")
    replay = "instrumented/replay.cpp"
    edit(
        replay,
        "static bool extract=false;",
        'extern "C" int32_t trace_at(int32_t);\nstatic bool extract=false;',
    )
    edit(replay, "bus_sha256,wheel_sha256", "bus_sha256,wheel_sha256,jaw_trace")
    edit(
        replay,
        r"s<<'\n';",
        """s<<',';
    for(int j=0;int b=trace_at(j);j++)s<<char(b);
    s<<'\\n';""",
    )
    bridge = "instrumented/sim/filtered.rs"
    edit(
        bridge,
        "fn rust_attempt(input: Inputs) -> i32 {",
        """fn trace_at(k: i32) -> i32 {
    tennis_route::control::JAW_TRACE.with(|t| t.borrow().get(k as usize).copied().unwrap_or(0) as i32)
}
#[cfg(not(tape))]
#[no_mangle]
pub extern "C" fn rust_attempt(input: Inputs) -> i32 {
    tennis_route::control::trace_jaw(0);""",
    )
    with Path("observed/src/control.rs").open("a") as f:
        f.write("""
thread_local! {
    pub static JAW_TRACE: std::cell::RefCell<Vec<u8>> = Default::default();
}
pub fn trace_jaw(event: u8) {
    JAW_TRACE.with(|t| if event == 0 { t.borrow_mut().clear() } else { t.borrow_mut().push(event) });
}
""")
    jaw = "observed/src/grasp.rs"
    gate = "observed/src/verified.rs"
    edit(jaw, "use crate::{world::Landmark", "use crate::control::trace_jaw;\nuse crate::{world::Landmark")
    edit(
        jaw,
        "let Some(raw) = raw.filter(|_| matched) else {",
        """let Some(raw) = raw.filter(|_| matched) else {
            trace_jaw(if !still { b'm' } else if frame.detections.points().is_empty() { b'n' }
            else if frame.detections.edge_hint() != 0 { b'e' } else if raw.is_none() { b'a' } else { b'x' });""",
    )
    edit(jaw, "contains(&sigma_m) {", "contains(&sigma_m) {\n            trace_jaw(b's');")
    edit(
        jaw,
        "if inside(raw) && inside(at_stop) {",
        "if inside(raw) && inside(at_stop) {\n            trace_jaw(b'h');",
    )
    edit(
        jaw,
        "|| raw.bearing.abs() > 0.23\n        {",
        """|| raw.bearing.abs() > 0.23
        {
            trace_jaw(if radial || turn { b'r' } else if inside(raw) { b'v' }
                else if inside(at_stop) { b'p' } else { b'd' });""",
    )
    edit(jaw, "let trim = Polar {", "trace_jaw(b't');\n        let trim = Polar {")
    edit(gate, "mod grasp;", "mod grasp;\nuse crate::control::trace_jaw;")
    edit(
        gate,
        "for j in 0..opt.max_frames {",
        """if leg.kind == Kind::Ball { trace_jaw(0); }
        for j in 0..opt.max_frames {""",
    )
    edit(
        gate,
        "if reacquire && tries == 0 && stationary {",
        """if filtered && matches!(action, Decision::Pass) { trace_jaw(b'P'); }
            if reacquire && tries == 0 && stationary {""",
    )
    edit(
        gate,
        "let id = 9000 + leg.stage()",
        """if filtered { trace_jaw(b'T'); }
                    let id = 9000 + leg.stage()""",
    )
    edit(
        gate,
        "self.feed(&gate, leg.stage() as u32)?;",
        """trace_jaw(b'F');
                        self.feed(&gate, leg.stage() as u32)?;""",
    )
    edit(
        gate,
        "if let Some(yaw) = adaptive::feed_turn",
        """trace_jaw(b'Y');
            if let Some(yaw) = adaptive::feed_turn""",
    )
    edit(
        gate,
        "adaptive::check_feed(self.state.pose().predict(mark), 0.096)?;",
        """trace_jaw(b'C');
            adaptive::check_feed(self.state.pose().predict(mark), 0.096)?;""",
    )


variant("observed")
instrument()
variant("bearing", base="prior")
edit(
    "bearing/src/control.rs",
    "let bearing = post.bearing + 1.0 * angle(z.bearing - post.bearing);",
    "let bearing = post.bearing;",
)
variant("steer", old_jaw=True, no_gap=True)
edit("steer/src/verified.rs", "let go = if self.plant.predictive_vision()", "let go = if false")
variant("feed", old_jaw=True, no_gap=True)
Path("studies").write_text("observed trace\nbearing bridge\nsteer filtered\nfeed filtered\n")
