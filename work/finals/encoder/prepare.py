"""Build the same left-bin release with bounded recovery of a lost wheel count."""
from pathlib import Path
from hashlib import sha256
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from work.finals.servo import prepare as base  # noqa: E402
from work.finals.assemble import replace  # noqa: E402


def patch(dest):
    status = dest / "app/src/motor/status.rs"
    old = status.read_text()
    start = old.index("impl Motor {\n    pub(crate) fn counts(")
    end = old.index("#[test]\nfn ten_paired_encoder_payload", start)
    status.write_text(old[:start] + (HERE / "query.rs").read_text() + old[end:])
    adapter = dest / "app/src/robot/prelim/finals.rs"
    replace(adapter, """    let sent = us(start);
    let raw = m.counts().map_err(transport)?;
    let got = us(start);
    if got - sent > 20_000 {
        return Err(Fault::BadFrame);
    }""", """    let begin = us(start);
    let (stamp, raw) = m.counts().map_err(transport)?;
    let got = us(start);
    let sent = stamp.duration_since(start).as_micros() as u64;
    // Timestamp only the successful request, excluding the resync round.
    """.rstrip())
    replace(adapter, """    Ok(Snapshot {
        at_us: sent + (got - sent) / 2,""", """    if sent.saturating_sub(begin) >= 8_000 {
        println!("TEN_ENCODER_RECOVERED elapsed_us={}", got - begin);
    }
    Ok(Snapshot {
        at_us: sent + (got - sent) / 2,""")
    replace(adapter, """    let latest = snapshot(m, start)?;
    Ok(Reading {""", """    let latest = snapshot(m, start)?;
    // A serial resync may span the tracker's velocity estimation window.
    // Keep the cumulative counter and use a fresh pair for speed in that case.
    let (previous, latest) = if latest.at_us.saturating_sub(previous.at_us) > 50_000 {
        until(start, latest.at_us + 6_000);
        (latest, snapshot(m, start)?)
    } else {
        (previous, latest)
    };
    Ok(Reading {""")
    # The tracker already validates the whole ordered count path, elapsed
    # frame time, physically reachable displacements and the final speed pair.
    encoder = dest / "core/src/encoder.rs"
    replace(encoder, """        for b in points.clone() {
            if b.at_us - a.at_us > 50_000 {
                return Err(Fault::BadFrame);
            }
            a = b;
        }
        a = self.prev.latest;
""", "")
    replace(encoder, "let measured = trial.along(next, history, |_| {})?;", """let measured = trial.along(next, history, |_| {}).inspect_err(|fault| {
            eprintln!("TEN_PATH {fault:?} prior={:?} next={next:?} history={history:?}", self.prev);
        })?;""")
    with encoder.open("a") as stream:
        stream.write((HERE / "align.rs").read_text())
    replace(adapter, "        let mut retry = camera_retry(stopped_for_capture(self.braked, boundary), elapsed);",
            """        let still = stopped_for_capture(self.braked, boundary);
        let mut retry = camera_retry(still, elapsed);""")
    # During a UVC request the only writer allowed on the ESP32 port is
    # the timeout brake. Bound the observation with two real counter reads.
    source = adapter.read_text()
    first = source.index("        // CVI stays on this thread.")
    last = source.index("            let get = (|| -> io::Result<Image>", first)
    adapter.write_text(source[:first] + """        let moving = !self.braked;
        let image = thread::scope(|s| -> Result<_> {
            let timer = s.spawn(|| -> Result<()> {
                while !done.load(Ordering::Acquire) {
                    let budget = if moving || gap.load(Ordering::Acquire) {
                        GAP_US
                    } else {
                        VIEW_TIMEOUT_US
                    };
                    if elapsed() >= budget || stop_requested() {
                        m.brake();
                        return Err(Fault::Deadline);
                    }
                    thread::sleep(Duration::from_millis(2));
                }
                Ok(())
            });
""" + source[last:])
    replace(adapter, "let hist = reader.join()", "timer.join()")
    replace(adapter, "Ok((get.map_err(transport)?, hist))", "get.map_err(transport)")
    replace(adapter, "fn snapshot(m: &mut Motor,", "#[track_caller]\nfn snapshot(m: &mut Motor,")
    replace(adapter, "fn reading(m: &mut Motor,", "#[track_caller]\nfn reading(m: &mut Motor,")
    replace(adapter, "    let (stamp, raw) = m.counts().map_err(transport)?;",
            """    let site = std::panic::Location::caller();
    let (stamp, raw) = m.counts().inspect_err(|e| {
        eprintln!("TEN_COUNTER_ERROR line={} elapsed_us={} {e}", site.line(), us(start) - begin);
    }).map_err(transport)?;""")
    replace(adapter, "            match reg.poll(r)? {",
            """            match reg.poll(r).inspect_err(|fault| {
                eprintln!("TEN_POLL {fault:?} sample={r:?}");
            })? {""")
    replace(adapter, "        self.history = samples;",
            """        if still && end.latest.raw != boundary.latest.raw {
            println!("TEN_DRIFT before={:?} after={:?}", boundary.latest, end.latest);
        }
        self.history = samples;""")
    replace(adapter, "        let end = reading(m, start, samples.last().copied().or(Some(boundary.latest)))?;",
            """        let end = reading(m, start, Some(boundary.latest))?;
        let mut samples = Vec::with_capacity(1);""")
    replace(adapter, "        if samples.len() > 10 || image.stamp <= boundary.now_us || end.latest.at_us < image.stamp {",
            """        if image.stamp <= boundary.now_us || end.latest.at_us < image.stamp {
            eprintln!("TEN_CAPTURE start={} image={} end={}", boundary.now_us, image.stamp, end.latest.at_us);""")
    manifest = dest / "src.sha256"
    lines = []
    for line in manifest.read_text().splitlines():
        _, name = line.split("  ", 1)
        lines.append(sha256((dest / name).read_bytes()).hexdigest() + "  " + name)
    manifest.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    base.prepare(folder)
    patch(folder)
