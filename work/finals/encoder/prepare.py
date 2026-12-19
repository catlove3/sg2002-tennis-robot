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
