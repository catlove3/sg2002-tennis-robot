//! Signed, forward-only updates of the contest executable, never the agent.
//! A transfer cannot select a path, pass command arguments, or start a trial.
use super::*;
use std::io::{Seek, SeekFrom};
const APP: &str = "/usr/bin/prelim";
const STAGE: &str = "/usr/bin/.prelim.new";
const PUBKEY: &str = ".tls/prelim.pub";
const MAGIC: &[u8; 8] = b"AKARSR09";

fn revision(path: &str) -> Result<u64> {
    let mut f = File::open(path)?;
    let mut head = [0; 20];
    f.read_exact(&mut head)?;
    need(
        &head[..7] == b"\x7fELF\x02\x01\x01" && head[18..] == [243, 0],
        "not RV64 ELF",
    )?;
    f.seek(SeekFrom::End(-16))?;
    let mut tail = [0; 16];
    f.read_exact(&mut tail)?;
    need(&tail[..8] == MAGIC, "unversioned controller")?;
    Ok(u64::from_be_bytes(tail[8..].try_into()?))
}
fn unlink_stage() -> Result<()> {
    match fs::remove_file(STAGE) {
        Ok(()) => Ok(()),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}
fn status() -> Result<String> {
    Ok(format!("prelim {} {}\n", revision(APP)?, sha_file(APP)?))
}
fn install(conn: &mut impl Read, base: &str, n: usize) -> Result<String> {
    let mut sig = [0; 64];
    conn.read_exact(&mut sig)?;
    let start = Instant::now();
    let mut f = OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o700)
        .open(STAGE)?;
    let mut left = n - 64;
    let mut chunk = [0; 8192];
    while left > 0 {
        need(start.elapsed() < DEADLINE, "transfer deadline")?;
        let bytes = left.min(chunk.len());
        conn.read_exact(&mut chunk[..bytes])?;
        f.write_all(&chunk[..bytes])?;
        left -= bytes;
    }
    f.sync_all()?;
    drop(f);
    let digest = sha_file(STAGE)?;
    let key = ring::signature::UnparsedPublicKey::new(&ring::signature::ED25519, fs::read(PUBKEY)?);
    let data = format!("AKARS-PRELIM-1\n{base}\n{digest}\n");
    need(
        key.verify(data.as_bytes(), &sig).is_ok(),
        "invalid release signature",
    )?;
    let new_revision = revision(STAGE)?;
    need(new_revision > revision(APP)?, "old or duplicate release")?;
    let mut cmd = Command::new(STAGE);
    cmd.arg("--check");
    let (rc, text) = observe::bounded(cmd)?;
    need(
        rc == 0 && text.starts_with(b"R09_CONFIG "),
        "incompatible controller",
    )?;
    need(
        sha_file(STAGE)? == digest && sha_file(APP)? == base,
        "changed during validation",
    )?;
    fs::rename(STAGE, APP)?;
    File::open("/usr/bin")?.sync_all()?;
    race::persist()?;
    need(
        sha_file(APP)? == digest && revision(APP)? == new_revision,
        "update readback",
    )?;
    status()
}
pub fn request(conn: &mut impl Read, op: u8, key: &str, n: usize) -> Result<String> {
    if op == b'H' {
        need(n == 0 && key == "0".repeat(64), "status body")?;
        return status();
    }
    need(
        op == b'F' && (4160..=4 * 1024 * 1024 + 64).contains(&n) && sha_file(APP)? == key,
        "update bounds or base",
    )?;
    unlink_stage()?;
    let result = install(conn, key, n);
    if result.is_err() {
        let _ = unlink_stage();
    }
    result
}
