//! Single active pair, never a local archive. Interrupted installs leave the
//! previous selection intact until read-back and the final atomic switch.
use super::*;
const HEAD: usize = 112;
const MAX: usize = 8 * 1024 * 1024;
const PART: &str = ".incoming";
const NEXT: &str = ".selected-new";

pub fn key_ok(k: &str) -> bool {
    k.len() == 64
        && k.bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
}
pub(super) fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}
pub fn sha_file(name: &str) -> Result<String> {
    let mut h = Context::new(&SHA256);
    let mut f = File::open(name)?;
    let mut buf = [0u8; 8192];
    loop {
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        h.update(&buf[..n]);
    }
    Ok(hex(h.finish().as_ref()))
}
fn read_key(path: &str) -> Result<String> {
    let s = fs::read_to_string(path)?;
    need(key_ok(&s), "invalid local digest")?;
    Ok(s)
}
pub fn source() -> Result<String> {
    read_key("source.sha256")
}
pub fn selected() -> Result<String> {
    read_key("selected")
}
fn slot(k: &str) -> PathBuf {
    PathBuf::from(format!("pair-{k}"))
}
pub fn versions() -> Result<Vec<String>> {
    let mut keys = Vec::new();
    for entry in fs::read_dir(".")? {
        let name = entry?.file_name();
        if let Some(k) = name.to_str().and_then(|x| x.strip_prefix("pair-")) {
            need(key_ok(k), "unrecognized slot")?;
            keys.push(k.to_owned());
        }
    }
    Ok(keys)
}
fn clear(dir: &Path) -> Result<()> {
    let meta = match fs::symlink_metadata(dir) {
        Ok(m) => m,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(()),
        Err(e) => return Err(e.into()),
    };
    need(meta.is_dir(), "unexpected slot type")?;
    for name in ["header.bin", "akars", "akars.toml"] {
        match fs::remove_file(dir.join(name)) {
            Ok(()) => (),
            Err(e) if e.kind() == io::ErrorKind::NotFound => (),
            Err(e) => return Err(e.into()),
        }
    }
    fs::remove_dir(dir)?;
    Ok(())
}
fn sync_dir() -> Result<()> {
    File::open(".")?.sync_all()?;
    Ok(())
}
pub fn check(k: &str, test: bool) -> Result<()> {
    need(key_ok(k), "digest")?;
    let path = slot(k);
    let mut all = Context::new(&SHA256);
    let h = fs::read(path.join("header.bin"))?;
    let (app, cfg) = header(&h)?;
    all.update(&h);
    for (name, size, hash) in [("akars", app, &h[48..80]), ("akars.toml", cfg, &h[80..])] {
        let file = path.join(name);
        let meta = fs::symlink_metadata(&file)?;
        need(
            meta.is_file()
                && meta.len() == size as u64
                && meta.permissions().mode() & 0o777 == 0o600,
            "invalid stored file",
        )?;
        let mut f = File::open(&file)?;
        let mut inner = Context::new(&SHA256);
        let mut buf = [0u8; 8192];
        loop {
            let n = f.read(&mut buf)?;
            if n == 0 {
                break;
            }
            inner.update(&buf[..n]);
            all.update(&buf[..n]);
        }
        need(inner.finish().as_ref() == hash, "member digest")?;
    }
    need(hex(all.finish().as_ref()) == k, "bad readback")?;
    // Same validator for the real board and C906 guest. The CLI can only
    // check a digest in the fixed local inbox, never launch its contents.
    if !test {
        let ok = Command::new("/usr/bin/p2pair")
            .arg("check")
            .arg(k)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()?
            .success();
        need(ok, "ELF, calibration or source rejected")?;
    }
    Ok(())
}
pub fn recover(test: bool) -> Result<()> {
    let k = selected()?;
    check(&k, test)?;
    clear(Path::new(PART))?;
    for old in versions()? {
        if old != k {
            clear(&slot(&old))?;
        }
    }
    match fs::remove_file(NEXT) {
        Ok(()) => (),
        Err(e) if e.kind() == io::ErrorKind::NotFound => (),
        Err(e) => return Err(e.into()),
    }
    sync_dir()
}
fn header(data: &[u8]) -> Result<(usize, usize)> {
    need(
        data.len() == HEAD && &data[..8] == b"P2PAIR1\n",
        "pair header",
    )?;
    let a = u32::from_le_bytes(data[8..12].try_into()?) as usize;
    let c = u32::from_le_bytes(data[12..16].try_into()?) as usize;
    need(
        (4096..=MAX).contains(&a) && (512..=32768).contains(&c),
        "member bounds",
    )?;
    need(hex(&data[16..48]) == source()?, "wrong robot")?;
    Ok((a, c))
}
fn new_file(p: impl AsRef<Path>) -> io::Result<File> {
    OpenOptions::new()
        .create_new(true)
        .write(true)
        .mode(0o600)
        .open(p)
}
pub fn deploy(r: &mut impl Read, k: &str, n: usize, test: bool, inherit: bool) -> Result<()> {
    need(
        key_ok(k) && (HEAD + 4608..=HEAD + MAX + 32768).contains(&n),
        "bad request",
    )?;
    let mut h = [0u8; HEAD];
    r.read_exact(&mut h)?;
    let (app, cfg) = header(&h)?;
    need(n == HEAD + app + cfg, "incorrect body length")?;
    let old = selected()?;
    need(k != old, "already installed")?;
    recover(test)?;
    let start = Instant::now();
    let dir = Path::new(PART);
    fs::DirBuilder::new().mode(0o700).create(dir)?;
    let result = (|| -> Result<()> {
        let mut all = Context::new(&SHA256);
        let mut f = new_file(dir.join("header.bin"))?;
        f.write_all(&h)?;
        f.sync_all()?;
        drop(f);
        all.update(&h);
        for (name, mut bytes) in [("akars", app), ("akars.toml", cfg)] {
            if inherit && name == "akars" {
                let old_app = slot(&old).join(name);
                let linked = fs::hard_link(&old_app, dir.join(name)).is_ok();
                let mut f = if linked {
                    None
                } else {
                    Some(new_file(dir.join(name))?)
                };
                let mut file = File::open(old_app)?;
                let mut buf = [0u8; 8192];
                while bytes > 0 {
                    let n = bytes.min(buf.len());
                    file.read_exact(&mut buf[..n])?;
                    all.update(&buf[..n]);
                    if let Some(ref mut dst) = f {
                        dst.write_all(&buf[..n])?;
                    }
                    bytes -= n;
                }
                if let Some(dst) = f {
                    dst.sync_all()?;
                }
                continue;
            }
            let mut f = new_file(dir.join(name))?;
            let mut buf = [0u8; 8192];
            while bytes > 0 {
                need(start.elapsed() < DEADLINE, "timeout")?;
                let count = bytes.min(buf.len());
                r.read_exact(&mut buf[..count])?;
                f.write_all(&buf[..count])?;
                all.update(&buf[..count]);
                bytes -= count;
            }
            f.sync_all()?;
        }
        need(hex(all.finish().as_ref()) == k, "transfer digest mismatch")?;
        File::open(dir)?.sync_all()?;
        fs::rename(dir, slot(k))?;
        sync_dir()?;
        check(k, test)?;
        let mut next = new_file(NEXT)?;
        next.write_all(k.as_bytes())?;
        next.sync_all()?;
        drop(next);
        fs::rename(NEXT, "selected")?;
        sync_dir()?;
        need(selected()? == k, "selection readback")?;
        clear(&slot(&old))?;
        sync_dir()?;
        Ok(())
    })();
    if result.is_err() {
        // Only collect files after confirming that the active pair is intact.
        let _ = recover(test);
    }
    result
}

pub fn config() -> Result<String> {
    let k = selected()?;
    let path = slot(&k);
    let head = fs::read(path.join("header.bin"))?;
    let (_, n) = header(&head)?;
    let config = fs::read_to_string(path.join("akars.toml"))?;
    need(
        config.len() == n
            && ring::digest::digest(&SHA256, config.as_bytes()).as_ref() == &head[80..],
        "config readback",
    )?;
    Ok(format!("{k}\n{}\n{config}", hex(&head[48..80])))
}
// A parameter edit transfers only a small TOML. Bind it to the exact version
// the PC just read so a stale edit cannot overwrite another test.
pub fn tune(r: &mut impl Read, old: &str, size: usize, test: bool) -> Result<String> {
    need(
        (512..=32768).contains(&size) && selected()? == old,
        "stale or invalid edit",
    )?;
    let mut cfg = vec![0u8; size];
    r.read_exact(&mut cfg)?;
    let mut head = fs::read(slot(old).join("header.bin"))?;
    let (app, _) = header(&head)?;
    head[12..16].copy_from_slice(&(size as u32).to_le_bytes());
    head[80..].copy_from_slice(ring::digest::digest(&SHA256, &cfg).as_ref());
    let mut all = Context::new(&SHA256);
    all.update(&head);
    let mut file = File::open(slot(old).join("akars"))?;
    let mut buf = [0u8; 8192];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        all.update(&buf[..n]);
    }
    all.update(&cfg);
    let k = hex(all.finish().as_ref());
    let mut input = head.as_slice().chain(cfg.as_slice());
    deploy(&mut input, &k, HEAD + app + size, test, true)?;
    Ok(k)
}
