//! Test-only RISC-V client. The release build contains no guest credentials or loopback mode.
use super::*;
use rustls::{ClientConfig, ClientConnection};
fn ask(op: u8, key: &str, bytes: &[u8]) -> Result<String> {
    let mut roots = RootCertStore::empty();
    roots.add(CertificateDer::from(fs::read(".tls/ca.der")?))?;
    let cert = CertificateDer::from(fs::read(".tls/test.der")?);
    let private = PrivatePkcs8KeyDer::from(fs::read(".tls/test.key")?);
    let conf = ClientConfig::builder_with_protocol_versions(&[&rustls::version::TLS13])
        .with_root_certificates(roots)
        .with_client_auth_cert(vec![cert], private.into())?;
    let conn = ClientConnection::new(Arc::new(conf), "aka-debug.local".try_into()?)?;
    let stream = TcpStream::connect("127.0.0.1:9443")?;
    let mut tls = StreamOwned::new(conn, stream);
    let mut frame = b"AKW1".to_vec();
    frame.push(op);
    frame.extend_from_slice(&(bytes.len() as u32).to_be_bytes());
    frame.extend_from_slice(key.as_bytes());
    frame.extend_from_slice(bytes);
    tls.write_all(&frame)?;
    tls.flush()?;
    let mut n = [0u8; 4];
    tls.read_exact(&mut n)?;
    let mut data = vec![0u8; (u32::from_be_bytes(n) as usize).min(35000)];
    tls.read_exact(&mut data)?;
    let response = String::from_utf8(data)?;
    need(response.starts_with("OK\n"), "server rejected")?;
    Ok(response[3..].to_owned())
}
pub fn probe() -> Result<()> {
    env::set_current_dir(BOX)?;
    let blank = "0".repeat(64);
    let old = slots::selected()?;
    let response = ask(b'S', &blank, b"")?;
    need(response.contains(&old), "unexpected pair")?;
    println!("GUEST_TLS_OK");
    need(
        ask(b'Q', &blank, b"").is_err() && ask(b'Q', &old, b"x").is_err(),
        "invalid chart request accepted",
    )?;
    let charts = ask(b'Q', &old, b"")?;
    need(
        charts.ends_with("ROUTE120_OK profiles=3 charts=24 backend=shadow\n"),
        "chart self-check",
    )?;
    println!("GUEST_ROUTES_OK");
    need(
        response.contains("\nobserver=22\n"),
        "not the observation build",
    )?;
    // The virt guest has no physical camera. Verify both bounds and the
    // actual fixed observer's missing-device path through the paired link.
    for data in [&[8, 12][..], &[0, 0], &[0, 33], &[1], &[1, 4, 5]] {
        need(
            ask(b'B', &old, data).is_err(),
            "invalid measurement accepted",
        )?;
    }
    let sample = ask(b'B', &old, &[0, 4])?;
    need(
        sample.starts_with("observer_exit=3\n")
            && sample.contains("V18_TIME begin ")
            && sample.contains("V18_TIME done ")
            && !sample.contains("SHAPE22"),
        "missing camera not detected",
    )?;
    need(ask(b'L', &blank, b"")? == sample, "lost diagnostic")?;
    println!("GUEST_OBSERVER_OK");
    let before = ask(b'G', &blank, b"")?;
    let conf = before.splitn(3, '\n').nth(2).ok_or("no config")?;
    let mut update = String::new();
    for line in conf.lines() {
        if line.starts_with("grab_confirm_ms ") {
            update.push_str("grab_confirm_ms = 181");
        } else {
            update.push_str(line);
        }
        update.push('\n');
    }
    need(update != conf, "no change")?;
    let answer = ask(b'P', &old, update.as_bytes())?;
    let new = slots::selected()?;
    need(answer.contains(&new) && new != old, "tune")?;
    println!("GUEST_EDIT_OK");
    need(ask(b'G', &blank, b"")?.ends_with(&update), "reread")?;
    need(ask(b'P', &new, conf.as_bytes())?.contains(&old), "restore")?;
    need(ask(b'G', &blank, b"")? == before, "final mismatch")?;
    println!("GUEST_RESTORE_OK");
    Ok(())
}
