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
    let state = ask(b'I', &blank, b"")?;
    let (head, params) = state.split_once('\n').ok_or("status")?;
    let h = head.split_whitespace().nth(1).ok_or("hash")?;
    need(head.starts_with("R09 ") && head.ends_with(" 1 auto"), "boot count")?;
    need(ask(b'K',h,b"junk").is_err(), "invalid mode")?;
    need(ask(b'K',h,b"manual")?=="boot=manual\n", "set manual")?;
    need(Command::new("/usr/bin/p2wifi").arg("--boot").status()?.success(), "standby boot")?;
    need(ask(b'I', &blank, b"")? == state.replacen(" 1 auto\n"," 1 manual\n",1), "standby changed count")?;
    need(ask(b'K',h,b"auto")?=="boot=auto\n", "set auto")?;
    need(ask(b'I', &blank, b"")? == state, "mode restore")?;
    println!("GUEST_MODE_OK");
    {
        use ring::signature::{Ed25519KeyPair, KeyPair};
        let signing=Ed25519KeyPair::from_seed_unchecked(&fs::read(".tls/test-signing-seed")?).map_err(|_| "signing seed")?;
        need(fs::read(".tls/prelim.pub")? == signing.public_key().as_ref(), "test public key")?;
        let old_info = ask(b'H', &blank, b"")?;
        let base = sha_file("/usr/bin/prelim")?;
        let ver=old_info.split_whitespace().nth(1).ok_or("version")?.parse::<u64>()?;
        need(old_info==format!("prelim {ver} {base}\n"), "app status")?;
        let mut image=fs::read("/usr/bin/prelim")?;
        let end=image.len();
        image[end-8..].copy_from_slice(&(ver+1).to_be_bytes());
        let seal=|key:&str,bytes:&[u8]| {
            let hash=slots::hex(ring::digest::digest(&SHA256, bytes).as_ref());
            let mut packet=signing.sign(format!("AKARS-PRELIM-1\n{key}\n{hash}\n").as_bytes()).as_ref().to_vec();
            packet.extend_from_slice(bytes);
            (hash,packet)
        };
        let (new_hash,packet)=seal(&base,&image);
        let mut invalid=packet[..64+4096].to_vec();
        need(ask(b'F',&base,&invalid).is_err(),"bad signature accepted")?;
        need(ask(b'H',&blank,b"")?==old_info,"invalid release changed version")?;
        need(ask(b'F',&base,&packet)?==format!("prelim {} {new_hash}\n",ver+1),"signed install")?;
        invalid[..20].copy_from_slice(&image[..20]);
        invalid[4080..4088].copy_from_slice(b"AKARSR09");
        invalid[4088..4096].copy_from_slice(&ver.to_be_bytes());
        let (_,older)=seal(&new_hash,&invalid[..4096]);
        need(ask(b'F',&new_hash,&older).is_err(),"downgrade accepted")?;
        need(sha_file("/usr/bin/prelim")?==new_hash && ask(b'I', &blank, b"")?==state,"release state")?;
        println!("GUEST_UPDATE_OK");
    }
    let update = format!("{params}\n# guest tuning test\n");
    need(update != params, "test change missing")?;
    need(ask(b'T', h, b"this is definitely not a valid R09 config").is_err(), "bad config accepted")?;
    ask(b'T', h, update.as_bytes())?;
    let new_state = ask(b'I', &blank, b"")?;
    need(new_state.ends_with(&update), "R09 changed parameters")?;
    let new_key = new_state.split_whitespace().nth(1).ok_or("hash")?;
    need(ask(b'D', h, b"race 1").is_err(), "stale request accepted")?;
    ask(b'T', new_key, params.as_bytes())?;
    need(ask(b'I', &blank, b"")? == state, "R09 did not restore")?;
    for model in [0,2,4] {
        let changed=params.replace("model = 7", &format!("model = {model}"));
        need(changed != params,"expected initial model 7")?;
        ask(b'T', h, changed.as_bytes())?;
        let response = ask(b'I', &blank, b"")?;
        need(response.ends_with(&changed), "model not changed")?;
        let changed_key = response.split_whitespace().nth(1).ok_or("hash")?;
        ask(b'T', changed_key, params.as_bytes())?;
    }
    need(ask(b'I', &blank, b"")? == state, "model not restored")?;
    let diag=ask(b'O', h, b"")?;
    need(diag.contains("exit=1") && diag.contains("R09_ERROR missing /dev/cvi-tpu0"),
         "expected clean missing-TPU diagnostic")?;
    println!("GUEST_MODELS_OK");
    need(ask(b'N',h,b"race guest-0001").is_err(),"legacy request accepted")?;
    need(ask(b'D',h,b"unknown 1").is_err(),"bad command accepted")?;
    println!("GUEST_PRELIM_OK");
    for (i,mode) in [(1,"approach"), (2,"race")] {
        let request = format!("{mode} {i}");
        let id=format!("debug-{:08}",i+1);
        let reply=ask(b'D',h,request.as_bytes())?;
        need(reply==format!("finished={id} ok=0\n"),"missing direct completion")?;
        let report=ask(b'J',h,&0u32.to_be_bytes())?;
        need(report.contains(&format!("TRIAL {mode} {id} ")) && report.contains("EXIT ")
             && report.contains("R09_ERROR missing /dev/cvi-tpu0") && !report.contains("[dbg][motor]"),"direct failure")?;
        need(ask(b'D',h,request.as_bytes()).is_err(),"duplicate direct request")?;
        need(ask(b'J',h,&0u32.to_be_bytes())?==report,"duplicate replaced log")?;
    }
    println!("GUEST_DIRECT_OK");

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
