//! Paired robot service with signed controller updates and fixed trial commands.
use ring::digest::{Context, SHA256};
use rustls::{
    pki_types::{CertificateDer, PrivatePkcs8KeyDer},
    server::WebPkiClientVerifier,
    RootCertStore, ServerConfig, ServerConnection, StreamOwned,
};
use std::{
    env,
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    net::{TcpListener, TcpStream},
    os::unix::fs::{DirBuilderExt, OpenOptionsExt, PermissionsExt},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::Arc,
    time::{Duration, Instant},
};

#[cfg(feature = "guest-test")]
mod guest;
mod observe;
mod race;
mod update;
mod slots;
use slots::{check, key_ok, sha_file};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const VERSION: &str = "P2WIFI/1";
const BOX: &str = "/root/phase2-inbox";
const ADDRESS: &str = "192.168.50.1:9443";
const CLIENT: &str = "192.168.50.2";
const MODEL: &str = "../yolov8n_tennis_v4.cvimodel";
const VISION: &str = "/usr/bin/vision18";
const LIMIT: usize = 34816;
const DEADLINE: Duration = Duration::from_secs(120);

fn need(condition: bool, message: &'static str) -> Result<()> {
    if !condition {
        return Err(message.into());
    }
    Ok(())
}
fn secure_config() -> Result<Arc<ServerConfig>> {
    let mut roots = RootCertStore::empty();
    roots.add(CertificateDer::from(fs::read(".tls/ca.der")?))?;
    let verifier = WebPkiClientVerifier::builder(Arc::new(roots)).build()?;
    let cert = CertificateDer::from(fs::read(".tls/board.der")?);
    let key = PrivatePkcs8KeyDer::from(fs::read(".tls/board.key")?);
    let mut server = ServerConfig::builder_with_protocol_versions(&[&rustls::version::TLS13])
        .with_client_cert_verifier(verifier)
        .with_single_cert(vec![cert], key.into())?;
    server.send_tls13_tickets = 0;
    server.max_early_data_size = 0;
    Ok(Arc::new(server))
}

fn diagnostic() -> Result<String> {
    // A single fixed, read-only acquisition. No user-controlled command or args.
    let mut child = Command::new(VISION)
        .arg("--serial")
        .stdin(Stdio::null())
        .stderr(Stdio::null())
        .stdout(Stdio::piped())
        .spawn()?;
    let started = Instant::now();
    let result = loop {
        if let Some(done) = child.try_wait()? {
            break done;
        }
        if started.elapsed().as_secs() > 25 {
            let _ = child.kill();
            let _ = child.wait();
            return Err("vision timed out".into());
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    let mut text = String::new();
    child
        .stdout
        .take()
        .ok_or("no vision report")?
        .take(8192)
        .read_to_string(&mut text)?;
    let mut report = format!("vision_exit={}\n", result.code().unwrap_or(-1));
    for line in text.lines().filter(|s| s.starts_with("V18_")) {
        report.push_str(line);
        report.push('\n');
    }
    Ok(report)
}
fn serve_one(conn: &mut impl Read, test: bool, last: &mut String) -> Result<String> {
    let mut frame = [0u8; 73];
    conn.read_exact(&mut frame)?;
    need(&frame[..4] == b"AKW1", "version")?;
    let action = frame[4];
    let size = u32::from_be_bytes(frame[5..9].try_into()?) as usize;
    let key = std::str::from_utf8(&frame[9..])?;
    need(key_ok(key), "digest")?;
    if !test && matches!(action, b'H' | b'F') {
        return update::request(conn, action, key, size);
    }
    if !test && matches!(action, b'I' | b'T' | b'O' | b'U' | b'D' | b'J' | b'K') {
        return race::request(conn, action, key, size);
    }
    let blank = key.as_bytes().iter().all(|n| *n == b'0');
    need(
        blank == matches!(action, b'S' | b'M' | b'V' | b'L' | b'G'),
        "key not allowed",
    )?;
    need(size == 0 || matches!(action, b'W' | b'P' | b'B'), "size")?;
    let text = match action {
        b'S' => format!("{VERSION} debug=direct autorun=configurable\nselected={}\nversions={}\ncalibration={}\ncamera={}\nobserver=22\nroutes=shadow120\n",
            slots::selected()?, slots::versions()?.join(","),slots::source()?,
            Path::new("/dev/cvi-usb-camera0").exists()),
        b'M' => format!("model_sha256={}\n",sha_file(MODEL)?),
        b'Q' if !test => {
            need(key == slots::selected()?, "unexpected selection")?;
            observe::routes()?
        },
        b'V' if !test => { *last = diagnostic()?; last.clone() },
        b'B' if !test => {
            need(size==2 && key==slots::selected()?, "invalid observation")?;
            let mut request=[0;2];
            conn.read_exact(&mut request)?;
            let response=observe::collect(request)?;
            *last=response.clone();
            response
        },
        b'L' => last.clone(),
        b'G' => slots::config()?,
        b'P' => {let new=slots::tune(conn,key,size,test)?;format!("installed={new}\n")},
        b'W' => {
            let mut previous=[0u8;64];
            conn.read_exact(&mut previous)?;
            need(previous==slots::selected()?.as_bytes(),"stale installation")?;
            slots::deploy(conn,key,size.checked_sub(64).ok_or("bad size")?,test,false)?;
            format!("installed={key}\n")
        },
        b'C' => {check(key,test)?; format!("checked={key}\n")},
        _ => return Err("unsupported operation".into()),
    };
    need(text.len() < LIMIT, "oversized report")?;
    Ok(text)
}
fn handle(
    mut tcp: TcpStream,
    config: Arc<ServerConfig>,
    test: bool,
    last: &mut String,
) -> Result<()> {
    tcp.set_read_timeout(Some(Duration::from_secs(8)))?;
    tcp.set_write_timeout(Some(Duration::from_secs(8)))?;
    let start = Instant::now();
    let mut tls = ServerConnection::new(config)?;
    while tls.is_handshaking() {
        need(
            start.elapsed() < Duration::from_secs(15),
            "handshake timeout",
        )?;
        tls.complete_io(&mut tcp)?;
    }
    need(tls.peer_certificates().is_some(), "unpaired")?;
    let mut stream = StreamOwned::new(tls, tcp);
    let answer = match serve_one(&mut stream, test, last) {
        Ok(s) => format!("OK\n{s}"),
        Err(err) => {
            eprintln!("P2_WIFI_REQUEST_REJECTED {err}");
            let tag = if let Some(e) = err.downcast_ref::<io::Error>() {
                format!("io={}", e.raw_os_error().unwrap_or(-1))
            } else {
                "validation".to_string()
            };
            format!("ERROR\n{tag}\n")
        }
    };
    stream.write_all(&(answer.len() as u32).to_be_bytes())?;
    stream.write_all(answer.as_bytes())?;
    stream.conn.send_close_notify();
    stream.flush()?;
    Ok(())
}
fn run() -> Result<()> {
    let args = env::args().skip(1).collect::<Vec<_>>();
    let test = match args.as_slice() {
        [s] if s == "--version" => {
            println!("{VERSION} direct TLS1.3");
            return Ok(());
        }
        #[cfg(feature = "guest-test")]
        [s] if s == "--loopback" => true,
        #[cfg(feature = "guest-test")]
        [s] if s == "--guest-client" => return guest::probe(),
        [s] if s == "--boot" => return race::boot(),
        [s] if s == "--serve" => false,
        _ => return Err("p2wifi --serve | --version".into()),
    };
    if !test {
        env::set_current_dir(BOX)?;
        // Starry uses the timer at boot. Mix in unpredictable per-card material
        // from the PC before generating TLS session secrets.
        let seed = fs::read(".tls/entropy")?;
        need(seed.len() == 64, "seed missing")?;
        OpenOptions::new()
            .write(true)
            .open("/dev/urandom")?
            .write_all(&seed)?;
    }
    if !test {
        println!("P2_WIFI_CHECK");
    }
    slots::recover(test)?;
    if !test {
        println!("P2_WIFI_CHECK_OK");
    }
    let config = secure_config()?;
    let mut last = "no vision sample\n".to_owned();
    let endpoint = if test {
        "127.0.0.1:0"
    } else if cfg!(feature = "guest-test") {
        "127.0.0.1:9443"
    } else {
        ADDRESS
    };
    let listener = race::wait_for_ap(endpoint, || TcpListener::bind(endpoint), std::thread::sleep).map_err(|e| format!("bind {endpoint}: {e}"))?;
    println!("P2_WIFI_READY {}", listener.local_addr()?);
    io::stdout().flush()?;
    for incoming in listener.incoming() {
        let Ok(tcp) = incoming else {
            std::thread::sleep(Duration::from_millis(200));
            continue;
        };
        let Ok(peer) = tcp.peer_addr() else {
            continue;
        };
        let addr = peer.ip();
        if if cfg!(feature = "guest-test") {
            !addr.is_loopback()
        } else {
            addr.to_string() != CLIENT
        } {
            continue;
        }
        if let Err(_e) = handle(tcp, config.clone(), test, &mut last) {
            #[cfg(feature = "guest-test")]
            eprintln!("TEST_ERR {_e}");
            std::thread::sleep(Duration::from_millis(100));
        }
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("P2_WIFI_FAIL {e}");
        std::process::exit(1);
    }
}
