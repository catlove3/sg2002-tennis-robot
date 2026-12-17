"""Assemble a private R09 file using the paired R07 copy. Never opens a device."""

import argparse
import json
import os
from pathlib import Path
import re
import sys
import tempfile

from pit import CARD, HERE, ROOT, profile
from release import private_key

SIX = ROOT / "work/A11/A11_1214_R06"
SEVEN = SIX.with_name("A11_1214_R07")
sys.path.insert(0, str(SIX))
from card import GUEST, HOOK, KEEP, digest, dump, names, need, prune, rootfs, run, sha, write_checked  # noqa: E402
from prepare_image import verify_elf  # noqa: E402

BASE = CARD / "r07b"
R07 = "02cfd8afa0f90f4917674f0e89a01b6c8cd356eaeb876ab419cb0b50797c03c7"
AGENT = "/usr/bin/p2wifi"
APP = "/usr/bin/prelim"
RUN = "/root/run.sh"
MODELS = ROOT / "work/B08/acceptance/release"


def verify_build(source, build):
    need((build / "out/return_code").read_text().strip() == "0", "build failed")
    for manifest, where in [(build / "src.sha256", source), (build / "out/bin.sha256", build / "out")]:
        for row in manifest.read_text().splitlines():
            h, name = row.split()
            path = (where / name).resolve()
            need(path.is_relative_to(where.resolve()) and digest(path) == h, "hash mismatch " + name)
    for name in ("prelim.rs", "settings.rs", "plan.rs", "tests.rs"):
        sub = "app/src/robot" if name == "prelim.rs" else "app/src/robot/prelim"
        need(digest(source / sub / name) == digest(HERE / "src" / name), "stale " + name)
    need(digest(source / "wifi/src/race.rs") == digest(HERE / "race.rs"), "stale boot service")
    need(digest(source / "app/src/bin/prelim.rs") == digest(HERE / "main.rs"), "stale entry point")
    need(
        (source / "app/src/bucket.rs").read_bytes().endswith((HERE / "grid.rs").read_bytes()),
        "stale red grid",
    )
    need(
        (HERE / "guest.inc").read_bytes() in (source / "wifi/src/guest.rs").read_bytes(), "stale guest probe"
    )
    verify_elf((build / "out/prelim").read_bytes())
    need((build / "out/prelim").read_bytes()[-16:-8]==b"AKARSR09", "missing controller revision")
    need(digest(source / "wifi/src/update.rs") == digest(HERE / "update.rs"), "stale updater")


def console_files():
    return {
        **{name: (HERE / name).read_text().replace("\n", "\r\n").encode()
           for name in ("Control-R09.cmd", "Run-Now.cmd", "Listen-R09.cmd", "Pico-Control.cmd", "Pico-Field.cmd")},
        "Pico-Panel.ps1": (HERE / "panel.ps1").read_bytes(),
        "field.ps1": (HERE / "field.ps1").read_bytes(),
        "pico-ip.ps1": (HERE / "pico-ip.ps1").read_bytes(),
        "board-console.ps1": (ROOT / "scripts/board-console.ps1").read_bytes(),
    }


PREVIOUS = CARD / "r09-direct02"
R09 = "a83ebb9b20374a36fe782c7db644b372ba9d342b71d9efc7d6a8d423a88ecec6"
# Unchanged program extents on the paired R09 card, relative to ext4.
EXTENTS = [(6455, 230), (6685, 48), (7612, 7), (7922, 233), (8155, 2)]


def previous_pins():
    prev = (PREVIOUS / "aka-wifi.img").read_bytes()
    need(sha(prev) == R09, "wrong predecessor")
    pins = []
    for block, blocks in EXTENTS:
        start = (61 << 20) + 4096 * block
        size = 4096 * blocks
        pins.append(f'        Slice(s,{start},{size},"{sha(prev[start:start+size])}");')
    return pins


def windows(out, meta):
    installer = PREVIOUS / "Upgrade-R09.ps1"
    launcher = PREVIOUS / "Finish-R09.ps1"
    need(digest(installer) == "084355625225d3613c32a72ef88d78d53026740350215536e02d72179c6b6d89", "installer")
    need(digest(launcher) == "983dbe0fcf6da897df1b49e6c719bdc381982e1c72c2b59a6f796db3239637f2", "launcher")
    h = meta["image_sha256"]
    stage = "wifi-r09-" + h[:8]
    file = out / "Upgrade-R09.ps1"
    text = installer.read_text().replace("R08", "R09")
    text = text.replace("wifi-r09-a83ebb9b", stage).replace("wifi-r08-64bde811", "wifi-r09-a83ebb9b")
    text = text.replace("r08-before-", "r09-before-").replace(R09, h)
    text = text.replace("349698c9611f8207e4c0c401075b42764e282f4ca546598b9854f11f23190702", meta["root_sha256"])
    pins = previous_pins()
    lo = text.index("        Slice(s,", text.index("static void Original("))
    hi = text.index("\n    }",lo)
    need(text[lo:hi].count("Slice(s,")==len(pins), "predecessor extent count")
    text = text[:lo]+"\n".join(pins)+text[hi:]
    need("PAIRED_R09_IDENTIFIED" in text and all(p in text for p in pins), "old pins")
    file.write_text(text)
    finish = launcher.read_text().replace("R08", "R09")
    finish = finish.replace("wifi-r09-a83ebb9b", stage).replace(digest(installer), digest(file))
    finish = finish.replace(R09, h).replace("R09-a83ebb9b", "R09-" + h[:8])
    (out / "Finish-R09.ps1").write_text(finish)
    cmd = (PREVIOUS / "Install-R09.cmd").read_bytes()
    (out / "Install-R09.cmd").write_bytes(cmd)
    (out / "Wifi-R09.ps1").write_text(wifi_script())
    for name, data in console_files().items():
        (out / name).write_bytes(data)
    (out / "windows-folder.txt").write_text(stage + "\n")


def wifi_script():
    text = (SIX / "Wifi-Agent.ps1").read_text()
    head = """[CmdletBinding()]
param(
    [ValidateSet('preview','status','probe','look','tune','manual','auto','approach-now','run-now','log','panel','version','update')]
    [string]$Action='preview',
    [ValidatePattern('^[a-f0-9]{64}$')] [string]$Digest,
    [switch]$Connect
)
"""
    check = """$client="$base/os/phase2/work/prelim/pit.py"
$jobArgs=@()
if ($Action -eq 'tune') {
    if (-not $Digest) {throw 'Please pin the local profile digest first.'}
    $jobArgs=@('--digest',$Digest)
}
if ($Action -eq 'preview') {
    & $wsl -d Ubuntu --exec /usr/bin/python3 -B $client preview
} else {
    & $wsl -d Ubuntu --exec /usr/bin/python3 -B $client preview | Out-Null
}
"""
    tail = text[text.index("if($LASTEXITCODE -ne 0){throw 'Local check"):].replace(" --samples $Samples", "")
    call = "    & $wsl -d Ubuntu --exec /usr/bin/timeout 235s /usr/bin/python3 -B $client $Action @jobArgs"
    panel = """    if ($Action -eq 'panel') {
        $ops=@{R='run-now';M='manual';B='auto';S='status';G='log';L='look';P='probe';V='version';U='update'}
        $op='status'
        while ($true) {
            & $wsl -d Ubuntu --exec /usr/bin/python3 -u -B $client $op
            if ($LASTEXITCODE -ne 0) {Write-Warning 'Check S and G before any new run.'}
            if (-not [Console]::IsInputRedirected) {
                while ([Console]::KeyAvailable) {[void][Console]::ReadKey($true)}
            }
            do {
                $line=Read-Host 'R run once | M manual | B auto boot | S status | G log | L look | P probe | V version | U update | Q exit'
                if ($null -eq $line) {return}
                $choice=$line.Trim().ToUpperInvariant()
                if ($choice -eq 'Q') {return}
            } until ($ops.ContainsKey($choice))
            $op=$ops[$choice]
        }
    }
"""
    need(tail.count(call) == 1, "unexpected agent")
    tail = tail.replace(call, panel + "    & $wsl -d Ubuntu --exec /usr/bin/python3 -u -B $client $Action @jobArgs")
    a=tail.index("if([string]::IsNullOrWhiteSpace($prev)")
    b=tail.index("$found=[WifiAka]::Check($id)",a)
    tail=tail[:a]+"""$already=[WifiAka]::Current($id,$false) -eq 'PicoClaw-Car'
if(-not $already -and [string]::IsNullOrWhiteSpace($prev)){throw 'No working return profile.'}
if(-not $already){
"""+tail[b:]
    tail=tail.replace("$connected=$false", "}\n$connected=$false").replace("    [WifiAka]::Switch($id,'')\n    $timer=", "    if (-not $already) {[WifiAka]::Switch($id,'')}\n    $timer=").replace("$returned=$false","$returned=$already")
    return head + text[text.index("$ErrorActionPreference"):text.index("$client=")] + check + tail


def build_image(build, out):
    source = ROOT / ".local/prelim-build" / build.name
    verify_build(source, build)
    meta = json.loads((BASE / "manifest.json").read_text())
    old_file = BASE / "aka-wifi.img"
    need(meta["release"] == "R07" and digest(old_file) == R07 == meta["image_sha256"], "paired R07 only")
    cal = CARD / "wifi02/candidate/akars.toml"
    need(digest(cal) == meta["configuration"], "original calibration")
    params = (HERE / "params.toml").read_bytes()
    profile(params.decode())
    files = {
        APP: ((build / "out/prelim").read_bytes(), 0o755),
        AGENT: ((build / "out/p2wifi").read_bytes(), 0o755),
        HOOK: ((HERE / "startup.sh").read_bytes(), 0o755),
        RUN: ((HERE / "run.sh").read_bytes(), 0o755),
        GUEST + "/pilot.toml": (cal.read_bytes(), 0o600),
        GUEST + "/race.toml": (params, 0o600),
        GUEST + "/race.mode": (b"manual", 0o600),
        GUEST + "/.tls/prelim.pub": (private_key(create=True).public_key().public_bytes_raw(),0o600),
    }
    hashes = {
        name: h for h, name in (line.split() for line in (MODELS / "SHA256SUMS").read_text().splitlines())
    }
    for name in ("p2_02_reference.cvimodel", "p2_04_near_cal.cvimodel", "p2_07_near_cal.cvimodel"):
        need(digest(MODELS / name) == hashes[name], name)
        files["/root/" + name] = ((MODELS / name).read_bytes(), 0o600)
    out.mkdir(mode=0o700, exist_ok=False)
    with tempfile.TemporaryDirectory(dir=out) as d:
        t = Path(d)
        root = t / "root.ext4"
        start, size = rootfs(old_file, root)
        need(digest(root) == meta["root_sha256"], "R07 parent root")
        need(sha(dump(t, AGENT, "agent")) == meta["agent"], "R07 not found")
        need(
            dump(t, HOOK, "hook") == (SIX / "startup.sh").read_bytes().replace(b"DEBUG R06", b"DEBUG R07"),
            "R07 startup",
        )
        prune(t, AGENT)
        prune(t, HOOK)
        for target, (data, mode) in files.items():
            write_checked(t, target, data, mode)
        need(
            not any(n in ("race.next", "race.used", "race.log") for n, _ in names(t, GUEST)),
            "unintended pending run",
        )
        fscheck = run(t, "e2fsck", "-fn", "root.ext4").splitlines()[-1]
        old = old_file.read_bytes()
        data = old[:start] + root.read_bytes() + old[start + size :]
        need(sha(data[:start]) == meta["boot_sha256"] and len(data) == len(old), "boot changed")
        need(data[95125504:95133696] == old[95125504:95133696], "pairing check")
        staged = out / "aka-wifi.img"
        with staged.open("xb") as fp:
            fp.write(data)
            fp.flush()
            os.fsync(fp.fileno())
        check = t / "verify"
        check.mkdir()
        rootfs(staged, check / "root.ext4")
        need(digest(staged) == sha(data) and digest(check / "root.ext4") == digest(root), "image mismatch")
        expected = {k: sha(v[0]) for k, v in files.items()}
        for i, (path, h) in enumerate(
            {
                **expected,
                **KEEP,
                "/usr/bin/vision22": meta["observer"],
                "/usr/bin/route120": meta["route120"],
            }.items()
        ):
            need(sha(dump(check, path, f"readback{i}")) == h, path)
        meta.update(
            release="R09",
            image_sha256=sha(data),
            root_sha256=digest(root),
            check=fscheck,
            parent_sha256=R07,
            agent=expected[AGENT],
            prelim=expected[APP],
            boot_mode="manual",
            automatic_motion=False,
            files=expected,
            build=build.name,
            source_digest=digest(build / "src.sha256"),
        )
        (out / "manifest.json").write_text(json.dumps(meta, indent=2) + "\n")
        windows(out, meta)
    print("OFFLINE_VERIFIED", out, meta["image_sha256"], fscheck)


if __name__ == "__main__":
    os.umask(0o077)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("build")
    a = ap.parse_args()
    need(re.fullmatch("[a-z0-9-]+", a.build), "bad build id")
    build_image(HERE / "runs" / a.build, CARD / ("r09-" + a.build))
