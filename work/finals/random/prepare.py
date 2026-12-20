"""Prepare the 3:55 card for a blind run, or supply an optional photo prior."""
import argparse
import hashlib
import shutil
import subprocess
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cruise55", action="store_true")
parser.add_argument("--auto55", action="store_true")
parser.add_argument("--far60", action="store_true", help="Field 2, lower-left start, extended red detection")
parser.add_argument("--field", choices=("1", "2", "2-left"), help="Championship court, 55 with fixed prior")
parser.add_argument("prior", nargs="?", type=Path)
args = parser.parse_args()
fastboot = Path(__file__).resolve().parents[3] / ".local/fastboot"
base = fastboot / "ten-single-final/card"
profile = "photo" if args.prior else "blind"
if args.far60:
    profile = "far60"
    args.prior = Path(__file__).resolve().parents[1] / "championship/field2-left.toml"
elif args.field:
    args.cruise55 = True
    profile = "field" + args.field
    args.prior = Path(__file__).resolve().parents[1] / "championship" / (profile + ".toml")
    profile += "-fixed"
elif args.auto55:
    profile += "-auto55"
elif args.cruise55:
    profile += "-55"
output = fastboot / "ten-random20" / profile
output.mkdir(parents=True, exist_ok=True, mode=0o700)
image = output / "random.ext4"
shutil.copyfile(base / "after-field2-v2-fast.ext4", image)

# Work exclusively on this copy. The 3:55 app starts map-free without prior.toml.
prior = "/root/phase2-inbox/prior.toml"
commands = [f"rm {prior}"]
if args.auto55 or args.cruise55 or args.far60:
    build = "ten-auto55" if args.auto55 else "ten-cruise55"
    if args.far60:
        build = "ten-far60"
    shutil.copyfile(fastboot / build / "out/prelim", output / "prelim")
    commands += ["rm /usr/bin/prelim", "write prelim /usr/bin/prelim",
                 "sif /usr/bin/prelim mode 0100755"]
if args.auto55 or args.prior:
    data = args.prior.read_bytes() if args.prior else b""
    (output / "prior.toml").write_bytes(data.ljust(512) if args.auto55 else data)
    commands += [f"write prior.toml {prior}", f"sif {prior} mode 0100600"]
subprocess.run(["debugfs", "-w", "-f", "-", image], cwd=output,
               input="\n".join(commands) + "\n", text=True, check=True)
subprocess.run(["e2fsck", "-fn", image], check=True)

digest = hashlib.sha256(image.read_bytes()).hexdigest()
source = (base / "InstallSingleSeq.ps1").read_text()
start = source.index("$dir = ")
end = source.index("$d = Get-Disk")
settings = f"""$dir = $PSScriptRoot
$targetPath = Join-Path $dir 'random.ext4'
$backupPath = Join-Path $dir ("before-" + (Get-Date -Format yyyyMMdd-HHmmss) + ".ext4")
$logPath = Join-Path $dir 'install.log'
$expectedAfter = '{digest}'

"""
(output / "InstallRandom.ps1").write_text(source[:start] + settings + source[end:])
print(profile, digest, image)
