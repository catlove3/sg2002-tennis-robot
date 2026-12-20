"""Prepare the 3:55 card for a blind run, or supply an optional photo prior."""
import hashlib
import shutil
import subprocess
import sys
from pathlib import Path

fastboot = Path(__file__).resolve().parents[3] / ".local/fastboot"
base = fastboot / "ten-single-final/card"
profile = "photo" if sys.argv[1:] else "blind"
output = fastboot / "ten-random20" / profile
output.mkdir(parents=True, exist_ok=True, mode=0o700)
image = output / "random.ext4"
shutil.copyfile(base / "after-field2-v2-fast.ext4", image)

# Work exclusively on this copy. The 3:55 app starts map-free without prior.toml.
prior = "/root/phase2-inbox/prior.toml"
commands = [f"rm {prior}"]
if profile == "photo":
    shutil.copyfile(sys.argv[1], output / "prior.toml")
    commands.append(f"write prior.toml {prior}")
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
