"""Pin the existing removable-media guards to the freshly verified timing release."""

import json
import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from work.finals import installer  # noqa: E402
from fastboot.stage_timing import BEFORE, AFTER, OUT, ORIGINAL, JOB  # noqa: E402
from fastboot.bench import require, digest  # noqa: E402

CURRENT = "69fc18164ce8c250e54a982ebd3ae6e430be8d5b6d510203e85920aa897be67c"
STOCK = "eb2a21e3aedba1aa9cd3d1061d3750b489e19ea97a27e7518417dd8448a16859"


def prepare(backup_name):
    require(re.fullmatch(r"before-clock-\d{8}-\d{6}\.ext4", backup_name), "wrong backup name")
    d = json.loads((OUT / "staged.json").read_text())
    require(
        d["original_root"] == digest(BEFORE) == ORIGINAL
        and d["new_root"] == digest(AFTER)
        and d["meta"] == [0, 1, 14, 30, 55, 69]
        and d["mode"] == "manual"
        and d["count"] == 22
        and 1 < d["changed_blocks"] < 500
        and d["pubkey_matches_link01"]
        and d["app"] == digest(JOB / "out/prelim")
        and len(d["qemu"]) == 2
        and d["ext4_read_only_check"] == "clean"
        and d["board_fit"] == digest(OUT / "starryos.uimg"),
        "missing release checks",
    )
    card = ROOT / "fastboot/card.ps1"
    require(
        digest(card) == "fd2a13c0b0eb2601065050b5201fdf93fb1516bb913430a404e902b4f5093c2a", "fixed reader"
    )
    # Reuse the staged FAT swap with another backup name. Pin the original
    # .r09 backup as a fourth immutable file through the entire operation.
    text = card.read_text().replace(CURRENT, d["board_fit"]).replace(STOCK, CURRENT)
    text = text.replace("starryos.r09", "starryos.p2").replace(
        "$pins=@{", "$pins=@{\n    'starryos.r09'='" + STOCK + "'"
    )
    text = text.replace(
        "$backup=Join-Path $dir 'r09-original.uimg'", "$backup=Join-Path $dir 'starryos.uimg'"
    )
    text = text.replace("$candidate=Join-Path $dir 'starryos.uimg'", "$candidate=Join-Path $dir 'clock.uimg'")
    (OUT / "ClockKernel.ps1").write_text(text)
    guard = OUT.parent / "Standby.ps1"
    require(digest(guard) == installer.GUARD, "guard")
    old = guard.read_text()
    head = old[old.index("[CmdletBinding()]") : old.index("    const string Before=")]
    head = head.replace("[switch]$Apply", "[ValidateSet('Test','Install','Restore')][string]$Action='Test'")
    head = re.sub(
        r"(?m)^\$backup=.*$",
        f"$backup=Join-Path $dir '{backup_name}'\n$ten=Join-Path $dir 'clock-after.ext4'",
        head,
    )
    head = head.replace("649ba1bfb579cf927388787e3a47a813dddccf3448129d03dae74e14e74fbff2", ORIGINAL)
    body = installer.PROGRAM.replace("@BEFORE@", ORIGINAL).replace("@AFTER@", d["new_root"])
    body = body.replace("@BLOCKS@", str(d["changed_blocks"])).replace(
        "4 metadata changes", "6 metadata changes"
    )
    body = body.replace("{14,1,0,55}", "{14,30,1,0,55,69,6454}")
    body = body.replace(
        "for(int n=1646*size;n<old.Length;n+=size){",
        "for(int n=1646*size;n<old.Length;n+=size){\n            if(n/size==6454) continue;",
    )
    body = (
        body.replace("'ten-'", "'clock-root-'")
        .replace("INSTALLING_TEN", "INSTALLING_CLOCK")
        .replace("RESTORING_PROGRAM", "RESTORING_CLOCK")
    )
    (OUT / "ClockRoot.ps1").write_text(head + body)
    for n in ["ClockKernel.ps1", "ClockRoot.ps1", "starryos.uimg", "after.ext4"]:
        print(n, digest(OUT / n))


if __name__ == "__main__":
    os.umask(0o077)
    prepare(sys.argv[1])
