"""Build a legacy U-Boot readable FIT for this AKA-00 and check it byte for byte."""

from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import lz4.frame

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "work/A11/A11_1213_R03"))
from inspect_wifi import prop

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CACHE = ROOT / ".local/fastboot"

BOARD = ROOT / "tgoskits/os/StarryOS/configs/board"
DTB = "15cfedde72d0cdb1d14a60481762b9b6f9adf9de26ae8d892e0dcbc9979951d9"


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def verify(blob, kernel, compression):
    check(__debug__, "run without -O for the FDT verifier")
    tree = prop(blob)
    check(
        tree["/configurations"]["default"] == b"config\0"
        and tree["/configurations/config"]["kernel"] == b"kernel\0",
        "bad FIT configuration",
    )
    image = tree["/images/kernel"]
    for name, value in (("compression", compression), ("type", "kernel"), ("arch", "riscv"), ("os", "linux")):
        check(image[name] == value.encode() + b"\0", "FIT field " + name)
    check(image["load"] == image["entry"] == bytes.fromhex("80200000"), "load/entry")
    check(len(kernel) < 8 << 20 and len(blob) < 0x84000000 - 0x82200000, "loader range")
    data = image["data"]
    h = tree["/images/kernel/hash"]
    check(h["algo"] == b"sha256\0" and h["value"] == sha256(data).digest(), "FIT hash")
    if compression == "lz4":
        # One standard frame. Version 1, independent 64 KiB blocks, no optional fields.
        check(data[:6] == bytes.fromhex("04224d186040"), "incompatible LZ4 frame")
        decoded, used = lz4.frame.decompress(data, return_bytes_read=True)
        check(len(data) == used and decoded == kernel, "frame contents")
        check(subprocess.check_output(["lz4", "-dc"], input=data) == kernel, "CLI decompression")
    else:
        check(data == kernel, "axbuild output does not match kernel")
    return data


def main():
    os.umask(0o077)
    os.environ.setdefault("SOURCE_DATE_EPOCH", "1793272200")
    kernel = (CACHE / "board.bin").read_bytes()
    check(sha256((BOARD / "aka-00-sg2002.dtb").read_bytes()).hexdigest() == DTB, "wrong DTB")
    for tag in (
        b"RISC-V64 SBI kernel entry.",
        b"Starry OS / Phase 2",
        b"PicoClaw-Car",
        b"cvitek,cv181x-sdio",
        b"cvi-usb-camera0",
        b"cvi-tpu",
        b"aic8800",
    ):
        check(tag in kernel, f"missing {tag}")
    verify((CACHE / "uncompressed.uimg").read_bytes(), kernel, "none")
    frame = lz4.frame.compress(
        kernel,
        compression_level=12,
        block_linked=False,
        block_size=lz4.frame.BLOCKSIZE_MAX64KB,
        store_size=False,
        content_checksum=False,
        block_checksum=False,
    )
    its = (BOARD / "aka-00-sg2002.its").read_text().replace("${kernel_bin}", "board.lz4")
    its = its.replace('compression = "none"', 'compression = "lz4"')
    with tempfile.TemporaryDirectory(dir=CACHE) as folder:
        td = Path(folder)
        (td / "board.lz4").write_bytes(frame)
        (td / "image.its").write_text(its)
        subprocess.run(["mkimage", "-f", "image.its", "starryos.uimg"], check=True, cwd=td)
        subprocess.check_call(["mkimage", "-l", "starryos.uimg"], cwd=td, stdout=subprocess.DEVNULL)
        blob = (td / "starryos.uimg").read_bytes()
        check(verify(blob, kernel, "lz4") == frame, "embedded frame")
        (td / "starryos.uimg").replace(CACHE / "starryos.uimg")
        (td / "board.lz4").replace(CACHE / "board.lz4")
    result = {
        name: {"bytes": len(data), "sha256": sha256(data).hexdigest()}
        for name, data in (("board.bin", kernel), ("starryos.uimg", blob), ("board.lz4", frame))
    }
    print(json.dumps(result))
    (CACHE / "fit.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
