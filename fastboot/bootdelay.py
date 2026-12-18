"""Repack only the default countdown in the stock Chenlong SG2002 SD loader. Files only."""

import hashlib
import json
import lzma
import os
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / ".local/fastboot/baseline-fw"
SDK = CACHE / "fsbl"
STOCK = "67f3e4c27cb06fbd16247051303cbb5cc1c6f7d22589b7c49d82657378a17971"
LOADER = "ae8f842d2a1b7e9fa8bf7c2dfb0312b4031458c4e65d626ccd121a412ff0f9bf"
REV = "1925a4ccc70c54d7bf999f944a54088f5d3a5bff"
KEY = b"\x00bootdelay="
OFFSET = 160256


def sha(b):
    return hashlib.sha256(b).hexdigest()


def need(ok, text):
    if not ok:
        raise ValueError(text)


def verify(path, ft, decoder):
    f = ft.FIP()
    f.read_fip(str(path))
    blob = path.read_bytes()
    need(len(blob) == 395264 and not f.rest_fip, "FIP dimensions")
    need(
        not any(f.param1["FIP_FLAGS"].content)
        and all(not any(v.content) for k, v in f.param1.items() if k.endswith("_SIG")),
        "not the stock unsigned format",
    )
    need(f.param2["LOADER_2ND_LOADADDR"].toint() == OFFSET, "wrong offset")
    p2 = f.param1["PARAM2_LOADADDR"].toint()
    need(blob[p2 + 8 : p2 + 12] == f.image_crc(blob[p2 + 12 : p2 + 4096]), "parameters")
    segment = blob[OFFSET:]
    need(
        segment == f.body2["LOADER_2ND"].content
        and segment[4:8] == b"B3MA"
        and segment[8:12] == f.image_crc(segment[12:]),
        "loader checksum",
    )
    dec = lzma.LZMADecompressor(format=lzma.FORMAT_ALONE)
    payload = dec.decompress(segment[32:], max_length=496740)
    need(dec.eof and not any(dec.unused_data) and len(payload) == 496739, "invalid padding")
    need(subprocess.check_output([decoder], input=segment) == payload, "FSBL decoder mismatch")
    need(
        subprocess.check_output(
            ["xz", "--format=lzma", "-dc"], input=segment[32 : len(segment) - len(dec.unused_data)]
        )
        == payload,
        "xz mismatch",
    )
    return f, blob, payload


def main():
    os.umask(0o077)
    need(
        subprocess.check_output(["git", "-C", SDK, "rev-parse", "HEAD"], text=True).strip() == REV,
        "FSBL revision",
    )
    need(not subprocess.check_output(["git", "-C", SDK, "status", "--porcelain"]), "FSBL source changed")
    sys.path.insert(0, str(SDK / "plat/cv181x"))
    import fiptool as ft

    original = CACHE / "fip.bin"
    need(sha(original.read_bytes()) == STOCK, "not the original SD loader")
    with tempfile.TemporaryDirectory(dir=CACHE) as td:
        d = Path(td)
        # Only the SDK's unused platform includes need empty host headers.
        for n in ["platform.h", "debug.h"]:
            (d / n).touch()
        decoder = d / "roundtrip"
        lib = SDK / "lib"
        subprocess.run(
            [
                "cc",
                "-O2",
                "-I",
                str(d),
                "-I",
                str(lib / "lzma"),
                "-I",
                str(lib / "crc"),
                HERE / "check_loader.c",
                lib / "lzma/LzmaDec.c",
                lib / "crc/crc16.c",
                "-o",
                decoder,
            ],
            check=True,
        )
        f, old, raw = verify(original, ft, decoder)
        need(
            sha(raw) == LOADER and raw.count(KEY + b"1\0") == 1 and raw.count(KEY) == 1, "unexpected defaults"
        )
        idx = raw.index(KEY) + len(KEY)
        need(raw[idx - 29 : idx].endswith(b"bootcmd=run sdboot" + KEY), "unexpected boot command")
        new = raw[:idx] + b"0" + raw[idx + 1 :]
        # Keep the original dictionary and header. Adjust only encoder search
        # length so the padded segment occupies exactly the stock sectors.
        c = lzma.compress(
            new,
            format=lzma.FORMAT_ALONE,
            filters=[{"id": lzma.FILTER_LZMA1, "preset": lzma.PRESET_EXTREME, "nice_len": 192}],
        )
        need(c[:13] == old[OFFSET + 32 : OFFSET + 45], "LZMA header")
        f.body2["LOADER_2ND"].content = old[OFFSET : OFFSET + 32] + c
        packed = f.pack_loader_2nd(old[:OFFSET])
        need(
            len(packed) == len(old)
            and old[: OFFSET + 8] == packed[: OFFSET + 8]
            and old[OFFSET + 12 : OFFSET + 45] == packed[OFFSET + 12 : OFFSET + 45],
            "layout changed",
        )
        dest = d / "fip.bin"
        dest.write_bytes(packed)
        restore, _, observed = verify(dest, ft, decoder)
        need(
            observed == new
            and observed.count(KEY + b"0\0") == 1
            and observed.replace(KEY + b"0\0", KEY + b"1\0") == raw,
            "more than the countdown changed",
        )
        # Reproduce the complete original FAT file as an independent inverse.
        restore.body2["LOADER_2ND"].content = packed[OFFSET : OFFSET + 32] + ft.lzma_compress(raw)
        need(restore.pack_loader_2nd(packed[:OFFSET]) == old, "inverse is not byte-identical")
        record = dict(
            fsbl=REV,
            original=STOCK,
            candidate=sha(packed),
            bytes=len(packed),
            original_payload=LOADER,
            new_payload=sha(observed),
            payload_bytes=len(raw),
            changed_offsets=[idx],
            before="bootdelay=1",
            after="bootdelay=0",
            crc_verified=True,
            fsbl_roundtrip=True,
            inverse_byte_exact=True,
        )
        print(json.dumps(record, indent=2))
        dest.replace(CACHE / "delay0.bin")
        (CACHE / "verified.json").write_text(json.dumps(record, indent=2) + "\n")


if __name__ == "__main__":
    main()
