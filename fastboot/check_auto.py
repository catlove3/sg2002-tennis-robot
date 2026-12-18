"""Exercise the ten-ball boot path in an isolated C906 VM, never on the vehicle."""

import json
import os
from pathlib import Path
import shutil
import tempfile

from stage_timing import AFTER, INBOX, OUT, b, check, fs, payload


def main():
    os.umask(0o077)
    expected = json.loads((OUT / "staged.json").read_text())
    b.require(b.digest(AFTER) == expected["new_root"], "wrong input disk")
    mode = INBOX + "race.mode"
    b.require(payload(AFTER, mode) == b"manual" and payload(AFTER, INBOX + "race.count") == b"22", "state")
    vm = b.VM
    vm.kernel = OUT / "fast.bin"
    with tempfile.TemporaryDirectory(dir=OUT) as temp:
        folder = Path(temp)
        disk = folder / "disk.img"
        shutil.copyfile(AFTER, disk)
        (folder / "auto").write_bytes(b"auto")
        fs(disk, "rm " + mode, True)
        fs(disk, f"write {folder / 'auto'} {mode}", True)
        fs(disk, "sif " + mode + " mode 0100600", True)
        b.require(payload(disk, mode) == b"auto" and payload(disk, INBOX + "race.log") == b"", "test setup")
        check(disk)
        log = folder / "console.jsonl"
        # The shell only reads the result. No application launch or network in this test.
        cmd = (
            b'sleep 6; (cd /root/phase2-inbox && test "$(cat race.count)" = 23 '
            b'&& test "$(cat race.mode)" = auto && cat race.log); echo GUEST_RC=$?\n'
        )
        with log.open("x") as f:
            rec = b.Recorder(f, "C906 isolated automatic boot", kernel_sha256=b.digest(vm.kernel))
            raw = b.run_terminal(vm, folder, rec, cmd, cpu="c906fdv")
        text = b.ANSI.sub(b"", raw).replace(b"\r", b"")
        order = [
            b"P2_START R09",
            b"R09_UART servo=1 bucket=1",
            b"[R09] EXIT ",
            b"P2_DEBUG_READY R09",
            b"P2_WIFI_CHECK_OK",
            b"P2_WIFI_WAIT bind",
        ]
        b.require(all(text.count(m) == 1 for m in order), "unexpected boot or retry")
        b.require([text.index(m) for m in order] == sorted(text.index(m) for m in order), "startup order")
        controller = b"TEN_START field=1 rule=Split chart=15109.csv balls=10"
        for m in (
            b"\nTRIAL race boot-00000023 ",
            b"\n" + controller,
            b"\nR09_ERROR missing /dev/cvi-tpu0",
            b"\nGUEST_RC=0\n",
        ):
            b.require(text.count(m) == 1, repr(m))
        b.require(
            all(m not in text for m in (b"R09_MANUAL", b"TEN_STAGE", b"[dbg][motor]", b"panicked at")),
            "unexpected hardware activity",
        )
        result = dict(
            qemu_only=True,
            source_root=expected["new_root"],
            app_sha256=expected["app"],
            virtual_kernel_sha256=b.digest(vm.kernel),
            controller=controller.decode(),
            virtual_trials_added=1,
            boot_order=[m.decode() for m in order],
            stopped_at="missing /dev/cvi-tpu0",
            physical_first_motion_us=None,
            console_sha256=b.digest(log),
        )
    b.require(b.digest(AFTER) == expected["new_root"], "source changed")
    print(json.dumps(result, indent=2))
    (OUT / "auto-test.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
