"""The serial parser must reject incomplete or ambiguous boots. No board access."""

import base64
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from report import physical
from bench import events
from bootlog import END, FORMAT, START


def trace(tmp_path, chunks):
    dest = tmp_path / "trace.jsonl"
    head = dict(
        format=FORMAT,
        source="COM19",
        baud=115200,
        start=START,
        end=END,
        receiver="windows-rx-only",
        opened_utc="2026-12-18T00:00:00Z",
    )
    with dest.open("w") as out:
        print(json.dumps(head), file=out)
        for ms, payload in chunks:
            print(json.dumps([ms * 1000000, base64.b64encode(payload).decode()]), file=out)
    return dest


def test_split_and_coloured_markers(tmp_path):
    path = trace(
        tmp_path,
        [
            (2, b"\0\0"),
            (100, b"U-Boot\r\n"),
            (120, b"RISC-V64 "),
            (140, b"SBI kernel entry.\r\n"),
            (233, b"Starry OS / Phase 2\nP2_START R09\n"),
            (819, b"\033[0mroot@starry:/ro"),
            (820, b"ot # "),
        ],
    )
    result = physical(path)
    assert result["kernel_shell_ms"] == 680 and result["first_serial_data_shell_ms"] == 720
    assert result["power_shell_ms"] is None and result["candidate_marker"] and result["r09_seen"]
    assert events(path, {"prompt": END.encode()})["prompt"] == 820000000


@pytest.mark.parametrize(
    "chunks",
    [
        [(10, b"\0")],
        [(2, START.encode())],
        [(2, END.encode())],
        [(2, START.encode() + END.encode())],
        [(2, START.encode()), (4, START.encode()), (6, END.encode())],
        [(2, START.encode()), (4, END.encode()), (6, b"panicked at test")],
        [(2, START.encode()), (4, END.encode()), (6, START.encode())],
    ],
)
def test_invalid_capture(tmp_path, chunks):
    with pytest.raises(ValueError):
        physical(trace(tmp_path, chunks))


def test_echo_is_not_an_answer(tmp_path):
    path = trace(tmp_path, [(1, b"printf '\\nP2_%s\\n' ANSWER\n")])
    with pytest.raises(ValueError):
        events(path, {"answer": b"\nP2_ANSWER\n"})


def test_wifi_and_shell_are_independent(tmp_path):
    data = physical(
        trace(
            tmp_path,
            [
                (10, b"U-Boot sg2002"),
                (800, START.encode()),
                (820, b"Starry OS / Phase 2"),
                (1000, END.encode()),
                (2200, b"R09_MANUAL\nP2_WIFI_"),
                (3000, b"READY 192.168.50.1"),
            ],
        )
    )
    assert data["ms_from_kernel"]["manual"] == 1400
    assert data["ms_from_kernel"]["wifi_listener"] == 2200
    assert data["first_serial_data_kernel_ms"] == 790
    assert data["candidate_kernel_shell_under_5s"]
    assert data["power_shell_ms"] is None


def test_five_seconds_is_not_below_five(tmp_path):
    data = physical(
        trace(
            tmp_path,
            [
                (60, START.encode()),
                (80, b"Starry OS / Phase 2"),
                (5060, END.encode()),
            ],
        )
    )
    assert not data["candidate_kernel_shell_under_5s"]
