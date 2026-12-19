import contextlib
import io
import json
from pathlib import Path
import re
import tempfile
import tomllib
import unittest

import assemble
from pit import FIELDS, HERE, get_log, profile, run, sha, state, summary, sync_field
import stage

DATA = (HERE / "params.toml").read_text()


class Board:
    def __init__(self):
        self.params = DATA
        self.mode = "auto"
        self.count = 0
        self.trace = b"TRIAL approach trial-0001 XXXXX\n" + b"captured\n" * 10000
        self.order = []

    def request(self, op, key=None, body=b""):
        self.order.append(op)
        h = sha(self.params.encode())
        if op == "I":
            return f"R09 {h} {self.count} {self.mode}\n{self.params}"
        if op == "H":
            return f"prelim 1234 {'a' * 64}\n"
        if key != h:
            raise ValueError("stale")
        if op == "K":
            self.mode = body.decode()
            return "boot=" + self.mode + "\n"
        if op == "D":
            kind, count = body.decode().split()
            if int(count) != self.count or kind not in ("race", "approach"):
                raise ValueError("stale")
            self.count += 1
            trial = f"debug-{self.count:08d}"
            self.trace = f"TRIAL {kind} {trial} {key}\nEXIT OK\n".encode()
            return f"finished={trial} ok=1\n"
        if op == "T":
            self.params = body.decode()
            return "updated=" + sha(body) + "\n"
        if op == "J":
            off = int.from_bytes(body, "big")
            return f"{len(self.trace)} {off}\n" + self.trace[off : off + 32000].decode()
        raise AssertionError(op)


class PitTests(unittest.TestCase):
    def test_field_poll_recovers_a_completed_trial_and_never_drives(self):
        board = Board()
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            folder = Path(d)
            sync_field(board, folder)
            self.assertEqual(board.order, ["I", "H"])
            board.count = 1
            board.trace = b"TRIAL race boot-00000001 " + sha(DATA.encode()).encode() + b"\nEXIT OK\n"
            sync_field(board, folder)
            sync_field(board, folder)
            self.assertEqual(board.order.count("J"), 1)
            snapshot = json.loads((folder / "field.json").read_text())
            self.assertEqual((folder / snapshot["log"]).read_bytes(), board.trace)
            board.count = 2
            with self.assertRaises(ValueError):
                sync_field(board, folder)
            self.assertEqual(json.loads((folder / "field.json").read_text())["count"], 1)
            board.trace = board.trace.replace(b"boot-00000001", b"debug-00000002")
            sync_field(board, folder)
            self.assertEqual(json.loads((folder / "field.json").read_text())["count"], 2)
            self.assertEqual(len(list(folder.glob("field-*.log"))), 2)
            self.assertEqual(set(board.order), {"I", "H", "J"})

    def test_only_the_trial_wait_has_no_socket_deadline(self):
        from unittest.mock import MagicMock, call, patch
        from control import Connection
        for op in ("D", "I", "J", "H", "U"):
            c = Connection.__new__(Connection)
            c.address = ("127.0.0.1", 9443)
            c.tls = MagicMock()
            stream = c.tls.wrap_socket.return_value.__enter__.return_value
            stream.recv.side_effect = [(5).to_bytes(4, "big"), b"OK\nok"]
            with patch("control.socket.create_connection") as connect:
                self.assertEqual(c.request(op), "ok")
                connect.assert_called_once_with(c.address, timeout=6)
                stream.sendall.assert_called_once()
                if op == "D":
                    stream.assert_has_calls([call.settimeout(None), call.recv(4),
                                             call.settimeout(120), call.recv(5)])
                else:
                    stream.settimeout.assert_not_called()

    def test_live_trial_paths_do_not_install_a_runtime_limit(self):
        entry = (HERE / "src/prelim.rs").read_text()
        self.assertNotIn("with_limit", entry)
        self.assertIn("car.stop();", entry)
        self.assertIn("install_signal_handlers();", entry)
        self.assertNotIn("/usr/bin/timeout", stage.wifi_script())
        panel = (HERE / "panel.ps1").read_text()
        trial_path = panel.split("if ($op -in 'run-now','approach-now') {", 1)[1].split("} else", 1)[0]
        self.assertNotIn("/usr/bin/timeout", trial_path)
        self.assertIn("$client $op", trial_path)

    def test_isolated_sources_and_model_manifest(self):
        with tempfile.TemporaryDirectory() as d:
            src = Path(d) / "build"
            assemble.prepare(src)
            inputs = (src / "src.sha256").read_text().splitlines()
            for line in inputs:
                h, name = line.split()
                path = src / name
                self.assertFalse(path.is_symlink())
                self.assertEqual(h, stage.digest(path))
                self.assertNotIn(path.suffix, [".img", ".key", ".pem", ".der", ".cvimodel", ".csv"])
            root = src / "app/src/robot"
            entry = (root / "prelim.rs").read_text()
            self.assertIn("pub mod prelim;", (src / "app/src/robot.rs").read_text())
            self.assertIn("pub mod wheels;", (src / "kalman/src/lib.rs").read_text())
            self.assertIn("pub mod geom;", (src / "core/src/lib.rs").read_text())
            self.assertNotIn("xtheadvector", (src / "app/build.rs").read_text())
            fmt = re.search(r'println!\("F ([^"]+)"', entry).group(1)
            self.assertEqual(fmt.count("{"), len(FIELDS) + 1)
            self.assertEqual((src / "app/params.toml").read_text(), DATA)
            hashes = {
                file: h
                for h, file in (s.split() for s in (stage.MODELS / "SHA256SUMS").read_text().splitlines())
            }
            for number, name in [(2, "02_reference"), (4, "04_near_cal"), (7, "07_near_cal")]:
                name = "p2_" + name + ".cvimodel"
                path = stage.MODELS / name
                self.assertEqual(stage.digest(path), hashes[name])
                self.assertIn(f'{number} => "/root/{name}"', (root / "prelim/settings.rs").read_text())
                self.assertGreater(path.stat().st_size, 0)

    def test_paired_calibration_is_safe_for_the_entry_point(self):
        cal = stage.CARD / "wifi02/candidate/akars.toml"
        parent = json.loads((stage.BASE / "manifest.json").read_text())
        self.assertEqual(stage.digest(cal), parent["configuration"])
        raw = tomllib.loads(cal.read_text())
        self.assertTrue(raw["bucket"]["chase_bucket"] and raw["bucket"]["verify_deposit"])
        self.assertEqual(raw["bucket"]["bucket_color"], "red")
        self.assertTrue(raw["arm"]["grab_verify"])
        self.assertEqual((raw["grab"]["grab_turn_direction"], raw["grab"]["grab_turn_count"]), ("left", 2))
        self.assertEqual(raw["motor"]["speed_scale"], 50)

    def test_profile_uses_hardware_units_and_accepts_legacy_files(self):
        self.assertIn("model", profile(DATA))
        self.assertEqual(profile(DATA + "confirm_ms=120\nbackoff_ms=100\nbrake_ms=260\n"), profile(DATA))
        self.assertEqual(profile(DATA.replace("mid = 32", "mid = 100"))["mid"], 100)
        self.assertEqual(profile(DATA.replace("deposit_milli = 900", "deposit_milli = 500"))["deposit_milli"], 500)
        for invalid in [
            "model = 0",
            DATA + "extra=1\n",
            DATA.replace("far = 48", "far = 400"),
            DATA.replace("max_milli = 460", "max_milli = 285"),
            DATA.replace("model = 7", "model = 3"),
        ]:
            with self.assertRaises(ValueError):
                profile(invalid)

    def test_immediate_run_uses_installed_parameters_without_overwriting(self):
        board = Board()
        board.params += "confirm_ms=120\nbackoff_ms=100\nbrake_ms=260\n"
        before = board.params
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            run("run-now", board, DATA, Path(d), "test-0000")
        self.assertEqual(board.params, before)
        self.assertEqual(board.order.count("D"), 1)
        self.assertNotIn("T", board.order)
        self.assertIn(sha(before.encode()).encode(), board.trace)

    def test_config_sync_and_paired_immediate_run(self):
        board = Board()
        changed = re.sub(r"lead_ms = \d+", "lead_ms = 77", DATA)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):

            def cmd(act):
                run(act, board, changed, Path(d), "test-0001")

            cmd("tune")
            self.assertEqual(board.params, changed)
            cmd("manual")
            self.assertEqual(board.count, 0)
            self.assertEqual(board.mode, "manual")
            cmd("approach-now")
            self.assertIn(b"approach debug-00000001", board.trace)
            self.assertEqual(board.mode, "manual")
            with self.assertRaises(ValueError):
                board.request("D", sha(changed.encode()), b"approach 0")
            run("run-now", board, changed, Path(d), "test-0002")
            self.assertEqual(board.count, 2)
            self.assertIn(b"race debug-00000002", board.trace)
            cmd("auto")
            self.assertEqual(board.mode, "auto")
            self.assertEqual(board.count, 2)
            self.assertNotIn("N", board.order)

    def test_log_chunks(self):
        board = Board()
        self.assertEqual(get_log(board, state(board)[0]).encode(), board.trace)
        self.assertEqual(board.order.count("J"), 3)

    def test_manual_does_not_require_a_valid_tuning_file(self):
        board = Board()
        board.params = "invalid profile\n"
        with contextlib.redirect_stdout(io.StringIO()):
            run("manual", board, "", None, None)
        self.assertEqual(board.order, ["I", "K", "I"])
        self.assertEqual(board.mode, "manual")

    def test_signed_update_is_forward_only_and_does_not_start(self):
        from unittest.mock import patch
        import release
        from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
        signing = Ed25519PrivateKey.generate()
        class App:
            rev = 10
            image = b"old"
            order = []
            def request(self, action, key=None, body=b""):
                self.order.append(action)
                if action == "F":
                    if sha(self.image) != key:
                        raise ValueError("stale")
                    data = body[64:]
                    signing.public_key().verify(body[:64], f"AKARS-PRELIM-1\n{key}\n{sha(data)}\n".encode())
                    self.image, self.rev = data, 11
                elif action != "H":
                    raise AssertionError(action)
                return f"prelim {self.rev} {sha(self.image)}\n"
        app=App()
        with patch.object(release,"private_key",return_value=signing), patch.object(release,"build_image",return_value=(11,b"new")), contextlib.redirect_stdout(io.StringIO()):
            release.update(app,"test")
            release.update(app,"test")
            self.assertEqual(app.order,["H","F","H","H"])
            self.assertEqual(app.image,b"new")
        with patch.object(release,"build_image",return_value=(9,b"old")), self.assertRaises(ValueError):
            release.update(app,"old")
        self.assertEqual(app.order.count("F"),1)

    def test_trace_fields(self):
        with contextlib.redirect_stdout(io.StringIO()):
            frames = summary(
                "F 50000 82000 3000 1645 19034 20 1 ball 2 320.0 190.0 35.0 35.0 0.954 0.0053 0.0060 -1 0.0000 45 46 124 0 1.0 0.0 Drive(48, 48)\n"
            )
        self.assertEqual(frames[0]["action"], "Drive(48, 48)")
        self.assertEqual(frames[0]["yaw"], "1.0")

    def test_installer_is_pinned_to_paired_source(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            stage.windows(
                out,
                {"image_sha256": "a" * 64, "root_sha256": "b" * 64},
            )
            upgrade = (out / "Upgrade-R09.ps1").read_text()
            finish = (out / "Finish-R09.ps1").read_text()
            self.assertIn("wifi-r09-aaaaaaaa", upgrade)
            self.assertIn("wifi-r09-a83ebb9b", upgrade)
            self.assertIn("PAIRED_R09_IDENTIFIED", upgrade)
            self.assertTrue(all(pin in upgrade for pin in stage.previous_pins()))
            self.assertIn("wifi-r09-aaaaaaaa", finish)
            self.assertIn(sha(upgrade.encode()), finish)
            self.assertNotIn("R06", upgrade)
            self.assertIn("PRESERVED_R09_ROOT", finish)
            self.assertNotIn("Samples", stage.wifi_script())
            self.assertIn("ORIGINAL_NETWORK_RESTORED", stage.wifi_script())
            self.assertIn(b"board-console.ps1", (out / "Listen-R09.cmd").read_bytes())
            self.assertEqual(
                (out / "board-console.ps1").read_bytes(),
                (stage.ROOT / "scripts/board-console.ps1").read_bytes(),
            )


if __name__ == "__main__":
    unittest.main()
