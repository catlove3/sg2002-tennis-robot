import unittest
from contextlib import redirect_stdout
from io import StringIO

from boot_times import parse, display

RAW = """R09_STAGES v1 entry=3737257 probe=4114978 drivers=5084592 fs=5147460 net=5185681 init=5213417 prompt=5660594 hook=5703310 wifi=12131682
R09_SHELL kernel_us=1923337 counter_us=5660594
R09_CLOCK uptime_us=17312286 span_ns=68720 pid=32
"""


class Timing(unittest.TestCase):
    def test_measured(self):
        r = parse(RAW)
        self.assertEqual(r["durations_us"]["prompt"], 1_923_337)
        self.assertEqual(r["durations_us"]["drivers"], 969_614)
        f = StringIO()
        with redirect_stdout(f):
            display(r)
        self.assertIn("1.923 秒", f.getvalue())
        self.assertIn("5.661 秒", f.getvalue())
        self.assertIn("开机约 5.703 秒", f.getvalue())
        self.assertIn("开机约 12.132 秒", f.getvalue())
        self.assertIn("相隔 6.428 秒", f.getvalue())

    def test_async_hook_can_precede_prompt(self):
        r = parse(RAW.replace("hook=5703310", "hook=5300000").replace("wifi=12131682", "wifi=0"))
        self.assertIsNone(r["durations_us"]["wifi"])
        self.assertEqual(r["durations_us"]["hook"], 1_562_743)
        with redirect_stdout(StringIO()) as f:
            display(r)
        self.assertNotIn("接受电脑连接", f.getvalue())
        self.assertNotIn("相隔", f.getvalue())

    def test_missing_prompt(self):
        msg = RAW.splitlines()[0].replace("prompt=5660594", "prompt=0")
        self.assertIsNone(parse(msg)["durations_us"]["prompt"])

    def test_reject(self):
        for s in [
            RAW + RAW,
            RAW + RAW.splitlines()[1],
            RAW.replace("1923337", "1923330"),
            RAW.replace("entry=3737257", "entry=0"),
            RAW.replace("drivers=5084592", "drivers=11111"),
            RAW.replace("prompt=5660594", "prompt=0"),
            RAW.replace("wifi=12131682", "wifi=1"),
            RAW.replace("uptime_us=17312286", "uptime_us=17312"),
            "",
        ]:
            with self.subTest(s=s), self.assertRaises(ValueError):
                parse(s)
