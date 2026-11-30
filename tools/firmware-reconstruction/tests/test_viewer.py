import csv
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from image import ROOT

ARTIFACTS = Path(os.environ.get("PM100_ARTIFACTS", ROOT / "inputs"))
TARGET = "2050-gen3-group1"
COMMAND = [sys.executable, str(ROOT / "firmware.py"), "--artifacts", str(ARTIFACTS)]


def replay(name, directory):
    return subprocess.run(
        [*COMMAND, "replay", TARGET, str(name), "--viewer-dir", str(directory)],
        check=False,
        capture_output=True,
    )


@unittest.skipUnless(
    (ARTIFACTS / "CM_20240510_2050_Group_1.hex").is_file(), "firmware inputs required"
)
class ViewerExportTests(unittest.TestCase):
    def test_repeated_exports_match_every_replay_sample(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            first = directory / "first"
            second = directory / "second"
            for name, terminal_tick in (("normal", 346), ("undervoltage", 3101)):
                with self.subTest(name=name):
                    original = subprocess.check_output(
                        [*COMMAND, "replay", TARGET, name]
                    )
                    for folder in (first, second, first):
                        run = replay(name, folder)
                        self.assertEqual(run.returncode, 0, run.stderr)
                        self.assertEqual(run.stdout, original)

                    capture = (first / f"{name}.txt").read_bytes()
                    self.assertEqual(capture, (second / f"{name}.txt").read_bytes())
                    self.assertIn(b"# Firmware Date-code: 20240510\r\n", capture)
                    self.assertIn(b"# Hardware ID       : G3\r\n", capture)
                    self.assertIn(
                        b"# Viewer sample 1 is key-off. Sample 2 is the first firmware tick.",
                        capture,
                    )
                    self.assertNotIn(b"\n", capture.replace(b"\r\n", b""))
                    rows = [
                        list(map(int, row))
                        for row in csv.reader(
                            line
                            for line in capture.decode("ascii").splitlines()
                            if line and not line.startswith("#")
                        )
                    ]
                    self.assertEqual(len(rows), terminal_tick + 2)
                    self.assertTrue(all(len(row) == 18 for row in rows))
                    self.assertEqual(rows[0], [0] * 18)

                    scenario = json.loads(
                        (ROOT / "scenarios" / f"{name}.json").read_text()
                    )
                    voltage_updates = dict(scenario["voltage"])
                    payload = json.loads(original)
                    states = {
                        transition["tick"]: transition["values"]
                        for transition in payload["transitions"]
                    }
                    for tick, row in enumerate(rows[1:]):
                        if tick in states:
                            state = states[tick]
                        if tick in voltage_updates:
                            voltage = voltage_updates[tick]
                        self.assertEqual(
                            row[7:12],
                            [
                                voltage,
                                1,
                                state["state"],
                                int(state["precharge_relay"]),
                                int(state["main_relay"]),
                            ],
                        )
                        self.assertEqual(
                            row[16] | (row[17] << 16), state["voltage_fault_bits"]
                        )

                    if name == "normal":
                        self.assertEqual(rows[301][9:12], [2, 1, 0])
                        self.assertEqual(rows[302][9:12], [3, 0, 1])
                        self.assertEqual(
                            payload["relay_writes"][-1],
                            {
                                "tick": 301,
                                "values": [[True, True], [False, True]],
                            },
                        )
                    else:
                        self.assertEqual(rows[3101][17], 0)
                        self.assertEqual(rows[3102][9:12], [7, 0, 0])
                        self.assertEqual(rows[3102][17], 32)

            symbols = (first / "defsyms_20240510.txt").read_bytes()
            self.assertEqual(symbols, (second / "defsyms_20240510.txt").read_bytes())
            definitions = symbols.decode("ascii").splitlines()
            begin = definitions.index("#FF_DIAGDATA_LIST,")
            end = definitions.index("#FF_DIAGDATA_LIST_ENDS,")
            self.assertEqual(end - begin - 1, 18)
            self.assertIn("#DC Bus Voltage,10,Volts,int,", definitions[begin + 8])
            self.assertIn("#Key Switch,1,State,uint,", definitions[begin + 9])
            self.assertIn(
                "#Voltage Faults High Word,1,Bits,uint,", definitions[begin + 18]
            )

    def test_signed_voltage_and_output_conflict(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            scenario = json.loads((ROOT / "scenarios" / "normal.json").read_text())
            scenario["voltage"][0][1] = -7
            custom = directory / "signed.json"
            custom.write_text(json.dumps(scenario))
            run = replay(custom, directory)
            self.assertEqual(run.returncode, 0, run.stderr)
            samples = [
                line
                for line in (directory / "signed.txt").read_text().splitlines()
                if line and not line.startswith("#")
            ]
            self.assertEqual(samples[1].split(",")[7], "065529")

            symbols = directory / "defsyms_20240510.txt"
            symbols.write_text("existing definitions")
            run = replay("normal", directory)
            self.assertEqual(run.returncode, 2, run.stderr)
            self.assertIn(b"would overwrite", run.stderr)
            self.assertEqual(symbols.read_text(), "existing definitions")
            self.assertFalse((directory / "normal.txt").exists())

    def test_incomplete_replay_keeps_json_and_creates_no_capture(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            scenario = json.loads((ROOT / "scenarios" / "normal.json").read_text())
            scenario["voltage"] = scenario["voltage"][:1]
            scenario["end_tick"] = 5
            custom = directory / "incomplete.json"
            custom.write_text(json.dumps(scenario))
            output = directory / "export"
            run = replay(custom, output)
            self.assertEqual(run.returncode, 2, run.stderr)
            self.assertEqual(json.loads(run.stdout)["status"], "incomplete")
            self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()
