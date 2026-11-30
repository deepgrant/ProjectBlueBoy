import subprocess
import sys
import tempfile
import unittest
from collections import Counter
from pathlib import Path

import can


SCRIPT = Path(__file__).with_name("simulate.py")


class TelemetryTraceTests(unittest.TestCase):
    def trace(self, scenario):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "test.log"
            subprocess.run(
                [sys.executable, str(SCRIPT), "--scenario", scenario, "--log", str(path)],
                check=True, stdout=subprocess.DEVNULL,
            )
            with can.CanutilsLogReader(path) as reader:
                return list(reader)

    def test_drive_wire_format_and_cadence(self):
        frames = self.trace("drive")
        counts = Counter(frame.arbitration_id for frame in frames)
        self.assertEqual(counts, {
            0x0A0: 150, 0x0A2: 150, 0x0A5: 1500, 0x0A6: 1500,
            0x0A7: 1500, 0x0AA: 1500, 0x0AB: 1500, 0x0AC: 1500,
        })
        self.assertTrue(all(frame.dlc == 8 and not frame.is_extended_id for frame in frames))
        at_regen = {f.arbitration_id: f.data for f in frames if f.timestamp == 8.0}
        self.assertEqual(at_regen[0x0A5][2:4], bytes.fromhex("60 09"))  # 2400 rpm
        self.assertEqual(at_regen[0x0A7][:2], bytes.fromhex("80 0c"))   # 320.0 V
        self.assertLess(int.from_bytes(at_regen[0x0A6][6:8], "little", signed=True), 0)
        self.assertEqual(at_regen[0x0AA][0], 6)
        self.assertEqual(at_regen[0x0AB], bytes(8))

    def test_precharge_timeout_fault_word_and_onset(self):
        frames = self.trace("precharge-timeout")
        faults = [f for f in frames if f.arbitration_id == 0x0AB and any(f.data)]
        self.assertEqual(faults[0].timestamp, 3.0)
        self.assertTrue(all(f.data == bytes.fromhex("00 00 40 00 00 00 00 00") for f in faults))
        states = [f.data[0] for f in frames if f.arbitration_id == 0x0AA]
        self.assertNotIn(6, states)
        self.assertEqual(states[-1], 7)

    def test_dropout_has_a_real_gap_and_recovers(self):
        frames = self.trace("dropout")
        self.assertFalse(any(6 <= f.timestamp < 8 for f in frames))
        self.assertEqual(max(f.timestamp for f in frames if f.timestamp < 6), 5.99)
        self.assertEqual(min(f.timestamp for f in frames if f.timestamp >= 8), 8.0)


if __name__ == "__main__":
    unittest.main()
