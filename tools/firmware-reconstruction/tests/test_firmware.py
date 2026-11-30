import json
import os
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from analysis import generate, load_program, python_source
from c28x import CPU, ExecutionGap, decode
from firmware import compare_images, get_target, run_scenario, scenarios
from image import ROOT, sha256, spans, word_image

TI_WORDS = (
    0x761F,
    0x03E2,
    0x9203,
    0x9E04,
    0x5232,
    0x56C8,
    0x0012,
    0x0614,
    0x0318,
    0x0F10,
    0x56C3,
    0x000D,
    0x1A3C,
    0x0002,
    0x183C,
    0xFFFE,
    0x56BF,
    0x0303,
    0x0A05,
    0x9205,
    0x9CFF,
    0xEC02,
    0x0207,
    0x0006,
)
ARTIFACTS = Path(os.environ.get("PM100_ARTIFACTS", ROOT / "inputs"))
TARGET = "2050-gen3-group1"


def record(kind, address, payload=b""):
    raw = bytes([len(payload)]) + address.to_bytes(2, "big") + bytes([kind]) + payload
    return b":" + (raw + bytes([-sum(raw) & 0xFF])).hex().encode()


class HexTests(unittest.TestCase):
    def test_sparse_word_addresses_and_endianness(self):
        rows = [
            record(4, 0, bytes.fromhex("0032")),
            record(0, 0, bytes.fromhex("761f03e2")),
            record(0, 4, bytes.fromhex("0006")),
            record(1, 0),
        ]
        self.assertEqual(
            word_image(b"\n".join(rows), "big"),
            {0x320000: 0x761F, 0x320001: 0x03E2, 0x320004: 0x0006},
        )
        self.assertEqual(
            spans([0x320004, 0x320000, 0x320001]),
            [
                [0x320000, 0x320002],
                [0x320004, 0x320005],
            ],
        )

    def test_rejects_corruption_overlap_odd_length_and_missing_eof(self):
        valid = record(0, 0, bytes.fromhex("1234"))
        end = record(1, 0)
        cases = [
            [valid[:-2] + b"00", end],
            [valid, valid, end],
            [record(0, 0, b"a"), end],
            [valid],
            [valid, end, valid],
            [record(0, 65535, bytes.fromhex("12345678")), end],
        ]
        for rows in cases:
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                word_image(b"\n".join(rows), "big")


class C28xTests(unittest.TestCase):
    def test_ti_assembled_snippet(self):
        words = dict(enumerate(TI_WORDS))
        config = {
            "code_ranges": [[0, len(words)]],
            "entries": [0],
            "ram_code_copy": [0, 0, 0],
        }
        operations, gaps = generate(words, config)
        self.assertEqual(gaps, [])
        self.assertEqual(decode(words, 5).args, ("lo", 23))
        self.assertEqual(decode(words, 0x15).args, ("eq", 23))
        program, _ = load_program(python_source(operations, gaps))
        base = 0x3E2 * 64
        for elapsed, rise, next_state in [
            (49, 26, 100),
            (50, 27, 100),
            (50, 26, 3),
            (50, -26, 3),
        ]:
            with self.subTest(elapsed=elapsed, rise=rise):
                memory = {base + i: 0 for i in range(64)}
                memory.update(
                    {
                        base + 3: 100,
                        base + 4: 100 - elapsed,
                        base + 0x10: 27,
                        base + 0x14: 500 + rise,
                        base + 0x18: 500,
                        base + 0x3C: 1,
                    }
                )
                cpu = CPU(program, memory, (0, 0, 0))
                cpu.run(0)
                self.assertEqual(memory[base + 3], next_state)
                self.assertEqual(memory[base + 0x3C], 2 if next_state == 3 else 1)

    @unittest.skipUnless(
        os.environ.get("C28X_TI_BIN"), "set C28X_TI_BIN to reassemble the fixture"
    )
    def test_reference_words_reassemble_with_ti(self):
        tool = Path(os.environ["C28X_TI_BIN"]).resolve()
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(
                [tool / "cl2000", "-c", Path(__file__).with_name("ti_reference.asm")],
                cwd=directory,
                check=True,
                capture_output=True,
            )
            result = subprocess.run(
                [tool / "dis2000", "--hex", "ti_reference.obj"],
                cwd=directory,
                check=True,
                capture_output=True,
                text=True,
            )
        words = tuple(
            int(word, 16)
            for word in re.findall(
                r"^[0-9a-f]{8}\s+([0-9a-f]{4})(?:\s|$)",
                result.stdout,
                re.MULTILINE,
            )
        )
        self.assertEqual(words, TI_WORDS)

    def test_stops_at_unknown_instruction_and_unmapped_memory(self):
        words = {0: 0x761F, 1: 0x1C0, 2: 0x9200, 3: 0xFFFF}
        operations, gaps = generate(
            words,
            {
                "code_ranges": [[0, 4]],
                "entries": [0],
                "ram_code_copy": [0, 0, 0],
            },
        )
        program, reasons = load_program(python_source(operations, gaps))
        with self.assertRaisesRegex(ExecutionGap, "0x000002: unmodeled.*0x7000"):
            CPU(program, {}, (0, 0, 0), reasons).run(0)
        with self.assertRaisesRegex(
            ExecutionGap, "0x000003: unsupported opcode 0xffff"
        ):
            CPU(program, {0x7000: 0}, (0, 0, 0), reasons).run(0)


@unittest.skipUnless(
    (ARTIFACTS / "CM_20240510_2050_Group_1.hex").is_file(), "firmware inputs required"
)
class Release2050Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.target = get_target(TARGET, ARTIFACTS)

    def test_release_replays_and_expected_transitions(self):
        expected = {
            "normal": [(0, 0, 0), (100, 1, 0), (101, 2, 0), (301, 3, 0), (346, 4, 0)],
            "overvoltage": [(0, 0, 0), (100, 1, 0), (101, 2, 0), (201, 7, 0x100000)],
            "post-handoff-drop": [
                (0, 0, 0),
                (100, 1, 0),
                (101, 2, 0),
                (251, 3, 0),
                (281, 7, 0x200000),
            ],
            "timeout": [(0, 0, 0), (100, 1, 0), (101, 2, 0), (3101, 7, 0x400000)],
            "undervoltage": [(0, 0, 0), (100, 1, 0), (101, 2, 0), (3101, 7, 0x200000)],
        }
        for name, scenario in scenarios(expected):
            with self.subTest(name=name):
                result = run_scenario(self.target, scenario)
                self.assertEqual(result["status"], "matched", result)
                transitions = result["transitions"]
                self.assertEqual(
                    [
                        (
                            row["tick"],
                            row["values"]["state"],
                            row["values"]["voltage_fault_bits"],
                        )
                        for row in transitions
                    ],
                    expected[name],
                )
                if name == "normal":
                    self.assertEqual(
                        result["relay_writes"],
                        [
                            {"tick": 101, "values": [(True, False)]},
                            {"tick": 301, "values": [(True, True), (False, True)]},
                        ],
                    )
                for row in transitions:
                    values = row["values"]
                    self.assertEqual(values["precharge_relay"], values["state"] == 2)
                    self.assertEqual(values["main_relay"], values["state"] in (3, 4))

    def test_threshold_edges_just_before_and_at_samples(self):
        cases = [
            # The initialization overvoltage check is strict.
            ([(0, 0), (101, 4201)], 101, 7, 0x100000),
            ([(0, 0), (101, 4200)], 101, 2, 0),
            # Active sampling is gated by 50 ticks. The rise limit is strict.
            ([(0, 500), (150, 526)], 150, 2, 0),
            ([(0, 500), (150, 526)], 151, 3, 0),
            ([(0, 500), (151, 527)], 151, 2, 0),
            ([(0, 501), (151, 500)], 151, 2, 0),
            ([(0, 501), (151, 501)], 151, 3, 0),
            ([(0, 4199), (151, 4200)], 151, 3, 0),
            ([(0, 4199), (151, 4199)], 151, 3, 0),
            # Post-handoff checks use strict voltage limits and begin at the second sample.
            ([(0, 600), (166, 499)], 180, 3, 0),
            ([(0, 600), (166, 499)], 181, 7, 0x200000),
            ([(0, 600), (166, 500)], 195, 3, 0),
            ([(0, 600), (166, 500)], 196, 4, 0),
            ([(0, 600), (166, 4200)], 196, 4, 0),
            ([(0, 600), (166, 4201)], 181, 7, 0x100000),
            ([(0, 600), (196, 499)], 196, 7, 0x200000),
            ([(0, 600), (196, 4201)], 196, 7, 0x100000),
            ([(0, 0), (151, 500)], 3100, 2, 0),
            ([(0, 0), (151, 500)], 3101, 7, 0x200000),
        ]
        for samples, end, state, faults in cases:
            with self.subTest(samples=samples, end=end):
                result = run_scenario(
                    self.target,
                    {
                        "calibration": {
                            "undervoltage": 500,
                            "overvoltage": 4200,
                            "minimum_rise": 27,
                        },
                        "voltage": samples,
                        "end_tick": end,
                    },
                )
                self.assertEqual(
                    result["status"], "matched" if state in (4, 7) else "incomplete"
                )
                last = result["transitions"][-1]["values"]
                self.assertEqual(
                    (last["state"], last["voltage_fault_bits"]), (state, faults)
                )

    def test_bypass_relay_idle_and_timer_wrap(self):
        base = {"undervoltage": 500, "overvoltage": 4200, "minimum_rise": 27}
        cases = [
            ({"bypass": True}, 0, 100, 4, False),
            ({"precharge_idle": True}, 0, 196, 4, True),
            ({}, 65500, 65696, 4, False),
        ]
        for options, begin, end, state, relay in cases:
            with self.subTest(options=options, begin=begin):
                result = run_scenario(
                    self.target,
                    {
                        "calibration": {**base, **options},
                        "voltage": [[begin, 600]],
                        "start_tick": begin,
                        "end_tick": end,
                    },
                )
                self.assertEqual(result["status"], "matched", result)
                last = result["transitions"][-1]["values"]
                self.assertEqual(
                    (last["state"], last["precharge_relay"]), (state, relay)
                )

    def test_diff_labels_code_data_and_unknown_words(self):
        manifest, words, symbols, code, gaps = self.target
        after = dict(words)
        for address in (0x32249B, 0x3377C8, 0x338800):
            after[address] ^= 1
        result = compare_images(self.target, (manifest, after, symbols, code, gaps))
        self.assertEqual(
            {key: region["words"] for key, region in result["changed"].items()},
            {"code": 1, "data": 1, "unclassified": 1},
        )

    def test_diff_with_one_changed_handoff_instruction(self):
        before = self.target[0]
        with tempfile.TemporaryDirectory() as directory:
            temp = Path(directory)
            raw_image = (ARTIFACTS / before["firmware"]["file"]).read_bytes()
            # This actual record contains the immediate VSM state at word 0x322653.
            old = next(
                line for line in raw_image.splitlines() if line.startswith(b":20265000")
            )
            contents = bytes.fromhex(old[9:-2].decode())
            self.assertEqual(contents[6:8], bytes.fromhex("0303"))
            new = record(
                0, 0x2650, contents[:6] + bytes.fromhex("0103") + contents[8:]
            ).upper()
            image = raw_image.replace(old, new, 1)
            (temp / "candidate.hex").write_bytes(image)
            for pinned in ("firmware", "symbols"):
                file = before[pinned]["file"]
                (temp / file).write_bytes((ARTIFACTS / file).read_bytes())
            manifest = {
                **before,
                "id": "candidate",
                "firmware": {
                    "file": "candidate.hex",
                    "sha256": sha256(image),
                },
                "dbc": {
                    **before["dbc"],
                    "file": str((ROOT / "targets" / before["dbc"]["file"]).resolve()),
                },
            }
            path = temp / "candidate.json"
            path.write_text(json.dumps(manifest))
            result = subprocess.run(
                [
                    sys.executable,
                    str(ROOT / "firmware.py"),
                    "--artifacts",
                    str(temp),
                    "diff",
                    TARGET,
                    str(path),
                    "--scenario",
                    "normal",
                ],
                check=False,
                capture_output=True,
            )
        self.assertEqual(result.returncode, 1, result.stderr)
        comparison = json.loads(result.stdout)
        self.assertEqual(comparison["image_diff"]["changed"]["code"]["words"], 1)
        self.assertEqual(
            comparison["replays"][0]["first_trace_difference"]["tick"], 301
        )
        self.assertEqual(
            comparison["replays"][0]["new"]["first_difference"]["tick"], 301
        )

    def test_cli_output_is_byte_identical_on_repeat(self):
        command = [
            sys.executable,
            str(ROOT / "firmware.py"),
            "--artifacts",
            str(ARTIFACTS),
        ]
        with tempfile.TemporaryDirectory() as directory:
            paths = [Path(directory) / run for run in ("a", "b")]
            for path in paths:
                subprocess.run(
                    [*command, "analyze", TARGET, "--output", str(path)],
                    check=True,
                    capture_output=True,
                )
            for output in ("address-map.json", "generated.py"):
                self.assertEqual(
                    (paths[0] / output).read_bytes(), (paths[1] / output).read_bytes()
                )
            result = json.loads((paths[0] / "address-map.json").read_text())
            self.assertEqual(result["word_counts"]["total"], 123384)
            self.assertGreater(result["branch_arms"]["exercised"], 0)
            diff = subprocess.run(
                [*command, "diff", TARGET, TARGET, "--scenario", "normal"],
                check=True,
                capture_output=True,
            )
            comparison = json.loads(diff.stdout)
            self.assertIsNone(comparison["replays"][0]["first_trace_difference"])
            outputs = [
                subprocess.check_output([*command, "replay", TARGET, "normal"])
                for _ in paths
            ]
            self.assertEqual(outputs[0], outputs[1])


if __name__ == "__main__":
    unittest.main()
