"""Analyze, replay and compare pinned PM100DX research targets."""

import argparse
import json
import sys
from pathlib import Path

from analysis import generate, python_source, report
from c28x import ExecutionGap
from image import ROOT, load_target, spans
from replay import replay
from viewer import export_viewer


def scenario_path(name):
    path = Path(name)
    if path.suffix == ".json":
        return path
    if path.name != name:
        raise ValueError("use a scenario name or path to a JSON scenario")
    return ROOT / "scenarios" / f"{name}.json"


def scenarios(names):
    paths = (
        [scenario_path(name) for name in names]
        if names
        else sorted((ROOT / "scenarios").glob("*.json"))
    )
    return [(path.stem, json.loads(path.read_text())) for path in paths]


def render(value):
    return json.dumps(value, indent=2, sort_keys=True) + "\n"


def run_scenario(target, scenario):
    manifest, _, _, instructions, gaps = target
    try:
        return replay(manifest, instructions, gaps, scenario)
    except ExecutionGap as exc:
        return {
            "status": "blocked",
            "execution_gap": {"reason": str(exc)},
            "branch_arms": [],
        }


def compare_traces(old, new):
    if "transitions" not in old or "transitions" not in new:
        return None
    first = None
    for field in ("transitions", "relay_writes"):
        left = {row["tick"]: row["values"] for row in old[field]}
        right = {row["tick"]: row["values"] for row in new[field]}
        for tick in sorted(left.keys() | right.keys()):
            if left.get(tick) != right.get(tick):
                if first is None or tick < first["tick"]:
                    first = {
                        "tick": tick,
                        "field": field,
                        "old": left.get(tick),
                        "new": right.get(tick),
                    }
                break
    return first


def compare_images(old, new):
    _, before, _, old_code, _ = old
    _, after, _, new_code, _ = new
    coverage = [
        report(target[1], target[0]["analysis"], code, target[4])
        for target, code in ((old, old_code), (new, new_code))
    ]

    def region(kind):
        return {
            address
            for item in coverage
            for start, end in item[kind]
            for address in range(start, end)
        }

    code, data = region("code_ranges"), region("data_ranges")
    edits = {
        address
        for address in before.keys() & after.keys()
        if before[address] != after[address]
    }
    groups = {"code": code, "data": data - code, "unclassified": edits - code - data}

    def summarized(addresses):
        return {"words": len(addresses), "ranges": spans(addresses)}

    return {
        "added": summarized(after.keys() - before.keys()),
        "removed": summarized(before.keys() - after.keys()),
        "changed": {
            kind: summarized(edits & addresses) for kind, addresses in groups.items()
        },
    }


def get_target(name, artifacts):
    manifest, words, symbols = load_target(name, artifacts)
    instructions, gaps = generate(words, manifest["analysis"])
    return manifest, words, symbols, instructions, gaps


def analyze(target, output, test_scenarios):
    manifest, words, symbols, instructions, gaps = target
    result = {
        "target": manifest["id"],
        "firmware_sha256": manifest["firmware"]["sha256"],
        "translator_sha256": manifest["translator_sha256"],
    }
    tests = [run_scenario(target, payload) for _, payload in test_scenarios]
    exercised = {tuple(arm) for case in tests for arm in case["branch_arms"]}
    result.update(report(words, manifest["analysis"], instructions, gaps, exercised))
    result["scenario_results"] = {
        name: case["status"] for (name, _), case in zip(test_scenarios, tests)
    }
    result["symbols"] = symbols
    output.mkdir(parents=True, exist_ok=True)
    (output / "address-map.json").write_text(render(result), encoding="utf-8")
    (output / "generated.py").write_text(
        python_source(instructions, gaps), encoding="utf-8"
    )
    print(
        render(
            {
                key: result[key]
                for key in (
                    "target",
                    "word_counts",
                    "executable_blocks",
                    "branch_arms",
                    "scenario_results",
                )
            }
        ),
        end="",
    )
    return int(any(case["status"] == "mismatch" for case in tests))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--artifacts",
        type=Path,
        default=ROOT / "inputs",
        help="directory with the vendor firmware and symbols files",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    analyze_command = commands.add_parser("analyze")
    analyze_command.add_argument("target")
    analyze_command.add_argument("--output", type=Path)
    analyze_command.add_argument("--scenario", action="append", default=[])
    replay_command = commands.add_parser("replay")
    replay_command.add_argument("target")
    replay_command.add_argument("scenario")
    replay_command.add_argument(
        "--viewer-dir",
        type=Path,
        help="write a Diagnostic Data Viewer capture and symbols",
    )
    diff_command = commands.add_parser("diff")
    diff_command.add_argument("target", metavar="old-target")
    diff_command.add_argument("new_target", metavar="new-target")
    diff_command.add_argument("--scenario", action="append", default=[])
    args = parser.parse_args()
    try:
        target = get_target(args.target, args.artifacts)
        if args.command == "analyze":
            output = args.output or ROOT / "build" / target[0]["id"]
            return analyze(target, output, scenarios(args.scenario))
        if args.command == "replay":
            name, scenario = scenarios([args.scenario])[0]
            result = run_scenario(target, scenario)
            print(render(result), end="")
            if args.viewer_dir is not None and result["status"] == "matched":
                export_viewer(args.viewer_dir, target[0], name, scenario, result)
            return {"matched": 0, "mismatch": 1}.get(result["status"], 2)

        new = get_target(args.new_target, args.artifacts)
        comparisons = []
        for name, scenario in scenarios(args.scenario):
            old_trace = run_scenario(target, scenario)
            new_trace = run_scenario(new, scenario)
            comparisons.append(
                {
                    "scenario": name,
                    "old": old_trace,
                    "new": new_trace,
                    "first_trace_difference": compare_traces(old_trace, new_trace),
                }
            )
        print(
            render(
                {
                    "old_target": target[0]["id"],
                    "new_target": new[0]["id"],
                    "image_diff": compare_images(target, new),
                    "replays": comparisons,
                }
            ),
            end="",
        )
        statuses = {
            item[key]["status"] for item in comparisons for key in ("old", "new")
        }
        return 2 if statuses - {"matched", "mismatch"} else int("mismatch" in statuses)
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        print(f"firmware: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
