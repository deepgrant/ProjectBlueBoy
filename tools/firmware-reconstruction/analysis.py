"""Discover and export instructions within reviewed code ranges."""

from collections import Counter, deque
from types import MappingProxyType

from c28x import ExecutionGap, decode
from image import spans


def generate(words, config):
    if not config:
        return {}, []
    code = {
        address for start, end in config["code_ranges"] for address in range(start, end)
    }
    relocation = config["ram_code_copy"]
    instructions = {}
    gaps = {}
    occupied = {}
    pending = deque(config["entries"])
    while pending:
        pc = pending.popleft()
        if pc in instructions or pc in gaps:
            continue
        if pc not in code:
            kind = (
                "outside reviewed code" if pc in words else "missing instruction words"
            )
            gaps[pc] = kind
            continue
        try:
            instruction = decode(words, pc)
        except KeyError:
            gaps[pc] = "missing instruction words"
            continue
        except ExecutionGap as exc:
            gaps[pc] = str(exc)
            continue
        body = range(pc, pc + instruction.size)
        if any(address not in code or address in occupied for address in body):
            raise ValueError(f"bad instruction boundary at {pc:#08x}")
        occupied.update(dict.fromkeys(body, pc))
        instructions[pc] = instruction
        pending.extend(instruction.edges(pc, relocation))
    return instructions, [{"address": pc, "reason": gaps[pc]} for pc in sorted(gaps)]


def python_source(instructions, gaps):
    lines = [
        "# Generated C28x operations. Addresses are firmware word addresses.",
        "PROGRAM = {}",
    ]
    for pc, instruction in sorted(instructions.items()):
        args = "".join(f", {arg!r}" for arg in instruction.args)
        name = f"at_{pc:06x}"
        lines.extend(
            [
                "",
                f"def {name}(cpu):",
                f"    cpu.step({pc:#08x}, {instruction.size}, {instruction.operation!r}{args})",
                f"PROGRAM[{pc:#08x}] = {name}",
            ]
        )
    reasons = {gap["address"]: gap["reason"] for gap in gaps}
    lines.extend(["", f"GAPS = {reasons!r}", ""])
    return "\n".join(lines)


def load_program(source):
    # The source comes exclusively from decoded integers and local operation names.
    namespace = {}
    exec(compile(source, "<generated C28x>", "exec"), namespace)  # noqa: S102
    return MappingProxyType(namespace["PROGRAM"]), namespace["GAPS"]


def report(words, config, instructions, gaps, exercised=()):
    decoded = {
        address
        for pc, instruction in instructions.items()
        for address in range(pc, pc + instruction.size)
    }
    data = {
        address
        for start, end in config.get("data_ranges", [])
        for address in range(start, end)
        if address in words
    }
    if decoded & data:
        raise ValueError("a reviewed data range also contains a translated instruction")
    unclassified = words.keys() - decoded - data
    edges = {
        pc: instruction.edges(pc, config["ram_code_copy"])
        for pc, instruction in instructions.items()
    }
    incoming = Counter(target for targets in edges.values() for target in targets)
    leaders = set(config.get("entries", []))
    for pc, targets in edges.items():
        instruction = instructions[pc]
        if instruction.operation in ("jump", "branch", "call"):
            leaders.update(targets)
        if incoming[pc] != 1:
            leaders.add(pc)

    blocks = []
    current = None
    endpoints = {}
    for pc, instruction in sorted(instructions.items()):
        if current is None or pc != current[1] or pc in leaders:
            current = [pc, pc]
            blocks.append(current)
        current[1] = pc + instruction.size
        endpoints[current[0]] = instruction.operation
        if instruction.operation in ("jump", "branch", "call", "return_from_call"):
            current = None

    unresolved_starts = {gap["address"] for gap in gaps}
    incomplete_blocks = {
        start
        for start, end in blocks
        if end in unresolved_starts
        and endpoints[start] not in ("jump", "branch", "call", "return_from_call")
    }
    branch_arms = {
        (pc, taken)
        for pc, instruction in instructions.items()
        if instruction.operation == "branch" and instruction.args[0] != "unc"
        for taken in (False, True)
    }
    seen = set(exercised)
    return {
        "word_counts": {
            "total": len(words),
            "classified": len(decoded | data),
            "code": len(decoded),
            "data": len(data),
            "unclassified": len(unclassified),
        },
        "image_ranges": spans(words),
        "code_ranges": spans(decoded),
        "data_ranges": spans(data),
        "unclassified_ranges": spans(unclassified),
        "executable_blocks": {
            "identified": len(blocks) + len(unresolved_starts),
            "translated": len(blocks) - len(incomplete_blocks),
            "translated_ranges": [
                block for block in blocks if block[0] not in incomplete_blocks
            ],
        },
        "branch_arms": {
            "identified": len(branch_arms),
            "exercised": len(seen & branch_arms),
            "unexercised": sorted(branch_arms - seen),
        },
        "unresolved": gaps,
        "indirect_branches": config.get("indirect_branches", []),
        "hardware_dependencies": config.get("hardware_dependencies", []),
    }
