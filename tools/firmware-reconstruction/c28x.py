"""C28x instructions used by the audited paths. All addresses are word addresses."""

from dataclasses import dataclass


class ExecutionGap(RuntimeError):
    """Execution has reached a dependency the current model cannot supply."""


@dataclass(frozen=True)
class Instruction:
    operation: str
    args: tuple
    size: int = 1

    def edges(self, pc, relocation):
        following = pc + self.size
        if self.operation == "return_from_call":
            return ()
        if self.operation == "branch":
            condition, target = self.args
            return (target,) if condition == "unc" else (following, target)
        if self.operation == "jump":
            return self.args
        if self.operation == "call":
            return following, relocate(self.args[0], relocation)
        return (following,)


def signed(value, bits):
    midpoint = 1 << (bits - 1)
    return (value ^ midpoint) - midpoint


def relocate(address, relocation):
    first, end, flash = relocation
    return address - first + flash if first <= address < end else address


CONDITIONS = ("ne", "eq", "gt", "ge", "lt", "le", "hi", "hs", "lo", "ls")


def decode(words, pc):
    word = words[pc]
    low = word & 0xFF
    high = word >> 8
    if word == 0x0006:
        return Instruction("return_from_call", ())
    if word & 0xFFC0 == 0x0040:
        return Instruction("jump", (((word & 0x3F) << 16) | words[pc + 1],), 2)
    if word & 0xFFC0 == 0x7640:
        return Instruction("call", (((word & 0x3F) << 16) | words[pc + 1],), 2)
    if word == 0xFFEF:
        return Instruction("branch", ("unc", pc + signed(words[pc + 1], 16)), 2)
    if 0x56C0 <= word <= 0x56C9:
        return Instruction(
            "branch", (CONDITIONS[low & 15], pc + signed(words[pc + 1], 16)), 2
        )
    if high in (0x6F, 0xEC, 0xED):
        condition = {0x6F: "unc", 0xEC: "eq", 0xED: "ne"}[high]
        return Instruction("branch", (condition, pc + signed(low, 8)))
    if word == 0x761F:
        return Instruction("set_dp", (words[pc + 1],), 2)
    if high == 0xFE:
        delta = -(low & 0x7F) if low & 0x80 else low
        return Instruction("adjust_sp", (delta,))
    if 0x56B0 <= word <= 0x56B9 or word == 0x56BF:
        arg = words[pc + 1]
        if arg & 0xFF < 64:
            condition = "unc" if word == 0x56BF else CONDITIONS[low & 15]
            return Instruction("store_short", (arg & 0xFF, arg >> 8, condition), 2)
    if low < 64:
        memory_ops = {
            0x92: "load_al",
            0x96: "store_al",
            0x9E: "sub_al",
            0x06: "load_acc",
            0x1E: "store_acc",
            0x03: "sub_acc",
            0x0F: "compare_acc",
            0x0A: "increment",
            0x2B: "zero_word",
            0x98: "or_al",
            0xC4: "load_xar6",
            0xC2: "store_xar6",
        }
        immediate_ops = {0x1A: "or_word", 0x18: "and_word", 0xCC: "load_and_al"}
        if high in memory_ops:
            return Instruction(memory_ops[high], (low,))
        if high in immediate_ops:
            return Instruction(immediate_ops[high], (low, words[pc + 1]), 2)
    register_ops = {
        0x06A6: "acc_from_xar6",
        0x1EA6: "xar6_from_acc",
    }
    if word in register_ops:
        return Instruction(register_ops[word], ())
    immediate_ops = {
        0x52: "compare_al",
        0x9C: "add_al_short",
        0x02: "load_acc_short",
        0x90: "and_al",
    }
    if high in immediate_ops:
        return Instruction(immediate_ops[high], (low,))
    if 0xFFC0 <= word <= 0xFFCF:
        return Instruction("shift_al", ((low & 15) + 1,))
    raise ExecutionGap(f"{pc:#08x}: unsupported opcode {word:#06x}")


class CPU:
    """Execute generated Python against explicit RAM and deterministic inputs."""

    def __init__(self, program, memory, relocation, gaps=None, *, watch_address=None):
        self.program = program
        self.memory = memory
        self.watch_address = watch_address
        self.watch_writes = []
        self.gaps = gaps or {}
        self.relocation = relocation
        self.acc = self.xar6 = self.dp = 0
        self.sp = 0x410
        self.z = self.n = self.v = self.c = False
        self.branches = set()
        self.calls = []

    def run(self, entry, budget=2000):
        self.pc = entry
        self.calls.clear()
        for _ in range(budget):
            if self.pc is None:
                return
            if self.pc not in self.program:
                reason = self.gaps.get(self.pc, "outside translated code")
                raise ExecutionGap(f"{self.pc:#08x}: {reason}")
            self.program[self.pc](self)
        if self.pc is not None:
            raise ExecutionGap(f"{self.pc:#08x}: instruction budget exhausted")

    def step(self, pc, size, operation, *args):
        following = pc + size
        try:
            result = getattr(self, operation)(*args)
        except ExecutionGap as exc:
            raise ExecutionGap(f"{pc:#08x}: {exc}") from exc
        self.pc = following if result is None else result
        if self.pc == -1:
            self.pc = None

    def _address(self, offset, width=1):
        address = (self.dp << 6) + offset
        if width == 2:
            address &= ~1
        if any(address + i not in self.memory for i in range(width)):
            raise ExecutionGap(f"unmodeled memory or peripheral at {address:#06x}")
        return address

    def _read(self, offset, width=1):
        address = self._address(offset, width)
        low = self.memory[address]
        return low if width == 1 else low | (self.memory[address + 1] << 16)

    def _write(self, offset, value, width=1):
        address = self._address(offset, width)
        if address == self.watch_address:
            self.watch_writes.append(value & 0xFFFF)
        self.memory[address] = value & 0xFFFF
        if width == 2:
            self.memory[address + 1] = value >> 16 & 0xFFFF

    def _nz(self, value, bits):
        value &= (1 << bits) - 1
        self.z = value == 0
        self.n = bool(value >> (bits - 1))
        return value

    def _subtract(self, left, right, bits, *, compare=False):
        result = self._nz(left - right, bits)
        self.c = left >= right
        # C28x CMP/CMPL set N from the signed comparison and leave V alone.
        if compare:
            self.n = signed(left, bits) < signed(right, bits)
        else:
            self.v = bool((left ^ right) & (left ^ result) & (1 << (bits - 1)))
        return result

    def _condition(self, condition):
        return {
            "unc": True,
            "eq": self.z,
            "ne": not self.z,
            "ge": not self.n,
            "gt": not (self.n or self.z),
            "le": self.n or self.z,
            "lt": self.n,
            "hi": self.c and not self.z,
            "hs": self.c,
            "lo": not self.c,
            "ls": not self.c or self.z,
        }[condition]

    @property
    def al(self):
        return self.acc & 0xFFFF

    def _set_al(self, value):
        self.acc = (self.acc & 0xFFFF0000) | self._nz(value, 16)

    def load_al(self, offset):
        self._set_al(self._read(offset))

    def store_al(self, offset):
        self._write(offset, self.al)

    def sub_al(self, offset):
        self._set_al(self._subtract(self.al, self._read(offset), 16))

    def add_al_short(self, value):
        self._set_al(self.al + signed(value, 8))

    def load_acc(self, offset):
        self.acc = self._nz(self._read(offset, 2), 32)

    def load_acc_short(self, value):
        self.acc = self._nz(value, 32)

    def store_acc(self, offset):
        self._write(offset, self.acc, 2)

    def sub_acc(self, offset):
        self.acc = self._subtract(self.acc, self._read(offset, 2), 32)

    def compare_acc(self, offset):
        self._subtract(self.acc, self._read(offset, 2), 32, compare=True)

    def compare_al(self, value):
        self._subtract(self.al, value, 16, compare=True)

    def load_xar6(self, offset):
        self.xar6 = self._read(offset, 2)

    def store_xar6(self, offset):
        self._write(offset, self.xar6, 2)

    def acc_from_xar6(self):
        self.acc = self._nz(self.xar6, 32)

    def xar6_from_acc(self):
        self.xar6 = self.acc

    def set_dp(self, value):
        self.dp = value

    def adjust_sp(self, delta):
        self.sp = (self.sp + delta) & 0xFFFF

    def store_short(self, offset, value, condition):
        if self._condition(condition):
            self._write(offset, value)

    def zero_word(self, offset):
        self._write(offset, 0)

    def increment(self, offset):
        self._write(offset, self._read(offset) + 1)

    def or_word(self, offset, value):
        self._write(offset, self._read(offset) | value)

    def and_word(self, offset, value):
        self._write(offset, self._read(offset) & value)

    def or_al(self, offset):
        self.or_word(offset, self.al)

    def and_al(self, value):
        self._set_al(self.al & value)

    def load_and_al(self, offset, value):
        self._set_al(self._read(offset) & value)

    def shift_al(self, shift):
        self._set_al(self.al >> shift)

    def branch(self, condition, target):
        taken = self._condition(condition)
        if condition != "unc":
            self.branches.add((self.pc, taken))
        return target if taken else None

    def jump(self, target):
        return target

    def call(self, target):
        self.calls.append(self.pc + 2)
        self.sp = (self.sp + 2) & 0xFFFF
        return relocate(target, self.relocation)

    def return_from_call(self):
        if not self.calls:
            return -1
        self.sp = (self.sp - 2) & 0xFFFF
        return self.calls.pop()
