"""Replay the VSM and fault task against the same virtual inputs."""

from dataclasses import asdict

from analysis import load_program, python_source
from c28x import CPU, ExecutionGap
from precharge import FAULT, WAIT, Calibration, Observation, Precharge

VSM = 0x32249B
FAULT_POLL = 0x323D78
CLOCK = 0xF023
BYPASS = 0xF881
STATE = 0xF883
SAMPLE_TIME = 0xF884
MINIMUM_RISE = 0xF890
UNDERVOLTAGE = 0xF892
OVERVOLTAGE = 0xF71C
VOLTAGE = 0xFA7A
VOLTAGE_FAULTS = 0xFA7E
RELAYS = 0xF83C
RELAY_IDLE = 0xF83D

# RAM pages used in the traced routines, initialized at the post-boot boundary.
RAM_PAGES = (0x3BF, 0x3C0, 0x3DC, 0x3E0, 0x3E2, 0x3E4, 0x3E5, 0x3E9, 0x3CF)


def put_long(memory, address, value):
    memory[address] = value & 0xFFFF
    memory[address + 1] = (value >> 16) & 0xFFFF


def get_long(memory, address):
    return memory[address] | memory[address + 1] << 16


def replay(manifest, instructions, gaps, scenario):
    config = manifest["analysis"]
    if config.get("model") != "pm100dx-2050-precharge":
        raise ExecutionGap(
            f"{manifest['id']}: no reviewed precharge model for this target"
        )

    cal = Calibration(**scenario["calibration"])
    start = scenario.get("start_tick", 0)
    samples = scenario["voltage"]
    end = scenario["end_tick"]
    if (
        type(start) is not int
        or type(end) is not int
        or not 0 <= start <= end <= start + 65535
        or not samples
        or any(len(row) != 2 for row in samples)
        or any(
            type(tick) is not int
            or type(value) is not int
            or not -(2**31) <= value < 2**31
            for tick, value in samples
        )
        or start != samples[0][0]
        or samples[-1][0] > end
        or [tick for tick, _ in samples] != sorted({tick for tick, _ in samples})
        or any(
            type(value) is not int or not -(2**31) <= value < 2**31
            for value in (cal.undervoltage, cal.overvoltage, cal.minimum_rise)
        )
        or not 0 <= cal.undervoltage < cal.overvoltage
        or cal.minimum_rise < 0
        or type(cal.bypass) is not bool
        or type(cal.precharge_idle) is not bool
    ):
        raise ValueError("invalid calibration, tick range, or voltage samples")

    memory = {page * 64 + offset: 0 for page in RAM_PAGES for offset in range(64)}
    put_long(memory, MINIMUM_RISE, cal.minimum_rise)
    put_long(memory, UNDERVOLTAGE, cal.undervoltage)
    put_long(memory, OVERVOLTAGE, cal.overvoltage)
    memory[BYPASS] = int(cal.bypass)
    memory[RELAY_IDLE] = int(cal.precharge_idle)
    memory[SAMPLE_TIME] = start & 0xFFFF

    program, gap_reasons = load_program(python_source(instructions, gaps))
    cpu = CPU(
        program, memory, config["ram_code_copy"], gap_reasons, watch_address=RELAYS
    )
    model = Precharge(cal, start)
    trace = []
    mismatch = None
    relay_writes = []
    voltage = 0
    voltage_updates = dict(samples)
    status = "incomplete"
    error = None
    for tick in range(start, end + 1):
        voltage = voltage_updates.get(tick, voltage)
        memory[CLOCK] = tick & 0xFFFF
        put_long(memory, VOLTAGE, voltage)
        expected = model.advance(tick, voltage)
        cpu.watch_writes.clear()
        last_relay_pair = relay_bits(memory[RELAYS])
        try:
            cpu.run(VSM)
            if get_long(memory, VOLTAGE_FAULTS):
                cpu.run(FAULT_POLL)
        except ExecutionGap as exc:
            status = "blocked"
            error = {"tick": tick, "reason": str(exc)}
            break
        writes = []
        for value in cpu.watch_writes:
            pair = relay_bits(value)
            if pair != last_relay_pair:
                writes.append(pair)
                last_relay_pair = pair
        if writes:
            relay_writes.append({"tick": tick, "values": writes})
        relays = memory[RELAYS]
        actual = Observation(
            tick,
            memory[STATE],
            bool(relays & 1),
            bool(relays & 2),
            get_long(memory, VOLTAGE_FAULTS),
        )
        # Keep the trace compact while comparing both outputs on every tick.
        if not trace or observation_key(actual) != trace[-1]["values"]:
            trace.append({"tick": tick, "values": observation_key(actual)})
        if actual != expected or writes != model.relay_writes:
            status = "mismatch"
            mismatch = {
                "tick": tick,
                "voltage": voltage,
                "generated": asdict(actual),
                "readable": asdict(expected),
                "generated_relay_writes": writes,
                "readable_relay_writes": model.relay_writes,
            }
            break
        if actual.state in (WAIT, FAULT):
            status = "matched"
            break
    return {
        "status": status,
        "first_difference": mismatch,
        "execution_gap": error,
        "transitions": trace,
        "relay_writes": relay_writes,
        "branch_arms": sorted(cpu.branches),
    }


def relay_bits(word):
    return bool(word & 1), bool(word & 2)


def observation_key(observation):
    fields = asdict(observation)
    del fields["tick"]
    return fields
