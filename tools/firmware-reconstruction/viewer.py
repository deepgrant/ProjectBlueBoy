"""Export a simulated key-on trace in the Release 104 diagnostic layout."""

from datetime import date

LINE_ENDING = "\r\n"
COLUMN_COUNT = 18

# Release 104 derives motor signals from columns 1–7. Leave them unused and
# keep voltage and fault words in the documented positions (8, 17, and 18).
CHANNELS = {
    7: ("DC Bus Voltage", 10, "Volts", "int", "Simulated DC bus voltage input"),
    8: ("Key Switch", 1, "State", "uint", "0 = key off and 1 = key on"),
    9: ("VSM State", 1, "State", "uint", "Firmware state while key is on"),
    10: (
        "Precharge Relay Command",
        1,
        "State",
        "uint",
        "Command at end of virtual sample",
    ),
    11: ("Main Relay Command", 1, "State", "uint", "Command at end of virtual sample"),
    16: (
        "Voltage Faults Low Word",
        1,
        "Bits",
        "uint",
        "Low word of VSM voltage fault mask",
    ),
    17: (
        "Voltage Faults High Word",
        1,
        "Bits",
        "uint",
        "High word of VSM voltage fault mask",
    ),
}


def _windows_text(lines):
    return (LINE_ENDING.join(lines) + LINE_ENDING).encode("ascii")


def _symbols():
    lines = ["# Simulation channel definitions", "#FF_DIAGDATA_LIST,"]
    for column in range(COLUMN_COUNT):
        definition = CHANNELS.get(
            column, (f"Unused {column + 1:02}", 1, "Value", "uint", "Unmodeled channel")
        )
        lines.append("#" + ",".join(map(str, definition)) + ",")
    lines.append("#FF_DIAGDATA_LIST_ENDS,")
    return _windows_text(lines)


def _samples(scenario, transitions):
    # The replay reports changes in observed state. Its input is held until
    # the next voltage sample, so expand both onto the same virtual tick grid.
    yield [0] * COLUMN_COUNT
    start = scenario.get("start_tick", 0)
    stop = transitions[-1]["tick"]
    states = {transition["tick"]: transition["values"] for transition in transitions}
    voltages = dict(scenario["voltage"])
    state = states[start]
    voltage = voltages[start]
    for tick in range(start, stop + 1):
        state = states.get(tick, state)
        voltage = voltages.get(tick, voltage)
        if not -32768 <= voltage <= 32767:
            raise ValueError(
                f"Viewer voltage exceeds its signed 16-bit range at tick {tick}"
            )
        fault_mask = state["voltage_fault_bits"]
        row = [0] * COLUMN_COUNT
        row[7] = voltage & 0xFFFF
        row[8] = 1
        row[9] = state["state"]
        row[10] = int(state["precharge_relay"])
        row[11] = int(state["main_relay"])
        row[16] = fault_mask & 0xFFFF
        row[17] = fault_mask >> 16
        yield row


def _check_existing(path, contents):
    try:
        existing = path.read_bytes()
    except FileNotFoundError:
        return
    if existing != contents:
        raise FileExistsError(f"Viewer export would overwrite {path}")


def export_viewer(directory, manifest, name, scenario, result):
    viewer = manifest.get("viewer")
    if viewer is None:
        raise ValueError(f"{manifest['id']}: no Viewer metadata for this target")
    build = manifest["build"]
    symbols_name = f"defsyms_{build}"
    if name == symbols_name:
        raise ValueError("scenario name conflicts with the Viewer symbols filename")
    release_date = date.fromisoformat(f"{build[:4]}-{build[4:6]}-{build[6:]}")
    lines = [
        f"# {release_date.month}/{release_date.day}/{release_date.year} 12:00:00 AM",
        f"# Firmware Date-code: {build}",
        f"# Firmware Version  : {manifest['release']}",
        f"# Hardware Version  : {viewer['hardware_version']}",
        f"# Hardware ID       : {viewer['hardware_id']}",
        "# Com Port          : SIMULATED",
        "# Synthetic key-on replay. X axis is virtual samples.",
        "# Viewer sample 1 is key-off. Sample 2 is the first firmware tick.",
        "",
    ]
    lines.extend(
        ",".join(f"{value:06d}" for value in row)
        for row in _samples(scenario, result["transitions"])
    )
    files = {
        directory / f"{symbols_name}.txt": _symbols(),
        directory / f"{name}.txt": _windows_text(lines),
    }
    directory.mkdir(parents=True, exist_ok=True)
    for path, contents in files.items():
        _check_existing(path, contents)
    for path, contents in files.items():
        try:
            output = path.open("xb")
        except FileExistsError:
            _check_existing(path, contents)
        else:
            try:
                with output:
                    output.write(contents)
            except OSError:
                path.unlink()
                raise
