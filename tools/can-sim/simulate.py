"""Generate BlueBoy PM100DX telemetry for an offline trace or a two-node CAN bench."""

import argparse
import math
import sys
import time
from contextlib import ExitStack
from pathlib import Path

import can
import cantools


DBC = Path(__file__).resolve().parents[2] / "references/can/20250110_PM_and_RM_CAN_DB.dbc"
SCENARIOS = ("drive", "precharge-timeout", "dropout")
TICKS_PER_SECOND = 100
DURATION = 15


def telemetry(tick, scenario):
    """Return physical signal values for one 10 ms tick of the fictional drive."""
    seconds = tick / TICKS_PER_SECOND
    timed_out = scenario == "precharge-timeout"
    precharge = max(0.0, min(1.0, (seconds - 0.5) / 1.5))
    volts = (60 if timed_out else 320) * precharge
    rpm = torque = 0
    if tick < 30:
        state = 0  # Start
    elif tick < 50:
        state = 1  # Precharge init
    elif tick < 200 or (timed_out and tick < 300):
        state = 2  # Precharge active
    elif timed_out:
        state = 7  # Fault latched
    elif tick < 230:
        state = 3  # Precharge complete
    elif tick < 260:
        state = 4  # Wait
    elif 300 <= tick < 800:
        state = 6  # Motor running, accelerating
        rpm = round(480 * (seconds - 3))
        torque = 80
    elif 800 <= tick < 1200:
        state = 6  # Motor running, regenerating
        rpm = round(600 * (12 - seconds))
        torque = -35
    else:
        state = 5  # Ready

    mechanical_watts = torque * rpm * math.tau / 60
    dc_watts = mechanical_watts / 0.9 if torque >= 0 else mechanical_watts * 0.9
    amps = dc_watts / volts if volts else 0
    signals = {
        0x0A5: {"Motor_Speed": rpm},
        0x0A6: {"DC_Bus_Current": amps},
        0x0A7: {"DC_Bus_Voltage": volts},
        0x0AA: {
            "VSM_State": state,
            "Inverter_State": 3 if state == 6 else 1,
            "Inverter_Command_Mode": 1,
            "Inverter_Enable_State": int(state == 6),
            "Direction_Command": int(state == 6),
        },
        0x0AB: {"Post_Fault_Hi": 0x0040 if state == 7 else 0},
        0x0AC: {"Commanded_Torque": torque, "Torque_Feedback": torque, "Power_On_Timer": seconds},
    }
    if tick % 10 == 0:
        heat = 0 if timed_out else min(4, max(0, seconds - 3) * 0.5)
        signals[0x0A0] = {"Module_A": 30 + heat, "Module_B": 31 + heat, "Module_C": 32 + heat}
        signals[0x0A2] = {"Motor_Temperature": 35 + heat}
    return signals


def frames_at(database, tick, scenario):
    if scenario == "dropout" and 600 <= tick < 800:
        return []
    frames = []
    for frame_id, readings in telemetry(tick, scenario).items():
        definition = database.get_message_by_frame_id(frame_id)
        values = {signal.name: 0 for signal in definition.signals}
        values.update({f"INV_{name}": value for name, value in readings.items()})
        frames.append(can.Message(
            timestamp=tick / TICKS_PER_SECOND,
            arbitration_id=frame_id,
            is_extended_id=False,
            data=definition.encode(values),
        ))
    return frames


def show_sample(database, tick, frames):
    if not frames:
        print(f"{tick / TICKS_PER_SECOND:5.1f}  (no frames)")
        return
    values = {}
    for frame in frames:
        values.update(database.decode_message(frame.arbitration_id, frame.data, decode_choices=False))
    print(f"{tick / TICKS_PER_SECOND:5.1f}  {values['INV_VSM_State']:3d}  "
          f"{values['INV_Motor_Speed']:5d}  {values['INV_DC_Bus_Voltage']:6.1f}  "
          f"{values['INV_DC_Bus_Current']:6.1f}  {values['INV_Post_Fault_Hi']:04X}")


def run(database, scenario, bus=None, writer=None):
    count = 0
    deadline = time.monotonic()
    print("    s  VSM    RPM    DC V    DC A  POST-HI")
    for tick in range(DURATION * TICKS_PER_SECOND):
        if bus is not None:
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -1 / TICKS_PER_SECOND:
                deadline = time.monotonic()  # Resume the cadence after a host stall.
            deadline += 1 / TICKS_PER_SECOND
        frames = frames_at(database, tick, scenario)
        for frame in frames:
            if bus is not None:
                bus.send(frame, timeout=0.25)
            if writer is not None:
                writer(frame)
        count += len(frames)
        if tick % TICKS_PER_SECOND == 0:
            show_sample(database, tick, frames)
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="drive")
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--log", type=Path, help="create a new candump trace with scenario-relative times")
    output.add_argument("--pcan", metavar="CHANNEL", help="send on an isolated PCAN bench channel at 250 kbit/s")
    output.add_argument("--socketcan", metavar="CHANNEL", help="send on a preconfigured Linux CAN bench channel")
    args = parser.parse_args()
    database = cantools.database.load_file(DBC)
    with ExitStack() as stack:
        bus = writer = None
        if args.log:
            stream = stack.enter_context(args.log.open("x", encoding="ascii"))
            writer = stack.enter_context(can.CanutilsLogWriter(stream, channel="can0"))
        if args.pcan or args.socketcan:
            if args.pcan:
                interface = dict(interface="pcan", channel=args.pcan, bitrate=250000)
            else:
                interface = dict(interface="socketcan", channel=args.socketcan)
            bus = stack.enter_context(can.Bus(**interface, ignore_config=True))
        count = run(database, args.scenario, bus=bus, writer=writer)
    print(f"{args.scenario}: {count} telemetry frames")


if __name__ == "__main__":
    try:
        main()
    except (can.CanError, OSError) as exc:
        sys.exit(str(exc))
