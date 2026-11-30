"""Readable reconstruction of the 2050 Gen 3 Group 1 precharge state machine."""

from dataclasses import dataclass

START, INIT, ACTIVE, COMPLETE, WAIT, FAULT = 0, 1, 2, 3, 4, 7
VOLTAGE_HIGH = 1 << 20
VOLTAGE_LOW = 1 << 21
TIMEOUT = 1 << 22


@dataclass(frozen=True)
class Calibration:
    undervoltage: int
    overvoltage: int
    minimum_rise: int
    bypass: bool = False
    precharge_idle: bool = False


@dataclass(frozen=True)
class Observation:
    tick: int
    state: int
    precharge_relay: bool
    main_relay: bool
    voltage_fault_bits: int


class Precharge:
    def __init__(self, calibration, start_tick=0):
        self.cal = calibration
        self.state = START
        self.last_tick = start_tick
        self.samples = 0
        self.last_voltage = 0
        self.precharge_relay = self.main_relay = False
        self.faults = 0
        self.relay_writes = []

    def advance(self, tick, voltage):
        self.relay_writes.clear()
        elapsed = (tick - self.last_tick) & 0xFFFF

        if self.state == START and elapsed >= 100:
            self.last_tick = tick
            self.samples = int(self.cal.bypass)
            self.state = WAIT if self.cal.bypass else INIT
        elif self.state == INIT:
            self.last_tick = tick
            self.last_voltage = voltage
            if voltage > self.cal.overvoltage:
                self.faults |= VOLTAGE_HIGH
            else:
                self._set_relays(True, self.main_relay)
                self.state = ACTIVE
        elif self.state == ACTIVE and elapsed >= 50:
            self._active_sample(tick, voltage)
        elif self.state == COMPLETE and elapsed >= 15:
            self._complete_sample(tick, voltage)

        # The replay polls the separate fault task after each VSM call.
        if self.faults:
            self.state = FAULT
            self._set_relays(False, False)

        return Observation(
            tick, self.state, self.precharge_relay, self.main_relay, self.faults
        )

    def _set_relays(self, precharge, main):
        if (precharge, main) != (self.precharge_relay, self.main_relay):
            self.precharge_relay, self.main_relay = precharge, main
            self.relay_writes.append((precharge, main))

    def _active_sample(self, tick, voltage):
        self.last_tick = tick
        self.samples += 1
        # SUBL wraps to 32 bits before the firmware's signed comparisons.
        rise = ((voltage - self.last_voltage + 2**31) % 2**32) - 2**31
        self.last_voltage = voltage
        if voltage > self.cal.overvoltage:
            self.faults |= VOLTAGE_HIGH
        elif self.cal.undervoltage < voltage and 0 <= rise < self.cal.minimum_rise:
            self._set_relays(self.precharge_relay, True)
            self._set_relays(False, True)
            self._set_relays(self.cal.precharge_idle, True)
            self.state = COMPLETE
            self.samples = 0
        if self.state == ACTIVE and self.samples >= 60:
            if voltage <= self.cal.undervoltage:
                self.faults |= VOLTAGE_LOW
            elif rise >= self.cal.minimum_rise:
                self.faults |= TIMEOUT

    def _complete_sample(self, tick, voltage):
        self.last_tick = tick
        self.samples += 1
        if self.samples not in (2, 3):
            return
        if voltage > self.cal.overvoltage:
            self.faults |= VOLTAGE_HIGH
        elif voltage < self.cal.undervoltage:
            self.faults |= VOLTAGE_LOW
        elif self.samples == 3:
            self.state = WAIT
