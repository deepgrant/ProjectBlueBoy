# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Repository Purpose

This is a research documentation repository for **Cascadia Motion Motor Control Unit (MCU)** integration. It consolidates findings about RS-232/CAN communication, firmware flashing, connector pinouts, and system architecture for a BlueBoy EV powertrain project.

## Structure

- `README.md` — project intro and index linking into the reference guide
- `references/README.md` — local document library, manufacturer links, revisions and hardware applicability
- `PM100_Reference_Guide.md` — primary technical reference (connectors, communication, software, system architecture)

## Key Technical Facts

**Critical J1 pins for serial/CAN:**
- J1-7 = `/PROG_ENA` (active-low boot mode enable — ground only when flashing)
- J1-12 = `TXD`, J1-35 = `RXD`, J1-22 = `GND` (RS-232)
- J1-11 = `CANA_L`, J1-33 = `CANA_H`
- J1-23 = `CANB_H`, J1-34 = `CANB_L`
- J1 pins 10, 18, 29 and 32 are reserved on Gen 2. On Gen 3 they are DIN8, AIN5, RLY5 and DIN7. Confirm the board before using either layout.

**J1 to DB9 RS-232 mapping:** J1-12→DB9 pin 2, J1-35→DB9 pin 3, J1-22→DB9 pin 5. Keep J1-22 and J1-7 separate from the 12 V system ground (PM hardware manual, p. 48).

**Termination:** 120 Ω termination is for CAN bus only — RS-232 uses no termination resistors.

**Tool roles:**
- `C2Prog` / `c2p-cli` = firmware flashing only (boot mode required)
- `RMS GUI` = normal service/diagnostics over RS-232 (run mode)
- Serial terminals can capture the normal startup data stream at 57600 8N1. RMS GUI scans free COM ports and sets its own baud rate.

**macOS serial device detection:**
```bash
ls /dev/cu.*
screen /dev/cu.usbserial-FTES73H7 57600
```

**Regen path:** Motor U/V/W → Inverter power stage → Inverter DC bus → HV battery (motor does NOT feed battery directly on separate wires)

**CAN message IDs (default base 0x0A0):**
- Broadcast (PM100 → VCU): 0x0A0–0x0AE (slow 10 Hz), 0x0A3–0x0AC (fast 100 Hz), 0x0B0 (333 Hz, fw 2042+)
- PM/RM firmware 2050 adds the 0x0B1 torque capability broadcast at the default base.
- Command (VCU → PM100): 0x0C0 (torque/speed/enable/direction)
- Parameter read/write (VCU → PM100): 0x0C1; Response (PM100 → VCU): 0x0C2
- NOTE: 0x0C8/0x0C9 do NOT exist in this protocol — the correct parameter message IDs are 0x0C1/0x0C2

## Documentation Updates

Add new technical content to `PM100_Reference_Guide.md`. Update `README.md` only if new top-level sections are added. Prefer verified hardware documentation over inferred information; note the distinction where diagrams are conceptual vs. factory-verified schematics.

Official Cascadia Motion documentation (firmware, RMS GUI downloads): `https://www.cascadiamotion.com/documentation`
