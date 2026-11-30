# PM100 Motor Inverter — Engineer's Reference Guide

**Target audience**: Engineers with a solid electrical background who are new to electric vehicle powertrain systems.
This guide covers the Cascadia Motion / Rinehart Motion Systems PM100 AC motor inverter: connectors,
communication interfaces, software tools, and system integration.

Select a redrawn diagram to open its scalable SVG and zoom in on a pin number, circuit or message field.

**Repository:** `https://github.com/deepgrant/ProjectBlueBoy`

> **Contributing edits:** This document is maintained in a GitHub repository. If you are unfamiliar with GitHub and would like to suggest corrections or additions, see [Appendix B](#appendix-b--editing-this-document-on-windows) for a step-by-step guide to editing and submitting changes on Windows — no prior Git experience required.

---

## Contents

1. [System Architecture Overview](#1-system-architecture-overview)
2. [Power Connections](#2-power-connections)
3. [J1 Connector — 35-Pin AMPSEAL](#3-j1-connector--35-pin-ampseal)
4. [J2 Connector — 23-Pin AMPSEAL](#4-j2-connector--23-pin-ampseal)
5. [Input/Output Electrical Details](#5-inputoutput-electrical-details)
6. [RS-232 Serial Interface](#6-rs-232-serial-interface)
7. [CAN Bus Interface](#7-can-bus-interface)
8. [RMS GUI Software](#8-rms-gui-software)
   - [PM100DX troubleshooting checklist](#811-pm100dx-troubleshooting-checklist)
9. [C2Prog Firmware Flashing](#9-c2prog-firmware-flashing)
10. [Vehicle State Machine (VSM)](#10-vehicle-state-machine-vsm)
11. [Regenerative Braking](#11-regenerative-braking)
12. [Key Configuration Parameters](#12-key-configuration-parameters)
13. [Glossary](#13-glossary)
14. [References](#14-references) and [offline document library](references/README.md)

---

## 1. System Architecture Overview

The PM100 is a **3-phase AC motor inverter** — it converts DC from a high-voltage battery pack into
3-phase AC to drive an electric motor. It also manages vehicle-level logic (enable/disable, pre-charge
sequencing, fault handling) through an internal Vehicle State Machine (VSM).

[![Traction power passes through the fused contactors, DC link and bridge to the three-phase motor. J2 receives logic power and feedback. J1 carries CAN, service and pedal signals.](images/schematics/pm100dx-guide/powertrain.png)](images/schematics/pm100dx-guide/powertrain.svg)

[PM100DX datasheet](references/legacy/PM100_Propulsion_Inverter_Datasheet.pdf)

**Why two voltage domains?**

- **PM100DX traction bus** operates at 50–400 VDC. The datasheet lists 420 V as the overvoltage trip. [PM100 datasheet, DX column](references/legacy/PM100_Propulsion_Inverter_Datasheet.pdf)
- **12V logic bus**: powers the DSP, communication, and relay drivers — ordinary automotive wiring.

These are isolated from each other inside the inverter.

---

## 2. Power Connections

### 2.1 DC Power (HV Bus)

The PM100 has two large DC wire ports at the rear: **DC+** and **DC−**.

The PM100DX has a 440 µF DC link. The factory diagram puts a fused resistor and pre-charge contactor in a branch parallel to the main contactor. Both branches connect the fused pack positive to the inverter's DC+ terminal. The inverter charges through the resistor before closing the main contactor. [PM hardware manual, pp. 33–34 and 43](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)

[![Fused pack positive splits into the main contactor and a parallel fused resistor and pre-charge contactor. The DC link capacitance is across DC+ and DC−.](images/schematics/pm100dx-guide/precharge.png)](images/schematics/pm100dx-guide/precharge.svg)

The manufacturer's 320 V sizing example uses 600 Ω and a 50 W wire-wound resistor with a suitable short-term rating. The PM100DX row on p. 34 gives the model's maximum pre-charge resistance. Component selection depends on the installed pack voltage and the resistor's pulse rating. [PM hardware manual, p. 34](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)

### 2.1.1 Contactor Coil Control — PM100 Relay Outputs

With VSM pre-charge configured, the PM100 sequences both contactors through its pre-charge states. Both outputs
are **hi-side (12V) drivers** — the PM100 sources current by applying BATT+ to the output pin.
The contactor coil sits between that pin and GND; it is **not** a ground-switching output.

| Contactor | PM100 Output | Pin | Driver Type |
|-----------|-------------|-----|-------------|
| Pre-charge contactor | RLY1 | J2-21 | Hi-side (sources 12V) |
| Main HV contactor | RLY2 | J2-7 | Hi-side (sources 12V) |

**Coil wiring for each contactor:**

[![Switched BATT+ powers two internal high-side switches. J2-21 drives the pre-charge coil and J2-7 drives the main coil. Both return to battery negative at J2-6 and J2-14.](images/schematics/pm100dx-guide/contactor-coils.png)](images/schematics/pm100dx-guide/contactor-coils.svg)

[PM hardware manual, coil wiring on p. 43](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=43)

- **To close contactor**: PM100 connects output pin to BATT+ → 12V across coil → contactor closes
- **To open contactor**: PM100 opens switch → pin floats → no current → contactor opens

⚠️ **Check coil current**: hi-side drivers are rated **1.5 A continuous**. Verify your chosen
contactor's coil draws less than this at 12V. The Tyco EV200AAANA (RMS p/n 77-0025) is confirmed
compatible.

### 2.2 3-Phase AC Output

Terminals **Phase A, Phase B, Phase C** connect to the motor windings. Order determines rotation
direction. Match the phase order to the motor and its position-feedback calibration. Use shielded cable with metallic cable
glands into the inverter for EMI suppression. [PM hardware manual, pp. 32–33 and 45–46](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)

### 2.3 Wiring Torque Values

For the PM100DX M25 assembly on the Swindon drawing, the HV ferrule clamp specification is **6 ± 1 N·m** and the access plug is **3 N·m**. Tighten the gland cover until its seal compresses against the outer cable insulation. The PM family HV manual illustrates the clamp inspection on pp. 9–10. Match the installed gland to the drawing before using these values. [Swindon sheet 1](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.01.pdf) · [PM family HV connection manual](references/legacy/PM_Family_HV_Connection_Manual_Rev0.6.pdf)

---

## 3. J1 Connector — 35-Pin AMPSEAL

**Connector**: TE Connectivity / AMP AMPSEAL **776164-1** (35-position plug, IP67)
**Crimp contacts**: **770854-1** (16–20 AWG / 0.5–1.25 mm²)

J1 carries the analog and digital control inputs, RS-232, and CAN connections.

### 3.1 Physical Layout

On Swindon sheet 1, the **rear (wire-entry) view** has the latch at the top and cavity 1 at upper left. J1 has 12, 11 and 12 cavities in its three rows. The mating face is mirrored. Use the molded cavity numbers and the labeled front/rear views when checking a harness. [Swindon sheet 1, upper right](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.01.pdf) · [TE plug assembly instructions](references/connectors/TE_AMPSEAL_408-3229_RevF.pdf)

**Identify the control board before using the tables below.** Sections 3.2–3.3 show the early Gen 2 J1 assignments. The Swindon low-voltage sheet depicts the Gen 3 layout. RMS GUI reports G2 or G3. The Gen 3 supplement identifies standard PM100DX hardware version 2342 as Gen 2 and 23450 as Gen 3. The manufacturer documents give different serial-number cutovers, so confirm the hardware version on the unit. [Gen 3 supplement, p. 3](references/legacy/PM100_Gen3_Features_Rev0.2.pdf) · [PM hardware manual, pp. 12–14](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)

| J1 cavity | Gen 2 | Gen 3 |
|---|---|---|
| 4 / 16 / 27 | RTD1 / RTD2 / RTD3 | AOUT / AIN6 / RLY6 |
| 5 / 6 | RTD4 / RTD5, fixed PT100 | RTD1 / RTD2, selectable PT100 or PT1000 |
| 10 / 18 / 29 / 32 | Reserved | DIN8 / AIN5 / RLY5 / DIN7 |

The RS-232 assignments (12, 35, 22) and Program Enable (7) are common to both. [Swindon sheet 2](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.00.png) · [PM hardware manual, pp. 12–14 and 48](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)

**Gen 3 J1 pin map.** Read the plug from the wire-entry side with the latch up. The numbered circles match the pin table. The printable set also covers J2 and the two circuits on Swindon sheet 2. [Five-page wiring reference (PDF)](images/schematics/pm100dx-low-voltage/pm100dx-low-voltage.pdf) · [Ignition and start](images/schematics/pm100dx-low-voltage/ignition-start.png) · [Pedals and switches](images/schematics/pm100dx-low-voltage/control-inputs.png) · [Source documents by page](images/schematics/pm100dx-low-voltage/references.png)

[![Gen 3 J1 wire-entry view and 35-pin table. Outlined cavities 2, 15, 17 and 19 are analog sensor returns.](images/schematics/pm100dx-low-voltage/junction-1.png)](images/schematics/pm100dx-low-voltage/junction-1.svg)

**Sensor returns (AGND).** J1-2, J1-15, J1-17 and J1-19 provide the inverter’s analog 0 V reference. The sensor’s return wire completes its circuit at J1. Its signal wire goes to an analog input, where the inverter measures the voltage relative to AGND. J1-2 is the designated accelerator return. J1-15, J1-17 and J1-19 are available for other analog sensors, with no fixed pairing to adjacent inputs. Keep AGND separate in the harness from chassis, 12 V battery negative (J2-6 and J2-14), and RS-232 ground (J1-22). [PM hardware manual, pp. 12–15](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=12) · [Analog ground wiring, p. 51](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=51)

For the accelerator potentiometer, J1-1 supplies +5 V to one end, J1-2 connects to the return end, and J1-13 (AIN1) reads the moving contact. The brake pedal wiper goes to J1-25 (AIN3). Swindon labels its return AGND and leaves the cavity unspecified. [Swindon sheet 2](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.00.png) · [Pedal wiring diagram](images/schematics/pm100dx-low-voltage/control-inputs.png)

<details>
<summary>View the original Swindon low-voltage drawing (issue 00, sheet 2 of 3)</summary>

[![Project photograph of Swindon drawing 180-100-002.00 showing the two pin tables, ignition circuit and control inputs](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.00.png)](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.00.png)

Swindon prints **0.8 A** beside the +5 V supplies. Cascadia specifies **80 mA total** shared by J1-1, J1-14, J1-26, J1-28 and J2-1. The redraw uses Cascadia’s limit. [PM hardware manual, p. 51](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=51)

</details>

### 3.2 Pin Assignments by Function Group

[![Gen 2 J1 wire-entry locator and grouped signals. J1-4, 16 and 27 are Pt1000 inputs. Pins 5 and 6 are Pt100. Pins 10, 18, 29 and 32 are reserved.](images/schematics/pm100dx-guide/j1-gen2-groups.png)](images/schematics/pm100dx-guide/j1-gen2-groups.svg)

[PM hardware manual, Gen 2 and Gen 3 assignments on pp. 12–14](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=12)

### 3.3 Complete Pin Reference Table


| Pin | Signal    | Dir | Function                  | Notes                                  |
| --- | --------- | --- | ------------------------- | -------------------------------------- |
| 1   | XDCR_PWR  | Out | +5V transducer power      | Accel pedal supply; 80 mA total        |
| 2   | AGND      | —   | Analog ground             | Accelerator pedal return               |
| 3   | AIN4      | In  | Analog input 4 (0–5V)     | Unassigned by default                  |
| 4   | RTD1      | In  | PT1000 RTD input          | 1000 Ω at 0°C                          |
| 5   | RTD4      | In  | PT100 RTD input           | 100 Ω at 0°C                           |
| 6   | RTD5      | In  | PT100 RTD input           | 100 Ω at 0°C                           |
| 7   | /PROG_ENA | In  | Boot loader enable        | Active LOW; float for normal operation |
| 8   | DIN2      | In  | /REV_ENA — Reverse enable | STG; ground to reverse                 |
| 9   | DIN5      | In  | Spare digital input       | STB; apply 12V to activate             |
| 10  | —         | —   | RESERVED                  | Do NOT connect                         |
| 11  | CANA_L    | I/O | CAN A Low                 | CAN bus differential −                 |
| 12  | TXD       | Out | RS-232 transmit           | Signal out FROM PM100                  |
| 13  | AIN1      | In  | Analog input 1 (0–5V)     | Throttle/accelerator pedal wiper       |
| 14  | XDCR_PWR  | Out | +5V transducer power      | Spare; shares 80 mA budget             |
| 15  | AGND      | —   | Analog ground             | General analog sensor return           |
| 16  | RTD2      | In  | PT1000 RTD input          |                                        |
| 17  | AGND      | —   | Analog ground             | General analog sensor return           |
| 18  | —         | —   | RESERVED                  | Do NOT connect                         |
| 19  | AGND      | —   | Analog ground             | General analog sensor return           |
| 20  | DIN3      | In  | /BRAKE_SW — Brake switch  | STG; ground when brake applied         |
| 21  | DIN6      | In  | Spare digital input       | STB; apply 12V to activate             |
| 22  | GND       | —   | RS-232 signal reference   | DB9 pin 5 (see §6.2)                   |
| 23  | CANB_H    | —   | CAN B High                | Reserved — do not connect              |
| 24  | AIN2      | In  | Analog input 2 (0–5V)     | Motor thermistor with external pull-up |
| 25  | AIN3      | In  | Analog input 3 (0–5V)     | Brake pedal wiper                      |
| 26  | XDCR_PWR  | Out | +5V transducer power      | Spare; shares 80 mA budget             |
| 27  | RTD3      | In  | PT1000 RTD input          |                                        |
| 28  | XDCR_PWR  | Out | +5V transducer power      | Spare; shares 80 mA budget             |
| 29  | —         | —   | RESERVED                  | Do NOT connect                         |
| 30  | DIN1      | In  | /FWD_ENA — Forward enable | STG; ground to drive forward           |
| 31  | DIN4      | In  | Spare digital input       | STG; ground to activate                |
| 32  | —         | —   | RESERVED                  | Do NOT connect                         |
| 33  | CANA_H    | I/O | CAN A High                | CAN bus differential +                 |
| 34  | CANB_L    | —   | CAN B Low                 | Reserved — do not connect              |
| 35  | RXD       | In  | RS-232 receive            | Signal in TO PM100                     |


---

## 4. J2 Connector — 23-Pin AMPSEAL

**Connector**: TE Connectivity / AMP AMPSEAL **770680-1** (23-position plug, IP67)
**Crimp contacts**: **770854-1** (16–20 AWG / 0.5–1.25 mm²) — same as J1

J2 carries: 12V logic power, motor position feedback (resolver or encoder), and relay driver outputs.

### 4.1 Physical Layout

J2 has 8, 7 and 8 cavities in its three rows. In the **rear (wire-entry) view**, with the latch at the top, cavity 1 is at upper left and cavity 23 at lower right. Match the molded numbers to the face you are viewing. [Swindon sheet 1, J2 front and rear views](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.01.pdf)

[![J2 wire-entry view and 23-pin table showing encoder, resolver, relay, 12 V and reserved cavities](images/schematics/pm100dx-low-voltage/junction-2.png)](images/schematics/pm100dx-low-voltage/junction-2.svg)

### 4.2 Pin Assignments by Function Group

[![J2 groups the switched 12 V supply, returns, relay drivers, encoder, resolver and three reserved cavities. The numbered locator is a rear wire-entry view.](images/schematics/pm100dx-guide/j2-groups.png)](images/schematics/pm100dx-guide/j2-groups.svg)

[PM hardware manual, J2 pin assignments on pp. 14–15](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=15)

### 4.3 Complete Pin Reference Table


| Pin | Signal   | Dir | Function                                    |
| --- | -------- | --- | ------------------------------------------- |
| 1   | XDCR_PWR | Out | +5V encoder supply                          |
| 2   | ENCZ     | In  | Encoder index (one pulse per revolution)    |
| 3   | /EXC     | Out | Resolver excitation return (differential −) |
| 4   | COS      | In  | Resolver cosine winding +                   |
| 5   | —        | —   | RESERVED — do not connect                   |
| 6   | GND      | —   | 12V logic power return (primary)            |
| 7   | RLY2     | Out | Hi-side relay driver — Main contactor       |
| 8   | BATT+    | In  | 12V ignition power (primary)                |
| 9   | ENCA     | In  | Encoder channel A                           |
| 10  | GND      | —   | Encoder signal ground                       |
| 11  | SIN      | In  | Resolver sine winding +                     |
| 12  | /COS     | In  | Resolver cosine winding −                   |
| 13  | —        | —   | RESERVED — do not connect                   |
| 14  | GND      | —   | 12V logic power return (redundant)          |
| 15  | RLY3     | Out | Lo-side relay driver — OK indicator         |
| 16  | ENCB     | In  | Encoder channel B                           |
| 17  | EXC      | Out | Resolver excitation output + (12 kHz)       |
| 18  | /SIN     | In  | Resolver sine winding −                     |
| 19  | GND      | —   | Resolver shield ground                      |
| 20  | —        | —   | RESERVED — do not connect                   |
| 21  | RLY1     | Out | Hi-side relay driver — Pre-charge contactor |
| 22  | RLY4     | Out | Lo-side relay driver — Fault indicator      |
| 23  | BATT+    | In  | 12V ignition power (redundant — wire both)  |


### 4.4 Relay Driver Wiring

[![The high-side switch precedes the load and supplies positive voltage. For low-side outputs the load is fed from positive and the internal switch completes its return.](images/schematics/pm100dx-guide/relay-drivers.png)](images/schematics/pm100dx-guide/relay-drivers.svg)

[PM hardware manual, high-side and low-side outputs on pp. 56–57](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=56)

---

## 5. Input/Output Electrical Details

### 5.1 Analog Inputs (AIN1–AIN4)

The inverter measures pedal position and motor temperature through analog inputs referenced to J1 AGND. [PM100 user manual, p. 24](references/Ref2_PM100_User_Manual_2011.pdf#page=24) · [PM hardware manual, pp. 50–51](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=50)

[![The analog input uses a 300 kΩ pull-up, a 41.2 kΩ series resistor and two filter capacitors. An external NTC thermistor connects AIN2 (J1-24) to AGND.](images/schematics/pm100dx-guide/analog-input.png)](images/schematics/pm100dx-guide/analog-input.svg)

**Accelerator and brake pedal wiring**

[![Pedal potentiometer wiring. J1-1 supplies the accelerator, J1-13 reads its wiper and J1-2 is its return. The brake wiper goes to J1-25.](images/schematics/pm100dx-low-voltage/control-inputs.png)](images/schematics/pm100dx-low-voltage/control-inputs.svg)


| Parameter      | Value                                     |
| -------------- | ----------------------------------------- |
| Input range    | 0–5.00 V                                  |
| ADC resolution | 12-bit (1.22 mV/step)                     |
| Gain accuracy  | ±5%                                       |
| Offset         | ±50 mV typical                            |
| Pull-up to +5V | 300 kΩ (weak, mainly for fault detection) |


### 5.2 RTD Temperature Inputs

Gen 2 uses five fixed-type RTD inputs. Gen 3 uses J1-5 and J1-6 for two selectable RTDs. [PM100 Gen 3 supplement, p. 4](references/legacy/PM100_Gen3_Features_Rev0.2.pdf)

RTDs (Resistance Temperature Detectors) are precision resistors whose resistance changes predictably
with temperature. The PM100 supports two standard types.

[![A Pt100 or Pt1000 sensor is connected between its RTD input and J1 AGND. Gen 2 has five fixed-type inputs and Gen 3 has two software-selectable inputs.](images/schematics/pm100dx-guide/rtd-inputs.png)](images/schematics/pm100dx-guide/rtd-inputs.svg)

### 5.3 Digital Inputs

The PM100 has two families of digital input, depending on whether the switch connects to ground
or to battery positive.

[![DIN1–4 activate when grounded and use an internal pull-up. DIN5–6 and Gen 3 DIN7–8 activate when switched to battery positive. The table gives the operating thresholds.](images/schematics/pm100dx-guide/digital-inputs.png)](images/schematics/pm100dx-guide/digital-inputs.svg)

[PM hardware manual, input circuits and thresholds on pp. 53–55](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=53)

**Default digital input assignments**

Use the digital-input return shown in the PM control wiring diagram. The 12 V power returns are on J2-6 and J2-14. [PM hardware manual, pp. 15 and 44](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)


| Pin   | Signal | Default Assignment        | How to Activate |
| ----- | ------ | ------------------------- | --------------- |
| J1-30 | DIN1   | /FWD_ENA — Forward Enable | Switch to GND   |
| J1-8  | DIN2   | /REV_ENA — Reverse Enable | Switch to GND   |
| J1-20 | DIN3   | /BRAKE_SW — Brake Switch  | Switch to GND   |
| J1-31 | DIN4   | Unassigned                | Switch to GND   |
| J1-9  | DIN5   | Unassigned                | Apply 12V       |
| J1-21 | DIN6   | Unassigned                | Apply 12V       |


⚠ **Never activate both /FWD_ENA and /REV_ENA simultaneously** — this is a conflict and will
prevent the inverter from running.

### 5.4 Motor Position Feedback

The PM100 uses different feedback sensors depending on motor type:

[![Induction motors use quadrature A/B signals with encoder power and return. A resolver uses excitation out, sine and cosine differential inputs, and a cable shield termination.](images/schematics/pm100dx-guide/motor-feedback.png)](images/schematics/pm100dx-guide/motor-feedback.svg)

[PM hardware manual, encoder and resolver interfaces on pp. 48–49](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=48)

---

## 6. RS-232 Serial Interface

RS-232 is a point-to-point serial standard used here for bench service and diagnostics. It is NOT
a network — only one device can be connected to the PM100 at a time.

### 6.1 Serial Parameters

Use these settings for passive serial data capture in a terminal. RMS GUI 1.4.8 configures the port automatically. [PM software manual, §§1.1.2.1 and 3](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf)


| Parameter      | Value                                  |
| -------------- | -------------------------------------- |
| Baud rate      | **57,600 bps**                         |
| Data bits      | 8                                      |
| Parity         | None                                   |
| Stop bits      | 1                                      |
| Flow control   | None (no RTS/CTS)                      |
| Voltage levels | RS-232 (±12V logic, inverted from TTL) |


### 6.2 Wiring: J1 to PC DB9 (or USB-to-Serial Adapter)

Use a USB-to-RS-232 adapter with RS-232 voltage levels. Run DB9 pin 5 to J1-22. **Keep J1-22 and J1-7 separate from the vehicle’s 12 V system ground.** The PM100/150 wiring diagram shows the programming switch between J1-7 and J1-22. Leave it open at normal power-up. [PM hardware manual, pp. 47–48](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf)

![PM100DX RS-232 service wiring. J1-12 transmits to DB9 pin 2, J1-35 receives from DB9 pin 3, and J1-22 connects to DB9 pin 5. The switch between J1-7 and J1-22 is open for RMS GUI.](images/schematics/pm100dx-rs232-wiring.png)

The drawing shows the wire-entry side of the J1 plug and the mating face of the adapter’s male DB9. The socket layout below shows the wire side of the mating female connector. [Scalable drawing (SVG)](images/schematics/pm100dx-rs232-wiring.svg)

[![Viewed from the wire side of the female DB9 harness socket, the upper row is 1 through 5 from left to right and the lower row is 6 through 9. Connect only pins 2, 3 and 5.](images/schematics/pm100dx-guide/db9-female.png)](images/schematics/pm100dx-guide/db9-female.svg)

### 6.3 Testing the Serial Connection

**On macOS:**

```bash
# Step 1: List all serial ports — look for your USB-to-serial adapter
ls /dev/cu.*
# Expected when adapter connected: /dev/cu.usbserial-XXXXXXXX
# If only /dev/cu.Bluetooth-Incoming-Port appears: adapter not detected

# Step 2: Open the serial port (use the device name from Step 1)
screen /dev/cu.usbserial-FTES73H7 57600
# Press Ctrl+A then K to exit screen

# Step 3: Loopback test (proves your adapter works, before connecting to PM100)
# Physically short TX to RX pins on the adapter's DB9 connector, then:
screen /dev/cu.usbserial-FTES73H7 57600
# Type characters — they should echo back if loopback is working
```

**On Windows**, use [§8.1 Connecting on Windows](#81-connecting-on-windows) for a live GUI session. To test only the adapter, disconnect it from the inverter. If needed, loop DB9 pins 2 and 3 together and type into a terminal with local echo off. Characters should return with the loop fitted and stop returning when it is removed. Remove the loop and close the terminal before reconnecting the inverter.

At normal startup, the PM firmware can broadcast serial acquisition records in hexadecimal text and switch modes when RMS GUI connects. A silent terminal alone does not identify a driver failure. [PM software manual, §§1.1.1 and 3](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf)

---

## 7. CAN Bus Interface

CAN (Controller Area Network) is a differential serial bus that supports multiple devices on a single
twisted pair. In an EV, CAN is typically how the vehicle controller commands the inverter.

The CAN tables in Appendix C were transcribed from protocol 5.9. Protocol 6.3 and both manufacturer PM/RM DBC files are available for decoding captures. The release 2050 DBC also includes torque capability at default ID 0x0B1. Use the installed firmware and configured CAN offset to choose the applicable signals. [CAN documents and databases](references/README.md#can-and-fault-diagnosis)

### 7.1 Physical Layer

[![CAN high and CAN low run continuously along the trunk. Two 120 Ω resistors bridge high to low at opposite ends. Short branches connect the VCU and BMS.](images/schematics/pm100dx-guide/can-bus.png)](images/schematics/pm100dx-guide/can-bus.svg)

[PM hardware manual, CAN A settings on p. 47](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=47)

> **Detailed CAN specifications** — frame structure, data format conventions, all broadcast
> message byte definitions, command message 0x0C0, parameter messages 0x0C1/0x0C2, EEPROM
> parameter addresses, timeout behaviour, and BMS integration are documented in
> [Appendix C — CAN Protocol Detail](#appendix-c--can-protocol-detail).


### 7.2 Build a PCAN-USB service cable

Use a **female 9-pin D-sub (DE-9F)** to mate with the PCAN-USB. Use a solder-cup connector and backshell with a cable clamp, or a female D-sub breakout with labeled terminals for bench work. The laptop powers the adapter over USB. Label the cable **BlueBoy CAN A** and keep the RS-232 lead for RMS GUI. The two connectors carry different electrical signals on the same pins. [PEAK connector pinout](https://www.peak-system.com/products/hardware/external-pc-interfaces/pcan-usb/) · [BlueBoy serial lead](images/schematics/pm100dx-rs232-wiring.png)

| DE-9F pin | Conductor | Vehicle end |
|---|---|---|
| 7 | CAN High | CAN A High branch, continuous to PM100DX J1-33 |
| 2 | CAN Low | CAN A Low branch, continuous to PM100DX J1-11 |
| 3 | CAN reference, where provided | Use the harness's documented CAN reference. J1-22 is the RS-232 reference. |

PEAK also assigns pin 6 to CAN ground. One reference conductor on pin 3 suffices for the two-adapter bench below. Leave the other positions empty, including optional supply pins 1 and 9. Use 120 Ω characteristic-impedance CAN twisted pair for High and Low. Keep the twist close to the terminals, insulate the joints, and clamp the jacket in the backshell. Use the molded pin numbers. The solder side mirrors the mating face. [PCAN-USB manual, §4](https://www.peak-system.com/produktcd/Pdf/English/PCAN-USB_UserMan_eng.pdf)

For a removable lead, fit a keyed three-position connector at the far end and mark its cavities H, L and REF. Make a matching short branch at the vehicle CAN A trunk. The project drawings identify H and L at J1 but do not establish a third CAN reference wire on the installed harness. If adding contacts to empty J1 cavities, use the existing 35-position AMPSEAL plug, contacts matched to the wire, and the specified crimp tool. Verify the cavities from the wire-entry view before closing the wedge lock. [J1 pin map](images/schematics/pm100dx-low-voltage/junction-1.png) · [TE assembly instructions](references/connectors/TE_AMPSEAL_408-3229_RevF.pdf)

**Check the cable before connecting either device.** With the loose, unterminated cable disconnected at both ends, check near-zero resistance from pin 7 to H, pin 2 to L, and pin 3 to REF if fitted. Each conductor should be open to the others. On an unpowered bench harness with two fixed 120 Ω resistors installed, one across H and L at each end, expect about 60 Ω across H and L. Keep termination at the two physical ends when adding a short service branch to an existing bus. [CAN topology](images/schematics/pm100dx-guide/can-bus.png)

### 7.3 Test the cable with the BlueBoy CAN simulator

The [simulator](tools/can-sim/simulate.py) encodes 15 seconds of synthetic telemetry using the [Cascadia PM/RM DBC](references/can/20250110_PM_and_RM_CAN_DB.dbc). Motor RPM, DC voltage and current, state, faults and torque use a nominal 100 Hz cadence. Module and motor temperatures use 10 Hz. Each of the eight identifiers uses its standard 11-bit default ID and eight-byte payload. Unmodeled fields contain zero. The simulator needs no inverter, traction battery or vehicle power.

From the project root, use a Python 3.10+ virtual environment. On Windows, the following commands set it up and create an offline candump trace with timestamps in seconds from simulated key-on. On macOS or Linux, use `python3 -m venv .venv` and substitute `.venv/bin/python` for the Windows interpreter path.

~~~powershell
py -3 -m venv .venv
.\.venv\Scripts\python -m pip install -r tools/can-sim/requirements.txt
.\.venv\Scripts\python tools/can-sim/simulate.py --scenario drive --log drive.log
~~~

| Scenario | Expected result at the receiver |
|---|---|
| `drive` | Precharge rises to 320 V, VSM reaches Ready (5) and Running (6), RPM rises to 2,400, and current changes sign during regen. The drive ends at zero RPM in Ready. |
| `precharge-timeout` | DC voltage stalls at 60 V. At 3 s the VSM enters Fault (7). Frame `0x0AB` changes to `00 00 40 00 00 00 00 00` (POST bit 22). |
| `dropout` | All frames stop from 6.00 s until 8.00 s and then resume. Use this to verify the display's stale-data indication and recovery. |

**Physical cable test.** Use an isolated two-node bench. Plug the cable under test into the receiving PEAK adapter. Connect its keyed end to a mating bench pigtail wired to H, L and CAN ground on a second CAN channel. With two PCAN-USBs, both D-subs use pins 7, 2 and 3 respectively. Terminate each end once, accounting for any fitted adapter termination. Keep the bench disconnected from the vehicle. One computer can host both adapters. [PEAK wiring and termination](https://www.peak-system.com/produktcd/Pdf/English/PCAN-USB_UserMan_eng.pdf)

1. Install PEAK's driver, PCAN-Basic and PCAN-View. Identify the two channels. This example assigns `PCAN_USBBUS1` to the sender.
2. Open PCAN-View on the **other physical channel** in classic CAN mode at **250 kbit/s**. Leave listen-only unchecked so the receiver acknowledges frames. An empty transmit list is sufficient.
3. Start the sender with the command below. Capture on the receiving channel and compare the fault bytes and timing with the table. A trace received on that second channel exercises the cable and both transceivers. The offline `--log` option exercises the decoder in software.

~~~powershell
.\.venv\Scripts\python tools/can-sim/simulate.py --pcan PCAN_USBBUS1 --scenario precharge-timeout
~~~

A Linux SocketCAN interface can serve as the second channel. Configure its bench interface for classic CAN at 250 kbit/s, bring it up, and use `--socketcan can0` in place of `--pcan PCAN_USBBUS1`, substituting the actual bench interface name. [PEAK drivers](https://www.peak-system.com/products/hardware/external-pc-interfaces/pcan-usb/) · [SocketCAN](https://docs.kernel.org/networking/can.html)

## 8. RMS GUI Software

RMS GUI is a Windows application that communicates with the PM100 over RS-232 and configures the port automatically.
It is the primary service tool for bench testing, configuration, and diagnostics.

[![RMS GUI uses bidirectional RS-232 to monitor the inverter, access memory, save configuration and check faults. C2Prog handles firmware and vehicle inputs or CAN control the drive.](images/schematics/pm100dx-guide/rms-gui.png)](images/schematics/pm100dx-guide/rms-gui.svg)

### 8.1 Connecting on Windows

1. In Windows **Device Manager → Ports (COM & LPT)**, unplug and reconnect the USB-to-RS-232 adapter. Note the device name and COM number that disappear and return. This tests whether Windows recognizes the adapter.
2. Close C2Prog and any serial terminal. Apply the inverter's normal 12 V logic power, with J1-7 Program Enable open. Traction voltage is unnecessary for this check.
3. Start RMS GUI. Version 1.4.8 scans available COM ports and sets the baud rate itself. Record the COM number, hardware generation, firmware version and date shown by the GUI, and save the factory EEPROM values before changing settings. [PM software manual, §§1.1 and 5](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf) · [PM getting started guide, p. 3](references/legacy/PM_Getting_Started_Rev0.3.pdf)

#### 8.1.1 PM100DX troubleshooting checklist

If RMS GUI already shows live data, capture the fault and state **before cycling power or clearing faults**. For serial and bootloader checks, keep traction voltage isolated and use only 12 V logic power. Start with the row that matches what you see.

| What you see | What to check |
|---|---|
| **Drive stays disabled or enters a safe state.** RMS GUI still shows live data. | Open **Check Faults**. Record the power-on self-test (POST) and Run fault codes, **VSM State**, and **Inverter Enable Lockout**. Decode any faults and correct the cause. Keep the inverter disabled and the torque command at zero before clearing a fault. If the only indication is CAN enable lockout, check that the vehicle controller has sent a **Disable** command. [Fault codes](#0x0ab--fault-codes--100-hz) · [Internal states](#0x0aa--internal-states--100-hz) · [PM software manual, p. 38](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf#page=38) |
| **EEPROM Update Required** appears after a firmware change. | Review the existing vehicle calibration and any new parameters against the firmware release. Use the documented EEPROM access and programming procedure to accept the verified settings. This fault requires calibration acceptance to clear. [PM software manual, §9.6.2](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf#page=38) |
| No COM entry appears, or Windows shows a device warning | Identify the adapter by its name or **Properties → Details → Hardware Ids**. Check the manufacturer's driver for that model. If the same adapter stopped working after a driver update, Windows provides **Properties → Driver → Roll Back Driver** when a previous driver is available. [Microsoft driver instructions](https://support.microsoft.com/en-us/windows/hardware/drivers/update-drivers-through-device-manager-in-windows) |
| **COM port appears, but RMS GUI never shows a firmware version.** | Close C2Prog and any serial terminal. Verify 12 V at the inverter’s J2 supply and return. Boot with **J1-7 open**. Check inverter TX **J1-12 → DB9-2**, inverter RX **J1-35 ← DB9-3**, and signal ground **J1-22 ↔ DB9-5**. RMS GUI 1.4.8 selects its own baud rate. [RS-232 wiring diagram](images/schematics/pm100dx-rs232-wiring.svg) · [J2 pin table](#43-complete-pin-reference-table) |
| RMS GUI identifies firmware but reports missing or incorrect symbols | The serial link has responded. Obtain the symbols for that firmware date from the PM release package. For **Gen 2**, select `defsyms_YYYYMMDD_G2.txt` in **Memory Window → File**. For Gen 3, the GUI selects the matching symbols when present in its folder. [PM software manual, p. 9](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf) · [PM/RM release notes, p. 1](references/legacy/PM_RM_Firmware_2050_Release_Notes.pdf) |
| **RMS GUI reads live values but rejects a parameter change.** | Record the parameter name and exact error. Check that the parameter is writable for the installed firmware. For an EEPROM change, disable the inverter, save the existing calibration, follow the access and programming procedure, then read the value back. [PM software manual, §§1.1.2.1 and 9.6.2](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf) |
| **C2Prog opens the COM port but stops at autobaud.** | The initial bootloader handshake has failed. Close RMS GUI and any terminal. For an intended flash, fully remove 12 V logic power, connect **J1-7 to J1-22**, then reapply logic power with the jumper fitted. Keep both pins separate from chassis and 12 V negative. Confirm the board’s DSP target and matching firmware image before clicking **Program**, which can start a write. To return to normal boot, remove logic power, open the jumper, then repower. [Target selection](#91-dsp-target-selection) · [Flashing procedure](#93-step-by-step-flashing-procedure) · [PM hardware manual, p. 48](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=48) |

**If neither tool gets a reply**, disconnect the adapter from the inverter and run the loopback test. A pass verifies the PC and adapter only. Check harness continuity with power off, or try a known-good cable and USB-to-RS-232 adapter such as the FTDI US232R listed by Cascadia. If CAN diagnostics are available, listen during a normal boot for **Internal States** (default ID `0x0AA`) and **Fault Codes** (default ID `0x0AB`), allowing for the configured CAN ID offset. Receiving those frames confirms the application is running and lets you read its state independently of RS-232. [Adapter loopback test](#63-testing-the-serial-connection) · [PM hardware manual, pp. 47–48](references/legacy/PM_RM_Hardware_User_Manual_Rev3.8.pdf#page=47)

If there is still no reply after checking logic power, the harness, a known-good adapter and the boot jumper, send the inverter serial number, hardware revision, any RMS GUI firmware version or fault codes, and the full C2Prog log to [Cascadia Motion support](https://www.cascadiamotion.com/support) for a bench-recovery assessment.

### 8.2 CM Diagnostic Data Viewer

The **CM Diagnostic Data Viewer** is a separate Windows tool provided by Cascadia Motion for offline analysis of inverter data logs and fault snapshots. It complements RMS GUI but does not require a live RS-232 connection — it works on saved log files captured from the PM100.

| | RMS GUI | CM Diagnostic Data Viewer |
|---|---|---|
| Connection | Live RS-232 | Offline — reads saved log files |
| Use case | Real-time parameters, config, fault monitoring | Replay and inspect fault snapshots after the fact |
| When to use | During bench testing and commissioning | Post-incident fault analysis |

In RMS GUI, **Download Diag Data** saves the inverter's capture. Open that file in the viewer with the date-matched symbols available. Raw CAN diagnostic frames need conversion into the GUI layout first. [Capture manual, §2](references/legacy/Download_Diagnostic_Data_Rev0.4.pdf) · [Viewer manual, §§1–2](references/legacy/Diagnostic_Data_Viewer_User_Manual_Rev4.0.pdf) · [Cascadia viewer downloads](https://app.box.com/s/u0b3yx87set8b3e41w93io0zrq6bpe1u)

---

## 9. C2Prog Firmware Flashing

C2Prog is a third-party tool (codeskin.com) that writes firmware `.hex` files to the PM100's DSP
via RS-232. It uses the TI serial bootloader built into the DSP chip.

If C2Prog stops at autobaud, start with the [PM100DX troubleshooting checklist](#811-pm100dx-troubleshooting-checklist).

### 9.1 DSP Target Selection


| Your Hardware                      | C2Prog Target Setting |
| ---------------------------------- | --------------------- |
| Hardware version starts with "234" | `28234_30MHz`         |
| Documented -FP option             | `28335_30MHz`         |


Read the installed hardware version and select the processor and oscillator specified for that board and release. RMS lists 28234 / 30 MHz for standard Gen 2/3 PM units and a separate target for the Gen 5 option. Identify the board and save the current EEPROM configuration before choosing an image. [PM software manual, §§1–2](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf)

### 9.2 Firmware Groups

For PM/RM release **2050**, Group 1 covers motor types 0–59, Group 2 covers most types 60 and above, and Group 3 is specifically for motor type 195. Use the notes supplied with the exact release and the motor type for the installed unit. [PM/RM 2050 release notes, p. 1](references/legacy/PM_RM_Firmware_2050_Release_Notes.pdf)

### 9.3 Step-by-Step Flashing Procedure

[![Save the configuration, select the board and HEX image, power down logic, close J1-7 to J1-22 and repower. Program, then power down, open J1-7, reboot and verify firmware.](images/schematics/pm100dx-guide/firmware-programming.png)](images/schematics/pm100dx-guide/firmware-programming.svg)

[PM software manual, C2Prog procedure on pp. 14–16](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf#page=14)

⚠ **Critical warnings**:

- Never leave /PROG_ENA (J1-7) grounded during normal operation — the inverter will not run.
- Do not interrupt 12V power mid-flash — this can corrupt firmware and may require factory recovery.
- Newer command-line alternatives: `c2p-cli` (current) or `C2ProgShell.exe` (legacy) — same pin procedure applies.

---

## 10. Vehicle State Machine (VSM)

The VSM is firmware logic inside the PM100 that manages the drive enable sequence. It protects the
vehicle and inverter from improper state transitions. You can observe the current VSM state in
RMS GUI or via CAN message 0x0AA.

[![States 0–6 form the normal start sequence. A detected fault leads to 7. Key-off shutdown is 14 and EEPROM recycle-power status is 15. These are separate conditions.](images/schematics/pm100dx-guide/vsm-states.png)](images/schematics/pm100dx-guide/vsm-states.svg)

[PM software manual, VSM states on pp. 32–39](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf#page=32)

---

## 11. Regenerative Braking

Regenerative braking converts kinetic energy back into electrical energy when decelerating. It is
a key EV feature but is often misunderstood in terms of the physical current path.

[![Drive transfers energy from the pack through the DC link and bridge to the motor. Regeneration reverses that transfer as the motor generates and the inverter returns energy to the pack.](images/schematics/pm100dx-guide/regen.png)](images/schematics/pm100dx-guide/regen.svg)

[PM software manual, regen torque and braking torque settings](references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf)

---

## 12. Key Configuration Parameters

These EEPROM parameters are read/written via RMS GUI or CAN parameter messages. Values persist
through power cycles.


| Address | Parameter          | Description                                               | Typical Value                              |
| ------- | ------------------ | --------------------------------------------------------- | ------------------------------------------ |
| 0x011B  | Inv_Cmd_Mode       | **0** = CAN control; **1** = Analog/switch (VSM)          | 1 for standalone; 0 for vehicle controller |
| 0x0116  | Run_Mode           | **0** = Torque control; **1** = Speed control (demo only) | 0                                          |
| 0x012B  | Key_Switch_Mode    | **0** = Simple on/off; **1** = Ignition + START signal    | 0                                          |
| 0x0110  | Motor_Torque_Limit | Maximum motoring torque (Nm × 10)                         | Application-specific                       |
| 0x0111  | Regen_Torque_Limit | Maximum regen braking torque (Nm × 10)                    | Application-specific                       |
| 0x0107  | Pedal_Lo           | Pedal voltage at which regen begins (V × 100)             | Tune on bench                              |
| 0x010C  | Pedal_Hi           | Pedal voltage at which full torque is reached (V × 100)   | Tune on bench                              |
| 0x011A  | Gamma_Adjust       | Motor magnetic alignment offset (degrees × 10, ±3599)     | Motor-specific                             |
| 0x0119  | Motor_Type         | Motor profile selection (0–255)                           | Motor-specific                             |
| 0x0106  | Inv_OverTemp_Limit | Inverter over-temp shutdown threshold (°C × 10)           | Manufacturer default                       |
| 0x0121  | Mtr_OverTemp_Limit | Motor over-temp shutdown threshold (°C × 10)              | Motor-specific                             |
| 0x0104  | DC_Volt_Limit      | Maximum DC bus voltage before fault (V)                   | ~450V for 400V systems                     |


**CAN-specific parameters:**


| Parameter Name                    | Description                                             |
| --------------------------------- | ------------------------------------------------------- |
| CAN_ID_Offset_EEPROM              | Shifts all CAN IDs by this offset (default: 0x0A0 base) |
| CAN_Bit_Rate_EEPROM               | Bus speed: 125, 250, 500, or 1000 kbps                  |
| CAN_Term_Res_Present_EEPROM       | Enable internal 120 Ω terminator on CAN A               |
| CAN_Command_Message_Active_EEPROM | Enable reception of 0x0C0 command messages              |


---

## 13. Glossary


| Term                             | Definition                                                                                                                                                                          |
| -------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **AGND**                         | Analog Ground — the reference return for low-level sensor signals. Kept separate from power ground to reduce noise interference on signal measurements.                             |
| **AMPSEAL**                      | A family of sealed automotive connectors from TE Connectivity (formerly AMP). They are weatherproof (IP67) and designed for harsh environments.                                     |
| **BMS**                          | Battery Management System — electronics that monitor and protect the high-voltage battery pack (state of charge, cell balancing, over-temperature, etc.).                           |
| **CAN**                          | Controller Area Network — a serial communication bus standard (ISO 11898) widely used in vehicles. Differential pair (CAN_H and CAN_L), very robust to electrical noise.            |
| **CAN 2.0A**                     | The standard frame format of CAN, using 11-bit message identifiers. Allows up to 2048 unique message IDs.                                                                           |
| **DC Bus**                       | The high-voltage DC line inside the inverter that connects the battery pack to the IGBT switching stage. Contains a large capacitor (440 µF in the PM100DX).                         |
| **DSP**                          | Digital Signal Processor — a specialized processor optimized for math-intensive control algorithms. The PM100 uses a TI TMS320F28234.                                               |
| **EEPROM**                       | Electrically Erasable Programmable Read-Only Memory — non-volatile storage where configuration parameters are saved and survive power cycles.                                       |
| **Encoder (quadrature)**         | A position feedback sensor with two square-wave outputs (A and B) 90° out of phase, allowing the controller to determine shaft position and direction. Used with induction motors.  |
| **Field-Oriented Control (FOC)** | A motor control technique that independently controls the torque-producing (IQ) and flux-producing (ID) current components. Enables precise, efficient control of AC motors.        |
| **Flux**                         | The magnetic field inside the motor. In FOC, the D-axis current (ID) controls flux magnitude. Induction motors require a minimum flux current to operate.                           |
| **GND**                          | Ground — the 0V reference for the 12V logic system. Distinct from AGND (analog signal returns) and the HV battery negative.                                                         |
| **HV**                           | High Voltage — refers to the main traction battery bus (typically 100–800 VDC in EVs). Always treated as potentially lethal.                                                        |
| **ID / IQ**                      | In Field-Oriented Control: **ID** = D-axis current (controls magnetic flux, little torque), **IQ** = Q-axis current (directly produces torque).                                     |
| **IGBT**                         | Insulated Gate Bipolar Transistor — the high-power switching device in the inverter bridge. Six IGBTs (or equivalent MOSFETs) commutate the 3-phase motor current.                  |
| **Inverter**                     | A power electronics device that converts DC to AC by rapidly switching the IGBT bridge. "Inverter" and "motor controller" are often used interchangeably in EV contexts.            |
| **IP67**                         | Ingress Protection rating — dust-tight (6) and waterproof to 1 meter for 30 minutes (7). The AMPSEAL connector IP rating.                                                           |
| **NTC**                          | Negative Temperature Coefficient — a type of thermistor whose resistance decreases as temperature increases. Commonly used for motor winding temperature sensing.                   |
| **/PROG_ENA**                    | Program Enable — an active-low digital input on J1-7. When connected to J1-22 at power-up, causes the DSP to enter serial bootloader mode for firmware flashing instead of normal operation.  |
| **Pre-charge**                   | The process of slowly charging the inverter's DC link capacitor through a series resistor before closing the main contactor, to prevent high inrush current.                        |
| **PT100 / PT1000**               | Platinum Resistance Temperature Detectors (RTDs). PT100 = 100 Ω at 0°C, PT1000 = 1000 Ω at 0°C. Resistance increases linearly with temperature (~0.385%/°C).                        |
| **PWM**                          | Pulse Width Modulation — the technique used to synthesize AC waveforms from a DC source by switching transistors on/off at high frequency (typically 8–20 kHz).                     |
| **Regenerative Braking**         | Using the motor as a generator during deceleration to recover kinetic energy back into the battery. The inverter controls this process; current flows back through the DC bus.      |
| **Resolver**                     | A rotary electromagnetic sensor (similar to a transformer) used to measure shaft angle. More robust than encoders for high-vibration environments. Used with PM synchronous motors. |
| **RS-232**                       | A serial communication standard (EIA-232). Point-to-point, ±12V logic, used here for bench service and firmware flashing. Not suitable for multi-drop networks.                     |
| **RTD**                          | Resistance Temperature Detector — a temperature sensor based on precise resistance change with temperature. More accurate than thermistors. See PT100 and PT1000.                   |
| **STB**                          | Switch-To-Battery — a digital input type where the switch connects to battery positive (12V). Input is active when 12V is applied. See DIN5, DIN6.                                  |
| **STG**                          | Switch-To-Ground — a digital input type where the switch connects to ground (0V). Input is active when grounded. Most common type for EV control inputs.                            |
| **Torque**                       | Rotational force, measured in Newton-meters (Nm). In the PM100 CAN protocol, torque values are scaled as Nm × 10 (integer).                                                         |
| **XDCR_PWR**                     | Transducer Power — the PM100's regulated +5 V output for external sensors. J1-1, J1-14, J1-26, J1-28 and J2-1 share an 80 mA total limit. |
| **VSM**                          | Vehicle State Machine — firmware logic in the PM100 that manages power-on sequencing, pre-charge, enable logic, and fault handling.                                                 |


---

## 14. References

The table below lists the source documents used to compile this reference guide. Where content is derived from a specific source, the section notes it. If the BlueBoy firmware version differs from the document versions listed here, cross-check the relevant source before relying on specific byte offsets, parameter addresses, or scaling factors.

| Ref | Document | Version / Date | Publisher | Local Copy | Notes |
|-----|----------|---------------|-----------|------------|-------|
| [1] | CAN Protocol | Rev 5.9, 25 Feb 2022 | Cascadia Motion | [references/Ref1_Cascadia_Motion_CAN_Protocol_Rev5.9.pdf](references/Ref1_Cascadia_Motion_CAN_Protocol_Rev5.9.pdf) | Source for the original Appendix C tables. Protocol 6.3 and the PM/RM release notes extend that baseline. |
| [2] | PM100 User Manual | 3/8/2011 | Rinehart Motion Systems LLC | [references/Ref2_PM100_User_Manual_2011.pdf](references/Ref2_PM100_User_Manual_2011.pdf) | Primary source for connector pinouts (§3, §4), power connections (§2), VSM (§10), pre-charge (§3.3.2), RS-232 (§6), and I/O electrical details (§5). |
| [3] | PM100DX Inverter Drawing | 180-100-002.00 / .01 | Swindon Powertrain / SWIND EV | [.00 (sheet 2, PNG)](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.00.png) · [.01 (sheet 1, PDF)](references/Ref3_PM100DX_Inverter_Drawing_180-100-002.01.pdf) | Issue 00 sheet 2 shows low-voltage wiring. Issue 01 sheet 1 shows connector views, ratings and dimensions. |
| [4] | PM100 MotoHawk CAN Library | — | New Eagle / Rinehart | [references/Ref4_Rinehart_PM100_CAN_Library.pdf](references/Ref4_Rinehart_PM100_CAN_Library.pdf) | Supplementary CAN signal definitions. |
| [5] | AMPSEAL Connector Catalog | 54285-2, Aug 2015 | TE Connectivity | [references/Ref5_TE_AMPSEAL_Datasheet.pdf](references/Ref5_TE_AMPSEAL_Datasheet.pdf) | J1 connector PN 776164-1, J2 connector PN 770680-1, crimp contact PN 770854-1. Full AMPSEAL series catalog covering dimensions, ordering info, and tooling. |

The [PM100DX document library](references/README.md) indexes the PM hardware and software manuals, CAN Protocol 6.3 and DBCs, diagnostics, connectors, and motor-specific guides. Each entry identifies the publisher and the applicable hardware or firmware.

### Firmware version notes for §7 (CAN)

Several CAN message formats changed across firmware releases. If RMS GUI shows a firmware version outside the ranges below, verify the affected messages against [Ref 1] directly.

| Firmware version | Change |
|---|---|
| Before fw 1953 | Bytes 6–7 of 0x0C0 (Torque Limit) not supported — send `0x0000` |
| Before fw 1995 | 0x0A3 uses four 16-bit analog inputs; fw 1995+ packs six 10-bit inputs |
| Before fw 2042 | 0x0B0 (333 Hz high-speed message) does not exist; disabled by default even when present |
| Before fw 2048 | Speed Command bytes (0x0C0 bytes 2–3) only used in Speed Mode; fw 2048+ also applies as Max Speed override in Torque Mode |
| PM/RM fw 2050 | Adds torque-capability message 0x0B1 at the default base. Use the 2050 package DBC for its two torque signals. |
| Gen 5 / CM only | Rolling counter (§C.10) and bits 4–7 of 0x0C0 byte 5 not present on PM Gen 2 (PM100) |

**To identify the firmware version on BlueBoy's unit:** connect RMS GUI and read the firmware version displayed on the main screen, or read CAN message 0x0AE at the default base. Bytes 2–3 carry the software version, 4–5 carry MMDD and 6–7 carry YYYY. [PM/RM CAN database](references/can/20240815_PM_and_RM_CAN_DB.dbc)

---

## Appendix A — CAN Bus Concepts

### A.1 Dominant and Recessive Bits

Every bit transmitted on a CAN bus is either **dominant** or **recessive** — these are the two logic states of the differential pair.

| State | Logic | Voltage (typical) | Behaviour |
|---|---|---|---|
| Dominant | 0 | CAN_H ~3.5 V, CAN_L ~1.5 V (~2 V differential) | Wins if two nodes transmit simultaneously |
| Recessive | 1 | CAN_H and CAN_L both ~2.5 V (~0 V differential) | Loses to a dominant bit |

The key property is that **dominant overrides recessive** on the wire. If one node transmits dominant (0) and another simultaneously transmits recessive (1), the bus reads dominant. This is how CAN handles arbitration — the node with the lower message ID (more leading zeros in its 11-bit identifier) wins the bus without a collision or retransmission.

**Recessive bits in the EOF field** mean the transmitting node releases the bus — it stops driving the differential voltage and allows the line to float back to its idle state (~0 V differential). The 7 recessive EOF bits signal to all other nodes that the frame is complete and the bus is free.

In practice this is handled entirely by the CAN controller hardware. It is only relevant when debugging at the electrical level with an oscilloscope.

---

## Appendix B — Editing This Document on Windows

The repository is hosted on GitHub at `https://github.com/deepgrant/ProjectBlueBoy`. The recommended way to contribute updates on Windows is **GitHub Desktop** + **VS Code**.

### B.1 Recommended Tools

| Tool | Purpose | Download |
|---|---|---|
| GitHub Desktop | Clone repo, commit, push/pull — no command line needed | `https://desktop.github.com` |
| VS Code | Edit Markdown files with live preview | `https://code.visualstudio.com` |
| Markdown Preview Enhanced (VS Code extension) | Side-by-side rendered preview while editing | Install from VS Code Extensions panel |

### B.2 First-Time Setup

1. Install **GitHub Desktop** and sign in with your GitHub account.
2. Click **File → Clone Repository** → enter `deepgrant/ProjectBlueBoy` → choose a local folder → **Clone**.
3. Install **VS Code**, then open the cloned folder via **File → Open Folder**.
4. Install the **Markdown Preview Enhanced** extension (search in the Extensions panel, Ctrl+Shift+X).

### B.3 Contributor Workflow — Fork and Pull Request (Recommended)

Rather than editing `main` directly, the recommended approach is to **fork the repository** and submit changes via a **pull request (PR)**. This keeps `main` stable and allows changes to be reviewed before merging.

**One-time setup:**
1. Open `https://github.com/deepgrant/ProjectBlueBoy` in a browser and click **Fork** (top right). This creates your own copy of the repo under your GitHub account.
2. In GitHub Desktop, clone your fork: **File → Clone Repository** → select your forked copy.

**For each set of changes:**
1. In GitHub Desktop, click **Current Branch → New Branch** and give it a descriptive name (e.g. `update-can-section`).
2. Open the folder in VS Code, make your edits, and save.
3. Switch back to GitHub Desktop — your changes appear under *Changes*.
4. Add a summary and click **Commit to `update-can-section`**.
5. Click **Push origin** to upload the branch to your fork on GitHub.
6. GitHub will prompt you to **Open Pull Request** — click it, add a brief description of what you changed, and submit.
7. The repo owner reviews the PR and merges it into `main` when ready.

### B.4 Making and Saving Changes

1. Open the file you want to edit in VS Code (e.g. `PM100_Reference_Guide.md`).
2. Press **Ctrl+Shift+V** to open a live Markdown preview alongside the editor.
3. Make your edits and save (**Ctrl+S**).
4. Follow the commit and push steps in §B.3 above.

### B.5 Keeping Your Copy Up to Date

Before starting any edits, sync your fork with the upstream repository:

1. In GitHub Desktop click **Fetch origin** to check for new changes.
2. If the upstream `main` has moved ahead of your fork, click **Branch → Merge into Current Branch** and select `upstream/main`.

This avoids conflicts when your PR is reviewed.

---

## Appendix C — CAN Protocol Detail

This appendix describes PM100 CAN messages at the default base ID.
The original tables follow Cascadia Motion CAN Protocol Rev 5.9. The 0x0B1 entry cites the PM/RM release 2050 database.
See [§14 References](#14-references) for firmware version compatibility notes.

### C.1 CAN Frame Structure

A CAN 2.0A (standard frame) message has the following layout. Understanding this helps when using a CAN analyser or writing code to send/receive PM100 messages.

[![Frame order is SOF, 11-bit identifier, RTR, IDE, reserved r0, DLC, data, CRC with delimiter, ACK with delimiter, then seven EOF bits.](images/schematics/pm100dx-guide/can-frame.png)](images/schematics/pm100dx-guide/can-frame.svg)

[Bosch CAN Specification 2.0, Part B §3.1.1](https://www.canlab.cz/sites/default/files/pages/download/Can2spec.pdf)

> **Dominant / recessive:** CAN uses two bus states rather than high/low logic. See [Appendix A.1](#a1-dominant-and-recessive-bits) for an explanation.

**For all PM100 messages:**

| Field | Value | Notes |
|---|---|---|
| Frame type | Standard (CAN 2.0A) | 11-bit identifiers |
| DLC | 8 | All PM100 messages are always 8 bytes |
| RTR | 0 | PM100 never uses remote frames |
| Bus speed | 250 kbps (default) | Configurable: 125, 250, 500, or 1000 kbps |

The **11-bit identifier** is what you set as a filter in a CAN analyser or subscribe to in code. For example, to read DC bus voltage you listen for ID `0x0A7`. To command the motor you transmit ID `0x0C0`.

The **8 data bytes** are the application payload — the byte layouts are in [§C.4](#c4-broadcast-message-byte-definitions) and [§C.5](#c5-command-message--0x0c0-vehicle--pm100).

### C.2 Data Format Conventions


All multi-byte values in CAN messages are **little-endian**: byte 0 is the least significant byte
(LSB) and byte 1 is the most significant byte (MSB). The format types used across all messages:

| Format Name      | Encoding                              | Scale / Units                     | Range                     |
|------------------|---------------------------------------|-----------------------------------|---------------------------|
| Temperature      | Signed 16-bit int (little-endian)     | Actual °C × 10                    | −3276.8 to +3276.7 °C     |
| Low Voltage      | Signed 16-bit int                     | Actual volts × 100                | −327.68 to +327.67 V      |
| High Voltage     | Signed 16-bit int                     | Actual volts × 10                 | −3276.8 to +3276.7 V      |
| Current          | Signed 16-bit int                     | Actual amps × 10                  | −3276.8 to +3276.7 A      |
| Torque           | Signed 16-bit int                     | Actual N·m × 10                   | −3276.8 to +3276.7 N·m    |
| Angle            | Signed 16-bit int                     | Actual degrees × 10               | 0.0 to ±359.9°            |
| Angular Velocity | Signed 16-bit int                     | Actual RPM (1:1)                  | −32768 to +32767 RPM      |
| Frequency        | Signed 16-bit int                     | Actual Hz × 10                    | −3276.8 to +3276.7 Hz     |
| Flux             | Signed 16-bit int                     | Actual Webers × 1000              | −32.768 to +32.767 Wb     |
| Power            | Signed 16-bit int                     | Actual kW × 10                    | −3276.8 to +3276.7 kW     |
| Boolean          | Unsigned 8-bit                        | 0 = false/off, 1 = true/on        | 0 or 1                    |

**Example — decoding a 16-bit little-endian value:**
If bytes 0,1 of a temperature message read `0x0E 0xEE`, the raw value is `0xEE0E = 60942`.
As a signed 16-bit number this is 60942 → but since temperature range is −3276.8 to +3276.7,
treat as unsigned or check sign bit. For a typical positive temperature: raw = `0x01F4 = 500` →
500 ÷ 10 = **50.0 °C**.

### C.3 Broadcast Message Map

The PM100 can broadcast enabled telemetry in either VSM or CAN mode.
The default base identifier is 0x0A0. CAN ID Offset changes that base. EEPROM parameter 148 (CAN Active Messages Lo Word) selects broadcasts 0x0A0–0x0AF. The high word governs the additional messages shown below.

[![Map of broadcasts 0x0A0 through 0x0B1, with nominal rates, contents and the active-message bit and mask. High-speed and torque-capability messages depend on firmware.](images/schematics/pm100dx-guide/can-broadcast.png)](images/schematics/pm100dx-guide/can-broadcast.svg)

[CAN Protocol rev 6.3, broadcast map on pp. 17–18](references/can/Cascadia_Motion_CAN_Protocol_Rev6.3.pdf#page=17)

**Broadcast rate notes:** "Slow" group (10 Hz) = 0x0A0, 0x0A1, 0x0A2, 0x0A9, 0x0AE.
The fast group normally uses 100 Hz. Diagnostic data (0x0AF) and the high-speed message (0x0B0) have fixed rates. Starting with firmware version 2025, the fast and slow rates are configurable
via EEPROM parameters CAN Fast Msg Rate (addr 235) and CAN Slow Msg Rate (addr 236).
Setting either rate to 0 disables that group.

### C.4 Broadcast Message Byte Definitions

All messages are 8 bytes, little-endian. Byte pairs are listed as [Lo byte, Hi byte].

---

#### 0x0A0 — Temperatures #1 (IGBT Module Temperatures) — 10 Hz

| Bytes | Signal               | Format      | Scale    | Description                        |
|-------|----------------------|-------------|----------|------------------------------------|
| 0, 1  | Module A Temperature | Temperature | °C × 10  | IGBT module Phase A temperature    |
| 2, 3  | Module B Temperature | Temperature | °C × 10  | IGBT module Phase B temperature    |
| 4, 5  | Module C Temperature | Temperature | °C × 10  | IGBT module Phase C temperature    |
| 6, 7  | Gate Driver Board Temp | Temperature | °C × 10 | Gate driver board temperature     |

Example: bytes `[0xD0, 0x07, 0xD0, 0x07, 0xD0, 0x07, 0xD0, 0x07]` →
all four temperatures = 0x07D0 = 2000 → 200.0 °C.

---

#### 0x0A1 — Temperatures #2 (Control Board + RTD Inputs) — 10 Hz

| Bytes | Signal                | Format      | Scale   | Description                        |
|-------|-----------------------|-------------|---------|-------------------------------------|
| 0, 1  | Control Board Temp    | Temperature | °C × 10 | Control PCB temperature             |
| 2, 3  | RTD #1 Temperature    | Temperature | °C × 10 | Temperature from RTD input #1       |
| 4, 5  | RTD #2 Temperature    | Temperature | °C × 10 | Temperature from RTD input #2       |
| 6, 7  | RTD #3 Temperature    | Temperature | °C × 10 | Temperature from RTD input #3 (Gen 2 only) |

---

#### 0x0A2 — Temperatures #3 (Motor + Shudder) — 10 Hz

| Bytes | Signal                       | Format      | Scale    | Description                                     |
|-------|------------------------------|-------------|----------|-------------------------------------------------|
| 0, 1  | Coolant Temp / RTD #4 Temp   | Temperature | °C × 10  | Gen 2: RTD #4; Gen 5/CM: estimated coolant temp |
| 2, 3  | Hot Spot Temp / RTD #5 Temp  | Temperature | °C × 10  | Gen 2: RTD #5; Gen 5/CM: estimated internal hot spot |
| 4, 5  | Motor Temperature            | Temperature | °C × 10  | Filtered motor temp sensor value                |
| 6, 7  | Torque Shudder               | Torque      | N·m × 10 | Torque value used in shudder compensation       |

---

#### 0x0A3 — Analog Input Voltages — 100 Hz

**For firmware before version 1995 (4 analog inputs, 16-bit each):**

| Bytes | Signal          | Format      | Scale     | Description               |
|-------|-----------------|-------------|-----------|---------------------------|
| 0, 1  | Analog Input #1 | Low Voltage | volts × 100 | Voltage on AIN1 (0–5 V) |
| 2, 3  | Analog Input #2 | Low Voltage | volts × 100 | Voltage on AIN2           |
| 4, 5  | Analog Input #3 | Low Voltage | volts × 100 | Voltage on AIN3           |
| 6, 7  | Analog Input #4 | Low Voltage | volts × 100 | Voltage on AIN4           |

**For firmware version 1995 and later (6 analog inputs, 10-bit each packed into bits):**

| Bits    | Signal          | Format      | Scale     | Description               |
|---------|-----------------|-------------|-----------|---------------------------|
| 0–9     | Analog Input #1 | Low Voltage | volts × 100 | Voltage on AIN1         |
| 10–19   | Analog Input #2 | Low Voltage | volts × 100 | Voltage on AIN2         |
| 20–29   | Analog Input #3 | Low Voltage | volts × 100 | Voltage on AIN3         |
| 32–41   | Analog Input #4 | Low Voltage | volts × 100 | Voltage on AIN4         |
| 42–51   | Analog Input #5 | Low Voltage | volts × 100 | Voltage on AIN5         |
| 52–61   | Analog Input #6 | Low Voltage | volts × 100 | Voltage on AIN6         |

---

#### 0x0A4 — Digital Input Status — 100 Hz

| Byte | Signal          | Format  | Description                                 |
|------|-----------------|---------|---------------------------------------------|
| 0    | Digital Input #1 | Boolean | Forward switch status                       |
| 1    | Digital Input #2 | Boolean | Reverse switch status                       |
| 2    | Digital Input #3 | Boolean | Brake switch status                         |
| 3    | Digital Input #4 | Boolean | REGEN disable switch status                 |
| 4    | Digital Input #5 | Boolean | Ignition switch status                      |
| 5    | Digital Input #6 | Boolean | Start switch status                         |
| 6    | Digital Input #7 | Boolean | Valet mode status                           |
| 7    | Digital Input #8 | Boolean | Digital Input #8 status                    |

---

#### 0x0A5 — Motor Position Information — 100 Hz

| Bytes | Signal                   | Format           | Scale        | Description                                  |
|-------|--------------------------|------------------|--------------|----------------------------------------------|
| 0, 1  | Motor Angle (Electrical) | Angle            | degrees × 10 | Electrical angle from encoder/resolver       |
| 2, 3  | Motor Speed              | Angular Velocity | RPM (1:1)    | Measured motor speed                         |
| 4, 5  | Electrical Output Freq   | Frequency        | Hz × 10      | Actual electrical output frequency           |
| 6, 7  | Delta Resolver Filtered  | Angle            | degrees × 10 | Calibration value; range ±180°; 270° = −90°  |

---

#### 0x0A6 — Current Information — 100 Hz

| Bytes | Signal          | Format  | Scale    | Description                              |
|-------|-----------------|---------|----------|------------------------------------------|
| 0, 1  | Phase A Current | Current | amps × 10 | Measured phase A current                |
| 2, 3  | Phase B Current | Current | amps × 10 | Measured phase B current                |
| 4, 5  | Phase C Current | Current | amps × 10 | Measured phase C current                |
| 6, 7  | DC Bus Current  | Current | amps × 10 | Calculated DC bus current               |

Example: DC bus current bytes `[0x64, 0x00]` → 0x0064 = 100 → 10.0 A.

---

#### 0x0A7 — Voltage Information — 100 Hz

| Bytes | Signal           | Format       | Scale      | Description                                                       |
|-------|------------------|--------------|------------|-------------------------------------------------------------------|
| 0, 1  | DC Bus Voltage   | High Voltage | volts × 10 | Measured DC bus voltage                                           |
| 2, 3  | Output Voltage   | High Voltage | volts × 10 | Calculated output (peak line-neutral)                             |
| 4, 5  | VAB / Vd Voltage | High Voltage | volts × 10 | Phase A–B voltage when disabled; Vd voltage when enabled          |
| 6, 7  | VBC / Vq Voltage | High Voltage | volts × 10 | Phase B–C voltage when disabled; Vq voltage when enabled          |

Example: DC bus voltage bytes `[0xC4, 0x09]` → 0x09C4 = 2500 → 250.0 V.

---

#### 0x0A8 — Flux Information — 100 Hz

| Bytes | Signal        | Format  | Scale          | Description              |
|-------|---------------|---------|----------------|--------------------------|
| 0, 1  | Flux Command  | Flux    | Webers × 1000  | Commanded flux           |
| 2, 3  | Flux Feedback | Flux    | Webers × 1000  | Estimated flux           |
| 4, 5  | Id Feedback   | Current | amps × 10      | D-axis current feedback  |
| 6, 7  | Iq Feedback   | Current | amps × 10      | Q-axis current feedback  |

---

#### 0x0A9 — Internal Voltages (Power Rail Monitor) — 10 Hz

| Bytes | Signal              | Format      | Scale       | Description                  |
|-------|---------------------|-------------|-------------|------------------------------|
| 0, 1  | 1.5 V Reference     | Low Voltage | volts × 100 | Internal 1.5 V rail          |
| 2, 3  | 2.5 V Reference     | Low Voltage | volts × 100 | Internal 2.5 V rail          |
| 4, 5  | 5.0 V Reference     | Low Voltage | volts × 100 | Internal 5.0 V rail          |
| 6, 7  | 12 V System Voltage | Low Voltage | volts × 100 | 12 V system supply           |

---

#### 0x0AA — Internal States — 100 Hz

This message carries packed status information across all 8 bytes. Several fields are bit-level.

| Byte | Bit(s) | Signal                   | Values / Meaning                                                              |
|------|--------|--------------------------|-------------------------------------------------------------------------------|
| 0    | all    | VSM State                | 0=Start, 1=Pre-charge Init, 2=Pre-charge Active, 3=Pre-charge Complete,       |
|      |        |                          | 4=Wait, 5=Ready, 6=Motor Running, 7=Blink Fault Code,                        |
|      |        |                          | 14=Shutdown in Process, 15=Recycle Power                                      |
| 1    | all    | PWM Frequency            | kHz (Gen 5/CM: currently active PWM frequency)                                |
| 2    | all    | Inverter State           | 0=Power On, 1=Stop, 2=Open Loop, 3=Closed Loop, 4=Wait,                      |
|      |        |                          | 8=Idle Run, 9=Idle Stop (5–7, 10–12 = internal states)                       |
| 3    | 0      | Relay 1 Status           | 1 = Relay 1 active                                                            |
|      | 1      | Relay 2 Status           | 1 = Relay 2 active                                                            |
|      | 2      | Relay 3 Status           | 1 = Relay 3 active                                                            |
|      | 3      | Relay 4 Status           | 1 = Relay 4 active                                                            |
|      | 4      | Relay 5 Status           | 1 = Relay 5 active                                                            |
|      | 5      | Relay 6 Status           | 1 = Relay 6 active                                                            |
| 4    | 0      | Inverter Run Mode        | 0 = Torque Mode, 1 = Speed Mode                                               |
|      | 5–7    | Active Discharge State   | 0=Disabled, 1=Enabled/waiting, 2=Speed Check, 3=Active, 4=Complete           |
| 5    | 0      | Inverter Command Mode    | 0 = CAN Mode, 1 = VSM Mode                                                    |
|      | 4–7    | Rolling Counter Value    | Gen 5/CM only: expected rolling counter value (0–15)                          |
| 6    | 0      | Inverter Enable State    | 0 = Inverter disabled, 1 = Inverter enabled                                   |
|      | 6      | Start Mode Active        | 1 = start signal has been activated                                           |
|      | 7      | Inverter Enable Lockout  | 0 = can enable; 1 = cannot enable (must send disable first)                   |
| 7    | 0      | Direction Command        | 1 = Forward, 0 = Reverse (if enabled) or Stopped (if disabled)               |
|      | 1      | BMS Active               | 0 = BMS message not received, 1 = BMS message active                         |
|      | 2      | BMS Limiting Torque      | 1 = torque is being limited by BMS                                            |
|      | 3      | Limit Max Speed          | 1 = torque limiting due to over-speed (Gen 5/CM + Gen 3 v2042+)              |
|      | 4      | Limit Hot Spot           | 1 = current limited to regulate hot spot temperature (Gen 5/CM only)         |
|      | 5      | Low Speed Limiting       | 1 = low-speed current limiting applied (Gen 5/CM + Gen 3 v2042+)             |
|      | 6      | Coolant Temp Limiting    | 1 = current limited due to coolant temperature (Gen 5/CM only)               |

---

#### 0x0AB — Fault Codes — 100 Hz

| Bytes | Signal         | Format   | Description                             |
|-------|----------------|----------|-----------------------------------------|
| 0, 1  | POST Fault Lo  | 32-bit bitmask (lo word) | Power-On Self Test fault bits 0–15 |
| 2, 3  | POST Fault Hi  | 32-bit bitmask (hi word) | Power-On Self Test fault bits 16–31 |
| 4, 5  | Run Fault Lo   | 32-bit bitmask (lo word) | Run-time fault bits 0–15            |
| 6, 7  | Run Fault Hi   | 32-bit bitmask (hi word) | Run-time fault bits 16–31           |

**POST Fault Bits (bits 0–31, bytes 0–3):**

| Bit | Byte | Byte Value | POST Fault Description                           |
|-----|------|------------|--------------------------------------------------|
| 0   | 0    | 0x01       | Hardware Gate / Desaturation Fault               |
| 1   | 0    | 0x02       | HW Over-current Fault                            |
| 2   | 0    | 0x04       | Accelerator Shorted                              |
| 3   | 0    | 0x08       | Accelerator Open                                 |
| 4   | 0    | 0x10       | Current Sensor Low                               |
| 5   | 0    | 0x20       | Current Sensor High                              |
| 6   | 0    | 0x40       | Module Temperature Low                           |
| 7   | 0    | 0x80       | Module Temperature High                          |
| 8   | 1    | 0x01       | Control PCB Temperature Low                      |
| 9   | 1    | 0x02       | Control PCB Temperature High                     |
| 10  | 1    | 0x04       | Gate Drive PCB Temperature Low                   |
| 11  | 1    | 0x08       | Gate Drive PCB Temperature High                  |
| 12  | 1    | 0x10       | 5 V Sense Voltage Low                            |
| 13  | 1    | 0x20       | 5 V Sense Voltage High                           |
| 14  | 1    | 0x40       | 12 V Sense Voltage Low                           |
| 15  | 1    | 0x80       | 12 V Sense Voltage High                          |
| 16  | 2    | 0x01       | 2.5 V Sense Voltage Low                          |
| 17  | 2    | 0x02       | 2.5 V Sense Voltage High                         |
| 18  | 2    | 0x04       | 1.5 V Sense Voltage Low                          |
| 19  | 2    | 0x08       | 1.5 V Sense Voltage High                         |
| 20  | 2    | 0x10       | DC Bus Voltage High                              |
| 21  | 2    | 0x20       | DC Bus Voltage Low                               |
| 22  | 2    | 0x40       | Pre-charge Timeout                               |
| 23  | 2    | 0x80       | Pre-charge Voltage Failure                       |
| 24  | 3    | 0x01       | EEPROM Checksum Invalid                          |
| 25  | 3    | 0x02       | EEPROM Data Out of Range                         |
| 26  | 3    | 0x04       | EEPROM Update Required                           |
| 27  | 3    | 0x08       | Hardware DC Bus Over-Voltage (init) / Gen 5: Gate Driver Init |
| 28  | 3    | 0x10       | Gen 3: Reserved; Gen 5: Gate Driver Initialization |
| 29  | 3    | 0x20       | Reserved                                         |
| 30  | 3    | 0x40       | Brake Shorted                                    |
| 31  | 3    | 0x80       | Brake Open                                       |

**Run Fault Bits (bits 0–31, bytes 4–7):**

| Bit | Byte | Byte Value | Run Fault Description                                         |
|-----|------|------------|---------------------------------------------------------------|
| 0   | 4    | 0x01       | Motor Over-speed Fault                                        |
| 1   | 4    | 0x02       | Over-current Fault                                            |
| 2   | 4    | 0x04       | Over-voltage Fault                                            |
| 3   | 4    | 0x08       | Inverter Over-temperature Fault                              |
| 4   | 4    | 0x10       | Accelerator Input Shorted Fault                               |
| 5   | 4    | 0x20       | Accelerator Input Open Fault                                  |
| 6   | 4    | 0x40       | Direction Command Fault                                       |
| 7   | 4    | 0x80       | Inverter Response Time-out Fault                              |
| 8   | 5    | 0x01       | Hardware Gate / Desaturation Fault                            |
| 9   | 5    | 0x02       | Hardware Over-current Fault                                   |
| 10  | 5    | 0x04       | Under-voltage Fault                                           |
| 11  | 5    | 0x08       | **CAN Command Message Lost Fault** (timeout — see §7.6)       |
| 12  | 5    | 0x10       | Motor Over-temperature Fault                                  |
| 13  | 5    | 0x20       | Reserved                                                      |
| 14  | 5    | 0x40       | Reserved                                                      |
| 15  | 5    | 0x80       | Reserved                                                      |
| 16  | 6    | 0x01       | Brake Input Shorted Fault                                     |
| 17  | 6    | 0x02       | Brake Input Open Fault                                        |
| 18  | 6    | 0x04       | Module A Over-temperature Fault                               |
| 19  | 6    | 0x08       | Module B Over-temperature Fault                               |
| 20  | 6    | 0x10       | Module C Over-temperature Fault                               |
| 21  | 6    | 0x20       | PCB Over-temperature Fault                                    |
| 22  | 6    | 0x40       | Gate Drive Board 1 Over-temperature Fault                     |
| 23  | 6    | 0x80       | Gate Drive Board 2 Over-temperature Fault                     |
| 24  | 7    | 0x01       | Gate Drive Board 3 Over-temperature Fault                     |
| 25  | 7    | 0x02       | Current Sensor Fault                                          |
| 26  | 7    | 0x04       | Gen 3: Reserved; Gen 5: Gate Driver Over-Voltage              |
| 27  | 7    | 0x08       | Gen 3: Hardware DC Bus Over-Voltage; Gen 5: Reserved          |
| 28  | 7    | 0x10       | Gen 3: Reserved; Gen 5: Hardware DC Bus Over-voltage Fault    |
| 29  | 7    | 0x20       | Reserved                                                      |
| 30  | 7    | 0x40       | Resolver Not Connected                                        |
| 31  | 7    | 0x80       | Reserved                                                      |

---

#### 0x0AC — Torque & Timer Information — 100 Hz

| Bytes  | Signal             | Format  | Scale      | Description                                        |
|--------|--------------------|---------|------------|----------------------------------------------------|
| 0, 1   | Commanded Torque   | Torque  | N·m × 10   | Torque command currently in use                    |
| 2, 3   | Torque Feedback    | Torque  | N·m × 10   | Estimated motor torque (from motor model)          |
| 4, 5, 6, 7 | Power On Timer | Unsigned 32-bit | counts × 0.003 sec | Timer updated every 3 ms; rolls over ~5 months |

---

#### 0x0AD — Modulation Index & Flux Weakening Output — 100 Hz

| Bytes | Signal               | Format      | Scale      | Description                                  |
|-------|----------------------|-------------|------------|----------------------------------------------|
| 0, 1  | Modulation Index     | Per-unit    | ÷ 100      | Actual modulation index = raw value / 100    |
| 2, 3  | Flux Weakening Output| Current     | amps × 10  | Output of flux weakening regulator           |
| 4, 5  | Id Command           | Current     | amps × 10  | Commanded D-axis current                     |
| 6, 7  | Iq Command           | Current     | amps × 10  | Commanded Q-axis current                     |

---

#### 0x0AE — Firmware Information — 10 Hz

| Bytes | Signal                  | Format | Description                                      |
|-------|-------------------------|--------|--------------------------------------------------|
| 0, 1  | EEPROM Version / Project Code | NA | Project-specific EEPROM version (factory use)  |
| 2, 3  | Software Version        | NA     | Major.minor firmware version                     |
| 4, 5  | Date Code (MMDD)        | NA     | Month and day of firmware build                  |
| 6, 7  | Date Code (YYYY)        | NA     | Year of firmware build                           |

---

#### 0x0AF — Diagnostic Data — 100 Hz

See the [diagnostic capture manual, §2.2](references/legacy/Download_Diagnostic_Data_Rev0.4.pdf) for the record index and frame sequence.
Enable via EEPROM parameter CAN Diagnostic Data Transmit Active (address 158).

---

#### 0x0B0 — High Speed Message — 333 Hz (3 ms) — firmware 2042+

This message is disabled by default. To enable it, set the Low Bit of
CAN Active Messages Hi Word (EEPROM addr 237) to 0 — e.g., set Hi Word to 0xFFFE.

| Bytes | Signal             | Format           | Scale      | Description                      |
|-------|--------------------|------------------|------------|----------------------------------|
| 0, 1  | Torque Command     | Torque           | N·m × 10   | Currently commanded torque       |
| 2, 3  | Torque Feedback    | Torque           | N·m × 10   | Estimated motor torque           |
| 4, 5  | Motor Speed        | Angular Velocity | RPM (1:1)  | Measured motor speed             |
| 6, 7  | DC Bus Voltage     | High Voltage     | volts × 10 | Measured DC bus voltage          |

---

#### 0x0B1 — Torque capability (PM/RM release 2050)

At the default CAN base, bytes 0–1 report available motoring torque and bytes 2–3 report available regenerative torque. Each is a signed little-endian 16-bit value in 0.1 N·m units. The 2050 release notes document its addition for PM/RM. Its release-bundled DBC includes both fields. [2050 DBC](references/can/20250110_PM_and_RM_CAN_DB.dbc) · [Release notes, p. 1](references/legacy/PM_RM_Firmware_2050_Release_Notes.pdf)

### C.5 Command Message — 0x0C0 (Vehicle → PM100)

The command message is the only message sent **to** the PM100 to control the motor.
It must be in **CAN mode** (EEPROM Inverter Command Mode = 0).

[![Bytes 0–1 request torque, 2–3 request speed, 4 sets direction, 5 holds control bits, and 6–7 set a torque limit. Send a disable before the first enable.](images/schematics/pm100dx-guide/can-command.png)](images/schematics/pm100dx-guide/can-command.svg)

[CAN Protocol rev 6.3, command fields on pp. 32–33](references/can/Cascadia_Motion_CAN_Protocol_Rev6.3.pdf#page=32)

**Inverter Enable Lockout Safety Feature:**
Before the inverter will accept an Enable command, it must first see a Disable command.
This prevents accidental motor start-up at power-on. Sequence:
1. Send 0x0C0 with Byte 5 Bit 0 = 0 (Disable) — clears lockout
2. Send 0x0C0 with Byte 5 Bit 0 = 1 (Enable) — now accepted

**Sign Convention (Torque Mode, Forward direction):**

| Torque Command | Motor Speed | Result           |
|----------------|-------------|------------------|
| Positive       | Positive    | Motoring (drive) |
| Negative       | Positive    | Regen (brake)    |
| Positive       | Negative    | Regen (brake)    |
| Negative       | Negative    | Do not use       |

**Worked example — 30 N·m forward with the inverter enabled**

[![Hex payload 2C 01 F4 01 01 01 00 00 requests 30 N·m forward, speed field 500 RPM, enable set and default torque limits.](images/schematics/pm100dx-guide/can-command-example.png)](images/schematics/pm100dx-guide/can-command-example.svg)

The eight payload bytes in transmission order are `2C 01 F4 01 01 01 00 00` (hex).

**Startup command sequence in CAN torque mode:**

| Step | Byte 0–1      | Byte 2–3 | Byte 4 | Byte 5 | Byte 6–7 | Notes                              |
|------|---------------|----------|--------|--------|----------|------------------------------------|
| 1    | 0x00 0x00     | any      | 0      | 0      | 0x00 0x00| Send Disable first — clears lockout |
| 2    | 0x64 0x00     | any      | 1      | 1      | 0x00 0x00| Enable + 10 N·m forward            |
| 3    | 0xC8 0x00     | any      | 1      | 1      | 0x00 0x00| Increase to 20 N·m                 |
| 4    | 0x9C 0xFF     | any      | 1      | 1      | 0x00 0x00| −10 N·m = regen (0xFF9C = −100)    |
| 5    | any           | any      | any    | 0      | 0x00 0x00| Disable before direction change    |
| 6    | 0x64 0x00     | any      | 0      | 1      | 0x00 0x00| Enable + 10 N·m reverse            |

---

### C.6 Parameter Messages — 0x0C1 / 0x0C2

Parameter messages allow reading and writing configuration values in the PM100.
These are **not** the same as 0x0C8/0x0C9 (which do not exist in this protocol —
the correct IDs are 0x0C1 for the request and 0x0C2 for the response).

**Parameters can only be written when the motor is not enabled.**

[![A request carries the parameter address, read/write flag and data. The response echoes the address and reports write success. Unrecognized addresses return address zero.](images/schematics/pm100dx-guide/can-parameters.png)](images/schematics/pm100dx-guide/can-parameters.svg)

[CAN Protocol rev 6.3, parameter formats on pp. 37–38](references/can/Cascadia_Motion_CAN_Protocol_Rev6.3.pdf#page=37)

**Example — read parameter address 148 (CAN Active Messages Lo Word):**
```
Send  0x0C1: [0x94, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
              addr=148(0x94), read(0), reserved, data=0
Recv  0x0C2: [0x94, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00]
              addr=148, success=0(read), data=0xFFFF (all messages enabled)
```

**Example — write parameter address 21 (Fault Clear):**
```
Send  0x0C1: [0x15, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
              addr=21(0x15), write(1), reserved, data=0
Recv  0x0C2: [0x15, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00]
              addr=21, write success=1, data=0
```

### C.7 Key Command Parameters (Address 0–99, General — read/write via 0x0C1)

| Addr | Name                    | Format         | Description                                          |
|------|-------------------------|----------------|------------------------------------------------------|
| 1    | Relay Command           | Unsigned int   | 0xAA00 = Normal Run; 0x55nn = External Relay Control (nn = relay bitmask: bit 0=relay1…bit5=relay6) |
| 10   | Flux Command            | Flux (Wb×1000) | Override flux command                                |
| 11   | Resolver PWM Delay Cmd  | Unsigned int (0–6250) | Calibration: resolver A/D timing           |
| 12   | Gamma Adjust            | Degrees        | Resolver-motor magnetic field alignment              |
| 20   | GUI Command             | Boolean        | Set to 0 to clear all active faults                  |
| 21   | Fault Clear             | Boolean        | Write 0 to clear active faults (CAN + VSM mode)     |
| 22   | Set PWM Frequency       | Unsigned int (6–24) | Gen 5/CM: override PWM freq (kHz); reverts on power cycle |
| 23   | Shudder Compensation Gain | Unsigned int | 0=disable; >0=enable with gain = value/100 (fw 2048+) |
| 31   | Diag. Data Trigger      | Unsigned int   | Non-zero triggers a diagnostic CAN data dump (fw 651E+) |

### C.8 Key EEPROM Parameters (Address 100–499 — write only when motor disabled)

These persist through power cycles. Written via 0x0C1, readable via 0x0C1 read command.

**Motor Configuration (addr 150–157)**

| Addr | Name                  | Format          | Description                                      |
|------|-----------------------|-----------------|--------------------------------------------------|
| 150  | Motor Parameter Set   | Unsigned 8-bit  | Selects motor type preset                        |
| 151  | Resolver PWM Delay    | Unsigned int    | Resolver A/D timing calibration (0–6250)         |
| 152  | Gamma Adjust          | Degrees         | Resolver-to-motor field alignment angle          |
| 154  | Sin Offset            | Low Voltage     | Resolver sine channel offset (Encoder calibration) |
| 155  | Cos Offset            | Low Voltage     | Resolver cosine channel offset                   |

**System Configuration (addr 140–174, 241–246)**

| Addr | Name                  | Format   | Values                                           |
|------|-----------------------|----------|--------------------------------------------------|
| 140  | Pre-charge Bypassed   | Boolean  | 0=Pre-charge active, 1=Pre-charge bypassed       |
| 142  | Inverter Run Mode     | Boolean  | 0=Torque Mode, 1=Speed Mode                      |
| 143  | Inverter Command Mode | Boolean  | **0=CAN Mode**, 1=VSM Mode (default)             |
| 149  | Key Switch Mode       | Unsigned | 0=simple on/off, 1=traditional ignition          |
| 170  | Relay Output State    | Unsigned | Normal function vs CAN-controlled relays         |
| 173  | Discharge Enable      | Unsigned | See Inverter Discharge Process manual            |
| 174  | Serial Number         | Unsigned | Unit serial number                               |

**CAN Configuration (addr 141–159, 171–172, 233–240)**

| Addr | Name                        | Format   | Default | Description                                              |
|------|-----------------------------|----------|---------|----------------------------------------------------------|
| 141  | CAN ID Offset               | Unsigned | 0x0A0   | Base address for all CAN messages (range: 0–0x7C0)       |
| 144  | CAN Extended Message ID     | Boolean  | 0       | 0=11-bit standard, 1=29-bit extended                     |
| 145  | CAN Term Resistor Present   | Boolean  | 1       | 1=internal 120 Ω terminator active (PM only)             |
| 146  | CAN Command Message Active  | Boolean  | 0       | 1=enable CAN command timeout watchdog                    |
| 147  | CAN Bit Rate                | Unsigned | 250     | Bus speed in kbps: 125, 250, 500, 1000 (requires power cycle) |
| 148  | CAN Active Messages Lo Word | Unsigned | 0xFFFF  | Bitmask to enable/disable each broadcast message         |
| 158  | CAN Diag Data TX Active     | Boolean  | 1       | 1=broadcast 0x0AF diagnostic data                        |
| 159  | CAN Inverter Enable Switch  | Boolean  | 0       | 1=DIN1 must also be high to allow inverter enable        |
| 171  | CAN J1939 Option Active     | Boolean  | 0       | 1=use J1939 format (requires Extended ID = 1)            |
| 172  | CAN Timeout                 | Unsigned | 333     | Timeout in counts × 3 ms (333 = 999 ms)                  |
| 177  | CAN OBD2 Enable             | Boolean  | 0       | 1–7 enables OBD2 support with address offset             |
| 178  | CAN BMS Limit Enable        | Boolean  | 0       | 1=accept Orion BMS message at 0x202 for torque limiting  |
| 233  | CAN Slave Cmd ID            | Unsigned | 0       | Address of slave controller (0=disabled); = slave CAN offset + 0x20 |
| 234  | CAN Slave Dir               | Unsigned | 0       | 0=slave same direction as master, 1=slave opposite       |
| 235  | CAN Fast Msg Rate (ms)      | Unsigned | 10      | Broadcast period for "Fast" group (100 Hz); 0=disable    |
| 236  | CAN Slow Msg Rate (ms)      | Unsigned | 100     | Broadcast period for "Slow" group (10 Hz); 0=disable     |
| 237  | CAN Active Messages Hi Word | Unsigned | 0xFFFF  | Enable/disable mailboxes (keep 0xFFFF; 0xFFFE enables 0x0B0) |

**Current Parameters (addr 100–109)**

| Addr | Name               | Format  | Description                                     |
|------|--------------------|---------|-------------------------------------------------|
| 100  | Iq Limit           | Current (A×10) | Q-axis (torque-producing) current limit  |
| 101  | Id Limit           | Current (A×10) | D-axis (flux-producing) current limit    |
| 107  | Ia Offset EEPROM   | ADC Count | Phase A current sensor offset (default 2048)  |
| 108  | Ib Offset EEPROM   | ADC Count | Phase B current sensor offset (default 2048)  |
| 109  | Ic Offset EEPROM   | ADC Count | Phase C current sensor offset (default 2048)  |

**Voltage & Flux (addr 102–106)**

| Addr | Name                | Format       | Description                                         |
|------|---------------------|--------------|-----------------------------------------------------|
| 102  | DC Voltage Limit    | High Voltage | Over-voltage protection threshold                   |
| 103  | DC Voltage Hysteresis | High Voltage | Hysteresis for leaving over-voltage condition      |
| 104  | DC Under-voltage Limit | High Voltage | Under-voltage fault threshold (0=disabled)        |
| 106  | Vehicle Flux Command | Flux        | Back-EMF flux constant for the motor               |

**Temperature (addr 112–115, 203)**

| Addr | Name                  | Format      | Description                                              |
|------|-----------------------|-------------|----------------------------------------------------------|
| 112  | Inverter Over-Temp    | Temperature (°C×10) | Shutdown threshold e.g. 85°C = 850             |
| 113  | Motor Over-Temp       | Temperature (°C×10) | Motor shutdown threshold e.g. 150°C = 1500     |
| 114  | Zero Torque Temp      | Temperature (°C×10) | Motor temp at which torque is reduced to zero  |
| 115  | Full Torque Temp      | Temperature (°C×10) | Motor temp at which full torque is available   |
| 203  | RTD Selection         | Unsigned    | Bit 0: RTD1 (0=1000Ω, 1=100Ω); Bit 1: RTD2            |

**Torque (addr 129–131, 164–168)**

| Addr | Name               | Format  | Description                                                 |
|------|--------------------|---------|-------------------------------------------------------------|
| 129  | Motor Torque Limit | Torque (N·m×10) | Maximum motoring torque                             |
| 130  | REGEN Torque Limit | Torque (N·m×10) | Regen torque when pedal released (no brake)         |
| 131  | Braking Torque Limit | Torque (N·m×10) | Regen torque when brake active                    |
| 164  | Kp Torque          | Prop. Gain (×10000) | Torque regulator proportional gain              |
| 165  | Ki Torque          | Int. Gain (×10000)  | Torque regulator integral gain                  |
| 166  | Kd Torque          | Deriv. Gain (×100)  | Torque regulator derivative gain                |
| 167  | Klp Torque         | LP Gain (×10000)    | Torque regulator low-pass filter gain           |
| 168  | Torque Rate Limit  | Torque  | Max torque change per step (0.1–250 N·m); slows ramp       |

**Speed (addr 111, 126–128, 160–163, 169)**

| Addr | Name               | Format           | Description                                            |
|------|--------------------|------------------|--------------------------------------------------------|
| 111  | Motor Over-speed   | Angular Velocity | Over-speed fault threshold (RPM)                       |
| 126  | REGEN Fade Speed   | Angular Velocity | Speed below which regen torque begins to fade          |
| 127  | Break Speed        | Angular Velocity | Speed below which max torque is reduced (field weak.)  |
| 128  | Max Speed          | Angular Velocity | Maximum allowable speed                               |
| 160  | Kp Speed           | Prop. Gain       | Speed regulator proportional gain                      |
| 161  | Ki Speed           | Int. Gain        | Speed regulator integral gain                          |
| 162  | Kd Speed           | Deriv. Gain      | Speed regulator derivative gain                        |
| 163  | Klp Speed          | LP Gain          | Speed regulator low-pass filter gain                   |
| 169  | Speed Rate Limit   | Speed            | Max speed change per step (100–5100 RPM)               |

### C.9 CAN Timeout / Watchdog

If EEPROM parameter **CAN Command Message Active** (addr 146) = 1:
- The PM100 expects a 0x0C0 message within **CAN Timeout** × 3 ms (default 333 × 3 = 999 ms).
- If the timeout expires: **Run Fault bit 11** (CAN Command Message Lost) is set and the inverter disables.
- Recommendation: send 0x0C0 at 10–50 ms intervals for responsive vehicle control.
- If CAN Command Message Active = 0 (default), the inverter holds the last received command indefinitely.

### C.10 Rolling Counter (Gen 5 / CM firmware only)

Gen 5 and CM controllers support an optional rolling counter in Byte 5 bits 4–7 of the 0x0C0
command message to detect lost or repeated CAN frames. The counter increments 0→15→0.

| EEPROM Parameter              | Addr | Default | Description                                           |
|-------------------------------|------|---------|-------------------------------------------------------|
| CAN Debounce Counter Max      | 238  | 20      | Debounce count that triggers a fault; 0=disable RC    |
| CAN Debounce Up Count         | 239  | 5       | Counts added per rolling counter error                |
| CAN Debounce Down Count       | 240  | 3       | Counts removed per correct rolling counter message    |

Fault triggered: Run Fault bit 11 (same as CAN Command Timeout).

### C.11 Orion BMS Integration

Enable via EEPROM CAN BMS Limit Enable (addr 178 = 1). The PM100 then accepts:

| BMS CAN ID | 0x202 (514 decimal)                                  |
|------------|------------------------------------------------------|
| Byte 0–1   | Maximum discharge current in Amps (little-endian, unsigned) |
| Byte 2–3   | Maximum charge current in Amps (little-endian, unsigned)    |
| Byte 4–7   | Unused                                               |

Example: `0x02 0x01 0x04 0x02 0x00 0x00 0x00 0x00` → discharge limit = 258 A, charge limit = 516 A.

---
