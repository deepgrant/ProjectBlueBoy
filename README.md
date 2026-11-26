# BlueBoy EV — Cascadia Motion PM100 Integration

<img src="https://raw.githubusercontent.com/deepgrant/ProjectBlueBoy/main/Blue%20Boy.png" width="600" align="center" alt="Blue Boy">

This repository documents the integration of the **Cascadia Motion / Rinehart Motion Systems PM100** AC motor inverter into the BlueBoy EV powertrain project.

The [PM100DX document library](references/README.md) lists offline manufacturer manuals, firmware release notes, CAN databases, and harness drawings with their sources and revisions.

The primary reference is **[PM100_Reference_Guide.md](PM100_Reference_Guide.md)**, covering:

| Topic | Section |
|---|---|
| System overview and powertrain architecture | [§1 System Architecture Overview](PM100_Reference_Guide.md#1-system-architecture-overview) |
| HV DC and 12V logic power connections | [§2 Power Connections](PM100_Reference_Guide.md#2-power-connections) |
| J1 35-pin AMPSEAL connector pinout | [§3 J1 Connector](PM100_Reference_Guide.md#3-j1-connector--35-pin-ampseal) |
| J2 23-pin AMPSEAL connector pinout | [§4 J2 Connector](PM100_Reference_Guide.md#4-j2-connector--23-pin-ampseal) |
| Analog/digital I/O electrical specs | [§5 I/O Electrical Details](PM100_Reference_Guide.md#5-inputoutput-electrical-details) |
| RS-232 wiring, baud rate, and serial testing | [§6 RS-232 Serial Interface](PM100_Reference_Guide.md#6-rs-232-serial-interface) |
| CAN A/B bus wiring and termination | [§7 CAN Bus Interface](PM100_Reference_Guide.md#7-can-bus-interface) |
| CAN byte-level message specs (0x0A0–0x0B0, 0x0C0–0x0C2) | [Appendix C.4 Broadcast Message Byte Definitions](PM100_Reference_Guide.md#c4-broadcast-message-byte-definitions) |
| Command message 0x0C0 torque/speed/enable | [Appendix C.5 Command Message](PM100_Reference_Guide.md#c5-command-message--0x0c0-vehicle--pm100) |
| Parameter read/write messages 0x0C1 / 0x0C2 | [Appendix C.6 Parameter Messages](PM100_Reference_Guide.md#c6-parameter-messages--0x0c1--0x0c2) |
| EEPROM parameter address table | [Appendix C.8 Key EEPROM Parameters](PM100_Reference_Guide.md#c8-key-eeprom-parameters-address-100499--write-only-when-motor-disabled) |
| RMS GUI diagnostics software | [§8 RMS GUI Software](PM100_Reference_Guide.md#8-rms-gui-software) |
| C2Prog firmware flashing procedure | [§9 C2Prog Firmware Flashing](PM100_Reference_Guide.md#9-c2prog-firmware-flashing) |
| Enable/disable and fault state machine | [§10 Vehicle State Machine](PM100_Reference_Guide.md#10-vehicle-state-machine-vsm) |
| Regenerative braking energy path | [§11 Regenerative Braking](PM100_Reference_Guide.md#11-regenerative-braking) |
| EEPROM configuration parameters | [§12 Key Configuration Parameters](PM100_Reference_Guide.md#12-key-configuration-parameters) |
| Terminology and abbreviations | [§13 Glossary](PM100_Reference_Guide.md#13-glossary) |
| Source documents and firmware version notes | [§14 References](PM100_Reference_Guide.md#14-references) |
| CAN dominant/recessive bit explanation | [Appendix A.1](PM100_Reference_Guide.md#a1-dominant-and-recessive-bits) |
| Editing this document on Windows (Git + VS Code) | [Appendix B](PM100_Reference_Guide.md#appendix-b--editing-this-document-on-windows) |

## Where to start

- **New to the system?** Start with [§1 System Architecture Overview](PM100_Reference_Guide.md#1-system-architecture-overview).
- **Wiring the J1 connector?** See [§3 J1 Connector](PM100_Reference_Guide.md#3-j1-connector--35-pin-ampseal) and [§6 RS-232 Serial Interface](PM100_Reference_Guide.md#6-rs-232-serial-interface).
- **Flashing firmware?** See [§9 C2Prog Firmware Flashing](PM100_Reference_Guide.md#9-c2prog-firmware-flashing).
- **Connecting the laptop?** Start with [§8.1 Connecting on Windows](PM100_Reference_Guide.md#81-connecting-on-windows).

Official Cascadia Motion documentation and software downloads: `https://www.cascadiamotion.com/documentation`

## Printable guide releases

The [latest release](https://github.com/deepgrant/ProjectBlueBoy/releases/latest) contains the printable guide. To publish a new edition, tag the commit containing the guide, its drawings, and the release workflow. For example, publish version 1.1 from that commit using the following commands.

~~~bash
git tag -a rel-1.1 -m "PM100 Reference Guide v1.1"
git push origin refs/tags/rel-1.1
~~~

Pushing a numeric `rel-MAJOR.MINOR` or `rel-MAJOR.MINOR.PATCH` tag such as `rel-1.1` or `rel-1.2.3` builds the guide from that revision and attaches `PM100_Reference_Guide.pdf` to its GitHub Release. The workflow first rebuilds the original v1.0 source and checks every rendered page against the published edition. It then builds the tagged revision twice and requires identical files. Updated content can change pagination.

To reproduce the release build locally on macOS, use Python 3.14.10, Node 24.22.3, Homebrew, and the system Arial and Courier New fonts.

~~~bash
brew install librsvg
python3.14 -m venv tools/guide-pdf/.venv
tools/guide-pdf/.venv/bin/python -m pip install -r tools/guide-pdf/requirements.txt
npm ci --prefix tools/guide-pdf --ignore-scripts
tools/guide-pdf/.venv/bin/python tools/guide-pdf/render.py
~~~

The local build writes `output/pdf/PM100_Reference_Guide.pdf`. The [release workflow](.github/workflows/release-guide.yml) pins the Python and Node versions. GitHub updates its macOS image and Homebrew updates the native graphics libraries. If those changes affect the v1.0 page images, the layout check reports the affected pages before publishing.
