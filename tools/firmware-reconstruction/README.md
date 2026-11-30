# PM100DX firmware reconstruction

The first target is PM/RM release 2050, build 20240510, Gen 3, Group 1, on the fixed-point TMS320F28234. The Python tool runs offline with Python 3.9 or newer and the standard library. The target identifies a vendor image for research. BlueBoy's installed build and EEPROM values still need to be recorded. [Cascadia release archive](https://app.box.com/s/etrmedrchl7ltjwrap4o/file/1790392166053) · [Release notes](../../references/legacy/PM_RM_Firmware_2050_Release_Notes.pdf)

## Run locally

Download the release archive above. Put `CM_20240510_2050_Group_1.hex` and `defsyms_20240510_G3.txt` in `tools/firmware-reconstruction/inputs/` or pass their directory with `--artifacts` before the command. The target uses the release's January 2025 DBC already in the repo. Vendor inputs and generated outputs are ignored by Git.

```sh
python3 tools/firmware-reconstruction/firmware.py analyze 2050-gen3-group1
python3 tools/firmware-reconstruction/firmware.py replay 2050-gen3-group1 normal
python3 tools/firmware-reconstruction/firmware.py diff 2050-gen3-group1 2050-gen3-group1 --scenario normal
```

- `analyze` writes `address-map.json` and `generated.py` under `tools/firmware-reconstruction/build/<target>/`. Use `--output` to choose another directory. Reports count firmware words, discovered blocks, and branch outcomes observed in the bundled scenarios or those selected with repeated `--scenario` flags. Address ranges are half-open and use C28x word addresses. The symbol map records RMS diagnostic parameter IDs.
- `replay` executes generated operations using the image's instruction words. The readable model receives the same clock, simulated voltage values, and calibration. The report contains the first discrepancy, state transitions, and ordered changes to the two relay command bits. Exit codes are 0 for agreement through the scenario's Wait or Fault state, 1 for a mismatch, and 2 for an input error, execution gap, or a scenario that ends before either terminal state.
- `diff` compares two manifests and reports added, removed, and changed words. It replays the same scenarios for both, including their ordered relay commands. Omit `--scenario` to use all bundled scenarios. A target without a reviewed model still returns the image diff and marks its replay blocked.

## View a key-on capture

```sh
python3 tools/firmware-reconstruction/firmware.py replay 2050-gen3-group1 normal --viewer-dir tools/firmware-reconstruction/build/key-on-viewer
python3 tools/firmware-reconstruction/firmware.py replay 2050-gen3-group1 undervoltage --viewer-dir tools/firmware-reconstruction/build/key-on-viewer
```

Keep `normal.txt`, `undervoltage.txt`, and the simulation-specific `defsyms_20240510.txt` together in a dedicated folder. Use **File → Open** in Cascadia Diagnostic Data Viewer Release 104 on Windows and select a capture. Plot **Key Switch**, **VSM State**, **DC Bus Voltage**, both **Relay Command** channels, and **Voltage Faults High Word**. The Viewer gives generation-specific symbols precedence, so a vendor `defsyms_20240510_G3.txt` in the capture folder or its parent can replace the simulation labels. [Viewer download](https://app.box.com/s/u0b3yx87set8b3e41w93io0zrq6bpe1u/file/923752730376) · [Viewer manual, §2](../../references/legacy/Diagnostic_Data_Viewer_User_Manual_Rev4.0.pdf#page=3)

The Viewer’s X axis numbers virtual samples starting at 1. Sample 1 is key-off and its VSM value is a placeholder. Sample 2 begins the firmware replay from initialized RAM at virtual tick 0 in the bundled scenarios. Each following row advances one virtual tick and reports the relay commands after that tick. The JSON on standard output shows the order of writes within a tick. Custom scenarios use signed 16-bit voltage counts at 10 counts per volt for this export. The native Viewer layout reserves 18 columns and labels unused columns separately. Its automatically calculated motor channels have no meaning for this trace. [Capture format, §2.3](../../references/legacy/Download_Diagnostic_Data_Rev0.4.pdf#page=9)

## Precharge findings

The booted VSM advances from Start through Init, Active, and Complete to Wait, or the separate fault task moves it to Fault. Active samples occur after 50 timer ticks. The timeout decision begins on the 60th sample. Successful handoff sets the main relay bit before clearing the precharge bit and applying the configured idle bit. In Complete, the second and third 15-tick samples check the voltage limits. The third passing sample moves to Wait. The bundled rapid-drop case crosses the lower limit and yields bit 21 on the second check. The 2021 manual also describes a dedicated voltage-change fault. Its trigger remains unverified in the reviewed 2050 path. [PM/RM software manual, §9.2 and Appendix M](../../references/legacy/PM_RM_Software_User_Manual_Rev3.6.pdf)

The address map records firmware word addresses `0x32249b` for the VSM, `0x323d78` for the fault poll, and `0x32450a` for relay cleanup. The binary copies this part of flash to RAM starting at `0x8000` before execution. The loader preserves gaps in the HEX and decodes each payload pair as a big-endian word. TI's assembler and disassembler independently reproduced the checked-in instruction fixture. [TI CPU and instruction reference](https://www.ti.com/lit/ug/spru430f/spru430f.pdf) · [TI assembly tooling](https://www.ti.com/lit/ug/spru513t/spru513t.pdf)

The replay starts with initialized RAM and calls the VSM once per virtual tick. It polls the fault task in the tick that sets the voltage fault bits. Its relay observations are software command bits. The exact hardware scheduling, voltage conversion, physical contactor behavior, and agreement with a matched inverter capture are open. CAN serialization, the remaining states, and motor control require further mapping.

## Supply another scenario or revision

A scenario can be a JSON path. Use the [normal scenario](scenarios/normal.json) as the format. Supply pairs of integer tick and signed voltage counts in strictly increasing order, starting at `start_tick` or zero. Values hold until the next sample. Supply `end_tick` and calibration counts in the same scale, with optional `bypass` and `precharge_idle` booleans. The synthetic fixtures use one count per 0.1 V for readability. A recorded trace needs a known mapping from its sampled voltage and timebase to the firmware's internal counts and virtual ticks.

For a new revision, create a second target manifest beside [the baseline](targets/2050-gen3-group1.json) or pass its JSON path. Record the exact image, symbol file, matching DBC, hashes, and word count. The DBC path resolves from the manifest. Start with an empty `analysis` object for an image-only comparison. Add reviewed code regions, relocated RAM bounds, and entries as they are discovered. Enable the existing replay model only after checking that the entry points, RAM layout, calibration inputs, and dependencies match. A relocated or changed layout needs a reviewed replay adapter. The translator hash pins `analysis.py` and `c28x.py`. If the translator changes, revalidate and record the new hash for each target you want to compare.

```sh
PYTHONPATH=tools/firmware-reconstruction python3 -m unittest discover -s tools/firmware-reconstruction/tests -v
```

Set `C28X_TI_BIN` to the directory containing TI's `cl2000` and `dis2000` to reassemble the reference fixture during the tests. The release tests use the pinned inputs from `inputs/` or `PM100_ARTIFACTS`.
