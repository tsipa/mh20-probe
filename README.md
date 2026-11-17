# m&h 20.00 receiver and CC1310 probe

Two related projects for a CNC touch probe on a SINUMERIK 828D:

- **Receiver** for the commercial **m&h 20.00 wireless touch probe**: ESP32-WROOM DevKit, CC1101 433 MHz radio and a
  240×240 IPS display. It scans 433–435 MHz, finds the probe, detects contact and drives two PhotoMOS outputs, READY
  and PROBE, for the machine. Carrier PCB: P4.
- **CC1310 battery probe** (own design): a round 49 mm radio board, P3, for a 49.5 mm bore in the probe housing, and
  station firmware for the same ESP32 + CC1101 board. Two-way link at 433.92 MHz with pairing, radio updates of the
  probe and a Wi-Fi service mode.

Revisions are numbered per board: receiver carrier P3 → P4, probe radio board P2 → P3. The older boards are in the git
history.

## Status

| Part | State |
|---|---|
| Receiver, breadboard prototype | Works on hardware: finds the probe, detects contact, shows the state ([UART log and bench check](evidence/working/)) |
| P4 carrier PCB | Designed; KiCad DRC (with schematic parity) and ERC clean; not fabricated |
| Receiver firmware changes for P4 | Host tests pass; not compiled with arduino-cli, not run on hardware |
| SINUMERIK 828D connection | Not verified on the machine |
| P3 probe radio board | Designed; KiCad ERC, DRC and the project's extra checks clean; not fabricated |
| CC1310 probe and station firmware | Host tests and link co-simulation pass; probe firmware not built with the TI CC13x0 SDK, station sketch not compiled |

Details: [testing status](docs/validation.md).

## Boards

### P4 receiver carrier

![P4 carrier, front](hardware/pcb/preview/receiver_carrier-front.png)

98 × 70 mm, 2 layers, all through-hole and soldered by hand: ESP32 DevKitC, Ebyte E07 CC1101, ST7789 LCD, DD4012SA
24 V to 5 V buck and two AQY212EH PhotoMOS relays (DIP-4). The modules sit on pin headers without sockets, because the
machine vibrates. [Carrier README](hardware/pcb/README.md).

### P3 probe radio board

| Front | Back |
|---|---|
| ![P3 front](hardware/probe_cc1310/preview/probe-3d-top.png) | ![P3 back](hardware/probe_cc1310/preview/probe-3d-bottom.png) |

- 49.0 mm round board for a 49.5 mm bore, 2 layers.
- Ebyte E70-433MT14S (CC1310), soldered by hand; JLCPCB assembles everything else (Economic PCBA).
- CR2477 cell in a side-loading holder, and a 470 µF tantalum capacitor that carries the radio bursts.
- Two Hirose DF13 sockets (probe switch, probe LED), a vertical SMD MCX antenna jack, two M4 holes for a housing post.
- All parts on the front: 9.9 mm high with the cell holder (mated plugs extra). The back has only the programming pads.
- Files: [board README](hardware/probe_cc1310/README.md), JLCPCB order files in `hardware/probe_cc1310/fab`
  (`probe-jlcpcb.zip`, `probe-jlc-bom.csv`, `probe-jlc-cpl.csv`), 3D model in `hardware/probe_cc1310/3d`
  (`probe.step`, `probe.glb`).

It replaces the rectangular P2 (20.3 × 21.8 mm, cell off the board); both run the same probe firmware.

## Probe link

- A touch is sent as 5 TRIGGERED frames back to back, about 19 ms in total. In the co-simulation the station trips
  4–8 ms after the contact closes when no frame is lost.
- A trip more than 20 ms late, or with an unknown closure time, drops READY until the probe has been released for
  2 minutes. The machine sees a failed measurement, not a wrong position.
- The probe sleeps until the station wakes it. Holding the contact closed for 1 minute turns on the station's Wi-Fi
  service mode (the probe LED blinks fast); from there the probe can be updated over the radio.

[Probe link](docs/probe-link.md), [probe firmware](firmware/probe_cc1310/), [station](firmware/station/).

## m&h 20.00 probe

![m&h 20.00 probe, overall view](docs/images/probe-body.jpg)

The white button on the mushroom-shaped top activates the probe. The black button near the battery sweeps the radio
channels. The probe runs on a 9 V PP3 (Krona) battery. [More photos and controls](docs/probe-behavior.md#physical-probe-and-controls).

## Receiver display

![Display examples](docs/images/display-overview.png)

Previews rendered with the firmware's fonts and colors; the readings are examples.

| Color | Meaning | READY | Probe loop |
|---|---|---:|---|
| Red | No validated messages / search / error | 0 | Open |
| Green | Valid probe, free | 1 | Closed |
| Blue | Contact | 1 | Open |

Blue is held for at least 100 ms so that short contacts are visible; the outputs switch as soon as a contact frame is
accepted. After 65 ms without valid messages READY goes low and the probe loop opens (the CC1310 station: 350 ms).

## Wiring

![Wiring diagram](docs/images/wiring.svg)

Signal connections between the ESP32, the CC1101 module and the display; pin tables in [wiring](docs/wiring.md).

## Wi-Fi updates

The receiver can start its own network **MH-Probe-Service**, join a router, or both. The web page shows the status and
takes Wi-Fi settings and firmware uploads; UART commands change and reset the Wi-Fi settings. Login: **admin**; the
password is printed on the USB serial port. Once the probe is detected, Wi-Fi stays off until the next restart.
[Setup and updates](docs/wifi-update.md).

The station for the CC1310 probe uses the same settings and login. It switches Wi-Fi on after power-up until the probe
is first heard, and in service mode (see above); probing and the outputs keep working, and Wi-Fi goes off 10 minutes
after the last page request. [Service mode](docs/wifi-update.md#cc1310-station-service-mode).

## Power and USB

The P4 carrier uses a **non-isolated** DD4012SA 5 V buck module: machine 0 V is the logic GND, only the two PhotoMOS
output contacts are isolated. **With JP1 fitted, do not connect USB to a PC while the board is on machine 24 V.**
Remove JP1 to power the board from USB on the bench. See [power](docs/power.md).

## Documentation

- [P4 carrier PCB](hardware/pcb/README.md): KiCad project, schematic, [BOM](hardware/pcb/bom.csv), Gerbers
  (`hardware/pcb/fab`), 1:1 prints (`hardware/pcb/print`), check reports.
- [P3 probe radio board](hardware/probe_cc1310/README.md): KiCad project, schematic, [BOM](hardware/probe_cc1310/bom.md),
  JLCPCB files, 1:1 prints, 3D model, check reports.
- [ESP32, CC1101 and LCD wiring](docs/wiring.md): pin tables and diagram.
- [m&h radio protocol](docs/protocol.md): FREE/CONTACT pulses, validation and acquisition.
- [Probe link](docs/probe-link.md): the CC1310 probe and station protocol, timing, pairing, updates, power.
- [m&h probe behavior](docs/probe-behavior.md): battery, buttons, channel sweep, activation and contact.
- [Wi-Fi and OTA updates](docs/wifi-update.md): service network, browser uploads, the station's service mode and
  probe updates.
- [Build and upload](docs/build.md): Arduino IDE/CLI and dependency versions.
- [24 V power](docs/power.md) and [SINUMERIK 828D outputs](docs/machine-interface.md).
- [Testing status](docs/validation.md), [recorded test signals](fixtures/README.md).
- [Component references](hardware/pcb/components/README.md): specifications, pinouts, dimensions and drawings.

## Source and test data

- [Receiver sketch](firmware/probe_rx/probe_rx.ino), [station sketch](firmware/station/station.ino),
  [CC1310 probe firmware](firmware/probe_cc1310/).
- [Protocol parameters JSON](protocol/probe.json), [wiring JSON](hardware/wiring.json).
- [Reference Python DSP](protocol/reference/): recording acquisition and demodulation.
- [Bench check](evidence/working/receiver-check.json).

## Run the tests

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe scripts\test.py
```

The tests run on the computer, without an ESP32, a CC1310 or an SDR: the firmware is compiled to WebAssembly and run
against models of the hardware. The display test needs the Adafruit GFX 1.13.0 source; pass `--gfx` if it is not found
automatically, or `--no-display` to skip only that test.

The full radio recordings are not included; the repository has short excerpts with checksums.
