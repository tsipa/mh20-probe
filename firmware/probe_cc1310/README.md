# CC1310 probe firmware

Firmware for the CC1310 probe described in [docs/probe-link.md](../../docs/probe-link.md). The
radio board P3 ([hardware/probe_cc1310](../../hardware/probe_cc1310), round, 49 mm) carries an Ebyte
**E70-433MT14S** module (TI CC1310F128, 433 MHz) and is powered by a CR2477 cell in a side-loading
holder on the board. The probe reports a contact to the station over the probe link. The station side
is in [firmware/station](../station). The shared formats are in
[LinkProtocol.h](../station/LinkProtocol.h) and [ProbeImageFormat.h](../station/ProbeImageFormat.h).

> **Status.** Runs on one E70-433MT14S: it boots, links to the station and reports contacts
> ([bench run](../../docs/validation.md#cc1310-probe-bench-run)). Built with CC13x0 SDK
> 4.20.02.07 and GCC 15.2. Open points:
>
> - The RF settings in [app/smartrf_settings.c](app/smartrf_settings.c) follow TI's 433 MHz
>   examples; some values are still marked `VERIFY` (14 dBm PA entry, RX bandwidth, IF,
>   front-end trims).
> - The battery, the LED, current draw, OTA, the watchdog and the shutdown sequence have not
>   been tested on hardware.

## Layout

| Path | Contents |
|---|---|
| `common/` | `probe_core.c/.h`: the platform-independent probe state machine (host-tested) |
| `app/main.c` | Platform loop: turns the core's actions into radio, sleep, LED and flash operations, and feeds the results back as events |
| `app/smartrf_settings.c/.h` | RF mode, overrides and radio commands (2-GFSK 50 kbps, 433.92 MHz) |
| `board/` | Pins, build options, TI driver configuration tables, flash helpers |
| `bootloader/` | Boot selection and hand-off (`boot.c`), CCFG (`ccfg.c`) |
| `linker/` | Linker scripts for the bootloader and the two application slots, startup code |
| `tools/mkimage.py` | Slot images, station bundle, factory HEX, `info`/`verify`, and `dump` (analysis of a module read-out). Python 3, standard library only. |
| `check/` | SDK-less build check (`make check`) and the host model for the platform tests |
| `VERSION` | Firmware version number (`fw_version` in the image header) |

Flash (128 KiB, 4 KiB sectors, see `ProbeImageFormat.h`):

| Range | Contents |
|---|---|
| 0x00000–0x01FFF | Bootloader (sectors 0–1) |
| 0x02000–0x0FFFF | Slot A: 256-byte header, vector table at 0x02100 |
| 0x10000–0x1DFFF | Slot B: 256-byte header, vector table at 0x10100 |
| 0x1E000–0x1EFFF | NV sector, reserved |
| 0x1F000–0x1FFFF | Last sector, part of the bootloader image; CCFG in its last 88 bytes (0x1FFA8) |

SRAM (20 KiB): the application's RAM vector table, `.data` and `.bss` from 0x20000000; the
journal and post-mortem ring at 0x20003000-0x200037FF (`.noinit`: neither copied nor zeroed at
start, so it survives every reset that keeps SRAM; see
[Journal, stats and post-mortem ring](#journal-stats-and-post-mortem-ring)); the 2 KiB stack at
the top (0x20004800-0x20004FFF). The bootloader has no static RAM and uses only the top 1 KiB as
its stack. `app_common.ld` asserts the placement and `check/size_report.py` (part of `make` and
`make check`) checks both ELF files for an overlap.

Every reset goes ROM → bootloader. Its reset handler runs `SetupTrimDevice` and sets up
`.data`/`.bss`; `main()` then parks the unused IOs first (see "Pins"), checks both slots
(header CRC, body CRC, vector table) and picks one with `pimg_select_boot`. Before a trial
boot it records the trial and starts the watchdog. It then sets VTOR and the stack pointer and
jumps to the image. If no image is bootable, it blinks SOS on the LED three times and shuts
the chip down (the CC13x0 shutdown sequence of the SDK's power driver; about 0.2 µA); recover
it over cJTAG.

### Watchdog

The application starts the CC13x0 watchdog first thing in `main()` (right after clearing the
DC/DC bits of PWRCTL, which on this board's global-LDO CCFG changes nothing), on every boot, and
feeds it once per main-loop step and around flash erases
([board/wdt_ops.h](board/wdt_ops.h)). The reload value is 2 s; the first time-out only sets
the watchdog's interrupt flag, the second resets the chip, so a hang resets the probe 4 s
after the last feed. Its registers stay locked between feeds, and it stalls while a debugger
halts the CPU.

- It catches busy hangs: a driver spinning (for example the RF driver waiting for a radio
  core that no longer answers after a bad override or patch), an endless loop, an interrupt
  storm, a wait in idle mode that never ends. An update that hangs before its first
  station reply is still unconfirmed and uses up one bootloader trial per reset, so it is
  rolled back after three trials. With `BOARD_TRIAL_CONFIRM_S=0` (the default) that reply
  confirms the image (see [Making an update bundle](#making-an-update-bundle)), so a hang
  after it only resets the probe: the image stays installed. A deferred trial (T) confirms
  only at a reply from T s, so a hang up to T s (and after it, until a reply) is still rolled
  back; a never-confirm trial is always rolled back.
- It does **not** count in standby: it runs from the MCU clock. Sleeps of any length (60 s
  in sniff) need no feed, and an image that sleeps in standby forever is not caught; the
  core's 120 s trial reset covers that case for an unconfirmed image only if its timer
  still works. A sleep that cannot enter standby (a driver keeping a standby constraint) is
  counted, so one longer than the 4 s time-out (the 60 s sniff sleep) ends in a watchdog
  reset; the sleeps while awake (at most 100 ms, until the next heartbeat) do not. The
  debug window after start (`BOARD_BOOT_AWAKE_MS`, 120 s in bring-up mode, else 30 s) is spent in WFI on purpose, so the
  application splits sleeps inside it into chunks of at most 1 s and feeds the watchdog
  before each. The station's stay-awake directive (`probe awake <1-1800 s>` on the station's
  UART or service page, protocol 4) holds the same two power constraints for that long, also
  after the window and in the field build: the way to attach a debugger to an **assembled**
  probe without the RST line. Its sleeps are chunked and fed the same way, so the watchdog keeps
  counting; it ends on its own, with `probe awake off` or `probe sleep`, and at most 30 minutes
  later (see [docs/probe-link.md](../../docs/probe-link.md#remote-parameters-and-directives)).
  Under `probe sleep` the station wakes the probe for it and lets it sleep again afterwards.
- The bench power modes (`BOARD_POWER_MODE`, see [Build options](#build-options)) keep standby
  off after the window as well, so their sleeps are chunked and fed for good. The rule, per
  power mode after the window:

  | Situation | Mode 0 (WFI only) | Mode 1 (TI idle) | Mode 2 (standby, default) |
  |---|---|---|---|
  | Every loop step, every flash erase (before and after) | fed | fed | fed |
  | Radio waits | WFI under `DISALLOW_IDLE`, bounded by the guard timers | same | same |
  | Sleep in the window or an AWAKE | chunks of at most 1 s, fed (WFI) | same | same |
  | Sleep after the window | chunks of at most 1 s, fed, for good (WFI) | the same in TI idle | one piece in standby, not fed; a standby a driver blocks ends in a watchdog reset |
  | Longest watchdog-counted time without a feed | about 1 s plus one step | same | in the window or an AWAKE about 1 s plus one step; after the window up to the whole sleep (not counted in standby; a standby a driver blocks resets 4 s after the last feed) |

  Modes 0 and 1 have no standby, so the watchdog catches every hang there; in mode 2 a hang
  in standby is caught only by the ClockP guard (or, on the bench, the T2b reset).
- The bootloader starts the watchdog before it jumps to a trial image, so a trial image
  that hangs even before its own `main()` resets too. With `BOARD_TRIAL_CONFIRM_S=0` the
  trial ends at the first station reply, normally the ACK to the image's first HELLO, long
  before the first watchdog reset 4 s after the start; so an image that never feeds the
  watchdog still passes its trial if it hears that reply. A deferred trial (T) confirms only
  from T s, so such an image is reset every 4 s, never reaches T and is rolled back after
  three trials; a never-confirm trial is always rolled back (see
  [Making an update bundle](#making-an-update-bundle)). A confirmed image is started without
  it and arms it in `main()`.
- A watchdog reset is a warm reset, which `SetupTrimDevice` turns into a pin reset on the
  CC13x0, so `HELLO.reset_reason` reports 1. VERIFY on hardware, together with TI's
  statement that the watchdog keeps its configuration in standby (the firmware re-arms it
  if it finds it stopped).

### Battery reading

The battery voltage in HELLO and HEARTBEAT (and `LINK_F_LOWBAT` below 2.4 V) is the lowest
VDDS that BATMON reported at the end of a transmission since the previous reading (once a
minute), or the idle reading if there was no transmission. The module draws an estimated
20 mA at 10 dBm (see "Power"). A cold or worn CR2477 can sag below the brown-out region under
that load while its idle voltage still looks fine, so the reading under load is the one that
predicts a failure. VERIFY on hardware that BATMON (continuous measurement) updates faster
than a frame lasts (3.5 ms or more: HEARTBEAT and TRIGGERED take 3.52 ms, RELEASED 3.84 ms), so
that the value read at the end of the TX was measured during it.

## The E70-433MT14S board

The E70-433MT14S is a 10 × 10 mm module with 20 castellated pads. It contains a
CC1310F128RSM (4 × 4 mm package, DIO0–DIO9, 128 KiB flash, 20 KiB SRAM), a 24 MHz crystal
and the RF network to a 50 Ω antenna pad. It has **no 32.768 kHz crystal**. Ebyte sells it
with its own transparent-UART firmware. The facts below come from the Ebyte manual; what it
does not document is listed as such.

### Pins

[board/board.h](board/board.h) has the map. Module pad and Ebyte's name for it in brackets:

| Function | CC1310 pin | E70 pad | Notes |
|---|---|---|---|
| CONTACT (input; a touch reads high with `BOARD_CONTACT_NC=1`, low with 0) | DIO0 | 20 (M0) | to the switch through ESD protection and 1 kΩ, 1 nF at the DIO |
| LED (output, high = on) | DIO1 | 19 (M1) | 330 Ω to the LED |
| Debug UART TX | DIO3 | 12 (TXD) | bring-up event log (`BOARD_BRINGUP=1`) or `BOARD_DEBUG_UART=1`; J2 pad TXD |
| cJTAG TMSC / TCKC | TMS / TCK | 5 / 4 | J2 |
| nRESET | RESET_N | 3 | J2 |
| RF | ANT | 6 | J1 (MCX jack) |
| Unused | DIO2, DIO4, DIO5, DIO6, DIO7, DIO9 | 13 (RXD), 11 (AUX), 18 (M2), 14 (LNA_EN), 15 (PA_EN), 17 | not connected on P2/P3 |
| Unused | DIO8 | none | not on a pad |
| Unused | X32K_Q2 / X32K_Q1 | 9 / 10 | 32.768 kHz crystal pins, not connected on P2/P3 |

**Unused DIOs are parked.** The manual does not say what the module connects to DIO2 and
DIO4–DIO9 inside. It calls DIO6/DIO7 control outputs for an external LNA/PA that "can be
left floating", and DIO8 is on no pad at all. The firmware therefore never drives them. They
are parked: input buffer off, pull-down, output driver off, no edge detection, no wake-up.
In that state a pin cannot fight anything inside the module, it does not float (an internal
gate on it sees a defined low, which is also the idle level of PA_EN/LNA_EN), and its input
buffer draws no crossover current. Driving them low was rejected, because it would short
anything inside the module that drives the line high.

- The bootloader parks them first thing in `main()` (`ios_init()` in
  [bootloader/boot.c](bootloader/boot.c)); only the reset handler's `SetupTrimDevice` and
  `.data`/`.bss` setup run before it. It then releases the pad latches
  (`PowerCtrlPadSleepDisable()` and `AONIOCFreezeDisable()`: I/O pad sleep and the AON IO latch). Shutdown holds the pads
  by pad sleep, and the boot ROM releases it after a power-on or pin reset but not after a
  wake-up from shutdown by an IO edge or a debugger. No wake-up source is configured today, so
  every exit from shutdown is a cold reset; the release keeps the SOS of the no-image path
  visible should a contact wake-up from shutdown be added. The shutdown latches the parked
  state again.
- The application's `PIN_init` table ([board/board.c](board/board.c)) lists every DIO of the
  package: LED off, CONTACT disarmed (pull-down, no interrupt), the debug TX pin high when a
  log uses it (`BOARD_BRINGUP` or `BOARD_DEBUG_UART`) or parked otherwise, and the unused DIOs
  parked again. Nothing
  reconfigures them later. Standby and shutdown keep the IO configuration.
- CONTACT, LED and TX keep their reset state (input buffer off, no pull, not driven) until the
  application configures them. The no-image path drives only the LED.

The host tests check the parked state after the bootloader (both paths), after `PIN_init`
and after 10 minutes of operation.

### LF clock

Without a 32.768 kHz crystal, SCLK_LF comes from the internal RC oscillator RCOSC_LF
(`BOARD_LF_RCOSC=1`, the default: CCFG `SCLK_LF_OPTION` = RCOSC_LF). TI's power driver
calibrates RCOSC_LF (`calibrateRCOSC_LF` in [board/board.c](board/board.c)) every time
XOSC_HF starts. Here that happens at every radio start after a sleep: before the first HELLO
at boot, before each heartbeat (every 100 ms) while active, and at each 60 s sniff. Between
frames sent back to back the radio stays on (it is powered down only before a sleep), so there
is no new calibration; the longest such stretches are the 5-frame TRIGGERED burst after a
closure (about 19 ms), the RELEASED repeats and an update transfer. The driver measures
RCOSC_LF against the 24 MHz crystal and corrects the RTC's sub-second increment, so the RTC
counts real time between calibrations. What is left is temperature drift between two
calibrations plus measurement error. TI rates an RTC run from a calibrated RCOSC_LF at
±500 ppm worst case (the sleep-clock accuracy it specifies for BLE on this clock).

On the LF clock: the RTC (the core's time base, every `*_us` time in `probe_core`), the
ClockP timeouts (sleeps, guard timers) and the RTC capture of contact edges. Not on the LF
clock: the RX windows (the radio timer, 4 MHz from the 24 MHz crystal), the chaining of an RX
window to the end of a TX, air times, and CPU delays. With an LF error e:

| Timing | Effect at e = ±500 ppm | Margin |
|---|---|---|
| Sniff period 60 s | ±30 ms | None needed. The station sends WAKE back to back for as long as it wants the probe, and the 12 ms sniff window covers a full WAKE cycle wherever it starts. |
| Sniff window 12 ms, reply windows 3 / 6 ms | exact (radio timer) | – |
| Heartbeats 100 ms, LED grid | ±50 µs per period | The station's 350 ms READY timeout spans more than 3 heartbeats either way. |
| `TRIGGERED.age_us` and `RELEASED.age_us` (edge to frame start) | e × age: ±0.5 µs at a 1 ms age (first frame), ±10 µs at the end of the 19 ms burst, ±33 µs at the 65.5 ms saturation | The 30.5 µs RTC resolution dominates up to about 60 ms. The station times a closure from the first TRIGGERED (or the RELEASED of a missed one) it receives; its late-trip limit is 20 ms. |
| Release debounce 2 ms | ±1 µs | RTC resolution dominates |
| First-link 3 s, link timeout 30 s, trial confirm 120 s, battery reading 60 s | ±1.5 ms to ±60 ms | Timeouts with no counterpart on the station |

Nothing in the timing code needed a change. Before the first calibration the RTC runs at
the factory-trimmed RCOSC_LF rate; the first radio start (the HELLO at boot) calibrates it,
so only the first milliseconds after a reset are affected. The host tests run the platform with
the LF clock off by 0, ±500 and ±2000 ppm (`set_lf_ppm` in [check/host](check/host)). They
check that the HELLO and sniff periods scale by 1/(1 + e), that the RX windows stay exactly
3.000 / 12.000 ms, and that `age_us` errs by e × age within two RTC ticks from the third
TRIGGERED of the burst on. The first two carry the TX lead estimates (the first hot TX still
uses the default lead) and are checked within 170 µs.

Cost: the standby current with RCOSC_LF is close to the XOSC_LF figure in the CC1310
datasheet (VERIFY on the bench). Each calibration keeps XOSC_HF running a little longer at a
radio start (VERIFY). For a board with a crystal on pads 9/10 (X32K_Q2/Q1, plus load
capacitors), build with `BOARD_LF_RCOSC=0` (CCFG XOSC_LF). The protocol does not need the
better accuracy.

### DC/DC

The CC1310 can supply its digital core and radio either from its global LDO or from its
internal DC/DC converter. The converter needs an external inductor (DCDC_SW to VDDR) and
saves about a third of the battery current while the radio or CPU runs. Two CCFG fields of
MODE_CONF select it:

- `DCDC_ACTIVE` (bit 26) covers active mode.
- `DCDC_RECHARGE` (bit 27) covers the periodic VDDR recharge in standby.
- 0 means "use the DC/DC"; that is TI's default.

`BOARD_DCDC` maps to both. `BOARD_DCDC=1` sets both to 0 (use the DC/DC); `BOARD_DCDC=0`, the
default, sets both to 1 (global LDO only).

**Why off.** The E70 manual neither shows nor mentions the inductor. Its current figures (RX
9 mA; TX 32 mA at 14 dBm) are about 1.5 times the CC1310 datasheet's DC/DC figures, which
is what the same chip draws from its LDO. On a module without the inductor, an enabled DC/DC
could not supply VDDR. `SetupTrimDevice` (bootloader) would switch to it and the chip would
reset in a loop (VDDR loss). That is recoverable only over cJTAG with a chip erase. The LDO
works on any module.

**Current cost of the LDO** (estimates from the CC1310 datasheet and the Ebyte figures, 3 V,
to be measured through JP1):

| | DC/DC | LDO (default) |
|---|---|---|
| RX | about 5.5–6 mA | about 8–9 mA |
| TX at 10 dBm | about 13 mA | about 20 mA |
| TX at 14 dBm | about 22 mA | about 32 mA (Ebyte) |
| Standby | about 0.7 µA | about the same (only the recharge pulses differ) |
| SNIFF average (12 ms RX per 60 s) | about 1.8 µA | about 2.5 µA |
| ACTIVE average (10 heartbeats/s) | about 0.6 mA | about 0.85 mA |

**Finding out.**

1. Read the factory CCFG before the first erase (see "Reading the factory firmware"). If
   Ebyte's own firmware runs with the DC/DC on, the inductor is there and `BOARD_DCDC=1` is
   safe.
2. If the read-out is not possible, build one bench unit with `BOARD_DCDC=1`. It either runs
   and draws about 6 mA instead of 9 mA in RX (inductor present), or it resets in a loop
   (chip erase, back to 0).

**Result (one module).** Ebyte's CCFG has the DC/DC on, and this firmware runs with
`BOARD_DCDC=1`, so the inductor is there. The default is still 0.

`BOARD_DCDC` is a CCFG option: build bundles with the value of the factory image. The Makefile
decodes the CCFG of every factory HEX it builds (`make`, `make factory` and `make check`;
`make bootloader` alone does not) with `mkimage.py verify --dcdc`, `--sclk-lf`. It fails if
TI's `startup_files/ccfg.c` did not apply the setting, because a `SET_CCFG_` name it does not
know would silently keep TI's default (DC/DC on).

### DC/DC on the fly

`BOARD_DCDC_RUNTIME` (version 17, default 0 = off) switches the converter on at run time while
the CCFG keeps the LDO for every boot (`BOARD_DCDC=0`; the two together do not compile). A
module without the inductor then costs at most a VDDR-loss reset per exposure, never a reset
loop, and the next boot refuses. 1 is a dry run: everything below happens, including the
journal records and the log, but no code that sets a PWRCTL bit is compiled; 2 writes
`DCDC_ACTIVE` (PWRCTL bit 2) only, never `DCDC_EN` (bit 0, the recharge in standby, which stays
on the global LDO as the CCFG says). The controller is in `app/main.c` ("DC/DC on the fly").

**Gate** (at the start, before anything can reset; default deny, the first match decides):

| Found at the start | Decision |
|---|---|
| Power-on (reset source 0) with a cold journal | allowed |
| Reset source other than 0, 1 (pin, watchdog) or 6 (system reset): VDDS, VDD, VDDR or clock loss, warm reset, wake-up from shutdown | refused (`src`) |
| Source 1 or 6 with the journal lost (or of another layout) | refused (`lost`) |
| An attempt still open: a reset while on | refused (`open`); the attempt becomes "broken" |
| DC/DC bits set in PWRCTL at the start (F2b clears them) | refused (`pwrctl`) |
| A failure record of the running image (same fingerprint) | refused by the record |
| A failure record of another image (an OTA that confirmed, a debugger flash of other content) | record cleared, then allowed |
| Otherwise (also a power-on that kept SRAM, if clean) | allowed |

A refusal writes the failure record (the newest wins) and holds for the whole boot: "LDO until a
power-on or a reflash". The record survives every reset that keeps SRAM, so a refused probe
refuses again; only a power-on that loses SRAM or another image running clears it. The
fingerprint is built from the running slot and its header CRC, so the record belongs to the
image that failed: nothing in the other slot changes it (an aborted or failed OTA, a trial that
rolled back to the failed image), nor a trial count, a confirmation or a rejection (state words
outside the CRC span); a 16-bit collision only keeps a probe refused (the safe side). After a
failure, reflash the base image (`BOARD_DCDC_RUNTIME=0`): another controller image would get one
more attempt.

**Enable** (one attempt per boot), in the main-loop step that accepted a station reply, from
`BOARD_DCDC_AT_S` (default 180 s) of uptime, when the radio is about to sleep for at least
20 ms with no contact edge waiting, the core is in mode ACTIVE, no reboot is pending (OTA,
the station's RESET, a trial expiry), the image is confirmed or a never-confirm trial (a
confirmation is a flash write: a trial waits for it and 10 s more, so the enable never shares a
step with it), and VDDS is at least 2400 mV both idle now and at the end of every TX since the
last step. The journal records the attempt as open and is sealed, and the ring record is
written, before PWRCTL is written; then the PWRCTL readback must show bit 2 alone. While a
persistent condition blocks it (no station reply for 2 s, a reboot pending, a trial not yet
confirmed or confirmed less than 10 s ago, a mode other than ACTIVE, VDDS low) one "waiting"
line per new reason.

**Revert** (back to the LDO for the rest of the boot), checked every step in this order:
PWRCTL not as the controller left it (bit 0 set, or any bit outside an attempt: unexpected,
cleared; bit 2 cleared by something else: lost), VDDS below 2400 mV (idle or under TX load),
3 rf errors within 60 s (`rf post`, `rf fs`, `rf guard`, `rf retry`; not `tx late`), mode OTA,
a pending reboot (`trial` for a trial expiry, else `reboot`), sniff (unless
`BOARD_DCDC_KEEP_IN_SNIFF=1`), no station reply for 5 s (from the last reply, the enable or
the last sniff exit; suspended in sniff with `KEEP_IN_SNIFF`), the lease (`BOARD_DCDC_LEASE_S`).
The link and lease reverts wait while the next action is a frame of a closure (at most one
burst, about 20 ms). Every flash erase or program and every planned reboot reverts first, inside
the core step. vdds, rf, readback, unexpected and stuck are failures: they also write the
failure record, so the next boots refuse. A converter that the controller switched on in this
boot and that does not switch off (bit 2 still set after one retry) writes the record and resets
(planned cause `dcdc-stuck`): the next boot starts on the LDO of the CCFG, F2b clears the bits and
the gate refuses. That is the only reset the controller can cause; the next boots that keep SRAM
refuse, so they never get there. A DC/DC bit found set outside an attempt (refused, armed, done,
or any bit in a dry run) is cleared once, never with a reset: the record, a ring record and a log
line once per new PWRCTL value and at most 4 per boot, so a bit that stays set or keeps coming
back neither floods the log nor overwrites the post-mortem ring (a bit that stays set shows as
`pwr=ERR`; a repeat is cleared again silently while the clears take). With `KEEP_IN_SNIFF` the
lease is checked at the sniff windows only (up to a sniff period late), and a WAKE that nobody
answers goes back to sniff after the first-link timeout (3 s) with the converter still on.

**Journal** (layout 1 unchanged, the two words reserved and 0 in older images, so every older
journal reads "no attempt, no failure record"; giving meaning to reserved zeros needs no new
layout, a field that moves or a non-zero value that changes meaning does). Header offsets 60 and
64, RAM 0x2000303C and 0x20003040, under the header CRC:

| Word | Bits |
|---|---|
| `dcdc[0]`, attempt | 0-1 state (0 none, 1 open, 2 closed, 3 broken), 2 dry run, 4-7 close reason (1 lease, 2 link, 3 sniff, 4 vdds, 5 rf, 6 ota, 7 flash, 8 reboot, 9 trial, 10 readback, 11 unexpected, 12 lost, 13 stuck), 8-15 boot & 0xFF, 16-31 uptime s at the enable |
| `dcdc[1]`, failure record | 0-3 reason (1 src, 2 lost, 3 open, 4 pwrctl, 5 vdds, 6 rf, 7 readback, 8 unexpected, 9 stuck), 4-7 reset source of a refusal (0 for a failure while on), 8-15 boot & 0xFF, 16-31 image fingerprint |

Images without the controller pass both words on untouched: an attempt a controller image left
open is still open when the next controller image boots, which then refuses. Ring kind 8
(`dcdc`): `a` = event (1 on, 2 off, 3 refused, 4 refused by the record, 5 unexpected) | reason
<< 8 | reset source << 16, `b` = PWRCTL: for "on" the value about to be written (the record
is written before the switch, so a converter that collapses VDDR at once still leaves it; its
`pwr` is the value before; in a dry run the value as it is), for "off" the value after the switch (for reason readback the wrong
readback of the enable), for "unexpected" the value found; `c` = uptime s, bit 31 a dry run.
Every sleep and standby record already holds PWRCTL[2:0] in `pwr`, so a standby hang with the
converter on is visible post mortem.

**Log** (bring-up log; without it the journal words and the ring carry the state). At the start,
right after `opts:` (which prints `dcdc=<BOARD_DCDC>/<BOARD_DCDC_RUNTIME>`):

    dcdc: runtime=2, enable at 180 s, lease 10 s, keep_in_sniff=0, vdds_min=2400 mV
    dcdc: runtime=1 dry run (sets no PWRCTL bit), enable at 180 s, lease none, keep_in_sniff=0, vdds_min=2400 mV
    dcdc: allowed (power-on, cold journal)
    dcdc: allowed (reset src 1 pin or watchdog, journal valid, no open attempt, no failure record; last attempt: boot 7 at 180 s, closed: lease)
    dcdc: failure record cleared (written by another image at boot 9)
    dcdc: refused (reset src 4 VDDR loss; open attempt from boot 7 at 180 s): LDO until a power-on or a reflash
    dcdc: refused (journal lost: other layout 2, reset src 1): LDO until a power-on or a reflash
    dcdc: refused (open attempt from boot 7 at 180 s: reset while on): LDO until a power-on or a reflash
    dcdc: refused (DC/DC bits set at start: pwrctl_boot=0x00000004): LDO until a power-on or a reflash
    dcdc: refused (failure record from boot 3: reset src 5 clock loss): LDO until a power-on or a reflash

At run time, with the time of the event:

    dcdc: waiting: no station reply for 2 s
    dcdc: waiting: vdds 2386 mV < 2400 mV
    dcdc: waiting: trial image, confirmation pending or under 10 s ago
    dcdc: on pwrctl=0x00000004 at 180 s: reply 0 ms ago, vdds 3000 mV, image confirmed
    dcdc: would enable at 180 s (dry run): up 180 >= 180 s, reply 0 ms ago, vdds 3000 mV, image confirmed, no OTA, no reboot pending, radio idle
    dcdc: off reason=lease pwrctl=0x00000000 after 10 s, LDO until the next boot
    dcdc: off reason=vdds pwrctl=0x00000000 after 20 s, failure record written
    dcdc: off reason=lost pwrctl=0x00000000 after 10 s (DCDC_ACTIVE cleared outside the controller)
    dcdc: would revert reason=link after 25 s (dry run)
    dcdc: unexpected pwrctl=0x00000005 (state on): cleared, failure record written
    dcdc: unexpected pwrctl=0x00000004 (state off): not cleared, failure record written
    dcdc: off failed: pwrctl=0x00000004 after a retry, failure record written, system reset

The 18th stats line, `stats pwr=DCA on_ms=60000 on_s=1234 st=on`: `pwr` LDO, DCA (bit 2 set
while on), DRY (virtually on in a dry run) or ERR (a DC/DC bit set that the controller did not
set); the time on in the interval (ms) and in this boot (s); the state (`ref` refused, `arm`,
`wait` armed past the enable time, `on`, `done`). Next to the receiver lines a minute at
`on_ms=60000` gives a direct A/B of the link on DC/DC against the LDO.

**What the bench can and cannot show.** There is no current meter: the bench proves "no harm"
(no reset, the same link, rf lines and VDDS) and the PWRCTL request, not that the converter
runs or saves current (the CC13x0 has no DC/DC status bit). A debugger flash may leave a
journal that the next pin reset finds lost: the gate then refuses until a power-on, so the
first attempt after a T3 flash needs a power cycle. Interrupts are masked for the switch
(about 30-60 us) only between radio commands. VERIFIED in the CC13x0 SDK 4.20 sources: the
power driver never writes PWRCTL, and `SysCtrl_DCDC_VoltageConditionalControl()` acts only when
the CCFG uses the DC/DC; a write elsewhere would show as `off reason=lost`. `make check` proves
on the compiled code of `app/main.c` that only `dcdc_hw_set()` (RUNTIME 2) can set a PWRCTL bit
there (check/README.md, "PWRCTL stores"). The linked image also holds driverlib's
`SysCtrl_DCDC_VoltageConditionalControl()` (`NOROM_` in the map), which has stores that set both
bits: it stays inert because the CCFG keeps the DC/DC off (`BOARD_DCDC=0`, enforced with the
controller), not because of that check.

### Station-commanded (BOARD_DCDC_REMOTE, version 18)

`BOARD_DCDC_REMOTE=1` (default 0) changes who arms the controller: never the probe itself, only the
station, in band. Every boot runs on the LDO (CCFG `BOARD_DCDC=0`, the F2b clear, the same default-deny
gate); the probe only becomes *ready* (uptime from `BOARD_DCDC_AT_S`, the image confirmed, VDDS
ok, mode ACTIVE, no OTA or reboot pending, not refused) and says so in the DC/DC block of its status
frames (protocol 6, docs/probe-link.md). The station sends `DCDC on` (a DIRECTIVE); the probe switches
at the next quiet reply step, normally in the directive's own step, through F8's enable path. "No" is
`DCDC off`: applied in every state, it takes effect in the same step (close reason `station`); the
station sends it when something looks wrong, the operator with `probe dcdc off`. Everything stays RAM
only (SRAM journal, no flash write): a reset or reboot always comes back on the LDO.

| `BOARD_DCDC_RUNTIME` | `BOARD_DCDC_REMOTE` | Meaning |
|---|---|---|
| 0 | 0 | No controller (the default). A DCDC directive is answered UNSUPPORTED/BUILD. |
| 1 | 0 | F8 dry run, timer-armed (bench, unchanged). |
| 2 | 0 | F8 real, timer-armed (bench, unchanged). |
| 1 | 1 | Remote dry run: station-armed, no PWRCTL store that sets a bit (bench step D7a). |
| 2 | 1 | Remote real: station-armed, `DCDC_ACTIVE` only (D7b, the field candidate). |

`REMOTE` needs `RUNTIME` 1 or 2. In this mode `BOARD_DCDC_AT_S` is the earliest enable, `BOARD_DCDC_LEASE_S`
an upper bound on the station's lease (0 = no bound) and `BOARD_DCDC_KEEP_IN_SNIFF` the permission for the
station's keep_in_sniff flag (0 = refused). An enable can come at any time after `AT_S`, so `AT_S` must be
at least 10 s *after* the end of the debug window (power modes 1, 2) and of the boot HELLO phase (compile
checks); a trial image is always busy, and so are the 10 s after a confirmation. `REMOTE=0` builds compile
exactly the F8 controller (the timer enable included); their only visible change is protocol 6 in the HELLO.
A remote image with the contact simulator (the rig) fits a slot only with `BOARD_RX_DIAG=0` (see History).

**Acceptance.** `DCDC off` (mode 0) is APPLIED in every state: a pending request is dropped at once, an
attempt that is on closes in the same step (after the closure frame, when one is next). `DCDC on` (mode 1,
lease 0..2000 s, flag keep_in_sniff) first has its arguments checked (see below), then, in this order: REFUSED (reason
= the gate's or the failure record's, or a failure close in this boot) for the rest of the boot; BUSY with
the core's reason (closure, release debounce or repeats: `mode`; `ota`; `trial`); while on or
pending the lease restarts now and the attempt moves to this directive's id (ACCEPTED); otherwise BUSY
for the first unmet condition (`uptime`, `trial` also for 10 s after a confirmation, `vdds` idle now or
at a TX end since the last step, `mode`, `reboot`, `ota`, `gap` = less than 10 s after the last switch,
`awake` = power modes 1 and 2, less than 10 s before or after the end of a stay-awake hold: that end
allows idle or standby again and switches the JTAG domain off, a power transition like a switch; the
debug window's end is that far from `AT_S` by the compile check, a station's AWAKE can end at any time),
else ACCEPTED: the request (REQ) switches at the next step that accepted a reply with the radio about to
sleep for at least 20 ms and no contact edge waiting, or lapses after 2 s. Bad arguments, in this order:
RANGE det 0 (mode 2 or more), FORMAT (an on shorter than 4 bytes, an off of 0 bytes),
RANGE det 1 (lease over 2000), RANGE det 3 (an unknown flag bit), UNSUPPORTED/BUILD (the keep flag in a
build with `KEEP_IN_SNIFF=0`). A flash write or a planned reboot cancels a pending request.

**Reverts** are F8's (lease = the shorter of the station's and `BOARD_DCDC_LEASE_S`; keep from the station's
flag), plus `station`. A benign close (lease, link, sniff, ota, flash, reboot, trial, station) re-arms: the
station may ask again after the 10 s gap. A failure close (vdds, rf, readback, unexpected, stuck, and
lost: `DCDC_ACTIVE` cleared outside the controller, which nothing in the image explains; an unexpected
DC/DC bit while armed or pending) writes the failure record as in F8 (lost as `unexpected`) and refuses
for the rest of the boot; later boots refuse by the record. In F8 (`REMOTE=0`) lost stays benign: there
no close re-arms anyway.

**Reports.** A change of the block is reported (a tailed heartbeat at the next reply window): at once for
the state class, the close, the refusal, the attempt and the flags, at most every 10 s for a WAIT/READY
flip or another wait reason. WAIT/mode (a closure, its release, sniff) is transient and reports nothing of
its own, so a touch on a READY probe adds no longer tailed heartbeat after its release.

**Journal**: `dcdc[0]` bit 3 (a reserved zero before) marks an attempt the station commanded, close reason
14 = `station`; no other change. Each attempt rewrites the attempt word (open, then closed).

**Log**: `opts:` prints `dcdc=0/2 dcdc_remote=1`, then

    dcdc: runtime=2 remote (station-commanded), earliest at 180 s, lease cap none, keep_in_sniff allowed=0, vdds_min=2400 mV
    dcdc: runtime=1 remote dry run (sets no PWRCTL bit), earliest at 180 s, lease cap 600 s, keep_in_sniff allowed=1, vdds_min=2400 mV

and the F8 gate line. At run time one line per DCDC directive (no "waiting" lines in this mode):

    dcdc: station on id=17 lease none keep_in_sniff=0: accepted
    dcdc: station on id=17: busy (uptime 95 s < 180 s)
    dcdc: station on id=17: busy (vdds 2350 mV < 2400 mV)
    dcdc: station on id=17: busy (6 s after the last switch, 10 s apart)
    dcdc: station on id=17: busy (stay-awake end 4 s away, 10 s apart)
    dcdc: station on id=17: refused (failure record from boot 3: vdds)
    dcdc: station on id=17: refused (failed in this boot: rf)
    dcdc: station on id=17: refused (at boot: reset src 4 VDDR loss)
    dcdc: station on id=17: range (lease 2001 s > 2000)
    dcdc: station on id=17: unsupported (keep_in_sniff not allowed by this build)
    dcdc: station on id=19: already on (attempt 17), lease 600 s from now
    dcdc: station on id=17: lapsed (no quiet reply step in 2 s: mode TRIGGERED)
    dcdc: station off id=18: was on
    dcdc: on pwrctl=0x00000004 at 1234 s: reply 0 ms ago, vdds 3000 mV, image confirmed, station id 17, lease none
    dcdc: off reason=station pwrctl=0x00000000 after 75 s, LDO until the next station request
    dcdc: off reason=vdds pwrctl=0x00000000 after 20 s, failure record written, refused for this boot
    dcdc: off reason=lost pwrctl=0x00000000 after 10 s (DCDC_ACTIVE cleared outside the controller), failure record written, refused for this boot

The DC/DC stats line keeps its form with `st=<ref|fail|wait|arm|req|on>` (refused by the gate, a failure in
this boot, an on now would be busy, ready, accepted and pending, on), and one more line follows it, the
last: `stats id=17 n=1 close=station` (the attempt's id, the attempts in this boot, the last close). The
id and count are a line of their own because the 41 characters after the time stamp do not hold all
fields of one line.

**Default.** The D7 implementation (version 18) keeps the default 0. The recommendation is to flip the
field build to `BOARD_DCDC_RUNTIME=2 BOARD_DCDC_REMOTE=1` in a separate one-line change (version 19) only
after D7b, D3 (DC/DC with linked standby, power mode 2) and the F8 real-enable steps D1a/D1b pass on the
bench: the station decides, nothing switches on without its directive (auto is off at the station by
default and a newly paired probe never inherits it), and a reset always comes back on the LDO. At the
flip, `make check` moves the default build's PWRCTL check from `--clear-only` to `--set-in=dcdc_hw_set`,
the golden options lines change, and `check/size_report.py` must confirm the slot margin. A dry remote
image reports "on" while it runs on the LDO: bench only, like the autonomous F8 builds.

### Power

The averages above follow the estimate in docs/probe-link.md, with the LDO currents: SNIFF
about 2.5 µA (standby plus one 12 ms RX window per minute); ACTIVE about 0.85 mA (10
heartbeats per second at 10 dBm, a 3 ms reply window on every fifth, radio start-ups, the
LED). A CR2477 (about 1000 mAh nominal) therefore gives a few weeks of continuous ACTIVE time.
In SNIFF only, its self-discharge limits the life. The peak current is the limit, not the
average: each frame draws about 20 mA, which a cold or part-used coin cell cannot supply
without VDD sagging towards brown-out. The board's 470 µF tantalum (C4) carries each frame,
and a touch is a burst of only 5 TRIGGERED (about 19 ms; earlier images sent them back to
back for 1 s, which no capacitor of this size can carry), then heartbeats with CONTACT (see
the power estimate in docs/probe-link.md). Measure on the bench: cut JP1 (bridged solder
jumper in the supply) and insert a meter or a current probe.

### RF front end

The CC1310 feeds its antenna network either differentially (RF_P and RF_N through a balun)
or single-ended from RF_P or RF_N. Its LNA bias comes from inside or from the network
outside. `CMD_PROP_RADIO_DIV_SETUP` must say which (`config.frontEndMode`,
`config.biasMode`). A wrong setting still works at short range but loses a lot of sensitivity
and output power. The E70 manual documents only the 50 Ω antenna pad and the LNA_EN / PA_EN
outputs, so the setting is a board option:

| Option | Default | Values |
|---|---|---|
| `BOARD_RF_FRONTEND_MODE` | 0 | 0 differential, 1 single-ended RF_P, 2 single-ended RF_N |
| `BOARD_RF_BIAS_MODE` | 1 | 0 internal bias, 1 external bias |

The default is TI's reference design for the CC1310 (the LaunchPad, and SmartRF Studio's
default): differential with external bias. A compact module copies the reference design more
often than not. The setting is application-only: a bundle can change it over the air.
433.92 MHz, 50 kbps and the 10 dBm default stay as they are.

### RF bring-up (bench)

Before the first erase, try to read the factory firmware (next section): `mkimage.py dump`
prints the front-end mode and bias that Ebyte's firmware uses, if its setup command can be
found. Otherwise find them on the bench:

1. **SmartRF Studio 7 over an XDS110 on J2.** Wire the LaunchPad XDS110 to J2 as in
   "Programming" (cell taken out of BT1, 3.3 V from the LaunchPad). SmartRF Studio 7 lists the
   CC1310 behind the XDS110. Open it in proprietary mode with the "50 kbps, 2-GFSK, 25 kHz
   deviation" setting, set 433.92 MHz, and:
   - export the settings for the CC13x0 SDK and take the `VERIFY` values of
     [app/smartrf_settings.c](app/smartrf_settings.c) from the export (overrides, PA table
     entry for 10 dBm in the 433 MHz band, `rxBw`, `intFreq`);
   - for each of frontEndMode 0/1/2 × biasMode 0/1 (in the setup command's fields), let the
     station transmit (`probe wake` with no probe answering repeats WAKE continuously). Read
     the RSSI in Studio's packet RX or continuous RX view at a fixed distance and
     orientation. If a spectrum analyser or SDR is at hand, also compare the carrier level of
     Studio's continuous TX for each mode.
2. **Confirm with the firmware.** Build the best one or two candidates
   (`make OPTS="-DBOARD_RF_FRONTEND_MODE=m -DBOARD_RF_BIAS_MODE=b" CC13X0_SDK=<sdk> factory`)
   and program them. Put the probe a few metres from the station and read `probe status` on
   the station's UART several times while the probe is active (`probe wake`). `rssi` is the
   station's RSSI of the probe's frames (probe TX); `probe_rssi` is the probe's RSSI of the
   station's frames (probe RX). The right setting gives the highest values in both
   directions. A wrong front end is expected to cost 10 dB or more (VERIFY).
3. Make the best setting the default in [board/board.h](board/board.h) and note the figures
   in the hardware README.

VERIFY list for the RF path:

- [ ] `smartrf_settings.c` values from a SmartRF Studio 7 export for 433.92 MHz, 50 kbps,
      25 kHz deviation (overrides, PA table, `intFreq`). The overrides match the SDK's
      CC1350_LAUNCHXL_433 examples. `rxBw` is 0x25 (119 kHz), not the export's 0x24 (98 kHz):
      with 98 kHz the station's frames, about 5 kHz off the probe's receiver on the bench,
      failed the CRC nine times in ten (a zero read as a one in the first bytes after the sync
      word), and the probe lost the link for minutes; see the comment there and "Receiver
      diagnostics".
- [ ] frontEndMode / biasMode as found above; record the RSSI of all candidates.
- [ ] Output power at 10 dBm (spectrum analyser or a calibrated SDR) and the TX current
      through JP1 (expected about 20 mA with the LDO). VDD during the 5-frame TRIGGERED burst
      with a cold or part-used CR2477 (C4 should hold it above 2 V).
- [ ] RX current (expected about 8–9 mA with the LDO); if much lower, the DC/DC may already
      be active, so check the CCFG.
- [ ] Range test with the station at the intended distance, then `probe status` loss
      counters.
- [ ] Whether DIO6/DIO7 (LNA_EN/PA_EN) or DIO8 (on no pad) do anything on this module: with
      the parked default, RX and TX must work. The optional IOC/GPIO read-out of the factory
      firmware shows whether Ebyte uses them. If the RSSI is far below expectations in every
      mode, check with Ebyte whether the module needs them driven. A pin that the module
      pulls high inside shows up as extra SNIFF current through JP1 (pull-down against it).

## Building with the CC13x0 SDK

You need:

- the TI SimpleLink **CC13x0 SDK 4.20** (`simplelink_cc13x0_sdk_4_20_xx_xx`), with its
  NoRTOS kernel and its prebuilt GCC libraries;
- the Arm GNU toolchain (`arm-none-eabi-gcc` 10 or newer, with newlib-nano);
- GNU make;
- Python 3;
- Git (optional; it supplies the build id and time).

```sh
cd firmware/probe_cc1310
make CC13X0_SDK=<sdk> ARM_PREFIX=<toolchain>/bin/arm-none-eabi-
```

Leave out `ARM_PREFIX` if `arm-none-eabi-gcc` is in `PATH`. Outputs go to
`build/probe_cc1310/release/` at the repository root (ignored by Git):

| File | Use |
|---|---|
| `bootloader.hex`, `bootloader.elf` | Bootloader plus CCFG |
| `app_a.elf`, `app_b.elf` | Application linked for slot A / slot B, for the debugger |
| `probe_a.img`, `probe_b.img` | Slot images: header + body |
| `probe_bundle.bin` | Update bundle for the station: header, image A, image B |
| `probe_factory.hex` | First programming over cJTAG: bootloader, CCFG and image A |

Single targets: `make bootloader`, `app_a`, `app_b`, `bundle`, `factory`, `sizes` (flash and
RAM use), `check` (see below), `clean`.

**SDK library names.** The Makefile links the prebuilt libraries below (names as in SDK
4.20.02.07):

- `source/ti/drivers/rf/lib/rf_singleMode_cc13x0.am3g`
- `source/ti/drivers/lib/drivers_cc13x0.am3g`
- `kernel/nortos/lib/nortos_cc13x0.am3g`
- `source/ti/devices/cc13x0/driverlib/bin/gcc/driverlib.lib`

If your copy names them differently, override them:

```sh
make CC13X0_SDK=<sdk> SDK_LIBS="<rf lib> <drivers lib> <nortos lib> <driverlib>" DRIVERLIB=<driverlib>
```

The RF patches (`rf_patch_cpe_genfsk`, `rf_patch_rfe_genfsk`) are compiled from
`source/ti/devices/cc13x0/rf_patches/*.c` if the SDK has them there. Otherwise they come
from the patch headers through `smartrf_settings.c`.

### Build options

Pass them with `OPTS`, for example `make OPTS="-DBOARD_DEBUG_UART=1" ...`. They are defined
in [board/board.h](board/board.h) and [bootloader/ccfg.c](bootloader/ccfg.c).

| Option | Default | Meaning |
|---|---|---|
| `BOARD_TX_POWER_DBM` | 10 | TX power. 0, 10 or 14 dBm. 14 also sets `CCFG_FORCE_VDDR_HH` in the bootloader's CCFG (see below). |
| `BOARD_LF_RCOSC` | 1 | 1 = SCLK_LF from the internal RC oscillator (the E70 has no 32.768 kHz crystal); 0 = a 32.768 kHz crystal on X32K_Q1/Q2. CCFG option. See "LF clock". |
| `BOARD_DCDC` | 0 | 1 = use the DC/DC converter (needs the inductor in the module); 0 = global LDO. CCFG option. See "DC/DC". |
| `BOARD_DCDC_RUNTIME` | 0 | DC/DC switched on at run time, with the CCFG on the LDO: 0 = no controller (as version 16); 1 = dry run (the gate, the conditions, the journal records, the triggers, the stats and the log, but no code that sets a PWRCTL bit); 2 = real (`DCDC_ACTIVE` only). Needs `BOARD_DCDC=0`. Application only. See "DC/DC on the fly". |
| `BOARD_DCDC_AT_S` | 180 | 30..86400: the earliest enable, s of uptime, at least 10 s away from the window end (power modes 1, 2), the end of the boot HELLO phase and a deferred trial's confirmation, and 10 s before a never-confirm trial's end. Only with `BOARD_DCDC_RUNTIME`. |
| `BOARD_DCDC_LEASE_S` | 0 | 0 = no lease (back to the LDO only on a trigger); 1..65535 = back to the LDO after this many s on. Only with `BOARD_DCDC_RUNTIME`. |
| `BOARD_DCDC_KEEP_IN_SNIFF` | 0 | 0 = back to the LDO before the first sniff sleep; 1 = stay on through sniff. Only with `BOARD_DCDC_RUNTIME`. |
| `BOARD_DCDC_REMOTE` | 0 | 1 = station-commanded DC/DC (protocol 6 DCDC directive): the controller never arms itself; `AT_S` is the earliest enable (at least 10 s after the window and the boot HELLO phase), `LEASE_S` a cap on the station's lease, `KEEP_IN_SNIFF` the permission for its keep flag. Needs `BOARD_DCDC_RUNTIME` 1 or 2. See "Station-commanded". |
| `BOARD_DCDC_RECHARGE` | (none) | Any non-zero value is a compile error: the VDDR recharge on the DC/DC (PWRCTL bit 0) is not supported. |
| `BOARD_RF_FRONTEND_MODE` | 0 | `frontEndMode`: 0 differential, 1 single-ended RF_P, 2 single-ended RF_N. See "RF front end". |
| `BOARD_RF_BIAS_MODE` | 1 | `biasMode`: 0 internal, 1 external LNA bias |
| `BOARD_BRINGUP` | 1 | Bring-up mode while new hardware is brought up: event log ("dmesg") on DIO3 (J2 pad TXD) at 115200 8N1, one timestamped line per event (boot banner, debug window, mode and link changes, long sleeps, radio errors, reboots), and a 120 s debug window after start. Set to 0 once the hardware runs reliably (DIO3 parked, 30 s window). Application only. See "After programming". |
| `BOARD_DEBUG_UART` | 0 | 1 = in addition, one log line per core step on DIO3. Bench use only: it changes the timing. |
| `BOARD_RX_DIAG` | with the log | Receiver diagnostics: RSSI polled during each sniff RX (CPU awake for those 12 ms), a `sniff:` line per sniff window, eight more stats lines (receiver counts, RX quality), the `link lost` / `link up` lines, the locator on the `rx bad:` dumps. 0 = the log and timing of version 12 (the RX quality counts and the radio report stay: they cost no time). Needs the log. Application only. See "Receiver diagnostics". |
| `BOARD_CONTACT_NC` | 1 | 1 = normally closed probe switch (opens on a touch); 0 = normally open (closes on a touch). Application only. |
| `BOARD_EDGE_RTC_CAPTURE` | 1 | Contact edges timestamped in hardware by AON RTC channel 1 |
| `BOARD_FAULT_HALT` | 0 | 1 = halt in fault handlers, for a debugger: the CPU spins there and feeds a running watchdog every 100 ms, so the chip is not reset and the fault state waits for the debugger. Bench use only: a faulted image never resets, so a trial image is not rolled back. Not with `BOARD_DCDC_RUNTIME=2` (a fault while on must reset back to the LDO; does not compile). 0 = reset. |
| `BOARD_BOOT_AWAKE_MS` | 120000 with `BOARD_BRINGUP`, else 30000 | Debug window after every start of the application: for this long the chip sleeps only in WFI with the CPU power domain on (the application holds `DISALLOW_STANDBY` and `DISALLOW_IDLE`; standby and TI's idle mode both switch the CPU domain off), so a debugger can always connect then, without the RST line. With the CPU domain off DSLite fails with `Error -242 ... router subpath could not be accessed`. Sleeps inside the window are split into 1 s chunks with a watchdog feed. Costs WFI instead of standby current (about 1-2 mA) for the window. 0 = no window; at most 4294967295 (49.7 days: the window end is a 64-bit uptime, there is no other cap). The station's stay-awake directive (`probe awake`) holds the same constraints at any time, with or without a window. Application only. |
| `BOARD_JTAG_PD_OFF` | 1 | At the end of the debug window (or an AWAKE), request the JTAG power domain off: a debugger session leaves it on and standby is not the real one while it is. 0 = leave it (bench A/B tests). Only where standby becomes allowed, so never in power modes 0 and 1. Application only. |
| `BOARD_POWER_MODE` | 2 | Power mode after the window and after an AWAKE: 0 = both constraints held for good (WFI only, the window never closes: a debugger can always connect without RST); 1 = `DISALLOW_STANDBY` held for good, `DISALLOW_IDLE` released (TI's idle mode, never standby); 2 = both released (standby). Modes 0 and 1 chunk their sleeps to 1 s and feed the watchdog for good (see "Watchdog"). Bench modes: never for the field (the cell). Application only. |
| `BOARD_TRIAL_CONFIRM_S` | 0 | Trial confirmation of an updated image. 0 = at the first station reply, reset at 120 s without one. T (1..2020) = deferred: only a station reply from T s after the boot confirms; still unconfirmed at T + 120 s, it resets into the bootloader's choice. `NEVER` (with `BOARD_TRIAL_EXPIRE_S`) = never confirmed, a planned reset at E s. With T or `NEVER` the reset after the expiry waits for a closed contact at most 60 s. See "Making an update bundle". Application only. |
| `BOARD_TRIAL_EXPIRE_S` | (none) | E (1..2140 s), only with `BOARD_TRIAL_CONFIRM_S=NEVER`: the planned reset of the never-confirm trial. With the bootloader's cap of 3 trial boots the confirmed image returns after about 3 x E s. Application only. |
| `BOARD_BOOT_HELLO_S` | 130 | Boot HELLO phase: during the first N s after the boot, while no station has replied, a HELLO about every 1 s (+-100 ms) with its reply window after the 3 s first-link time, so a station that comes up later finds the probe within about a second instead of a sniff period; then the check-in and sniff as before. 0 = off; up to 3 s changes nothing; at most 2000. 130 keeps it apart from the 120 s window on the bench; the final value is 120. Cost after a reset with no station reply: about 127 HELLOs (each with its status tail, a 3 ms window and the 1 Hz flash, about 0.17 mAs), about 22 mAs (about 0.006 mAh) per boot; continuous (about 0.17 mA) only in a reset loop shorter than the phase (see "Power estimate" in docs/probe-link.md). Application only. |
| `BOARD_TEST_RESETS` | 0 | Bench test variant: two planned test resets (watchdog, system reset) that prove the journal; needs the event log and a window of at least 70 s. See "Bench test variants". Never for the field. |
| `BOARD_TEST_CLOCKP_DROP` | 0 | Bench test variant: one ClockP compare event dropped at 300 s of a boot that a power-on with a cold journal armed, which the ClockP guard must rescue; needs a window of at least 310 s. See "Bench test variants". Never for the field. Only one test variant per image. |
| `BOARD_TEST_RESET_REASON` | 0 | Bench test variant of the DC/DC dry run (`BOARD_DCDC_RUNTIME=1` and the event log only): the reset sources 2, 3, 4 and 5 injected into the DC/DC gate, the banner and the HELLO at the 4 boots after an arming power-on. See "Bench test variants". Never for the field; not with the other test variants. |
| `BOOT_WRITE_PROTECT` | 1 | CCFG write protection of sectors 0, 1 and 31 (bootloader and CCFG) |

**Options that live in the CCFG must match the factory image.** The CCFG is part of the
bootloader image: only the factory (cJTAG) programming writes it, and it is write-protected
afterwards. An update bundle carries only the application slots, so it can never change the
CCFG, and nothing checks that a bundle was built with the same options as the factory
image:

- `BOARD_TX_POWER_DBM=14` selects the +14 dBm PA setting in the application and sets
  `CCFG_FORCE_VDDR_HH` in the CCFG. A 14 dBm bundle sent to a probe whose factory image was
  built for 10 dBm runs without the raised VDDR and transmits below 14 dBm (less range).
  The reverse (a 10 dBm bundle on a 14 dBm factory image) keeps VDDR raised and costs some
  current. To change the TX power level, reprogram the factory image over cJTAG.
- `BOARD_LF_RCOSC` selects the SCLK_LF source in the CCFG and the RCOSC_LF calibration in
  the application. A bundle built with the other value would leave the RTC uncalibrated
  (RCOSC_LF without calibration) or calibrate a crystal for nothing.
- `BOARD_DCDC` only affects the CCFG, so a bundle cannot change it.
- `BOOT_WRITE_PROTECT` only affects the CCFG.

The other options (`BOARD_RF_FRONTEND_MODE`, `BOARD_RF_BIAS_MODE`, `BOARD_DEBUG_UART`,
`BOARD_EDGE_RTC_CAPTURE`, `BOARD_FAULT_HALT`, `BOARD_BOOT_AWAKE_MS`, `BOARD_BRINGUP`, `BOARD_JTAG_PD_OFF`,
`BOARD_POWER_MODE`, `BOARD_TRIAL_CONFIRM_S`, `BOARD_TRIAL_EXPIRE_S`, `BOARD_BOOT_HELLO_S`, `BOARD_RX_DIAG`,
`BOARD_TEST_RESETS`, `BOARD_TEST_CLOCKP_DROP`, the `BOARD_DCDC_RUNTIME` group and
`BOARD_TEST_RESET_REASON`) are application-only and may differ between bundles. `make bundle` and `make check` check that the application binary contains a
`CMD_PROP_RADIO_DIV_SETUP` with the configured front end (`mkimage.py dump --rf-frontend
--rf-bias`).

Image header fields:

- `FW_VERSION` defaults to the number in `VERSION`.
- `BUILD_ID` defaults to the 12-character git hash, with `+` appended if the tree has
  local changes.
- `BUILD_TIME` defaults to `SOURCE_DATE_EPOCH`, then the commit time, then the current
  time.

All three can be set on the make command line. In a Git checkout, the same commit and
toolchain give byte-identical images.

## Programming (cJTAG)

The module is programmed over **2-pin cJTAG** (TMSC, TCKC), with nRESET and the VDD
reference. The 4 × 4 mm CC1310 does have JTAG_TDO and JTAG_TDI (DIO3 and DIO4, module pads 12
and 11), but the board uses DIO3 as the debug UART TX and leaves pad 11 unconnected. The board
brings the cJTAG lines out on **J2**, six pads on the back: VDD, RST, TCK, TMS, TXD (debug UART
out, DIO3) and GND. The pad arrangement and the labels are in the board README
([hardware/probe_cc1310/README.md](../../hardware/probe_cc1310/README.md), "Programming").
Wire by the signal names.

### CC13xx LaunchPad as the programmer (XDS110 at 3.3 V)

The LaunchPad's on-board XDS110 drives TMS, TCK and RST at a fixed 3.3 V and has no VTref
level shifting, so the probe board must run from the LaunchPad's 3.3 V:

1. **Take the cell out of BT1** (slide it out sideways). Q1 (the reverse-polarity P-FET) conducts both ways, so
   3.3 V on VDD would reach the cell and charge it. With the cell connected at 2.6–3.0 V, the
   3.3 V signals would also drive current through the ESD diodes into the board.
2. Remove all jumpers of the LaunchPad's isolation block, so its own CC13xx is disconnected.
3. Wire the **XDS110 side** of the jumper block to J2:

   | J2 | LaunchPad XDS110 side |
   |---|---|
   | VDD | 3V3 (powers the board) |
   | GND | GND |
   | TMS | TMS |
   | TCK | TCK |
   | RST | RESET |
   | TXD | TXD >> (target TX to the XDS110 backchannel UART; optional, debug log) |

   Check the jumper labels on your LaunchPad revision (VERIFY): the target's TX goes to the
   XDS110's UART RX.
4. In the tool, choose device **CC1310F128** and the **Texas Instruments XDS110 USB Debug
   Probe** with **cJTAG (1149.7) 2-pin** (UniFlash and CCS default to it for this device).

**Standalone XDS110** (TMDSEMU110-U, or another probe that senses VTref and follows
1.8–3.6 V): the board may run from its cell, and J2 VDD is only the VTref sense input. Do not
let the debug probe supply power on that pin, and never feed 3.3 V into VDD with the cell
in BT1.

### Reading the factory firmware (before the first erase)

The first chip erase destroys Ebyte's firmware, which is the only place where the module's
undocumented settings can be read. If the module's debug port is open, read it first:

- the whole flash, 0x00000–0x1FFFF (128 KiB, including the CCFG at 0x1FFA8);
- the SRAM, 0x20000000–0x20004FFF, while Ebyte's firmware runs (power the board for a few
  seconds, then halt without a reset). Its radio setup command is often built in RAM.
- optional, in the same halt: the IO configuration Ebyte's firmware set up, IOC `IOCFG0`–`IOCFG9`
  (0x40081000, 10 words) and GPIO `DOUT31_0` (0x40022080) and `DOE31_0` (0x400220D0). A DIO
  that the factory firmware muxes to a peripheral or the RF core, or drives as an output (DOE
  bit set), shows what the module connects to it inside (DIO6/DIO7 LNA_EN/PA_EN, DIO8). J-Link:
  `mem32 0x40081000, 10`, `mem32 0x40022080, 1`, `mem32 0x400220D0, 1`; OpenOCD: `mdw
  0x40081000 10`, `mdw 0x40022080`, `mdw 0x400220D0`. Note the values with the bench notes.

| Tool | Flash | RAM (halt first, no reset) |
|---|---|---|
| SEGGER J-Link (cJTAG for CC13xx) | `savebin flash.bin, 0x0, 0x20000` | `h`, then `savebin ram.bin, 0x20000000, 0x5000` |
| OpenOCD | `dump_image flash.bin 0 0x20000` | `halt`, then `dump_image ram.bin 0x20000000 0x5000` |
| UniFlash / Flash Programmer 2 | read flash to a file (menu names depend on the version, VERIFY) | memory view export (VERIFY) |

Then:

```sh
python3 tools/mkimage.py dump flash.bin
python3 tools/mkimage.py dump --base 0x20000000 ram.bin
```

`dump` accepts a raw binary (flash at address 0, or `--base`) or an Intel HEX. It prints:

- the CCFG: SCLK_LF source, DC/DC use (active and recharge), the 24 MHz crystal cap-array
  trim (XOSC_CAP_MOD, XOSC_CAPARRAY_DELTA), which debug TAPs are enabled, chip and bank erase
  permission, ROM serial bootloader and backdoor, IMAGE_VALID and write protection;
- every plausible `CMD_PROP_RADIO_DIV_SETUP`: front-end mode, bias, TX power, centre
  frequency, LO divider, rate and deviation;
- every plausible `CMD_FS` (frequency).

`--sclk-lf`, `--dcdc`, `--rf-frontend` and `--rf-bias` turn values into requirements (exit
status 1 if they differ). Use what it finds:

- **DC/DC on** in the factory CCFG means the inductor is fitted; consider `BOARD_DCDC=1`.
- **SCLK_LF** RCOSC_LF confirms the missing crystal.
- **frontEndMode / biasMode** of Ebyte's 433 MHz setup are the values for
  `BOARD_RF_FRONTEND_MODE` / `BOARD_RF_BIAS_MODE`.
- **Crystal cap array MODIFIED** means Ebyte trimmed the load capacitance for its 24 MHz
  crystal. Our CCFG keeps TI's default (no change), which would move the carrier by that trim.
  Add the same values to [bootloader/ccfg.c](bootloader/ccfg.c) before its `#include`:
  `#define SET_CCFG_MODE_CONF_XOSC_CAP_MOD 0x0` and
  `#define SET_CCFG_MODE_CONF_XOSC_CAPARRAY_DELTA 0x..` (the byte `dump` prints; VERIFY
  (CC13x0 SDK) names, as in the CC13x2 `startup_files/ccfg.c`). The CCFG is part of the
  bootloader, so this goes out with the factory image only; update bundles do not change it.
  `python3 tools/mkimage.py dump ../../build/probe_cc1310/release/probe_factory.hex` then shows the
  value. Check the carrier against the station afterwards (`probe status` RSSI, or a
  spectrum analyser).

Keep the read-out files with the bench notes.

### Ebyte's factory firmware and debug lock

Ebyte does not document the CCFG of its factory image. A vendor that wants to protect its
firmware can lock the CPU debug port (CCFG `CPU_DAP_ENABLE` not 0xC5), and it could also
disable chip erase (`CHIP_ERASE_DIS_N` = 0). The cases:

1. **Debug port open.** Read the firmware (above), then chip erase and program.
2. **Debug port locked, chip erase allowed.** The CPU cannot be accessed and nothing can be
   read, but the JTAG controller can still trigger a chip erase. Use Flash Programmer 2's
   **forced mass erase** for CC13xx/CC26xx, or UniFlash's CC13xx/CC26xx mass erase (also
   on its command line, `dslite` with a mass-erase mode such as
   `--mode cc13xx-cc26xx-mass-erase`; VERIFY the exact flag in your UniFlash version).
   After the erase the flash and the CCFG are blank, the ROM finds no valid image and leaves
   the debug port open, and programming works. The front end and DC/DC must then be found on
   the bench.
3. **Debug port locked and chip erase disabled.** Nothing can erase or reprogram the chip;
   the module is unusable for this firmware, and there is no recovery. Our own CCFG never
   does this: `mkimage.py verify` refuses a bootloader or factory HEX with debug access off or
   chip erase disabled, and `dump` prints a NOTE when it sees it in a read-out.

So check the first board of a batch before having more assembled. A module that connects and
erases once is safe from then on, because our CCFG keeps debug access and chip erase enabled.

### Mass erase first

Erase the whole chip (mass erase or chip erase) before the first programming, for three
reasons:

- The module comes with Ebyte's UART firmware. Its CCFG may enable the ROM serial
  bootloader or set write protection, and stale data left in slot B or the NV sector
  would confuse the bootloader.
- Our CCFG write-protects sectors 0, 1 and 31 (`BOOT_WRITE_PROTECT`). After the first
  programming, the bootloader and CCFG can only be rewritten after a **chip erase** (mass
  erase, which the CCFG keeps allowed). Per-sector erase of those sectors fails, and so
  does a bank erase ("erase all unprotected sectors"), which skips them.
- `probe_factory.hex` assumes erased flash everywhere it has no data: slot B and NV.

The protection takes effect at the next reset, so a single erase-then-program pass works.

**Reprogramming a probe that already has this firmware** (a new bootloader or CCFG, or
recovery) needs a real chip erase, because sectors 0, 1 and 31 are now protected. Flash
Programmer 2's *forced mass erase* is a chip erase. Whether UniFlash's "Erase entire flash"
or a J-Link `erase` is a chip erase or a bank erase depends on the tool version (not
verified). A tool that implements "erase all" as a bank erase leaves the old bootloader and
CCFG in place, and programming or verifying address 0x0000 then fails: if that happens, use
the forced mass erase. For bench and development units, build with
`OPTS=-DBOOT_WRITE_PROTECT=0` until the bootloader is final, so that any erase method works.

### Writing the factory HEX

All of the tools below program `build/probe_cc1310/release/probe_factory.hex`. Only
UniFlash (its `DSLite` command line, XDS110 firmware 3.0.0.45) has been used with this firmware.

**TI XDS110 + UniFlash.**

1. Choose device **CC1310F128** and connection **Texas Instruments XDS110 USB Debug Probe**.
   The default connection is 2-pin cJTAG.
2. Under *Settings & Utilities*, set the erase method to **Erase entire flash** before
   loading the program.
3. Load `probe_factory.hex` and click *Load Image*.

**SmartRF Flash Programmer 2** (XDS110 or other XDS probes).

1. Select the device and `probe_factory.hex`. Choose the erase option that erases the whole
   flash, not just the pages in the image or the unprotected pages. Then run *Erase*,
   *Program* and *Verify*.
2. If the probe cannot connect because a CCFG disabled debug access, use the tool's *forced
   mass erase* for CC13xx/CC26xx. Its menu location depends on the version.

**SEGGER J-Link** (a model with cJTAG support for TI CC13xx):

```
JLinkExe -device CC1310F128 -if cJTAG -speed 1000 -autoconnect 1
J-Link> erase
J-Link> loadfile probe_factory.hex
J-Link> r
J-Link> g
J-Link> exit
```

**OpenOCD** (cc26xx flash driver). The adapter must handle 2-pin cJTAG for this package;
XDS110 is the expected choice. The target script is `target/ti_cc13x0.cfg` in OpenOCD 0.11
and 0.12, or `target/ti/cc13x0.cfg` in newer trees. Erasing all sectors of the bank makes
the cc26xx driver erase the whole bank, but as far as known it does this with the flash
state machine's bank erase, which skips sectors protected by the CCFG. Use this recipe only
on a chip without our CCFG protection: a new module (after its vendor CCFG allows it), or
one built with `BOOT_WRITE_PROTECT=0`. Otherwise do the chip erase with UniFlash or Flash
Programmer 2 first. Not verified with OpenOCD.

```sh
openocd -f interface/xds110.cfg -f target/ti_cc13x0.cfg \
  -c "init; reset halt; flash erase_sector 0 0 last; program probe_factory.hex verify; reset run; shutdown"
```

### After programming

- The bootloader starts slot A, the probe goes to ACTIVE and sends HELLO with the 3 s
  first-link timeout (a HELLO every 100 ms). With no station in range it then goes on with the
  boot HELLO phase (`BOARD_BOOT_HELLO_S`, 130 s by default): a HELLO about every second until
  130 s after the boot, so a station switched on later finds it within about a second; then
  its check-in, and it falls back to SNIFF.
- **Bring-up log (default while `BOARD_BRINGUP=1`).** Read J2 TXD (DIO3) at 115200 8N1 with a
  3.3 V UART; with the LaunchPad wiring above it is the XDS110's backchannel UART (the
  "Application/User UART" serial port). One timestamped line per event, like `dmesg`:
  ```
  [0.000] mh20 probe boot: fw 0000000c, slot A, reset: pin or watchdog, id 12345678
  [0.006] vdds 3320 mV, chip id 2b9be02f, radio open, contact NC, JTAG power domain off
  [0.011] debug window: no standby for 120 s, a debugger can connect without RST
  [0.019] reset: src=1 resetctl=0x00000002 ctl1=0x00000000 warmreset=0x00000004 rtc_start=812.345
  [0.027] power: pwrctl_boot=0x00000000 pwrctl=0x00000000 jtag_pd=0
  [0.033] journal: valid boot=7 prev_cause=none prev_up>=780 (unplanned)
  [0.044] opts: window=120000 mode=2 sim=0 dcdc=0/0 trial=0 hello=130 test_resets=0 clockp_drop=0 jtag_pd_off=1 guard_ms=1037
  [0.049] post-mortem: 31 records, seq 2146..2176
  [0.058] pm 2146 sleep t=811.910 plan=95 end=812.005 timer chunks=1 cmp=812.005 evf=0/1 pwr=0x20 vdds=3312
  ...
  [0.330] mode ACTIVE, not linked
  [3.330] boot hello: no station reply yet, a HELLO about every 1 s until 130 s
  [60.083] stats up=60 boot=7 jnl=valid
  ...
  [120.000] debug window closed: standby allowed, JTAG power domain off
  [130.330] boot hello: over at 130 s, check-in
  [130.341] mode SNIFF, not linked
  ```
  With a station in range the probe links at its first HELLO instead (`mode ACTIVE, linked`;
  `boot hello: linked` when that happened during the phase). A station that answers a HELLO of
  the phase with SLEEP (`probe sleep` pending) ends it with `boot hello: ended by the station's
  SLEEP`, and the probe sniffs.
  The lines from `reset:` to the `pm` records and the `stats` lines are described in
  [Journal, stats and post-mortem ring](#journal-stats-and-post-mortem-ring).
  The window line names the power mode (`BOARD_POWER_MODE`): mode 1 adds `; then idle only,
  never standby (mode 1)` and its window ends with `debug window closed: idle allowed, standby
  stays off (mode 1), JTAG power domain on|off` (reported, not changed); mode 0 prints
  `debug window: no standby, window held (mode 0), a debugger can connect without RST` and never
  `debug window closed`; without a window mode 1 prints `debug window: none; idle only, never
  standby (mode 1)`. A deferred or never-confirm trial image adds `trial: expire at <s> s
  unless confirmed (from <T> s, at a station reply)` or `trial: expire at <E> s (never
  confirmed)` after the `opts` line, then `trial: confirmed at <s> s` when it confirms, or
  before its planned reset `trial: expired at <s> s, not confirmed`, `trial: end at <s> s, never
  confirmed` or `trial: expired at <s> s, a closure cut after 60 s (now <s> s)`.
  The JTAG power domain: a debugger session leaves it on, and standby is not the real one
  while it is; the end of the debug window requests it off (`BOARD_JTAG_PD_OFF`, default 1;
  a debugger that connects later powers it up again). On the bench it was already off
  after an app-only flash followed by a pin reset.
- **Bench caution: end every debugger session with a pin reset.** A DSLite connect (flash,
  memory read, Test Connection) resets the chip and leaves the JTAG power domain on; the
  firmware cannot switch it off then. While it is on, a software reset (the station's
  `probe reset`, the reboot after an OTA update, a trial timeout) stops in the boot ROM
  waiting for the debugger: no banner, no radio, until a pin reset (XDS110 RST) or a power
  cycle. Seen on the bench on 2026-12-07; the same `probe reset` with no session since the
  last pin reset rebooted at once. The reboot log line says when the domain is on. In the
  field there is no debugger, so this is a bench-only trap. **OTA trial steps:** after every
  DSLite session, power-cycle the probe (or give it the pin reset that the bench tools end
  their sessions with), and arm an update only when the latest banner shows `jtag_pd=0`. The
  planned reboots of a deferred or never-confirm trial (`BOARD_TRIAL_CONFIRM_S`) are system
  resets too: with the domain on they stop in the boot ROM and the bootloader's trial cap goes
  on only after a pin reset (it counts the trial at the next trial boot). Such an image warns
  at its boot: `trial: JTAG power domain on (debugger session since the last pin reset): the
  planned reboot stops in the boot ROM until a pin reset`. In power modes 0 and 1 the window
  never switches the domain off, so the state the banner shows holds for the whole run: a
  standby, idle or trial-reboot result counts only with `jtag_pd=0` in the banner (seen after
  an app-only flash followed by a pin reset, or after a power cycle; on after a DSLite connect
  without a pin reset); with `jtag_pd=1` power-cycle first.
  Each line carries the time of its event. Mode and link changes (noted after every core
  step, so short modes such as RELEASING or OTA appear too), sleeps longer than 2 s with
  their wake-up reason, the end of the debug window, radio errors (`rf post`, `rf fs`,
  `rf guard`, `rf retry`, `tx late`: a scheduled TRIGGERED that started late, its `age_us`
  short by that many microseconds), a ClockP guard rescue (`clockp rescue: overdue <n> ms`,
  see below) and `reboot` are logged; the 10 Hz heartbeats are not.
  Every closure adds one timing line for its first TRIGGERED, e.g.
  `trig edge>step 21 step>tx 2280 cold age sent 2301 true 2282 us`: contact edge -> core
  step, step -> TX start, whether the radio had to start, the `age_us` sent and the real
  edge -> TX start (sent - true is the station's error in placing the edge). Events are recorded in
  a small ring (48 lines) and printed at the start of the next sleep with at least 30 ms to spare
  (and before a reboot), and only until 12 ms before its end, so no line delays a TX, a reply
  window or a sniff RX; a contact edge stops the printing, so a touch waits for at most one line
  (about 4 ms, at most 5.6 ms for a 64-character line). On the air, the
  HELLO the probe sends after every start carries the firmware version, the reset reason
  and the battery voltage; the station prints them.
- **Debug log.** Build with `OPTS="-DBOARD_DEBUG_UART=1"`: in addition, each core step prints
  one line of hex fields. Logging every step changes the timing (the link may not hold); do
  not use it for timing measurements.
- The probe id is the low 32 bits of the factory IEEE MAC address. The station shows it
  after the first link.
- `HELLO.reset_reason` is `SysCtrlResetSourceGet()`, with these values:

  | Value | Reset source |
  |---|---|
  | 0 | power-on |
  | 1 | reset pin; also a watchdog reset (converted to a pin reset, VERIFY) |
  | 2 | VDDS loss |
  | 3 | VDD loss |
  | 4 | VDDR loss (also a DC/DC enabled without its inductor) |
  | 5 | clock loss |
  | 6 | system reset (OTA reboot, station `probe reset`, trial expiry, init failure, fault handler, debugger); the journal names the planned cause: none = the fault handler or a debugger |
  | 7 | warm reset |
  | 8 | wake-up from shutdown |

### Journal, stats and post-mortem ring

The application keeps a journal in SRAM at 0x20003000 (`.noinit`, 1096 of 2048 reserved bytes)
that every reset keeps unless SRAM itself is lost. A header (magic, its complement, layout 1,
size, CRC-32 equal to `zlib.crc32` of the 68 header bytes before it) says whether it survived.
The bring-up log prints it after the debug window line:

- `reset: src=<n> resetctl= ctl1= warmreset= rtc_start=<s>`: the reset source
  (`SysCtrlResetSourceGet()`, the table above) and the raw AON_SYSCTL RESETCTL, AON_WUC CTL1 and
  PRCM WARMRESET, and the AON RTC as the boot found it (before the power driver restarts it: the
  previous boot's uptime if the RTC kept running).
- `power: pwrctl_boot= pwrctl= jtag_pd=<0|1>`: AON_SYSCTL PWRCTL at the start and now, and the
  JTAG power domain. The application clears DCDC_ACTIVE and DCDC_EN (bits 2 and 0) as its first
  statement, whatever a previous image left; `(DC/DC bits cleared)` says that it found them set.
  With this board's CCFG (global LDO) PWRCTL reads 0.
- `journal: <state> boot=<n>`, the state found at the start: `cold` (invalid after a power-on),
  `lost` (invalid after any other reset: SRAM was not kept; `(other layout <n>)` for a journal
  of another firmware layout), `valid`, or `valid-por` (valid after a power-on that kept SRAM).
  The boot count goes up by one per boot of a valid journal. For a valid journal it adds the
  previous boot's planned reset cause and its uptime in seconds: `prev_up=<s>` when a planned
  reset recorded it, `prev_up>=<s>` (the last minute written) otherwise. A planned reset writes
  its cause just before the reset:

  | Cause | Written by | Reset source it should give |
  |---|---|---|
  | `none` | (no planned reset) | |
  | `ota` | reboot after an OTA update | 6 |
  | `station-reset` | the station's `probe reset` (RESET directive) | 6 |
  | `trial-expiry` | an unconfirmed trial image at 120 s, or at T + 120 s (`BOARD_TRIAL_CONFIRM_S=T`) | 6 |
  | `init-fail` | `PIN_init` (detail 1), `PIN_open` (2) or `RF_open` (3) failed | 6 |
  | `wdt-test` | `BOARD_TEST_RESETS` test 1 | 1 (a watchdog reset reads as a pin reset) |
  | `test` | `BOARD_TEST_RESETS` test 2 | 6 |
  | `reboot` | a core reboot without a reason (not expected) | 6 |
  | `trial-end` | the planned end of a never-confirm trial at E s (`BOARD_TRIAL_CONFIRM_S=NEVER`) | 6 |
  | `trial-cut` | either trial reset, after waiting 60 s for a closure to end (T and `NEVER` only) | 6 |
  | `dcdc-stuck` | the DC/DC controller could not switch the converter off (detail: the PWRCTL readback), see "DC/DC on the fly" | 6 |

  The numbers 0..10 in this order are the journal's `cause` byte (the bench tools decode it);
  `detail` is the core's reboot reason (3 trial expiry, 4 trial end, 5 trial cut). The two
  `dcdc` words of the header (0x2000303C, 0x20003040) are the DC/DC attempt and failure records
  ("DC/DC on the fly").

  `(unplanned)`: no planned cause and a reset other than a power-on (RST, the watchdog, a
  brown-out); `(unplanned: fault handler or debugger)`: a system reset without a planned cause;
  `(planned reset did not complete: src <n>)`: a planned cause, but another reset came first.
- `opts: window= mode= sim= dcdc= trial= [hello=] test_resets= clockp_drop= jtag_pd_off= guard_ms=`:
  the build options that matter on the bench (`mode=<BOARD_POWER_MODE>`: 2 standby allowed after
  the window, 1 TI idle only, 0 WFI only; `trial=0`: a trial image confirms at the first station
  reply, `trial=<T>` from T s, `trial=never/<E>` never, planned reset at E s; `hello=<s>` the boot
  HELLO phase, only when on; `dcdc=<BOARD_DCDC>/<BOARD_DCDC_RUNTIME>`). With the DC/DC
  controller its lines follow (`dcdc: runtime=...` and the gate, see "DC/DC on the fly").
- `post-mortem: <n> records, seq <first>..<last>` (or `none (journal <state>)`), then the
  records of the previous boots, oldest first: at most 31, because the new boot's own `boot`
  record has already taken the oldest slot when they are printed.

The post-mortem ring holds the last 32 records (at 10 Hz about 1 s): every sleep, every standby
(one record from entry to exit, written by a power notification, so a hang in standby leaves it
`open`), every ClockP guard event and every planned reset. Each record has its own check word,
so one cut by a reset is skipped. Times are seconds.milliseconds of the RTC of the boot that
wrote them; `cmp` is the ClockP compare (AON RTC channel 0), `evf` the RTC event flags of
channels 0/1/2 (bits 0/1/2) at the record's start / end, `pwr` PWRCTL[2:0] plus JTAG_PD_ON
(0x08), the debug window or an AWAKE holding the power constraints (0x10), the contact input
armed (0x20) and, outside the window and an AWAKE, the power mode holding `DISALLOW_STANDBY`
(0x40, modes 0 and 1) and `DISALLOW_IDLE` (0x80, mode 0), `vdds` the BATMON reading:

```
pm <seq> boot t= resetctl= rtc_start= boot= jnl=        (written before the RTC restarts: t is still the old RTC)
pm <seq> sleep t= plan=<ms> end=<t> <timer|contact> chunks=<n> cmp= evf=<o>/<c> pwr= vdds=<mV>   (end=open: never ended)
pm <seq> stby t= cmp= wusel=<MCUWUSEL> out=<t>|open|aborted evf=<o>/<c> rech=<RECHARGESTAT> pwr= vdds=
pm <seq> rescue t= cmp= overdue=<ms> evf= icsr= n=        (the guard posted an overdue ClockP tick)
pm <seq> due t= cmp= overdue=<us>us evf= icsr=           (the guard found a tick merely being serviced)
pm <seq> reset t= cause= detail= up=<s>
pm <seq> drop t= tick= cmp=                              (BOARD_TEST_CLOCKP_DROP)
pm <seq> dcdc t= on|off reason=<r>|unexpected pwrctl= up=<s> [dry]   (DC/DC controller, ring kind 8)
pm <seq> dcdc t= refused reason=<r>|record=<r> src=<n> up=<s> [dry]
```

Every build with the log decodes kind 8, so an image without the controller (the base image
reflashed after a DC/DC failure) still prints the controller's records it finds.

Without the log, read the journal with a RAM read-out of 0x20003000-0x200037FF (for example
`DSLite memory ... -r 0x20003000,0x800`; a debugger session like any other: end it with a pin
reset, see the bench caution above); the layout is in `app/main.c` (`jnl_hdr_t`, `pm_rec_t`)
and in `tests/verify_mkimage.py`. The next boot takes the journal over (boot count, one ring
slot), so read it before the probe boots again if possible.

The ClockP guard (AON RTC channel 2, continuous, every 1.037 s, AON_PROG0 interrupt and MCU
wake-up WU2) posts the RTC interrupt when ClockP's tick is overdue: a lost tick costs at most
one period instead of hanging in standby. It counts a rescue only when the compare is more than
2 ms behind the RTC; a tick that is merely being serviced (the guard runs between ClockP's RTC
interrupt and its work) counts as `due`. A rescue also logs `clockp rescue: overdue <n> ms`.

Every 60 s, at the start of a scheduled sleep with room, the bring-up log records 17 `stats`
lines (9 with `BOARD_RX_DIAG=0`; one more, the last, with the DC/DC controller); every build writes the uptime into the journal then. The counts are per interval: what
happened since the previous stats lines (about a minute; a skipped snapshot folds into the
next). `rescue` and `skip` are totals since the start; `stby_max`, `fs_max` and `vdds_min` are
the extremes of the interval. So the lines do not grow with the uptime: each has at most 62
characters (64 with the line end, about 5.6 ms) up to 10^8 s of uptime at any real rate
(per-interval counts below 10^5); the totals since the start stay in RAM (`st` in `app/main.c`):

```
stats up=<s> boot=<n> jnl=<state>
stats stby=<standbys> stby_ms=<time in standby> stby_max=<longest standby, ms>
stats idle=<TI idle> wfi=<WFI> pwrctl=<PWRCTL>
stats wake_t=<sleeps ended by the timer> wake_c=<by a contact> sw_rtc=<standbys woken by RTC channel 0>
stats sw_guard=<by channel 2, the guard> sw_edge=<by channel 1, a contact edge> sw_other=<by none of them>
stats rescue=<total> due=<guard calls that found a tick in service> guard=<guard calls> skip=<total>
stats rf_post= rf_fs= fs_max=<longest radio start, us>      (rf_*: the radio error lines)
stats rf_guard= rf_retry= tx_late=
stats vdds_min=<lowest VDDS, mV, under TX or idle> jtag_pd=<0|1> stack=<deepest stack use>/2048
stats rx_win=<RX windows> rx_frm=<frames for this probe> rx_bad=<entries with a bad length or CRC>
stats rx_fgn=<valid frames not for this probe> rx_sync=<sync words found> rx_stop=<dropped by the radio>
stats snf_win=<RX-only windows (sniff)> snf_frm=<their frames> temp=<chip temperature, C>
stats snf_rssi=<lowest>/<highest RSSI read in the RX-only windows, dBm, or none>
stats rq_win=<reply windows ended> rq_ok=<with a valid station reply> rq_bad=<without, a rejected entry>
stats rq_sil=<without a sync word> loss=<unanswered check-ins> chk=<check-ins>
stats rq_rssi=<min>/<avg>/<max RSSI of the valid replies, or none> bad_rssi=<highest of the rejected entries, or none>
stats gap_ms=<longest time without a valid reply: interval>/<since boot> link=<links>
```

`skip` counts the minutes whose snapshot was not taken because the previous lines were still
waiting in the ring.

**Receiver diagnostics** (`BOARD_RX_DIAG`, on with the log). `rx_win` counts every window the
probe listened in (the reply window after a frame with ACKWIN, the sniff RX); `rx_frm` the frames
it delivered to the core. `rx_sync` and `rx_stop` are the radio core's own packet counts
(`rfc_propRxOutput_t` of `CMD_PROP_RX`, cleared before and read after every RX command): every
packet whose sync word it found, and those it dropped for an illegal length or a full buffer.
In an RX-only window (sniff) the probe reads the RSSI about every 250 us instead of sleeping in
WFI, and logs one line per window. The first two readings of each RX command (500 us: the receiver
start and the AGC settling, which versions 13-15 logged as a bogus 0 dBm maximum) are skipped, and
a reading of 0 dBm or more is dropped and counted:

```
sniff: nothing, sync 0 bad 0, rssi -104..-98 dBm (46)
sniff: frame, sync 1 bad 0, rssi -103..-57 dBm (12, 1 dropped)
sniff: nothing, sync 0 bad 0, rssi none (44 dropped)
```

Each stats interval also logs the raw bytes of the first three rejected entries and of the first
valid frame (the length byte and the next 14 bytes, the CRC computed over the received bytes
and the CRC received, the appended RSSI), to set against the frame the station sent. A rejected
entry ends with `fix=<byte>.<bit>`: the single flipped bit its CRC syndrome names (byte 0 = the
length byte; `fix=none` if no single bit explains it, `fix=ok` if the CRC matches; see
docs/probe-link.md, "Single-bit locator": a hint, not proof, the same position in several dumps is
the signature). It is found when the line is printed, from the dump when the whole frame is in it,
else from the syndrome kept at capture; for an illegal length only the flipped length byte is tried.
These lines are about 100 characters (8.7 ms):

```
rx bad: crc b9b6/a76c rssi -61: 0a 8a 00 55 fd 37 41 c8 3f a7 6c fix=1.3
rx ok: crc 7144/7144 rssi -60: 0a 82 00 55 fd 37 42 c8 40 71 44
```

**RX quality** (protocol 5; the counts in every build, the lines with `BOARD_RX_DIAG`). The core
classifies every reply window that ends (HELLO, heartbeat with ACKWIN, OTA_REQ; not the sniff RX,
not a window a contact edge aborted): `rq_ok` a valid station reply, `rq_bad` none but a rejected
entry (the radio found a sync word, the CRC failed: the version 14 fault), `rq_sil` no sync word at
all; the rest heard a WAKE or another probe. `gap_ms` is the longest time without a valid reply, an
ongoing one included (frozen in sniff, saturating at 2000 s). A line at every link change:

```
link lost: no reply 30.104 s, rssi -60, win 61 ok 0 bad 60 sil 1
link up: down 120.114 s, first reply 0.110 s, rssi -60, win 1 ok 1 bad 0 sil 0
```

`lost` is an unanswered check-in (the probe sniffs on its own; a SLEEP is none); the counts are
those since the last stats lines; `down` is measured on the RTC from the `link lost` line, `-` if no
loss was recorded since the last link (the first link since boot, a link after a SLEEP or after an
AWAKE that ended unlinked), `first reply` from boot or WAKE. In every build (field images too, without a
log) the station can ask for these counts over the radio: after an ACK with `LINK_R_RXQ` the next
HELLO or tailed heartbeat carries the 23-byte RX quality block, once per request
(docs/probe-link.md, "Link metrics").

They tell the causes of a deaf receiver apart: the station repeats its WAKE with gaps of
3.5 ms, so a window without a frame but with high readings means a station signal that arrives
and is not decoded (frequency offset, modem settings), low readings throughout mean that nothing
arrives (the station's transmitter, the antenna path), and a high lowest reading means a busy
channel. `rx_sync` above `rx_frm` with `rx_bad` growing means corrupted frames.

### Bench test variants

Three images for bench steps, never for the field, one test per image (`board.h` refuses the
combinations that cannot work):

- **`BOARD_TEST_RESETS=1`** proves that the journal survives a watchdog reset and a system
  reset, and that both are told apart. It cannot loop: a power-on with a cold journal only arms
  it (`test resets: armed ...`); each later boot that is not a power-on and finds a valid, armed
  journal performs the next test at 60 s (inside the debug window, radio off), after recording
  it: test 1 stops feeding the watchdog (`test 1: watchdog test, ...`; a reset within 4 s; if
  none comes in 10 s it says so and goes on), test 2 is a system reset with cause `test`. Each
  test counts and moves the state on before the reset, and only an arming resets the count, so
  there are at most 2 test resets per power cycle that lost SRAM, and a sequence is at most 4
  boots: power-on (arms), one RST (test 1), the watchdog reset (test 2), the system reset
  (`done (2 test resets since the power-on)`). An invalid journal disarms until the next
  power-on with a cold journal (the firmware cannot see a reflash); a valid journal at a power-on
  disarms. Both tests are skipped and disarmed while the JTAG power domain is on (a debugger
  session since the power-on: a system reset would stop in the boot ROM) or on a trial image.
  Procedure: flash, power cycle (arms, `jtag_pd=0`), one RST, then watch the 4 banners.
- **`BOARD_TEST_CLOCKP_DROP=1`** (with a window of at least 310 s, e.g.
  `BOARD_BOOT_AWAKE_MS=2147483u`) drops one ClockP compare event: at 300 s or later, the compare
  of a sleep chunk is moved behind the RTC (the signature of the hang: compare in the past, no
  event), logged as `clockp drop (test): ...`. The guard must rescue it within one period:
  exactly `rescue=1` in the stats, a `rescue` record about 1 s or less after the real tick, no
  reset (the watchdog would reset otherwise: the window is WFI). In standby the power policy
  reprograms the compare for its own wake-up, which would hide the drop, hence the window. It
  cannot loop either: only a power-on with a cold journal arms it, for that boot alone
  (`clockp drop: armed ...`), and the journal says `done` before the compare is moved, so the
  watchdog reset that follows a failed rescue, and every later boot, does not drop again
  (`clockp drop: done ...`) until a power cycle that loses SRAM: at most one drop, and at most
  one watchdog reset, per power cycle. A valid journal at a power-on, a lost journal, or the
  JTAG power domain on (at the start or before the drop) disarm it. Procedure: flash, power
  cycle (arms, `jtag_pd=0`), watch the drop and the rescue at 300 s, run 10 min.
- **`BOARD_TEST_RESET_REASON=1`** (only with the DC/DC dry run, `BOARD_DCDC_RUNTIME=1`, and the
  log) shows the DC/DC gate the reset sources the bench cannot make: a power-on with a cold
  journal arms it (`dcdc test: armed ...`, the gate allows), and each of the next 4 boots that
  is not a power-on and finds a valid, armed journal uses the reset source 2, 3, 4 and 5 (VDDS,
  VDD, VDDR, clock loss) instead of the real one (`dcdc test: reset src 3 VDD loss injected
  (real src 1), 2 of 4`). The injected source feeds the gate (refused with that reason, written
  into the failure record), the banner (`reset: VDD loss (injected)`) and the HELLO, so the
  station shows it as `reset=N`; the `reset: src=` line and the journal keep the raw registers.
  After the fourth, `dcdc test: done ...`, and the next boot is refused by the failure record of
  boot 5 (clock loss): the record holds. A valid journal at a power-on or a lost journal
  disarms. It never resets by itself: procedure: flash, power cycle, 5 pin resets, power cycle
  (allowed again). The injected resets look real on the station: note them in the bench log.

## Factory HEX

`make factory` builds `probe_factory.hex` with
`mkimage.py factory --boot bootloader.hex --image probe_a.img`. It checks the result with
`mkimage.py verify`, passing the CCFG settings of the build options (`--sclk-lf`, `--dcdc`).
The file contains:

- the bootloader at 0x0000;
- the CCFG at 0x1FFA8;
- image A at 0x2000, with its state words preset: `seq` = 1 and `confirmed` = 0 (0 means
  set). All other state words are erased, so the bootloader boots it as a normal confirmed
  image.

Slot B and the NV sector are left out (erased).

`verify` also decodes the CCFG and rejects a factory file that:

- would brick or lock the chip: image-valid not 0, debug access off, chip erase disabled;
- enables the ROM bootloader or its backdoor;
- has a SCLK_LF source other than XOSC_LF or RCOSC_LF, or (with `--sclk-lf` / `--dcdc`)
  differs from the build options;
- has data where it should not.

To inspect any file:

```sh
python3 tools/mkimage.py info  ../../build/probe_cc1310/release/probe_factory.hex
python3 tools/mkimage.py verify --sclk-lf RCOSC_LF --dcdc off ../../build/probe_cc1310/release/probe_factory.hex
```

## Making an update bundle

1. Bump the number in `VERSION`. The probe accepts an offer only for a version that differs
   from the one it runs, and the station offers only to probes whose version differs from
   the bundle's or is not known yet (no HELLO since the station started; a probe on the
   same version refuses with OTA_RESULT SAME).
2. Run `make CC13X0_SDK=<sdk> bundle` with the CCFG options of the factory image (see "Build
   options"). This builds both slot images from the same sources and writes
   `probe_bundle.bin`, a 64-byte bundle header followed by image A and image B. It then runs
   `mkimage.py verify` on it and checks the front end in the application.
3. Upload `probe_bundle.bin` on the station's service page, then arm the update with
   `probe update` (UART) or on the service page. The page runs after the station's power-up
   until the probe is heard, and in service mode: hold the probe contact closed for 1 minute
   ([docs/wifi-update.md](../../docs/wifi-update.md#cc1310-station-service-mode)). The station
   sends the probe the image for its **inactive** slot.
4. After the transfer, the probe reboots into the new image as a trial. The new image
   confirms itself on the first station reply addressed to the probe (ACK, SLEEP or an OTA
   frame; with `BOARD_TRIAL_CONFIRM_S=0`, the default, see the variants below). A WAKE does not count: the station sends WAKE blind, so an image whose
   transmissions the station cannot hear must not confirm itself. If it is still
   unconfirmed 120 s after boot, it resets; if it hangs, the watchdog resets it after 4 s.
   After three failed trials, the bootloader marks it rejected and the previous image runs
   again. See "OTA" in [docs/probe-link.md](../../docs/probe-link.md).

Two trial variants for the bench (`BOARD_TRIAL_CONFIRM_S`, see "Build options"; the bootloader
is the same):

- **Deferred confirmation, `T`.** Station replies during the first T s link the trial image and
  keep it awake but do not confirm it (no flash write; TRIAL stays in every frame); the first
  reply from T s confirms it (`trial: confirmed at <s> s`). Without one by T + 120 s it resets
  (`trial-expiry`). With the station gone from 60 s after the trial boot, the trial cap returns
  the previous image after 3 x (T + 120) s.
- **Never confirmed, `NEVER` with `BOARD_TRIAL_EXPIRE_S=E`.** The image never confirms and never
  writes flash; it resets at E s (`trial-end`), so after 3 x E s the bootloader's cap of 3 trial
  boots rejects it and the previous image runs again: the rollback proof. The station then
  reports the update failed ("old version"), the expected result.
- In both a closed contact delays the reset after the expiry at most 60 s, then the reset cuts
  it (`trial-cut`): a broken NC wire reads as a permanent touch and must not keep an unconfirmed
  image running. Worst case per trial about T + 180 s or E + 60 s. (With 0 the wait has no
  limit, as before.)
- The station: after the update it waits in OTA_VERIFY while the probe flags TRIAL, with READY
  low, for T s (deferred) or until the rollback (never). `probe update off` ends that wait and
  restores READY; a later reply still confirms a deferred image. The station sends no directive
  to a TRIAL frame, so `probe awake`, `probe reset`, remote parameters and simulator control are
  not available during such a trial; the probe also answers CONFIG, DEFAULTS, SIM and an
  OTA_OFFER with BUSY on a trial, so a manual rollback by OTA waits for the expiry.
- Bench: after every DSLite session power-cycle the probe (or give it the pin reset the bench
  tools end their sessions with) and arm such an update only when the latest banner shows
  `jtag_pd=0` (see "Bench caution" in "After programming"): its planned resets are system
  resets, and the trial image's boot line warns when the domain is on.

The application may erase and program only the inactive slot. In its own header, it may
write only the state words. The bootloader, CCFG and running image cannot be overwritten
over the air. A bundle that changes the RF front end needs a link to arrive, so change the
front end with the probe close to the station. If a trial image cannot be heard, the trial
rolls it back.

## Tests and checks

- **Image tool tests.** `tests/verify_mkimage.py` builds `tests/probe_bundle_wasm.cpp` (the C
  header validators and `pimg_select_boot` from `ProbeImageFormat.h`) to WebAssembly with
  `zig`. It cross-checks `mkimage.py` against it: constants, CRCs, header fields, bundle
  parsing and corruptions, the factory HEX and refusals, and 3000 random boot-selection
  cases. It also covers the CCFG requirements of `verify` (`--sclk-lf`, `--dcdc`: on, off,
  recharge only) and `dump` on synthetic read-outs (raw flash, HEX, RAM): a locked debug
  port, chip erase disabled, the RF setup fields, and no false hits in random data. It needs
  Python 3 with `wasmtime` and `zig`, as for `scripts/test.py`.
- **Platform tests on a host model.** The same script compiles `app/main.c`,
  `bootloader/boot.c`, `bootloader/ccfg.c`, `board/board.c`, the fault handler of
  `linker/startup_gcc.c` and `common/probe_core.c` to WebAssembly against a model of the
  CC13x0 SDK drivers ([check/host](check/host)) and runs them:
  - board defaults: E70 pins, RCOSC_LF with calibration, DC/DC off, front end 0/1, and the
    CCFG values `ccfg.c` sets for them (also for `BOARD_LF_RCOSC=0 BOARD_DCDC=1`);
  - IO parking: by the bootloader (pad sleep and IO latch released before the SOS, as after a
    wake-up from shutdown) and by the
    application's `PIN_init` table, still parked after 10 minutes;
  - an LF clock off by up to ±2000 ppm;
  - watchdog start, feeding and reset timing (not counting in standby);
  - the fault handler (reset, or with `BOARD_FAULT_HALT` a halt that keeps a running
    watchdog fed);
  - the bootloader's trial boot with the watchdog, and its shutdown sequence without an
    image;
  - contact edge times from the RTC capture register, the first and last edge of a bouncing
    closure, a closed contact reported as an edge when the input is armed (flagged `edge_at_arm`:
    the core then sends `age_us` 0xFFFF, the closure time being unknown);
  - the battery reading under TX load;
  - the debug UART pin idling high;
  - the journal: its states across modelled resets (SRAM handed to the next boot or not, any
    reset source), the boot count, a corrupt CRC, another layout, the raw reset registers, the
    planned causes (station RESET, trial expiry, OTA, a reboot without a reason, init failure)
    and the hints, the DC/DC bits cleared at the start;
  - the stats lines (every minute, at most 62 characters also after 46 days with large totals,
    counts per interval against the model, the per-minute extremes restarting), the 100 ms slots
    unmoved by them, a touch during their printing held up by at most one line, more recorded
    lines than a sleep can print left for the next sleeps, and the field build writing the
    journal without a log;
  - the post-mortem ring (one record per model standby, a hang in standby left open and printed
    at the next boot, every record kind printed, a corrupt record skipped);
  - the ClockP guard (period, routing, no call during start-up with a stale event or the JTAG
    event pending, a lost tick rescued within one period with the event flags taken before the
    clear, a tick 1.5 ms in service counted as due, 5 ms as a rescue) and both bench test
    variants (the 4-boot test reset sequence, 300 random reset sequences with at most 2 test
    resets per arming, skips with the JTAG domain on or a trial image; the ClockP drop rescued
    once, armed only by a cold power-on, never repeated after the watchdog reset of a failed
    rescue);
  - version 11 equivalence: the golden digests of seven scenarios (every TX and RX window, the
    halt, standby and idle time, watchdog feeds, the constraints and their event log, the
    statistics, the UART log and the journal) recorded from the version 11 firmware, which the
    builds with `BOARD_POWER_MODE=2`, `BOARD_TRIAL_CONFIRM_S=0` and `BOARD_BOOT_HELLO_S=0` must
    reproduce;
  - power modes 0 and 1 (constraints held for 50 min or idle only after the window, no standby,
    sleeps fed in 1 s chunks: the longest watchdog-counted time without a feed about 1 s, the
    JTAG domain left on, an AWAKE, no window), the uncapped window (2400 s);
  - deferred and never-confirm trials (boot lines, the confirmation at T, the planned resets and
    their journal causes, a closure cut 60 s after the expiry) and the bootloader's trial cap end
    to end (bootloader and application in turn, back to the confirmed image after 3 trials);
  - the boot HELLO phase of the default build (HELLO timing, its lines, WFI then standby between
    the HELLOs, linking, a closure in it, a station's SLEEP ending it) and with the bench option
    sets (power mode 0 and 1: every sleep of the phase chunked and fed, also after the window;
    120 s: the phase ending with the window).

  These tests check the platform logic against the model, not the TI drivers or the chip.
- **Core and co-simulation tests.** `tests/verify_probe_core.py` runs `common/probe_core.c` on a
  simulated platform (also the deferred and never-confirm trials, the bounded closure wait, the
  trial cap and the boot HELLO phase) and `tests/verify_link_sim.py` runs it against the real
  station logic (also an update with a deferred or never-confirm image, `probe update off`, the
  rollback with the station gone, the rollbacks of broken and never-confirm images with the boot
  HELLO phase in every trial, and a station powered up during or after the boot HELLO phase).
- **`make check`.** This is the SDK-less compile, link and image check. It also checks the
  CCFG settings of the build options, an `LF_RCOSC=0 DCDC=1` CCFG variant, the RF front
  end found in the application binary, the test variants, the power modes, the trial and boot
  HELLO options with their limits (and the option combinations that must
  not compile), and that the journal's SRAM is clear of the bootloader and of the application's
  `.bss` and stack. See [check/README.md](check/README.md) for what it proves and what it does not.

## History

Radio board P1 used a Silicontra CC1310-TC-005 module (14 × 20 mm, with a 32.768 kHz crystal
and a u.FL connector), with CONTACT on DIO8, the LED on DIO9 and the debug UART TX on DIO2.
P2 replaced it with the smaller Ebyte E70-433MT14S (10 × 10 mm, no LF crystal). The pin map,
the default LF clock (RCOSC_LF instead of the crystal), the DC/DC option and the front-end
options changed with it. The link protocol and the image format did not change, so a
station talks to and updates probes of both boards. The image header has no board field,
however: a P1 image runs on a P2 board (and the reverse) with the wrong pins and LF clock
set-up, and it may still link and confirm itself. Never program or send an image built for
one board to the other. P3 (a round 49 mm board with the cell on the board, two DF13 probe
connectors and an SMD MCX jack) keeps the P2 module and pin map, so P2 and P3 run the same images.
Protocol 3 (the 5-frame TRIGGERED burst instead of 1 s of back-to-back frames plus 9 s of
repeats, `age_us` in RELEASED, `age_us` 0xFFFF for a contact found closed at arming) came with
the P3 tantalum capacitor C4: a P2 board has no such capacitor and runs these images too, but its
cell then has to supply each frame on its own (only C1, about 45 uF at 3 V).
Version 16 (protocol 5) added the link metrics: the RX quality counts in every build and the block
the station asks for, the RX quality stats lines, the link lines, the dump locator and the sniff
RSSI fix (about +2.8 KiB of flash, +0.2 KiB of RAM against version 15).
Version 17 added the DC/DC controller (`BOARD_DCDC_RUNTIME`, default off: the default builds behave
exactly as version 16, apart from the post-mortem decoding ring kind 8, about +0.5 KiB with the
log; kept in every image with the log so that the base image reflashed after a DC/DC failure
decodes the failed image's records in its post-mortem). With the controller: about +4.5 KiB (dry
run) / +4.8 KiB (real) of flash with the log, most of it log text, +2.1 KiB without it; about
+0.15 KiB of RAM. The largest bench image, the rig build with the real controller
(`BOARD_CONTACT_SIM=1 BOARD_DCDC_RUNTIME=2`), has a body of 53464 bytes: 3624 bytes (6.3 %) left of
the 57088 a slot holds, so a later addition to that image has to watch the size report. The journal
layout, the image format, the bootloader and the CCFG did not change.
Version 18 (protocol 6) added the station-commanded DC/DC (`BOARD_DCDC_REMOTE`, default 0, see
"Station-commanded"): the DCDC directive, the DC/DC block and the result REFUSED. The default build
runs no controller and answers a DCDC directive UNSUPPORTED/BUILD; the core's directive handling and
the block decoding cost it 724 bytes of flash (body 47580 bytes against 46856). The remote controller
costs about 3.4 KiB over the F8 controller with the log (real: body 55988 bytes, 1100 bytes or 1.9 %
left of a slot; dry run 55696) and about 3.6 KiB over the default without it (`BOARD_BRINGUP=0`: 39864
bytes against 36160). The rig build with the remote controller (`BOARD_CONTACT_SIM=1
BOARD_DCDC_REMOTE=1`, either runtime) does not fit a slot with the receiver diagnostics (556 bytes over
with the real controller, 268 with the dry run); built with `BOARD_RX_DIAG=0` it does (54616 bytes, real).
The F8 builds (`REMOTE=0`) behave as in version 17. The journal layout (one reserved bit now used),
the image format, the bootloader and the CCFG did not change.
