# `make check`: build check without the CC13x0 SDK

`make check` compiles and links the probe firmware without the TI SimpleLink CC13x0 SDK,
then builds and verifies the images. It catches compile errors, link errors, layout
errors and image-tool errors. It is **not** a release build. Its images are not meant to
be flashed: the application is linked against empty driver stubs and does nothing useful.

```sh
make check CC13X2_TI=<hal_ti>/simplelink/source/ti      # in firmware/probe_cc1310
make check CC13X2_TI=... ARM_PREFIX=<toolchain>/bin/arm-none-eabi- PYTHON=python3
```

Requirements:

- the Arm GNU toolchain (`arm-none-eabi-gcc` with newlib-nano);
- Python 3 (standard library only);
- the TI SimpleLink **CC13x2/CC26x2** sources, for example from Zephyr's `hal_ti` module
  (`git clone https://github.com/zephyrproject-rtos/hal_ti`, then
  `CC13X2_TI=<hal_ti>/simplelink/source/ti`).

The check was run with the `hal_ti` revision used by Zephyr 3.1 and with GCC 14.2.

Outputs go to `build/probe_cc1310/check/`, which Git ignores.

## What it does

1. **Header shim.** It symlinks `ti/devices/cc13x0` in the build directory to the CC13x2
   `devices/cc13x2_cc26x2` tree. `DeviceFamily_constructPath(...)` and the `-DDeviceFamily_CC13X0`
   includes then resolve to CC13x2 headers.
2. **Compile.** Every platform source is compiled with the release compiler flags plus
   `-Werror`:
   - `app/main.c`, `app/smartrf_settings.c`, `board/board.c`;
   - `bootloader/boot.c`, `bootloader/ccfg.c`;
   - `linker/startup_gcc.c`, in both its application and bootloader variants;
   - `common/probe_core.c`.

   The include path is the CC13x2 headers (driverlib, RF driver, Power, DPL) plus the
   stub headers in `check/include/`. These stand in for headers that exist only in the
   CC13x0 SDK:
   - `ti/drivers/PIN.h`, `ti/drivers/pin/PINCC26XX.h`;
   - `ti/drivers/rf/RFCC26XX.h`;
   - `NoRTOS.h`, `ti/drivers/dpl/ClockP.h`;
   - the CC13x0 GenFSK RF patch headers;
   - the CC13x0 driverlib's `aon_wuc.h` and `aux_wuc.h` (AON and AUX wake-up controllers),
     used by the bootloader's shutdown sequence. The CC13x2 has no such modules; the stubs
     declare the CC13x0 names with empty bodies;
   - the CC13x0 register headers `inc/hw_aon_sysctl.h` (PWRCTL, RESETCTL) and `inc/hw_aon_wuc.h`
     (CTL1, RECHARGESTAT), read by the application's journal; the CC13x2 has AON_PMCTL instead.

   `check_compat.h` is force-included and defines the few CC13x0 names the CC13x2 headers
   lack, such as `RF_MODE_PROPRIETARY_SUB_1`, `PRCMMcuPowerOff()`,
   `AON_EVENT_O_AUXWUSEL`, `AON_SYSCTL_BASE`, `AON_WUC_BASE` and `PRCM_O_WARMRESET`.
3. **Variants** (`check-variants`). The `#if` branches the default build skips are
   compiled, most with `-fsyntax-only`:
   - `BOARD_DEBUG_UART=1`, `BOARD_EDGE_RTC_CAPTURE=0`, `BOARD_FAULT_HALT=1` (`app/main.c`,
     `board/board.c`, `linker/startup_gcc.c` in its application and bootloader variants);
   - `BOARD_BRINGUP=0` (also with `BOARD_BOOT_AWAKE_MS=0`), `BOARD_CONTACT_SIM=1`,
     `BOARD_JTAG_PD_OFF=0`;
   - the bench test variants `BOARD_TEST_RESETS=1` and `BOARD_TEST_CLOCKP_DROP=1` (with
     `BOARD_BOOT_AWAKE_MS=2147483u`); these must fail to compile: `BOARD_TEST_RESETS` without the
     event log (`BOARD_BRINGUP=0`) or with a window under 70 s, `BOARD_TEST_CLOCKP_DROP` with the
     default 120 s window, and both together;
   - the debug window past the old 32-bit cap (`BOARD_BOOT_AWAKE_MS=2147484u` and
     `=4294967295u`; `4294967296` must fail);
   - `BOARD_POWER_MODE=0` and `=1`, each also without a window (`BOARD_BOOT_AWAKE_MS=0`) and with
     `BOARD_BRINGUP=0`; `=3` must fail;
   - `BOARD_TRIAL_CONFIRM_S=300`, `=1800`, `=2020` (also with `BOARD_BRINGUP=0`) and `=NEVER`
     with `BOARD_TRIAL_EXPIRE_S=600` or `=2140` (also with `BOARD_BRINGUP=0`); these must fail:
     `=2021`, `NEVER` without `BOARD_TRIAL_EXPIRE_S` or with `=0` or `=2141`,
     `BOARD_TRIAL_EXPIRE_S` without `NEVER`, and a misspelt `NEVR` (with and without
     `BOARD_TRIAL_EXPIRE_S`);
   - `BOARD_BOOT_HELLO_S=0`, `=120` (also with `BOARD_BRINGUP=0`) and `=2000`; `=2001` must fail;
   - `BOARD_RX_DIAG=0` compiled to an object (so an unused function fails), and
     `BOARD_RX_DIAG=1` with `BOARD_BRINGUP=0` (no log) must fail;
   - the bench option sets of the plan: power mode 0 with the boot HELLO phase of 130 s, power
     mode 1 with it and the contact simulator, power mode 0 with a never-confirm trial;
   - `BOARD_TX_POWER_DBM=14` and `=0`;
   - `BOARD_RF_FRONTEND_MODE=1 BOARD_RF_BIAS_MODE=0`: `app/smartrf_settings.c` is compiled
     to an object, and `mkimage.py dump --rf-frontend 1 --rf-bias 0` must find the setup
     command with these values in its data section. `BOARD_RF_FRONTEND_MODE=3` must fail to
     compile;
   - `BOARD_LF_RCOSC=0 BOARD_DCDC=1 BOOT_WRITE_PROTECT=0`: `bootloader/ccfg.c` is compiled
     to an object, and `mkimage.py dump --sclk-lf XOSC_LF --dcdc on` must decode these
     values from its `.ccfg` section, so TI's `ccfg.c` really applied the `SET_CCFG_` names.
     `board/board.c` is compiled with the same options.
4. **Link.**
   - The bootloader is linked against a driverlib archive built from the CC13x2 driverlib
     sources.
   - Each application slot is linked against that archive plus `check/sdk_stubs.c`: empty
     PIN, Power, ClockP, HwiP, RF and NoRTOS functions, and empty RF patches.
   - The real linker scripts are used, so their assertions run: SRAM fit, vector table at
     slot + 0x100, image fits the slot, CCFG exactly 88 bytes at 0x1FFA8, the journal (`.noinit`)
     at 0x20003000, at most 2 KiB, clear of `.bss` and of the stack.
5. **Images.** `tools/mkimage.py` builds `probe_a.img`, `probe_b.img`, `probe_bundle.bin`
   and `probe_factory.hex` from the linked files. `mkimage.py verify` then checks:
   - header fields and CRCs, link address and vector table of each image;
   - the bundle layout;
   - the factory HEX: bootloader vectors, nothing past 0x2000 except slot A, CCFG present.
     It decodes the CCFG and checks: image valid, ROM bootloader and backdoor off, CPU DAP
     enabled, chip erase allowed, sectors 2 to 30 writable. It also checks that SCLK_LF and
     DC/DC match the build options (`--sclk-lf`, `--dcdc`, read from `board/board.h` with
     the preprocessor): with the defaults, RCOSC_LF and DC/DC off. Slot A state is seq 1
     and confirmed. Slot B and the NV sector are empty. Boot selection gives NORMAL slot A.
   - `mkimage.py dump --rf-frontend --rf-bias` on `app_a.bin`: the application contains a
     `CMD_PROP_RADIO_DIV_SETUP` with the configured front end (and 433.92 MHz, 50 kbps,
     25 kHz deviation in the printout).
6. **Sizes.** `check/size_report.py` prints flash and SRAM use against the limits and fails
   if an image does not fit. Given the bootloader and an application ELF, it also checks from
   their symbols that the application's journal (`__noinit_start__`..`__noinit_end__`) overlaps
   neither the bootloader's static RAM (`.data`/`.bss`, empty) nor its stack window, nor the
   application's `.bss` or stack, and prints the ranges (also in `make sizes`, part of the
   release build).

## What it proves

- The platform code and `probe_core.c` compile without warnings. The platform code uses
  the `ti/drivers` RF, Power, DPL and driverlib APIs in the form the CC13x2 headers declare
  them. For the calls below, those APIs are expected to have the same signatures in the
  CC13x0 SDK (from its documentation, not checked against an SDK copy): `RF_open`,
  `RF_postCmd`, `RF_flushCmd`, `RF_yield`, the `rfc_CMD_PROP_*` structures, `Power_*`,
  `HwiP_*`, `AONRTC*`, `AONBatMon*`, `FlashProgram`, `FlashSectorErase`, `VIMS*`,
  `Watchdog*`, `PRCM*` (except `PRCMMcuPowerOff`), `SysCtrlSystemReset`,
  `SysCtrlResetSourceGet` and `SysCtrlAonSync`.
- **Not every CC13x2 driverlib function exists on the CC13x0.** `SysCtrlShutdown()` is a
  CC13x2-only function (it writes the CC13x2 AON_PMCTL module); the bootloader therefore
  uses the CC13x0 sequence of the SDK's `PowerCC26XX` `Power_shutdown()` instead, which
  `make check` compiles only against the `aon_wuc.h`/`aux_wuc.h` stubs. Their names are
  from memory of the CC13x0 driverlib and are marked `VERIFY (CC13x0 SDK)`. The host model
  used by the platform tests (`host/`) has no `SysCtrlShutdown()`, so a call to it fails
  those tests.
- The linker scripts produce the layout in `ProbeImageFormat.h`:
  - bootloader in 0x0000–0x1FFF and CCFG at 0x1FFA8;
  - application vector tables at 0x2100 and 0x10100, 256-byte aligned;
  - the RAM vector table at the start of SRAM, 256-byte aligned;
  - stacks at the top of SRAM.
- The image tools accept real linker output, and the factory HEX passes the CCFG and
  layout checks.
- TI's `startup_files/ccfg.c` (CC13x2 version) turns the `SET_CCFG_` settings of
  `bootloader/ccfg.c` into the expected CCFG words for both values of `BOARD_LF_RCOSC` and
  `BOARD_DCDC`. Whether the CC13x0 SDK's `ccfg.c` uses the same names is checked only by the
  release build's `make factory`, which runs the same decode.
- Quirk of the check build: the CC13x2 `ccfg.c` calls the last TAP field `AON_TAP` and
  ignores `SET_CCFG_CCFG_TAP_DAP_1_WUC_TAP_ENABLE` (the CC13x0 name), so the check build's
  CCFG has that test TAP off. It does not matter for programming (the CPU DAP is on), and
  the CC13x0 build is expected to apply it.
- The bootloader, with the full CC13x2 `SetupTrimDevice` and driverlib, uses about 2.5 KiB
  of its 8 KiB.

## What it does not prove

- **Nothing was run.** There is no simulation of the CC1310, the RF core or the drivers.
- **CC13x0 differences are not covered.** The CC13x2 driverlib is not the CC13x0 one. The
  check build is compiled for the CC13x2 `DeviceFamily`, so several things can still fail
  in a real build:
  - register names or fields that exist on only one family;
  - `SetupTrimDevice` behaviour;
  - ROM function tables;
  - `RFCC26XX_HWAttrsV2` field names;
  - the CC13x0 `rf_prop_cmd.h` structure layout. The CC13x0 command structures are a
    subset of the CC13x2 ones, so a field this code uses could be missing on CC13x0.

  The first build against the CC13x0 SDK can still fail on these.
- **The PIN driver API is not checked against the SDK.** The PIN, PINCC26XX, NoRTOS and
  ClockP headers in `check/include/` were written from the CC13x0 SDK documentation, not
  copied from it. A wrong prototype in a stub would compile here and fail in the SDK build.
- **Application sizes are too small.** The TI RF, PIN, Power and NoRTOS libraries are stubs,
  so their code (an estimated 15–20 KiB) is missing. The check reports about 8 KiB per
  slot out of 55.75 KiB. The real size is known only after a CC13x0 SDK build.
- **SDK library names and RF patch packaging are unverified.** These are the `SDK_LIBS`
  and `DRIVERLIB` paths and the RF patch handling in the Makefile.
- **RF settings, timing, power consumption, flash programming from the application and
  the bootloader hand-off are not tested.** They need hardware.

## Files

| File | Purpose |
|---|---|
| `include/` | Stub headers for the CC13x0-only SDK headers (marked CHECK BUILD ONLY) |
| `include/check_compat.h` | CC13x0 names missing from the CC13x2 headers, force-included |
| `sdk_stubs.c` | Empty link stubs for the TI driver libraries and RF patches |
| `size_report.py` | Flash and SRAM report for the ELF files (also used by `make sizes`) |
| `host/` | Host model of the CC13x0 SDK for the platform tests (marked HOST TEST ONLY, see below) |

## Host model for the platform tests (`host/`)

`tests/verify_mkimage.py` (run by `scripts/test.py`) compiles `app/main.c`,
`bootloader/boot.c`, `bootloader/ccfg.c`, `board/board.c` and `common/probe_core.c` with Zig's Clang to
WebAssembly, against a model of the SDK instead of the SDK, and runs them with `wasmtime`.
No ARM toolchain and no TI sources are needed.

| File | Purpose |
|---|---|
| `host/host_sdk.h` | The driverlib, RF, Power and DPL names the firmware uses (CC13x0 names, model values) |
| `host/include/` | Redirects `DeviceFamily_constructPath(...)` and `ti/drivers/...` includes to `host_sdk.h` |
| `host/host_model.c` | Behaviour: time, interrupt mask, watchdog, AON RTC with channel 1 capture and channel 2 (guard model), BATMON, flash (the low 128 KiB of the wasm memory), pins, UART, ClockP, power notifications, HwiP interrupts, radio |
| `host/host_app.c`, `host/host_boot.c` | Include `app/main.c` / `bootloader/boot.c` and export entry points for the test (`host_app.c` also the journal's address and size, the firmware's statistics, preloaded stats totals and RX quality values, the core's RX quality counts and the event's receiver counts, a burst of recorded log lines and the core's reboot with a given reason) |
| `host/host_ccfg.c` | Includes `bootloader/ccfg.c` (TI's `ccfg.c` resolves to the model header) and exports the `SET_CCFG_` settings, the board options and pin masks of `board/board.h`, and the power driver configuration of `board/board.c` |
| `host/host_fault.c` | Includes `linker/startup_gcc.c` (application variant) so the test can run the fault handler |

The PIN, PINCC26XX, ClockP and NoRTOS headers come from `include/`, shared with `make
check`. The model advances time only when the firmware waits (RTC reads, `CPUdelay`,
flash operations, `Power_idleFunc`); `Power_idleFunc` chooses standby when the radio is
powered down and no `DISALLOW_STANDBY` constraint is held (power constraints are counted per
id and cleared by `Power_init`), and the watchdog counts everywhere except in standby. With
nothing left to wake it, a standby hangs (the ClockP hang) while WFI or TI's idle mode ends in
the watchdog reset. A reset, a watchdog
reset, the bootloader hand-off and deep sleep end the call with a wasm trap, after which
the test reads the model state.

Further model features:

- **Pins.** Each DIO has output enable and level, pull (none, up, down), input buffer, edge
  interrupt and mux. They are set by `PIN_init`/`PIN_setConfig` and by driverlib
  `IOCPortConfigureSet`. All are off after reset, like the IOC.
- **Pad latches.** Two latches hold the pads: I/O pad sleep (AON_SYSCTL SLEEPCTL), which
  shutdown sets and the boot ROM keeps after a wake-up from shutdown by an IO edge or a
  debugger, and the AON_IOC IO latch. `AONWUCShutDownEnable` closes both;
  `PIN_init` opens both, `PowerCtrlPadSleepDisable` only the pad sleep latch and
  `AONIOCFreezeDisable` only the AON_IOC latch. A test can start with either closed, as after such a wake-up; LED writes while one
  is closed are counted.
- **LF clock error.** `set_lf_ppm` makes the RTC, its capture and ClockP run fast or slow
  by that many ppm. The radio timer (RX windows) and air times stay exact.
- **Radio log.** Every TX (type, length byte, start, `age_us` of TRIGGERED) and RX window (start,
  length) is logged, and the status tail and the RX quality block (protocol 5) of the last HELLO /
  HEARTBEAT that carried one are kept. `queue_frame` puts any station frame (`frame_buf`) into the
  next RX window, `queue_wake` a WAKE. A radio start from power-down takes 1 ms plus the CMD_FS
  (`set_rf_powerup` changes it). `set_rssi_air` sets the channel level the RSSI reads give,
  `set_rssi_first` the first reading of each RX command (the receiver start; test instruments, no
  model time).
- **ClockP.** Several instances (the RTC guard timer, the contact simulator's player), told apart
  by their `ClockP_Struct`. ClockP programs the compare of its earliest timeout (CH0CMP) and
  keeps a mirror of it: a compare the firmware moves (`BOARD_TEST_CLOCKP_DROP`) or a match the
  test drops (`clockp_drop_next`, which also does not end a standby or set the channel 0 event
  flag) stalls ClockP until the RTC interrupt is posted
  (`HwiP_post(INT_AON_RTC_COMB)`), as on the chip. `ClockP_getTicksUntilInterrupt()` is 0 while the
  earliest timeout is overdue and not serviced; `clockp_service_latency` delays every timeout
  (the time from ClockP's RTC interrupt to its work in the NoRTOS SWI); no standby is chosen while
  a timeout is overdue, as in TI's policy.
- **Power notifications.** A standby calls the registered notifications (entry, exit) with
  interrupts masked, the exit after the event flag of the wake-up source is set (RTC channel 0
  for a ClockP timeout, 2 for the guard; a contact edge set channel 1 by its capture).
  `Power_getConstraintMask()` reports the constraints held.
- **Test instruments (no model time).** A constraint event log (`cons_log_n`, `cons_log`): every
  change of a constraint between not held and held, with its time, for the first 256 changes (the
  radio waits' `DISALLOW_IDLE` on top of a held one is no change). The watchdog's longest counted
  time without a feed (`wdt(12)`, restarted by `wdt_max_clear`). The JTAG power domain (`stat(39)`).
- **Interrupts and the guard model.** `HwiP_construct` (with `enableInt`), `HwiP_post`,
  `HwiP_clearInterrupt` and `HwiP_enableInterrupt` keep an enabled and a pending bit per
  interrupt. With `set_guard_model` on, RTC channel 2 produces events in continuous mode (the
  hardware adds the increment) and AON_PROG0 follows the source the AON event fabric selects
  (EVTOMCUSEL, reset default the JTAG event with a settable level), latched pending while that
  source is high; an interrupt that keeps re-entering stops the model (a storm).
- **UART.** A character takes 87 us during which due interrupts run, so a contact edge during a
  log line is seen before the next line.
- **Reset source and SRAM.** `SysCtrlResetSourceGet()` reads AON_SYSCTL RESETCTL, which the test
  sets for each boot; a reset that keeps SRAM is modelled by writing the journal bytes of the
  previous instance into the next one (`noinit_addr`, `noinit_size`).
- **Contact simulator.** `PIN_setOutputEnable` on the contact DIO is a touch (the simulator
  drives the pin through R1).

The tests prove the platform logic against this model:

- the E70 board defaults and the CCFG values `ccfg.c` sets for them;
- the parking of the unused DIOs by the bootloader and the application, and the release of
  both pad latches;
- the timing with an LF clock error;
- the watchdog configuration, its feeding and reset timing, including the debug window after
  start (both power constraints held, sleeps fed in 1 s chunks, released after 120 s in the
  default bring-up build, 30 s with `BOARD_BRINGUP=0`);
- version 11 equivalence: golden digests of seven scenarios recorded from the version 11
  firmware (every TX and RX window, halt, standby and idle time, watchdog feeds, constraints and
  their event log, statistics, UART log, journal), which the builds with power mode 2, the trial
  confirmed at the first reply and no boot HELLO phase must reproduce;
- power modes 0 and 1 (`BOARD_POWER_MODE`): the constraints held for good (or only standby),
  no standby and no TI idle (or TI idle only), the watchdog fed in 1 s chunks (the longest
  watchdog-counted time without a feed, `wdt(12)`), the JTAG domain left on, also without a
  window; the uncapped window (2400 s, past the old 2147.5 s cap);
- deferred and never-confirm trials (`BOARD_TRIAL_CONFIRM_S`, `BOARD_TRIAL_EXPIRE_S`): the boot
  and confirmation lines, the planned resets and their journal causes (trial-expiry, trial-end,
  trial-cut), and the bootloader's cap of 3 trial boots end to end (bootloader and application
  instances in turn, flash and journal kept);
- the boot HELLO phase (`BOARD_BOOT_HELLO_S`, the default build): the HELLO timing, its log
  lines, WFI in the window and standby between the HELLOs after it, linking, a closure in it, a
  station's SLEEP ending it; and with the plan's bench option sets: power modes 0 and 1 (every
  sleep of the phase chunked to 1 s and fed, also after the window; the constraints and ring
  `pwr` bits per mode) and 120 s (the phase ending with the window);
- the station's stay-awake directive (both constraints held past the window until it ends,
  released once, also with `BOARD_BOOT_AWAKE_MS=0`) and the SIM directive with
  `BOARD_CONTACT_SIM=1` (stop, select, resume, unknown scenario);
- the bring-up event log (boot banner, debug window, mode and link changes, sleeps and
  wake-ups, one timestamped line per event, recorded and printed only at scheduled sleeps);
- the link metrics of version 16: the receiver counts in the core's events, the RX quality stats
  lines and their widths, the `link lost` / `link up` lines, the single-bit locator on the `rx bad:`
  dumps, the sniff RSSI without the receiver start, and the RX quality block in the field build;
- the fault handler (reset, or the `BOARD_FAULT_HALT` loop that keeps a running watchdog
  fed);
- the bootloader's trial boot and shutdown calls;
- contact edge times;
- the battery reading under load;
- the debug UART pin;
- the journal, the reset diagnostics, the stats lines and the post-mortem ring, the ClockP guard
  and the bench test variants (`BOARD_TEST_RESETS`, `BOARD_TEST_CLOCKP_DROP`). They do not prove that the
model behaves like the CC13x0 or the TI drivers (for example the BATMON update rate, the
watchdog in standby, the RF driver's events, the PIN driver's interrupt timing, the IO
latch after a reset, RCOSC_LF's real drift): those need the SDK build and hardware.
