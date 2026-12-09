// Board definition for the CC1310 probe, radio boards P2 and P3: Ebyte E70-433MT14S module
// (CC1310F128RSM, 10 x 10 mm, 24 MHz crystal, no 32.768 kHz crystal, antenna on a pad), battery
// off the board (P2) or in a holder on the board (P3). Pin map, module notes and bring-up: firmware/probe_cc1310/README.md.
//
// Plain C, macros only. Included by the bootloader (driverlib only) and by the application (TI
// drivers); the driver configuration tables are in board.c and only built into the application.
#ifndef BOARD_H
#define BOARD_H

/* ---- Pins (CC1310 DIO numbers, IOID_n in driverlib) ------------------------------------
   E70-433MT14S pad and its factory-firmware name in brackets (Ebyte manual, section 3.4). */
#define BOARD_CONTACT_DIO      0u   /* pad 20 (M0): switch to GND via ESD + 1 kOhm, 1 nF at the DIO */
#define BOARD_LED_DIO          1u   /* pad 19 (M1): 330 Ohm to the LED, high = on */
#define BOARD_UART_TX_DIO      3u   /* pad 12 (TXD): debug UART TX, only with BOARD_UART_LOG */

/* The CC1310F128RSM has DIO0..DIO9. The board leaves every other DIO unconnected: DIO2 (pad 13,
   RXD), DIO4 (pad 11, AUX), DIO5 (pad 18, M2), DIO6 (pad 14, LNA_EN), DIO7 (pad 15, PA_EN),
   DIO8 (on no pad) and DIO9 (pad 17). What the module connects to them inside is not documented
   (the manual calls DIO6/DIO7 outputs for an external PA/LNA, "can be left floating"). These
   DIOs are parked: input buffer off, pull-down, output driver off, no edge detection or
   wake-up. Parked, a pin never drives (it cannot fight anything inside the module), it never
   floats (an internal gate on it sees a defined low level, the factory firmware's idle level
   for PA_EN/LNA_EN) and its input buffer cannot draw crossover current. Output low was
   rejected: it would short anything inside the module that drives the line high. The
   bootloader parks them first thing; the application's PIN_init table (board.c) keeps them
   parked, nothing reconfigures them later, and standby and shutdown keep (latch) the IO
   configuration. */
#define BOARD_DIO_COUNT        10u
#define BOARD_DIO_BIT(n)       (1u << (n))
#define BOARD_UNUSED_DIOS                                                                   \
  (((1u << BOARD_DIO_COUNT) - 1u) &                                                         \
   ~(BOARD_DIO_BIT(BOARD_CONTACT_DIO) | BOARD_DIO_BIT(BOARD_LED_DIO) | BOARD_DIO_BIT(BOARD_UART_TX_DIO)))
/* The application also parks the debug TX pin when the debug UART is off. */
#define BOARD_APP_PARKED_DIOS  (BOARD_UNUSED_DIOS | (BOARD_UART_LOG ? 0u : BOARD_DIO_BIT(BOARD_UART_TX_DIO)))

/* ---- Build options (override with -D on the make command line) ---------------------- */

/* Probe switch type. 1 = normally closed: the switch to GND opens when the stylus deflects,
   so a touch reads high. 0 = normally open: a touch closes it and reads low. While the input
   is armed (active mode) a closed switch draws the pull-up current; in sniff the input has a
   pull-down and draws nothing. Application only: an update bundle can change it. */
#ifndef BOARD_CONTACT_NC
#define BOARD_CONTACT_NC       1
#endif
#define BOARD_CONTACT_TOUCH_LEVEL (BOARD_CONTACT_NC ? 1u : 0u)  /* input level of a touch */

/* LF clock (SCLK_LF). 1 = the internal RC oscillator RCOSC_LF: the E70-433MT14S has no
   32.768 kHz crystal (the CC1310's X32K_Q1/X32K_Q2 pins are on module pads 10/9, unconnected
   on P2/P3). The CCFG selects the source (bootloader), and the power driver measures RCOSC_LF
   against the 24 MHz crystal each time the radio starts it and corrects the RTC rate. 0 = a
   32.768 kHz crystal on X32K_Q1/Q2, for a board that fits one. What the RC clock does to the
   probe's timing: README.md, "LF clock". A CCFG option: build bundles with the value of the
   factory image. */
#ifndef BOARD_LF_RCOSC
#define BOARD_LF_RCOSC         1
#endif

/* DC/DC converter (CCFG DCDC_ACTIVE / DCDC_RECHARGE). 1 = use it, in active mode and to
   recharge VDDR in standby; it needs the DC/DC inductor (DCDC_SW to VDDR) inside the module.
   0 = global LDO only, which works on any module. The E70 manual neither shows nor mentions
   the inductor, and its current figures (RX 9 mA, TX 32 mA at 14 dBm) are those of a CC1310
   running from its LDO, so the default is 0 (README.md, "DC/DC"). A CCFG option: build
   bundles with the value of the factory image. */
#ifndef BOARD_DCDC
#define BOARD_DCDC             0
#endif

/* DC/DC converter switched at runtime (README.md, "DC/DC on the fly"), application only. The CCFG
   keeps the global LDO (BOARD_DCDC=0) for every boot. 0 = no controller (PWRCTL is only cleared at
   the start; the journal's DC/DC words are passed on as found). 1 = dry run: gate, conditions,
   journal records, revert triggers, stats and log exactly as with 2, but no code that sets a PWRCTL
   bit is compiled. 2 = real: DCDC_ACTIVE (PWRCTL bit 2) only, never DCDC_EN (bit 0, recharge on the
   DC/DC). At most one attempt per boot (station-commanded: one per station request, see
   BOARD_DCDC_REMOTE), and only after a gate that refuses every boot that a DC/DC fault could have
   caused (default deny). The options below need BOARD_DCDC_RUNTIME 1 or 2:
   BOARD_DCDC_AT_S (30..86400, default 180) = the earliest enable, s of uptime, at a station reply;
   BOARD_DCDC_LEASE_S (0..65535, default 0) = back to the LDO after this many s on (0 = only on a
   trigger); BOARD_DCDC_KEEP_IN_SNIFF (0/1, default 0) = 1 stays on through sniff (0 = back to the
   LDO before the first sniff sleep); BOARD_TEST_RESET_REASON = 1: bench variant (dry run with the
   log only) that injects the reset sources 2..5 into the gate, see "Bench test variants". */
#if defined(BOARD_DCDC_RECHARGE) && BOARD_DCDC_RECHARGE
#error "BOARD_DCDC_RECHARGE: recharge on the DC/DC (PWRCTL bit 0) is not supported"
#endif
#ifndef BOARD_DCDC_RUNTIME
#define BOARD_DCDC_RUNTIME     0
#endif
#if BOARD_DCDC_RUNTIME < 0 || BOARD_DCDC_RUNTIME > 2
#error "BOARD_DCDC_RUNTIME: 0 (off), 1 (dry run) or 2 (real)"
#endif
#if BOARD_DCDC_RUNTIME && BOARD_DCDC
#error "BOARD_DCDC_RUNTIME needs BOARD_DCDC=0: never boot with the DC/DC on in the CCFG"
#endif
#if !BOARD_DCDC_RUNTIME && (defined(BOARD_DCDC_AT_S) || defined(BOARD_DCDC_LEASE_S) || defined(BOARD_DCDC_KEEP_IN_SNIFF))
#error "BOARD_DCDC_AT_S, BOARD_DCDC_LEASE_S, BOARD_DCDC_KEEP_IN_SNIFF: only with BOARD_DCDC_RUNTIME 1 or 2"
#endif
#if !BOARD_DCDC_RUNTIME && defined(BOARD_TEST_RESET_REASON) && BOARD_TEST_RESET_REASON
#error "BOARD_TEST_RESET_REASON: only with BOARD_DCDC_RUNTIME=1"
#endif
#ifndef BOARD_DCDC_AT_S
#define BOARD_DCDC_AT_S        180
#endif
#ifndef BOARD_DCDC_LEASE_S
#define BOARD_DCDC_LEASE_S     0
#endif
#ifndef BOARD_DCDC_KEEP_IN_SNIFF
#define BOARD_DCDC_KEEP_IN_SNIFF 0
#endif
#ifndef BOARD_TEST_RESET_REASON
#define BOARD_TEST_RESET_REASON 0
#endif
#if BOARD_DCDC_AT_S < 30 || BOARD_DCDC_AT_S > 86400
#error "BOARD_DCDC_AT_S: 30..86400 s"
#endif
#if BOARD_DCDC_LEASE_S < 0 || BOARD_DCDC_LEASE_S > 65535
#error "BOARD_DCDC_LEASE_S: 0 (none) or 1..65535 s"
#endif
#if BOARD_DCDC_KEEP_IN_SNIFF != 0 && BOARD_DCDC_KEEP_IN_SNIFF != 1
#error "BOARD_DCDC_KEEP_IN_SNIFF: 0 or 1"
#endif
#if BOARD_TEST_RESET_REASON != 0 && BOARD_TEST_RESET_REASON != 1
#error "BOARD_TEST_RESET_REASON: 0 or 1"
#endif
#if BOARD_TEST_RESET_REASON && BOARD_DCDC_RUNTIME != 1
#error "BOARD_TEST_RESET_REASON: only in a dry run (BOARD_DCDC_RUNTIME=1)"
#endif
/* BOARD_DCDC_REMOTE (needs BOARD_DCDC_RUNTIME 1 or 2): 1 = station-commanded DC/DC (README.md, "Station-
   commanded"). The controller never arms itself: the station's DCDC directive (protocol 6) asks, the probe
   accepts it only when the gate and the run-time conditions allow, and the station's DCDC off (or any
   trigger) reverts. Everything stays RAM only: a reset comes back on the LDO. In this mode:
     BOARD_DCDC_AT_S          the earliest enable, s of uptime;
     BOARD_DCDC_LEASE_S       an upper bound on the station's lease (0 = no bound);
     BOARD_DCDC_KEEP_IN_SNIFF the permission for the station's keep_in_sniff flag (0 = refused). */
#ifndef BOARD_DCDC_REMOTE
#define BOARD_DCDC_REMOTE      0
#endif
#if BOARD_DCDC_REMOTE != 0 && BOARD_DCDC_REMOTE != 1
#error "BOARD_DCDC_REMOTE: 0 or 1"
#endif
#if BOARD_DCDC_REMOTE && !BOARD_DCDC_RUNTIME
#error "BOARD_DCDC_REMOTE needs BOARD_DCDC_RUNTIME 1 (dry run) or 2 (real)"
#endif

/* RF front end, CMD_PROP_RADIO_DIV_SETUP config.frontEndMode / config.biasMode:
   frontEndMode 0 = differential, 1 = single-ended on RF_P, 2 = single-ended on RF_N;
   biasMode 0 = internal bias, 1 = external bias. The E70 manual does not say which network
   the module has. The default is TI's reference front end for the CC1310 (LaunchPad and
   SmartRF Studio default): differential, external bias. Find the right one on the bench
   (README.md, "RF bring-up"). Application only: an update bundle can change it. */
#ifndef BOARD_RF_FRONTEND_MODE
#define BOARD_RF_FRONTEND_MODE 0
#endif
#ifndef BOARD_RF_BIAS_MODE
#define BOARD_RF_BIAS_MODE     1
#endif

/* Probe TX power in dBm. Only the values with a PA table entry in smartrf_settings.c are
   accepted. 10 is the design value: the E70 is rated for 14 dBm, which needs the raised VDDR
   (CCFG) and draws about 32 mA (Ebyte) from the cell; 10 dBm is plenty for a probe a few
   metres from the station. */
#ifndef BOARD_TX_POWER_DBM
#define BOARD_TX_POWER_DBM     10
#endif

/* 1 = one log line per event/action on the debug UART (115200 8N1 on DIO3, module pad 12).
   Logging costs about 4 ms per line (41-50 characters at 115200 8N1), keeps the MCU awake
   meanwhile and changes the timing: use it on the bench only. */
#ifndef BOARD_DEBUG_UART
#define BOARD_DEBUG_UART       0
#endif
#define BOARD_DEBUG_UART_BAUD  115200u

/* 1 = bring-up mode, while new hardware is brought up: an event log ("dmesg") on the debug
   UART pin (boot banner, debug window, mode and link changes, long sleeps and wake-ups,
   radio errors, reboots; one timestamped line per event, not per step, so the link timing
   is kept) and a longer debug window after start (BOARD_BOOT_AWAKE_MS 120 s). The HELLO the
   probe sends right after every start (firmware version, reset reason, battery) is the
   sign of life on the air. Set to 0 once the hardware runs reliably. */
#ifndef BOARD_BRINGUP
#define BOARD_BRINGUP          1
#endif
/* The debug UART TX pin (DIO3) is used by the per-step log or the bring-up event log. */
#define BOARD_UART_LOG         (BOARD_DEBUG_UART || BOARD_BRINGUP)
/* Receiver diagnostics in the log (default: with the log). The RSSI of every RX-only window
   (sniff: the CPU polls it instead of sleeping in WFI for those 12 ms), one "sniff:" line per
   such window and four more stats lines (RX windows, frames, rejected entries, the radio's
   sync and length counts, sniff windows and RSSI, chip temperature). 0 = none of it: the log
   and the timing are those of version 12. Application only. */
#ifndef BOARD_RX_DIAG
#define BOARD_RX_DIAG          BOARD_UART_LOG
#endif
#if BOARD_RX_DIAG && !BOARD_UART_LOG
#error "BOARD_RX_DIAG needs the log (BOARD_BRINGUP=1 or BOARD_DEBUG_UART=1)"
#endif

/* 1 = contact simulator, bench only: the probe "touches" its own contact by driving DIO0 high
   (overriding the closed NC switch through R1) in a loop of scenarios (clean touches, bounce
   on make and break, glitches, fast repeats, random phase), each touch in the event log, so
   the station's counters can be checked against it with no wiring. Needs BOARD_CONTACT_NC=1
   and the event log (BOARD_UART_LOG). Never for the field. */
#ifndef BOARD_CONTACT_SIM
#define BOARD_CONTACT_SIM      0
#endif
#if BOARD_CONTACT_SIM && !(BOARD_CONTACT_NC && BOARD_UART_LOG)
#error "BOARD_CONTACT_SIM needs BOARD_CONTACT_NC=1 (a closed NC switch on J3) and the event log"
#endif

/* 1 = timestamp contact edges in hardware with AON RTC channel 1 in capture mode (event
   AON_EVENT_IO). Without it the edge time is read in the interrupt callback, which is late
   by the standby wake-up time (up to about 1 ms) when the edge wakes the MCU. */
#ifndef BOARD_EDGE_RTC_CAPTURE
#define BOARD_EDGE_RTC_CAPTURE 1
#endif

/* 1 = halt in the fault handlers (for a debugger): the CPU spins there with the fault state
   intact and keeps a running watchdog fed, so the chip is not reset (bench only: a faulted
   trial image then never rolls back). 0 = reset, so a field unit recovers and an
   unconfirmed image uses up one bootloader trial. */
#ifndef BOARD_FAULT_HALT
#define BOARD_FAULT_HALT       0
#endif
/* A fault while the DC/DC is on must reset (back to the LDO, the attempt left open for the next
   boot's gate); the halt would keep the chip on the converter until a debugger or a power cycle. */
#if BOARD_FAULT_HALT && BOARD_DCDC_RUNTIME == 2
#error "BOARD_FAULT_HALT: not with BOARD_DCDC_RUNTIME=2 (a fault while on must reset)"
#endif

/* Debug window after every start of the application: for this many milliseconds the chip
   sleeps only in WFI with the CPU power domain on (no standby and no TI idle mode, which both
   switch the CPU domain off), so a debugger can always connect then, without the RST line.
   With the CPU domain off every connect fails (DSLite "Error -242 ... router subpath could
   not be accessed"). WFI sleeps count for the watchdog, so the application sleeps in chunks
   of at most BOARD_BOOT_AWAKE_CHUNK_US during the window and feeds it between them. Cost:
   WFI instead of standby current (about 1-2 mA) for the window, once per start.
   0 = no window; at most 4294967295 ms (49.7 days): the window end is a 64-bit microsecond
   uptime built from the RTC seconds counter, so there is no other cap. */
#ifndef BOARD_BOOT_AWAKE_MS
#define BOARD_BOOT_AWAKE_MS    (BOARD_BRINGUP ? 120000u : 30000u)
#endif
#if BOARD_BOOT_AWAKE_MS > 4294967295
#error "BOARD_BOOT_AWAKE_MS: at most 4294967295 ms (the window end itself is 64-bit)"
#endif
/* Sleep chunk while standby is not allowed (window, AWAKE, power modes 0/1): well below the 4 s
   watchdog reset. */
#define BOARD_BOOT_AWAKE_CHUNK_US 1000000u
/* At the end of the debug window, request the JTAG power domain off (AONWUCJtagPowerOff):
   a debugger session leaves it on until a power-on reset, a pin reset does not clear it, and
   with it on standby is not the real one. It takes effect only with no debugger attached; a
   debugger that connects later powers it up again. 0 = leave it as it is (bench A/B tests).
   It happens only when standby becomes allowed, so never in power modes 0 and 1. */
#ifndef BOARD_JTAG_PD_OFF
#define BOARD_JTAG_PD_OFF      1
#endif

/* Power mode after the debug window (and after the station's AWAKE directive ends), application
   only. 0 = DISALLOW_STANDBY and DISALLOW_IDLE held for good: the chip sleeps only in WFI with
   the CPU domain on, a debugger can always connect without RST, the sleeps are chunked and the
   watchdog fed. 1 = DISALLOW_STANDBY held for good, DISALLOW_IDLE released: TI's idle mode (CPU
   domain off), never standby; chunked and fed as well. 2 = both released: standby (today's
   behaviour). Modes 0 and 1 are bench modes: never for the field (the cell). */
#ifndef BOARD_POWER_MODE
#define BOARD_POWER_MODE       2
#endif
#if BOARD_POWER_MODE < 0 || BOARD_POWER_MODE > 2
#error "BOARD_POWER_MODE: 0, 1 or 2"
#endif

/* Trial confirmation of an updated image, application only (README.md, "Making an update
   bundle"). 0 = at the first station reply, a trial still unconfirmed 120 s after the boot
   resets (today's behaviour). T (seconds, 1..2020) = deferred: only a station reply from T s
   after the boot confirms; still unconfirmed at T + 120 s, the image resets into the
   bootloader's choice. NEVER (with BOARD_TRIAL_EXPIRE_S = E, 1..2140 s) = never confirmed: a
   planned reset at E s, so the bootloader's cap of 3 trial boots returns to the confirmed
   image (rollback proofs). Both limits keep the expiry within the 2^31 us reach of a clock
   difference. With T or NEVER the reset after the expiry waits for a closed contact at most
   BOARD_TRIAL_HOLD_S (a broken NC wire reads as a permanent touch); with 0 it waits without
   limit, as before. */
#ifndef BOARD_TRIAL_CONFIRM_S
#define BOARD_TRIAL_CONFIRM_S  0
#endif
#define BOARD_TRIAL_IS_NEVER_NEVER 1
#define BOARD_TRIAL_PASTE2(a, b) a##b
#define BOARD_TRIAL_PASTE(a, b) BOARD_TRIAL_PASTE2(a, b)
#if BOARD_TRIAL_PASTE(BOARD_TRIAL_IS_NEVER_, BOARD_TRIAL_CONFIRM_S)
#define BOARD_TRIAL_NEVER      1
#define BOARD_TRIAL_DEFER_S    0
#else
#define BOARD_TRIAL_NEVER      0
/* A misspelt NEVER is an undeclared identifier where main.c uses this in C code. */
#define BOARD_TRIAL_DEFER_S    (BOARD_TRIAL_CONFIRM_S)
#endif
#ifdef BOARD_TRIAL_EXPIRE_S
#if !BOARD_TRIAL_NEVER
#error "BOARD_TRIAL_EXPIRE_S: only with BOARD_TRIAL_CONFIRM_S=NEVER"
#endif
#if BOARD_TRIAL_EXPIRE_S < 1 || BOARD_TRIAL_EXPIRE_S > 2140
#error "BOARD_TRIAL_EXPIRE_S: 1..2140 s, the 2^31 us reach of a clock difference"
#endif
#define BOARD_TRIAL_NEVER_S    (BOARD_TRIAL_EXPIRE_S)  /* the planned reset of a never-confirm trial */
#else
#if BOARD_TRIAL_NEVER
#error "BOARD_TRIAL_CONFIRM_S=NEVER needs BOARD_TRIAL_EXPIRE_S (the planned reset, s)"
#endif
#define BOARD_TRIAL_NEVER_S    0
#endif
#if BOARD_TRIAL_DEFER_S < 0 || BOARD_TRIAL_DEFER_S > 2020
#error "BOARD_TRIAL_CONFIRM_S: 0, 1..2020 s (T + 120 s within the 2^31 us reach of a clock difference) or NEVER"
#endif
#define BOARD_TRIAL_HOLD_S     60u  /* T and NEVER: the reset after the expiry waits this long at most for a closure */

/* Boot HELLO phase, application only: during the first BOARD_BOOT_HELLO_S seconds after the
   boot, while no station has replied, the probe sends a HELLO about every 1 s (+-100 ms) with
   its reply window after the first-link time (3 s, a HELLO every 100 ms, unchanged), so a
   station that comes up later finds it within about a second instead of a sniff period; then
   the check-in and sniff as before. It ends for good at the first station reply. 0 = off;
   values up to 3 s change nothing (the phase starts at the first-link time). 130 keeps it
   apart from the 120 s window on the bench (plan S1-S8); S9 tests 120. */
#ifndef BOARD_BOOT_HELLO_S
#define BOARD_BOOT_HELLO_S     130u
#endif
#if BOARD_BOOT_HELLO_S > 2000
#error "BOARD_BOOT_HELLO_S: at most 2000 s (the 2^31 us reach of a clock difference, minus one sniff period)"
#endif

/* Bench test variants (application only, one per image; never for the field). See README.md,
   "Bench test variants".
   BOARD_TEST_RESETS = 1: two planned test resets that prove the journal across a watchdog reset
   and a system reset. A power-on with a cold journal only arms them; each later boot that is not
   a power-on and finds a valid, armed journal performs the next one at 60 s, inside the debug
   window, and records it before acting: test 1 stops feeding the watchdog, test 2 is a system
   reset with cause "test". At most 2 test resets per arming; an invalid journal disarms; a JTAG
   power domain that is on (debugger session) or a trial image skips and disarms them.
   BOARD_TEST_CLOCKP_DROP = 1: fault injection for the ClockP guard: at 300 s or later, the ClockP
   compare (RTC channel 0) of a sleep chunk is moved behind the counter, so its event never comes
   (the signature of the hang); the guard must rescue it within 1.04 s. Only in the debug window
   (WFI), hence the window of at least 310 s. Only a power-on with a cold journal arms it, for that
   boot, and the journal records it as done first: if the guard fails, the watchdog reset that
   follows does not repeat it (at most one drop per power cycle); the JTAG power domain on disarms. */
#ifndef BOARD_TEST_RESETS
#define BOARD_TEST_RESETS      0
#endif
#ifndef BOARD_TEST_CLOCKP_DROP
#define BOARD_TEST_CLOCKP_DROP 0
#endif
#if BOARD_TEST_RESETS && !BOARD_UART_LOG
#error "BOARD_TEST_RESETS needs the event log"
#endif
#if BOARD_TEST_RESETS && BOARD_BOOT_AWAKE_MS < 70000u
#error "BOARD_TEST_RESETS: the tests run at 60 s inside the debug window"
#endif
#if BOARD_TEST_CLOCKP_DROP && BOARD_BOOT_AWAKE_MS < 310000u
#error "BOARD_TEST_CLOCKP_DROP: the drop at 300 s must be inside the debug window"
#endif
#if BOARD_TEST_RESETS && BOARD_TEST_CLOCKP_DROP
#error "one test per image"
#endif
/* BOARD_TEST_RESET_REASON = 1 (with BOARD_DCDC_RUNTIME=1, see above): the first 4 boots that are not
   a power-on after a power-on with a cold journal give the DC/DC gate the reset sources 2, 3, 4 and 5
   (VDDS, VDD, VDDR, clock loss) instead of the real one, which the boot banner and the HELLO report
   as well; it never resets by itself. It uses the journal's test words, hence alone. */
#if BOARD_TEST_RESET_REASON && !BOARD_UART_LOG
#error "BOARD_TEST_RESET_REASON needs the event log"
#endif
#if BOARD_DCDC_RUNTIME && (BOARD_TEST_RESETS || BOARD_TEST_CLOCKP_DROP)
#error "BOARD_DCDC_RUNTIME: one bench test variant per image (BOARD_TEST_RESETS, BOARD_TEST_CLOCKP_DROP)"
#endif
/* One transition at a time: the DC/DC enable (BOARD_DCDC_AT_S) at least 10 s away from the end of the
   debug window (power modes 1 and 2), the end of the boot HELLO phase and a deferred trial's
   confirmation, and 10 s before the planned end of a never-confirm trial. */
#define BOARD_DCDC_APART(t)    (BOARD_DCDC_AT_S + 10 <= (t) || (t) + 10 <= BOARD_DCDC_AT_S)
#if BOARD_DCDC_RUNTIME && BOARD_BOOT_AWAKE_MS && BOARD_POWER_MODE >= 1 && !BOARD_DCDC_APART(BOARD_BOOT_AWAKE_MS / 1000u)
#error "BOARD_DCDC_AT_S: at least 10 s away from the end of the debug window (BOARD_BOOT_AWAKE_MS)"
#endif
#if BOARD_DCDC_RUNTIME && BOARD_BOOT_HELLO_S && !BOARD_DCDC_APART(BOARD_BOOT_HELLO_S)
#error "BOARD_DCDC_AT_S: at least 10 s away from the end of the boot HELLO phase (BOARD_BOOT_HELLO_S)"
#endif
#if BOARD_DCDC_RUNTIME && BOARD_TRIAL_DEFER_S && !BOARD_DCDC_APART(BOARD_TRIAL_DEFER_S)
#error "BOARD_DCDC_AT_S: at least 10 s away from the deferred trial confirmation (BOARD_TRIAL_CONFIRM_S)"
#endif
#if BOARD_DCDC_RUNTIME && BOARD_TRIAL_NEVER && BOARD_DCDC_AT_S + 10 > BOARD_TRIAL_NEVER_S
#error "BOARD_DCDC_AT_S: at least 10 s before the planned end of a never-confirm trial (BOARD_TRIAL_EXPIRE_S)"
#endif
/* Station-commanded (BOARD_DCDC_REMOTE): an enable can come at any time after BOARD_DCDC_AT_S, so that time is
   at least 10 s after every fixed transition (not merely 10 s apart from it). A trial image is always busy
   at run time, and so are the 10 s after a confirmation, so the trial options need no check here. */
#if BOARD_DCDC_REMOTE && BOARD_POWER_MODE >= 1 && BOARD_BOOT_AWAKE_MS && BOARD_DCDC_AT_S < BOARD_BOOT_AWAKE_MS / 1000u + 10u
#error "BOARD_DCDC_AT_S (remote): at least 10 s after the end of the debug window"
#endif
#if BOARD_DCDC_REMOTE && BOARD_BOOT_HELLO_S && BOARD_DCDC_AT_S < BOARD_BOOT_HELLO_S + 10u
#error "BOARD_DCDC_AT_S (remote): at least 10 s after the end of the boot HELLO phase"
#endif

/* ---- Timing constants ------------------------------------------------------------------ */
#define BOARD_CPU_HZ           48000000u /* RCOSC_HF, trimmed by SetupTrimDevice() */
/* CPUdelay(n) takes 3 cycles per count: counts for a delay in microseconds. */
#define BOARD_DELAY_US(us)     ((uint32_t)(us) * (BOARD_CPU_HZ / 3000000u))
/* Time for the internal pull-up (tens of kOhm) to charge the 1 nF filter capacitor before
   the contact level is trusted after arming: about 5 time constants. */
#define BOARD_CONTACT_SETTLE_US 150u

/* Watchdog (board/wdt_ops.h). It counts at MCU clock / 32 and resets the chip on its second
   time-out without a feed, so a reload value of 2 s resets a hung image 4 s after the last
   feed. The application feeds it once per main-loop step and around flash erases. A step
   needs at most a few hundred ms of active or idle time (radio waits end at guard timers, an
   erase takes about 10 ms); sleeps are spent in standby, where the WDT does not count. */
#define BOARD_WDT_HZ           (BOARD_CPU_HZ / 32u)
#define BOARD_WDT_RELOAD       (2u * BOARD_WDT_HZ)

/* ---- Memory ------------------------------------------------------------------------------ */
#define BOARD_SRAM_BASE        0x20000000u
#define BOARD_SRAM_SIZE        0x5000u   /* 20 KiB, CC1310F128 (Ebyte's "RAM 8 KB" matches its cache) */

#endif /* BOARD_H */
