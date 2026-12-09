# CC1310 probe firmware: bootloader, application (linked once per slot), station bundle and
# factory HEX. TI SimpleLink CC13x0 SDK 4.20 (NoRTOS) and the Arm GNU toolchain.
#
#   make CC13X0_SDK=<path to simplelink_cc13x0_sdk_4_20_xx_xx>      everything (= all)
#   make bootloader | app_a | app_b | bundle | factory | sizes      single targets
#   make check CC13X2_TI=<hal_ti>/simplelink/source/ti               SDK-less check (check/README.md)
#   make clean
#
# Run it in this directory (or make -C firmware/probe_cc1310). Variables:
#   CC13X0_SDK  CC13x0 SDK root (release build only)
#   CC13X2_TI   'ti' directory of the TI SimpleLink CC13x2 sources (make check only)
#   ARM_PREFIX  toolchain prefix, default arm-none-eabi- from PATH (e.g. <dir>/bin/arm-none-eabi-)
#   PYTHON      Python 3 for tools/mkimage.py
#   FW_VERSION  image fw_version, default: the number in VERSION
#   BUILD_TIME, BUILD_ID   image header fields (default: commit time and git hash, see mkimage.py)
#   OPTS        extra compiler flags, e.g. OPTS="-DBOARD_DEBUG_UART=1 -DBOARD_RF_FRONTEND_MODE=1"
#   BUILD       output directory, default ../../build/probe_cc1310 (ignored by git)

ARM_PREFIX ?= arm-none-eabi-
PYTHON     ?= python3
BUILD      ?= ../../build/probe_cc1310
FW_VERSION ?= $(strip $(shell cat VERSION))
OPTS       ?=
CC13X0_SDK ?=
CC13X2_TI  ?=
BUILD_TIME ?=
BUILD_ID   ?=

CC      := $(ARM_PREFIX)gcc
OBJCOPY := $(ARM_PREFIX)objcopy
NM      := $(ARM_PREFIX)nm
MKIMAGE := $(PYTHON) tools/mkimage.py
IMAGE_OPTS = --version $(FW_VERSION) $(if $(BUILD_TIME),--build-time $(BUILD_TIME)) $(if $(BUILD_ID),--build-id $(BUILD_ID))

CPU     := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft
# -fno-delete-null-pointer-checks: flash is mapped at address 0 and the core reads it through
# a pointer whose value is 0 (probe_platform_t.flash).
CFLAGS  := $(CPU) -std=c99 -Os -g -ffunction-sections -fdata-sections -fno-common \
           -fno-delete-null-pointer-checks -Wall -Wextra -DDeviceFamily_CC13X0 $(OPTS)
INC     := -Iboard -Iapp -Icommon -I../station
LDFLAGS := $(CPU) -nostartfiles -Wl,--gc-sections -Wl,-Llinker --specs=nano.specs --specs=nosys.specs

APP_SRCS  := app/main.c app/smartrf_settings.c board/board.c common/probe_core.c linker/startup_gcc.c
BOOT_SRCS := bootloader/boot.c bootloader/ccfg.c linker/startup_gcc.c

# CCFG settings the bootloader must contain: board.h defaults with OPTS applied, read with the
# preprocessor. `mkimage.py verify` decodes the CCFG of the bootloader / factory HEX and fails
# on a mismatch, because a SET_CCFG_ name that TI's ccfg.c does not know would silently keep
# its default (SCLK_LF from the crystal, DC/DC on).
board_opt = $(or $(shell printf 'BOARD_OPT=%s\n' '$(1)' | $(CC) $(filter -D% -U%,$(CFLAGS)) -Iboard -include board.h \
              -E -P -x c - 2>/dev/null | sed -n 's/^BOARD_OPT=//p'),$(error cannot read $(1) from board/board.h with $(CC)))
CCFG_EXPECT = --sclk-lf $(if $(filter 0,$(call board_opt,BOARD_LF_RCOSC)),XOSC_LF,RCOSC_LF) \
              --dcdc $(if $(filter 1,$(call board_opt,BOARD_DCDC)),on,off)
# The RF front end the build options select, as mkimage.py dump finds it in an application binary.
RF_EXPECT = --rf-frontend $(call board_opt,BOARD_RF_FRONTEND_MODE) --rf-bias $(call board_opt,BOARD_RF_BIAS_MODE)

# ---- Release build (CC13x0 SDK) --------------------------------------------------------------
OUT      := $(BUILD)/release
SDK_DEV   = $(CC13X0_SDK)/source/ti/devices/cc13x0
SDK_INC   = -isystem $(CC13X0_SDK)/source -isystem $(CC13X0_SDK)/kernel/nortos -isystem $(CC13X0_SDK)/kernel/nortos/posix
# Prebuilt SDK libraries. VERIFY the names against your SDK copy and override if needed.
DRIVERLIB ?= $(SDK_DEV)/driverlib/bin/gcc/driverlib.lib
SDK_LIBS  ?= $(CC13X0_SDK)/source/ti/drivers/rf/lib/rf_singleMode_cc13x0.am3g \
             $(CC13X0_SDK)/source/ti/drivers/lib/drivers_cc13x0.am3g \
             $(CC13X0_SDK)/kernel/nortos/lib/nortos_cc13x0.am3g $(DRIVERLIB)
# RF patches: compiled if the SDK ships them as .c files; header-only patches are emitted in
# smartrf_settings.o (PATCH_FUN_SPEC defined empty).
RF_PATCH_SRCS = $(wildcard $(SDK_DEV)/rf_patches/rf_patch_cpe_genfsk.c $(SDK_DEV)/rf_patches/rf_patch_rfe_genfsk.c)

# SDK fix: the NoRTOS TimerP of the CC13x0 SDK 4.20 truncates the RTC compare value (16.16 s)
# below the 64-bit threshold of the next ClockP tick. A compare that matches while the CPU is
# awake can run the RTC interrupt before that tick: ClockP_workFuncDynamic() then takes it for
# a spurious interrupt and returns without programming a new compare, and the chip sleeps in
# standby (where the watchdog stops) until the RTC compare wraps after 18 h. Seen on the
# probe: no ClockP timeout ever fired again, the threshold one RTC step after the compare.
# The patched copy rounds the compare value up; it replaces the library's TimerP object.
TIMERP_SDK = $(CC13X0_SDK)/kernel/nortos/dpl/TimerPCC26XX_nortos.c
TIMERP_FIX = $(OUT)/sdkfix/TimerPCC26XX_nortos.c

APP_OBJS   = $(APP_SRCS:%.c=$(OUT)/app/%.o) $(patsubst %.c,$(OUT)/sdk/%.o,$(notdir $(RF_PATCH_SRCS)))              $(OUT)/sdkfix/TimerPCC26XX_nortos.o
BOOT_OBJS  = $(BOOT_SRCS:%.c=$(OUT)/boot/%.o)

.PHONY: all bootloader app_a app_b bundle factory sizes check check-variants clean sdk-guard check-guard FORCE
all: bootloader app_a app_b bundle factory sizes

bootloader: $(OUT)/bootloader.hex
app_a: $(OUT)/probe_a.img
app_b: $(OUT)/probe_b.img
bundle: $(OUT)/probe_bundle.bin
	$(MKIMAGE) verify $<
	$(MKIMAGE) dump $(RF_EXPECT) $(OUT)/app_a.bin
	@$(if $(filter 0,$(call board_opt,BOARD_BRINGUP)),,echo "NOTE: bench bring-up build (BOARD_BRINGUP=1: event log on DIO3, 120 s debug window); build with OPTS=-DBOARD_BRINGUP=0 for the field.")
factory: $(OUT)/probe_factory.hex
	$(MKIMAGE) verify $(CCFG_EXPECT) $<
sizes: $(OUT)/bootloader.elf $(OUT)/app_a.elf $(OUT)/app_b.elf
	$(PYTHON) check/size_report.py $^

sdk-guard:
	@test -n "$(CC13X0_SDK)" || { echo "Set CC13X0_SDK=<path to simplelink_cc13x0_sdk_4_20_xx_xx> (see README.md)."; exit 1; }
	@test -d "$(SDK_DEV)/driverlib" || { echo "CC13X0_SDK=$(CC13X0_SDK) has no source/ti/devices/cc13x0/driverlib."; exit 1; }

$(OUT)/app/%.o: %.c | sdk-guard
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(INC) $(SDK_INC) -DPATCH_FUN_SPEC= -MMD -MP -c $< -o $@
$(OUT)/sdk/%.o: $(SDK_DEV)/rf_patches/%.c | sdk-guard
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(SDK_INC) -c $< -o $@
$(TIMERP_FIX): $(TIMERP_SDK) Makefile | sdk-guard
	@mkdir -p $(dir $@)
	@grep -q 'next = (uint32_t)(newThreshold >> 16);' $< || { echo "$<: TimerP_setNextTick changed, review the compare rounding fix"; exit 1; }
	sed 's/next = (uint32_t)(newThreshold >> 16);/next = (uint32_t)((newThreshold + 0xFFFFu) >> 16);  \/* probe fix: round up *\//' $< > $@
$(OUT)/sdkfix/TimerPCC26XX_nortos.o: $(TIMERP_FIX)
	$(CC) $(CFLAGS) $(SDK_INC) -isystem $(CC13X0_SDK)/kernel/nortos/dpl -c $< -o $@
$(OUT)/boot/%.o: %.c | sdk-guard
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -DSTARTUP_BOOTLOADER $(INC) $(SDK_INC) -MMD -MP -c $< -o $@

$(OUT)/bootloader.elf: $(BOOT_OBJS) linker/bootloader.ld
	$(CC) $(LDFLAGS) -T linker/bootloader.ld -Wl,-Map=$(@:.elf=.map) $(BOOT_OBJS) \
	  -Wl,--start-group $(DRIVERLIB) -lgcc -lc -Wl,--end-group -o $@
$(OUT)/app_%.elf: $(APP_OBJS) linker/app_slot_%.ld linker/app_common.ld
	$(CC) $(LDFLAGS) -T linker/app_slot_$*.ld -Wl,-Map=$(@:.elf=.map) $(APP_OBJS) \
	  -Wl,--start-group $(SDK_LIBS) -lgcc -lc -lnosys -Wl,--end-group -o $@

# ---- Images (shared by both builds) ------------------------------------------------------------
# Images are regenerated on every run (cheap), so a FW_VERSION given on the command line is
# never stale.
%/bootloader.hex: %/bootloader.elf
	$(OBJCOPY) -O ihex $< $@
%.bin: %.elf
	$(OBJCOPY) -O binary $< $@
%/probe_a.img: %/app_a.bin FORCE
	$(MKIMAGE) image $< --slot A $(IMAGE_OPTS) -o $@
%/probe_b.img: %/app_b.bin FORCE
	$(MKIMAGE) image $< --slot B $(IMAGE_OPTS) -o $@
%/probe_bundle.bin: %/probe_a.img %/probe_b.img
	$(MKIMAGE) bundle $^ -o $@
%/probe_factory.hex: %/bootloader.hex %/probe_a.img
	$(MKIMAGE) factory --boot $< --image $(word 2,$^) -o $@
FORCE:
.PRECIOUS: %.bin %.elf %.img %/bootloader.hex
.SECONDARY:

# ---- SDK-less check ------------------------------------------------------------------------------
# Compiles every platform source with the real compiler flags plus -Werror against the CC13x2
# SimpleLink headers (driverlib, RF, Power, DPL), whose APIs used here match the CC13x0 SDK,
# and small stubs for the CC13x0-only PIN/NoRTOS/patch headers (check/include). It links the
# bootloader with the CC13x2 driverlib sources and both application slots with empty driver
# stubs (check/sdk_stubs.c), then builds and verifies the images. See check/README.md.
CHK       := $(BUILD)/check
CHK_SHIM  := $(CHK)/shim/ti/devices/cc13x0
CHK_DLIB  = $(CC13X2_TI)/devices/cc13x2_cc26x2/driverlib
CHK_INC   = -Icheck/include -include check_compat.h -isystem $(CHK)/shim -isystem $(CC13X2_TI)/..
CHK_DLIB_SRCS := setup.c setup_rom.c flash.c vims.c sys_ctrl.c aon_rtc.c aon_event.c aon_batmon.c \
                 chipinfo.c cpu.c prcm.c ioc.c gpio.c uart.c osc.c ddi.c adi.c aux_sysif.c interrupt.c
CHK_DLIB_OBJS := $(CHK_DLIB_SRCS:%.c=$(CHK)/driverlib/%.o)
CHK_APP_OBJS  := $(APP_SRCS:%.c=$(CHK)/app/%.o) $(CHK)/app/check/sdk_stubs.o
CHK_BOOT_OBJS := $(BOOT_SRCS:%.c=$(CHK)/boot/%.o)

check-guard:
	@test -n "$(CC13X2_TI)" || { echo "Set CC13X2_TI=<...>/simplelink/source/ti (TI SimpleLink CC13x2 sources, e.g. from Zephyr's hal_ti module)."; exit 1; }
	@test -d "$(CHK_DLIB)" || { echo "CC13X2_TI=$(CC13X2_TI) has no devices/cc13x2_cc26x2/driverlib."; exit 1; }

$(CHK_SHIM): | check-guard
	@mkdir -p $(dir $@)
	ln -sfn $(abspath $(CC13X2_TI))/devices/cc13x2_cc26x2 $@

$(CHK)/app/%.o: %.c | $(CHK_SHIM)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Werror $(INC) $(CHK_INC) -MMD -MP -c $< -o $@
$(CHK)/boot/%.o: %.c | $(CHK_SHIM)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Werror -DSTARTUP_BOOTLOADER $(INC) $(CHK_INC) -MMD -MP -c $< -o $@
$(CHK)/driverlib/%.o: $(CHK_DLIB)/%.c | $(CHK_SHIM)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -w $(CHK_INC) -c $< -o $@
$(CHK)/driverlib.a: $(CHK_DLIB_OBJS)
	rm -f $@ && $(ARM_PREFIX)ar rcs $@ $^

$(CHK)/bootloader.elf: $(CHK_BOOT_OBJS) $(CHK)/driverlib.a linker/bootloader.ld
	$(CC) $(LDFLAGS) -T linker/bootloader.ld -Wl,-Map=$(@:.elf=.map) $(CHK_BOOT_OBJS) \
	  -Wl,--start-group $(CHK)/driverlib.a -lgcc -lc -Wl,--end-group -o $@
$(CHK)/app_%.elf: $(CHK_APP_OBJS) $(CHK)/driverlib.a linker/app_slot_%.ld linker/app_common.ld
	$(CC) $(LDFLAGS) -T linker/app_slot_$*.ld -Wl,-Map=$(@:.elf=.map) $(CHK_APP_OBJS) \
	  -Wl,--start-group $(CHK)/driverlib.a -lgcc -lc -lnosys -Wl,--end-group -o $@

# Compile-only builds of the #if branches the default build does not take. The CCFG of the
# crystal + DC/DC variant is compiled with TI's (CC13x2) ccfg.c and decoded by mkimage, which
# proves that the CCFG options reach the CCFG fields; an invalid front-end mode must not compile.
# The power modes, the debug window up to its 4294967295 ms limit, the trial confirmation (T up to
# 2020 s, NEVER with E up to 2140 s, a misspelt NEVER) and the boot HELLO phase (up to 2000 s), each
# with the bench option sets of the plan, and every value past a limit (the lines with !).
# The DC/DC controller (BOARD_DCDC_RUNTIME 1 and 2) with the bench option sets D0a..D4, its limits and
# every invalid combination; the stores to PWRCTL of the compiled code (check/pwrctl_check.py on GCC's
# optimized GIMPLE: in RUNTIME 0 and 1 every store only clears the DC/DC bits, in RUNTIME 2 a store that
# sets one is only in dcdc_hw_set) and the symbol (no dcdc_hw_set in RUNTIME 1, one in RUNTIME 2). The same for
# the station-commanded controller (BOARD_DCDC_REMOTE=1, version 18) with its option sets and invalid combinations.
DCDC_CHECK = $(PYTHON) check/pwrctl_check.py
check-variants: | $(CHK_SHIM)
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DEBUG_UART=1 -DBOARD_EDGE_RTC_CAPTURE=0 -DBOARD_FAULT_HALT=1 app/main.c board/board.c linker/startup_gcc.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BRINGUP=0 app/main.c board/board.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BRINGUP=0 -DBOARD_BOOT_AWAKE_MS=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_CONTACT_SIM=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_JTAG_PD_OFF=0 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_CONTACT_SIM=1 -DBOARD_CONTACT_NC=0 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_AWAKE_MS=2147484u app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_AWAKE_MS=4294967295u app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_AWAKE_MS=4294967296 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=0 -DBOARD_BOOT_AWAKE_MS=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=1 -DBOARD_BOOT_AWAKE_MS=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=0 -DBOARD_BRINGUP=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=1 -DBOARD_BRINGUP=0 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=3 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=300 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=1800 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=2020 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=2021 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=300 -DBOARD_BRINGUP=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=600 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=2140 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=600 -DBOARD_BRINGUP=0 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVER app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=0 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=2141 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_EXPIRE_S=600 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVR -DBOARD_TRIAL_EXPIRE_S=600 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TRIAL_CONFIRM_S=NEVR app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_HELLO_S=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_HELLO_S=120 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_HELLO_S=2000 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_HELLO_S=2001 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_BOOT_HELLO_S=120 -DBOARD_BRINGUP=0 app/main.c
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_RX_DIAG=0 app/main.c -o $(CHK)/main_rxdiag0.o
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_RX_DIAG=1 -DBOARD_BRINGUP=0 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=0 -DBOARD_BOOT_HELLO_S=130 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=1 -DBOARD_BOOT_HELLO_S=130 -DBOARD_CONTACT_SIM=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_POWER_MODE=0 -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=600 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_RESETS=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_CLOCKP_DROP=1 -DBOARD_BOOT_AWAKE_MS=2147483u app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_RESETS=1 -DBOARD_BRINGUP=0 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_RESETS=1 -DBOARD_BOOT_AWAKE_MS=60000u app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_CLOCKP_DROP=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_RESETS=1 -DBOARD_TEST_CLOCKP_DROP=1 -DBOARD_BOOT_AWAKE_MS=2147483u app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -fdump-tree-optimized=$(CHK)/main_dcdc0.gimple app/main.c -o $(CHK)/main_dcdc0.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc0.gimple
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -fdump-tree-optimized=$(CHK)/main_dcdc1.gimple app/main.c -o $(CHK)/main_dcdc1.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc1.gimple
	! $(NM) $(CHK)/main_dcdc1.o | grep -q dcdc_hw_set
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -fdump-tree-optimized=$(CHK)/main_dcdc2.gimple app/main.c -o $(CHK)/main_dcdc2.o
	$(DCDC_CHECK) --set-in=dcdc_hw_set $(CHK)/main_dcdc2.gimple
	$(NM) $(CHK)/main_dcdc2.o | grep -q dcdc_hw_set
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_BRINGUP=0 -fdump-tree-optimized=$(CHK)/main_dcdc1p.gimple app/main.c -o $(CHK)/main_dcdc1p.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc1p.gimple
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_BRINGUP=0 app/main.c -o $(CHK)/main_dcdc2p.o
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_TEST_RESET_REASON=1 -fdump-tree-optimized=$(CHK)/main_dcdc1t.gimple app/main.c -o $(CHK)/main_dcdc1t.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc1t.gimple
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_RX_DIAG=0 app/main.c -o $(CHK)/main_dcdc2r.o
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DEBUG_UART=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_POWER_MODE=0 -DBOARD_BOOT_HELLO_S=130 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_POWER_MODE=0 -DBOARD_BOOT_HELLO_S=130 -DBOARD_TEST_RESET_REASON=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_POWER_MODE=2 -DBOARD_BOOT_HELLO_S=120 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_POWER_MODE=0 -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=600 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_LEASE_S=10 -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=600 -DBOARD_POWER_MODE=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=1900 -DBOARD_POWER_MODE=0 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_POWER_MODE=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_POWER_MODE=2 -DBOARD_BOOT_HELLO_S=120 app/main.c
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_KEEP_IN_SNIFF=1 -DBOARD_DCDC_LEASE_S=600 app/main.c -o $(CHK)/main_dcdc2k.o
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=30 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=86400 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_LEASE_S=65535 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=3 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RECHARGE=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_RECHARGE=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=29 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=86401 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_LEASE_S=65536 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_KEEP_IN_SNIFF=2 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_AT_S=180 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=0 -DBOARD_DCDC_LEASE_S=10 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_KEEP_IN_SNIFF=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TEST_RESET_REASON=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_TEST_RESET_REASON=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_TEST_RESET_REASON=1 -DBOARD_BRINGUP=0 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_TEST_RESETS=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_TEST_CLOCKP_DROP=1 -DBOARD_BOOT_AWAKE_MS=2147483u app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=125 -DBOARD_BOOT_HELLO_S=0 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=125 -DBOARD_BOOT_HELLO_S=0 -DBOARD_POWER_MODE=0 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_FAULT_HALT=1 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_FAULT_HALT=1 app/main.c linker/startup_gcc.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=135 -DBOARD_BOOT_HELLO_S=130 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=300 -DBOARD_TRIAL_CONFIRM_S=300 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_AT_S=595 -DBOARD_TRIAL_CONFIRM_S=NEVER -DBOARD_TRIAL_EXPIRE_S=600 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_DCDC_REMOTE=1 -fdump-tree-optimized=$(CHK)/main_dcdc1rem.gimple app/main.c -o $(CHK)/main_dcdc1rem.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc1rem.gimple
	! $(NM) $(CHK)/main_dcdc1rem.o | grep -q dcdc_hw_set
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -fdump-tree-optimized=$(CHK)/main_dcdc2rem.gimple app/main.c -o $(CHK)/main_dcdc2rem.o
	$(DCDC_CHECK) --set-in=dcdc_hw_set $(CHK)/main_dcdc2rem.gimple
	$(NM) $(CHK)/main_dcdc2rem.o | grep -q dcdc_hw_set
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_DCDC_REMOTE=1 -DBOARD_BRINGUP=0 -fdump-tree-optimized=$(CHK)/main_dcdc1remp.gimple app/main.c -o $(CHK)/main_dcdc1remp.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc1remp.gimple
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_BRINGUP=0 -fdump-tree-optimized=$(CHK)/main_dcdc2remp.gimple app/main.c -o $(CHK)/main_dcdc2remp.o
	$(DCDC_CHECK) --set-in=dcdc_hw_set $(CHK)/main_dcdc2remp.gimple
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_RX_DIAG=0 app/main.c -o $(CHK)/main_dcdc2remr.o
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_DEBUG_UART=1 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_POWER_MODE=0 -DBOARD_BOOT_HELLO_S=130 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_POWER_MODE=1 -DBOARD_BOOT_HELLO_S=130 app/main.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_POWER_MODE=2 -DBOARD_BOOT_HELLO_S=120 app/main.c
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_DCDC_KEEP_IN_SNIFF=1 -DBOARD_DCDC_LEASE_S=600 -fdump-tree-optimized=$(CHK)/main_dcdc2remk.gimple app/main.c -o $(CHK)/main_dcdc2remk.o
	$(DCDC_CHECK) --set-in=dcdc_hw_set $(CHK)/main_dcdc2remk.gimple
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=1 -DBOARD_DCDC_REMOTE=1 -DBOARD_TEST_RESET_REASON=1 -fdump-tree-optimized=$(CHK)/main_dcdc1remt.gimple app/main.c -o $(CHK)/main_dcdc1remt.o
	$(DCDC_CHECK) --clear-only $(CHK)/main_dcdc1remt.gimple
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_POWER_MODE=0 -DBOARD_DCDC_AT_S=30 -DBOARD_BOOT_HELLO_S=0 app/main.c
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_REMOTE=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=2 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_POWER_MODE=2 -DBOARD_DCDC_AT_S=125 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_DCDC_AT_S=135 -DBOARD_BOOT_HELLO_S=130 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_FAULT_HALT=1 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_DCDC_AT_S=29 app/main.c 2>/dev/null
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_DCDC_RUNTIME=2 -DBOARD_DCDC_REMOTE=1 -DBOARD_POWER_MODE=0 -DBOARD_DCDC_AT_S=135 -DBOARD_BOOT_HELLO_S=130 app/main.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DSTARTUP_BOOTLOADER -DBOARD_FAULT_HALT=1 linker/startup_gcc.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TX_POWER_DBM=14 app/smartrf_settings.c bootloader/ccfg.c
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_TX_POWER_DBM=0 app/smartrf_settings.c
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_RF_FRONTEND_MODE=1 -DBOARD_RF_BIAS_MODE=0 app/smartrf_settings.c -o $(CHK)/rf_fe1_bias0.o
	$(OBJCOPY) -O binary --only-section=.data.RF_cmdPropRadioDivSetup $(CHK)/rf_fe1_bias0.o $(CHK)/rf_fe1_bias0.bin
	$(MKIMAGE) dump --rf-frontend 1 --rf-bias 0 $(CHK)/rf_fe1_bias0.bin
	! $(CC) $(CFLAGS) -fsyntax-only $(INC) $(CHK_INC) -DBOARD_RF_FRONTEND_MODE=3 app/smartrf_settings.c 2>/dev/null
	$(CC) $(CFLAGS) -Werror -c $(INC) $(CHK_INC) -DBOARD_LF_RCOSC=0 -DBOARD_DCDC=1 -DBOOT_WRITE_PROTECT=0 bootloader/ccfg.c -o $(CHK)/ccfg_xosc_dcdc.o
	$(OBJCOPY) -O binary --only-section=.ccfg $(CHK)/ccfg_xosc_dcdc.o $(CHK)/ccfg_xosc_dcdc.bin
	$(MKIMAGE) dump --base 0x1FFA8 --sclk-lf XOSC_LF --dcdc on $(CHK)/ccfg_xosc_dcdc.bin
	$(CC) $(CFLAGS) -Werror -fsyntax-only $(INC) $(CHK_INC) -DBOARD_LF_RCOSC=0 -DBOARD_DCDC=1 board/board.c

check: $(CHK)/bootloader.elf $(CHK)/app_a.elf $(CHK)/app_b.elf $(CHK)/probe_bundle.bin $(CHK)/probe_factory.hex check-variants
	$(MKIMAGE) verify $(CCFG_EXPECT) $(CHK)/probe_a.img $(CHK)/probe_b.img $(CHK)/probe_bundle.bin $(CHK)/probe_factory.hex
	$(MKIMAGE) dump $(RF_EXPECT) $(CHK)/app_a.bin
	$(PYTHON) check/size_report.py --note "check build: driver libraries are stubs (application sizes exclude the TI RF/PIN/Power/NoRTOS code, about 15-20 KiB); driverlib is the CC13x2 source, not the CC13x0 ROM-backed library." $(CHK)/bootloader.elf $(CHK)/app_a.elf $(CHK)/app_b.elf
	@echo "PASS: make check (compile, link, image tools; NOT a CC13x0 SDK build, see check/README.md)"

clean:
	rm -rf $(BUILD)

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)
