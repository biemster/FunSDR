# FunSDR — the single build entry point.
#
# ESP32-S3 firmware: LoRa-style + LTE on the Wi-Fi radio used as an SDR,
# built WITHOUT ESP-IDF on the ESP32fun SDK (direct register access, ROM
# bootloader, no FreeRTOS/Arduino).
#
# Usage (from this directory, or via `make -C FunSDR`):
#   make setup                 one-time: install the pinned xtensa GCC into
#                              $(ESP32FUN)/.tools (needs network)
#   make build                 compile + link -> build/esp32s3/funsdr.bin
#   make flash PORT=/dev/ttyACM0
#   make monitor PORT=/dev/ttyACM0
#   make size | clean
#
# Override the SDK location if your ESP32fun checkout lives elsewhere:
#   make ESP32FUN=/path/to/ESP32fun build
#
# GNU Make is optional upstream ("Python also works without Make"); the raw
# equivalent of `make build` is:
#   python3 $(ESP32FUN)/tools/esp32fun.py build --chip esp32s3 \
#       --project . -DFUN_CONSOLE_USB=1 -DSDR_BANK_ADDR=0x3fcd0000

# Resolve the SDK relative to this Makefile so `make -C` and direct cd both
# work; allow override via environment or command line.
MAKEFILE_DIR := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))
ESP32FUN ?= $(abspath $(MAKEFILE_DIR)/../ESP32fun)

# FunSDR is ESP32-S3 only (the dump-engine SDR path is characterized for S3).
CHIP ?= esp32s3

# The project is always the Makefile's own directory, whatever CWD make runs
# from (so `make -f FunSDR/Makefile build` works from anywhere).
PROJECT ?= $(MAKEFILE_DIR)

# Project defines consumed by funsdr.h / sdr_*.c / lte_scan.c.
# LTE_SCAN_CAP_SAMPLES=1920: the 1.92 MS/s resampled capture window the LTE
# PSS/SSS DSP expects (16000-word 16 MS/s snapshot x 3/25; lte_scan.c).
#
# IMPORTANT: a command-line `make build DEFINES="..."` REPLACES a plain
# makefile assignment — passing only new flags would silently drop the base
# ones below. `override` merges them instead, so this always works:
#   make build DEFINES="FUNSDR_SDR_UNVERIFIED_ROM=0 FUNSDR_ROM_I2CMST_INIT=1"
FUNSDR_BASE_DEFINES := FUN_CONSOLE_USB=1 SDR_BANK_ADDR=0x3fcd0000 LTE_SCAN_CAP_SAMPLES=1920
override DEFINES := $(FUNSDR_BASE_DEFINES) $(DEFINES)

# One-time toolchain install (pinned GCC from ESP32fun tools/toolchains.json).
.PHONY: setup
setup:
	"$(or $(PYTHON),python3)" "$(ESP32FUN)/tools/setup.py" --chip $(CHIP)

# Flash the ALREADY-BUILT image without rebuilding. ESP32fun's `flash` always
# rebuilds first (esp32fun.py design), and command-line DEFINES do not persist
# between make invocations — so for bench iteration put defines in the
# DEFINES line above, then:
#     make build                       (always a full recompile — esp32fun.py
#                                       has no incremental cache, so the
#                                       image always matches the DEFINES line)
#     make flash-only PORT=...         (reflash the current image, no rebuild)
#     make monitor  PORT=...
# WARNING: `flash-only` flashes whatever build/ holds — after editing the
# DEFINES line you MUST run `make build` first, or you reflash the previous
# image. The firmware's boot banner prints its compiled-in config (`cfg:`
# line, also `config` command) so a stale image can never be mistaken for a
# new configuration. esptool invocation mirrors esp32fun.py's flash path
# (write_flash at the target's flash offset; esp32s3 = 0x0).
ifeq ($(OS),Windows_NT)
VENV_PY := $(ESP32FUN)/.venv/Scripts/python.exe
else
VENV_PY := $(ESP32FUN)/.venv/bin/python
endif

.PHONY: flash-only
flash-only:
	"$(VENV_PY)" -m esptool --chip $(CHIP) --port "$(PORT)" --baud $(BAUD) \
	    write_flash 0x0 "$(PROJECT)/build/$(CHIP)/firmware.bin"

# ---------------------------------------------------------------------------
# Standalone capture probe — tools/funsdr-phy-probe.c
#
# A minimal, self-contained ESP32fun firmware (its own main()) reproducing the
# "dump engine RUNs but captures zero samples" bug, with the suspected missing
# bring-up bits documented as MB-1..MB-7 in its header. It is NOT part of the
# FunSDR image (which has its own main()), so it builds as its own image:
#   make probe                 -> build/probe/build/esp32s3/firmware.bin
#   make flash-probe PORT=...  -> rebuild + flash it
# Uses the same ESP32FUN toolchain as `make build` (override ESP32FUN=... if
# your ESP32fun checkout is not at ../ESP32fun).
# ---------------------------------------------------------------------------
PROBE_SRC := $(MAKEFILE_DIR)/tools/funsdr-phy-probe.c
PROBE_DIR := $(MAKEFILE_DIR)/build/probe

.PHONY: probe flash-probe
probe:
	@rm -rf $(PROBE_DIR) && mkdir -p $(PROBE_DIR)
	@cp $(PROBE_SRC) $(PROBE_DIR)/main.c
	"$(or $(PYTHON),python3)" "$(ESP32FUN)/tools/esp32fun.py" build --chip $(CHIP) \
	    --project $(PROBE_DIR) -DFUN_CONSOLE_USB=1
	@echo "probe image: $(PROBE_DIR)/build/$(CHIP)/firmware.bin"

flash-probe: probe
	"$(VENV_PY)" -m esptool --chip $(CHIP) --port "$(PORT)" --baud $(BAUD) \
	    write_flash 0x0 "$(PROBE_DIR)/build/$(CHIP)/firmware.bin"

# Everything below is provided by ESP32fun's make frontend:
# all/build/clean/size/flash/ram/monitor/doctor/targets.
include $(ESP32FUN)/esp32fun/esp32fun.mk