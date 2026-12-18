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

# Project defines consumed by funsdr.h / sdr_*.c / lte_scan.c
# LTE_SCAN_CAP_SAMPLES=1920: the 1.92 MS/s resampled capture window the LTE
# PSS/SSS DSP expects (16000-word 16 MS/s snapshot x 3/25; lte_scan.c).
DEFINES += FUN_CONSOLE_USB=1 SDR_BANK_ADDR=0x3fcd0000 LTE_SCAN_CAP_SAMPLES=1920

# One-time toolchain install (pinned GCC from ESP32fun tools/toolchains.json).
.PHONY: setup
setup:
	"$(or $(PYTHON),python3)" "$(ESP32FUN)/tools/setup.py" --chip $(CHIP)

# Everything below is provided by ESP32fun's make frontend:
# all/build/clean/size/flash/ram/monitor/doctor/targets.
include $(ESP32FUN)/esp32fun/esp32fun.mk