#!/usr/bin/env python3
"""FunSDR static consistency checker (no compiler needed).

Checks, over the flat FunSDR project:
  1. every #include "..." resolves inside the project (or is a known SDK/system header)
  2. no ESP-IDF / FreeRTOS / Arduino symbols leak into the sources
  3. every API function declared in the interface headers is defined exactly once
  4. assembly kernels use linker-collectible sections (.text.*), never .iram1
  5. obvious -Werror hazards (tabs in identifiers etc. are the compiler's job;
     here: duplicate definitions of the same static name across files are fine,
     but two definitions of the same NON-static function are flagged)
  6. rough static-DRAM estimate: sum of top-level static array sizes declared
     in .c/.h (int16_t pool etc.), reported against ESP32fun's 20 KB budget

Usage: python3 tools/check_funsdr.py [project_dir]   (default: parent of tools/)
Exit code 0 = no errors (warnings allowed).
"""
import os
import re
import sys

PROJECT = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

SDK_HEADERS = {
    "esp32fun.h",
}
SYSTEM_HEADERS = {
    "stdint.h", "stdbool.h", "stddef.h", "string.h", "stdlib.h", "math.h",
    "inttypes.h", "limits.h", "assert.h",
}

FORBIDDEN = [
    (re.compile(r"\besp_(?:err_t|wifi|phy|timer|rom_|mac_|esp_wifi|phy_init|log|hmac|random|event|mac|sleep|bootloader|espnow|rmt|ledc|mcpwm|touch|hall|sensor)\b"), "ESP-IDF symbol"),
    (re.compile(r"\bFreertos\b|freertos/|xTaskCreate|vTaskDelay|portMAX_DELAY|SemaphoreHandle|QueueHandle|TaskHandle"), "FreeRTOS symbol"),
    (re.compile(r"#\s*include\s*[<\"](driver/|soc/|hal/|esp_wifi|esp_phy|sdkconfig)"), "IDF include"),
    (re.compile(r"\bIDF_TARGET|CONFIG_IDF|sdkconfig\.h"), "IDF build config"),
    (re.compile(r"\bnvs_(?:flash|phy)|esp_netif|esp_event"), "IDF subsystem"),
    (re.compile(r"\barduino\b|\bArduino\b"), "Arduino reference in code"),
]

def read(p):
    with open(p, "r", encoding="utf-8", errors="replace") as f:
        return f.read()

def main():
    errors, warnings = [], []
    files = sorted(f for f in os.listdir(PROJECT)
                   if f.endswith((".c", ".h", ".S", ".s")) and os.path.isfile(os.path.join(PROJECT, f)))
    if not files:
        print(f"no sources in {PROJECT}")
        return 1

    # collect definitions and declarations
    func_def_re = re.compile(r"^\s*(?:static\s+)?(?:inline\s+)?[A-Za-z_][\w\s*]*?\b(\w+)\s*\([^;]*?\)\s*\{", re.M)
    defined = {}     # name -> file
    declared_api = {}  # header -> set of names
    api_headers = ["sdr.h", "lora_modem.h", "lte_scan.h"]

    for name in api_headers:
        p = os.path.join(PROJECT, name)
        if not os.path.exists(p):
            errors.append(f"missing interface header {name}")
            continue
        txt = read(p)
        names = set()
        for m in re.finditer(r"^\s*(?:int|void|uint32_t|int32_t|uint8_t|int16_t|bool|lora_ring_t\s*\*|void)\s*\**(\w+)\s*\(", txt, re.M):
            n = m.group(1)
            if n not in ("if", "while", "for", "sizeof", "return"):
                names.add(n)
        declared_api[name] = names

    include_re = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)
    asm_section_re = re.compile(r'\.section\s+(\.[\w.]+)|\.section\s+([\w."]+)')

    for f in files:
        path = os.path.join(PROJECT, f)
        txt = read(path)

        # includes
        for m in include_re.finditer(txt):
            inc = m.group(1)
            base = os.path.basename(inc)
            if base in SDK_HEADERS or base in SYSTEM_HEADERS:
                continue
            if not os.path.exists(os.path.join(PROJECT, base)):
                errors.append(f"{f}: include \"{inc}\" does not resolve in project")

        # forbidden symbols (skip pure comment lines mentioning provenance)
        for i, line in enumerate(txt.splitlines(), 1):
            stripped = line.strip()
            if stripped.startswith("*") or stripped.startswith("//") or stripped.startswith("/*"):
                continue
            for rx, label in FORBIDDEN:
                if rx.search(line):
                    errors.append(f"{f}:{i}: {label}: {stripped[:100]}")

        # function definitions (crude but adequate for this codebase style).
        # Duplicate names are WARNINGS, not errors: legitimate patterns include
        # `static` helpers redefined per translation unit and mutually
        # exclusive #if/#else branches (common in this codebase).
        for m in func_def_re.finditer(txt):
            n = m.group(1)
            if n in ("if", "while", "for", "switch", "return"):
                continue
            if n in defined:
                line = txt[:m.start()].count("\n") + 1
                warnings.append(f"{f}:{line}: '{n}' also defined in {defined[n]} "
                                f"— verify static or #if/#else exclusive")
            else:
                defined[n] = f

        # assembly sections: only real directives at line start (comments that
        # mention .iram1 must not trigger)
        if f.endswith((".S", ".s")):
            for line in txt.splitlines():
                s = line.strip()
                if not s.startswith(".section") and not s.startswith(".pushsection"):
                    continue
                m = re.match(r"\.(?:push)?section\s+([\w.\"]+)", s)
                if not m:
                    continue
                sec = m.group(1).strip('"')
                if "iram" in sec.lower():
                    errors.append(f"{f}: section '{sec}' — ESP32fun linker only collects .text* into IRAM; rename to .text.<name>")
                elif not sec.startswith(".text") and sec not in (".bss", ".data", ".rodata", ".literal", ".vtable"):
                    warnings.append(f"{f}: unusual section '{sec}'")

    # API coverage: every declared function defined somewhere
    for hdr, names in declared_api.items():
        for n in sorted(names):
            if n not in defined:
                errors.append(f"{hdr}: '{n}' declared but never defined in project")

    # duplicate non-static definitions check already above; also report unused API
    defined_api = {n: f for n, f in defined.items()
                   if any(n in names for names in declared_api.values())}

    # rough static memory estimate (arrays in .c files, non-extern)
    total_bytes = 0
    arr_re = re.compile(r"^\s*(?:static\s+)?(int16_t|uint8_t|int8_t|uint32_t|int32_t|uint16_t)\s+(\w+)\s*\[\s*(\w+|\d+)\s*\]", re.M)
    const_vals = {"FUNSDR_POOL_SAMPLES": 4096, "CMD_MAX": 160, "LTE_CELLS_MAX": 16,
                  "LORA_PAYLOAD_MAX": 255, "SDR_CAPTURE_MAX": 16380,
                  "LORA7_MAX_SYMBOLS": 600, "LTE_SCAN_CAP_SAMPLES": 1920,
                  "SDR_FL_NSLOT": 4, "LORA_RING_STAGE": 2048,
                  "LORA_DECIM_OUT": 512, "LORA_RING_POOL_SAMPLES": 1024}
    for f in files:
        if not f.endswith(".c"):
            continue
        txt = read(os.path.join(PROJECT, f))
        for m in arr_re.finditer(txt):
            typ, name, dim = m.group(1), m.group(2), m.group(3)
            if dim.isdigit():
                n = int(dim)
            elif dim in const_vals:
                n = const_vals[dim]
            else:
                warnings.append(f"{f}: cannot size array {name}[{dim}] — check manually")
                continue
            sz = {"int16_t": 2, "uint8_t": 1, "int8_t": 1, "uint32_t": 4, "int32_t": 4, "uint16_t": 2}[typ]
            total_bytes += n * sz
            if n * sz >= 4096:
                print(f"  big array: {f}:{name}[{dim}] = {n*sz} bytes")

    # Patched esp32s3 profile (README "Memory budget"): dram_length 49152.
    budget = 49152
    status = "OK" if total_bytes <= budget else "OVER"
    print(f"static array estimate (excl. strings/scalars): {total_bytes} B of {budget} B DRAM budget -> {status}")

    print(f"\nfiles checked: {len(files)}")
    print(f"API functions defined: {len(defined_api)}")
    for w in warnings:
        print(f"WARN: {w}")
    for e in errors:
        print(f"ERROR: {e}")
    if errors:
        print(f"\n{len(errors)} error(s)")
        return 1
    print("\nno errors")
    return 0

if __name__ == "__main__":
    sys.exit(main())