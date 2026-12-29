#!/usr/bin/env python3
"""Exercise the application Kconfig and retained-memory build constraints."""
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2]))
ZEPHYR = Path(os.environ.get("ZEPHYR_BASE", "/home/jiting/ncs/v3.4-branch/zephyr"))
CC = shlex.split(os.environ.get("CC", "cc"))

# The application sources its board/Zephyr definitions. Keep those unrelated
# definitions minimal while parsing the real application Kconfig and fragments.
ZEPHYR_STUB = """
config CRC
    bool
config CLOCK_CONTROL_NRF_K32SRC_RC_CALIBRATION
    bool "LF clock calibration"
    default y
config PWM
    bool
config NRFX_TIMER
    bool
config NRFX_GPPI
    bool
config SOC_NRF52833
    bool "nRF52833"
config LOG
    bool "Logging"
    default y
config LOG_MODE_DEFERRED
    bool "Deferred logging"
    default y
    depends on LOG
config LOG_FRONTEND
    bool "Log frontend"
config LOG_SPEED
    bool "Prefer performance over size"
    depends on LOG_MODE_DEFERRED && !LOG_FRONTEND
config LOG_MAX_LEVEL
    int "Maximal log level"
    depends on LOG
    default 4
    range 0 4
config LOG_BUFFER_SIZE
    int "Number of bytes dedicated for the logger internal buffer"
    depends on LOG_MODE_DEFERRED
    default 1024
config UDC_DRIVER
    bool "USB device controller driver"
config USB_DEVICE_STACK_NEXT
    bool "USB device stack"
config USBD_HID_SUPPORT
    bool "USB HID support"
config UART_CONSOLE
    bool "UART console"
config UDC_BUF_POOL_SIZE
    int
    depends on UDC_DRIVER
choice USBD_LOG_LEVEL_CHOICE
    bool "USB log"
config USBD_LOG_LEVEL_ERR
    bool "error"
endchoice
choice UDC_DRIVER_LOG_LEVEL_CHOICE
    bool "UDC log"
config UDC_DRIVER_LOG_LEVEL_ERR
    bool "error"
endchoice
choice USBD_CDC_ACM_LOG_LEVEL_CHOICE
    bool "CDC log"
config USBD_CDC_ACM_LOG_LEVEL_OFF
    bool "off"
endchoice
choice NRF_GRTC_TIMER_SOURCE
    bool "GRTC source"
config NRF_GRTC_TIMER_SOURCE_LFXO
    bool "lfxo"
config NRF_GRTC_TIMER_SOURCE_SYSTEM_LFCLK
    bool "system"
config NRF_GRTC_TIMER_SOURCE_LFLPRC
    bool "lprc"
endchoice
"""

STUBS = {
    "app_version.h": "",
    "fw_build_stamp.h": """
#define BUILD_YEAR 2026
#define BUILD_MONTH 1
#define BUILD_DAY 1
#define BUILD_HOUR 0
#define BUILD_MIN 0
#define BUILD_SEC 0
""",
    "zephyr/kernel.h": """
#include <stdint.h>
#define NRF_STATIC_ASSERT(expr, msg) _Static_assert(expr, msg)
#define K_MUTEX_DEFINE(name) int name
#define K_FOREVER 0
#define SYS_INIT(fn, level, priority)
static inline uint64_t k_uptime_ticks(void) { return 0; }
static inline int k_mutex_lock(int *m, int t) { (void)m; (void)t; return 0; }
static inline int k_mutex_unlock(int *m) { (void)m; return 0; }
""",
    "zephyr/devicetree.h": """
#define DT_NODE_HAS_STATUS_OKAY(node) 1
#define DT_ALIAS(node) 0
#define DT_PARENT(node) 0
#define DT_REG_ADDR(node) 0
""",
    "zephyr/drivers/retained_mem.h": "",
    "zephyr/sys/byteorder.h": """
static inline uint32_t sys_cpu_to_le32(uint32_t v) { return v; }
""",
    "zephyr/sys/crc.h": """
static inline uint32_t crc32_ieee(const uint8_t *p, size_t n) { (void)p; (void)n; return 0; }
""",
}


def expect(result, success, message):
    if (result.returncode == 0) != success:
        raise AssertionError(f"{message}: exit {result.returncode}\n{result.stdout}\n{result.stderr}")


def main():
    count = 0
    with tempfile.TemporaryDirectory(prefix="tracker-config-") as directory:
        temp = Path(directory)
        (temp / "Kconfig.zephyr").write_text(ZEPHYR_STUB)
        for path, contents in STUBS.items():
            target = temp / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(contents)
        env = os.environ.copy()
        env["srctree"] = str(temp)
        env["ZEPHYR_BASE"] = str(ZEPHYR)

        def config(name, assignments, success=True):
            nonlocal count
            fragment = temp / f"{name}.conf"
            output = temp / f"{name}.config"
            header = temp / f"{name}.h"
            listing = temp / f"{name}.list"
            fragment.write_text("".join(f"CONFIG_{key}={value}\n" for key, value in assignments.items()))
            result = subprocess.run([
                sys.executable, str(ZEPHYR / "scripts/kconfig/kconfig.py"),
                "--handwritten-input-configs", str(ROOT / "Kconfig"),
                str(output), str(header), str(listing), str(fragment),
            ], cwd=ROOT, env=env, text=True, capture_output=True)
            expect(result, success, name)
            if success:
                actual = output.read_text().splitlines()
                for key, value in assignments.items():
                    expected = f"CONFIG_{key}={value}" if value != "n" else f"# CONFIG_{key} is not set"
                    assert expected in actual, f"{name}: missing {expected}"
            count += 1
            return header

        def compile_retained(name, header, success):
            nonlocal count
            result = subprocess.run(CC + [
                "-std=c11", "-fsyntax-only", "-include", str(header),
                "-I", str(temp), "-I", str(ROOT / "src"), str(ROOT / "src/retained.c"),
            ], text=True, capture_output=True)
            expect(result, success, name)
            count += 1

        header = config("defaults", {})
        defaults_text = header.read_text()
        assert "#define CONFIG_SENSOR_REST_FIFO_MAX_MS 0" in defaults_text
        for maximum in (16, 24):
            config(f"rest-fifo-{maximum}", {"SENSOR_REST_FIFO_MAX_MS": maximum})
        for maximum in (-1, 25):
            config(f"rest-fifo-{maximum}", {"SENSOR_REST_FIFO_MAX_MS": maximum}, success=False)
        assert "CONFIG_CLOCK_CONTROL_NRF_K32SRC_RC_CALIBRATION" not in defaults_text
        assert "#define CONFIG_LOG_SPEED 1" in defaults_text
        assert "#define CONFIG_LOG_MAX_LEVEL 4" in defaults_text
        assert "#define CONFIG_LOG_BUFFER_SIZE 8192" in defaults_text
        nrf52833 = config("nrf52833-log-defaults", {"SOC_NRF52833": "y"}).read_text()
        assert "CONFIG_LOG_SPEED" not in nrf52833
        assert "#define CONFIG_LOG_MAX_LEVEL 3" in nrf52833
        assert "#define CONFIG_LOG_BUFFER_SIZE 4096" in nrf52833
        config("nrf52833-log-override", {"SOC_NRF52833": "y", "LOG_SPEED": "y", "LOG_MAX_LEVEL": 4, "LOG_BUFFER_SIZE": 8192})
        log_off = config("log-disabled", {"LOG": "n"}).read_text()
        assert "CONFIG_LOG_SPEED" not in log_off
        assert "CONFIG_LOG_MAX_LEVEL" not in log_off
        assert "CONFIG_LOG_BUFFER_SIZE" not in log_off
        non_deferred = config("log-non-deferred", {"LOG_MODE_DEFERRED": "n"}).read_text()
        assert "CONFIG_LOG_SPEED" not in non_deferred
        assert "#define CONFIG_LOG_MAX_LEVEL 4" in non_deferred
        assert "CONFIG_LOG_BUFFER_SIZE" not in non_deferred
        non_deferred_833 = config("log-non-deferred-833", {"SOC_NRF52833": "y", "LOG_MODE_DEFERRED": "n"}).read_text()
        assert "CONFIG_LOG_SPEED" not in non_deferred_833
        assert "#define CONFIG_LOG_MAX_LEVEL 3" in non_deferred_833
        assert "CONFIG_LOG_BUFFER_SIZE" not in non_deferred_833
        udc_cdc = config("udc-cdc-pool", {"UDC_DRIVER": "y"}).read_text()
        assert "#define CONFIG_UDC_BUF_POOL_SIZE 2048" in udc_cdc
        udc_hid = config("udc-hid-pool", {
            "UDC_DRIVER": "y",
            "USB_DEVICE_STACK_NEXT": "y",
            "USBD_HID_SUPPORT": "y",
            "UART_CONSOLE": "y",
            "CONNECTION_OVER_HID": "y",
        }).read_text()
        assert "#define CONFIG_UDC_BUF_POOL_SIZE 4096" in udc_hid
        frontend = config("log-frontend", {"LOG_FRONTEND": "y"}).read_text()
        assert "CONFIG_LOG_SPEED" not in frontend
        assert "#define CONFIG_LOG_MAX_LEVEL 4" in frontend
        frontend_833 = config("log-frontend-833", {"SOC_NRF52833": "y", "LOG_FRONTEND": "y"}).read_text()
        assert "CONFIG_LOG_SPEED" not in frontend_833
        assert "#define CONFIG_LOG_MAX_LEVEL 3" in frontend_833
        synth = config("lfclk-synth", {"CLOCK_USE_LFXO": "n"}).read_text()
        assert "#define CONFIG_CLOCK_USE_LF_SYNTH 1" in synth
        assert "CONFIG_CLOCK_CONTROL_NRF_K32SRC_RC_CALIBRATION" not in synth
        rc_only = config("lfclk-rc-only", {"CLOCK_USE_LFXO": "n", "CLOCK_USE_LF_SYNTH": "n"}).read_text()
        assert "#define CONFIG_CLOCK_CONTROL_NRF_K32SRC_RC_CALIBRATION 1" in rc_only
        config("rc-calibration-override", {"CLOCK_CONTROL_NRF_K32SRC_RC_CALIBRATION": "y"})
        compile_retained("default retained data", header, True)
        for name in ("BATTERY_NO_MAPPING", "BATTERY_USE_REG_LDO_MAPPING", "BATTERY_USE_REG_BUCK_MAPPING"):
            config(name, {name: "y"})
        for value in (0, 100):
            config(f"rf-{value}", {"RADIO_RF_CHANNEL": value})
        for value in (-1, 101):
            config(f"rf-{value}", {"RADIO_RF_CHANNEL": value}, False)
        for key, maximum in (
            ("SENSOR_ACCEL_ODR", 200),
            ("SENSOR_GYRO_ODR", 3200),
            ("SENSOR_MAG_ODR", 400),
            ("SENSOR_POLY_STEPS_PER_DEGREE", 2147483647),
        ):
            for value in (1, maximum):
                config(f"{key}-{value}", {key: value})
            for value in (0, -1, maximum + 1):
                config(f"{key}-{value}", {key: value}, False)
        for name, minimum, maximum, valid in (
            ("adjacent", 0, 1, True),
            ("negative-adjacent", -10, -9, True),
            ("equal", 10, 10, False),
            ("reversed", 11, 10, False),
        ):
            header = config(name, {"SENSOR_POLY_TEMP_MIN": minimum, "SENSOR_POLY_TEMP_MAX": maximum})
            compile_retained(name, header, valid)
        header = config("tcal-disabled", {"SENSOR_USE_TCAL": "n"})
        compile_retained("tcal disabled", header, True)
        header = config("oversized-retained", {"SENSOR_POLY_TEMP_MIN": 10, "SENSOR_POLY_TEMP_MAX": 150})
        compile_retained("oversized retained data", header, False)
    print(f"Configuration invariant checks passed: {count}")


if __name__ == "__main__":
    main()
