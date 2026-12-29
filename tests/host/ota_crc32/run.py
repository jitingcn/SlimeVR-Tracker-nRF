#!/usr/bin/env python3
"""Exercise actual flash CRC, VERIFY and ACTIVATE bodies with injected flash I/O.

OTA_SOURCE_ROOT selects a saved src tree; OTA_LEGACY_CRC32=1 supports replaying
pre-fix source with its old helper signature. No production logic is rewritten.
"""

import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import extract_block as block

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("OTA_SOURCE_ROOT", HERE.parents[2] / "src"))


def function(source, name):
    return block(source, rf"^(?:static )?(?:int|uint8_t|uint32_t|bool|void) {re.escape(name)}\([^;{{]*\)\s*\{{")


ota = (SRC / "system/esb_ota.c").read_text()
flash = (SRC / "system/esb_ota_flash.c").read_text()
header = (SRC / "system/esb_ota.h").read_text()
parts = ["\n".join(re.findall(r"^#define OTA_.*$", header, re.MULTILINE)),
         block(ota, r"^enum ota_state \{", True),
         block(ota, r"^struct ota_context \{", True),
         "static struct ota_context ota;", "static atomic_t ota_reboot_pending;",
         "static atomic_t ota_abort_requested;",
         function(flash, "esb_ota_flash_erase_page"),
         function(flash, "esb_ota_flash_verify_page"),
         function(flash, "esb_ota_flash_write_page"),
         function(flash, "esb_ota_flash_compute_crc32")]
parts.extend(re.findall(r"^static (?:struct led_token ota_feedback|uint32_t ota_feedback_revision|bool ota_feedback_terminal|enum led_semantic ota_feedback_state);", ota, re.MULTILINE))
if "static void ota_abort_reserved(void)\n{" in ota:
    parts.append(function(ota, "ota_abort_reserved"))
for name in ("esb_ota_get_status", "esb_ota_is_active", "ota_update_led", "esb_ota_handle_verify",
             "ota_activate_impl", "esb_ota_handle_activate"):
    parts.append(function(ota, name))

with tempfile.TemporaryDirectory(prefix="tracker-ota-crc32-") as directory:
    temporary = Path(directory)
    (temporary / "globals.h").touch()
    (temporary / "production.inc").write_text("\n\n".join(parts))
    # Independent known vectors check the host CRC primitive, including chunking.
    vectors = f"#define LONG_IMAGE_CRC UINT32_C(0x{zlib.crc32(bytes([0xFF]) * 4100):08x})\n"
    (temporary / "vectors.h").write_text(vectors)
    for mcuboot in (1, 0):
        binary = temporary / f"ota-crc32-{mcuboot}"
        command = shlex.split(os.environ.get("CC", "cc")) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-g", "-O1",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
            f"-DOTA_USE_MCUBOOT={mcuboot}",
            "-DOTA_USES_STAGING=1",
            f"-DOTA_LEGACY_CRC32={int(os.environ.get('OTA_LEGACY_CRC32', '0'))}",
            "-I", str(temporary), "-I", str(SRC), str(HERE / "test_ota_crc32.c"),
            "-o", str(binary),
        ]
        subprocess.run(command, check=True)
        subprocess.run([str(binary)], check=True)
