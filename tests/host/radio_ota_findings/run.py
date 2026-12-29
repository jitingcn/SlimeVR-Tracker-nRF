#!/usr/bin/env python3
"""Exercise production radio init, deadlines, CRC16 and the SRAM copier handoff."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness/python'))
from c_extract import SourceBundle, esb_sources, extract_block as block, extract_declaration_from_files, extract_from_files

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("RADIO_OTA_SOURCE_ROOT", HERE.parents[2] / "src"))


def function(source, name):
    extract = extract_from_files if isinstance(source, SourceBundle) else block
    return extract(source, rf"^(?:static )?(?:bool|int64_t|uint16_t|int|void) {re.escape(name)}\([^;{{]*\)\s*\{{")


esb = esb_sources(primary=SRC / "connection/esb.c")
connection = (SRC / "connection/connection.c").read_text()
flash = (SRC / "system/esb_ota_flash.c").read_text()
header = (SRC / "system/esb_ota.h").read_text()
parts = [extract_declaration_from_files(esb, "wom_command"),
         function(esb, "esb_wom_reset"),
         function(esb, "esb_presence_reset"),
         function(esb, "esb_deinitialize"), function(esb, "esb_initialize"),
         function(connection, "connection_pose_paced"),
         connection[connection.index("#define INFO_INTERVAL_MS"):connection.index("#define COMPOSITE_LOOKAHEAD_MS")],
         function(connection, "connection_next_deadline_ms"),
         function(connection, "connection_idle_wait"),
         block(header, r"^struct bootloader_settings \{") + ";",
         "static struct bootloader_settings prepared_bl_settings; static bool bl_settings_prepared;",
         function(flash, "esb_ota_flash_compute_crc16_nordic"),
         function(flash, "esb_ota_flash_prepare_bootloader_settings")]
legacy = "uint16_t esb_ota_flash_compute_crc16_nordic(" in flash
if not legacy:
    copy_header = SRC / "system/ota_flash_copy.h"
    if copy_header.is_file():
        parts.append('#include "ota_flash_copy.h"')
    else:
        parts += [block(flash, r"^struct flash_copy_params \{", True),
                  "_Noreturn void ota_flash_copy_from_ram(const struct flash_copy_params *p);"]
    parts.append(function(flash, "esb_ota_flash_copy_and_reset"))
with tempfile.TemporaryDirectory(prefix="radio-ota-findings-") as directory:
    temporary = Path(directory)
    (temporary / "production.inc").write_text("\n\n".join(parts))
    for diagnostics, relay in ((0, 0), (1, 0), (0, 1)):
        binary = temporary / f"test-{diagnostics}-{relay}"
        command = shlex.split(os.environ.get("CC", "cc")) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
            "-g", "-O1", "-fsanitize=address,undefined", "-fno-pie", "-no-pie",
            f"-DLEGACY_CRC16={int(legacy)}",
            "-DCONFIG_CONNECTION_RAW_COLLECTION=1", "-DCONFIG_SENSOR_USE_MAGNETOMETER=1",
            "-I", str(temporary), "-I", str(SRC / "system"),
            str(HERE / "test.c"), "-o", str(binary)]
        if diagnostics:
            command.append("-DCONFIG_TDMA_DIAGNOSTICS=1")
        if relay:
            command.append("-DCONFIG_CONNECTION_RELAY=1")
        subprocess.run(command, check=True)
        cases = os.environ.get("RADIO_OTA_CASES", "init deadline crc16" + ("" if legacy else " copy")).split()
        for case in cases:
            subprocess.run([str(binary), case], check=True)
