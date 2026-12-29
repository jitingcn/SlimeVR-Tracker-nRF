#!/usr/bin/env python3
"""Exercise the real explicit heater-button owner and canonical admission."""
from pathlib import Path
import subprocess
import tempfile

from run import ROOT, HERE, build_harness
from c_extract import extract_declaration_from_files, extract_define_from_files, system_sources
from system_extract import system_function


def main():
    system = system_sources(ROOT)
    declarations = (
        "heater_button", "heated_button_cb", "heated_button_lock", "heated_button_edge",
        "heated_button_ready", "heated_button_handled", "heated_button_level", "heated_button_changed_at",
    )
    production = "\n".join((
        extract_define_from_files(system, "HEATED_BUTTON_EXISTS"),
        "#if HEATED_BUTTON_EXISTS",
        *(extract_declaration_from_files(system, name) for name in declarations),
        system_function(system, "heated_button_interrupt"),
        system_function(system, "sys_heated_button_init"),
        extract_declaration_from_files(system, "sys_heated_button_init"),
        system_function(system, "heated_button_poll"),
        "#endif",
    ))
    fixture = (HERE / "test_heated_button.c").read_text()
    with tempfile.TemporaryDirectory(prefix="heated-button-") as directory:
        for mode in ("p00", "p10", "sw1-only", "heater-only", "disabled"):
            main_source = fixture.replace("/* PRODUCTION_BUTTON */", production)
            main_source = (
                f"#define TEST_SW1 {int(mode in ('p00', 'sw1-only', 'disabled'))}\n"
                f"#define TEST_HEATER_ALIAS {int(mode in ('p00', 'heater-only', 'disabled'))}\n"
                f"#define TEST_HEAT {int(mode != 'disabled')}\n"
            ) + main_source
            executable = build_harness(Path(directory) / mode, main_source=main_source)
            subprocess.run([str(executable)], check=True)
            print(f"{mode}: actual button/admission checks passed", flush=True)


if __name__ == "__main__":
    main()
