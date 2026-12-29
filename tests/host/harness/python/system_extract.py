import re

from c_extract import extract_declaration_from_files, extract_define_from_files, extract_from_files


def system_function(sources, name):
    return extract_from_files(
        sources,
        r"^(?:static\s+)?(?:inline\s+)?(?:void|bool|int|int64_t|uint8_t|uint32_t)"
        rf"\s+{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{",
    )


def button_control(sources, *, include_isr):
    control_guard = "#if BUTTON_EXISTS || HEATED_BUTTON_EXISTS || USB_DEVICE_ENABLED"
    parts = [
        control_guard,
        extract_define_from_files(sources, "CONTROL_BUTTON"),
        extract_define_from_files(sources, "CONTROL_USB"),
        extract_declaration_from_files(sources, "control_events"),
        "#if USB_DEVICE_ENABLED",
        system_function(sources, "sys_control_usb_wake"),
        "#endif",
        "#endif",
        "#if BUTTON_EXISTS",
    ]
    if include_isr:
        parts.append(system_function(sources, "button_interrupt_handler"))
    parts.extend((
        system_function(sources, "button_release_consume"),
        system_function(sources, "button_press_cancel"),
        system_function(sources, "button_status_clear_if_idle"),
        "#endif",
        extract_from_files(sources, r"^struct\s+button_exit\s*\{", semicolon=True),
        system_function(sources, "earlier_deadline"),
        system_function(sources, "button_exit_begin"),
        system_function(sources, "button_exit_step"),
        "#if BUTTON_EXISTS",
        extract_from_files(sources, r"^struct\s+button_state\s*\{", semicolon=True),
        system_function(sources, "button_poll"),
        "#endif",
        control_guard,
        system_function(sources, "control_thread"),
        "#endif",
    ))
    return "\n".join(parts) + "\n"
