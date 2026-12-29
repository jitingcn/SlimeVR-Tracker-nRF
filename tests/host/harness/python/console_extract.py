"""Extract the production command table and feedback classifier for host workers."""
import re

from c_extract import (
    CONSOLE_FILES,
    extract_declaration_from_files,
    extract_define_from_files,
    extract_from_files,
    extract_match_from_files,
    extract_typedef_from_files,
)


def console_function(source, name):
    return extract_from_files(
        source, rf"^(?:static\s+)?(?:void|bool|int)\s+{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{"
    )


def console_reset_state(source):
    return "\n".join((
        extract_from_files(source, r"^enum console_reset_target\s*\{", semicolon=True),
        extract_declaration_from_files(source, "console_reset_armed"),
    ))


def console_editor(source):
    parts = [extract_declaration_from_files(source, name) for name in (
        "console_uart_dev", "console_command_session", "console_command_loss_generation")]
    parts += [
        "#if USB_CONSOLE_IS_CDC",
        extract_match_from_files(source, r"^static struct k_thread console_thread_id\s*;"),
        extract_declaration_from_files(source, "console_thread_stack"),
        extract_declaration_from_files(source, "console_thread_started"),
        "#endif",
    ]
    parts += [extract_define_from_files(source, name) for name in (
        "CONSOLE_LINE_QUEUE_DEPTH", "CONSOLE_ECHO_BUFFER_SIZE", "CONSOLE_INPUT_DRAIN_MAX",
        "CONSOLE_LINE_MAX_LEN")]
    parts += [
        extract_match_from_files(source, r"^BUILD_ASSERT\(\s*CONSOLE_LINE_MAX_LEN\b[^;{}]*\)\s*;"),
        extract_from_files(source, r"^struct console_line_message\s*\{", semicolon=True),
        extract_from_files(source, r"^enum console_escape_state\s*\{", semicolon=True),
        extract_from_files(source, r"^struct console_input_state\s*\{", semicolon=True),
    ]
    if not source.has(r"^(?:static\s+)?K_MSGQ_DEFINE\(\s*console_line_msgq\s*,"):
        parts.append(extract_declaration_from_files(source, "_k_fifo_buf_console_line_msgq"))
    parts += [
        extract_declaration_from_files(source, "console_line_msgq"),
        "#if CONFIG_SENSOR_USE_TCAL",
        extract_declaration_from_files(source, "console_input_wake"),
        "#endif",
        extract_declaration_from_files(source, "console_input"),
    ]
    parts += [console_function(source, name) for name in (
        "console_echo_has_data_locked", "console_echo_put_locked", "console_echo_text_locked",
        "console_echo_cursor_locked", "console_reset_line_locked", "console_drop_queued_lines_locked",
        "console_finish_line_locked", "console_insert_char_locked", "console_delete_at_cursor_locked",
        "console_move_home_locked", "console_move_end_locked", "console_apply_escape_locked",
        "console_handle_escape_locked", "console_input_byte_locked", "console_echo_flush",
        "console_uart_irq", "console_drain_uart_locked", "console_input_install", "console_line_is_current")]
    return "\n\n".join(parts)


def console_table(source, handlers, fallback="console_unrelated_command"):
    callback = extract_typedef_from_files(source, "console_cmd_fn")
    feedback = extract_from_files(source, r"^enum console_feedback_class\s*\{", semicolon=True)
    command = extract_from_files(source, r"^struct console_cmd\s*\{", semicolon=True)
    table = extract_declaration_from_files(source, "console_cmds")
    names = set(re.findall(r'\{"[^"]+",\s*(console_cmd_\w+)', table))
    redirects = [f"#define {name} {fallback}" for name in sorted(names - set(handlers))]
    lookup = extract_from_files(source, r"^(?:static )?const struct console_cmd \*console_find_command\([^;{]*\)\s*\{")
    classify = console_function(source, "console_command_mutates")
    parts = [callback, feedback, command, *redirects, table, lookup, classify]
    if any(path.name in CONSOLE_FILES[1:] for path in source):
        parts += [
            extract_from_files(source, r"^struct console_line\s*\{", semicolon=True),
            console_function(source, "console_execute_line"),
        ]
    return "\n\n".join(parts)
