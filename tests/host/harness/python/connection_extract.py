"""Connection state and production bodies shared by host fixtures."""
import re

from c_extract import (
    extract_declaration_from_files as declaration,
    extract_define_from_files as define,
    extract_from_files,
    extract_match_from_files,
)


def connection_function(sources, name):
    return extract_from_files(
        sources,
        r"^(?:static\s+)?(?:inline\s+)?(?:const\s+)?"
        r"(?:void|bool|int|u?int(?:8|16|32|64)_t|struct\s+\w+)(?:\s+|\s*\*\s*)"
        rf"{re.escape(name)}\s*\([^;{{}}]*\)\s*\{{",
    )


def raw_scratch(sources):
    return "\n".join((
        declaration(sources, "raw_ota_scratch"),
        declaration(sources, "raw_ota_scratch_owner"),
        declaration(sources, "raw_ring_valid_bits"),
        connection_function(sources, "raw_ring_get"),
        connection_function(sources, "raw_ring_store"),
        declaration(sources, "raw_retx"),
        connection_function(sources, "connection_request_raw_retransmit"),
    ))


def telemetry(sources):
    return "\n".join((
        define(sources, "INFO_INTERVAL_MS"),
        define(sources, "INFO_BURST_INTERVAL_MS"),
        define(sources, "INFO_BURST_COUNT"),
        declaration(sources, "info_burst_remaining"),
        connection_function(sources, "connection_request_info_burst"),
        connection_function(sources, "connection_rest_pacing"),
        "#if CONFIG_SENSOR_USE_MAGNETOMETER",
        connection_function(sources, "connection_mag_interval_ms"),
        "#endif",
        extract_from_files(sources, r"^struct\s+telemetry_pacing\s*\{", semicolon=True),
        connection_function(sources, "connection_telemetry_pacing"),
        define(sources, "COMPOSITE_LOOKAHEAD_MS"),
        connection_function(sources, "telemetry_soon"),
    ))


def suppression(sources):
    return "\n".join((
        declaration(sources, "ota_suppress_lock"),
        declaration(sources, "ota_suppressed"),
        declaration(sources, "ota_suppress_start_time"),
        define(sources, "OTA_SUPPRESS_TIMEOUT_MS"),
        connection_function(sources, "connection_set_ota_suppressed"),
        connection_function(sources, "connection_get_ota_suppressed"),
        connection_function(sources, "connection_ota_suppression_active"),
    ))


def composite_limit(sources):
    # Count the two mutually exclusive definitions as one, but reject any additional definition.
    macro = r"^[ \t]*#[ \t]*define[ \t]+COMPOSITE_MAX_SUB_DATA\b[^\r\n]*"
    guard = r"^#[ \t]*if\s+defined\s*\(\s*CONFIG_CONNECTION_RELAY\s*\)"
    pair = rf"{guard}\s+{macro}\s+#[ \t]*else\s+{macro}\s+#[ \t]*endif\b"
    limit = extract_match_from_files(sources, rf"{pair}|{macro}")
    if not re.match(guard, limit):
        raise ValueError("Expected both relay and direct COMPOSITE_MAX_SUB_DATA definitions")
    return limit
