"""Production HFXO state and startup shared by the host and native_sim fixtures."""
from c_extract import (
    extract_declaration_from_files,
    extract_from_files,
    extract_match,
    extract_match_from_files,
)


def clock_section(esb):
    def declaration(name):
        return extract_declaration_from_files(esb, name)

    def function(name):
        return extract_from_files(esb, rf'^(?:static\s+)?(?:int|void|bool)\s+{name}\s*\([^;{{}}]*\)\s*\{{')

    control = extract_match_from_files(esb, r'^#if defined\(CONFIG_CLOCK_CONTROL_NRF\)[ \t]*$')
    synth = extract_match_from_files(
        esb, r'^#if CONFIG_CLOCK_USE_LF_SYNTH && !CONFIG_CLOCK_USE_LFXO[ \t]*$'
             r'(?=\s*static\s+K_SEM_DEFINE\(boot_hfxo_done\b)')
    fallback = extract_match_from_files(esb, r'^#else\s+BUILD_ASSERT\(false,\s*\);\s*#endif\b')
    return '\n'.join((
        declaration('clock_status'),
        declaration('tx_clock_users'),
        function('esb_clock_ready'),
        function('esb_tx_clock_in_use'),
        '#if defined(CONFIG_SOC_SERIES_NRF54L)',
        function('esb_clock_started_locked'),
        '#endif',
        function('esb_release_tx_clock'),
        control,
        declaration('clk_mgr'),
        declaration('clocks_start_lock'),
        declaration('clocks_start_sem'),
        declaration('clocks_start_client'),
        declaration('clocks_start_result'),
        declaration('clocks_notify_pending'),
        declaration('clocks_stop_generation'),
        declaration('clocks_hf_owned'),
        function('clocks_start_complete'),
        synth,
        declaration('boot_hfxo_done'),
        declaration('boot_hfxo_ready'),
        function('esb_boot_hfxo_complete'),
        function('esb_wait_boot_hfxo'),
        '#endif',
        function('clocks_init'),
        declaration('clocks_init'),
        function('clocks_start'),
        function('clocks_stop'),
        fallback,
    ))


def boot_section(owner):
    return extract_match(
        owner, r'^[ \t]*k_mutex_lock\(&esb_radio_lock,\s*K_FOREVER\);'
               r'(?s:.*?)(?=^[ \t]*while\s*\(\s*1\s*\)\s*\{)')
