"""Extract the production clock section and SDK power functions for native_sim."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'host/harness/python'))
from c_extract import SourceBundle, esb_sources, extract_declaration_from_files, extract_from_files, extract_match
from esb_extract import boot_section, clock_section

esb_path, main_path, power_path, dest = map(Path, sys.argv[1:])
esb = esb_sources(primary=esb_path)
power = SourceBundle([power_path])


def function(sources, name):
    return extract_from_files(sources, rf'^(?:static\s+)?(?:int|void)\s+{name}\s*\([^;{{}}]*\)\s*\{{')


clock = function(esb, 'esb_signal_wake') + '\n\n' + clock_section(esb) + '\n'
pair_body = function(esb, 'esb_pair')
response_wait = r'k_msleep\s*\(\s*60\s*\+\s*\(\s*k_cycle_get_32\(\)\s*%\s*23\s*\)\s*\)\s*;'
pair_steps = extract_match(
    pair_body, r'^[ \t]*atomic_inc\(&tx_clock_users\)\s*;(?s:.*?)'
               + response_wait + r'\s*atomic_dec\(&tx_clock_users\)\s*;')
boot = boot_section(function(esb, 'esb_thread'))
main = function([main_path], 'main')
lf_tail = extract_match(main, r'^#if CONFIG_CLOCK_USE_LFXO \|\| CONFIG_CLOCK_USE_LF_SYNTH(?s:.*)\Z')
radio = '\n\n'.join(function(esb, name) for name in (
    'esb_deinitialize', 'esb_user_set_enabled', 'esb_write', 'esb_write_ping'))

counter = extract_declaration_from_files(power, 'm_power_mode_refs')
power_funcs = counter + '\n\n' + '\n\n'.join(
    function(power, name) for name in ('nrfx_power_constlat_mode_request', 'nrfx_power_constlat_mode_free'))
(dest / 'tracker_clock.inc').write_text(clock)
(dest / 'tracker_pair_gate.inc').write_text(
    'static void pairing_clock_gate(void)\n{\n'
    '    k_mutex_lock(&esb_radio_lock, K_FOREVER);\n'
    '    do {\n' + pair_steps + '\n    } while (0);\n'
    '    k_mutex_unlock(&esb_radio_lock);\n}\n')
(dest / 'tracker_boot.inc').write_text(
    'static void boot_clock_request(void)\n{\n' + boot + '}\n'
    'static int boot_main_tail(void)\n{\n' + lf_tail + '\n')
(dest / 'tracker_radio.inc').write_text(radio + '\n')
(dest / 'nrfx_power.inc').write_text(power_funcs + '\n')
for path in (*esb, power_path):
    print(f'SOURCE {path}', flush=True)
