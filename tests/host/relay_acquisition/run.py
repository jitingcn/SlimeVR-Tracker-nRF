"""Run the real connection control_frame branch through repeated grantless RX."""
from pathlib import Path
import sys,os,shlex,subprocess,tempfile
root=Path(os.environ.get('SOURCE_ROOT',Path(__file__).resolve().parents[3]))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'harness/python'))
from c_extract import esb_sources, extract_block, extract_from_files
src=(root/'src/connection/connection.c').read_text();src=src[src.index('static void connection_thread(void)\n{'):]
branch=extract_block(src,r'^\s*if \(control_frame\)\s*\{')
esb_src=esb_sources(root)
acq_sleep=(
 '#define RELAY_LAYOUT_GRANT_MS 3000U\n'
 '#define RELAY_ACQ_BACKOFF_INIT_MS 5U\n'
 '#define RELAY_ACQ_BACKOFF_MAX_MS 10U\n'
 '#define RELAY_ACQ_LEASE_MARGIN_MS 15U\n'
 '#define MIN(a,b) ((a)<(b)?(a):(b))\n'
 'static uint32_t layout_confirm_time, now_ms, control_acquisition_backoff_ms;\n'
 'static uint32_t k_uptime_get_32(void) { return now_ms; }\n'
 + extract_from_files(esb_src, r'^uint32_t esb_relay_acquisition_sleep_ms\([^;{]*\)\s*\{')
)
prefix=r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#define ESB_PING_LEN 16
struct {unsigned due,attempts,queue_ok,queue_fail;} ping_sched_stats;
static unsigned iterations,serviced,sleeps,workers,last_sleep_ms;
static unsigned grant_at;
static bool received;
static bool esb_relay_control_window(uint32_t t) {(void)t;return received;}
static bool relay_next_maintenance(uint32_t *t) {(void)t;return false;}
static bool relay_next_repair(uint32_t *t,uint8_t *slot) {(void)t;(void)slot;return false;}
static void ping_build(uint8_t *p) {(void)p;}
static void atomic_inc(unsigned *p) {(*p)++;}
static void ping_stats_attempt(uint32_t n) {(void)n;}
static int esb_write_maintenance(uint8_t *p) {(void)p;return 0;}
static int esb_write_relay(void) {return 0;}
static void relay_control_serviced(void) {serviced++;}
static bool esb_layout_granted(void) {return iterations>=grant_at;}
''' + acq_sleep + r'''
static void k_msleep(unsigned ms) {
 assert(ms>=1 && ms<=RELAY_ACQ_BACKOFF_MAX_MS && serviced==iterations);
 last_sleep_ms=ms;sleeps++;workers++;
}
static void run(unsigned count,unsigned grant,bool rx) {
 serviced=sleeps=workers=last_sleep_ms=0;grant_at=grant;received=rx;
 control_acquisition_backoff_ms=0;layout_confirm_time=0;now_ms=0;
 for(iterations=1;iterations<=count;iterations++) {
  bool control_frame=true;uint32_t target=0;int64_t now=0;
'''
test=r'''
 }
 assert(serviced==count);
}
int main(void) {
 /* A joiner can fail indefinitely; every attempt must let other owners run,
  * backing off from 5 ms to 10 ms while remaining lease allows. */
 run(1,20001,false);assert(workers==1 && sleeps==1 && last_sleep_ms==5);
 run(20000,20001,false);assert(workers==20000 && sleeps==20000 && last_sleep_ms==10);
 /* Remaining lease clips backoff before lease expiry. */
 control_acquisition_backoff_ms=10;layout_confirm_time=100;now_ms=100+RELAY_LAYOUT_GRANT_MS-20;
 assert(esb_relay_acquisition_sleep_ms(false)==5);
 now_ms=100+RELAY_LAYOUT_GRANT_MS-15;
 assert(esb_relay_acquisition_sleep_ms(false)==1);
 /* A usable control frame can still exclude this member: acquisition resets backoff and yields 1 ms. */
 run(10,11,true);assert(sleeps==10 && last_sleep_ms==1);
 /* A failed normal control frame uses existing TDMA scheduling, without a new delay. */
 run(10,1,false);assert(sleeps==0);
 run(10,1,true);assert(sleeps==0);
 /* The first granting control frame immediately restores ordinary timing. */
 run(10,3,true);assert(sleeps==2 && last_sleep_ms==1);
 return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.c').write_text(prefix+branch+test)
 subprocess.run(shlex.split(os.environ.get('CC','cc'))+['-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',str(p/'test.c'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('connection acquisition scheduling: PASS')
