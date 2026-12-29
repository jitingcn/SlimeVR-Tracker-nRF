#include "thread_priority.h"
#undef CONFIG_CLOCK_USE_LFXO
#undef CONFIG_CLOCK_USE_LF_SYNTH
#define CONFIG_CLOCK_USE_LFXO TEST_EXTERNAL
#define CONFIG_CLOCK_USE_LF_SYNTH (!TEST_EXTERNAL)
#define CONFIG_CLOCK_CONTROL_NRF 1
#define CLOCK_CONTROL_NRF_SUBSYS_HF 0
#define CONFIG_CUSTOMER_INFO 1
#define CUSTOMER_INFO_REPORT_LOG_SUMMARY 1
#define SYS_INIT(...)
#define ARG_UNUSED(x) ((void)(x))
#define K_MSEC(ms) (ms)
#define K_NO_WAIT 0
#define K_SEM_DEFINE(name, initial, max) int name = initial
#define ESB_ST_PAIRING 0
#define ONOFF_STATE_TO_ON 1
#define ONOFF_STATE_ON 2

typedef int atomic_t;
static int atomic_get(atomic_t *value) { return *value; }
static void atomic_dec(atomic_t *value) { --*value; }
static int esb_conn_state = ESB_ST_PAIRING;
static bool esb_is_idle(void) { return true; }
static bool connection_get_data_collection(void) { return false; }
static K_MUTEX_DEFINE(esb_radio_lock);
static bool radio_user_disabled, pairing_request;
static uint8_t paired_addr[8];
static int main_stage;
static void sys_reset_mode(uint8_t mode) { assert(mode == 7 && !main_stage); ++main_stage; }
static void customer_info_report(int report) { assert(main_stage == 1); ++main_stage; }
static void k_thread_priority_set(void *thread, int priority)
{
    assert(thread == k_current_get() && main_stage == 2 && priority == 11);
    assert(!clock_model.starts);
    ++main_stage;
}

static void esb_boot(void);
static void k_sem_give(int *sem) { assert(!*sem); ++*sem; }
static int k_sem_take(int *sem, int timeout)
{
    if (timeout == K_FOREVER) {
        assert(CONFIG_CLOCK_USE_LF_SYNTH && main_stage == 3 && !mutex_depth);
        if (!*sem) esb_boot();
        assert(*sem);
    } else {
        assert(timeout == 1000 || timeout == K_NO_WAIT);
    }
    if (!*sem) return -EAGAIN;
    --*sem;
    return 0;
}

enum hf_mode { READY_HF, FAIL_HF, REJECT_HF, TIMEOUT_HF, LATE_HF, FAILED_RELEASE_HF };
static enum hf_mode hf_mode;
static int requests, cancels, refs;
static struct onoff_manager { int unused; } manager;
struct onoff_client;
typedef void (*notify_fn)(struct onoff_manager *, struct onoff_client *, uint32_t, int);
struct onoff_client { notify_fn notify; };
static struct onoff_client *late_client;
static struct onoff_manager *z_nrf_clock_control_get_onoff(int subsystem) { return &manager; }
static void sys_notify_init_callback(notify_fn *notify, notify_fn callback) { *notify = callback; }
static int onoff_request(struct onoff_manager *mgr, struct onoff_client *client)
{
    assert(mgr == &manager && !refs && !late_client);
    if (!requests++) assert(mutex_depth == 2 && !irq_depth);
    if (hf_mode == REJECT_HF) return -EIO;
    if (hf_mode == READY_HF || hf_mode == FAIL_HF) {
        refs = hf_mode == READY_HF;
        client->notify(mgr, client, 0, refs ? 0 : -EIO);
    }
    return 0;
}
static int onoff_release(struct onoff_manager *mgr)
{
    assert(mgr == &manager && refs == 1);
    if (hf_mode == FAILED_RELEASE_HF) return -EIO;
    --refs;
    return ONOFF_STATE_ON;
}
static int onoff_cancel_or_release(struct onoff_manager *mgr, struct onoff_client *client)
{
    ++cancels;
    if (hf_mode == TIMEOUT_HF) return ONOFF_STATE_TO_ON;
    assert(hf_mode == LATE_HF || hf_mode == FAILED_RELEASE_HF);
    ++refs;
    if (hf_mode == LATE_HF) late_client = client;
    else client->notify(mgr, client, ONOFF_STATE_ON, 0);
    return onoff_release(mgr);
}
void clocks_stop(void);
#include "clock_boot.inc"

static void boot_case(enum hf_mode mode, bool disabled, bool shutdown, bool main_first)
{
    reset_clock(true, NRF_CLOCK_LFCLK_RC, false);
    host_clock_lfxo = CONFIG_CLOCK_USE_LFXO;
    radio_user_disabled = disabled;
    hf_mode = mode;
    main_stage = requests = cancels = refs = 0;
    clock_status = clocks_hf_owned = false;
    if (shutdown) clock_pre_shutdown();
    if (!main_first) esb_boot();
    assert(main_tail(7) == 0 && main_stage == 3);
    if (main_first && CONFIG_CLOCK_USE_LFXO) {
        assert(!requests && clock_model.active == NRF_CLOCK_LFCLK_XTAL);
        esb_boot();
    }
    bool requested = !disabled || CONFIG_CLOCK_USE_LF_SYNTH;
    bool ready = requested && mode == READY_HF;
    assert(requests == requested && !mutex_depth && !irq_depth);
    assert(cancels == (requested && mode >= TIMEOUT_HF));
    assert(clock_status == ready && refs == (ready || mode == FAILED_RELEASE_HF));
    assert(esb_clock_ready() == ready);
    bool switched = !shutdown && (CONFIG_CLOCK_USE_LFXO || ready);
    assert(esb_lfclk_switched_calls == switched);
    assert(clock_model.active == (!switched ? NRF_CLOCK_LFCLK_RC :
                                  host_clock_lfxo ? NRF_CLOCK_LFCLK_XTAL : NRF_CLOCK_LFCLK_SYNTH));
}

static void test_clock_boot(void)
{
    init_mutex(&esb_radio_lock);
    init_mutex(&clocks_start_lock);
    assert(clocks_init() == 0);
    boot_case(READY_HF, false, false, true);
    tx_clock_users = 1;
    esb_release_tx_clock(true);
    clocks_stop();
    assert(refs == CONFIG_CLOCK_USE_LF_SYNTH);
    boot_case(READY_HF, true, false, false);
    boot_case(READY_HF, false, true, false);
    boot_case(REJECT_HF, false, false, false);
    boot_case(FAIL_HF, false, false, true);
    boot_case(TIMEOUT_HF, false, false, false);
    hf_mode = READY_HF;
    assert(clocks_start() == 0 && refs == 1);
    boot_case(LATE_HF, false, false, false);
    assert(clocks_start() == -EAGAIN && requests == 1);
    late_client->notify(&manager, late_client, ONOFF_STATE_ON, 0);
    late_client = NULL;
    hf_mode = FAIL_HF;
    assert(clocks_start() == -EIO && !refs && !clock_status);
    if (!CONFIG_CLOCK_USE_LF_SYNTH) {
        boot_case(FAILED_RELEASE_HF, false, false, false);
        assert(clocks_start() == -EIO && requests == 1);
        hf_mode = READY_HF;
        clocks_stop();
        assert(!refs && clocks_start() == 0 && refs == 1);
        clocks_stop();
    }
}
