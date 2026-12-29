#include "globals.h"
#include <assert.h>

#define DT_NODELABEL(label) label
#define DT_NODE_HAS_STATUS(node, status) CAT(node, CAT(_, status))
#define pwm0_reserved 1
#define GPIO_ACTIVE_LOW 1
#define DT_GPIO_FLAGS(node, prop) (INVERTED ? GPIO_ACTIVE_LOW : 0)
#define NRF_DT_GPIOS_TO_PSEL(node, prop) 36
#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define __aligned(n) __attribute__((aligned(n)))
#define NRF_PWM_PIN_NOT_CONNECTED UINT32_MAX
#define PWM_DECODER_MODE_Pos 8
#define PWM_SHORTS_SEQEND0_STOP_Msk BIT(0)
#define NRF_PWM0 (&regs)
enum { NRF_PWM_CLK_16MHz = 0, NRF_PWM_MODE_UP = 0, NRF_PWM_LOAD_COMMON = 0, NRF_PWM_STEP_AUTO = 0 };
enum { NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL,
       NRF_GPIO_PIN_S0S1, NRF_GPIO_PIN_NOSENSE };
typedef struct {
	uint32_t EVENTS_SEQEND[1], EVENTS_STOPPED, EVENTS_LOOPSDONE, TASKS_SEQSTART[1], TASKS_STOP;
	uint32_t ENABLE, SHORTS, DECODER, LOOP, MODE, PRESCALER, COUNTERTOP;
	struct { uint32_t OUT[1]; } PSEL;
	struct { uintptr_t PTR; uint32_t CNT, REFRESH, ENDDELAY; } SEQ[1];
} NRF_PWM_Type;

static NRF_PWM_Type regs;
static enum { INIT, IDLE, ARMED, TIMED_OUT, DONE } phase;
static enum { NORMAL, NO_SEQEND, LATE_STOP, NO_AUTO_STOP, NO_STOPPED, NO_EVENTS } fault;
static unsigned frames;
static bool low, configured, reset_done, rail_on, settled;
static uint32_t wire_grb;

static void nrf_gpio_pin_clear(unsigned pin)
{
	assert(pin == 36 && regs.ENABLE == 0);
	if (phase != INIT) {
		assert(phase == DONE && regs.PSEL.OUT[0] == NRF_PWM_PIN_NOT_CONNECTED);
		assert(!regs.TASKS_STOP && !regs.TASKS_SEQSTART[0]);
		phase = IDLE;
	}
	low = true;
}

static void nrf_gpio_cfg(unsigned pin, int dir, int input, int pull, int drive, int sense)
{
	assert(pin == 36 && low && !configured && dir == NRF_GPIO_PIN_DIR_OUTPUT);
	assert(input == NRF_GPIO_PIN_INPUT_DISCONNECT && pull == NRF_GPIO_PIN_NOPULL);
	assert(drive == NRF_GPIO_PIN_S0S1);
	assert(sense == NRF_GPIO_PIN_NOSENSE);
	configured = true;
	phase = IDLE;
}

static void k_busy_wait(unsigned us)
{
	assert(!INVERTED && configured && low && us == 320 && !reset_done);
	reset_done = true;
}

static void dma_barrier(void)
{
	assert(phase == IDLE && low && rail_on && settled);
	assert(regs.ENABLE == 1 && regs.PSEL.OUT[0] == 36);
	assert(!regs.TASKS_SEQSTART[0] && !regs.TASKS_STOP);
	assert(!regs.EVENTS_SEQEND[0] && !regs.EVENTS_STOPPED && !regs.EVENTS_LOOPSDONE);
	assert(!regs.PRESCALER && !regs.MODE && regs.COUNTERTOP == 23 && !regs.DECODER);
	assert(regs.SHORTS == PWM_SHORTS_SEQEND0_STOP_Msk);
	assert(!regs.LOOP && !regs.SEQ[0].REFRESH && !regs.SEQ[0].ENDDELAY);
	const uint16_t *words = (const uint16_t *)regs.SEQ[0].PTR;
	const unsigned lead = INVERTED ? 224 : 8;
	assert(words && !(regs.SEQ[0].PTR & 3));
	assert(regs.SEQ[0].CNT == lead + 24 + 224);
	wire_grb = 0;
	for (unsigned i = 0; i < regs.SEQ[0].CNT; ++i) {
		bool pin_starts_high = (words[i] & 0x8000) != 0;
		assert(pin_starts_high != INVERTED);
		unsigned compare = words[i] & 0x7fff;
		assert(compare < regs.COUNTERTOP);
		unsigned high_ps = compare * 62500;
		unsigned low_ps = (regs.COUNTERTOP - compare) * 62500;
		if (i < lead || i >= lead + 24) {
			assert(high_ps == 0 && low_ps == 1437500);
		} else if (high_ps == 750000) {
			assert(low_ps == 687500);
			wire_grb = (wire_grb << 1) | 1;
		} else {
			assert(high_ps == (INVERTED ? 312500 : 250000));
			assert(low_ps == (INVERTED ? 1125000 : 1187500));
			wire_grb <<= 1;
		}
	}
	phase = ARMED;
}
#define __DMB() dma_barrier()

static bool pwm_wait(uint32_t *event, unsigned us)
{
	assert(us == 2000 && regs.ENABLE == 1 && regs.PSEL.OUT[0] == 36);
	assert(event == &regs.EVENTS_STOPPED);
	if (phase == ARMED) {
		assert(regs.SHORTS == PWM_SHORTS_SEQEND0_STOP_Msk && !*event);
		assert(regs.TASKS_SEQSTART[0] == 1 && !regs.TASKS_STOP);
		regs.TASKS_SEQSTART[0] = 0;
		low = false;
		frames++;
		regs.EVENTS_SEQEND[0] = fault != NO_SEQEND && fault != NO_EVENTS;
		if (fault != NORMAL && fault != NO_SEQEND) {
			phase = TIMED_OUT;
			*event = fault == LATE_STOP;
			return false;
		}
		*event = 1;
	} else {
		assert(phase == TIMED_OUT && !regs.SHORTS && regs.TASKS_STOP == 1);
		assert(*event == (fault == LATE_STOP));
		regs.TASKS_STOP = 0;
		*event = fault == LATE_STOP || fault == NO_AUTO_STOP;
	}
	phase = DONE;
	return *event;
}
#define WAIT_FOR(expr, timeout, delay) pwm_wait(&(expr), timeout)
