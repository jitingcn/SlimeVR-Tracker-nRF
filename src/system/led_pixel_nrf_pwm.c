#include "led_pixel_nrf_pwm.h"

#if LED_PIXEL_PWM
#include <errno.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_pwm.h>
#include <soc.h>
#include <zephyr/dt-bindings/gpio/gpio.h>
#include <zephyr/kernel.h>

BUILD_ASSERT(DT_NODE_HAS_STATUS(DT_NODELABEL(pwm0), reserved),
	     "The WS2812 pixel requires exclusive use of PWM0");

#define PIXEL_PIN NRF_DT_GPIOS_TO_PSEL(DT_PATH(zephyr_user), led_pixel_gpios)
#define PIXEL_INVERTED (DT_GPIO_FLAGS(DT_PATH(zephyr_user), led_pixel_gpios) & GPIO_ACTIVE_LOW)
#define PIXEL_IDLE (PIXEL_INVERTED ? 0 : BIT(15))
#define PIXEL_T0_TICKS (PIXEL_INVERTED ? 5 : 4)
#define PIXEL_T1_TICKS 12
#define PIXEL_LEAD_WORDS (PIXEL_INVERTED ? 224 : 8)
#define PIXEL_BITS 24
#define PIXEL_RESET_WORDS 224
#define PIXEL_TIMEOUT_US 2000

/* PWM ignores ENDDELAY on the final sequence. Idle words latch the frame. */
static uint16_t pixel_words[PIXEL_LEAD_WORDS + PIXEL_BITS + PIXEL_RESET_WORDS] __aligned(4);

void led_pixel_pwm_init(void)
{
	NRF_PWM_Type *pwm = NRF_PWM0;

	pwm->ENABLE = 0;
	nrf_gpio_pin_clear(PIXEL_PIN);
	nrf_gpio_cfg(PIXEL_PIN, NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_DISCONNECT,
		     NRF_GPIO_PIN_NOPULL, NRF_GPIO_PIN_S0S1, NRF_GPIO_PIN_NOSENSE);

	pwm->PRESCALER = NRF_PWM_CLK_16MHz;
	pwm->MODE = NRF_PWM_MODE_UP;
	pwm->COUNTERTOP = 23;
	pwm->DECODER = NRF_PWM_LOAD_COMMON | (NRF_PWM_STEP_AUTO << PWM_DECODER_MODE_Pos);
	pwm->SHORTS = PWM_SHORTS_SEQEND0_STOP_Msk;
	pwm->LOOP = 0;
	pwm->SEQ[0].REFRESH = 0;
	pwm->SEQ[0].ENDDELAY = 0;

	/* Inverted reset words are already zero in BSS. Direct DIN starts with a low reset. */
	if (!PIXEL_INVERTED) {
		for (size_t i = 0; i < ARRAY_SIZE(pixel_words); i++) {
			pixel_words[i] = PIXEL_IDLE;
		}
		k_busy_wait(320);
	}
}

int led_pixel_pwm_set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
	NRF_PWM_Type *pwm = NRF_PWM0;
	uint32_t grb = ((uint32_t)green << 16) | ((uint32_t)red << 8) | blue;

	for (size_t i = 0; i < PIXEL_BITS; i++) {
		uint16_t ticks = (grb & BIT(PIXEL_BITS - 1 - i)) ? PIXEL_T1_TICKS : PIXEL_T0_TICKS;
		pixel_words[PIXEL_LEAD_WORDS + i] = PIXEL_IDLE | ticks;
	}

	pwm->EVENTS_SEQEND[0] = 0;
	pwm->EVENTS_STOPPED = 0;
	pwm->EVENTS_LOOPSDONE = 0;
	pwm->SHORTS = PWM_SHORTS_SEQEND0_STOP_Msk;
	pwm->PSEL.OUT[0] = PIXEL_PIN;
	pwm->SEQ[0].PTR = (uintptr_t)pixel_words;
	pwm->SEQ[0].CNT = ARRAY_SIZE(pixel_words);
	pwm->ENABLE = 1;
	__DMB();
	pwm->TASKS_SEQSTART[0] = 1;

	bool stopped = WAIT_FOR(pwm->EVENTS_STOPPED, PIXEL_TIMEOUT_US, (void)0);
	bool sent = pwm->EVENTS_SEQEND[0] != 0;
	if (!stopped) {
		pwm->SHORTS = 0;
		pwm->TASKS_STOP = 1;
		(void)WAIT_FOR(pwm->EVENTS_STOPPED, PIXEL_TIMEOUT_US, (void)0);
	}
	pwm->ENABLE = 0;
	pwm->PSEL.OUT[0] = NRF_PWM_PIN_NOT_CONNECTED;
	nrf_gpio_pin_clear(PIXEL_PIN);
	return sent && stopped ? 0 : -ETIMEDOUT;
}
#endif
