#include "pixel_model.h"
#include "../../../src/system/led_pixel_nrf_pwm.c"
#include "../../../src/system/led_hw.c"

const struct device host_device = {.id = 1};
static bool gate_configured;
static unsigned rises, cuts;

bool gpio_is_ready_dt(const struct gpio_dt_spec *gpio)
{
	assert(gpio->pin == 8 && gpio->port == &host_device);
	return true;
}

int gpio_pin_configure_dt(const struct gpio_dt_spec *gpio, int flags)
{
	assert(gpio_is_ready_dt(gpio) && flags == GPIO_OUTPUT_INACTIVE);
	gate_configured = true;
	return 0;
}

int gpio_pin_set_dt(const struct gpio_dt_spec *gpio, int value)
{
	assert(gpio_is_ready_dt(gpio) && gate_configured && phase == IDLE && low);
	if (value) {
		assert(!rail_on);
		rises++;
	} else {
		cuts++;
	}
	rail_on = value;
	settled = false;
	return 0;
}

int32_t k_msleep(int32_t ms)
{
	assert(rail_on && !settled && ms == 3);
	settled = true;
	return 0;
}

static void check_idle(unsigned count, uint32_t grb)
{
	assert(frames == count && wire_grb == grb);
	assert(phase == IDLE && low && !regs.ENABLE && regs.PSEL.OUT[0] == NRF_PWM_PIN_NOT_CONNECTED);
	regs.EVENTS_SEQEND[0] = regs.EVENTS_STOPPED = regs.EVENTS_LOOPSDONE = 1;
	regs.SHORTS = 0;
}

static void check_power(bool powered, int error)
{
	struct led_hardware_info info;
	led_hw_info(&info);
	assert(info.powered == powered && rail_on == powered && info.last_error == error);
}

static void test_transfers(void)
{
	for (fault = NORMAL; fault <= NO_EVENTS; ++fault) {
		unsigned before = frames;
		assert(led_pixel_pwm_set_rgb(0x01, 0x80, 0x42) == (fault ? -ETIMEDOUT : 0));
		check_idle(before + 1, 0x800142);
	}
	fault = NORMAL;
	unsigned before = frames;
	assert(led_pixel_pwm_set_rgb(0xfe, 0x7f, 0xbd) == 0);
	check_idle(before + 1, 0x7ffebd);
}

int main(void)
{
	memset(&regs, 0xff, sizeof(regs));
	regs.TASKS_SEQSTART[0] = regs.TASKS_STOP = 0;
	led_hw_init();
	assert(configured && gate_configured && low && reset_done == !INVERTED);
	assert(regs.SHORTS == PWM_SHORTS_SEQEND0_STOP_Msk);
	assert(ARRAY_SIZE(pixel_words) == (INVERTED ? 472 : 256));
	for (size_t i = 0; i < ARRAY_SIZE(pixel_words); ++i) {
		assert(pixel_words[i] == (INVERTED ? 0 : 0x8000));
	}
	check_power(false, 0);
	check_idle(0, 0);

	assert(led_hw_write(LED_ROLE_NEGATIVE, 10000, 10000, -1, NULL));
	check_power(true, 0);
	check_idle(1, 0x00ff00);
	assert(led_hw_write(LED_ROLE_NEGATIVE, 10000, 10000, -1, NULL));
	check_idle(1, 0x00ff00);

	struct led_fade_sample fade = {.source = 1, .slot = 1};
	assert(led_hw_write(LED_ROLE_LINK, 10000, 5000, -1, &fade));
	check_idle(2, 128);
	fade.slot++;
	fault = NO_SEQEND;
	assert(!led_hw_write(LED_ROLE_LINK, 10000, 5000, -1, &fade));
	check_idle(3, 127);
	check_power(false, -ETIMEDOUT);
	assert(rises == 1 && cuts == 1);
	fault = NORMAL;
	assert(led_hw_write(LED_ROLE_LINK, 10000, 5000, -1, &fade));
	check_idle(4, 127);
	check_power(true, 0);
	assert(led_hw_write(LED_ROLE_LINK, 10000, 5000, -1, &fade));
	check_idle(4, 127);
	assert(rises == 2);

	fault = NO_AUTO_STOP;
	assert(!led_hw_write(LED_ROLE_LINK, 10000, 0, -1, NULL));
	check_idle(5, 0);
	check_power(false, -ETIMEDOUT);
	assert(cuts == 2);

	fault = NORMAL;
	assert(led_hw_write(LED_ROLE_POSITIVE, 10000, 10000, -1, NULL));
	check_idle(6, 0xff0000);
	fault = NO_EVENTS;
	led_hw_off();
	check_idle(7, 0);
	check_power(false, -ETIMEDOUT);
	assert(rises == 3 && cuts == 3);

	fault = NORMAL;
	assert(led_hw_write(LED_ROLE_POSITIVE, 10000, 10000, -1, NULL));
	check_idle(8, 0xff0000);
	test_transfers();
	led_hw_off();
	check_idle(16, 0);
	check_power(false, 0);
	assert(rises == 4 && cuts == 4);
	return 0;
}
