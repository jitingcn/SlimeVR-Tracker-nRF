#ifndef SLIMENRF_SYSTEM_LED_PIXEL_NRF_PWM_H
#define SLIMENRF_SYSTEM_LED_PIXEL_NRF_PWM_H

#include <stdint.h>
#include <zephyr/devicetree.h>

#if defined(CONFIG_SOC_SERIES_NRF52) && DT_NODE_HAS_PROP(DT_PATH(zephyr_user), led_pixel_gpios)
#define LED_PIXEL_PWM 1

void led_pixel_pwm_init(void);
int led_pixel_pwm_set_rgb(uint8_t red, uint8_t green, uint8_t blue);
#else
#define LED_PIXEL_PWM 0
#endif

#endif
