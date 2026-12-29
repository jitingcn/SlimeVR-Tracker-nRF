CC ?= cc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Werror
FLAGS = $(CFLAGS) -UNDEBUG -I../led_hw -DHOST_KIND=7 -DHOST_KIND_TOKEN=rgb_pixel \
        -DHOST_PIXEL_PWM=1 -DCONFIG_SOC_SERIES_NRF52=1
BINS = test_inverted test_direct

.PHONY: check clean
check:
	@set -eu; inc=$$(mktemp -d); trap 'rm -rf "$$inc"' EXIT; \
	mkdir -p "$$inc/hal" "$$inc/zephyr/dt-bindings/gpio"; \
	touch "$$inc/hal/nrf_gpio.h" "$$inc/hal/nrf_pwm.h" "$$inc/soc.h" "$$inc/zephyr/dt-bindings/gpio/gpio.h"; \
	$(CC) $(FLAGS) -I"$$inc" -DINVERTED=1 test_lifecycle.c -o test_inverted; \
	$(CC) $(FLAGS) -I"$$inc" -DINVERTED=0 test_lifecycle.c -o test_direct; \
	for test in $(BINS); do ./$$test; done

clean:
	$(RM) $(BINS)
