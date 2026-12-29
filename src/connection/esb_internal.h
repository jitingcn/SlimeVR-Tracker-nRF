#ifndef SLIMENRF_ESB_INTERNAL_H
#define SLIMENRF_ESB_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

struct esb_remote_args {
	union {
		uint32_t shutdown_generation;
		uint16_t test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
		uint8_t batch_rate_hz;
#endif
		uint32_t channel_value;
		int16_t sens_cdeg[3];
		struct {
			uint8_t sens_auto_axis;
			uint16_t sens_auto_revolutions;
		};
	};
};

void esb_signal_wake(void);
bool esb_tx_clock_in_use(void);
bool esb_clock_ready(void);
#if defined(CONFIG_SOC_SERIES_NRF54L)
void esb_clock_started_locked(void);
#endif
#if CONFIG_CLOCK_USE_LF_SYNTH && !CONFIG_CLOCK_USE_LFXO
void esb_boot_hfxo_complete(int error);
#endif

bool esb_remote_command_supported(uint8_t cmd);
const char *esb_remote_cmd_name(uint8_t cmd);
int esb_remote_command_execute(uint8_t cmd, const struct esb_remote_args *args);

#endif
