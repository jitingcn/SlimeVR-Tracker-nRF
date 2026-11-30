#ifndef QMC_EXT_FILTER_H
#define QMC_EXT_FILTER_H

#include <stdbool.h>
#include <stdint.h>

struct qmc_ext_filter {
	int64_t anchor_ms;
	int32_t period_ms;
	uint8_t last_sample[6];
	bool valid;
};

bool qmc_ext_filter_accept(struct qmc_ext_filter *filter, const uint8_t sample[6], bool suppress_repeat,
	bool round_margin_up);

#endif
