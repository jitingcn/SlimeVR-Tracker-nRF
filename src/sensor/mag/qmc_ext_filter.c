#include <string.h>

#include <zephyr/kernel.h>

#include "qmc_ext_filter.h"

bool qmc_ext_filter_accept(struct qmc_ext_filter *filter, const uint8_t sample[6], bool suppress_repeat,
	bool round_margin_up)
{
	int64_t now = k_uptime_get();
	/* Proxy reads lack DRDY. Equality is a heuristic, not conversion identity. */
	if (suppress_repeat && filter->valid && memcmp(sample, filter->last_sample, 6) == 0) {
		int32_t period = filter->period_ms;
		int32_t margin = (period + (round_margin_up ? 9 : 0)) / 10;
		if (now - filter->anchor_ms < period + margin) {
			return false;
		}
		filter->anchor_ms += period;
		if (now - filter->anchor_ms > period * 2) {
			filter->anchor_ms = now;
		}
		return true;
	}

	filter->anchor_ms = now;
	memcpy(filter->last_sample, sample, 6);
	filter->valid = true;
	return true;
}
