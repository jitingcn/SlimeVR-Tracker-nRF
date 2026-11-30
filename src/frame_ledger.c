#ifdef CONFIG_RELAY_FRAME_LEDGER

#include "frame_ledger.h"

#include <inttypes.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(frame_ledger, LOG_LEVEL_INF);

int ledger_child_enabled(unsigned child)
{
	return child == CONFIG_RELAY_FRAME_LEDGER_TRACKER;
}

void ledger_note(uint32_t session, uint32_t frame, uint8_t child,
		 uint8_t event, int16_t detail, uint8_t peer, uint8_t age)
{
	if (ledger_child_enabled(child)) {
		LOG_INF("session=%" PRIu32 " frame=%" PRIu32 " child=%u event=%u detail=%d peer=%u age=%u",
			session, frame, child, event, detail, peer, age);
	}
}

#endif
