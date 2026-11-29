/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#ifndef SLIMENRF_TDMA
#define SLIMENRF_TDMA

#include <stdbool.h>
#include <stdint.h>

/*
 * TDMA (Time Division Multiple Access) scheduling for ESB radio.
 *
 * Uses a short repeating frame to give each tracker a micro-slot for
 * high-frequency continuous packet transmission.
 *
 * Time base: server time ticks (32768 Hz) from PING/PONG synchronization.
 *
 * Frame structure (repeats every frame_ticks):
 *   [Slot 0][Slot 1][Slot 2]...[Slot N-1]   (N = total_slots, dynamic)
 *
 * Slot widths are dynamically assigned in network ticks. Normal NoACK traffic
 * may use the owner's slot once per frame. Approximately once per second, each tracker has a
 * deterministic guarded PING window spanning its slot and the following slot;
 * the following owner remains silent for that frame. Empty opportunities do
 * not cause transmissions.
 *
 * Parameters are dynamically assigned by NORMAL PONG bytes 8-11:
 *   byte 8:  assigned slot_index (0-15), or 0xFF when unassigned
 *   byte 9:  total_slots (1-16 for a usable layout); slot_index must be below total
 *   byte 10: slot_ticks (16-255 accepted by the tracker)
 *   byte 11: config_epoch (wrapping uint8_t)
 * The receiver uses 16-64 ticks at level 0 and may widen through 254 ticks
 * on its loss ladder.
 * This legacy layout is unchanged. The separately requested CHANNEL_CONFIRM
 * PONG (0x37) carries channel proof, not TDMA parameters.
 * PONG remains 13 bytes with CRC at byte 12; other command layouts are unchanged.
 *
 * Normal NoACK traffic is limited to one packet per tracker frame. Before
 * queueing, payload-aware admission reserves measured READY->END airtime plus
 * queue/ramp margin; late packets wait for the next unguarded own slot.
 *
 * Architecture:
 *   - Connection thread prepares packets and calls esb_write()
 *   - Every tracker derives the same PING/guard schedule from server frame time
 *   - A synchronized PING consumes its own frame and the next physical slot
 *   - Unsynced, stale-sync, or unconfigured PINGs transmit immediately for recovery
 */
/* Compile-time defaults / fallbacks (used if no dynamic config received) */
#define TDMA_NUM_TRACKERS  10
#define TDMA_SLOT_TICKS    22  /* ~671μs at 32768Hz */
#define TDMA_FRAME_TICKS   (TDMA_SLOT_TICKS * TDMA_NUM_TRACKERS)

/** Number of receiver-supported tracker IDs used to partition PING phase. */
#define TDMA_MAX_TRACKERS 16

/**
 * Initialize the TDMA module with this tracker's ID.
 */
void tdma_init(uint8_t tracker_id);

/**
 * Block until this tracker can safely launch one normal NoACK packet.
 *
 * Admission allows at most one normal NoACK packet per receiver-low32 TDMA
 * frame. The final frame and frame zero are deferred at rollover. Waits are
 * bounded and return false when the clock, layout, or opportunity changes.
 */
bool tdma_wait_for_slot(uint8_t payload_length);
bool tdma_admit_stream_source(uint8_t payload_length);

/** Like tdma_wait_for_slot() but does not claim the frame (capture data, then send). */
bool tdma_wait_for_slot_open(uint8_t payload_length);

/** Absolute kernel tick lead_us before the next usable own slot (>= min_period_us after
 *  the last one). False if TDMA is off/unsynced or the wake is > max_delay_us away.
 *  *clamped (optional) is true when the lead does not fit before the slot: the wake
 *  is immediate and the slot is kept rather than skipped, so the loop keeps the slot
 *  cadence even when one iteration overruns the frame. */
bool tdma_next_slot_wake(uint32_t lead_us, uint32_t min_period_us, uint32_t max_delay_us, int64_t *wake_ticks,
			 bool *clamped);

/** Result of attempting the current deterministic guarded PING window. */
enum tdma_ping_admission {
	TDMA_PING_UNAVAILABLE,
	TDMA_PING_DEFERRED,
	TDMA_PING_ADMITTED,
};

/** Coarse delay until the next deterministic PING window; wakes early. */
bool tdma_ping_wake_delay_ms(uint32_t *delay_ms);

/** Admit the current two-slot PING window without waiting a full period. */
enum tdma_ping_admission tdma_wait_for_ping_window(void);

/** Record that an admitted frame was skipped because another ESB TX was active. */
void tdma_note_radio_busy(void);

/** Print cumulative payload-admission counters for a field canary. */
void tdma_print_stats(void);

/**
 * Enable or disable TDMA at runtime.
 */
void tdma_set_enabled(bool enabled);
int tdma_user_set_enabled(bool enabled);

/**
 * Check if TDMA is currently active (compiled in AND runtime enabled).
 */
bool tdma_is_enabled(void);

/**
 * Read-only status-clock eligibility: authoritative sync age limit in ms,
 * or -1 if TDMA is compiled out, disabled, or has no valid slot config.
 * Call under irq_lock when snapshotting alongside ESB synchronization state.
 */
int64_t tdma_status_clock_max_age_ms(void);

/**
 * True while a data packet is refused admission only because receiver time is
 * missing or stale. Every attempt is then rejected before the radio is
 * touched, so callers that retry a refused payload must back off instead of
 * polling at millisecond cadence.
 */
bool tdma_admission_stalled(void);

/**
 * Retained TDMA frame width in 32768 Hz network ticks, including while disabled.
 * Zero means uninitialized; tdma_init() installs the fallback geometry.
 */
uint16_t tdma_frame_ticks_get(void);

/** Snapshot the active TDMA slot configuration for diagnostics. */
bool tdma_config_get(uint8_t *slot_index, uint8_t *slot_ticks, uint16_t *frame_ticks);

/**
 * Update TDMA parameters from receiver's dynamic config (PONG bytes 8-11).
 * Rejects invalid wire geometry without changing state. Valid geometry returns
 * true even when TDMA is compiled out; otherwise it publishes and enables TDMA.
 *
 * @param slot_index   Assigned slot index for this tracker (0-15)
 * @param total_slots  Total number of active slots in the frame (1-16)
 * @param slot_ticks   Width of each slot in network ticks (16-255)
 * @param epoch        Config epoch counter (for change detection)
 */
bool tdma_update_config(uint8_t slot_index, uint8_t total_slots, uint8_t slot_ticks, uint8_t epoch);

/**
 * Get the current config epoch (for change detection in PONG processing).
 */
uint8_t tdma_get_config_epoch(void);

/* Staged layout activation (relay_protocol.h). Stage a receiver-announced
 * layout that becomes current at activation_ticks (receiver time); slot
 * TDMA_SLOT_UNASSIGNED stages leaving the layout. Returns false if invalid. */
#define TDMA_SLOT_UNASSIGNED 0xFFU
bool tdma_stage_config(uint8_t slot_index, uint8_t total_slots, uint8_t slot_ticks, uint8_t epoch,
	uint32_t activation_ticks);
void tdma_stage_clear(void);
/* Whether the half-open transmit window intersects a layout activation fence.
 * Call with interrupts locked for final admission. */
bool tdma_window_quiet(uint32_t start, uint32_t width);
/* A staged "no slot" layout became current: keep data off the air. */
bool tdma_layout_withdrawn(void);

/** Receiver-assigned relay profile. It outlives transient TDMA disables
 * (re-sync, user TDMA off), but not a radio/network session reset. */
uint8_t tdma_profile_get(void);
/** A private (relay) layout is staged but not yet active. */
bool tdma_profile_staged(void);
void tdma_profile_drop(void);
/* Retire the old network's layouts and grants before acquiring a new clock. */
void tdma_session_reset(void);
struct relay_control;
void tdma_stream_anchor(uint32_t preamble, uint32_t frame);
void tdma_stream_control(const struct relay_control *control);
bool tdma_stream_next(uint32_t *target, bool *control_frame);

struct tdma_layout {
	uint8_t profile;
	uint8_t slot_index;
	uint8_t total_slots;
	uint8_t slot_ticks;
	uint16_t frame_ticks;
	uint8_t epoch;
};
bool tdma_layout_get(struct tdma_layout *layout);

/** Current receiver time while synchronized under the active layout. */
bool tdma_network_now(uint32_t *ticks);

/**
 * Start tick of the next frame, strictly after @p after, in which @p slot's
 * owner may send ordinary data (skips PING guards and the rollover frames).
 */
bool tdma_slot_data_window(uint8_t slot, uint32_t after, uint32_t *start);

/**
 * Next guarded PING window of @p slot strictly after @p after. @p length
 * covers both window slots, the target offset and the late tolerance.
 */
bool tdma_slot_ping_window(uint8_t slot, uint32_t after, uint32_t *start, uint16_t *length);

/* Admission into a control-granted repair slot, retaining the final TX guards. */
bool tdma_wait_for_repair_slot(uint8_t slot, uint8_t payload_length);
/* Revalidate a consumed admission immediately before queue/start. Caller may
 * hold irq_lock through this check and the nonblocking ESB submission. */
bool tdma_slot_tx_valid(uint8_t payload_length);
bool tdma_repair_tx_valid(uint8_t slot, uint8_t payload_length);

/** Bounded sleep/spin until receiver time reaches @p target. */
bool tdma_wait_network_tick(uint32_t target);

#endif
