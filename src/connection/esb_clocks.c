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
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <hal/nrf_clock.h>
#include <nrfx_power.h>

#include "esb.h"
#include "esb_internal.h"

LOG_MODULE_DECLARE(esb_event, LOG_LEVEL_INF);

static bool clock_status;

bool esb_clock_ready(void)
{
	return clock_status;
}

#if defined(CONFIG_CLOCK_CONTROL_NRF)
static struct onoff_manager *clk_mgr;

/* Starters may sleep, but stop is also called by the ESB interrupt. */
static K_MUTEX_DEFINE(clocks_start_lock);
static K_SEM_DEFINE(clocks_start_sem, 0, 1);
static struct onoff_client clocks_start_client;
static int clocks_start_result;
static bool clocks_notify_pending;
static uint32_t clocks_stop_generation;
/* A failed release must not be mistaken for a released reference. */
static bool clocks_hf_owned;

static void clocks_start_complete(struct onoff_manager *mgr, struct onoff_client *cli,
				  uint32_t state, int res)
{
	ARG_UNUSED(mgr);
	ARG_UNUSED(cli);
	ARG_UNUSED(state);
	clocks_start_result = res;
	k_sem_give(&clocks_start_sem);
}

#if CONFIG_CLOCK_USE_LF_SYNTH && !CONFIG_CLOCK_USE_LFXO
static K_SEM_DEFINE(boot_hfxo_done, 0, 1);
static bool boot_hfxo_ready;

void esb_boot_hfxo_complete(int error)
{
	boot_hfxo_ready = error == 0;
	k_sem_give(&boot_hfxo_done);
}

bool esb_wait_boot_hfxo(void)
{
	k_sem_take(&boot_hfxo_done, K_FOREVER);
	return boot_hfxo_ready;
}
#endif

static int clocks_init(void)
{
	clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!clk_mgr) {
		LOG_ERR("Unable to get the Clock manager");
		return -ENOTSUP;
	}

	return 0;
}

SYS_INIT(clocks_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

int clocks_start(void)
{
	/* Capture before waiting for another starter; a later stop wins. */
	unsigned key = irq_lock();
	uint32_t generation = clocks_stop_generation;
	irq_unlock(key);

	int err = 0;
	k_mutex_lock(&clocks_start_lock, K_FOREVER);

	key = irq_lock();
	if (generation != clocks_stop_generation) {
		irq_unlock(key);
		err = -ECANCELED;
		goto out;
	}
	if (clock_status) {
		irq_unlock(key);
		goto out;
	}
	if (clocks_hf_owned) {
		/* A previous release failed; do not acquire an unrepresented ref. */
		irq_unlock(key);
		err = -EIO;
		goto out;
	}
	irq_unlock(key);

	/* The manager detaches completed clients before invoking their callbacks.
	 * Never reuse a timed-out client until that notification has arrived. */
	if (clocks_notify_pending) {
		if (k_sem_take(&clocks_start_sem, K_NO_WAIT)) {
			err = -EAGAIN;
			goto out;
		}
		clocks_notify_pending = false;
	}
	clocks_start_result = -EINPROGRESS;
	sys_notify_init_callback(&clocks_start_client.notify, clocks_start_complete);
	err = onoff_request(clk_mgr, &clocks_start_client);
	if (err < 0) {
		LOG_ERR("Clock request failed: %d", err);
		goto out;
	}
	if (k_sem_take(&clocks_start_sem, K_MSEC(1000))) {
		int cancel = onoff_cancel_or_release(clk_mgr, &clocks_start_client);
		/* Only a canceled, still-queued request has no callback. */
		clocks_notify_pending = cancel == ONOFF_STATE_ON || cancel < 0;
		if (cancel < 0) {
			key = irq_lock();
			clocks_hf_owned = clocks_start_result >= 0;
			irq_unlock(key);
			LOG_ERR("Clock timeout cleanup failed: %d", cancel);
		}
		LOG_ERR("Clock start timed out");
		err = -ETIMEDOUT;
		goto out;
	}
	err = clocks_start_result;
	if (err < 0) {
		LOG_ERR("Clock could not be started: %d", err);
		goto out;
	}

	key = irq_lock();
	clocks_hf_owned = true;
	if (generation != clocks_stop_generation) {
		/* Stop won while this request was in flight. Release only the
		 * successfully acquired reference, without publishing radio clocks. */
		int release_err = onoff_release(clk_mgr);
		if (release_err >= 0) {
			clocks_hf_owned = false;
		}
		irq_unlock(key);
		if (release_err < 0) {
			LOG_ERR("Canceled clock release failed: %d", release_err);
		}
		err = -ECANCELED;
		goto out;
	}

#if NRF_CLOCK_HAS_PLL
	/* MLTPAN-20: CLOCK PLL must be running for radio (nRF54L and later). */
	nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_PLLSTART);
#endif

#if defined(CONFIG_SOC_SERIES_NRF54L)
	/* -EALREADY still acquires a constlat reference, so every published
	 * HFXO epoch owns one matching constlat request. */
	(void)nrfx_power_constlat_mode_request();
	esb_clock_started_locked();
#endif
	clock_status = true;
	irq_unlock(key);
#if defined(CONFIG_SOC_SERIES_NRF54L)
	esb_signal_wake();
#endif
	err = 0;
out:
	k_mutex_unlock(&clocks_start_lock);
	return err;
}

void clocks_stop(void)
{
	unsigned key = irq_lock();
	if (esb_tx_clock_in_use()) {
		irq_unlock(key);
		return;
	}

	/* LF synthesizer uses HFXO as its source, including during startup. */
	if (IS_ENABLED(CONFIG_CLOCK_USE_LF_SYNTH)) {
		irq_unlock(key);
		LOG_DBG("HF clock kept running for LF_SYNTH");
		return;
	}

	/* Invalidate queued and in-flight starts even before they are ready. */
	++clocks_stop_generation;
	if (!clocks_hf_owned) {
		irq_unlock(key);
		return;
	}

	int err = onoff_release(clk_mgr);
	if (err >= 0) {
		clocks_hf_owned = false;
#if defined(CONFIG_SOC_SERIES_NRF54L)
		if (clock_status) {
			(void)nrfx_power_constlat_mode_free();
		}
#endif
		clock_status = false;
	}
	irq_unlock(key);

	if (err < 0) {
		LOG_ERR("Clock release failed: %d", err);
	} else {
		LOG_DBG("HF clock stop request");
	}
}

#else
BUILD_ASSERT(false, "No Clock Control driver");
#endif
