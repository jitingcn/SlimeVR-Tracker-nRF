/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors
*/
#include "ota_flash_copy.h"

#include <stdbool.h>
#include <zephyr/toolchain.h>
#include <hal/nrf_nvmc.h>

/* All code and literals must stay in RAM while NVMC rewrites the app. */
__ramfunc void ota_flash_copy_from_ram(const struct flash_copy_params *p)
{
	uint32_t pages = (p->size + p->page_size - 1) / p->page_size;

	for (uint32_t i = 0; i < pages; i++) {
		uint32_t dst_page = p->dst_addr + i * p->page_size;

		/* Feed hardware WDT to prevent reset during long copy.
		 * NRF_WDT->RR[0] = 0x6E524635 (reload register) */
		((volatile uint32_t *)0x40010600)[0] = 0x6E524635;

		uint32_t src_page = p->src_addr + i * p->page_size;

		/* Determine words to compare/write for this page */
		uint32_t remaining = p->size - i * p->page_size;
		uint32_t words = p->page_size / 4;
		if (remaining < p->page_size) {
			words = (remaining + 3) / 4;
		}

		/* Compare destination with source — skip erase+write if identical */
		const volatile uint32_t *cmp_dst = (const volatile uint32_t *)dst_page;
		const volatile uint32_t *cmp_src = (const volatile uint32_t *)src_page;
		bool page_match = true;
		for (uint32_t w = 0; w < words; w++) {
			if (cmp_dst[w] != cmp_src[w]) {
				page_match = false;
				break;
			}
		}
		if (page_match) {
			continue;
		}

		/* Erase destination page via NVMC */
		NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een;
		__DSB();
		NRF_NVMC->ERASEPAGE = dst_page;
		while (!NRF_NVMC->READY) {}

		/* Write from staging source */
		NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
		__DSB();

		volatile uint32_t *dst = (volatile uint32_t *)dst_page;
		const volatile uint32_t *src = (const volatile uint32_t *)src_page;

		for (uint32_t w = 0; w < words; w++) {
			dst[w] = src[w];
			while (!NRF_NVMC->READY) {}
		}
	}

	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
	__DSB();

	/* Write bootloader settings page if requested */
	if (p->settings_addr != 0) {
		/* Feed WDT */
		((volatile uint32_t *)0x40010600)[0] = 0x6E524635;

		/* Erase settings page */
		NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een;
		__DSB();
		NRF_NVMC->ERASEPAGE = p->settings_addr;
		while (!NRF_NVMC->READY) {}

		/* Write metadata first while bank_0 remains invalid. The final word
		 * commits BANK_VALID_APP only after all other settings are present. */
		NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
		__DSB();
		volatile uint32_t *dst = (volatile uint32_t *)p->settings_addr;
		for (uint32_t w = 1; w < p->settings_words; w++) {
			dst[w] = p->settings_data[w];
			while (!NRF_NVMC->READY) {
			}
		}
		dst[0] = p->settings_data[0];
		while (!NRF_NVMC->READY) {
		}

		NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
		__DSB();
		for (uint32_t w = 0; w < p->settings_words; w++) {
			if (dst[w] != p->settings_data[w]) {
				((volatile uint32_t *)0x4000051C)[0] = 0x57;
				SCB->AIRCR = (0x5FA << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
				__DSB();
				for (;;) {
				}
			}
		}
	}

	/* Reset */
	SCB->AIRCR = (0x5FA << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
	__DSB();
	for (;;) {} /* Wait for reset */
}
