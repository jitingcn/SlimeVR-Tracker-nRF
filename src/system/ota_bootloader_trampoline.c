/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors
*/
/*
 * Self-contained trampoline for Nordic MBR SD_MBR_COMMAND_COPY_BL handoff.
 * Compiled without LTO, jump tables, builtins, or stack protector so the MSP
 * switch, VTOR=0 handoff, and fallback reset do not touch stack locals or
 * helper calls. Executes from app flash because COPY_BL only writes the MBR
 * parameter page before resetting and never modifies app flash.
 */

#include "ota_bootloader.h"

#if OTA_BL_SUPPORTED && !defined(OTA_BL_HOST_TEST)

#include <zephyr/toolchain.h>
#include <cmsis_core.h>
#include <hal/nrf_power.h>
#include <hal/nrf_wdt.h>

struct mbr_copy_bl_cmd {
	uint32_t command; /* 0 = SD_MBR_COMMAND_COPY_BL */
	uint32_t bl_src;
	uint32_t bl_len; /* Length in 32-bit words */
	uint32_t reserved;
};

static struct mbr_copy_bl_cmd mbr_cmd_buf __aligned(4);

FUNC_NORETURN void ota_bl_mbr_trampoline(uint32_t staging_base, uint32_t bl_len_words)
{
	mbr_cmd_buf.command = 0u; /* SD_MBR_COMMAND_COPY_BL */
	mbr_cmd_buf.bl_src = staging_base;
	mbr_cmd_buf.bl_len = bl_len_words;
	mbr_cmd_buf.reserved = 0u;

	/* Disable SysTick and all external NVIC interrupts. */
	SysTick->CTRL = 0u;
	NVIC->ICER[0] = 0xFFFFFFFFu;
	NVIC->ICPR[0] = 0xFFFFFFFFu;
	NVIC->ICER[1] = 0xFFFFFFFFu;
	NVIC->ICPR[1] = 0xFFFFFFFFu;
	SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;

	/* Ensure SVCall has highest configurable priority (0). */
	NVIC_SetPriority(SVCall_IRQn, 0u);

	/* Feed all enabled WDT reload channels before the 1-page MBR param write. */
	if ((NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) != 0u) {
		uint32_t rren = NRF_WDT->RREN;
		for (uint32_t i = 0; i < 8u; i++) {
			if ((rren & (1u << i)) != 0u) {
				NRF_WDT->RR[i] = WDT_RR_RR_Reload;
			}
		}
	}

	/* Clear stale DFU/recovery markers so the new bootloader boots the app. */
	NRF_POWER->GPREGRET = 0u;

	/* Refuse SVC handoff if unexpectedly invoked from handler mode (IPSR != 0). */
	if (__get_IPSR() != 0u) {
		SCB->AIRCR = (0x5FAu << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
		__DSB();
		for (;;) {
		}
	}

	/* Atomic MSP switch, VTOR=0, unmask for SVC #0x18, and fallback reset
	 * without touching any C stack locals after switching MSP. */
	__asm volatile(
		"cpsid i\n"
		"movs  r3, #0\n"
		"msr   control, r3\n"
		"isb\n"
		"msr   msp, %[stack]\n"
		"str   r3, [%[vtor]]\n"
		"dsb\n"
		"isb\n"
		"msr   basepri, r3\n"
		"msr   faultmask, r3\n"
		"cpsie i\n"
		"isb\n"
		"mov   r0, %[cmd]\n"
		"svc   #0x18\n"
		"cpsid i\n"
		"str   %[rst_val], [%[aircr]]\n"
		"dsb\n"
		"1: b 1b\n"
		:
		: [stack] "r"(OTA_BL_RAM_END - 64u),
		  [vtor] "r"((uint32_t)&SCB->VTOR),
		  [cmd] "r"((uint32_t)&mbr_cmd_buf),
		  [aircr] "r"((uint32_t)&SCB->AIRCR),
		  [rst_val] "r"((0x5FAu << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk)
		: "r0", "r1", "r2", "r3", "memory");
	__builtin_unreachable();
}

#else

typedef int ota_bl_trampoline_empty_unit_t;

#endif /* OTA_BL_SUPPORTED && !OTA_BL_HOST_TEST */
