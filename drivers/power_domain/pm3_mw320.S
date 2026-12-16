#include <zephyr/linker/sections.h>
#include <zephyr/toolchain.h>

_ASM_FILE_PROLOGUE

GTEXT(mw320_pm3_sleep_cpu)
GTEXT(mw320_pm3_resume_entry)

/*
 * 88MW320 AON BBRAM (0x480C0000):
 *   0x00: Boot ROM PM3 fast-boot resume jump vector
 *   0x40: Saved stack pointer across VDD_MCU power-off (outside Boot ROM
 *         0x04..0x0F scratch, time_util 0x10..0x1F, and boot_utils 0x24..0x27)
 */
#define MW320_BBRAM_BASE 0x480C0000
#define MW320_BBRAM_PM3_ENTRY_OFF 0x00
#define MW320_BBRAM_PM3_SP_OFF 0x40

/*
 * int mw320_pm3_sleep_cpu(void)
 *
 * Saves Cortex-M4F callee-saved and special registers onto the active stack,
 * records the resume vector in 0x480C0000 and saved SP in 0x480C0040, and
 * executes WFI.
 *
 * Returns:
 *   1 if VDD_MCU powered off in PM3 and Boot ROM jumped to mw320_pm3_resume_entry
 *   0 if WFI fell through without reset (wakeup already pending before power-off)
 */
SECTION_FUNC(TEXT, mw320_pm3_sleep_cpu)
	push {r4-r11, lr}

	mrs r4, msp
	mrs r5, psp
	mrs r6, primask
	mrs r7, basepri
	mrs r8, faultmask
	mrs r9, control
	push {r4-r9}

	ldr r0, =MW320_BBRAM_BASE
	mov r1, sp
	str r1, [r0, #MW320_BBRAM_PM3_SP_OFF]

	ldr r1, =mw320_pm3_resume_entry
	str r1, [r0, #MW320_BBRAM_PM3_ENTRY_OFF]

	dsb
	isb
	wfi

	nop
	nop
	nop
	nop

	/* WFI fell through without VDD_MCU reset: clear resume vector and return 0 */
	movs r1, #0
	str r1, [r0, #MW320_BBRAM_PM3_ENTRY_OFF]
	dsb
	pop {r4-r9}
	movs r0, #0
	pop {r4-r11, pc}

SECTION_FUNC(TEXT, mw320_pm3_resume_entry)
	cpsid i

	ldr r0, =MW320_BBRAM_BASE
	movs r1, #0
	str r1, [r0, #MW320_BBRAM_PM3_ENTRY_OFF]

	ldr r2, [r0, #MW320_BBRAM_PM3_SP_OFF]
	ldmia r2!, {r4-r9}

	/* Restore MSP and PSP before switching CONTROL.SPSEL */
	tst r9, #2
	beq 1f
	msr msp, r4
	msr psp, r2
	b 2f
1:
	mov sp, r2
	msr psp, r5
2:
	bic r3, r9, #4
	msr control, r3
	isb

	msr faultmask, r8
	msr basepri, r7
	msr primask, r6

	movs r0, #1
	pop {r4-r11, pc}
