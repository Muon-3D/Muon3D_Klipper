// Watchdog code on rp2040
//
// Copyright (C) 2021-2022  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stdint.h> // uint32_t
#include "hardware/structs/psm.h" // psm_hw
#include "hardware/structs/watchdog.h" // watchdog_hw
#include "board/armcm_boot.h" // DECL_ARMCM_IRQ
#include "internal.h" // _ramfunc
#include "sched.h" // DECL_TASK

void
watchdog_reset(void)
{
    watchdog_hw->load = 0x800000; // ~350ms
}
DECL_TASK(watchdog_reset);

void
watchdog_init(void)
{
    psm_hw->wdsel = PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS|PSM_WDSEL_XOSC_BITS);
    watchdog_reset();
    watchdog_hw->ctrl = (WATCHDOG_CTRL_PAUSE_DBG0_BITS
                         | WATCHDOG_CTRL_PAUSE_DBG1_BITS
                         | WATCHDOG_CTRL_PAUSE_JTAG_BITS
                         | WATCHDOG_CTRL_ENABLE_BITS);
}
DECL_INIT(watchdog_init);


/****************************************************************
 * MUON: boot-time watchdog and fault reset
 ****************************************************************/

// Klipper's own watchdog (watchdog_init above) only starts once
// sched_main() runs its init functions, and an unhandled fault used to
// spin in DefaultHandler. A fault during clock_setup() therefore hung
// the MCU for good, with no watchdog to get it out.
//
// That is what M1 toolheads did after a hot plug (cutter, 2026-12-09):
// right after the switch to 200 MHz, a few QSPI flash reads came back
// corrupted, the XIP cache kept the bad words, and the firmware took a
// HardFault. The flash itself was intact and a full chip reset always
// booted cleanly, while a cores-only reset (SYSRESETREQ, as used by
// openocd's "reset run" and the "reset" command) kept the bad cache
// lines. The same corrupted read at run time would hang the MCU in the
// same way.
//
// So arm the watchdog before clock_setup(), and turn a HardFault into an
// immediate full chip reset. Both select every block except the
// oscillators in PSM WDSEL, as watchdog_init() does, which includes the
// XIP cache.

#if CONFIG_MACH_RP2040
#define WDSEL_CHIP (PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS|PSM_WDSEL_XOSC_BITS))

// Called first thing in armcm_main(). clk_ref is still the ring
// oscillator (nominally ~6.5MHz, 1.8-12MHz), so tick every 6 cycles: the
// load below then lasts about 2s (RP2040-E1: the counter drops twice per
// tick). clock_setup() moves the tick to the 12MHz crystal and reloads.
void
watchdog_boot_arm(void)
{
    psm_hw->wdsel = WDSEL_CHIP;
    watchdog_hw->tick = 6 | WATCHDOG_TICK_ENABLE_BITS;
    watchdog_hw->load = 0x400000;
    watchdog_hw->ctrl = (WATCHDOG_CTRL_PAUSE_DBG0_BITS
                         | WATCHDOG_CTRL_PAUSE_DBG1_BITS
                         | WATCHDOG_CTRL_PAUSE_JTAG_BITS
                         | WATCHDOG_CTRL_ENABLE_BITS);
}

// Reset the whole chip now, as watchdog_init() would on a timeout, and
// leave a note in the watchdog scratch registers. They survive this
// reset (not a power cycle) and are read over SWD:
//   scratch[slot] = tag << 16 | count of such resets since power-on
//   scratch[3]    = info (an address) from the last one
// Runs from RAM so that it works even when the XIP cache holds bad code.
void _ramfunc __attribute__((noreturn))
watchdog_chip_reset(int slot, uint32_t tag, uint32_t info)
{
    uint32_t count = watchdog_hw->scratch[slot];
    if ((count >> 16) != tag)
        count = tag << 16;
    if ((count & 0xffff) != 0xffff)
        count++;
    watchdog_hw->scratch[slot] = count;
    watchdog_hw->scratch[3] = info;
    psm_hw->wdsel = WDSEL_CHIP;
    watchdog_hw->ctrl = WATCHDOG_CTRL_TRIGGER_BITS;
    for (;;)
        ;
}

// scratch[2] = 0x4846nnnn ("HF"), scratch[3] = the stacked PC.
void _ramfunc __visible __attribute__((noreturn))
hardfault_reset(uint32_t *frame)
{
    watchdog_chip_reset(2, 0x4846, frame[6]);
}

// Naked, so the stack pointer it passes on still points at the frame
// the fault stacked (r0-r3, r12, lr, pc, xpsr) and not below a prologue.
void _ramfunc __attribute__((naked))
HardFault_Handler(void)
{
    asm volatile("mrs r0, msp\n"
                 "ldr r1, =hardfault_reset\n"
                 "bx r1\n"
                 ".ltorg\n");
}
DECL_ARMCM_IRQ(HardFault_Handler, -13);
#endif
