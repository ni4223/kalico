// Reset command for the Creator 5 N32G430F8S7 levelboard
//
// Copyright (C) 2026
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/internal.h" // NVIC_SystemReset
#include "command.h" // DECL_COMMAND_FLAGS

void
command_reset(uint32_t *args)
{
    (void)args;
    NVIC_SystemReset();
}
DECL_COMMAND_FLAGS(command_reset, HF_IN_SHUTDOWN, "reset");

// The levelboard's boot stage stays resident after every reset already; the
// same name as the eBoard and heaterBoard keeps the host side uniform.
void
command_c5_reset_bootloader(uint32_t *args)
{
    (void)args;
    NVIC_SystemReset();
}
DECL_COMMAND_FLAGS(command_c5_reset_bootloader, HF_IN_SHUTDOWN,
                   "c5_reset_bootloader");

// Stock 2.0.2 IAPCommand looks this name up in the identify dictionary and
// sends it when the boot stage does not answer, then retries the boot stage.
void
command_boot_restart(uint32_t *args)
{
    (void)args;
    NVIC_SystemReset();
}
DECL_COMMAND_FLAGS(command_boot_restart, HF_IN_SHUTDOWN, "boot_restart");
