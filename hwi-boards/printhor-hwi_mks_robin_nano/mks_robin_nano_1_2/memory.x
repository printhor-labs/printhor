/* MKS ROBIN NANO v1.2 - STM32F103VET6 */
/* The MKS bootloader takes the first 28KB of the flash and jumps to the application at 0x08007000 */
/* (as Marlin's `board_build.offset = 0x7000`). It flashes `Robin_nano35.bin`, `Robin_nano43.bin` or */
/* `Robin_nano.bin` (by the display, the last one without any) from the SD card, which must be encrypted as Marlin's (see the board README) */
MEMORY
{
    FLASH : ORIGIN = 0x08000000 + 28K, LENGTH =  512K - 28K
    RAM   : ORIGIN = 0x20000000, LENGTH =  64K
}

/* The bootloader sets the stack pointer to the one of the vector table and then pops 16 bytes from it */
/* (`ldmia sp!, {r4, r5, r6, lr}`) before it jumps: at the very end of the RAM it reads past it and hard */
/* faults, before the application starts. Those 16 bytes are left above the stack */
_stack_start = ORIGIN(RAM) + LENGTH(RAM) - 16;
