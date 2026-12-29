/* The DDR3L of the ODYSSEY-STM32MP135D, 512 MB: set up by the first stage boot loader (printhor-labs-stm32mp13-fsbl), which
   loads the firmware there */
MEMORY { RAM : ORIGIN = 0xC0000000, LENGTH = 512M }
_stack_size = 1M;
