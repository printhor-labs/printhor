/* SKR MINI E3 V3 - STM32G0B1RE */
MEMORY
{
    FLASH : ORIGIN = 0x08000000 + 8K, LENGTH =  512K - 8K /* BANK_1 + BANK_2 */
    /* 144K with the parity check of the SRAM off, as the chip leaves the factory (option bit
       RAM_PARITY_CHECK = 1); only 128K with it on. The start-up needs more than 20K of stack */
    RAM   : ORIGIN = 0x20000000, LENGTH =  144K
}