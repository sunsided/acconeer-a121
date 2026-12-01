/* STM32L431CB on the XM125: 128 KiB flash, 64 KiB SRAM.
   The app starts at the flash start, like the stock firmware. The module has no flash
   bootloader to keep: the DFU button selects the ST ROM bootloader in system memory.
   SRAM1 (48 KiB) and SRAM2 (16 KiB, aliased at 0x2000C000) form one 64 KiB block. */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 128K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 64K
}
