/* ATSAMD21G18A. The app starts at 0x0 and replaces the Arduino bootloader, so the
   BOOTPROT fuse must be 0 (`at91samd bootloader 0` in OpenOCD, see README). */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 256K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}
