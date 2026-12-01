/* ATSAMD21G18A. Flashing through SWD overwrites the Arduino bootloader in the first 8 KiB. */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 256K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
}
