/* Linker memory map: tells the linker where flash and RAM are.
 *
 * nRF52840 flash layout with the nice!nano / Adafruit UF2 bootloader:
 *   0x00000 - 0x26000  MBR + Nordic SoftDevice S140 6.1.1 (BLE stack, unused
 *                      here, but the bootloader expects it and jumps to the
 *                      app right after it)
 *   0x26000 - 0xF0000  our application
 *   0xF0000 - 0xF1000  contacts of our own Reticulum address (one 4 KB page)
 *   0xF1000 - 0xF2000  Reticulum identity (one 4 KB page, see board.rs)
 *   0xF2000 - 0xF3000  saved Bluetooth state (one 4 KB page, see board.rs)
 *   0xF3000 - 0xF4000  saved settings (one 4 KB page, see board.rs)
 *   0xF4000 - end      UF2 bootloader + its settings (must never be overwritten)
 * The SoftDevice version is in INFO_UF2.TXT on the bootloader drive; a
 * different version means a different app start address.
 *
 * RAM: the SoftDevice is never enabled, but we still skip the lower half to
 * stay clear of anything the MBR/SoftDevice might keep there. 128K is plenty.
 */
MEMORY
{
  FLASH : ORIGIN = 0x00026000, LENGTH = 0xF0000 - 0x26000
  RAM   : ORIGIN = 0x20020000, LENGTH = 128K
}
