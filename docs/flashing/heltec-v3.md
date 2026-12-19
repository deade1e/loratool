# Flashing the Heltec WiFi LoRa 32 V3 (ESP32-S3)

1. Download `loratool-heltec-v3` from the latest
   [Build firmware](https://github.com/deade1e/loratool/actions/workflows/build.yml) run.
2. Connect the board over USB and flash the image at offset `0x0`, either:
   - from the terminal: `espflash write-bin 0x0 loratool-heltec-v3.bin`
     (or `esptool.py --chip esp32s3 write_flash 0x0 loratool-heltec-v3.bin`)
   - from Chrome/Edge, without installing anything:
     [esptool-js](https://espressif.github.io/esptool-js/), address `0x0`.

The image contains bootloader, partition table and app, and covers the settings
area (0x9000), so saved settings are reset. To keep them, build from source and
use `espflash flash` (see the main README).

The ROM bootloader can't be overwritten: the board can always be reflashed. If it
doesn't enter download mode by itself, hold PRG while pressing RST.
