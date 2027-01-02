# loratool

An **RNode-compatible LoRa tool firmware**, written in Rust with [Embassy](https://embassy.dev/)
and [lora-phy](https://github.com/lora-rs/lora-rs). One board, several jobs:

- **RNode modem** over USB or Bluetooth LE: [Reticulum](https://reticulum.network/) and other RNode software
  use it as their radio, interoperating with real RNodes (see [RNode mode](#rnode-mode-reticulum)).
- **Listener**: logs every frame on a LoRa channel as a machine-readable line, and sends text.
- **Its own Reticulum address**: every board announces itself with battery, uptime and counters, to monitor
  nodes you can't reach, and answers `status` in messaging apps.
- **Blind repeater** (optional, `loratool.py PORT set repeat on`): forwards any LoRa protocol on the channel
  unchanged; tested with [MeshCore](https://github.com/meshcore-dev/MeshCore) and
  RNode / Reticulum.
- **Reticulum transport** (experimental, `reticulum transport on`): a standalone transport node with LoRa as its only
  interface. Learns paths from announces, answers path requests, forwards packets, links and proofs
- **MeshCore repeater** (experimental, `set meshcore on`): forwards flooded and direct MeshCore packets and adverts
  itself. Can run together with Reticulum transport, if both networks use the same radio settings (see
  [MeshCore repeater](#meshcore-repeater))

Built mainly for unattended solar nodes: low-battery cutoff with automatic recovery, a
hardware watchdog, a duty-cycle limit and periodic announces.

## RNode mode (Reticulum)

The boards also work as an [RNode](https://unsigned.io/rnode/) modem over USB, so
[Reticulum](https://reticulum.network/) (and other software speaking the RNode protocol)
can use them as their radio. Point an `RNodeInterface` at the board's serial port:

```
[[loratool RNode]]
  type = RNodeInterface
  port = /dev/serial/by-id/usb-loratool_loratool_0001-if00   # Heltec V3: /dev/ttyUSB0
  frequency = 869618000
  bandwidth = 62500
  txpower = 14
  spreadingfactor = 8
  codingrate = 5
```

- The board switches to RNode mode by itself on the first KISS frame from the host; the
  console then carries only binary KISS frames (logs are off). It returns to
  normal on the host's `LEAVE`, when the port is closed (Faketec) or on reboot.
- While in RNode mode the host owns the radio settings (never saved), and repeating and
  announces pause. With an RNode host (one that sends DETECT, like Reticulum), packets up to
  508 bytes get RNode's 1-byte header and are split over two LoRa frames exactly like a
  real RNode, so loratool boards and RNodes interoperate. Plain KISS programs (no DETECT)
  get raw frames instead, like any KISS modem: their bytes go on air unchanged (up to 255),
  and received frames reach them unchanged. So they talk to other KISS LoRa modems, but
  not to a real RNode in TNC mode, which always adds the header. The duty-cycle limit still
  applies. The host's `airtime_limit_short` / `airtime_limit_long` work like on an RNode
  (~15 s and 1 h windows): frames wait, not dropped, while over the limit.
  Promiscuous mode (`CMD_PROMISC`) passes raw LoRa frames both ways, like an RNode.
  Statistics like an RNode: airtime, channel load, RSSI, noise floor (every second),
  radio timing, battery and temperature, packet counters.
  The board also transmits like an RNode and reports its contention window
  (`CMD_STAT_CSMA`).
- Reported as firmware 1.86 on nRF52 / ESP32. KISS mode starts with the saved radio settings and the radio on, so plain KISS programs
  work without configuring anything (like RNode's TNC mode). Radio commands from the host
  apply only after RNode's DETECT (Reticulum sends it first); without it, those command
  bytes are plain KISS parameters (TXDELAY, SLOTTIME...) and are ignored. A host's
  `CONF_SAVE` saves its radio settings as the board's. Implicit-header mode (`CMD_IMPLICIT`, fixed frame length) is supported. `rnodeconf -i` / `-c` show the device (as an unsigned homebrew RNode, serial = node id, with
  the saved radio settings as its TNC config) and `rnodeconf -T` saves radio settings; `-N`
  erases them (like `loratool.py clear`). Not supported: display, `rnodeconf` signing and firmware updates.
- Tested: Reticulum 1.2.9 `rnprobe` between two loratool boards (Faketec, Heltec V3),
  3/3 replies over LoRa.

### Bluetooth

Off by default. Enabling and pairing are done over USB:

```
tools/loratool.py PORT bluetooth pair     # turns it on, then shows the PIN
tools/loratool.py PORT bluetooth on | off | unpair | status
```

`rnodeconf -b` / `-B` / `-p` work too. The board shows up as `RNode XXXX`. Pairing is open
for 2 minutes with a random PIN; only paired devices (up to 4) can use the board. A
Bluetooth host takes over from a USB one, and USB is ignored until it disconnects.
Not tested with a phone yet.

KISS vs RNode framing and "TNC mode": [`docs/kiss-and-rnode.md`](docs/kiss-and-rnode.md).
Protocol notes: [`docs/rnode-protocol-notes.md`](docs/rnode-protocol-notes.md).

## Repeat mode

"Blind" means the repeater never parses or modifies payloads. It hears a frame, checks it hasn't
repeated it recently, waits a random moment, makes sure the channel is free, and sends the
exact same bytes again. It works with any LoRa protocol that uses the configured radio
settings.

```
        ┌─────────────── continuous RX ───────────────┐
frame ─►│ CRC ok? ─► seen in last 60 s? ─► queue (FIFO) │
        └──────────────────────┬──────────────────────┘
                               │ still receiving
                               ▼
              channel free for a random time? ── no ─► keep waiting
                               │ yes
                               ▼
                  transmit frame unchanged ─► back to RX
```

- Frames with CRC or header errors are dropped.
- The last 64 frame hashes (FNV-1a over the whole payload) are remembered for 60 s, so a
  frame echoed back by another repeater is not sent twice.
- Anything received while waiting is queued too, so back-to-back frames (e.g. RNode
  splitting a large packet in two) are forwarded in order.
- If the radio reports a preamble, the repeater waits for the frame to finish before
  transmitting over it.

## MeshCore repeater

Unlike repeat mode it reads the packets' routing part: it adds its id to the path of flooded ones, and forwards direct
ones only if it's next on their path. Limits and waits are those of MeshCore's own repeater with its default settings.

- It uses the board's Reticulum identity, whose Ed25519 key is its MeshCore key (`info` shows it).
- It adverts itself to its neighbours 60 s after boot and every 2 hours, and to the whole mesh every 47 hours.
- Adverts carry the time, which the board only learns from an allowed Reticulum contact (see `reticulum allow`). Until
  then, apps that already know it ignore its adverts after a reboot. Forwarding doesn't need the time.
- With Reticulum on the same channel, one of its frames may rarely be taken for a MeshCore packet and sent on.
- Missing: remote administration, regions (packets limited to one aren't forwarded), discovery requests.

## Features

| | |
|---|---|
| **Announces** | Every 2 hours (and 60 s after boot) the board announces its own address, repeater or transport node alike, so apps list it with node id, battery and days up as its name. The announce also has version, temperature, reboot cause and a few counters ([format](#data-in-the-announce)). Needs `reticulum announce on` or `reticulum allow` once per board, to calculate its proof of work. |
| **Low-battery cutoff** | Below 3.3 V (3 readings in a row) it sends a last announce, puts the radio to sleep and idles; wakes every 30 min and resumes at ≥ 3.6 V. Implausible readings (< 2 V) never trigger it, nor does any reading while on USB power (nRF52 boards only: the Heltec can't tell). A Faketec without the divider resistors reports the battery as unknown and has no cutoff. |
| **Duty-cycle limit** | Airtime over a rolling hour is capped (default 10%, the EU 869.4–869.65 MHz limit); frames that would exceed it are dropped and counted. |
| **Channel access** | CSMA like an RNode: it transmits once no frame is arriving and the signal level (RSSI) has stayed low for a fixed time (DIFS) plus a random one, which grows with its own airtime. The RSSI is sampled every 10 ms while there is something to send, else every second. At low bitrates the whole queue is sent at once. |
| **Watchdog** | 300 s hardware watchdog, fed only by the main radio loop: a hang reboots the board. The reset reason is in `loratool.py info` and the announce. |
| **Dead radio** | If the radio doesn't start, the board stays on and tries again every minute. `loratool.py` keeps working, so `info` says it and `dfu` can flash another build. |
| **USB logging** | Failures (radio init, radio errors, panics) and battery events, over USB serial. Non-blocking: nothing slows the radio when no one is reading. |
| **Portable core** | All radio logic is a `no_std` crate generic over any lora-phy radio. A new board only needs pins, a battery reading and a log backend. |

## Radio settings

**Repeating is a setting, off by default**: `loratool.py PORT set repeat on` turns a board into
the repeater described above. With it off, the board listens, and only transmits its
own announces and answers (see `announce`).

**There are no built-in network settings.** A fresh board keeps its radio off until you
pick a network with `tools/loratool.py` (`preset <name>`, or `set` freq, bw, sf and cr;
see [Configuration](#configuration)). These are the settings it was tested with:

| Setting | Value |
|---|---|
| Frequency | 869.618 MHz |
| Bandwidth / SF / CR | 62.5 kHz / SF8 / 4/5 |
| Sync word | `0x12` (`0x1424` on SX126x) |
| Header / CRC / IQ | explicit / on / normal |
| Preamble | 32 symbols (default 16; RNode sends 18) |
| TX power | 22 dBm (default) |

Every node on a network must share frequency, bandwidth, SF, CR, sync word and IQ. TX power doesn't need to match; the preamble doesn't either, up to 32 symbols (or RNode's length, if longer). One build repeats one
set of settings.

## Hardware

### Faketec v4

**[Faketec v4](https://github.com/gargomoma/fakeTec_pcb)**, a ProMicro /
nice!nano-clone nRF52840 with one of two SX1262 modules:

| Module | Clock | Build |
|---|---|---|
| Heltec HT-RA62 | 1.8 V TCXO | default |
| Ai-Thinker RA-01SH | crystal | `--features ra01sh` |

Pins (same for both): SCK P1.11, MISO P0.02, MOSI P1.15, NSS P1.13, RESET P0.09, BUSY P0.29,
DIO1 P0.10, RXEN P0.17, DIO2 as RF switch, battery on P0.31 through a 2× 1 MΩ divider.

> ⚠️ **Attach the antenna before powering the board.** Once configured it transmits within a minute
> of boot (first announce), and transmitting without an antenna can damage the radio.

### Heltec WiFi LoRa 32 V3

ESP32-S3 + SX1262 (1.8 V TCXO). Pins from the Meshtastic/MeshCore `heltec_v3` variants:
SCK 9, MOSI 10, MISO 11, NSS 8, RESET 12, BUSY 13, DIO1 14, DIO2 as RF switch. Battery on
GPIO1 (divider switched by GPIO37, polarity auto-detected for V3.0/3.1 vs V3.2).
The console (logs + KISS) is UART0 through the CP2102 on the USB-C port:
`/dev/ttyUSB0`, 115200 baud. Settings are stored at 0x9000 (the `nvs` partition).

Note: like most ESP32 boards, it resets when DTR and RTS differ (the CP2102's DTR/RTS lines
drive the auto-reset circuit). Opening the port normally sets both at once and doesn't
reset it; programs that clear them one at a time do.

## Repository layout

```
loratool-core/              portable no_std library
  src/node.rs               main loop: owns radio + board, listen → channel free → TX
  src/repeater.rs           blind repeater: dedup, forward or not
  src/meshcore.rs           MeshCore repeater: packets, paths, adverts
  src/rns/                  Reticulum transport mode: packets, identities, announces, paths
  src/status.rs             status record for the host, short version for announces
  src/battery.rs            low-battery cutoff decisions
  src/board.rs              `Board` trait a board crate implements
  src/host.rs               console input: KISS frames from the host, requests to the node
  src/rnode.rs              KISS / RNode modem, loratool's SetHardware commands
  src/settings.rs           runtime radio settings, flash format
  src/storage.rs            what's kept in flash: settings, Bluetooth, identity, contacts
  src/console.rs            text logs
  src/config.rs             compile-time constants
boards/faketec-nrf52840/    firmware for the Faketec
  src/main.rs               clocks, pins, SPI, watchdog, startup
  src/board.rs              module options, battery ADC, temperature, low power
  src/usblog.rs             USB serial: logs out, KISS in
  memory.x                  flash layout for the UF2 bootloader (app at 0x26000)
  tools/uf2conv.py          Microsoft's UF2 converter
boards/heltec-v3/           firmware for the Heltec V3 (ESP32-S3)
  src/main.rs               clocks/runtime (esp-rtos), pins, SPI, watchdog, startup
  src/board.rs              battery ADC, temperature, flash, reset reason
  src/console.rs            UART console: logs out, KISS in
  fhs.nix / shell.nix       FHS environment for the Xtensa Rust toolchain on NixOS
tools/loratool.py           host tool: configure a board over its serial port
```

## Building

Needs a stable Rust toolchain with the `thumbv7em-none-eabihf` target (`rust-toolchain.toml`
pulls it in automatically). On NixOS, `nix-shell` at the repo root provides `rustup`,
`probe-rs` and Python.

```sh
cd boards/faketec-nrf52840
cargo build --release                      # HT-RA62
cargo build --release --features ra01sh    # RA-01SH
```

Host tests:

```sh
cd loratool-core && cargo test
```

## Building and flashing the Heltec V3 (ESP32-S3)

The ESP32-S3 needs Espressif's Rust fork (Xtensa). On NixOS its prebuilt binaries only run
in an FHS environment, provided by `boards/heltec-v3/fhs.nix`:

```sh
cd boards/heltec-v3
nix-shell                                   # FHS shell (shell.nix)
espup install --targets esp32s3             # once: installs the "esp" toolchain
. ~/export-esp.sh
cargo build --release
espflash flash --port /dev/ttyUSB0 target/xtensa-esp32s3-none-elf/release/heltec-v3
```

`espflash` writes the ESP-IDF second-stage bootloader, the partition table and the app;
saved settings (0x9000) are kept. The chip's ROM bootloader can't be overwritten, so the
board can always be reflashed. `loratool.py dfu` just reboots on this board:
`espflash` enters the ROM download mode by itself.

## Flashing (UF2 bootloader, no debug probe)

Prebuilt firmware: see [docs/flashing](docs/flashing/) for each board.

The boards ship with the Adafruit nRF52 UF2 bootloader and SoftDevice S140 6.1.1, so the
application starts at `0x26000` (`memory.x`). Check `SoftDevice:` in `INFO_UF2.TXT`; a
different version means a different start address.

1. Convert the build to UF2 (family `0xADA52840`):
   ```sh
   llvm-objcopy -O binary target/thumbv7em-none-eabihf/release/faketec-nrf52840 target/repeater.bin
   python3 tools/uf2conv.py -c -b 0x26000 -f 0xADA52840 -o target/repeater.uf2 target/repeater.bin
   ```
2. Run `tools/loratool.py PORT dfu`, or **double-tap** RST to GND. A `NICENANO` drive appears.
3. Copy `target/repeater.uf2` to the drive. The board reboots into the new firmware.

This only writes the application area: the bootloader and SoftDevice are untouched.
The watchdog may keep running in the bootloader, so copy the file within 5 minutes.

## Configuration

Settings are changed with [`tools/loratool.py`](tools/loratool.py) (Python 3 + pyserial),
which talks KISS to the board (loratool's commands travel in KISS SetHardware frames, see
[`docs/kiss-and-rnode.md`](docs/kiss-and-rnode.md)). There is no text shell on the board.
On a fresh board the radio stays off until frequency, bandwidth, SF and coding rate are all
set; a `preset` sets them in one go. Changes apply immediately (no reboot) and are saved,
so they survive reboots and firmware updates; `--no-save` (before the command) only applies them.

```
$ tools/loratool.py /dev/ttyACM0 info
...
settings    freq=869.618 MHz bw=62.5 kHz sf=8 cr=4/8 sync=0x12 preamble=16 power=22 dBm ...
$ tools/loratool.py /dev/ttyACM0 set repeat on duty 5
saved: ... repeat=on ... duty=5% ...
```

| Command | |
|---|---|
| `info` | version, node id, uptime, radio state, battery, temperature, last reset, watchdog resets, low-battery shutdowns, radio errors, frame counters, airtime used in the last hour, settings |
| `set <key> <value> ...` | one or more settings, see the keys below (`set --help`) |
| `preset` | list named presets: MeshCore (`mc-*`) and Meshtastic EU_868 / US (`mt-*`) |
| `preset <name>` | apply one, e.g. `preset mc-eu-uk-narrow` |
| `send <text>` | transmit a text message (`LRT` + sender id + UTF-8 text, up to 248 bytes); a client on the receiving side shows the text |
| `reticulum ...` | the node's own address and transport mode, see [below](#reticulum-settings) |
| `clear` | unset everything, radio off (and erase the stored settings) |
| `save` | store the current settings in flash (page `0xF3000` on the Faketec) |
| `reboot` | restart |
| `dfu` | restart into the UF2 bootloader, no double-tap needed (Faketec) |

| Key | |
|---|---|
| `freq <MHz\|Hz>` | e.g. `freq 869.618` |
| `bw <kHz>` | 7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500 |
| `sf <7..12>` / `cr <5..8>` | spreading factor / coding rate 4/5..4/8 |
| `sync <byte>` | legacy sync word, e.g. `0x12` |
| `preamble <n>` | preamble symbols the network uses: sent as is. When receiving the board expects at least 32, and at least what RNodes send, so shorter ones are fine too. Set it if your network uses more than that: a receiver that expects fewer than are sent can miss most frames. Default **16**. With `transport on` RNode's length is used instead, with `meshcore on` MeshCore's, with both the longer one |
| `power <dBm>` | -9..22 |
| `repeat <on\|off>` | retransmit received frames (blind repeater); off = listen and log only. Default **off** |
| `meshcore <on\|off>` | [MeshCore repeater](#meshcore-repeater), instead of `repeat` (experimental). Default **off** |
| `duty <percent\|off>` | max share of each hour spent transmitting; frames over budget are dropped. Default **10%** (EU 869.4–869.65 MHz limit). `preset` sets the band's limit (values from Meshtastic's region table: EU 868/433 and TH 10%, US/AU/NZ/BR none): to use another, set `duty` after it |
| `rxsleep <on\|off>` | save power: while idle the radio sleeps for as long as it can still catch a preamble of the length the network uses (`preamble`, or RNode's with `transport on` and MeshCore's with `meshcore on`). Works only if that is long enough: with RNodes at SF8/250 kHz an RA-01SH sleeps almost half the time; boards whose radio has a TCXO (HT-RA62, Heltec) wake up too slowly for that and need faster settings, e.g. SF7/250 kHz. At slow settings there's little or no room. `info` tells if it's in use. Senders with a shorter preamble are missed, and so may be very weak ones. Not in RNode mode. Default **off** |

**Known limit:** every `loratool.py` command, even `info`, briefly puts the board in KISS
mode. Repeating, transport, MeshCore and announces pause, and frames arriving in that moment can be missed. Now and then is fine; don't poll a working repeater in a
loop.

### Reticulum settings

| `reticulum ...` | |
|---|---|
| `status` | the node's address, these settings, the allowed contacts and the time |
| `transport <on\|off>` | Reticulum transport node, instead of `repeat` (experimental). Default **off** |
| `announce <on\|off>` | announce the node's own address every 2 hours. Announces are public. Default **on**, but silent until its proof of work is calculated: `reticulum announce on` (or `allow`) does it, once per board |
| `confirm <off\|contacts\|on>` | the node confirms messages sent to its own address, and apps show "delivered". `contacts`: only from the allowed ones (see `allow`). `on`: anything from anyone, at most one every 5 s. Default **off** |
| `allow <address>` / `remove <address>` | contacts (LXMF addresses) the node trusts for the time, and whose messages it reads. The board has no clock: until it hears an announce from one of them, its own announces carry the seconds since boot, and who still knows it from before ignores them. Write it `status` to get battery, uptime and all the counters; it can't answer apps that require a proof of work from senders. Long messages and attachments aren't received |

## Logs

```sh
picocom /dev/serial/by-id/usb-loratool_loratool_0001-if00
```

Outside a KISS session the console prints only failures (radio doesn't start, radio errors,
watchdog not started, panics) and battery events; a healthy board is silent. Status is in
`loratool.py info`. Frames are not logged: a KISS program on the port gets the received ones (see
[RNode mode](#rnode-mode-reticulum)), and `loratool.py info` shows the counters (received,
sent, CRC/header errors, duplicates, duty-cycle drops, airtime...).

## Data in the announce

A fifth value in LXMF's msgpack list, which apps ignore: a byte string of 12 bytes,
little-endian. Small enough that the announce still fits in one LoRa frame when another
transport node adds its id. Node id, battery and days up are in the name.

| Offset | Size | Field |
|---|---|---|
| 0 | 3 | firmware version (major, minor, patch) |
| 3 | 1 | temperature, °C, signed (-128 = unknown) |
| 4 | 1 | last reboot cause: 0 unknown, 1 power-on, 2 pin, 3 watchdog, 4 software, 5 lockup |
| 5 | 1 | watchdog resets since power-on |
| 6 | 2 | frames received (wraps around) |
| 8 | 2 | frames sent (wraps around) |
| 10 | 1 | frames not sent: queue full or duty-cycle limit |
| 11 | 1 | low-battery shutdowns since boot |

One-byte counters stop at 255. The version is loratool's, from `version` in
`loratool-core/Cargo.toml` (the same on every board). Bump it for every firmware you deploy.

## Testing with real nodes

Example with the default settings, using MeshCore and RNode:

1. Set the repeater to `repeat on` and check its counters with `loratool.py PORT info`.
2. **MeshCore**: set a node to 869.618 MHz / 62.5 kHz / SF8 / CR5 and send an advert or a
   channel message. Expect `received` and `sent` to go up by one.
3. **RNode**: same parameters in the Reticulum interface config; send a large LXMF message.
   Expect two frames received and two sent.
4. Frames echoed back by other repeaters are counted as duplicates.

## Porting to another board

Create `boards/<name>/` with that chip's HAL, then:

1. Build the `lora-phy` driver for its radio and pins.
2. Install a `log` backend and an `embassy-time` driver.
3. Implement `loratool_core::Board`: node id, firmware version, battery, save settings,
   reboot, bootloader, and optionally temperature, reset info, watchdog and low power.
4. For the console (USB serial, UART...): feed received bytes to
   `loratool_core::host::Input::feed`.
5. Load what's saved (`storage::load`), call `Node::start`, then `Node::start_radio` in a loop.

## License

[MIT](LICENSE). `tools/uf2conv.py` and `uf2families.json` are from
[microsoft/uf2](https://github.com/microsoft/uf2) (MIT).
