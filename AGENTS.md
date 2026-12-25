# Notes for coding agents

`README.md` has the features, pins, layout, settings, build and flash steps. This file
only has what is easy to get wrong.

## Rules

- Commit, push and flash only when asked.
- Never build, test or run third-party projects (Reticulum, RNode firmware, ...) on the
  host. Reading their source is fine. Ask before adding a dependency.
- Don't put personal data, node ids or Reticulum identities in the repo.
- Radio logic goes in `loratool-core`; a board crate only has hardware code.

## Build and test (NixOS)

All from the repo root. The four are independent and can run in parallel, except that the
two Faketec builds overwrite each other unless one gets its own `--target-dir`.

```sh
(cd loratool-core && nix-shell ../shell.nix --run 'cargo test')
(cd boards/faketec-nrf52840 && nix-shell ../../shell.nix --run 'cargo build --release')   # HT-RA62
(cd boards/faketec-nrf52840 && nix-shell ../../shell.nix --run 'cargo build --release --features ra01sh --target-dir target/ra01sh')
(cd boards/heltec-v3 && $(nix-build fhs.nix --no-out-link)/bin/esp-rust -c '. ~/export-esp.sh; cargo build --release')
```

Only `loratool-core` has tests. A change there affects every board: build all three.
The settings flash format (`settings.rs`) and the status record (`status.rs`) are
duplicated in `tools/loratool.py`: change both sides.

## Flashing

- `/dev/ttyACM*` numbers can swap after a reboot. Run `loratool.py PORT info` before and
  after flashing and compare the node id.
- Flash one Faketec at a time: they all show up as the same `NICENANO` drive.
- Firmware can't tell which module is fitted: ask whether it's an HT-RA62 or an RA-01SH.
- Saved settings survive flashing. The transport path table doesn't survive a reboot:
  apps have to announce again.

## Traps

- **Preamble:** a receiver set to fewer symbols than the sender uses silently misses some
  frames. RNodes' length depends on SF and bandwidth (`rnode_preamble` in `rnode.rs`).
  It's automatic in RNode and transport mode; for blind repeat set `rxpre` by hand.
- **`access`:** RNodes use CSMA. `cad` can lose frames that arrive just before sending.
- **Bluetooth:** a connected Bluetooth host takes the board over and USB stops answering.
  A paired phone can reconnect seconds after a reset.
- **Heltec serial port:** opening it with DTR/RTS changed one at a time resets the board.
- **Heltec power:** it can't detect USB power, so without a battery a floating reading can
  still trigger the low-battery cutoff.
- **Faketec battery "unknown":** the divider resistors aren't fitted. No cutoff then.
- **`loratool.py`:** saves by default; saving incomplete settings erases the stored ones.
  Use `--no-save` (before the port) for experiments.
- A test that uses RNode mode must leave it at the end, or the board stays a modem.
