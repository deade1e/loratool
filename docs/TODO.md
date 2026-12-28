# TODO

## A radio that doesn't start: no low-battery cutoff

The board stays on, serves the host and tries again every minute
(`Node::radio_failed`), but the low-battery cutoff only runs with a working
radio, so the battery can drain completely.

## Bluetooth LE: test on hardware

Booting, USB and saving settings / Bluetooth on-off (also while it's on) are
tested on the Faketec and Heltec V3. No device has connected over Bluetooth yet
(the dev PC has none). To check with a phone (Sideband, Columba or nRF Connect):
- Pairing, reconnecting after a reboot, and a long RNode session.
- Saving settings while connected: the Heltec's flash writes block
  interrupts for tens of ms (the Faketec's go through MPSL timeslots).
- Faketec: the low-battery current is as before, now that MPSL owns the clocks.

Versions: trouble-host is in the core. Boards needn't share its bt-hci
version: esp-radio (bt-hci 0.9) and trouble-host 0.8 (0.10) meet at the
separate `bt-hci-transport` 0.1 traits. nrf-sdc implements bt-hci's own
Controller trait, so it must use the same bt-hci as trouble-host.
