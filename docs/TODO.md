# TODO

## A radio that doesn't start: no low-battery cutoff

The board stays on, serves the host and tries again every minute
(`Node::radio_failed`), but the low-battery cutoff only runs with a working
radio, so the battery can drain completely.

## CAD access loses the frame that made CAD busy

Seen in the 3-board test (Faketec HT-RA62 + Heltec V3 bursting, Faketec RA-01SH
listening): with
`access cad` a sending board misses one of the other board's frames in runs
where it had "CAD busy" events. The listener receives everything with no
errors, so these aren't collisions. `access csma` never leaves RX and doesn't
have the problem.

Likely cause: lora-phy's CAD listens for 8 symbols (~33 ms of a 65 ms preamble
at SF8/62.5 kHz) and then drops to standby. By the time `listen()` has set up
RX again, too little preamble is left to lock onto.

Fix: fork lora-phy (lora-rs, rev fdc0f74, `sx126x/mod.rs` `do_cad`) and make
the CAD exit mode selectable. With CAD_RX (0x01) the SX1262 switches to RX by
itself when it detects activity. That needs an RX timeout and the RX
interrupts enabled during CAD. Then, in `node.rs`, after a busy CAD, wait for
that frame instead of re-programming RX. Re-run the 3-board test to confirm.
Upstream the change as a PR afterwards. Don't shorten the CAD symbol count
instead: fewer symbols miss real transmissions.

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
