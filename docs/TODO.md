# TODO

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
