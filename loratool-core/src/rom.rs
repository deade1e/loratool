//! RNode "EEPROM" for `rnodeconf` (`CMD_ROM_READ`).
//!
//! Official RNodes keep device info (model, serial, checksum, signature) and
//! the TNC-mode radio settings in a small EEPROM area; `rnodeconf` reads it
//! and refuses to work with a device whose info isn't valid. We have no such
//! area: the image is built when asked, from the node id and the saved
//! settings, so nothing extra lives in flash.
//!
//! The device reports itself as a homebrew RNode (product 0xF0, model 0xFE,
//! "band capabilities unknown"): `rnodeconf` knows it, and has no official
//! firmware for it, so it never tries to flash one over loratool. The
//! signature is left empty (all 0xFF, like an unsigned homebrew device), so
//! `rnodeconf` reports the device as unverified.

use crate::settings::Settings;
use md5::{Digest, Md5};

const PRODUCT_HOMEBREW: u8 = 0xF0;
const MODEL_UNKNOWN_BAND: u8 = 0xFE;
const HW_REV: u8 = 0x01;
/// "Info valid" / "TNC config valid" marker bytes.
const INFO_LOCK: u8 = 0x73;
const CONF_OK: u8 = 0x73;

// Layout (rnodeconf `ROM.ADDR_*`).
const ADDR_PRODUCT: usize = 0x00;
const ADDR_MODEL: usize = 0x01;
const ADDR_HW_REV: usize = 0x02;
const ADDR_SERIAL: usize = 0x03;
const ADDR_MADE: usize = 0x07;
const ADDR_CHKSUM: usize = 0x0B;
const ADDR_INFO_LOCK: usize = 0x9B;
const ADDR_CONF_SF: usize = 0x9C;
const ADDR_CONF_CR: usize = 0x9D;
const ADDR_CONF_TXP: usize = 0x9E;
const ADDR_CONF_BW: usize = 0x9F;
const ADDR_CONF_FREQ: usize = 0xA3;
const ADDR_CONF_OK: usize = 0xA7;
/// Size sent to the host; everything after the TNC config (Bluetooth,
/// display, WiFi options) reads as erased (0xFF = defaults).
pub(crate) const ROM_LEN: usize = 0xC8;

/// Device info and TNC config (the radio settings a TNC-mode RNode starts
/// with), if `s` is complete.
pub(crate) fn image(serial: u32, s: &Settings) -> [u8; ROM_LEN] {
    let mut b = [0xFF; ROM_LEN];
    b[ADDR_PRODUCT] = PRODUCT_HOMEBREW;
    b[ADDR_MODEL] = MODEL_UNKNOWN_BAND;
    b[ADDR_HW_REV] = HW_REV;
    b[ADDR_SERIAL..ADDR_SERIAL + 4].copy_from_slice(&serial.to_be_bytes());
    // Manufacturing time (unix seconds): unknown.
    b[ADDR_MADE..ADDR_MADE + 4].copy_from_slice(&[0; 4]);
    // MD5 over product, model, hw rev, serial and made: rnodeconf only
    // accepts the info when this matches.
    let sum = Md5::digest(&b[ADDR_PRODUCT..ADDR_CHKSUM]);
    b[ADDR_CHKSUM..ADDR_CHKSUM + 16].copy_from_slice(&sum);
    b[ADDR_INFO_LOCK] = INFO_LOCK;
    if s.is_complete() {
        b[ADDR_CONF_SF] = s.sf;
        b[ADDR_CONF_CR] = s.cr;
        b[ADDR_CONF_TXP] = s.tx_power_dbm as u8;
        b[ADDR_CONF_BW..ADDR_CONF_BW + 4].copy_from_slice(&s.bandwidth_hz.to_be_bytes());
        b[ADDR_CONF_FREQ..ADDR_CONF_FREQ + 4].copy_from_slice(&s.frequency_hz.to_be_bytes());
        b[ADDR_CONF_OK] = CONF_OK;
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn image_like_rnodeconf_expects() {
        let s = Settings { frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 8, cr: 5, tx_power_dbm: 14, ..Settings::UNCONFIGURED };
        let b = image(0x0102_0304, &s);
        assert_eq!(&b[..7], &[0xF0, 0xFE, 0x01, 1, 2, 3, 4]);
        // MD5 of F0 FE 01 01020304 00000000, computed with Python's hashlib.
        let expected = [0x0c, 0x94, 0xb1, 0x22, 0xe0, 0xb6, 0xaf, 0xde, 0x4f, 0x54, 0xe8, 0xd1, 0xf5, 0x05, 0xb2, 0xb9];
        assert_eq!(b[ADDR_CHKSUM..ADDR_CHKSUM + 16], expected);
        assert_eq!(b[ADDR_INFO_LOCK], 0x73);
        assert_eq!(&b[ADDR_CONF_SF..=ADDR_CONF_OK], &[8, 5, 14, 0, 0, 0xF4, 0x24, 0x33, 0xD5, 0x51, 0x50, 0x73]);
        // No complete settings: config marked invalid.
        let b = image(0, &Settings::UNCONFIGURED);
        assert_eq!(b[ADDR_CONF_OK], 0xFF);
    }
}
