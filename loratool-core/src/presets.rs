//! Named radio presets for common LoRa mesh networks, applied with the shell
//! command `preset <name>`. A preset sets frequency, bandwidth, SF, coding
//! rate, sync word and preambles; TX power and beacon interval are kept.
//!
//! Sources (fetched 2026-12-17; re-check them if a network changes settings):
//! - MeshCore (`mc-*`): the suggested presets the MeshCore app downloads from
//!   <https://api.meshcore.nz/api/v1/config>. Sync word 0x12 and 16-symbol
//!   preamble from MeshCore's `CustomSX1262.h` (`SYNC_WORD_PRIVATE`, 16).
//!   The `2B`/`3B` in some app descriptions is the path hash size, a
//!   protocol setting, not a radio one.
//! - Meshtastic (`mt-*`): bandwidth/SF/CR from `modemPresetToParams` in
//!   `src/mesh/MeshRadio.h`, sync word 0x2B and 16-symbol preamble from
//!   `RadioLibInterface.h` / `RadioInterface.h`. The frequency is the
//!   default slot Meshtastic picks for the default channel: djb2 hash of the
//!   preset's display name modulo the number of slots in the region
//!   (`RadioInterface::applyModemConfig`), recomputed in the tests below.
//!   Only EU_868 and US regions are included; 500 kHz presets don't fit in
//!   EU_868 (Meshtastic itself falls back to LongFast there).
//!
//! Duty cycle per preset: from Meshtastic's region table (`RDEF` entries in
//! `src/mesh/RadioInterface.cpp`): EU_868 and EU_433 10%, TH 10%; US, ANZ
//! (Australia, New Zealand) and BR_902 100% (no limit). Canada uses the US
//! entry; Costa Rica and Vietnam have none there, so their presets leave the
//! duty setting unchanged. This is Meshtastic's reading of each country's
//! rules, not legal advice.
//!
//! Caveats:
//! - 433 MHz presets need a 433 MHz module; the HT-RA62 / RA-01SH are
//!   868/915 MHz parts and will perform poorly there.
//! - A Meshtastic channel with a custom name or slot uses another frequency.

/// One named set of radio parameters.
pub struct Preset {
    /// Shell name, e.g. `mc-eu-uk-narrow`.
    pub name: &'static str,
    /// Human-readable name as the source project shows it.
    pub label: &'static str,
    pub frequency_hz: u32,
    pub bandwidth_hz: u32,
    pub sf: u8,
    /// Coding rate denominator (5 = 4/5 ... 8 = 4/8).
    pub cr: u8,
    pub sync_word: u8,
    /// Used for both TX and RX preamble.
    pub preamble: u16,
    /// Duty-cycle limit of the band, applied with the preset unless
    /// `presetduty` is off. `Some(0)` = no limit there, `None` = unknown
    /// (the current duty setting is kept).
    pub duty_percent: Option<u8>,
}

pub const PRESETS: &[Preset] = &[
    Preset { name: "mc-australia", label: "Australia", frequency_hz: 915_800_000, bandwidth_hz: 250_000, sf: 10, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-australia-narrow", label: "Australia (Narrow)", frequency_hz: 916_575_000, bandwidth_hz: 62_500, sf: 7, cr: 7, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-australia-mid", label: "Australia (Mid)", frequency_hz: 915_075_000, bandwidth_hz: 125_000, sf: 9, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-australia-sa-wa", label: "Australia: SA, WA", frequency_hz: 923_125_000, bandwidth_hz: 62_500, sf: 8, cr: 8, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-australia-qld", label: "Australia: QLD", frequency_hz: 923_125_000, bandwidth_hz: 62_500, sf: 8, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-brazil", label: "Brazil", frequency_hz: 923_125_000, bandwidth_hz: 62_500, sf: 8, cr: 8, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-canada", label: "Canada", frequency_hz: 910_525_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-costa-rica", label: "Costa Rica", frequency_hz: 910_525_000, bandwidth_hz: 125_000, sf: 11, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: None },
    Preset { name: "mc-eu-uk-narrow", label: "EU/UK (Narrow)", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 8, cr: 8, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-eu-uk-deprecated", label: "EU/UK (Deprecated)", frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 11, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-czech-republic-narrow", label: "Czech Republic (Narrow)", frequency_hz: 869_432_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-eu-433mhz-long-range", label: "EU 433MHz (Long Range)", frequency_hz: 433_650_000, bandwidth_hz: 250_000, sf: 11, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-eu-433mhz-narrow", label: "EU 433MHz (Narrow)", frequency_hz: 433_650_000, bandwidth_hz: 62_500, sf: 8, cr: 8, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-hungary", label: "Hungary", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-netherlands", label: "Netherlands", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-netherlands-limburg", label: "Netherlands (Limburg)", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 8, cr: 8, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-new-zealand-narrow", label: "New Zealand (Narrow)", frequency_hz: 917_375_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-new-zealand-gisborne", label: "New Zealand (Gisborne)", frequency_hz: 917_375_000, bandwidth_hz: 250_000, sf: 11, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-portugal-433", label: "Portugal 433", frequency_hz: 433_375_000, bandwidth_hz: 62_500, sf: 9, cr: 6, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-portugal-868", label: "Portugal 868", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 7, cr: 6, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-slovakia", label: "Slovakia", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-switzerland", label: "Switzerland", frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 8, cr: 8, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-thailand", label: "Thailand", frequency_hz: 921_000_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mc-usa", label: "USA", frequency_hz: 910_525_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-usa-southern-california", label: "USA - Southern California", frequency_hz: 927_875_000, bandwidth_hz: 62_500, sf: 7, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mc-vietnam-narrow", label: "Vietnam (Narrow)", frequency_hz: 920_250_000, bandwidth_hz: 62_500, sf: 8, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: None },
    Preset { name: "mc-vietnam-deprecated", label: "Vietnam (Deprecated)", frequency_hz: 920_250_000, bandwidth_hz: 250_000, sf: 11, cr: 5, sync_word: 0x12, preamble: 16, duty_percent: None },
    Preset { name: "mt-shortfast-eu868", label: "Meshtastic ShortFast (EU_868)", frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 7, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-shortslow-eu868", label: "Meshtastic ShortSlow (EU_868)", frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 8, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-mediumfast-eu868", label: "Meshtastic MediumFast (EU_868)", frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 9, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-mediumslow-eu868", label: "Meshtastic MediumSlow (EU_868)", frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 10, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-longfast-eu868", label: "Meshtastic LongFast (EU_868)", frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 11, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-longmod-eu868", label: "Meshtastic LongMod (EU_868)", frequency_hz: 869_587_500, bandwidth_hz: 125_000, sf: 11, cr: 8, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-longslow-eu868", label: "Meshtastic LongSlow (EU_868)", frequency_hz: 869_462_500, bandwidth_hz: 125_000, sf: 12, cr: 8, sync_word: 0x2b, preamble: 16, duty_percent: Some(10) },
    Preset { name: "mt-shortturbo-us", label: "Meshtastic ShortTurbo (US)", frequency_hz: 926_750_000, bandwidth_hz: 500_000, sf: 7, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-shortfast-us", label: "Meshtastic ShortFast (US)", frequency_hz: 918_875_000, bandwidth_hz: 250_000, sf: 7, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-shortslow-us", label: "Meshtastic ShortSlow (US)", frequency_hz: 920_625_000, bandwidth_hz: 250_000, sf: 8, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-mediumfast-us", label: "Meshtastic MediumFast (US)", frequency_hz: 913_125_000, bandwidth_hz: 250_000, sf: 9, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-mediumslow-us", label: "Meshtastic MediumSlow (US)", frequency_hz: 914_875_000, bandwidth_hz: 250_000, sf: 10, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-longfast-us", label: "Meshtastic LongFast (US)", frequency_hz: 906_875_000, bandwidth_hz: 250_000, sf: 11, cr: 5, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-longmod-us", label: "Meshtastic LongMod (US)", frequency_hz: 902_687_500, bandwidth_hz: 125_000, sf: 11, cr: 8, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-longslow-us", label: "Meshtastic LongSlow (US)", frequency_hz: 905_312_500, bandwidth_hz: 125_000, sf: 12, cr: 8, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
    Preset { name: "mt-longturbo-us", label: "Meshtastic LongTurbo (US)", frequency_hz: 908_750_000, bandwidth_hz: 500_000, sf: 11, cr: 8, sync_word: 0x2b, preamble: 16, duty_percent: Some(0) },
];

pub fn find(name: &str) -> Option<&'static Preset> {
    PRESETS.iter().find(|p| p.name.eq_ignore_ascii_case(name))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::Settings;

    #[test]
    fn all_presets_valid_and_unique() {
        for (i, p) in PRESETS.iter().enumerate() {
            let s = Settings {
                frequency_hz: p.frequency_hz,
                bandwidth_hz: p.bandwidth_hz,
                sf: p.sf,
                cr: p.cr,
                sync_word: p.sync_word,
                tx_preamble: p.preamble,
                rx_preamble: p.preamble,
                ..Settings::UNCONFIGURED
            };
            assert_eq!(s.validate(), Ok(()), "{}", p.name);
            assert!(PRESETS[i + 1..].iter().all(|q| q.name != p.name), "duplicate {}", p.name);
        }
    }

    /// Meshtastic's slot selection: djb2(display name) % slots,
    /// freq = start + bw/2 + slot * bw (all in Hz here).
    #[test]
    fn meshtastic_frequencies_match_formula() {
        fn djb2(s: &str) -> u32 {
            s.bytes().fold(5381u32, |h, c| h.wrapping_mul(33).wrapping_add(c as u32))
        }
        let names = [
            ("shortturbo", "ShortTurbo"),
            ("shortfast", "ShortFast"),
            ("shortslow", "ShortSlow"),
            ("mediumfast", "MediumFast"),
            ("mediumslow", "MediumSlow"),
            ("longfast", "LongFast"),
            ("longmod", "LongMod"),
            ("longslow", "LongSlow"),
            ("longturbo", "LongTurbo"),
        ];
        let regions = [("eu868", 869_400_000u32, 869_650_000u32), ("us", 902_000_000, 928_000_000)];
        let mut checked = 0;
        for p in PRESETS.iter().filter(|p| p.name.starts_with("mt-")) {
            let (_, display) = names.iter().find(|(n, _)| p.name.starts_with(&["mt-", n, "-"].concat())).unwrap();
            let (_, start, end) = regions.iter().find(|(r, _, _)| p.name.ends_with(r)).unwrap();
            let slots = (end - start) / p.bandwidth_hz;
            let slot = djb2(display) % slots;
            assert_eq!(p.frequency_hz, start + p.bandwidth_hz / 2 + slot * p.bandwidth_hz, "{}", p.name);
            checked += 1;
        }
        assert_eq!(checked, 16);
        assert_eq!(find("mt-longfast-eu868").unwrap().duty_percent, Some(10));
        assert_eq!(find("mt-longfast-us").unwrap().duty_percent, Some(0));
        assert_eq!(find("mc-eu-uk-narrow").unwrap().duty_percent, Some(10));
        assert_eq!(find("mc-vietnam-narrow").unwrap().duty_percent, None);
        // Well-known value: Meshtastic US LongFast default is 906.875 MHz.
        assert_eq!(find("mt-longfast-us").unwrap().frequency_hz, 906_875_000);
    }
}
