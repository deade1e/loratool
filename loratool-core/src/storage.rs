//! What the node keeps in flash: radio settings, Bluetooth state, Reticulum
//! identity and contacts. The board only reads and writes ([`Storage`]); each
//! record checks itself (magic and checksum), so erased flash or leftovers of
//! another firmware count as nothing saved.

use crate::rns::{identity, lxmf_service};
use crate::settings::{self, Settings};
use crate::ble;
use core::future::Future;

/// Records, each in its own flash page.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Record {
    Settings,
    Bluetooth,
    Identity,
    Contacts,
}

/// Non-volatile memory. Firmware updates must leave it alone.
pub trait Storage {
    /// The first `N` bytes of a record's page. `None` if reading failed.
    fn read<const N: usize>(&mut self, r: Record) -> Option<[u8; N]>;

    /// Replace a record. `N` is a multiple of 4.
    /// Written as `-> impl Future` for the reason given in `Board`.
    fn write<const N: usize>(&mut self, r: Record, b: &[u8; N]) -> impl Future<Output = Result<(), ()>>;
}

/// At boot, before anything uses them: take the saved settings and Bluetooth
/// state into use. Without any the board starts unconfigured.
pub fn load(flash: &mut impl Storage) {
    if let Some(s) = flash.read::<{ Settings::STORED_LEN }>(Record::Settings).and_then(|b| Settings::from_bytes(&b)) {
        let _ = settings::init(s);
    }
    if let Some(b) = flash.read(Record::Bluetooth) {
        ble::init(&b);
    }
}

/// Our Reticulum identity's secret, made and saved at the first boot.
/// `random` fills it from a true random generator, or returns `None`. `None`
/// if something failed (try again next boot).
pub async fn load_or_make_identity(
    flash: &mut impl Storage,
    random: impl FnOnce(&mut [u8; identity::SECRET_LEN]) -> Option<()>,
) -> Option<[u8; identity::SECRET_LEN]> {
    // Only a page that was read and holds no identity gets a new one.
    if let Some(secret) = identity::from_stored(&flash.read(Record::Identity)?) {
        return Some(secret);
    }
    let mut secret = [0; identity::SECRET_LEN];
    random(&mut secret)?;
    save(flash, Record::Identity, &identity::to_stored(&secret)).await.ok()?;
    Some(secret)
}

/// Incomplete settings (e.g. after `clear`) erase the saved ones, so the
/// board boots unconfigured.
pub(crate) async fn save_settings(flash: &mut impl Storage, s: &Settings) -> Result<(), ()> {
    let b = if s.is_complete() { s.to_bytes() } else { [0xFF; Settings::STORED_LEN] };
    save(flash, Record::Settings, &b).await
}

pub(crate) async fn save_bluetooth(flash: &mut impl Storage) -> Result<(), ()> {
    save(flash, Record::Bluetooth, &ble::to_bytes()).await
}

pub(crate) fn load_contacts(flash: &mut impl Storage) -> Option<lxmf_service::Config> {
    lxmf_service::Config::from_stored(&flash.read(Record::Contacts)?)
}

pub(crate) async fn save_contacts(flash: &mut impl Storage, c: &lxmf_service::Config) -> Result<(), ()> {
    save(flash, Record::Contacts, &c.to_stored()).await
}

/// Write a record and read it back. Skipped if nothing would change, to
/// spare the flash (rated for ~10,000 erase cycles).
async fn save<const N: usize>(flash: &mut impl Storage, r: Record, b: &[u8; N]) -> Result<(), ()> {
    if flash.read(r).as_ref() == Some(b) {
        return Ok(());
    }
    flash.write(r, b).await?;
    if flash.read(r).as_ref() == Some(b) { Ok(()) } else { Err(()) }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use embassy_futures::block_on;

    /// Flash in RAM.
    pub(crate) struct Ram {
        pages: [[u8; 256]; 4],
        writes: usize,
        /// Reading fails / writing does nothing.
        unreadable: bool,
        stuck: bool,
    }

    impl Ram {
        pub(crate) const ERASED: Self = Self { pages: [[0xFF; 256]; 4], writes: 0, unreadable: false, stuck: false };
    }

    impl Storage for Ram {
        fn read<const N: usize>(&mut self, r: Record) -> Option<[u8; N]> {
            if self.unreadable { None } else { self.pages[r as usize].first_chunk().copied() }
        }

        async fn write<const N: usize>(&mut self, r: Record, b: &[u8; N]) -> Result<(), ()> {
            self.writes += 1;
            if !self.stuck {
                self.pages[r as usize] = [0xFF; 256];
                self.pages[r as usize][..N].copy_from_slice(b);
            }
            Ok(())
        }
    }

    #[test]
    fn settings_saved_and_erased() {
        let mut f = Ram::ERASED;
        let stored = |f: &mut Ram| f.read(Record::Settings).and_then(|b: [u8; Settings::STORED_LEN]| Settings::from_bytes(&b));
        let s = Settings { frequency_hz: 869_525_000, bandwidth_hz: 250_000, sf: 8, cr: 5, ..Settings::UNCONFIGURED };
        assert_eq!(block_on(save_settings(&mut f, &s)), Ok(()));
        assert_eq!(stored(&mut f), Some(s));
        // The same again isn't written.
        assert_eq!(block_on(save_settings(&mut f, &s)), Ok(()));
        assert_eq!(f.writes, 1);
        assert_eq!(block_on(save_settings(&mut f, &Settings::UNCONFIGURED)), Ok(()));
        assert_eq!(stored(&mut f), None);
        // A write that didn't work is noticed.
        f.stuck = true;
        assert_eq!(block_on(save_settings(&mut f, &s)), Err(()));
    }

    #[test]
    fn identity_is_made_only_once() {
        let mut f = Ram::ERASED;
        let make = |byte: u8, f: &mut Ram| {
            block_on(load_or_make_identity(f, |s| {
                s.fill(byte);
                Some(())
            }))
        };
        let first = Some([1; identity::SECRET_LEN]);
        assert_eq!(make(1, &mut f), first);
        assert_eq!(make(2, &mut f), first);
        // Not replaced just because it can't be read now.
        f.unreadable = true;
        assert_eq!(make(3, &mut f), None);
        f.unreadable = false;
        assert_eq!(make(4, &mut f), first);
        // Neither random numbers nor saving may fail.
        let mut f = Ram::ERASED;
        assert_eq!(block_on(load_or_make_identity(&mut f, |_| None)), None);
        f.stuck = true;
        assert_eq!(make(5, &mut f), None);
    }

    #[test]
    fn contacts_come_back() {
        let mut f = Ram::ERASED;
        assert_eq!(load_contacts(&mut f), None);
        let c = lxmf_service::Config { contacts: heapless::Vec::from_slice(&[[7; 16]]).unwrap(), ..Default::default() };
        assert_eq!(block_on(save_contacts(&mut f, &c)), Ok(()));
        assert_eq!(load_contacts(&mut f), Some(c));
    }
}
