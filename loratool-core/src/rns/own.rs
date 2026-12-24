//! This node's own address: an LXMF destination, announced so that the node
//! shows up in messaging apps, with its status in the name.
//!
//! An announce carries the time it was sent, and others ignore one that isn't
//! newer than the last. The board has no clock, so it takes the time from the
//! announces of the contacts allowed over USB (`loratool.py allow`): they are
//! signed, so nobody else can set a wrong time. No contacts, or none heard
//! since boot: no announce.
//!
//! Messages from the contacts are read (and logged, nothing else yet), others
//! are ignored. Packets can be confirmed (`loratool.py set confirm`), the
//! "delivered" of messaging apps: only the contacts' messages, or anything
//! from anyone, which works as a ping.

use super::announce::{self, NAME_HASH_LEN, RANDOM_LEN};
use super::identity::{Identity, PUBLIC_LEN};
use super::lxmf::Message;
use super::packet::Packet;
use super::stamp::{self, STAMP_LEN};
use super::{HASH_LEN, Hash, sha256, truncated_hash};
use crate::rnode::MTU;
use embassy_time::{Duration, Instant};
use heapless::Vec;
use log::info;

pub const CONTACTS: usize = 8;
/// Time between announces, like Reticulum's own node announces.
const INTERVAL: Duration = Duration::from_secs(2 * 3600);
/// Wait before the first one: a contact's announce was just heard, and other
/// nodes are passing it on.
const FIRST_DELAY: Duration = Duration::from_secs(15);
/// Path requests are answered at most this often.
const ANSWER_INTERVAL: Duration = Duration::from_secs(30);
/// Packets are confirmed at most this often, so nobody can use up our airtime.
const CONFIRM_INTERVAL: Duration = Duration::from_secs(5);
/// Encrypted data is at least a 32-byte key, a 16-byte IV, a 16-byte AES
/// block and a 32-byte HMAC, plus more blocks.
const ENCRYPTED_MIN: usize = 32 + 16 + 16 + 32;

pub const NAME_MAX: usize = 48;
/// Link request cost in the stamp extension: Reticulum's default, 12.5 bits.
const LINK_COST: [u8; 2] = [0x80, 12];

/// Kept in flash: magic, stamp, number of contacts, confirm, contacts,
/// checksum.
pub const STORED_LEN: usize = 20 + CONTACTS * HASH_LEN + 4;
const MAGIC: [u8; 4] = *b"LRC\x01";

/// Which packets sent to us to confirm.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[repr(u8)]
pub enum Confirm {
    #[default]
    None = 0,
    /// All, without reading them.
    All = 1,
    /// Messages from the contacts.
    Contacts = 2,
}

impl Confirm {
    fn from_byte(b: u8) -> Option<Self> {
        [Self::None, Self::All, Self::Contacts].into_iter().find(|c| *c as u8 == b)
    }
}

/// What `loratool.py allow` and `set confirm` set.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct Config {
    /// Proof of work for our announces, too slow to find on the board.
    pub stamp: [u8; STAMP_LEN],
    pub contacts: Vec<Hash, CONTACTS>,
    pub confirm: Confirm,
}

impl Config {
    /// From the host: stamp, confirm, then the contacts.
    pub(crate) fn from_host(b: &[u8]) -> Option<Self> {
        let (stamp, rest) = b.split_first_chunk()?;
        let (&confirm, rest) = rest.split_first()?;
        let (contacts, []) = rest.as_chunks::<HASH_LEN>() else { return None };
        Some(Self { stamp: *stamp, contacts: Vec::from_slice(contacts).ok()?, confirm: Confirm::from_byte(confirm)? })
    }

    pub fn to_stored(&self) -> [u8; STORED_LEN] {
        let mut b = [0; STORED_LEN];
        b[..4].copy_from_slice(&MAGIC);
        b[4..18].copy_from_slice(&self.stamp);
        b[18] = self.contacts.len() as u8;
        b[19] = self.confirm as u8;
        for (to, c) in b[20..].chunks_exact_mut(HASH_LEN).zip(&self.contacts) {
            to.copy_from_slice(c);
        }
        let sum = crate::hash(&b[..STORED_LEN - 4]);
        b[STORED_LEN - 4..].copy_from_slice(&sum.to_le_bytes());
        b
    }

    /// `None` for erased flash or garbage.
    pub fn from_stored(b: &[u8; STORED_LEN]) -> Option<Self> {
        let n = (b[18] as usize).min(CONTACTS);
        let mut host: Vec<u8, { STAMP_LEN + 1 + CONTACTS * HASH_LEN }> = Vec::new();
        host.extend_from_slice(&b[4..18]).ok()?;
        host.push(b[19]).ok()?;
        host.extend_from_slice(&b[20..20 + n * HASH_LEN]).ok()?;
        Self::from_host(&host).filter(|c| c.to_stored() == *b)
    }
}

/// For the host: public key, address, stamp, our time (unix s, u32 LE, 0 =
/// not known yet), confirm, contacts.
pub(crate) const REPORT_LEN: usize = PUBLIC_LEN + HASH_LEN + STAMP_LEN + 4 + 1 + CONTACTS * HASH_LEN;
pub(crate) type Report = Vec<u8, REPORT_LEN>;

/// What we know about a contact since boot.
#[derive(Clone, Copy)]
struct Known {
    /// Its Ed25519 key, from its announce.
    key: Option<[u8; 32]>,
    /// Time of its newest message.
    newest: f64,
}

const UNKNOWN: Known = Known { key: None, newest: 0.0 };

pub struct Own {
    identity: Identity,
    name_hash: [u8; NAME_HASH_LEN],
    destination: Hash,
    config: Config,
    /// Same order as `config.contacts`.
    known: [Known; CONTACTS],
    /// A known time (unix s) and when it was that time.
    clock: Option<(u64, Instant)>,
    /// Time in our last announce, and when it was sent.
    last: Option<(u64, Instant)>,
    next: Option<Instant>,
    /// Answer to a path request.
    answer: Option<Instant>,
    /// When we last confirmed a packet.
    confirmed: Option<Instant>,
}

impl Own {
    pub fn new(identity: Identity, config: Config) -> Self {
        let mut name_hash = [0; NAME_HASH_LEN];
        name_hash.copy_from_slice(&sha256(&[b"lxmf.delivery"])[..NAME_HASH_LEN]);
        let destination = truncated_hash(&[&name_hash, identity.hash()]);
        Self {
            identity,
            name_hash,
            destination,
            config,
            known: [UNKNOWN; CONTACTS],
            clock: None,
            last: None,
            next: None,
            answer: None,
            confirmed: None,
        }
    }

    pub fn destination(&self) -> &Hash {
        &self.destination
    }

    pub fn config(&self) -> &Config {
        &self.config
    }

    /// Is this stamp good for our address?
    pub fn stamp_valid(&self, stamp: &[u8; STAMP_LEN]) -> bool {
        let material: [&[u8]; 3] = [&self.destination, self.identity.public(), &self.name_hash];
        stamp::valid(&material, stamp, stamp::ANNOUNCE)
    }

    /// With other contacts, forget what we got from the old ones.
    pub(super) fn set_config(&mut self, config: Config) {
        if (config.stamp, &config.contacts) != (self.config.stamp, &self.config.contacts) {
            (self.clock, self.next, self.answer) = (None, None, None);
            self.known = [UNKNOWN; CONTACTS];
        }
        self.config = config;
    }

    /// A verified announce of `from`, whose Ed25519 key is `key`, sent at `emitted` by its clock and
    /// heard at `at`.
    pub(super) fn heard(&mut self, from: &Hash, key: [u8; 32], emitted: u64, at: Instant) {
        let Some(i) = self.config.contacts.iter().position(|c| c == from) else { return };
        self.known[i].key = Some(key);
        if !self.stamp_valid(&self.config.stamp) {
            return;
        }
        // The newest time wins, so replaying an old announce changes nothing.
        if self.time(at).is_none_or(|t| emitted > t) {
            self.clock = Some((emitted, at));
        }
        self.next.get_or_insert(at + FIRST_DELAY);
    }

    /// A data packet sent to us: read it, and return the confirmation to send
    /// back, if any. It's addressed to the packet's hash, and finds its way
    /// back by it.
    pub(super) fn receive(&mut self, p: &Packet, now: Instant) -> Option<Vec<u8, MTU>> {
        if p.context != 0 || p.data.len() < ENCRYPTED_MIN || !p.data.len().is_multiple_of(16) {
            return None;
        }
        let message = self.read(p.data);
        let wanted = match self.config.confirm {
            Confirm::None => false,
            Confirm::All => true,
            Confirm::Contacts => message.is_some(),
        };
        // The same message again may be the sender, who missed our
        // confirmation, or somebody replaying it: only that is limited.
        let recent = self.confirmed.is_some_and(|t| now < t + CONFIRM_INTERVAL);
        let new = message == Some(true);
        if !wanted || (recent && !new) {
            return None;
        }
        self.confirmed = Some(now);
        let hash = p.hash();
        let mut out = Vec::new();
        // Header type 1, broadcast, single destination, proof; 0 hops.
        for part in [&[0x03, 0][..], &hash[..HASH_LEN], &[0], &self.identity.sign(&hash)] {
            out.extend_from_slice(part).ok()?;
        }
        Some(out)
    }

    /// Read a message: `None` if it isn't one from a contact, otherwise
    /// whether it's newer than all from there so far.
    fn read(&mut self, data: &[u8]) -> Option<bool> {
        let plain: Vec<u8, MTU> = self.identity.decrypt(data)?;
        let m = Message::parse(&plain)?;
        let i = self.config.contacts.iter().position(|c| c == m.sender)?;
        let known = &mut self.known[i];
        if !m.verify(&self.destination, &known.key?) {
            return None;
        }
        let new = m.time > known.newest;
        if new {
            known.newest = m.time;
            let from = u32::from_be_bytes([m.sender[0], m.sender[1], m.sender[2], m.sender[3]]);
            info!("message from {from:08x}: {:?}", core::str::from_utf8(m.text).unwrap_or("(not UTF-8)"));
        }
        Some(new)
    }

    fn time(&self, now: Instant) -> Option<u64> {
        self.clock.map(|(t, at)| t + now.saturating_duration_since(at).as_secs())
    }

    /// Somebody asks where we are.
    pub(super) fn requested(&mut self, at: Instant) {
        let recent = self.last.is_some_and(|(_, sent)| at < sent + ANSWER_INTERVAL);
        if self.clock.is_some() && !recent {
            self.answer.get_or_insert(at);
        }
    }

    /// When the next announce is due.
    pub(super) fn next(&self) -> Option<Instant> {
        [self.next, self.answer].into_iter().flatten().min()
    }

    /// The announce, if one is due. `name`: shown in apps.
    pub(super) fn poll(&mut self, now: Instant, random: u32, name: &str) -> Option<Vec<u8, MTU>> {
        if self.next().is_none_or(|t| now < t) {
            return None;
        }
        let answer = self.answer.take().is_some();
        if self.next.is_some_and(|t| now >= t) {
            self.next = Some(now + INTERVAL);
        }
        let time = self.time(now)?;
        // Always newer than the last one.
        let time = self.last.map_or(time, |(t, _)| time.max(t + 1));
        self.last = Some((time, now));
        self.announce(time, random, name, answer)
    }

    fn announce(&self, time: u64, random: u32, name: &str, answer: bool) -> Option<Vec<u8, MTU>> {
        let mut when = [0; RANDOM_LEN];
        when[..4].copy_from_slice(&random.to_le_bytes());
        when[5..].copy_from_slice(&time.to_be_bytes()[3..]);

        // LXMF: msgpack [name, stamp cost (none), [supported features], none],
        // then Reticulum's stamp extension.
        let name = name.as_bytes().get(..name.len().min(NAME_MAX))?;
        let mut app: Vec<u8, { 7 + NAME_MAX + announce::STAMP_EXT_LEN }> = Vec::new();
        let stamp = &self.config.stamp;
        for part in [&[0x94, 0xC4, name.len() as u8], name, &[0xC0, 0x91, 0, 0xC0], &[stamp::MARKER, 0], stamp, &LINK_COST] {
            app.extend_from_slice(part).ok()?;
        }

        let mut signed: Vec<u8, MTU> = Vec::new();
        for part in [&self.destination[..], self.identity.public(), &self.name_hash, &when, &app] {
            signed.extend_from_slice(part).ok()?;
        }
        let signature = self.identity.sign(&signed);

        // Header type 1, broadcast, single destination, announce; 0 hops.
        let context = if answer { super::transport::CONTEXT_PATH_RESPONSE } else { 0 };
        let mut out = Vec::new();
        for part in [
            &[0x01, 0][..],
            &self.destination,
            &[context],
            self.identity.public(),
            &self.name_hash,
            &when,
            &signature,
            &app,
        ] {
            out.extend_from_slice(part).ok()?;
        }
        Some(out)
    }

    pub(crate) fn report(&self, now: Instant) -> Report {
        let mut out = Vec::new();
        let time = self.time(now).unwrap_or(0) as u32;
        for part in [&self.identity.public()[..], &self.destination, &self.config.stamp, &time.to_le_bytes(), &[self.config.confirm as u8]] {
            let _ = out.extend_from_slice(part); // REPORT_LEN fits all
        }
        for c in &self.config.contacts {
            let _ = out.extend_from_slice(c);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rns::announce::Announce;
    use crate::rns::announce::tests::{PUBLIC, unhex};

    const FRIEND: Hash = [1; HASH_LEN];
    /// Found by `loratool.py` for this identity.
    const NONCE: u64 = 5_031_398;

    fn at(s: u64) -> Instant {
        Instant::from_secs(s)
    }

    fn config() -> Config {
        let mut stamp = [0; STAMP_LEN];
        stamp[..8].copy_from_slice(&NONCE.to_le_bytes());
        Config { stamp, contacts: Vec::from_slice(&[FRIEND]).unwrap(), confirm: Confirm::None }
    }

    fn own() -> Own {
        let identity = Identity::from_secret(&core::array::from_fn(|i| i as u8));
        assert_eq!(identity.public(), &unhex::<64>(PUBLIC));
        Own::new(identity, config())
    }

    fn emitted(raw: &[u8]) -> u64 {
        Announce::verify(&Packet::parse(raw).unwrap(), true).unwrap().emitted()
    }

    #[test]
    fn address() {
        // Computed with Python.
        assert_eq!(own().destination(), &unhex::<16>("fae321c442e3c9bdcd7a3e79d850e03c"));
    }

    #[test]
    fn announces_with_a_contacts_time() {
        let mut o = own();
        assert_eq!(o.next(), None);
        o.heard(&[2; HASH_LEN], [0; 32], 9_999_999_999, at(5)); // a stranger
        assert_eq!((o.next(), o.time(at(5))), (None, None));
        o.heard(&FRIEND, [0; 32], 1_700_000_000, at(10));
        assert_eq!(o.next(), Some(at(25)));
        assert!(o.poll(at(24), 7, "n").is_none());

        let raw = o.poll(at(25), 7, "node 3.90V").unwrap();
        let p = Packet::parse(&raw).unwrap();
        let a = Announce::verify(&p, true).unwrap();
        assert_eq!((p.destination, p.hops, p.context, a.emitted()), (o.destination(), 0, 0, 1_700_000_015));
        assert!(a.app_data.starts_with(b"\x94\xC4\x0Anode 3.90V\xC0\x91\x00\xC0\xC1"));

        assert_eq!(o.next(), Some(at(25 + 7200)));
        assert_eq!(emitted(&o.poll(at(25 + 7200), 7, "n").unwrap()), 1_700_007_215);
    }

    #[test]
    fn old_announces_dont_turn_time_back() {
        let mut o = own();
        o.heard(&FRIEND, [0; 32], 1_700_000_000, at(0));
        o.heard(&FRIEND, [0; 32], 1_600_000_000, at(10));
        assert_eq!(o.time(at(10)), Some(1_700_000_010));
        o.heard(&FRIEND, [0; 32], 1_700_000_500, at(20));
        assert_eq!(o.time(at(21)), Some(1_700_000_501));
    }

    #[test]
    fn answers_path_requests() {
        let mut o = own();
        o.requested(at(0));
        assert_eq!(o.next(), None); // time unknown
        o.heard(&FRIEND, [0; 32], 1_700_000_000, at(0));
        o.requested(at(1));
        let raw = o.poll(at(1), 7, "n").unwrap();
        assert_eq!(Packet::parse(&raw).unwrap().context, 0x0B);
        o.requested(at(2)); // just answered
        assert_eq!(o.next(), Some(at(15)));
        let first = emitted(&raw);
        assert!(emitted(&o.poll(at(15), 7, "n").unwrap()) > first);
        o.requested(at(60));
        assert_eq!(o.next(), Some(at(60)));
    }

    #[test]
    fn silent_without_contacts_or_stamp() {
        for c in [
            Config { contacts: Vec::new(), ..config() },
            Config { stamp: [9; STAMP_LEN], ..config() },
        ] {
            let mut o = own();
            o.set_config(c);
            o.heard(&FRIEND, [0; 32], 1_700_000_000, at(0));
            assert_eq!(o.next(), None);
        }
        // Removing the contacts stops announces already planned.
        let mut o = own();
        o.heard(&FRIEND, [0; 32], 1_700_000_000, at(0));
        o.set_config(Config::default());
        assert_eq!((o.next(), o.time(at(0))), (None, None));
    }

    #[test]
    fn longest_announce() {
        let mut o = own();
        o.heard(&FRIEND, [0; 32], 1_700_000_000, at(0));
        let name = core::str::from_utf8(&[b'x'; NAME_MAX]).unwrap();
        let raw = o.poll(at(15), 7, name).unwrap();
        // Another node must be able to add its id.
        assert!(raw.len() + HASH_LEN <= 500);
        emitted(&raw);
    }

    #[test]
    fn reads_messages_of_contacts() {
        use crate::rns::lxmf::tests::{PLAIN, PLAIN_LEN, SENDER, STAMPED, STAMPED_LEN};
        let mut plain = [0u8; 19 + PLAIN_LEN];
        plain[19..].copy_from_slice(&unhex::<PLAIN_LEN>(PLAIN));
        let mut stamped = [0u8; 19 + STAMPED_LEN];
        stamped[19..].copy_from_slice(&unhex::<STAMPED_LEN>(STAMPED));
        let (plain, stamped) = (Packet::parse(&plain).unwrap(), Packet::parse(&stamped).unwrap());
        let sender = Identity::from_secret(&[9; 64]);
        let key = crate::rns::identity::signing_key(sender.public());

        let mut o = own();
        let contacts = Vec::from_slice(&[FRIEND, unhex(SENDER)]).unwrap();
        o.set_config(Config { contacts, confirm: Confirm::Contacts, ..config() });
        assert!(o.receive(&plain, at(0)).is_none()); // its key isn't known yet
        o.heard(&unhex(SENDER), key, 1_700_000_000, at(0));
        assert!(o.receive(&plain, at(0)).is_some());
        // The same one, or an older one, only every 5 s.
        assert!(o.receive(&plain, at(4)).is_none());
        assert!(o.receive(&stamped, at(4)).is_none());
        assert!(o.receive(&plain, at(5)).is_some());
        // A new one at once.
        o.known[1].newest = 1.0;
        assert!(o.receive(&stamped, at(6)).is_some());

        // Changed on the way.
        let mut bad = [0u8; 19 + PLAIN_LEN];
        bad[..19 + PLAIN_LEN].copy_from_slice(plain.raw());
        bad[60] ^= 1;
        assert!(o.receive(&Packet::parse(&bad).unwrap(), at(100)).is_none());

        // Not a contact: read by nobody, confirmed only with `All`.
        o.set_config(Config { confirm: Confirm::Contacts, ..config() });
        o.heard(&unhex(SENDER), key, 1_700_000_000, at(100));
        assert!(o.receive(&plain, at(100)).is_none());
        o.set_config(Config { confirm: Confirm::All, ..config() });
        assert!(o.receive(&plain, at(100)).is_some());
    }

    #[test]
    fn changing_confirm_keeps_the_time() {
        let mut o = own();
        o.heard(&FRIEND, [0; 32], 1_700_000_000, at(0));
        o.set_config(Config { confirm: Confirm::All, ..config() });
        assert_eq!((o.next(), o.time(at(1))), (Some(at(15)), Some(1_700_000_001)));
    }

    #[test]
    fn stored() {
        for n in 0..=CONTACTS {
            let mut c = config();
            c.contacts.clear();
            for i in 0..n {
                c.contacts.push([i as u8; HASH_LEN]).unwrap();
            }
            c.confirm = Confirm::from_byte(n as u8 % 3).unwrap();
            let b = c.to_stored();
            assert_eq!(Config::from_stored(&b), Some(c));
            for i in 0..STORED_LEN {
                let mut bad = b;
                bad[i] ^= 0x40;
                assert_eq!(Config::from_stored(&bad), None, "byte {i}");
            }
        }
        assert_eq!(Config::from_stored(&[0xFF; STORED_LEN]), None);
        assert_eq!(Config::from_host(&[0; STAMP_LEN + 1 + 15]), None);
        assert_eq!(Config::from_host(&[0; STAMP_LEN + 1 + 9 * HASH_LEN]), None);
        assert!(STORED_LEN.is_multiple_of(4)); // nRF52 flash writes words
    }
}
