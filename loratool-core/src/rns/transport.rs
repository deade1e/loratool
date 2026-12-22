//! Transport node logic: the path table, announce rebroadcasts and answers
//! to path requests. No radio and no clock here: the node feeds it received
//! packets and asks it for packets to send.
//!
//! Follows Reticulum's `Transport.py`, for its default interface mode and a
//! single LoRa interface:
//! - An announce with news (first one, or emitted later than the last one
//!   accepted) updates the path and is rebroadcast after a random wait, once
//!   more 5.5 s later, unless other nodes are heard doing it.
//! - Rebroadcasts use at most 2% of the airtime, nearest destinations first.
//! - A path request for a known destination is answered with its announce.
//!   One for an unknown destination is ignored: Reticulum only passes them
//!   on to *other* interfaces.
//! - Announces and path requests without a valid stamp are ignored.
//!
//! **Not done yet: forwarding packets along the paths.** Nodes that hear our
//! rebroadcasts will route through us, so until then this only suits tests.
//!
//! Different from Reticulum: a small fixed table (the path heard longest ago
//! makes room for a new one), nothing survives a reboot, and paths last 7
//! days whether used or not.

use super::announce::{self, Announce};
use super::packet::{DestinationType, Packet, PacketType};
use super::stamp::{self, STAMP_LEN};
use super::{HASH_LEN, Hash, truncated_hash};
use crate::rnode::MTU;
use embassy_time::{Duration, Instant};
use heapless::Vec;

/// Known destinations. Each takes ~600 bytes of RAM.
pub const PATHS: usize = 32;
/// Path requests remembered, to answer each only once.
const REQUESTS: usize = 32;

/// Largest packet of a Reticulum network, except on links.
const RNS_MTU: usize = 500;
const HEADER_1_LEN: usize = 2 + HASH_LEN + 1;
const HEADER_2_LEN: usize = HEADER_1_LEN + HASH_LEN;

const CONTEXT_NONE: u8 = 0x00;
const CONTEXT_PATH_RESPONSE: u8 = 0x0B;

/// Destination hash of path requests: "rnstransport.path.request".
const PATH_REQUEST: Hash =
    [0x6b, 0x9f, 0x66, 0x01, 0x4d, 0x98, 0x53, 0xfa, 0xab, 0x22, 0x0f, 0xba, 0x47, 0xd0, 0x27, 0x61];
/// Wanted destination, requesting node's transport id, random tag, then the
/// stamp extension (marker, flags, stamp).
const PATH_REQUEST_LEN: usize = 3 * HASH_LEN + 2 + STAMP_LEN;

const PATH_LIFETIME: Duration = Duration::from_secs(7 * 24 * 3600);
/// Random wait before the first rebroadcast.
const REBROADCAST_WINDOW_MS: u64 = 500;
const RETRY: Duration = Duration::from_millis(5500);
/// Transmissions (ours, or other nodes' we heard) after which an announce is
/// done.
const REBROADCASTS_MAX: u8 = 2;
/// Wait before answering a path request, so the destination itself, if in
/// reach, answers first.
const ANSWER_GRACE: Duration = Duration::from_millis(400);
/// Rebroadcasts may take 1/50 of the time (Reticulum's 2% announce cap).
const ANNOUNCE_CAP: u64 = 50;

/// An announce waiting to be sent (again).
#[derive(Clone, Copy)]
struct Pending {
    due: Instant,
    /// Times sent; an answer starts at 1, so it goes out only once.
    sent: u8,
    /// Times other nodes were heard sending it.
    heard: u8,
    /// Answer to a path request, rather than a rebroadcast.
    answer: bool,
}

struct Path {
    destination: Hash,
    /// Transport node to go through, or the destination itself.
    next_hop: Hash,
    hops: u8,
    updated: Instant,
    /// Emission time of the announce, by the destination's clock.
    emitted: u64,
    pending: Option<Pending>,
    /// Rebroadcast set aside while a path request is answered.
    held: Option<Pending>,
    /// The announce's data and context flag, to send it on.
    context_flag: bool,
    announce: Vec<u8, { RNS_MTU - HEADER_2_LEN }>,
}

pub struct Transport {
    /// Our identity hash; `None` = no identity, so nothing works.
    id: Option<Hash>,
    paths: Vec<Path, PATHS>,
    /// Ring of (hashed) path requests seen.
    requests: [Hash; REQUESTS],
    next_request: usize,
    /// No rebroadcast before this (airtime cap).
    rebroadcast_from: Instant,
}

impl Default for Transport {
    fn default() -> Self {
        Self::new()
    }
}

impl Transport {
    pub const fn new() -> Self {
        Self {
            id: None,
            paths: Vec::new(),
            requests: [[0; HASH_LEN]; REQUESTS],
            next_request: 0,
            rebroadcast_from: Instant::from_ticks(0),
        }
    }

    pub fn set_id(&mut self, id: Hash) {
        self.id = Some(id);
    }

    pub fn id(&self) -> Option<&Hash> {
        self.id.as_ref()
    }

    /// Destinations we know a path to.
    pub fn path_count(&self) -> usize {
        self.paths.len()
    }

    /// Forget everything learned.
    pub fn clear(&mut self) {
        self.paths.clear();
    }

    /// Handle a received packet (without the RNode frame header).
    pub fn on_packet(&mut self, raw: &[u8], now: Instant, random: u32) {
        let Some(id) = self.id else { return };
        let Ok(p) = Packet::parse(raw) else { return };
        self.paths.retain(|x| now < x.updated + PATH_LIFETIME);
        if p.packet_type == PacketType::Announce {
            // It must still fit once we add our transport id.
            let limit = if p.transport_id.is_some() { RNS_MTU } else { RNS_MTU - HASH_LEN };
            if raw.len() <= limit && p.transport_id != Some(&id) {
                self.on_announce(&p, now, random);
            }
        } else if p.packet_type == PacketType::Data
            && p.destination_type == DestinationType::Plain
            && p.transport_id.is_none()
            && p.hops <= 1
            && *p.destination == PATH_REQUEST
        {
            self.on_path_request(p.data, now);
        }
    }

    fn on_announce(&mut self, p: &Packet, now: Instant, random: u32) {
        let known = self.paths.iter().position(|x| x.destination == *p.destination);
        // Old news: don't even verify it, unless we're waiting to see other
        // nodes send the same announce.
        if let Some(x) = known.map(|i| &self.paths[i])
            && x.pending.is_none()
            && announce::claimed_emission(p).is_none_or(|t| t <= x.emitted)
        {
            return;
        }
        let Ok(a) = Announce::verify(p, true) else { return };
        let hops = p.hops + 1;

        if let Some(i) = known {
            let x = &mut self.paths[i];
            if p.transport_id.is_some() {
                x.heard_rebroadcast(p.hops, now);
            }
            if a.emitted() <= x.emitted {
                return;
            }
        }

        let mut data = Vec::new();
        if data.extend_from_slice(p.data).is_err() {
            return;
        }
        let path = Path {
            destination: *p.destination,
            next_hop: *p.transport_id.unwrap_or(p.destination),
            hops,
            updated: now,
            emitted: a.emitted(),
            // An answer to somebody's path request isn't passed on.
            pending: (p.context != CONTEXT_PATH_RESPONSE).then(|| Pending {
                due: now + Duration::from_millis(random as u64 % REBROADCAST_WINDOW_MS),
                sent: 0,
                heard: 0,
                answer: false,
            }),
            held: None,
            context_flag: p.context_flag,
            announce: data,
        };
        if let Some(i) = known {
            self.paths[i] = path;
            return;
        }
        if self.paths.is_full()
            && let Some(i) = (0..self.paths.len()).min_by_key(|&i| self.paths[i].updated)
        {
            self.paths.swap_remove(i);
        }
        let _ = self.paths.push(path);
    }

    fn on_path_request(&mut self, data: &[u8], now: Instant) {
        if data.len() != PATH_REQUEST_LEN {
            return;
        }
        let (wanted, rest) = data.split_at(HASH_LEN);
        let (requester, rest) = rest.split_at(HASH_LEN);
        let (tag, ext) = rest.split_at(HASH_LEN);
        let Some(path) = self.paths.iter_mut().find(|x| x.destination == wanted) else { return };
        let mut value = [0; STAMP_LEN];
        value.copy_from_slice(&ext[2..]);
        if ext[0] != stamp::MARKER || !stamp::valid(&[wanted, tag], &value, stamp::PATH_REQUEST) {
            return;
        }
        // The same request again, e.g. passed on by another node.
        let request = truncated_hash(&[wanted, tag]);
        if self.requests.contains(&request) {
            return;
        }
        self.requests[self.next_request] = request;
        self.next_request = (self.next_request + 1) % REQUESTS;

        // Our path goes through the node that asks: no use to it.
        if path.next_hop == requester {
            return;
        }
        if let Some(waiting) = path.pending.filter(|w| !w.answer) {
            path.held = Some(waiting);
        }
        path.pending = Some(Pending { due: now + ANSWER_GRACE, sent: 1, heard: 0, answer: true });
    }

    /// When [`Transport::poll`] has something to send next.
    pub fn next(&self) -> Option<Instant> {
        self.paths.iter().filter_map(|x| x.pending).map(|w| self.send_at(&w)).min()
    }

    fn send_at(&self, w: &Pending) -> Instant {
        if w.answer { w.due } else { w.due.max(self.rebroadcast_from) }
    }

    /// The next packet to send now, if any. `airtime_ms`: time on air of a
    /// packet of this length.
    pub fn poll(&mut self, now: Instant, airtime_ms: impl Fn(usize) -> u64) -> Option<Vec<u8, MTU>> {
        let id = self.id?;
        // Answers first, then the nearest destinations.
        let (_, i) = self
            .paths
            .iter()
            .enumerate()
            .filter_map(|(i, x)| x.pending.filter(|w| now >= self.send_at(w)).map(|w| ((!w.answer, x.hops), i)))
            .min()?;
        let x = &mut self.paths[i];
        let mut w = x.pending?;
        let packet = x.packet(&id, w.answer);
        w.sent += 1;
        w.due = now + RETRY;
        x.pending = match x.held.take() {
            Some(held) => Some(held),
            None => (w.sent < REBROADCASTS_MAX).then_some(w),
        };
        if !w.answer {
            self.rebroadcast_from = now + Duration::from_millis(airtime_ms(packet.len()) * ANNOUNCE_CAP);
        }
        Some(packet)
    }
}

impl Path {
    /// Another transport node sent this destination's announce, with `hops`
    /// in the packet: drop ours if it has become pointless.
    fn heard_rebroadcast(&mut self, hops: u8, now: Instant) {
        let Some(w) = &mut self.pending else { return };
        if hops == self.hops {
            w.heard += 1; // a neighbour that heard what we heard
        }
        // Passed on by a node that got it from us.
        let passed_on = hops == self.hops + 1 && now < w.due;
        if w.sent > 0 && (w.heard >= REBROADCASTS_MAX || passed_on) {
            self.pending = None;
        }
    }

    /// The announce as we send it on.
    fn packet(&self, id: &Hash, answer: bool) -> Vec<u8, MTU> {
        // Header type 2, in transport, single destination, announce.
        let flags = 0x51 | if self.context_flag { 0x20 } else { 0 };
        let context = if answer { CONTEXT_PATH_RESPONSE } else { CONTEXT_NONE };
        let mut out = Vec::new();
        for part in [&[flags, self.hops][..], id, &self.destination, &[context], &self.announce] {
            // Can't fail: `announce` is limited to what fits.
            let _ = out.extend_from_slice(part);
        }
        out
    }
}

const _: () = assert!(RNS_MTU <= MTU);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rns::identity::Identity;
    use crate::rns::sha256;

    const ME: Hash = [0xAA; HASH_LEN];
    const OTHER: Hash = [0xBB; HASH_LEN];
    const REQUESTER: Hash = [0xCC; HASH_LEN];

    fn at(ms: u64) -> Instant {
        Instant::from_millis(ms)
    }

    fn node() -> Transport {
        let mut t = Transport::new();
        t.set_id(ME);
        t
    }

    /// A destination that can announce itself; the stamp (slow to find in a
    /// debug build) covers only its keys and name, so it's made once.
    struct Dest {
        identity: Identity,
        name: [u8; 10],
        hash: Hash,
        stamp: [u8; STAMP_LEN],
    }

    /// Destinations with stamps found beforehand for exactly these keys.
    fn dest(n: usize) -> Dest {
        const NONCES: [u64; 2] = [6_018_496, 4_003_883];
        let identity = Identity::from_secret(&[n as u8 + 1; 64]);
        let mut name = [0; 10];
        name.copy_from_slice(&sha256(&[b"loratool.test"])[..10]);
        let hash = truncated_hash(&[&name, identity.hash()]);
        let mut stamp = [0; STAMP_LEN];
        stamp[..8].copy_from_slice(&NONCES[n].to_le_bytes());
        Dest { identity, name, hash, stamp }
    }

    impl Dest {
        fn announce(&self, emitted: u32, stamped: bool) -> Vec<u8, MTU> {
            let mut random = [7u8; 10];
            random[5] = 0;
            random[6..].copy_from_slice(&emitted.to_be_bytes());
            let mut app: Vec<u8, 32> = Vec::new();
            if stamped {
                app.extend_from_slice(&[stamp::MARKER, 0]).unwrap();
                app.extend_from_slice(&self.stamp).unwrap();
                app.extend_from_slice(&[0, 0]).unwrap();
            }
            let mut signed: Vec<u8, MTU> = Vec::new();
            for part in [&self.hash[..], self.identity.public(), &self.name, &random, &app] {
                signed.extend_from_slice(part).unwrap();
            }
            let signature = self.identity.sign(&signed);
            let mut raw = Vec::new();
            for part in [&[0x01, 0][..], &self.hash, &[0], self.identity.public(), &self.name, &random, &signature, &app] {
                raw.extend_from_slice(part).unwrap();
            }
            raw
        }
    }

    /// The same announce as sent by transport node `id`.
    fn relayed(raw: &[u8], id: &Hash, hops: u8) -> Vec<u8, MTU> {
        let mut out = Vec::new();
        for part in [&[raw[0] | 0x50, hops][..], id, &raw[2..]] {
            out.extend_from_slice(part).unwrap();
        }
        out
    }

    fn request(wanted: &Hash, requester: &Hash, tag: u8, stamped: bool) -> Vec<u8, MTU> {
        let tag = [tag; HASH_LEN];
        let value = if stamped { stamp::make(&[wanted, &tag], stamp::PATH_REQUEST) } else { [0; STAMP_LEN] };
        let mut raw = Vec::new();
        for part in [&[0x08, 0][..], &PATH_REQUEST, &[0], wanted, requester, &tag, &[stamp::MARKER, 0], &value] {
            raw.extend_from_slice(part).unwrap();
        }
        raw
    }

    fn air(_: usize) -> u64 {
        100
    }

    #[test]
    fn request_destination_hash() {
        let name = sha256(&[b"rnstransport.path.request"]);
        assert_eq!(truncated_hash(&[&name[..10]]), PATH_REQUEST);
    }

    #[test]
    fn rebroadcast_twice_with_our_id() {
        let (mut t, d) = (node(), dest(0));
        let raw = d.announce(100, true);
        t.on_packet(&raw, at(1000), 200);
        assert_eq!((t.path_count(), t.paths[0].hops, t.paths[0].next_hop), (1, 1, d.hash));
        assert_eq!(t.next(), Some(at(1200)));
        assert!(t.poll(at(1199), air).is_none());
        let out = t.poll(at(1200), air).unwrap();
        assert_eq!(out, relayed(&raw, &ME, 1));
        // What we send is itself a valid announce.
        assert!(Announce::verify(&Packet::parse(&out).unwrap(), true).is_ok());
        assert!(t.poll(at(1200), air).is_none());
        assert_eq!(t.next(), Some(at(6700)));
        assert!(t.poll(at(6700), air).is_some());
        assert_eq!(t.next(), None);
    }

    #[test]
    fn stops_when_others_pass_it_on() {
        let d = dest(0);
        let raw = d.announce(100, true);
        // Passed on by a node behind us.
        let mut t = node();
        t.on_packet(&raw, at(0), 0);
        t.poll(at(0), air).unwrap();
        t.on_packet(&relayed(&raw, &OTHER, 2), at(3000), 0);
        assert_eq!(t.next(), None);
        assert_eq!((t.paths[0].hops, t.paths[0].next_hop), (1, d.hash)); // path unchanged
        // Two neighbours sent it too.
        let mut t = node();
        t.on_packet(&raw, at(0), 0);
        t.poll(at(0), air).unwrap();
        t.on_packet(&relayed(&raw, &OTHER, 1), at(1000), 0);
        assert!(t.next().is_some());
        t.on_packet(&relayed(&raw, &REQUESTER, 1), at(2000), 0);
        assert_eq!(t.next(), None);
    }

    #[test]
    fn only_newer_announces_change_a_path() {
        let (mut t, d) = (node(), dest(0));
        t.on_packet(&relayed(&d.announce(100, true), &OTHER, 3), at(0), 0);
        assert_eq!((t.paths[0].hops, t.paths[0].next_hop), (4, OTHER));
        // Replayed and older ones, even with fewer hops, change nothing.
        t.on_packet(&d.announce(100, true), at(10), 0);
        t.on_packet(&d.announce(99, true), at(20), 0);
        assert_eq!(t.paths[0].hops, 4);
        // A newer one does, also over a longer way.
        t.on_packet(&d.announce(101, true), at(30), 0);
        assert_eq!((t.paths[0].hops, t.paths[0].next_hop), (1, d.hash));
        t.on_packet(&relayed(&d.announce(102, true), &OTHER, 5), at(40), 0);
        assert_eq!((t.path_count(), t.paths[0].hops), (1, 6));
    }

    #[test]
    fn ignored_announces() {
        let (mut t, d) = (node(), dest(0));
        t.on_packet(&d.announce(100, false), at(0), 0); // no stamp
        let mut forged = d.announce(100, true);
        forged[100] ^= 1;
        t.on_packet(&forged, at(0), 0);
        t.on_packet(&relayed(&d.announce(100, true), &ME, 1), at(0), 0); // our own
        assert_eq!((t.path_count(), t.next()), (0, None));
        let mut no_id = Transport::new();
        no_id.on_packet(&d.announce(100, true), at(0), 0);
        assert_eq!(no_id.path_count(), 0);
    }

    #[test]
    fn answers_path_requests_once() {
        let (mut t, d) = (node(), dest(0));
        let raw = d.announce(100, true);
        t.on_packet(&request(&d.hash, &REQUESTER, 1, true), at(0), 0); // not known yet
        t.on_packet(&relayed(&raw, &OTHER, 1), at(0), 0);
        t.poll(at(0), air).unwrap();
        t.poll(at(5500), air).unwrap();
        assert_eq!(t.next(), None);

        t.on_packet(&request(&d.hash, &REQUESTER, 2, false), at(10_000), 0); // no stamp
        t.on_packet(&request(&d.hash, &OTHER, 3, true), at(10_000), 0); // it's our next hop
        t.on_packet(&request(&[1; 16], &REQUESTER, 2, true), at(10_000), 0); // unknown
        assert_eq!(t.next(), None);

        let r = request(&d.hash, &REQUESTER, 2, true);
        t.on_packet(&r, at(10_000), 0);
        assert_eq!(t.next(), Some(at(10_400)));
        let out = t.poll(at(10_400), air).unwrap();
        let mut expected = relayed(&raw, &ME, 2);
        expected[34] = CONTEXT_PATH_RESPONSE;
        assert_eq!(out, expected);
        assert_eq!(t.next(), None);
        t.on_packet(&r, at(11_000), 0); // repeated request
        assert_eq!(t.next(), None);
    }

    #[test]
    fn answer_doesnt_cancel_the_rebroadcast() {
        let (mut t, d) = (node(), dest(0));
        t.on_packet(&d.announce(100, true), at(0), 499);
        t.on_packet(&request(&d.hash, &REQUESTER, 1, true), at(10), 0);
        assert_eq!(t.poll(at(410), air).unwrap()[34], CONTEXT_PATH_RESPONSE);
        assert_eq!(t.poll(at(499), air).unwrap()[34], CONTEXT_NONE);
    }

    #[test]
    fn path_responses_are_learned_but_not_passed_on() {
        let (mut t, d) = (node(), dest(0));
        let mut raw = relayed(&d.announce(100, true), &OTHER, 1);
        raw[34] = CONTEXT_PATH_RESPONSE;
        t.on_packet(&raw, at(0), 0);
        assert_eq!((t.path_count(), t.next()), (1, None));
    }

    #[test]
    fn airtime_cap_and_nearest_first() {
        let (mut t, a, b) = (node(), dest(0), dest(1));
        t.on_packet(&relayed(&a.announce(100, true), &OTHER, 4), at(0), 0);
        t.on_packet(&b.announce(100, true), at(0), 0);
        assert_eq!(Packet::parse(&t.poll(at(0), air).unwrap()).unwrap().destination, &b.hash);
        // 100 ms on air: nothing for 5 s, except answers.
        assert!(t.poll(at(4999), air).is_none());
        assert_eq!(t.next(), Some(at(5000)));
        assert_eq!(Packet::parse(&t.poll(at(5000), air).unwrap()).unwrap().destination, &a.hash);
        t.on_packet(&request(&b.hash, &REQUESTER, 1, true), at(5000), 0);
        assert!(t.poll(at(5400), air).is_some());
    }

    #[test]
    fn full_table_drops_the_oldest_and_paths_expire() {
        let (mut t, a, b) = (node(), dest(0), dest(1));
        t.on_packet(&a.announce(100, true), at(0), 0);
        // Fill up with copies under other (fake) addresses.
        while !t.paths.is_full() {
            let n = t.paths.len();
            let x = Path {
                destination: [n as u8; HASH_LEN],
                next_hop: OTHER,
                hops: 1,
                updated: at(n as u64),
                emitted: 0,
                pending: None,
                held: None,
                context_flag: false,
                announce: Vec::new(),
            };
            let _ = t.paths.push(x);
        }
        t.on_packet(&b.announce(100, true), at(1000), 0);
        assert_eq!(t.path_count(), PATHS);
        assert!(!t.paths.iter().any(|x| x.destination == a.hash));
        // Everything but b is a week old: gone at the next packet.
        t.on_packet(&b.announce(99, true), at(500) + PATH_LIFETIME, 0);
        assert_eq!((t.path_count(), t.paths[0].destination), (1, b.hash));
    }

    /// Prints the nonces for [`dest`]: `cargo test --release find_nonces -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn find_nonces() {
        extern crate std;
        for n in 0..2 {
            let d = dest(n);
            let s = stamp::make(&[&d.hash, d.identity.public(), &d.name], stamp::ANNOUNCE);
            std::println!("NONCE {}", u64::from_le_bytes(s[..8].try_into().unwrap()));
        }
    }
}
