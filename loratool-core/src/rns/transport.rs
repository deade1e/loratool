//! Transport node logic: the path table, announce rebroadcasts, answers to
//! path requests, and forwarding of packets, links and proofs. No radio and
//! no clock here: the node feeds it received packets and asks it for packets
//! to send.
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
//! - A packet with our transport id goes to the next hop of its path. A link
//!   request also creates a link entry, confirmed by the destination's signed
//!   proof; then the link's packets are passed on in both directions. The
//!   proof of any other packet finds its way back by the packet's hash.
//!
//! Different from Reticulum (compared with 1.6.2):
//! - A small fixed table: the path heard or used longest ago makes room for a
//!   new one. Nothing survives a reboot.
//! - Paths last 7 days whether used or not. Reticulum drops never used ones
//!   after 1.75 hours, or 17.5 on interfaces below 25 kbit/s. So we answer
//!   path requests for a destination that is gone for longer.
//! - A link that is never established doesn't change the path. Reticulum marks
//!   it unresponsive if the destination or the sender is one hop away: then
//!   the same announce heard over a longer way can replace it. We keep the
//!   path until a newer announce comes. Matters only with several transport
//!   nodes.
//! - New links are refused while the link table is full of working ones.

use super::announce::{self, Announce, Keys};
use super::identity::{self, SIGNATURE_LEN};
use super::lxmf_service::{Config, LxmfService};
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

/// Links passing through us.
pub const LINKS: usize = 32;
/// Forwarded packets that may still get a proof.
const PROOFS: usize = 64;
/// Packets remembered, to handle each only once.
const SEEN: usize = 256;

/// Largest packet of a Reticulum network (LoRa has no larger links).
const RNS_MTU: usize = 500;
const HEADER_1_LEN: usize = 2 + HASH_LEN + 1;
const HEADER_2_LEN: usize = HEADER_1_LEN + HASH_LEN;

const CONTEXT_NONE: u8 = 0x00;
pub(super) const CONTEXT_PATH_RESPONSE: u8 = 0x0B;
/// The destination's answer to a link request.
const CONTEXT_LINK_PROOF: u8 = 0xFF;
/// Contexts whose packets may legitimately repeat: resource (part, request,
/// proof), cache request, channel, keepalive.
const CONTEXTS_REPEATING: [u8; 6] = [0x01, 0x03, 0x05, 0x08, 0x0E, 0xFA];

/// Link request: two 32-byte keys, optionally the link size negotiation.
const LINK_KEYS_LEN: usize = 64;
const LINK_MTU_LEN: usize = 3;
/// Link proof: signature, 32-byte key, optionally the negotiated size.
const LINK_PROOF_LEN: usize = SIGNATURE_LEN + 32;
/// Time for a link's proof to come back, per hop still to go.
const LINK_PROOF_PER_HOP: Duration = Duration::from_secs(6);
/// Idle links are forgotten (nodes send keepalives more often).
const LINK_LIFETIME: Duration = Duration::from_secs(900);
const PROOF_LIFETIME: Duration = Duration::from_secs(180);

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
    /// Last updated or forwarded along.
    used: Instant,
    /// Emission time of the announce, by the destination's clock.
    emitted: u64,
    pending: Option<Pending>,
    /// Rebroadcast set aside while a path request is answered.
    held: Option<Pending>,
    /// The announce's data and context flag, to send it on.
    context_flag: bool,
    announce: Vec<u8, { RNS_MTU - HEADER_2_LEN }>,
}

/// A link passing through us, or one being set up.
struct Link {
    id: Hash,
    destination: Hash,
    /// The destination's Ed25519 key, to check its proof.
    key: [u8; 32],
    /// Hops to the destination, and to the node that opened the link.
    hops_ahead: u8,
    hops_back: u8,
    /// The proof was seen: the link works.
    confirmed: bool,
    expires: Instant,
}

pub struct Transport {
    /// Our identity hash; `None` = no identity, so nothing works.
    id: Option<Hash>,
    /// Off: only our own address works, nothing is passed on for others.
    routing: bool,
    /// Our own address.
    lxmf: Option<LxmfService>,
    paths: Vec<Path, PATHS>,
    /// Ring of (hashed) path requests seen.
    requests: [Hash; REQUESTS],
    next_request: usize,
    /// No rebroadcast before this (airtime cap).
    rebroadcast_from: Instant,
    links: Vec<Link, LINKS>,
    /// Ring of forwarded packets (hash, when to forget it).
    proofs: [(Hash, Instant); PROOFS],
    next_proof: usize,
    /// Ring of packets seen (start of their hash).
    seen: [u64; SEEN],
    next_seen: usize,
    forwarded: u32,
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
            routing: true,
            lxmf: None,
            paths: Vec::new(),
            requests: [[0; HASH_LEN]; REQUESTS],
            next_request: 0,
            rebroadcast_from: Instant::from_ticks(0),
            links: Vec::new(),
            proofs: [([0; HASH_LEN], Instant::from_ticks(0)); PROOFS],
            next_proof: 0,
            seen: [0; SEEN],
            next_seen: 0,
            forwarded: 0,
        }
    }

    pub fn set_id(&mut self, id: Hash) {
        self.id = Some(id);
    }

    pub fn set_lxmf(&mut self, lxmf: LxmfService) {
        self.lxmf = Some(lxmf);
    }

    pub fn set_routing(&mut self, on: bool) {
        self.routing = on;
        if !on {
            for x in &mut self.paths {
                (x.pending, x.held) = (None, None);
            }
        }
    }

    /// Announce our own address, or not.
    pub fn set_announce(&mut self, on: bool, now: Instant) {
        if let Some(lxmf) = &mut self.lxmf {
            lxmf.set_on(on, now);
        }
    }

    /// Next announce of our own address at `at`.
    pub fn plan_announce(&mut self, at: Instant) {
        if let Some(lxmf) = &mut self.lxmf {
            lxmf.plan(at);
        }
    }

    /// Our announce, right now.
    pub fn announce_now(&mut self, now: Instant, random: u32, name: &str, info: &[u8]) -> Option<Vec<u8, MTU>> {
        self.lxmf.as_mut()?.announce_now(now, random, name, info, false)
    }

    pub fn lxmf(&self) -> Option<&LxmfService> {
        self.lxmf.as_ref()
    }

    /// Other contacts to take the time from; we may have heard them already.
    pub fn set_contacts(&mut self, config: Config, now: Instant) {
        let Some(lxmf) = &mut self.lxmf else { return };
        lxmf.set_config(config, now);
        for x in &self.paths {
            if let Some(keys) = Keys::of(&x.announce, x.context_flag) {
                lxmf.heard(&x.destination, keys, x.emitted, x.updated);
            }
        }
    }

    pub fn id(&self) -> Option<&Hash> {
        self.id.as_ref()
    }

    /// Destinations we know a path to.
    pub fn path_count(&self) -> usize {
        self.paths.len()
    }

    /// Links passing through us, including those being set up.
    pub fn link_count(&self) -> usize {
        self.links.len()
    }

    /// Packets forwarded since boot (not counting announces).
    pub fn forwarded(&self) -> u32 {
        self.forwarded
    }

    /// Handle a received packet (without the RNode frame header). Returns
    /// the packet to forward, if any. `airtime_ms`: time on air of a packet
    /// of this length.
    pub fn on_packet(
        &mut self,
        raw: &[u8],
        now: Instant,
        random: u32,
        airtime_ms: impl Fn(usize) -> u64,
    ) -> Option<Vec<u8, MTU>> {
        let id = self.id?;
        let p = Packet::parse(raw).ok()?;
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
        } else if p.packet_type == PacketType::Data
            && p.destination_type == DestinationType::Single
            && p.transport_id.is_none_or(|t| *t == id)
            && let Some(lxmf) = &mut self.lxmf
            && lxmf.destination() == p.destination
        {
            return lxmf.receive(&p, now);
        } else if p.packet_type == PacketType::Proof
            && let Some(lxmf) = &mut self.lxmf
            && lxmf.is_reply_proof(&p)
        {
            return None;
        } else if self.routing {
            let out = self.forward(&p, &id, now, airtime_ms);
            self.forwarded += out.is_some() as u32;
            return out;
        }
        None
    }

    /// Everything but announces and path requests.
    fn forward(
        &mut self,
        p: &Packet,
        id: &Hash,
        now: Instant,
        airtime_ms: impl Fn(usize) -> u64,
    ) -> Option<Vec<u8, MTU>> {
        // Only single destinations and links are routed.
        if matches!(p.destination_type, DestinationType::Plain | DestinationType::Group) {
            return None;
        }
        if p.transport_id.is_some_and(|t| t != id) {
            return None; // another transport node's job
        }
        self.links.retain(|l| now < l.expires);

        let packet_hash = p.hash();
        let short = packet_hash[..8].iter().fold(0u64, |v, b| v << 8 | *b as u64);
        if self.seen.contains(&short) && !CONTEXTS_REPEATING.contains(&p.context) {
            return None;
        }
        // Link packets are remembered only once it's our turn to pass them
        // on: we may hear them earlier, from a node further away.
        let link = self.links.iter().position(|l| l.id == *p.destination);
        let link_proof = p.packet_type == PacketType::Proof && p.context == CONTEXT_LINK_PROOF;
        if link.is_none() && !link_proof {
            self.remember(short);
        }

        let hops = p.hops + 1;
        if p.transport_id.is_some() {
            return self.forward_on_path(p, &packet_hash, now, airtime_ms);
        }
        if p.packet_type == PacketType::LinkRequest {
            return None; // for a node in reach of the sender
        }
        if link_proof {
            return self.confirm_link(link?, p, now);
        }
        if let Some(i) = link {
            let l = &mut self.links[i];
            // Same interface both ways: the hop count tells whether the
            // packet comes from a neighbour on the link's route.
            if !l.confirmed || (hops != l.hops_ahead && hops != l.hops_back) {
                return None;
            }
            l.expires = now + LINK_LIFETIME;
            let destination = l.destination;
            self.remember(short);
            if let Some(path) = self.paths.iter_mut().find(|x| x.destination == destination) {
                path.used = now;
            }
            return Some(with_hops(p.raw(), hops));
        }
        // The proof of a packet we forwarded: addressed to its hash.
        if p.packet_type == PacketType::Proof
            && let Some(x) = self.proofs.iter_mut().find(|x| x.0 == *p.destination && now < x.1)
        {
            x.1 = now; // only one
            return Some(with_hops(p.raw(), hops));
        }
        None
    }

    fn remember(&mut self, packet: u64) {
        self.seen[self.next_seen] = packet;
        self.next_seen = (self.next_seen + 1) % SEEN;
    }

    /// A packet with our transport id: send it to the next hop.
    fn forward_on_path(
        &mut self,
        p: &Packet,
        packet_hash: &[u8; 32],
        now: Instant,
        airtime_ms: impl Fn(usize) -> u64,
    ) -> Option<Vec<u8, MTU>> {
        let path = self.paths.iter_mut().find(|x| x.destination == *p.destination)?;
        let hops = p.hops + 1;
        let rest = &p.raw()[2 + HASH_LEN..];
        let mut out = Vec::new();
        if path.hops > 1 {
            out.extend_from_slice(&[p.raw()[0], hops]).ok()?;
            out.extend_from_slice(&path.next_hop).ok()?;
        } else {
            // Last hop: the destination gets it without transport header.
            out.extend_from_slice(&[p.raw()[0] & 0x0F, hops]).ok()?;
        }
        out.extend_from_slice(rest).ok()?;

        if p.packet_type == PacketType::LinkRequest {
            // Larger links than the standard size don't fit in LoRa packets:
            // take the negotiation out, like Reticulum on RNode interfaces.
            if p.data.len() == LINK_KEYS_LEN + LINK_MTU_LEN {
                out.truncate(out.len() - LINK_MTU_LEN);
            }
            let link = Link {
                id: p.link_id(),
                destination: path.destination,
                key: path.signing_key()?,
                hops_ahead: path.hops,
                hops_back: hops,
                confirmed: false,
                expires: now
                    + LINK_PROOF_PER_HOP * path.hops.max(1) as u32
                    + Duration::from_millis(airtime_ms(RNS_MTU)),
            };
            path.used = now;
            self.add_link(link)?;
        } else {
            path.used = now;
            let mut hash = [0; HASH_LEN];
            hash.copy_from_slice(&packet_hash[..HASH_LEN]);
            self.proofs[self.next_proof] = (hash, now + PROOF_LIFETIME);
            self.next_proof = (self.next_proof + 1) % PROOFS;
        }
        Some(out)
    }

    /// `None`: known already, or no room.
    fn add_link(&mut self, link: Link) -> Option<()> {
        if self.links.iter().any(|l| l.id == link.id) {
            return None;
        }
        if self.links.is_full() {
            let i = (0..self.links.len())
                .filter(|&i| !self.links[i].confirmed)
                .min_by_key(|&i| self.links[i].expires)?;
            self.links.swap_remove(i);
        }
        self.links.push(link).ok()
    }

    /// The destination's proof for link `i`: if it's genuine the link works.
    fn confirm_link(&mut self, i: usize, p: &Packet, now: Instant) -> Option<Vec<u8, MTU>> {
        let l = &mut self.links[i];
        if l.confirmed || (p.data.len() != LINK_PROOF_LEN && p.data.len() != LINK_PROOF_LEN + LINK_MTU_LEN) {
            return None;
        }
        let (signature, rest) = p.data.split_first_chunk::<SIGNATURE_LEN>()?;
        let (key, size) = rest.split_at(32);
        let mut signed: Vec<u8, { HASH_LEN + 32 + 32 + LINK_MTU_LEN }> = Vec::new();
        for part in [&l.id[..], key, &l.key, size] {
            signed.extend_from_slice(part).ok()?;
        }
        if !identity::verify_with(&l.key, &signed, signature) {
            return None;
        }
        let hops = p.hops + 1;
        // It came another way than expected: that's the way now.
        if hops != l.hops_ahead {
            l.hops_ahead = hops;
            if let Some(path) = self.paths.iter_mut().find(|x| x.destination == l.destination) {
                path.hops = hops;
            }
        }
        l.confirmed = true;
        l.expires = now + LINK_LIFETIME;
        Some(with_hops(p.raw(), hops))
    }

    fn on_announce(&mut self, p: &Packet, now: Instant, random: u32) {
        if self.lxmf.as_ref().is_some_and(|o| o.destination() == p.destination) {
            return; // ours, sent on by another node
        }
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
        if let Some(lxmf) = &mut self.lxmf
            && let Some(keys) = Keys::of(p.data, p.context_flag)
        {
            lxmf.heard(a.destination, keys, a.emitted(), now);
        }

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
            used: now,
            emitted: a.emitted(),
            // An answer to somebody's path request isn't passed on.
            pending: (self.routing && p.context != CONTEXT_PATH_RESPONSE).then(|| Pending {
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
            && let Some(i) = (0..self.paths.len()).min_by_key(|&i| self.paths[i].used)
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
        let ours = self.lxmf.as_ref().is_some_and(|o| o.destination() == wanted);
        let path = self.paths.iter().position(|x| self.routing && x.destination == wanted);
        if !ours && path.is_none() {
            return;
        }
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

        if ours && let Some(lxmf) = &mut self.lxmf {
            lxmf.requested(now);
        }
        let Some(path) = path.map(|i| &mut self.paths[i]) else { return };
        // Our path goes through the node that asks: no use to it.
        if path.next_hop == requester {
            return;
        }
        if let Some(waiting) = path.pending.filter(|w| !w.answer) {
            path.held = Some(waiting);
        }
        path.pending = Some(Pending { due: now + ANSWER_GRACE, sent: 1, heard: 0, answer: true });
    }

    /// When [`Transport::poll_lxmf`] has something to send next.
    pub fn next_lxmf(&self) -> Option<Instant> {
        self.lxmf.as_ref().and_then(LxmfService::next)
    }

    /// The next packet of our own address, if one is due: its announce, or a
    /// reply. `name`: shown in apps; `info`: more about the node, one
    /// msgpack value; `status`: the reply to "status".
    pub fn poll_lxmf(&mut self, now: Instant, random: u32, name: &str, info: &[u8], status: &str) -> Option<Vec<u8, MTU>> {
        let packet = self.lxmf.as_mut()?.poll(now, random, name, info, status)?;
        let p = Packet::parse(&packet).ok()?;
        // A reply to somebody further away goes through the next node.
        match self.paths.iter_mut().find(|x| x.destination == *p.destination) {
            Some(x) if p.packet_type == PacketType::Data && x.hops > 1 => {
                x.used = now;
                let mut out = Vec::new();
                for part in [&[packet[0] | 0x50, 0][..], &x.next_hop, &packet[2..]] {
                    out.extend_from_slice(part).ok()?;
                }
                Some(out)
            }
            _ => Some(packet),
        }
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

/// The same packet with another hop count.
fn with_hops(raw: &[u8], hops: u8) -> Vec<u8, MTU> {
    let mut out = Vec::new();
    let _ = out.extend_from_slice(raw); // received packets always fit
    if let Some(h) = out.get_mut(1) {
        *h = hops;
    }
    out
}

impl Path {
    fn signing_key(&self) -> Option<[u8; 32]> {
        self.announce.first_chunk().map(identity::signing_key)
    }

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
    use crate::rns::lxmf_service::Confirm;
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
    fn replies_take_the_known_path() {
        let us = Identity::from_secret(&core::array::from_fn(|i| i as u8));
        let mut stamp = [0; STAMP_LEN];
        stamp[..8].copy_from_slice(&5_031_398u64.to_le_bytes()); // see lxmf_service.rs
        for hops in [0, 2] {
            let (mut t, d) = (node(), dest(0));
            let config = Config { stamp, contacts: Vec::from_slice(&[d.hash]).unwrap(), confirm: Confirm::Contacts };
            t.set_lxmf(LxmfService::new(Identity::from_secret(&core::array::from_fn(|i| i as u8)), config));
            let to = *t.lxmf().unwrap().destination();
            let announce = d.announce(1000, true);
            t.on_packet(&if hops == 0 { announce } else { relayed(&announce, &OTHER, hops) }, at(0), 0, air);
            assert!(t.poll_lxmf(at(15_000), 1, "n", &[0xC0], "").is_some());

            let m: Vec<u8, MTU> = crate::rns::lxmf::compose(&d.identity, &d.hash, &to, 1010, "status").unwrap();
            let mut raw: Vec<u8, MTU> = Vec::from_slice(&[0, hops]).unwrap();
            raw.extend_from_slice(&to).unwrap();
            raw.push(0).unwrap();
            let once = d.identity.one_time(&[&m]);
            let public = us.public().first_chunk().unwrap();
            raw.extend_from_slice(&identity::encrypt::<MTU>(&m, public, us.hash(), once).unwrap()).unwrap();
            assert!(t.on_packet(&raw, at(20_000), 0, air).is_some()); // confirmed

            let reply = t.poll_lxmf(at(21_500), 1, "n", &[0xC0], "fine").unwrap();
            let p = Packet::parse(&reply).unwrap();
            assert_eq!((p.destination, p.transport_id), (&d.hash, (hops > 0).then_some(&OTHER)));
            assert!(d.identity.decrypt::<MTU>(p.data).unwrap().windows(4).any(|w| w == b"fine"));

            // The confirmation comes back to us and goes no further.
            let hash = p.hash();
            let mut proof: Vec<u8, MTU> = Vec::from_slice(&[3, hops]).unwrap();
            proof.extend_from_slice(&hash[..HASH_LEN]).unwrap();
            proof.push(0).unwrap();
            proof.extend_from_slice(&d.identity.sign(&hash)).unwrap();
            assert!(t.on_packet(&proof, at(22_000), 0, air).is_none());
            assert!(t.next_lxmf().is_some_and(|n| n > at(1_000_000)));
        }
    }

    #[test]
    fn confirms_packets_sent_to_us() {
        let mut t = node();
        t.set_lxmf(LxmfService::new(Identity::from_secret(&core::array::from_fn(|i| i as u8)), Config::default()));
        let us = *t.lxmf().unwrap().destination();
        let packet = |dest: &Hash, len: usize, fill: u8| {
            let mut raw: Vec<u8, MTU> = Vec::new();
            raw.extend_from_slice(&[0x00, 0]).unwrap();
            raw.extend_from_slice(dest).unwrap();
            raw.push(0).unwrap();
            raw.extend_from_slice(&[fill; 200][..len]).unwrap();
            raw
        };
        let raw = packet(&us, 96, 7);
        assert!(t.on_packet(&raw, at(0), 0, air).is_none()); // off by default
        t.set_contacts(Config { confirm: Confirm::All, ..Config::default() }, at(0));

        let proof = t.on_packet(&raw, at(0), 0, air).unwrap();
        let p = Packet::parse(&proof).unwrap();
        let hash = Packet::parse(&raw).unwrap().hash();
        assert_eq!((p.packet_type, p.hops, &p.destination[..]), (PacketType::Proof, 0, &hash[..HASH_LEN]));
        let public = Identity::from_secret(&core::array::from_fn(|i| i as u8));
        assert!(identity::verify(public.public(), &hash, p.data.try_into().unwrap()));

        // Not too often; again later (the first one may have been lost).
        assert!(t.on_packet(&packet(&us, 112, 8), at(4999), 0, air).is_none());
        assert_eq!(t.on_packet(&raw, at(5000), 0, air).unwrap(), proof);
        // Addressed to us through us, as another node may do.
        assert_eq!(t.on_packet(&relayed(&raw, &ME, 1), at(20_000), 0, air).unwrap(), proof);
        // Not encrypted data, or for somebody else.
        for (dest, len) in [(&us, 95), (&us, 80), (&us, 10), (&OTHER, 96)] {
            assert!(t.on_packet(&packet(dest, len, 7), at(40_000), 0, air).is_none());
        }
        assert!(t.on_packet(&relayed(&raw, &OTHER, 1), at(40_000), 0, air).is_none());
        assert_eq!(t.forwarded(), 0);
    }

    /// Our own address: the time comes from contacts we route for.
    #[test]
    fn own_address() {
        let (mut t, d) = (node(), dest(0));
        let mut stamp = [0; STAMP_LEN];
        stamp[..8].copy_from_slice(&5_031_398u64.to_le_bytes()); // see lxmf_service.rs
        let config = Config { stamp, contacts: Vec::from_slice(&[d.hash]).unwrap(), confirm: Confirm::None };
        t.set_lxmf(LxmfService::new(Identity::from_secret(&core::array::from_fn(|i| i as u8)), Config::default()));
        let us = *t.lxmf().unwrap().destination();

        // Heard before it became a contact.
        t.on_packet(&d.announce(1000, true), at(2000), 0, air);
        assert_eq!(t.next_lxmf(), None);
        t.set_contacts(config.clone(), at(3000));
        assert_eq!(t.next_lxmf(), Some(at(17_000)));
        let raw = t.poll_lxmf(at(17_000), 1, "n", &[0xC0], "").unwrap();
        assert_eq!(Announce::verify(&Packet::parse(&raw).unwrap(), true).unwrap().emitted(), 1015);

        // Our announce coming back isn't a path.
        t.on_packet(&relayed(&raw, &OTHER, 1), at(18_000), 0, air);
        assert_eq!(t.path_count(), 1);

        // Unstamped requests are ignored, the same one is answered once.
        t.on_packet(&request(&us, &REQUESTER, 1, false), at(60_000), 0, air);
        assert_eq!(t.next_lxmf(), Some(at(17_000 + 7_200_000)));
        t.on_packet(&request(&us, &REQUESTER, 1, true), at(60_000), 0, air);
        assert_eq!(t.next_lxmf(), Some(at(60_000)));
        assert_eq!(Packet::parse(&t.poll_lxmf(at(60_000), 1, "n", &[0xC0], "").unwrap()).unwrap().context, 0x0B);
        t.on_packet(&request(&us, &REQUESTER, 1, true), at(120_000), 0, air);
        assert_eq!(t.next_lxmf(), Some(at(17_000 + 7_200_000)));

        // From the announce itself, after a boot.
        let mut t = node();
        t.set_lxmf(LxmfService::new(Identity::from_secret(&core::array::from_fn(|i| i as u8)), config));
        t.on_packet(&d.announce(2000, true), at(1000), 0, air);
        assert_eq!(t.next_lxmf(), Some(at(16_000)));
    }

    /// Transport off: our own address works, nothing is passed on.
    #[test]
    fn without_routing() {
        let (mut t, d) = (node(), dest(0));
        let mut stamp = [0; STAMP_LEN];
        stamp[..8].copy_from_slice(&5_031_398u64.to_le_bytes()); // see lxmf_service.rs
        let config = Config { stamp, contacts: Vec::from_slice(&[d.hash]).unwrap(), confirm: Confirm::All };
        t.set_lxmf(LxmfService::new(Identity::from_secret(&core::array::from_fn(|i| i as u8)), config));
        let us = *t.lxmf().unwrap().destination();
        t.on_packet(&d.announce(1000, true), at(1000), 0, air);
        assert!(t.next().is_some()); // to pass on
        t.set_routing(false);
        assert_eq!(t.next(), None);
        t.on_packet(&d.announce(2000, true), at(2000), 0, air);
        t.on_packet(&request(&d.hash, &REQUESTER, 1, true), at(3000), 0, air);
        assert_eq!((t.path_count(), t.next()), (1, None));
        let mut data: Vec<u8, MTU> = Vec::from_slice(&[0, 0]).unwrap();
        data.extend_from_slice(&d.hash).unwrap();
        data.extend_from_slice(&[0; 97]).unwrap();
        assert!(t.on_packet(&relayed(&data, &ME, 0), at(4000), 0, air).is_none());

        // The time from the contact, path requests and packets for us.
        let raw = t.poll_lxmf(at(16_000), 1, "n", &[0xC0], "").unwrap();
        assert_eq!(Announce::verify(&Packet::parse(&raw).unwrap(), true).unwrap().emitted(), 2014);
        t.on_packet(&request(&us, &REQUESTER, 2, true), at(60_000), 0, air);
        assert_eq!(t.next_lxmf(), Some(at(60_000)));
        data[2..18].copy_from_slice(&us);
        assert!(t.on_packet(&data, at(61_000), 0, air).is_some());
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
        t.on_packet(&raw, at(1000), 200, air);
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
        t.on_packet(&raw, at(0), 0, air);
        t.poll(at(0), air).unwrap();
        t.on_packet(&relayed(&raw, &OTHER, 2), at(3000), 0, air);
        assert_eq!(t.next(), None);
        assert_eq!((t.paths[0].hops, t.paths[0].next_hop), (1, d.hash)); // path unchanged
        // Two neighbours sent it too.
        let mut t = node();
        t.on_packet(&raw, at(0), 0, air);
        t.poll(at(0), air).unwrap();
        t.on_packet(&relayed(&raw, &OTHER, 1), at(1000), 0, air);
        assert!(t.next().is_some());
        t.on_packet(&relayed(&raw, &REQUESTER, 1), at(2000), 0, air);
        assert_eq!(t.next(), None);
    }

    #[test]
    fn only_newer_announces_change_a_path() {
        let (mut t, d) = (node(), dest(0));
        t.on_packet(&relayed(&d.announce(100, true), &OTHER, 3), at(0), 0, air);
        assert_eq!((t.paths[0].hops, t.paths[0].next_hop), (4, OTHER));
        // Replayed and older ones, even with fewer hops, change nothing.
        t.on_packet(&d.announce(100, true), at(10), 0, air);
        t.on_packet(&d.announce(99, true), at(20), 0, air);
        assert_eq!(t.paths[0].hops, 4);
        // A newer one does, also over a longer way.
        t.on_packet(&d.announce(101, true), at(30), 0, air);
        assert_eq!((t.paths[0].hops, t.paths[0].next_hop), (1, d.hash));
        t.on_packet(&relayed(&d.announce(102, true), &OTHER, 5), at(40), 0, air);
        assert_eq!((t.path_count(), t.paths[0].hops), (1, 6));
    }

    #[test]
    fn ignored_announces() {
        let (mut t, d) = (node(), dest(0));
        t.on_packet(&d.announce(100, false), at(0), 0, air); // no stamp
        let mut forged = d.announce(100, true);
        forged[100] ^= 1;
        t.on_packet(&forged, at(0), 0, air);
        t.on_packet(&relayed(&d.announce(100, true), &ME, 1), at(0), 0, air); // our own
        assert_eq!((t.path_count(), t.next()), (0, None));
        let mut no_id = Transport::new();
        no_id.on_packet(&d.announce(100, true), at(0), 0, air);
        assert_eq!(no_id.path_count(), 0);
    }

    #[test]
    fn answers_path_requests_once() {
        let (mut t, d) = (node(), dest(0));
        let raw = d.announce(100, true);
        t.on_packet(&request(&d.hash, &REQUESTER, 1, true), at(0), 0, air); // not known yet
        t.on_packet(&relayed(&raw, &OTHER, 1), at(0), 0, air);
        t.poll(at(0), air).unwrap();
        t.poll(at(5500), air).unwrap();
        assert_eq!(t.next(), None);

        t.on_packet(&request(&d.hash, &REQUESTER, 2, false), at(10_000), 0, air); // no stamp
        t.on_packet(&request(&d.hash, &OTHER, 3, true), at(10_000), 0, air); // it's our next hop
        t.on_packet(&request(&[1; 16], &REQUESTER, 2, true), at(10_000), 0, air); // unknown
        assert_eq!(t.next(), None);

        let r = request(&d.hash, &REQUESTER, 2, true);
        t.on_packet(&r, at(10_000), 0, air);
        assert_eq!(t.next(), Some(at(10_400)));
        let out = t.poll(at(10_400), air).unwrap();
        let mut expected = relayed(&raw, &ME, 2);
        expected[34] = CONTEXT_PATH_RESPONSE;
        assert_eq!(out, expected);
        assert_eq!(t.next(), None);
        t.on_packet(&r, at(11_000), 0, air); // repeated request
        assert_eq!(t.next(), None);
    }

    #[test]
    fn answer_doesnt_cancel_the_rebroadcast() {
        let (mut t, d) = (node(), dest(0));
        t.on_packet(&d.announce(100, true), at(0), 499, air);
        t.on_packet(&request(&d.hash, &REQUESTER, 1, true), at(10), 0, air);
        assert_eq!(t.poll(at(410), air).unwrap()[34], CONTEXT_PATH_RESPONSE);
        assert_eq!(t.poll(at(499), air).unwrap()[34], CONTEXT_NONE);
    }

    #[test]
    fn path_responses_are_learned_but_not_passed_on() {
        let (mut t, d) = (node(), dest(0));
        let mut raw = relayed(&d.announce(100, true), &OTHER, 1);
        raw[34] = CONTEXT_PATH_RESPONSE;
        t.on_packet(&raw, at(0), 0, air);
        assert_eq!((t.path_count(), t.next()), (1, None));
    }

    #[test]
    fn airtime_cap_and_nearest_first() {
        let (mut t, a, b) = (node(), dest(0), dest(1));
        t.on_packet(&relayed(&a.announce(100, true), &OTHER, 4), at(0), 0, air);
        t.on_packet(&b.announce(100, true), at(0), 0, air);
        assert_eq!(Packet::parse(&t.poll(at(0), air).unwrap()).unwrap().destination, &b.hash);
        // 100 ms on air: nothing for 5 s, except answers.
        assert!(t.poll(at(4999), air).is_none());
        assert_eq!(t.next(), Some(at(5000)));
        assert_eq!(Packet::parse(&t.poll(at(5000), air).unwrap()).unwrap().destination, &a.hash);
        t.on_packet(&request(&b.hash, &REQUESTER, 1, true), at(5000), 0, air);
        assert!(t.poll(at(5400), air).is_some());
    }

    #[test]
    fn full_table_drops_the_oldest_and_paths_expire() {
        let (mut t, a, b) = (node(), dest(0), dest(1));
        t.on_packet(&a.announce(100, true), at(0), 0, air);
        // Fill up with copies under other (fake) addresses.
        while !t.paths.is_full() {
            let n = t.paths.len();
            let x = Path {
                destination: [n as u8; HASH_LEN],
                next_hop: OTHER,
                hops: 1,
                updated: at(n as u64),
                used: at(n as u64),
                emitted: 0,
                pending: None,
                held: None,
                context_flag: false,
                announce: Vec::new(),
            };
            let _ = t.paths.push(x);
        }
        t.on_packet(&b.announce(100, true), at(1000), 0, air);
        assert_eq!(t.path_count(), PATHS);
        assert!(!t.paths.iter().any(|x| x.destination == a.hash));
        // Everything but b is a week old: gone at the next packet.
        t.on_packet(&b.announce(99, true), at(500) + PATH_LIFETIME, 0, air);
        assert_eq!((t.path_count(), t.paths[0].destination), (1, b.hash));
    }

    /// `raw` sent through transport node `via`.
    fn via(raw: &[u8], via: &Hash) -> Vec<u8, MTU> {
        relayed(raw, via, 0)
    }

    fn packet(flags: u8, destination: &Hash, context: u8, data: &[u8]) -> Vec<u8, MTU> {
        let mut raw = Vec::new();
        for part in [&[flags, 0][..], destination, &[context], data] {
            raw.extend_from_slice(part).unwrap();
        }
        raw
    }

    /// Two transport nodes in a row, knowing `d` behind the second one:
    /// sender - a - b - d.
    fn chain(d: &Dest) -> (Transport, Transport) {
        let (mut a, mut b) = (node(), node());
        b.set_id(OTHER);
        b.on_packet(&d.announce(100, true), at(0), 0, air);
        let on = b.poll(at(0), air).unwrap();
        a.on_packet(&on, at(0), 0, air);
        assert_eq!((a.paths[0].hops, a.paths[0].next_hop), (2, OTHER));
        (a, b)
    }

    #[test]
    fn packet_and_proof_over_two_nodes() {
        let d = dest(0);
        let (mut a, mut b) = chain(&d);
        let plain = packet(0x00, &d.hash, 0, b"secret");
        let sent = via(&plain, &ME);
        let one = a.on_packet(&sent, at(10), 0, air).unwrap();
        assert_eq!(one, relayed(&plain, &OTHER, 1));
        assert!(b.on_packet(&sent, at(10), 0, air).is_none()); // not for b
        let two = b.on_packet(&one, at(20), 0, air).unwrap();
        assert_eq!(two, with_hops(&plain, 2)); // no transport header left
        assert!(a.on_packet(&one, at(20), 0, air).is_none());
        assert!(a.on_packet(&sent, at(30), 0, air).is_none()); // once only

        let mut hash = [0; HASH_LEN];
        hash.copy_from_slice(&Packet::parse(&two).unwrap().hash()[..HASH_LEN]);
        let proof = packet(0x03, &hash, 0, &[9; 64]);
        let one = b.on_packet(&proof, at(40), 0, air).unwrap();
        let two = a.on_packet(&one, at(50), 0, air).unwrap();
        assert_eq!(two, with_hops(&proof, 2));
        assert!(a.on_packet(&packet(0x03, &hash, 0, &[8; 64]), at(60), 0, air).is_none());
        assert_eq!((a.forwarded(), b.forwarded()), (2, 2));
    }

    #[test]
    fn not_forwarded() {
        let d = dest(0);
        let (mut a, _) = chain(&d);
        // Broadcast to a neighbour, unknown destination, unknown proof.
        assert!(a.on_packet(&packet(0x00, &d.hash, 0, b"x"), at(10), 0, air).is_none());
        assert!(a.on_packet(&via(&packet(0x00, &[1; 16], 0, b"x"), &ME), at(10), 0, air).is_none());
        assert!(a.on_packet(&packet(0x03, &[2; 16], 0, &[9; 64]), at(10), 0, air).is_none());
        // Plain packets are never routed.
        assert!(a.on_packet(&via(&packet(0x08, &d.hash, 0, b"x"), &ME), at(10), 0, air).is_none());
        // Proofs that come too late.
        let p = via(&packet(0x00, &d.hash, 0, b"y"), &ME);
        a.on_packet(&p, at(20), 0, air).unwrap();
        let mut hash = [0; HASH_LEN];
        hash.copy_from_slice(&Packet::parse(&p).unwrap().hash()[..HASH_LEN]);
        let late = at(20) + PROOF_LIFETIME;
        assert!(a.on_packet(&packet(0x03, &hash, 0, &[9; 64]), late, 0, air).is_none());
    }

    /// A link request with size negotiation, and the matching proof.
    fn link_request(d: &Dest, key: u8) -> (Vec<u8, MTU>, Hash) {
        let raw = packet(0x02, &d.hash, 0, &[&[key; 64][..], &[0x20, 1, 0xF4]].concat_array());
        let id = Packet::parse(&raw).unwrap().link_id();
        (raw, id)
    }

    trait ConcatArray {
        fn concat_array(&self) -> [u8; 67];
    }
    impl ConcatArray for [&[u8]; 2] {
        fn concat_array(&self) -> [u8; 67] {
            let mut out = [0; 67];
            out[..64].copy_from_slice(self[0]);
            out[64..].copy_from_slice(self[1]);
            out
        }
    }

    fn link_proof(d: &Dest, id: &Hash) -> Vec<u8, MTU> {
        let key = [0x33; 32];
        let mut signed: Vec<u8, 80> = Vec::new();
        for part in [&id[..], &key, &d.identity.public()[32..]] {
            signed.extend_from_slice(part).unwrap();
        }
        let mut data: Vec<u8, 96> = Vec::new();
        data.extend_from_slice(&d.identity.sign(&signed)).unwrap();
        data.extend_from_slice(&key).unwrap();
        packet(0x0F, id, CONTEXT_LINK_PROOF, &data)
    }

    #[test]
    fn link_over_two_nodes() {
        let d = dest(0);
        let (mut a, mut b) = chain(&d);
        let (request, id) = link_request(&d, 1);
        let one = a.on_packet(&via(&request, &ME), at(10), 0, air).unwrap();
        let two = b.on_packet(&one, at(20), 0, air).unwrap();
        // The size negotiation is gone, the link id is the same.
        assert_eq!(two, with_hops(&request[..request.len() - 3], 2));
        assert_eq!(Packet::parse(&two).unwrap().link_id(), id);
        assert_eq!((a.link_count(), b.link_count()), (1, 1));

        // Nothing passes before the proof, nor with a forged one.
        let hello = packet(0x0C, &id, 0, b"hello");
        assert!(a.on_packet(&hello, at(30), 0, air).is_none());
        let proof = link_proof(&d, &id);
        let mut forged = proof.clone();
        forged[30] ^= 1;
        assert!(b.on_packet(&forged, at(30), 0, air).is_none());
        let one = b.on_packet(&proof, at(40), 0, air).unwrap();
        assert!(b.on_packet(&proof, at(41), 0, air).is_none());
        assert_eq!(a.on_packet(&one, at(50), 0, air).unwrap(), with_hops(&proof, 2));

        // Both ways; each node passes a packet on once.
        let one = a.on_packet(&hello, at(60), 0, air).unwrap();
        assert!(a.on_packet(&hello, at(61), 0, air).is_none());
        let two = b.on_packet(&one, at(70), 0, air).unwrap();
        assert_eq!(two, with_hops(&hello, 2));
        assert!(a.on_packet(&two, at(80), 0, air).is_none()); // b's copy, heard again
        let reply = packet(0x0C, &id, 0, b"reply");
        let one = b.on_packet(&reply, at(90), 0, air).unwrap();
        assert_eq!(a.on_packet(&one, at(100), 0, air).unwrap(), with_hops(&reply, 2));

        // Keepalives are identical each time, and keep the link alive.
        let alive = packet(0x0C, &id, 0xFA, &[0xFF]);
        let later = at(100) + LINK_LIFETIME - Duration::from_secs(1);
        assert!(a.on_packet(&alive, at(110), 0, air).is_some());
        assert!(a.on_packet(&alive, later, 0, air).is_some());
        let after = later + LINK_LIFETIME;
        assert!(a.on_packet(&alive, after, 0, air).is_none());
        assert_eq!(a.link_count(), 0);
    }

    #[test]
    fn link_table_limits() {
        let d = dest(0);
        let (mut a, _) = chain(&d);
        let request = |key| via(&link_request(&d, key).0, &ME);
        // Unanswered requests time out: 6 s per hop + airtime.
        a.on_packet(&request(0), at(0), 0, air).unwrap();
        a.on_packet(&request(1), at(12_100), 0, air).unwrap();
        assert_eq!(a.link_count(), 1);
        // The oldest unanswered one makes room...
        for key in 2..=LINKS as u8 + 1 {
            a.on_packet(&request(key), at(12_100 + key as u64), 0, air).unwrap();
        }
        assert_eq!(a.link_count(), LINKS);
        // ...but not working links.
        for l in &mut a.links {
            l.confirmed = true;
        }
        assert!(a.on_packet(&request(200), at(12_500), 0, air).is_none());
    }

    #[test]
    fn link_proof_by_a_shorter_way() {
        let d = dest(0);
        let (mut a, _) = chain(&d);
        let (request, id) = link_request(&d, 1);
        a.on_packet(&via(&request, &ME), at(10), 0, air).unwrap();
        // Expected over 2 hops, heard directly.
        assert!(a.on_packet(&link_proof(&d, &id), at(20), 0, air).is_some());
        assert_eq!((a.links[0].hops_ahead, a.paths[0].hops), (1, 1));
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
