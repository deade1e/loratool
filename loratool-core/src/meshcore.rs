//! MeshCore repeater (`set meshcore on`): forwards MeshCore packets along the
//! mesh and adverts itself. No radio here: the node feeds it received frames
//! and asks it for frames to send.
//!
//! Follows MeshCore's `Packet.cpp`, `Mesh.cpp` and `simple_repeater` (read
//! 2027-01-02), with that repeater's default settings. A frame is one packet:
//!
//! | size | field                                                      |
//! |------|------------------------------------------------------------|
//! | 1    | version (2 bits), payload type (4), route type (2)         |
//! | 4    | region codes, only with some route types                   |
//! | 1    | path: bytes per node id - 1 (2 bits), number of ids (6)    |
//! | ..   | path: ids (first bytes of the public keys) of repeaters    |
//! | ..   | payload, encrypted for the receiver                        |
//!
//! - Flood: every repeater that hasn't seen the payload adds its id to the
//!   path and sends it on, after a random wait.
//! - Direct: only the repeater whose id is first in the path sends it on,
//!   without that id.
//!
//! Reticulum may use the same channel. The first byte of an RNode frame ends
//! in hex 0 or 1, in MeshCore only that of flooded requests, returned paths
//! and adverts does. Adverts are signed. For the other two we also check that
//! the encrypted part is whole AES blocks; still, a Reticulum frame may
//! rarely be sent on as one of them.
//!
//! Missing: remote administration, regions (packets limited to one aren't
//! sent on, like on a MeshCore repeater without any) and answers to discovery
//! requests.

use crate::config::ANNOUNCE_FIRST_S;
use crate::rns::identity::{self, Identity, SIGNATURE_LEN};
use crate::rns::sha256;
use embassy_time::{Duration, Instant};
use heapless::Vec;

pub(crate) type Frame = Vec<u8, 255>;

// Route types. The first and the last come with region codes.
const SCOPED_FLOOD: u8 = 0;
const FLOOD: u8 = 1;
const DIRECT: u8 = 2;
const SCOPED_DIRECT: u8 = 3;

// Payload types.
const REQUEST: u8 = 0x0;
const RESPONSE: u8 = 0x1;
const TEXT: u8 = 0x2;
const ACK: u8 = 0x3;
const ADVERT: u8 = 0x4;
const GROUP_TEXT: u8 = 0x5;
const GROUP_DATA: u8 = 0x6;
const ANONYMOUS_REQUEST: u8 = 0x7;
const RETURNED_PATH: u8 = 0x8;
const TRACE: u8 = 0x9;
const MULTIPART: u8 = 0xA;
const CONTROL: u8 = 0xB;

const PATH_MAX: usize = 64;
const PAYLOAD_MAX: usize = 184;
const KEY_LEN: usize = 32;
/// Advert: key, time (unix s, u32 LE), signature, then the data.
const ADVERT_DATA: usize = KEY_LEN + 4 + SIGNATURE_LEN;
const ADVERT_DATA_MAX: usize = 32;
/// Advert data: node type (repeater) with the "has a name" flag.
const ADVERT_FLAGS: u8 = 0x82;

/// Hops after which floods, and flooded adverts, aren't sent on.
const FLOOD_HOPS: usize = 63;
const ADVERT_HOPS: usize = 8;
/// A flood with our id this many times in its path goes round in circles (ids
/// of 1, 2 and 3 bytes; short ones may be another node's).
const LOOPS: [usize; 3] = [4, 2, 1];

/// Packets remembered, to send each only once.
const SEEN: usize = 160;
/// Packets waiting for their time to be sent.
const WAITING: usize = 8;

/// Random wait before sending on: up to 5 times this share (in tenths) of the
/// packet's airtime.
const FLOOD_WAIT: u64 = 5;
const DIRECT_WAIT: u64 = 3;
/// The parts of a multipart ack are this far apart.
const ACK_SPACING_MS: u64 = 300;

/// Adverts: to the neighbours, and through the whole mesh.
const ADVERT_INTERVAL: Duration = Duration::from_secs(2 * 3600);
const FLOOD_ADVERT_INTERVAL: Duration = Duration::from_secs(47 * 3600);
/// Wait before the first one.
const FIRST_DELAY: Duration = Duration::from_secs(15);
/// Time in adverts while we don't know it: this plus the seconds since boot,
/// like MeshCore (15 May 2024). Who has heard a later one ignores them.
const TIME_UNKNOWN: u64 = 1_715_770_351;

struct Packet<'a> {
    header: u8,
    /// Region codes, or empty.
    codes: &'a [u8],
    path_len: u8,
    path: &'a [u8],
    payload: &'a [u8],
}

impl<'a> Packet<'a> {
    fn parse(raw: &'a [u8]) -> Option<Self> {
        let (&header, rest) = raw.split_first()?;
        if header >> 6 != 0 {
            return None; // a later version
        }
        let scoped = matches!(header & 3, SCOPED_FLOOD | SCOPED_DIRECT);
        let (codes, rest) = rest.split_at_checked(if scoped { 4 } else { 0 })?;
        let (&path_len, rest) = rest.split_first()?;
        let bytes = id_len(path_len) * ids(path_len);
        if id_len(path_len) > 3 || bytes > PATH_MAX {
            return None;
        }
        let (path, payload) = rest.split_at_checked(bytes)?;
        (!payload.is_empty() && payload.len() <= PAYLOAD_MAX).then_some(Self { header, codes, path_len, path, payload })
    }

    fn route(&self) -> u8 {
        self.header & 3
    }

    fn kind(&self) -> u8 {
        self.header >> 2 & 0xF
    }

    /// May a flood of this be sent on? Only known types, complete ones, and
    /// adverts only if they're genuine.
    fn is_sound(&self) -> bool {
        let len = self.payload.len();
        match self.kind() {
            ACK => len >= 4,
            // Two ids and a 2-byte MAC, then AES blocks. Checked to the byte
            // only where a Reticulum frame could look the same.
            REQUEST | RETURNED_PATH => len > 4 && (len - 4).is_multiple_of(16),
            RESPONSE | TEXT => len > 4,
            ANONYMOUS_REQUEST => len > 1 + KEY_LEN + 2,
            GROUP_TEXT | GROUP_DATA => len > 3,
            ADVERT => self.is_genuine_advert(),
            _ => false,
        }
    }

    fn is_genuine_advert(&self) -> bool {
        let Some((head, data)) = self.payload.split_at_checked(ADVERT_DATA) else { return false };
        let (signed, signature) = head.split_at(KEY_LEN + 4);
        let (Some(key), Some(signature)) = (signed.first_chunk(), signature.first_chunk()) else { return false };
        // MeshCore signs and checks no more than this.
        let data = &data[..data.len().min(ADVERT_DATA_MAX)];
        let mut message: Vec<u8, { KEY_LEN + 4 + ADVERT_DATA_MAX }> = Vec::new();
        message.extend_from_slice(signed).is_ok()
            && message.extend_from_slice(data).is_ok()
            && identity::verify_with(key, &message, signature)
    }
}

fn id_len(path_len: u8) -> usize {
    (path_len >> 6) as usize + 1
}

fn ids(path_len: u8) -> usize {
    (path_len & 63) as usize
}

fn frame(parts: &[&[u8]]) -> Option<Frame> {
    let mut f = Vec::new();
    for p in parts {
        f.extend_from_slice(p).ok()?;
    }
    Some(f)
}

struct Waiting {
    due: Instant,
    /// Lowest first.
    priority: u8,
    frame: Frame,
}

pub(crate) struct Meshcore {
    /// The node's Reticulum identity: MeshCore uses its Ed25519 key. `None`:
    /// no usable key, so nothing works.
    identity: Option<Identity>,
    on: bool,
    /// Ring of packets seen (start of their hash).
    seen: [[u8; 8]; SEEN],
    next_seen: usize,
    waiting: Vec<Waiting, WAITING>,
    next_advert: Instant,
    next_flood_advert: Instant,
    forwarded: u32,
}

impl Meshcore {
    pub(crate) const fn new() -> Self {
        Self {
            identity: None,
            on: false,
            seen: [[0; 8]; SEEN],
            next_seen: 0,
            waiting: Vec::new(),
            next_advert: Instant::from_ticks(0),
            next_flood_advert: Instant::from_ticks(0),
            forwarded: 0,
        }
    }

    pub(crate) fn set_identity(&mut self, identity: Identity) {
        // Keys starting with these are reserved in MeshCore.
        self.identity = Some(identity).filter(|i| !matches!(key_of(i)[0], 0x00 | 0xFF));
    }

    /// Our public key, if we have one MeshCore accepts.
    pub(crate) fn key(&self) -> Option<&[u8]> {
        self.identity.as_ref().map(key_of)
    }

    /// Packets sent on since boot.
    pub(crate) fn forwarded(&self) -> u32 {
        self.forwarded
    }

    pub(crate) fn set_on(&mut self, on: bool, now: Instant) {
        if on != self.on {
            self.on = on;
            self.waiting.clear();
            self.next_advert = (now + FIRST_DELAY).max(Instant::from_secs(ANNOUNCE_FIRST_S));
            self.next_flood_advert = now + FLOOD_ADVERT_INTERVAL;
        }
    }

    /// Handle a received frame, MeshCore or not. `snr_q`: its SNR in quarter
    /// dB; `airtime_ms`: time on air of a frame of this length. Returns false
    /// if there was no room for it.
    pub(crate) fn on_frame(
        &mut self,
        raw: &[u8],
        snr_q: i16,
        now: Instant,
        random: u32,
        airtime_ms: impl Fn(usize) -> u64,
    ) -> bool {
        let Some((priority, extra_ms, share, frame)) = self.route(raw, snr_q) else { return true };
        let most = 5 * airtime_ms(frame.len()) * share / 10;
        let due = now + Duration::from_millis(extra_ms + random as u64 % (most + 1));
        let fits = self.waiting.push(Waiting { due, priority, frame }).is_ok();
        self.forwarded += fits as u32;
        fits
    }

    /// The frame to send on, if any, with its priority, an extra wait (ms) and
    /// its `FLOOD_WAIT` or `DIRECT_WAIT`.
    fn route(&mut self, raw: &[u8], snr_q: i16) -> Option<(u8, u64, u64, Frame)> {
        let mut key = [0; KEY_LEN];
        key.copy_from_slice(self.key()?);
        let p = Packet::parse(raw)?;
        if matches!(p.route(), FLOOD | SCOPED_FLOOD) {
            let (priority, f) = self.flood(&p, &key)?;
            return Some((priority, 0, FLOOD_WAIT, f));
        }
        if p.kind() == TRACE {
            return Some((5, 0, DIRECT_WAIT, self.trace(&p, &key, snr_q)?));
        }
        if p.kind() == CONTROL && p.payload[0] & 0x80 != 0 {
            return None; // for neighbours only
        }

        // Are we next?
        let n = id_len(p.path_len);
        let rest = p.path.strip_prefix(&key[..n])?;
        let path_len = p.path_len - 1;
        let plain_ack = ACK << 2 | DIRECT;
        let (header, codes, payload, extra_ms) = match p.kind() {
            ACK => (plain_ack, &[][..], p.payload, 0),
            // One of several copies of an ack: goes on as a plain one.
            MULTIPART => {
                let (&head, ack) = p.payload.split_first()?;
                if head & 0xF != ACK || ack.len() < 4 {
                    return None;
                }
                (plain_ack, &[][..], ack, ((head >> 4) as u64 + 1) * ACK_SPACING_MS)
            }
            _ => (p.header, p.codes, p.payload, 0),
        };
        if !self.is_new(&[&[p.kind()], payload]) {
            return None;
        }
        Some((0, extra_ms, DIRECT_WAIT, frame(&[&[header], codes, &[path_len], rest, payload])?))
    }

    /// Flood: add our id. The more hops it made, the less urgent it is.
    fn flood(&mut self, p: &Packet, key: &[u8; KEY_LEN]) -> Option<(u8, Frame)> {
        // Limited to a region: we have none.
        if p.codes.iter().take(2).any(|b| *b != 0) {
            return None;
        }
        let (n, hops) = (id_len(p.path_len), ids(p.path_len));
        let hops_max = if p.kind() == ADVERT { ADVERT_HOPS } else { FLOOD_HOPS };
        let loops = p.path.chunks_exact(n).filter(|id| key.starts_with(id)).count();
        if hops >= hops_max || (hops + 1) * n > PATH_MAX || loops >= LOOPS[n - 1] {
            return None;
        }
        // Our own advert coming back.
        if p.kind() == ADVERT && p.payload.starts_with(key) {
            return None;
        }
        // Signatures take long: only check those of new packets.
        if self.has_seen(&packet_hash(&[&[p.kind()], p.payload])) || !p.is_sound() {
            return None;
        }
        self.is_new(&[&[p.kind()], p.payload]);
        let f = frame(&[&[p.header], p.codes, &[p.path_len + 1], p.path, &key[..n], p.payload])?;
        Some((hops as u8 + 1, f))
    }

    /// Trace: its route is in the payload, and the path collects the SNR at
    /// each hop instead.
    fn trace(&mut self, p: &Packet, key: &[u8; KEY_LEN], snr_q: i16) -> Option<Frame> {
        // Tag, code, flags (id length), ids of the route.
        let (head, route) = p.payload.split_at_checked(9)?;
        let n = 1usize << (head[8] & 3);
        let hops = p.path_len as usize;
        // Also leaves room for one more.
        if hops >= PATH_MAX - 1 || route.get(hops * n..(hops + 1) * n)? != &key[..n] {
            return None;
        }
        let snr = snr_q.clamp(i8::MIN as i16, i8::MAX as i16) as i8 as u8;
        let f = frame(&[&[p.header], p.codes, &[p.path_len + 1], p.path, &[snr], p.payload])?;
        // It may come by again on its way back: that's another packet.
        self.is_new(&[&[TRACE, p.path_len, 0], p.payload]).then_some(f)
    }

    /// Remember a packet; false if we've seen it already.
    fn is_new(&mut self, parts: &[&[u8]]) -> bool {
        let hash = packet_hash(parts);
        if self.has_seen(&hash) {
            return false;
        }
        self.seen[self.next_seen] = hash;
        self.next_seen = (self.next_seen + 1) % SEEN;
        true
    }

    fn has_seen(&self, hash: &[u8; 8]) -> bool {
        self.seen.contains(hash)
    }

    /// Time for an advert?
    pub(crate) fn advert_due(&self, now: Instant) -> bool {
        self.identity.is_some() && now >= self.next_advert.min(self.next_flood_advert)
    }

    /// Prepare the advert that's due. `time`: unix s, if known. Of `name` only
    /// what fits.
    pub(crate) fn advert(&mut self, now: Instant, time: Option<u64>, name: &str) {
        let flood = now >= self.next_flood_advert;
        self.next_advert = now + ADVERT_INTERVAL;
        if flood {
            self.next_flood_advert = now + FLOOD_ADVERT_INTERVAL;
        }
        let Some(identity) = &self.identity else { return };
        let time = time.unwrap_or(TIME_UNKNOWN + now.as_secs()) as u32;
        let name = &name[..name.floor_char_boundary(ADVERT_DATA_MAX - 1)];
        let key = key_of(identity);
        let signed = [key, &time.to_le_bytes(), &[ADVERT_FLAGS], name.as_bytes()];
        let mut message: Vec<u8, { KEY_LEN + 4 + ADVERT_DATA_MAX }> = Vec::new();
        for part in signed {
            let _ = message.extend_from_slice(part); // always fits
        }
        let signature = identity.sign(&message);
        let (head, data) = message.split_at(KEY_LEN + 4);
        // To the neighbours: direct, with an empty path.
        let route = if flood { FLOOD } else { DIRECT };
        if let Some(frame) = frame(&[&[ADVERT << 2 | route, 0], head, &signature, data]) {
            let _ = self.waiting.push(Waiting { due: now, priority: 3, frame });
        }
    }

    /// When [`Self::poll`] or [`Self::advert`] has something to do next.
    pub(crate) fn next(&self) -> Option<Instant> {
        self.identity.as_ref()?;
        self.waiting.iter().map(|w| w.due).chain([self.next_advert, self.next_flood_advert]).min()
    }

    /// The next frame to send now, if any.
    pub(crate) fn poll(&mut self, now: Instant) -> Option<Frame> {
        let due = self.waiting.iter().enumerate().filter(|(_, w)| now >= w.due);
        let (i, _) = due.min_by_key(|(_, w)| (w.priority, w.due))?;
        Some(self.waiting.swap_remove(i).frame)
    }
}

/// Its Ed25519 key.
fn key_of(identity: &Identity) -> &[u8] {
    &identity.public()[identity::PUBLIC_LEN - KEY_LEN..]
}

fn packet_hash(parts: &[&[u8]]) -> [u8; 8] {
    let mut out = [0; 8];
    out.copy_from_slice(&sha256(parts)[..8]);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(ms: u64) -> Instant {
        Instant::from_millis(ms)
    }

    /// 1000 ms for every frame.
    fn air(_: usize) -> u64 {
        1000
    }

    fn node(n: u8) -> (Meshcore, [u8; KEY_LEN]) {
        let mut m = Meshcore::new();
        m.set_identity(Identity::from_secret(&[n; 64]));
        m.set_on(true, at(0));
        let mut key = [0; KEY_LEN];
        key.copy_from_slice(m.key().unwrap());
        (m, key)
    }

    fn f(parts: &[&[u8]]) -> Frame {
        frame(parts).unwrap()
    }

    /// What `m` sends on for `raw`.
    fn relay(m: &mut Meshcore, raw: &[u8]) -> Option<Frame> {
        assert!(m.on_frame(raw, -10, at(0), 0, air));
        m.poll(at(0))
    }

    /// Two ids, MAC, one AES block.
    const MESSAGE: [u8; 20] = [0x55; 20];

    #[test]
    fn floods_get_our_id_once() {
        let (mut m, k) = node(1);
        let text = TEXT << 2 | FLOOD;
        assert_eq!(text, 0x09);
        let raw = f(&[&[text, 2, 0x11, 0x22], &MESSAGE]);
        assert_eq!(relay(&mut m, &raw), Some(f(&[&[text, 3, 0x11, 0x22, k[0]], &MESSAGE])));
        // The same payload, whatever its path.
        assert_eq!(relay(&mut m, &f(&[&[text, 0], &MESSAGE])), None);
        assert_eq!(m.forwarded(), 1);
        // Ids of 2 bytes.
        let raw = f(&[&[text, 0x41, 0x11, 0x22], &[7; 20]]);
        assert_eq!(relay(&mut m, &raw), Some(f(&[&[text, 0x42, 0x11, 0x22, k[0], k[1]], &[7; 20]])));
        // Region codes: none set, and one we don't have.
        let scoped = TEXT << 2 | SCOPED_FLOOD;
        let raw = f(&[&[scoped, 0, 0, 9, 9, 0], &[8; 20]]);
        assert_eq!(relay(&mut m, &raw), Some(f(&[&[scoped, 0, 0, 9, 9, 1, k[0]], &[8; 20]])));
        assert_eq!(relay(&mut m, &f(&[&[scoped, 1, 0, 0, 0, 0], &[9; 20]])), None);
    }

    #[test]
    fn flood_limits() {
        let (mut m, k) = node(1);
        let text = TEXT << 2 | FLOOD;
        // Our id: 3 times is fine, 4 is a loop.
        assert!(relay(&mut m, &f(&[&[text, 3], &[k[0]; 3], &[1; 20]])).is_some());
        assert!(relay(&mut m, &f(&[&[text, 4], &[k[0]; 4], &[2; 20]])).is_none());
        // Full path: 63 ids are the most the length can say.
        let other = [!k[0]; 63];
        assert!(relay(&mut m, &f(&[&[text, 62], &other[..62], &[3; 20]])).is_some());
        assert!(relay(&mut m, &f(&[&[text, 63], &other, &[4; 20]])).is_none());
        // Broken, unknown type, later version, too long.
        for raw in [&[][..], &[text], &[text, 0], &[text, 5, 1, 2], &[text, 0, 1, 2, 3, 4], &[text, 0xC0, 1, 2, 3, 4, 5]] {
            assert!(relay(&mut m, raw).is_none());
        }
        assert!(relay(&mut m, &f(&[&[0xC << 2 | FLOOD, 0], &MESSAGE])).is_none());
        assert!(relay(&mut m, &f(&[&[text | 0x40, 0], &MESSAGE])).is_none());
        assert!(relay(&mut m, &f(&[&[text, 0], &[5; PAYLOAD_MAX + 1]])).is_none());
    }

    #[test]
    fn direct_only_if_we_are_next() {
        let (mut m, k) = node(1);
        let text = TEXT << 2 | DIRECT;
        let other = !k[0];
        assert_eq!(relay(&mut m, &f(&[&[text, 2, other, k[0]], &MESSAGE])), None);
        assert_eq!(relay(&mut m, &f(&[&[text, 0], &MESSAGE])), None);
        let raw = f(&[&[text, 2, k[0], other], &MESSAGE]);
        assert_eq!(relay(&mut m, &raw), Some(f(&[&[text, 1, other], &MESSAGE])));
        assert_eq!(relay(&mut m, &raw), None);
        // Region codes stay.
        let scoped = TEXT << 2 | SCOPED_DIRECT;
        let raw = f(&[&[scoped, 1, 2, 3, 4, 0x41, k[0], k[1]], &[6; 20]]);
        assert_eq!(relay(&mut m, &raw), Some(f(&[&[scoped, 1, 2, 3, 4, 0x40], &[6; 20]])));
    }

    #[test]
    fn acks() {
        let (mut m, k) = node(1);
        let ack = [1, 2, 3, 4];
        let out = f(&[&[ACK << 2 | DIRECT, 0], &ack]);
        assert_eq!(relay(&mut m, &f(&[&[ACK << 2 | DIRECT, 1, k[0]], &ack])), Some(out.clone()));
        // Part of several: one more to come, so 600 ms.
        let part = f(&[&[MULTIPART << 2 | DIRECT, 1, k[0], 1 << 4 | ACK], &ack]);
        assert!(m.on_frame(&part, 0, at(0), 0, air));
        assert_eq!(m.poll(at(599)), None);
        assert_eq!(m.poll(at(600)), Some(out));
        assert_eq!(relay(&mut m, &part), None);
    }

    #[test]
    fn trace_collects_snr() {
        let (mut m, k) = node(1);
        let (head, other) = ([9; 8], !k[0]);
        let payload = f(&[&head, &[0, other, k[0], other]]);
        let trace = TRACE << 2 | DIRECT;
        let first = f(&[&[trace, 0], &payload]);
        assert_eq!(relay(&mut m, &first), None);
        let second = f(&[&[trace, 1, 40], &payload]);
        assert_eq!(relay(&mut m, &second), Some(f(&[&[trace, 2, 40, -10i8 as u8], &payload])));
        assert_eq!(relay(&mut m, &second), None);
        // At the end of the route, and a broken length.
        assert_eq!(relay(&mut m, &f(&[&[trace, 3, 1, 2, 3], &payload])), None);
        assert_eq!(relay(&mut m, &f(&[&[trace, 0], &[9; 5]])), None);
    }

    #[test]
    fn adverts() {
        let ((mut a, key), (mut b, other)) = (node(1), node(2));
        let t = at(ANNOUNCE_FIRST_S * 1000);
        assert_eq!(a.next(), Some(t));
        assert!(!a.advert_due(at(59_999)) && a.advert_due(t));
        a.advert(t, Some(0x0102_0304), "a name much longer than the 31 bytes");
        let near = a.poll(t).unwrap();
        assert_eq!(near[..2], [0x12, 0]);
        assert_eq!(near[2..34], key);
        assert_eq!(near[34..38], [4, 3, 2, 1]);
        assert_eq!(&near[102..], b"\x82a name much longer than the 31 ");
        assert_eq!(relay(&mut b, &near), None); // only for neighbours
        assert_eq!(a.next(), Some(t + ADVERT_INTERVAL));

        // Through the mesh.
        let t = at(0) + FLOOD_ADVERT_INTERVAL;
        a.advert(t, None, "x");
        let far = a.poll(t).unwrap();
        assert_eq!(far[..2], [0x11, 0]);
        assert_eq!(far[34..38], (TIME_UNKNOWN as u32 + 47 * 3600).to_le_bytes());
        let mut forged = far.clone();
        forged[40] ^= 1;
        assert_eq!(relay(&mut b, &forged), None);
        let out = relay(&mut b, &far).unwrap();
        assert_eq!((out[1], out[2]), (1, other[0]));
        assert_eq!(relay(&mut a, &out), None); // ours
        // Too many hops for an advert.
        let (mut c, _) = node(3);
        assert_eq!(relay(&mut c, &f(&[&[0x11, 8], &[1; 8], &far[2..]])), None);
    }

    #[test]
    fn waits_and_priorities() {
        let (mut m, k) = node(1);
        let text = |path: &[u8], n: u8| f(&[&[TEXT << 2 | FLOOD, path.len() as u8], path, &[n; 20]]);
        // Floods wait 0 to 2.5 times the airtime, direct ones 0 to 1.5.
        m.on_frame(&text(&[1], 1), 0, at(0), 2500, air);
        assert_eq!(m.next(), Some(at(2500)));
        m.on_frame(&f(&[&[TEXT << 2 | DIRECT, 1, k[0]], &[2; 20]]), 0, at(0), 1501, air);
        assert_eq!(m.next(), Some(at(0)));
        assert_eq!(m.poll(at(0)).unwrap()[2], 2);
        // Among those due, fewer hops first.
        m.on_frame(&text(&[], 3), 0, at(0), 2500, air);
        assert_eq!(m.poll(at(2499)), None);
        assert_eq!(m.poll(at(2500)).unwrap()[1], 1);
        assert_eq!(m.poll(at(2500)).unwrap()[1], 2);
        // No room.
        for n in 0..WAITING as u8 {
            assert!(m.on_frame(&text(&[], 10 + n), 0, at(0), 0, air));
        }
        assert!(!m.on_frame(&text(&[], 99), 0, at(0), 0, air));
        m.set_on(false, at(0));
        assert_eq!(m.poll(at(9999)), None);
    }

    /// RNode frames that look like MeshCore up to the encrypted part.
    #[test]
    fn reticulum_frames() {
        let (mut m, _) = node(1);
        let mut relayed = 0;
        for len in 20..=255 {
            for random in 0..16u8 {
                let mut raw = [0u8; 255];
                for (i, b) in raw.iter_mut().enumerate() {
                    *b = ((i as u32 ^ (random as u32) << 8 ^ (len as u32) << 12).wrapping_mul(2_654_435_761) >> 13) as u8;
                }
                // Data packet to a single destination, 0 hops.
                raw[..3].copy_from_slice(&[random << 4, 0, 0]);
                relayed += relay(&mut m, &raw[..len]).is_some() as u32;
            }
        }
        // Out of 3776.
        assert!(relayed < 40, "{relayed}");
    }

    #[test]
    fn no_key_no_mesh() {
        let mut m = Meshcore::new();
        m.set_on(true, at(0));
        assert_eq!(relay(&mut m, &f(&[&[0x09, 0], &MESSAGE])), None);
        assert_eq!((m.next(), m.advert_due(at(99_000_000))), (None, false));
    }
}
