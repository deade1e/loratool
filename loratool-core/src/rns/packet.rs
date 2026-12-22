//! Reticulum packet header.
//!
//! | size | field                                                      |
//! |------|------------------------------------------------------------|
//! | 1    | flags, see below                                           |
//! | 1    | hops                                                       |
//! | 16   | transport id: next transport node (only with header type 2) |
//! | 16   | destination hash (link id for link packets)                |
//! | 1    | context                                                    |
//! | 1..  | data                                                       |
//!
//! Flags, from the top bit: access code present, header type 2, context
//! flag, in transport, destination type (2 bits), packet type (2 bits).

use super::{HASH_LEN, Hash, sha256, truncated_hash};

/// Packets that already travelled this many hops are invalid.
pub const MAX_HOPS: u8 = 128;

const FLAG_IFAC: u8 = 0x80;
const FLAG_HEADER_2: u8 = 0x40;
const FLAG_CONTEXT: u8 = 0x20;
const FLAG_TRANSPORT: u8 = 0x10;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PacketType {
    Data,
    Announce,
    LinkRequest,
    Proof,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DestinationType {
    Single,
    Group,
    Plain,
    Link,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// Shorter than its header plus one data byte.
    TooShort,
    TooManyHops,
    /// Belongs to a network with an interface access code: we can't check
    /// or read it.
    AccessCode,
}

/// A parsed packet, borrowing the received bytes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Packet<'a> {
    pub packet_type: PacketType,
    pub destination_type: DestinationType,
    /// Meaning depends on the packet type (announces: has a ratchet key).
    pub context_flag: bool,
    /// Routed by transport nodes, rather than broadcast.
    pub in_transport: bool,
    pub hops: u8,
    /// The transport node that should forward it.
    pub transport_id: Option<&'a Hash>,
    pub destination: &'a Hash,
    pub context: u8,
    /// Never empty.
    pub data: &'a [u8],
    raw: &'a [u8],
}

impl<'a> Packet<'a> {
    /// `raw`: a whole packet, without the RNode frame header.
    pub fn parse(raw: &'a [u8]) -> Result<Self, Error> {
        let [flags, hops, rest @ ..] = raw else { return Err(Error::TooShort) };
        if flags & FLAG_IFAC != 0 {
            return Err(Error::AccessCode);
        }
        if *hops >= MAX_HOPS {
            return Err(Error::TooManyHops);
        }
        let (transport_id, rest) = if flags & FLAG_HEADER_2 != 0 {
            let (id, rest) = rest.split_first_chunk::<HASH_LEN>().ok_or(Error::TooShort)?;
            (Some(id), rest)
        } else {
            (None, rest)
        };
        let (destination, rest) = rest.split_first_chunk::<HASH_LEN>().ok_or(Error::TooShort)?;
        let (context, data) = rest.split_first().ok_or(Error::TooShort)?;
        if data.is_empty() {
            return Err(Error::TooShort);
        }
        Ok(Self {
            packet_type: match flags & 0b11 {
                0 => PacketType::Data,
                1 => PacketType::Announce,
                2 => PacketType::LinkRequest,
                _ => PacketType::Proof,
            },
            destination_type: match (flags >> 2) & 0b11 {
                0 => DestinationType::Single,
                1 => DestinationType::Group,
                2 => DestinationType::Plain,
                _ => DestinationType::Link,
            },
            context_flag: flags & FLAG_CONTEXT != 0,
            in_transport: flags & FLAG_TRANSPORT != 0,
            hops: *hops,
            transport_id,
            destination,
            context: *context,
            data,
            raw,
        })
    }

    /// The whole packet.
    pub fn raw(&self) -> &'a [u8] {
        self.raw
    }

    /// The link a link request creates: like the packet hash, without what
    /// follows the two 32-byte keys (link size negotiation, which transport
    /// nodes may change).
    pub fn link_id(&self) -> Hash {
        let extra = self.data.len().saturating_sub(64);
        truncated_hash(&[&[self.raw[0] & 0x0F], &self.raw[self.hash_skip()..self.raw.len() - extra]])
    }

    /// Bytes at the start that transport nodes change.
    fn hash_skip(&self) -> usize {
        if self.transport_id.is_some() { 2 + HASH_LEN } else { 2 }
    }

    /// Identifies the packet along its whole route: leaves out what
    /// transport nodes change (hops, transport id, upper flags).
    pub fn hash(&self) -> [u8; 32] {
        sha256(&[&[self.raw[0] & 0x0F], &self.raw[self.hash_skip()..]])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DST: Hash = [0xD5; HASH_LEN];
    const RELAY: Hash = [0x7E; HASH_LEN];

    #[test]
    fn header_1() {
        let mut raw = [0u8; 21];
        raw[0] = 0x08; // plain, data
        raw[1] = 3;
        raw[2..18].copy_from_slice(&DST);
        raw[18] = 0x0B;
        raw[19..].copy_from_slice(b"hi");
        let p = Packet::parse(&raw).unwrap();
        assert_eq!((p.packet_type, p.destination_type), (PacketType::Data, DestinationType::Plain));
        assert_eq!((p.hops, p.transport_id, p.destination, p.context), (3, None, &DST, 0x0B));
        assert!(!p.in_transport && !p.context_flag);
        assert_eq!(p.data, b"hi");
    }

    #[test]
    fn relayed_copy_has_the_same_hash() {
        let mut one = [0u8; 20];
        one[0] = 0x02; // single, link request
        one[2..18].copy_from_slice(&DST);
        one[19] = 0xAA;
        let mut two = [0u8; 36];
        two[0] = 0x52; // the same, header type 2, in transport
        two[1] = 1;
        two[2..18].copy_from_slice(&RELAY);
        two[18..].copy_from_slice(&one[2..]);
        let (a, b) = (Packet::parse(&one).unwrap(), Packet::parse(&two).unwrap());
        assert_eq!((b.transport_id, b.in_transport), (Some(&RELAY), true));
        assert_eq!((a.packet_type, a.destination, a.data), (b.packet_type, b.destination, b.data));
        assert_eq!(a.hash(), b.hash());
    }

    #[test]
    fn rejects() {
        let mut raw = [0u8; 36];
        // Every length up to header + 0 data bytes is too short.
        for n in 0..=19 {
            assert_eq!(Packet::parse(&raw[..n]), Err(Error::TooShort));
        }
        assert!(Packet::parse(&raw[..20]).is_ok());
        raw[0] = FLAG_HEADER_2;
        for n in 0..=35 {
            assert_eq!(Packet::parse(&raw[..n]), Err(Error::TooShort));
        }
        assert!(Packet::parse(&raw).is_ok());
        raw[1] = MAX_HOPS;
        assert_eq!(Packet::parse(&raw), Err(Error::TooManyHops));
        raw[0] = FLAG_IFAC;
        assert_eq!(Packet::parse(&raw), Err(Error::AccessCode));
    }
}
