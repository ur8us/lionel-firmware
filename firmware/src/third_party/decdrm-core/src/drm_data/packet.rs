//! DRM packet mode (ES 201 980 §6.6).
//!
//! A packet-mode MSC stream is cut into fixed-length packets:
//!
//! ```text
//! | header (1 byte)                                   | data field (n bytes) | CRC (2) |
//! | first 1 | last 1 | packet id 2 | PPI 1 | CI 3 |
//! ```
//!
//! * `n` is the SDC type 5 "packet length"; the total packet length is `n + 3`.
//! * Up to four packet ids share one stream; data units (normally MSC data groups)
//!   span one or more packets delimited by the first/last flags.
//! * PPI (padded packet indicator) = 1 means the first data-field byte gives the number
//!   of useful bytes that follow; the rest is padding. A packet with PPI = 1, first =
//!   last = 1 and zero useful bytes carries no data at all.
//! * CI (continuity index) increments modulo 8 for every packet of a packet id,
//!   including padding packets.
//! * The CRC-16 covers header and data field ([`crate::drm_data::crc`]).
//!
//! The receiver side ([`PacketDemux`]) is a port of `CDataDecoder::ProcessDataInternal`
//! (Dream `DataDecoder.cpp`); the transmitter side ([`PacketEncoder`], [`PacketMux`])
//! replaces `CDataEncoder::GeneratePacket` (`DataEncoder.cpp`), whose padded packets
//! are one byte too long and filled with stale data instead of zeros.

use crate::drm_data::crc::{append_crc16, crc16_check};
use crate::drm_data::error::{DataError, Result};
#[allow(unused_imports)]
use alloc::{vec, vec::Vec};

/// Bytes of packet header.
pub const HEADER_LEN: usize = 1;
/// Bytes of packet CRC.
pub const CRC_LEN: usize = 2;
/// Header + CRC: the total packet length is the SDC "packet length" plus this.
pub const OVERHEAD: usize = HEADER_LEN + CRC_LEN;
/// Smallest usable total packet length (one data byte).
pub const MIN_PACKET_LEN: usize = OVERHEAD + 1;
/// Largest total packet length (the SDC packet length field has 8 bits).
pub const MAX_PACKET_LEN: usize = OVERHEAD + 255;
/// Bound one reassembled packet-mode unit, including a full MOT segment.
/// EN 301 234 uses a 13-bit segment size and a two-byte segmentation header.
/// EN 300 401 adds the group header (2), extension (2), segment field (2),
/// user access (1 + at most 15) and CRC (2). Buffers grow only as packets arrive.
pub const MAX_DATA_UNIT_LEN: usize = 0x1fff + 2 + 2 + 2 + 2 + 1 + 15 + 2;

/// The one-byte packet header.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PacketHeader {
    /// First packet of a data unit.
    pub first: bool,
    /// Last packet of a data unit.
    pub last: bool,
    /// Packet id 0..=3.
    pub packet_id: u8,
    /// Padded packet indicator.
    pub padded: bool,
    /// Continuity index 0..=7.
    pub continuity: u8,
}

impl PacketHeader {
    /// Decode the header byte.
    pub fn from_byte(b: u8) -> Self {
        Self {
            first: b & 0x80 != 0,
            last: b & 0x40 != 0,
            packet_id: (b >> 4) & 0x03,
            padded: b & 0x08 != 0,
            continuity: b & 0x07,
        }
    }

    /// Encode the header byte.
    pub fn to_byte(self) -> u8 {
        (u8::from(self.first) << 7)
            | (u8::from(self.last) << 6)
            | ((self.packet_id & 0x03) << 4)
            | (u8::from(self.padded) << 3)
            | (self.continuity & 0x07)
    }
}

/// A CRC-checked packet with its useful payload (padding removed).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// Decoded header.
    pub header: PacketHeader,
    /// Useful bytes of the data field.
    pub payload: &'a [u8],
}

impl<'a> Packet<'a> {
    /// Parse and CRC-check one packet; `bytes.len()` is the total packet length.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < MIN_PACKET_LEN {
            return Err(DataError::Truncated);
        }
        if !crc16_check(bytes) {
            return Err(DataError::CrcMismatch);
        }
        let header = PacketHeader::from_byte(bytes[0]);
        let payload = useful_payload(header, &bytes[HEADER_LEN..bytes.len() - CRC_LEN])?;
        Ok(Self { header, payload })
    }

    /// `true` for a packet that carries no useful data (PPI = 1, length 0, first = last = 1).
    pub fn is_padding(&self) -> bool {
        self.header.first && self.header.last && self.header.padded && self.payload.is_empty()
    }
}

/// Apply the padded-packet indicator to a data field.
fn useful_payload(header: PacketHeader, field: &[u8]) -> Result<&[u8]> {
    if !header.padded {
        return Ok(field);
    }
    let n = usize::from(field[0]);
    if n > field.len() - 1 {
        return Err(DataError::Malformed("padded packet length"));
    }
    Ok(&field[1..1 + n])
}

/// Build a packet of `packet_len` total bytes. The PPI is derived from the payload
/// length (`header.padded` is ignored): a short payload is preceded by its length and
/// followed by zero padding.
pub fn build_packet(header: PacketHeader, payload: &[u8], packet_len: usize) -> Result<Vec<u8>> {
    if !(MIN_PACKET_LEN..=MAX_PACKET_LEN).contains(&packet_len) {
        return Err(DataError::Config("packet length"));
    }
    let field_len = packet_len - OVERHEAD;
    let padded = payload.len() < field_len;
    if payload.len() > field_len {
        return Err(DataError::OutOfRange("packet payload"));
    }
    let mut out = Vec::with_capacity(packet_len);
    out.push(PacketHeader { padded, ..header }.to_byte());
    if padded {
        out.push(payload.len() as u8);
    }
    out.extend_from_slice(payload);
    out.resize(packet_len - CRC_LEN, 0);
    append_crc16(&mut out);
    Ok(out)
}

/// Counters for one packet id.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PacketIdStats {
    /// CRC-good packets with this id (including padding packets).
    pub packets: u64,
    /// Continuity-index jumps.
    pub continuity_errors: u64,
    /// Padding packets (no useful data).
    pub padding_packets: u64,
    /// Complete data units delivered.
    pub data_units: u64,
    /// Data units abandoned because packets were lost or inconsistent.
    pub data_units_dropped: u64,
}

/// Counters for a whole packet stream.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PacketStats {
    /// Packets whose CRC was correct.
    pub packets_ok: u64,
    /// Packets whose CRC was wrong (their packet id is unknown).
    pub packets_crc_error: u64,
    /// CRC-good packets with an impossible PPI length byte.
    pub packets_malformed: u64,
    /// Per packet id counters.
    pub per_id: [PacketIdStats; 4],
}

/// A complete data unit recovered from the packet stream.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DataUnit {
    /// Packet id it was carried on.
    pub packet_id: u8,
    /// The reassembled bytes (normally one MSC data group).
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, Default)]
struct Channel {
    last_ci: Option<u8>,
    buf: Vec<u8>,
    /// A first packet has been seen and no packet since was lost.
    ok: bool,
    /// A data unit is in progress (first seen, last not yet).
    started: bool,
}

/// Receiver: splits each frame's stream bytes into packets, checks CRC and continuity
/// and reassembles data units for all four packet ids.
#[derive(Debug, Clone)]
pub struct PacketDemux {
    packet_len: usize,
    channels: [Channel; 4],
    stats: PacketStats,
}

impl PacketDemux {
    /// `packet_len` is the *total* packet length (SDC packet length + 3).
    pub fn new(packet_len: usize) -> Result<Self> {
        if !(MIN_PACKET_LEN..=MAX_PACKET_LEN).contains(&packet_len) {
            return Err(DataError::Config("packet length"));
        }
        Ok(Self {
            packet_len,
            channels: Default::default(),
            stats: PacketStats::default(),
        })
    }

    /// Total packet length in bytes.
    pub fn packet_len(&self) -> usize {
        self.packet_len
    }

    /// Cumulative counters.
    pub fn stats(&self) -> &PacketStats {
        &self.stats
    }

    /// Forget partially received data units and continuity state (keeps counters).
    pub fn reset(&mut self) {
        self.channels = Default::default();
    }

    /// Feed one multiplex frame's worth of stream bytes. Trailing bytes that do not
    /// form a whole packet are ignored, as in Dream.
    pub fn push_frame(&mut self, stream: &[u8]) -> Vec<DataUnit> {
        // Rust note: `chunks_exact` yields only full-length chunks; the remainder is
        // simply not visited.
        stream
            .chunks_exact(self.packet_len)
            .filter_map(|p| self.push_packet(p))
            .collect()
    }

    /// Feed a single packet (`packet.len()` must be the configured packet length).
    pub fn push_packet(&mut self, packet: &[u8]) -> Option<DataUnit> {
        if packet.len() != self.packet_len || !crc16_check(packet) {
            self.stats.packets_crc_error += 1;
            return None;
        }
        self.stats.packets_ok += 1;
        let header = PacketHeader::from_byte(packet[0]);
        let id = usize::from(header.packet_id);
        let ch = &mut self.channels[id];
        let st = &mut self.stats.per_id[id];
        st.packets += 1;

        // ES 201 980: the CI "shall increment by one modulo-8 for each packet with this
        // packet Id". A jump means packets were lost: the unit in progress is broken.
        if let Some(prev) = ch.last_ci
            && (prev + 1) & 7 != header.continuity
        {
            st.continuity_errors += 1;
            ch.ok = false;
        }
        ch.last_ci = Some(header.continuity);

        let payload = match useful_payload(header, &packet[HEADER_LEN..packet.len() - CRC_LEN]) {
            Ok(p) => p,
            Err(_) => {
                self.stats.packets_malformed += 1;
                ch.ok = false;
                return None;
            }
        };

        if header.first && header.last && header.padded && payload.is_empty() {
            st.padding_packets += 1;
            if ch.started {
                st.data_units_dropped += 1;
            }
            ch.started = false;
            ch.buf.clear();
            return None;
        }

        if header.first {
            if ch.started {
                // The previous unit never got its last packet.
                st.data_units_dropped += 1;
            }
            ch.buf.clear();
            ch.ok = true;
            ch.started = true;
        }
        if ch.started {
            if payload.len() > MAX_DATA_UNIT_LEN - ch.buf.len() {
                st.data_units_dropped += 1;
                ch.started = false;
                ch.ok = false;
                ch.buf.clear();
                return None;
            }
            ch.buf.extend_from_slice(payload);
        }
        if !header.last {
            return None;
        }
        // Last packet of a unit: deliver if the whole unit arrived intact.
        let complete = ch.started && ch.ok && !ch.buf.is_empty();
        ch.started = false;
        ch.ok = false;
        if complete {
            st.data_units += 1;
            // Rust note: `core::mem::take` moves the buffer out and leaves an empty `Vec`
            // behind, avoiding a copy.
            Some(DataUnit {
                packet_id: header.packet_id,
                data: core::mem::take(&mut ch.buf),
            })
        } else {
            st.data_units_dropped += 1;
            ch.buf.clear();
            None
        }
    }
}
