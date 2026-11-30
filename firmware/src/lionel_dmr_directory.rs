//! Compact, sorted lookup tables prepared for Lionel's microSD card.
use alloc::vec::Vec;
use core::fmt::Write;

pub const HEADER_BYTES: usize = 16;
pub const CALLSIGN_ALPHABET: &[u8; 38] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/-";
const MAX_NAME: usize = 48;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Kind {
    Callsigns,
    Talkgroups,
}

impl Kind {
    pub const fn filename(self) -> &'static str {
        match self { Self::Callsigns => "DMRID.BIN", Self::Talkgroups => "DMRTG.BIN" }
    }

    const fn magic(self) -> [u8; 4] {
        match self { Self::Callsigns => *b"LID1", Self::Talkgroups => *b"LTG1" }
    }

    const fn width(self) -> usize {
        match self { Self::Callsigns => 9, Self::Talkgroups => 6 }
    }
}

pub struct Table {
    data: Vec<u8>,
    kind: Kind,
    count: usize,
}

#[derive(Clone, Copy)]
pub struct Header {
    pub count: usize,
    pub bytes: usize,
    pub crc: u32,
}

impl Header {
    pub fn parse(kind: Kind, raw: [u8; HEADER_BYTES], file_size: usize) -> Option<Self> {
        let [magic, count, bytes, crc] = core::array::from_fn(|i| {
            u32::from_le_bytes(raw[i * 4..][..4].try_into().unwrap())
        });
        let count = count as usize;
        let bytes = bytes as usize;
        if magic.to_le_bytes() != kind.magic() || count == 0 || bytes.checked_add(HEADER_BYTES)? != file_size {
            return None;
        }
        let entries = count.checked_mul(kind.width())?;
        match kind {
            Kind::Callsigns if count <= 400_000 && entries == bytes => {}
            Kind::Talkgroups if count <= 8_192 && bytes >= entries + count * 2
                && bytes <= entries + count * (MAX_NAME + 1) => {}
            _ => return None,
        }
        Some(Self { count, bytes, crc })
    }
}

pub struct Checksum(u32);

impl Checksum {
    pub const fn new() -> Self { Self(u32::MAX) }

    pub fn update(&mut self, data: &[u8]) {
        // Reflected IEEE CRC-32, two table operations per byte.
        const TABLE: [u32; 16] = [0, 0x1db71064, 0x3b6e20c8, 0x26d930ac,
            0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
            0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c,
            0x9b64c2b0, 0x86d3d2d4, 0xa00ae278, 0xbdbdf21c];
        for &byte in data {
            self.0 ^= u32::from(byte);
            self.0 = (self.0 >> 4) ^ TABLE[(self.0 & 15) as usize];
            self.0 = (self.0 >> 4) ^ TABLE[(self.0 & 15) as usize];
        }
    }

    pub const fn finish(self) -> u32 { !self.0 }
}

fn u24(bytes: &[u8]) -> u32 {
    u32::from_le_bytes([bytes[0], bytes[1], bytes[2], 0])
}

impl Table {
    pub fn new(kind: Kind, raw: [u8; HEADER_BYTES], data: Vec<u8>, checksum: u32) -> Option<Self> {
        let header = Header::parse(kind, raw, data.len().checked_add(HEADER_BYTES)?)?;
        (checksum == header.crc).then_some(Self { data, kind, count: header.count })
    }

    pub fn len(&self) -> usize { self.count }

    fn entry(&self, index: usize) -> &[u8] {
        let width = self.kind.width();
        &self.data[index * width..][..width]
    }

    fn group_name(&self, entry: &[u8]) -> Option<&str> {
        let names = &self.data[self.count * self.kind.width()..];
        let name = names.get(u24(&entry[3..]) as usize..)?;
        let len = *name.first()? as usize;
        let name = name.get(1..1 + len)?;
        (len > 0 && len <= MAX_NAME && name.iter().all(|&b| (b' '..=b'~').contains(&b)))
            .then(|| core::str::from_utf8(name).unwrap())
    }

    fn callsign(entry: &[u8]) -> Option<heapless::String<9>> {
        let mut code = u64::from_le_bytes([entry[3], entry[4], entry[5], entry[6], entry[7], entry[8], 0, 0]);
        let mut label = heapless::String::new();
        while code != 0 {
            let letter = (code % 39).checked_sub(1)? as usize;
            label.push(CALLSIGN_ALPHABET[letter] as char).ok()?;
            code /= 39;
        }
        (!label.is_empty()).then_some(label)
    }

    pub fn valid_key(&self, index: usize) -> bool {
        let entry = self.entry(index);
        let id = u24(entry);
        id != 0 && (index == 0 || u24(self.entry(index - 1)) < id)
            && match self.kind {
                Kind::Callsigns => Self::callsign(entry).is_some(),
                Kind::Talkgroups => self.group_name(entry).is_some(),
            }
    }

    pub fn lookup(&self, id: u32) -> Option<heapless::String<MAX_NAME>> {
        let mut first = 0;
        let mut end = self.count;
        while first < end {
            let mid = first + (end - first) / 2;
            let entry = self.entry(mid);
            match u24(entry).cmp(&id) {
                core::cmp::Ordering::Less => first = mid + 1,
                core::cmp::Ordering::Greater => end = mid,
                core::cmp::Ordering::Equal => {
                    let mut result = heapless::String::new();
                    match self.kind {
                        Kind::Callsigns => result.push_str(Self::callsign(entry)?.as_str()),
                        Kind::Talkgroups => result.push_str(self.group_name(entry)?),
                    }.ok()?;
                    return Some(result);
                }
            }
        }
        None
    }
}

/// Keep the number and label on one landscape line. Portrait can wrap it.
pub fn write_label(out: &mut impl Write, prefix: &str, id: u32, label: Option<&str>) -> core::fmt::Result {
    let mut line = heapless::String::<32>::new();
    write!(line, "{prefix} {id}")?;
    let available = line.capacity().saturating_sub(line.len() + 1);
    if let Some(label) = label.filter(|_| available >= 3) {
        line.push(' ').map_err(|_| core::fmt::Error)?;
        if label.len() <= available {
            line.push_str(label).map_err(|_| core::fmt::Error)?;
        } else {
            for ch in label.chars().take(available - 3) {
                line.push(ch).map_err(|_| core::fmt::Error)?;
            }
            line.push_str("...").map_err(|_| core::fmt::Error)?;
        }
    }
    writeln!(out, "{line}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table(kind: Kind, count: u32, data: Vec<u8>) -> Table {
        let mut raw = [0; HEADER_BYTES];
        let crc = crate::persistence::crc32(&data);
        raw[..4].copy_from_slice(&kind.magic());
        raw[4..8].copy_from_slice(&count.to_le_bytes());
        raw[8..12].copy_from_slice(&(data.len() as u32).to_le_bytes());
        raw[12..16].copy_from_slice(&crc.to_le_bytes());
        let mut checksum = Checksum::new();
        for segment in data.chunks(5) { checksum.update(segment); }
        assert!(Table::new(kind, raw, data.clone(), !crc).is_none());
        Table::new(kind, raw, data, checksum.finish()).unwrap()
    }

    #[test]
    fn binary_search_validates_entries_and_preserves_numeric_fallback() {
        let mut calls = Vec::new();
        for (id, label) in [(123u32, b"S50AA"), (0xff_ffff, b"W1AW9")] {
            let packed = label.iter().rev().fold(0u64, |code, letter| {
                code * 39 + CALLSIGN_ALPHABET.iter().position(|ch| ch == letter).unwrap() as u64 + 1
            });
            calls.extend(&id.to_le_bytes()[..3]);
            calls.extend(&packed.to_le_bytes()[..6]);
        }
        let calls = table(Kind::Callsigns, 2, calls);
        assert!(calls.valid_key(0) && calls.valid_key(1));
        assert_eq!(calls.lookup(123).as_deref(), Some("S50AA"));
        assert_eq!(calls.lookup(0xff_ffff).as_deref(), Some("W1AW9"));
        assert!(calls.lookup(124).is_none());

        let groups = table(Kind::Talkgroups, 1, [b"\x5b\0\0\0\0\0".as_slice(), b"\x0aWorld-wide"].concat());
        assert!(groups.valid_key(0));
        let mut text = heapless::String::<96>::new();
        write_label(&mut text, "SRC", 123, calls.lookup(124).as_deref()).unwrap();
        write_label(&mut text, "TG", 91, groups.lookup(91).as_deref()).unwrap();
        assert_eq!(text.as_str(), "SRC 123\nTG 91 World-wide\n");
    }
}
