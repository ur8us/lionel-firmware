//! Bounded extraction of Journaline and ETSI EN 301 234 MOT files.
#[cfg(feature = "drm-journaline")]
use alloc::format;
use alloc::vec::Vec;
use core::fmt::Write;
#[cfg(feature = "drm-journaline")]
use decdrm_embedded_core::drm_data::nml::{NmlBody, NmlObject};
use decdrm_embedded_core::{
    drm_data::{
        datagroup::{DataGroup, SegmentField, group_type},
        packet::PacketDemux,
    },
    mux::sdc::{ApplicationInfo, TimeAndDate, civil_from_mjd},
};

pub mod reception;
pub mod sd_fs;

pub const MAX_FILE: usize = 256 * 1024;
const MAX_DIRECTORY: usize = 32 * 1024;
const MAX_PARTS: usize = 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stamp {
    mjd: u32,
    hour: u8,
    minute: u8,
    second: Option<u8>,
}

impl Stamp {
    pub fn from_sdc(time: &TimeAndDate) -> Option<Self> {
        Self::new(time.mjd, time.hour, time.minute, None)
    }

    fn new(mjd: u32, hour: u8, minute: u8, second: Option<u8>) -> Option<Self> {
        (mjd >= 40_587
            && mjd <= 0x1ffff
            && hour < 24
            && minute < 60
            && second.is_none_or(|s| s < 60))
        .then_some(Self {
            mjd,
            hour,
            minute,
            second,
        })
    }

    fn mot(bytes: &[u8]) -> Option<Self> {
        let value = u32::from_be_bytes(bytes.get(..4)?.try_into().ok()?);
        if value >> 31 == 0 || value & 0x3000 != 0 {
            return None;
        }
        let second = match (value & 0x800 != 0, bytes.len()) {
            (false, 4) => None,
            (true, 6) => Some(bytes[4] >> 2),
            _ => return None,
        };
        Self::new(
            (value >> 14) & 0x1ffff,
            (value >> 6 & 31) as u8,
            (value & 63) as u8,
            second,
        )
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Source<'a> {
    pub short_id: u8,
    pub id: Option<u32>,
    pub label: Option<&'a str>,
    pub stamp: Option<Stamp>,
}

pub struct Asset {
    pub station: heapless::String<48>,
    pub date: heapless::String<10>,
    pub filename: heapless::String<116>,
    pub data: Vec<u8>,
}

fn clean<const N: usize>(label: &str) -> heapless::String<N> {
    let mut clean = heapless::String::new();
    for ch in label.chars() {
        let ch = if ch.is_ascii_alphanumeric() || matches!(ch, '_' | '-' | '.') {
            ch
        } else {
            '_'
        };
        if clean.push(ch).is_err() {
            break;
        }
    }
    while clean.ends_with('.') {
        clean.pop();
    }
    if let Some(non_dot) = clean.find(|ch: char| ch != '.') {
        for _ in 0..non_dot {
            clean.remove(0);
        }
    }
    clean
}

impl Asset {
    fn new(
        source: Source<'_>,
        name: &str,
        stamp: Option<Stamp>,
        digest: u64,
        data: Vec<u8>,
    ) -> Self {
        let mut station = heapless::String::new();
        let label = clean::<30>(source.label.unwrap_or(""));
        let label = if label.is_empty() { "Service" } else { &label };
        if let Some(id) = source.id {
            let _ = write!(station, "{label}_{id:06X}");
        } else {
            let _ = write!(station, "{label}_{}", source.short_id + 1);
        }
        let mut date = heapless::String::new();
        let mut filename = heapless::String::new();
        if let Some(time) = stamp.or(source.stamp) {
            let (year, month, day) = civil_from_mjd(time.mjd);
            let _ = write!(date, "{year:04}-{month:02}-{day:02}");
            let _ = write!(filename, "{:02}{:02}", time.hour, time.minute);
            if let Some(second) = time.second {
                let _ = write!(filename, "{second:02}");
            }
            let _ = filename.push_str("Z_");
        } else {
            let _ = date.push_str("undated");
        }
        let _ = write!(filename, "{digest:016x}_{name}");
        Self {
            station,
            date,
            filename,
            data,
        }
    }
}

pub(crate) type Buffer = fn(usize) -> Option<Vec<u8>>;

#[derive(Default)]
struct Pieces {
    parts: Vec<Option<Vec<u8>>>,
    bytes: usize,
    last: Option<usize>,
}

impl Pieces {
    fn add(&mut self, segment: SegmentField, bytes: Vec<u8>, limit: usize) -> Option<()> {
        let number = usize::from(segment.number);
        if number >= MAX_PARTS
            || bytes.len() > limit
            || self
                .last
                .is_some_and(|last| number > last || segment.last != (number == last))
            || segment.last && self.parts.iter().skip(number + 1).any(Option::is_some)
        {
            return None;
        }
        if self.parts.len() <= number {
            self.parts.resize_with(number + 1, || None);
        }
        if let Some(previous) = &self.parts[number] {
            if previous != &bytes {
                return None;
            }
        } else {
            self.bytes = self
                .bytes
                .checked_add(bytes.len())
                .filter(|&n| n <= limit)?;
            self.parts[number] = Some(bytes);
        }
        if segment.last {
            self.last = Some(number);
        }
        Some(())
    }

    fn complete(&self) -> bool {
        self.last
            .is_some_and(|last| self.parts[..=last].iter().all(Option::is_some))
    }

    fn join(self, buffer: Buffer) -> Option<Vec<u8>> {
        if !self.complete() {
            return None;
        }
        let mut joined = buffer(self.bytes)?;
        for bytes in self.parts.into_iter().flatten() {
            joined.extend_from_slice(&bytes);
        }
        Some(joined)
    }
}

fn local_buffer(size: usize) -> Option<Vec<u8>> {
    let mut bytes = Vec::new();
    bytes.try_reserve_exact(size).ok()?;
    Some(bytes)
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Header {
    size: usize,
    name: heapless::String<88>,
    stamp: Option<Stamp>,
    compression: u8,
}

fn header_size(bytes: &[u8]) -> Option<usize> {
    let size = (usize::from(*bytes.get(3)? & 15) << 9)
        | (usize::from(*bytes.get(4)?) << 1)
        | usize::from(*bytes.get(5)? >> 7);
    (7..=bytes.len()).contains(&size).then_some(size)
}

fn recognized_extension(mime: &[u8], content: u8, subtype: u16) -> &'static str {
    match mime {
        b"text/html" => ".html",
        b"text/plain" => ".txt",
        b"text/css" => ".css",
        b"image/jpeg" => ".jpg",
        b"image/png" => ".png",
        b"image/gif" => ".gif",
        b"image/svg+xml" => ".svg",
        b"image/webp" => ".webp",
        b"audio/mpeg" => ".mp3",
        b"audio/aac" => ".aac",
        b"audio/wav" => ".wav",
        b"video/mp4" => ".mp4",
        b"application/pdf" => ".pdf",
        _ => match (content, subtype) {
            (1, 0 | 1) => ".txt",
            (1, 2) => ".html",
            (1, 3) => ".pdf",
            (2, 0) => ".gif",
            (2, 1) => ".jpg",
            (2, 2) => ".bmp",
            (2, 3) => ".png",
            (3, 0 | 3) => ".mp1",
            (3, 1 | 4) => ".mp2",
            (3, 2 | 5) => ".mp3",
            (3, 7) => ".aiff",
            (4, 0 | 1) => ".mpg",
            (4, 2) => ".mp4",
            _ => ".bin",
        },
    }
}

fn skip<'a>(bytes: &mut &'a [u8], count: usize) -> Option<&'a [u8]> {
    let (value, rest) = bytes.split_at_checked(count)?;
    *bytes = rest;
    Some(value)
}

impl Header {
    fn parse(bytes: &[u8]) -> Option<Self> {
        let size = (u32::from_be_bytes(bytes.get(..4)?.try_into().ok()?) >> 4) as usize;
        let mut rest = &bytes[7..header_size(bytes)?];
        if size == 0 || size > MAX_FILE {
            return None;
        }
        let content = (bytes[5] >> 1) & 63;
        let subtype = (u16::from(bytes[5] & 1) << 8) | u16::from(bytes[6]);
        let mut name = alloc::borrow::Cow::Borrowed("");
        let mut stamp = None;
        let mut mime = &[][..];
        let mut compression = 0;
        while let Some((&parameter, tail)) = rest.split_first() {
            rest = tail;
            let length = match parameter >> 6 {
                0 => 0,
                1 => 1,
                2 => 4,
                _ => {
                    let first = skip(&mut rest, 1)?[0];
                    if first & 0x80 != 0 {
                        usize::from(first & 0x7f) * 256 + usize::from(skip(&mut rest, 1)?[0])
                    } else {
                        usize::from(first)
                    }
                }
            };
            let value = skip(&mut rest, length)?;
            match parameter & 63 {
                5 => stamp = Stamp::mot(value),
                12 => {
                    let (charset, value) = value.split_first()?;
                    name = if charset >> 4 == 4 {
                        alloc::borrow::Cow::Owned(value.iter().copied().map(char::from).collect())
                    } else {
                        alloc::borrow::Cow::Borrowed(core::str::from_utf8(value).unwrap_or(""))
                    };
                }
                16 => mime = value,
                17 => compression = *value.first()?,
                _ => {}
            }
        }
        let base = name.rsplit('/').next().unwrap_or("");
        let (stem, suffix) = base
            .rsplit_once('.')
            .filter(|(stem, ext)| {
                !stem.is_empty()
                    && (1..=8).contains(&ext.len())
                    && ext.bytes().all(|b| b.is_ascii_alphanumeric())
            })
            .map_or((base, ""), |(stem, ext)| (stem, ext));
        let mut name = heapless::String::new();
        let safe_stem = clean::<72>(stem);
        let _ = name.push_str(if safe_stem.is_empty() {
            "object"
        } else {
            &safe_stem
        });
        if suffix.is_empty() {
            let _ = name.push_str(recognized_extension(mime, content, subtype));
        } else {
            let _ = write!(name, ".{suffix}");
        }
        Some(Self {
            size,
            name,
            stamp,
            compression,
        })
    }
}

fn crc32(bytes: &[u8]) -> u32 {
    const NIBBLE: [u32; 16] = [
        0, 0x1db71064, 0x3b6e20c8, 0x26d930ac, 0x76dc4190, 0x6b6b51f4, 0x4db26158, 0x5005713c,
        0xedb88320, 0xf00f9344, 0xd6d6a3e8, 0xcb61b38c, 0x9b64c2b0, 0x86d3d2d4, 0xa00ae278,
        0xbdbdf21c,
    ];
    !bytes.iter().fold(!0, |crc, byte| {
        let n = crc ^ u32::from(*byte);
        let n = (n >> 4) ^ NIBBLE[n as usize & 15];
        (n >> 4) ^ NIBBLE[n as usize & 15]
    })
}

fn gunzip(bytes: &[u8], limit: usize) -> Option<Vec<u8>> {
    if bytes.len() < 18 || bytes[..3] != [0x1f, 0x8b, 8] || bytes[3] & 0xe0 != 0 {
        return None;
    }
    let (data, footer) = bytes.split_at(bytes.len() - 8);
    let mut compressed = &data[10..];
    let flags = bytes[3];
    if flags & 4 != 0 {
        let size = usize::from(u16::from_le_bytes(
            skip(&mut compressed, 2)?.try_into().ok()?,
        ));
        skip(&mut compressed, size)?;
    }
    for flag in [8, 16] {
        if flags & flag != 0 {
            let len = compressed.iter().position(|&b| b == 0)?;
            skip(&mut compressed, len + 1)?;
        }
    }
    if flags & 2 != 0 {
        let expected = u16::from_le_bytes(compressed.get(..2)?.try_into().ok()?);
        if crc32(&data[..data.len() - compressed.len()]) as u16 != expected {
            return None;
        }
        skip(&mut compressed, 2)?;
    }
    let size = u32::from_le_bytes(footer[4..].try_into().ok()?) as usize;
    if size > limit {
        return None;
    }
    let decoded = miniz_oxide::inflate::decompress_to_vec_with_limit(compressed, size).ok()?;
    let expected = u32::from_le_bytes(footer[..4].try_into().ok()?);
    (size == decoded.len() && crc32(&decoded) == expected).then_some(decoded)
}

#[derive(Default)]
struct Object {
    header: Pieces,
    body: Pieces,
    metadata: Option<Header>,
}

type Key = (u8, u16);

pub(crate) struct Archive {
    pub ready: bool,
    pub capture_has_headroom: bool,
    allocate: Buffer,
    routes: Vec<(ApplicationInfo, PacketDemux)>,
    objects: heapless::Vec<(Key, Object), 4>,
    directories: heapless::Vec<(u8, u16, bool, Pieces), 4>,
    directory_ids: [Option<u16>; 16],
    catalog: Vec<(Key, Header)>,
    pending: heapless::Deque<Asset, 2>,
    seen: heapless::Deque<(u32, u64), 48>,
}

impl Archive {
    pub fn new(allocate: Buffer) -> Self {
        Self {
            ready: false,
            capture_has_headroom: false,
            allocate,
            routes: Vec::new(),
            objects: heapless::Vec::new(),
            directories: heapless::Vec::new(),
            directory_ids: [None; 16],
            catalog: Vec::new(),
            pending: heapless::Deque::new(),
            seen: heapless::Deque::new(),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.allocate);
    }

    pub fn take(&mut self) -> Option<Asset> {
        self.pending.pop_front()
    }

    pub fn set_ready(&mut self, ready: bool) {
        if self.ready && !ready {
            self.reset();
        }
        self.ready = ready;
    }

    fn offer(&mut self, source: Source<'_>, name: &str, stamp: Option<Stamp>, bytes: Vec<u8>) {
        let digest = (u64::from(crc32(name.as_bytes())) << 32) | u64::from(crc32(&bytes));
        let id = (
            source.id.unwrap_or(u32::MAX - u32::from(source.short_id)),
            digest,
        );
        if !self.pending.is_full() && !self.seen.iter().any(|entry| *entry == id) {
            let _ = self
                .pending
                .push_back(Asset::new(source, name, stamp, digest, bytes));
            if self.seen.is_full() {
                self.seen.pop_front();
            }
            let _ = self.seen.push_back(id);
        }
    }

    #[cfg(feature = "drm-journaline")]
    pub fn journaline(&mut self, source: Source<'_>, object: &NmlObject) {
        let mut text = format!("{}\n\n", object.title);
        match &object.body {
            NmlBody::TitleOnly => {}
            NmlBody::PlainText(content) => text.push_str(content),
            NmlBody::Menu(items) => {
                for item in items {
                    let _ = writeln!(text, "{:04X}  {}", item.link, item.text);
                }
            }
            NmlBody::List(items) => {
                for item in items {
                    let _ = write!(
                        text,
                        "{}{}",
                        if item.new_row { "\n" } else { "\t" },
                        item.text
                    );
                }
            }
        }
        if let Some(mut copy) = (self.allocate)(text.len()) {
            copy.extend_from_slice(text.as_bytes());
            self.offer(
                source,
                &format!("journaline-{:04x}.txt", object.object_id),
                None,
                copy,
            );
        }
    }

    pub fn data(&mut self, source: Source<'_>, app: &ApplicationInfo, bytes: &[u8]) {
        if app.stream_id > 3 || app.packet_id > 3 {
            return;
        }
        #[cfg(not(feature = "drm-journaline"))]
        if app.user_app_id() == Some(0x44a) {
            return;
        }
        let channel = (app.stream_id << 2) | app.packet_id;
        let route = self
            .routes
            .iter()
            .position(|(a, _)| (a.stream_id, a.packet_id) == (app.stream_id, app.packet_id));
        let index = match route {
            Some(i) if self.routes[i].0 == *app => i,
            old => {
                let Ok(demux) = PacketDemux::new(usize::from(app.packet_length) + 3) else {
                    return;
                };
                if let Some(i) = old {
                    self.catalog.retain(|(key, _)| key.0 != channel);
                    self.objects.retain(|(key, _)| key.0 != channel);
                    self.directories.retain(|d| d.0 != channel);
                    self.directory_ids[usize::from(channel)] = None;
                    self.routes[i] = (app.clone(), demux);
                    i
                } else if self.routes.len() < 16 {
                    self.routes.push((app.clone(), demux));
                    self.routes.len() - 1
                } else {
                    return;
                }
            }
        };
        for unit in self.routes[index].1.push_frame(bytes) {
            if unit.packet_id == app.packet_id
                && let Ok(group) = DataGroup::parse(&unit.data)
                && group.with_crc
            {
                #[cfg(feature = "drm-journaline")]
                if app.user_app_id() == Some(0x44a) {
                    if group.group_type == group_type::GENERAL_DATA
                        && group.segment.is_none()
                        && let Ok(object) = NmlObject::parse(
                            &group.data,
                            app.user_app_data().first().copied().unwrap_or(0).into(),
                        )
                    {
                        self.journaline(source, &object);
                    }
                    continue;
                }
                self.mot(source, channel, group);
            }
        }
    }

    fn mot(&mut self, source: Source<'_>, channel: u8, mut group: DataGroup) {
        use group_type::*;
        let (Some(id), Some(segment)) = (group.transport_id(), group.segment) else {
            return;
        };
        let Some(raw) = group.data.get(..2) else {
            return;
        };
        let raw = u16::from_be_bytes([raw[0], raw[1]]);
        if usize::from(raw & 0x1fff) != group.data.len() - 2 {
            return;
        }
        group.data.drain(..2);
        if matches!(group.group_type, MOT_DIRECTORY | MOT_DIRECTORY_COMPRESSED) {
            self.directory(
                source,
                channel,
                id,
                segment,
                group.group_type == MOT_DIRECTORY_COMPRESSED,
                group.data,
            );
            return;
        }
        if !matches!(group.group_type, MOT_HEADER | MOT_BODY) {
            return;
        }
        let key = (channel, id);
        let index = self
            .objects
            .iter()
            .position(|(k, _)| *k == key)
            .unwrap_or_else(|| {
                if self.objects.is_full() {
                    self.objects.remove(0);
                }
                let metadata = self
                    .catalog
                    .iter()
                    .find(|(k, _)| *k == key)
                    .map(|(_, h)| h.clone());
                let _ = self.objects.push((
                    key,
                    Object {
                        metadata,
                        ..Object::default()
                    },
                ));
                self.objects.len() - 1
            });
        let object = &mut self.objects[index].1;
        if group.group_type == MOT_HEADER {
            if object.header.add(segment, group.data, 8191).is_none() {
                object.header = Pieces::default();
                return;
            }
            if object.header.complete() {
                let header = core::mem::take(&mut object.header).join(local_buffer);
                let new = header.as_deref().and_then(Header::parse);
                if object.metadata.is_some() && object.metadata != new {
                    object.body = Pieces::default();
                }
                object.metadata = new;
            }
        } else {
            let bound = object.metadata.as_ref().map_or(MAX_FILE, |h| h.size);
            if object.body.add(segment, group.data, bound).is_none() {
                object.body = Pieces::default();
            }
        }
        self.finish(source, index);
    }

    fn finish(&mut self, source: Source<'_>, index: usize) {
        let Object {
            metadata: Some(header),
            body,
            ..
        } = &mut self.objects[index].1
        else {
            return;
        };
        if !body.complete() {
            return;
        }
        let body = core::mem::take(body);
        if body.bytes != header.size || self.pending.is_full() {
            return;
        }
        let header = header.clone();
        let body = body.join(if header.compression == 0 {
            self.allocate
        } else {
            local_buffer
        });
        let bytes = match (header.compression, body) {
            (0, body) => body,
            (1, Some(body)) => gunzip(&body, MAX_FILE).and_then(|raw| {
                let mut output = (self.allocate)(raw.len())?;
                output.extend_from_slice(&raw);
                Some(output)
            }),
            _ => None,
        };
        if let Some(bytes) = bytes {
            self.offer(source, &header.name, header.stamp, bytes);
        }
    }

    fn directory(
        &mut self,
        source: Source<'_>,
        channel: u8,
        id: u16,
        segment: SegmentField,
        compressed: bool,
        data: Vec<u8>,
    ) {
        if self.directory_ids[usize::from(channel)] == Some(id) {
            return;
        }
        let index = self
            .directories
            .iter()
            .position(|entry| entry.0 == channel && entry.2 == compressed)
            .unwrap_or_else(|| {
                if self.directories.is_full() {
                    self.directories.remove(0);
                }
                let _ = self
                    .directories
                    .push((channel, id, compressed, Pieces::default()));
                self.directories.len() - 1
            });
        let entry = &mut self.directories[index];
        if entry.1 != id {
            *entry = (channel, id, compressed, Pieces::default());
        }
        if entry.3.add(segment, data, MAX_DIRECTORY).is_none() {
            entry.3 = Pieces::default();
            return;
        }
        if !entry.3.complete() {
            return;
        }
        let bytes = core::mem::take(&mut entry.3).join(local_buffer);
        let Some(bytes) = bytes.and_then(|data| {
            if compressed {
                if data.len() < 9 || data[0] >> 6 != 2 || data[4] != 1 || data[5] >> 6 != 0 {
                    return None;
                }
                let size = u32::from_be_bytes(data[..4].try_into().ok()?) & 0x3fff_ffff;
                let original = u32::from_be_bytes(data[5..9].try_into().ok()?);
                if size as usize != data.len() {
                    return None;
                }
                return gunzip(&data[9..], MAX_DIRECTORY)
                    .filter(|raw| raw.len() == original as usize);
            }
            Some(data)
        }) else {
            return;
        };
        let Some(headers) = catalog(&bytes, channel) else {
            return;
        };
        self.directory_ids[usize::from(channel)] = Some(id);
        self.catalog.retain(|(key, _)| key.0 != channel);
        let free = 128usize.saturating_sub(self.catalog.len());
        self.catalog.extend(headers.into_iter().take(free));
        for index in 0..self.objects.len() {
            let (key, object) = &mut self.objects[index];
            if key.0 == channel
                && let Some((_, header)) = self.catalog.iter().find(|(k, _)| k == key)
            {
                if object.metadata.as_ref().is_some_and(|old| old != header) {
                    object.body = Pieces::default();
                }
                object.metadata = Some(header.clone());
                self.finish(source, index);
            }
        }
    }
}

fn catalog(bytes: &[u8], channel: u8) -> Option<Vec<(Key, Header)>> {
    let size = u32::from_be_bytes(bytes.get(..4)?.try_into().ok()?) as usize;
    if size != bytes.len() {
        return None;
    }
    let count = usize::from(u16::from_be_bytes(bytes.get(4..6)?.try_into().ok()?));
    let extension = usize::from(u16::from_be_bytes(bytes.get(11..13)?.try_into().ok()?));
    let mut rest = bytes.get(13 + extension..)?;
    let mut headers = Vec::new();
    for _ in 0..count {
        let id = u16::from_be_bytes(skip(&mut rest, 2)?.try_into().ok()?);
        let size = header_size(rest)?;
        let header = Header::parse(skip(&mut rest, size)?);
        if headers.len() < 128
            && let Some(header) = header
        {
            headers.push(((channel, id), header));
        }
    }
    rest.is_empty().then_some(headers)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;
    use decdrm_embedded_core::drm_data::{
        datagroup::UserAccess,
        packet::{PacketHeader, build_packet},
    };

    fn source() -> Source<'static> {
        Source {
            short_id: 1,
            id: Some(0x012345),
            label: Some("Radio / Test"),
            stamp: Stamp::from_sdc(&TimeAndDate::from_utc(2026, 11, 28, 19, 47)),
        }
    }

    fn header(content: u16, body_size: usize, name: &[u8], compression: bool) -> Vec<u8> {
        let mut parameters = vec![0xcc, (1 + name.len()) as u8, 0xf0];
        parameters.extend_from_slice(name);
        if compression {
            parameters.extend_from_slice(&[0x51, 1]);
        }
        let size = (7 + parameters.len()) as u64;
        let core = (body_size as u64) << 28 | size << 15 | u64::from(content);
        let mut data = core.to_be_bytes()[1..].to_vec();
        data.extend_from_slice(&parameters);
        data
    }

    fn group(kind: u8, id: u16, number: u16, last: bool, bytes: &[u8]) -> DataGroup {
        let mut data = (bytes.len() as u16).to_be_bytes().to_vec();
        data.extend_from_slice(bytes);
        let mut group = DataGroup::new(kind, data);
        group.segment = Some(SegmentField { number, last });
        group.user_access = Some(UserAccess {
            transport_id: Some(id),
            ..UserAccess::default()
        });
        group
    }

    fn gzip(data: &[u8]) -> Vec<u8> {
        let mut result = vec![0x1f, 0x8b, 8, 0, 0, 0, 0, 0, 0, 255];
        result.extend(miniz_oxide::deflate::compress_to_vec(data, 1));
        result.extend(crc32(data).to_le_bytes());
        result.extend((data.len() as u32).to_le_bytes());
        result
    }

    #[test]
    fn packet_mode_reassembles_a_slide_after_missing_or_reordered_segments() {
        let mut archive = Archive::new(local_buffer);
        let groups = [
            group(
                group_type::MOT_HEADER,
                2,
                0,
                true,
                &header(2 << 9 | 3, 8, b"../image", false),
            ),
            group(group_type::MOT_BODY, 2, 1, true, b"5678"),
            group(group_type::MOT_BODY, 2, 1, true, b"5678"),
            group(group_type::MOT_BODY, 2, 0, false, b"1234"),
        ];
        let app = ApplicationInfo {
            stream_id: 1,
            packet_id: 3,
            packet_mode: true,
            packet_length: 64,
            ..ApplicationInfo::default()
        };
        for (i, group) in groups.into_iter().enumerate() {
            let bytes = group.to_bytes();
            let frame = build_packet(
                PacketHeader {
                    first: true,
                    last: true,
                    packet_id: 3,
                    continuity: i as u8,
                    ..PacketHeader::default()
                },
                &bytes,
                67,
            )
            .unwrap();
            archive.data(source(), &app, &frame);
            if i < 3 {
                assert!(archive.take().is_none());
            }
        }
        let slide = archive.take().unwrap();
        assert_eq!(slide.station.as_str(), "Radio___Test_012345");
        assert_eq!(slide.date.as_str(), "2026-11-28");
        assert!(slide.filename.starts_with("1947Z_"));
        assert!(slide.filename.ends_with("_image.png"));
        assert_eq!(slide.data, b"12345678");

        archive.mot(
            source(),
            7,
            group(group_type::MOT_BODY, 2, 0, false, b"1234"),
        );
        archive.mot(
            source(),
            7,
            group(group_type::MOT_BODY, 2, 1, true, b"5678"),
        );
        assert!(archive.take().is_none());
    }

    #[test]
    fn website_files_use_compressed_directory_and_validate_gzip() {
        let mut archive = Archive::new(local_buffer);
        let body = b"<html>Test page</html>";
        let compressed = gzip(body);
        let header = header(1 << 9 | 1, compressed.len(), b"pages/#!/index.htm", true);
        let mut directory = vec![0; 13];
        directory[4..6].copy_from_slice(&1u16.to_be_bytes());
        directory.extend(13u16.to_be_bytes());
        directory.extend(header);
        let size = directory.len() as u32;
        directory[..4].copy_from_slice(&size.to_be_bytes());
        let payload = gzip(&directory);
        let mut envelope = ((payload.len() as u32 + 9) | 1 << 31)
            .to_be_bytes()
            .to_vec();
        envelope.push(1);
        envelope.extend(size.to_be_bytes());
        envelope.extend(payload);
        archive.mot(
            source(),
            2,
            group(group_type::MOT_BODY, 13, 0, true, &compressed),
        );
        archive.mot(
            source(),
            2,
            group(group_type::MOT_DIRECTORY_COMPRESSED, 9, 0, true, &envelope),
        );
        let file = archive.take().unwrap();
        assert!(file.filename.ends_with("_index.htm"));
        assert_eq!(file.data, body);

        let mut damaged = compressed;
        let footer = damaged.len() - 8;
        damaged[footer] ^= 1;
        assert!(gunzip(&damaged, MAX_FILE).is_none());
    }

    #[test]
    #[cfg(feature = "drm-journaline")]
    fn journaline_and_mot_use_distinct_chosen_timestamps() {
        let mut archive = Archive::new(local_buffer);
        let page = NmlObject::plain_text(7, "Headlines", "Local news");
        let mut source = source();
        source.stamp = None;
        archive.journaline(source, &page);
        let article = archive.take().unwrap();
        assert_eq!(article.date.as_str(), "undated");
        assert!(article.filename.ends_with("journaline-0007.txt"));
        assert_eq!(article.data, b"Headlines\n\nLocal news");
        let mjd = TimeAndDate::from_utc(2026, 12, 1, 12, 34).mjd;
        let short = 1 << 31 | mjd << 14 | 1 << 11 | 12 << 6 | 34;
        let timestamp = [short.to_be_bytes().as_slice(), &[42 << 2, 0]].concat();
        let timestamp = Stamp::mot(&timestamp).unwrap();
        let file = Asset::new(source, "scene.jpg", Some(timestamp), 5, vec![0]);
        assert_eq!(file.date.as_str(), "2026-12-01");
        assert!(file.filename.starts_with("123442Z_"));
    }
}
