//! dPMR traffic-channel signalling (ETSI TS 102 490 / TS 102 658).
//! Input is signed instantaneous deviation in Hz at 48 ksps.
use core::fmt::Write;

const SYMBOL_SAMPLES: u32 = 20;
const FRAME_SAMPLES: u32 = 192 * SYMBOL_SAMPLES;

const fn sync_signs(mut dibits: u64, symbols: usize) -> u32 {
    let mut signs = 0;
    let mut i = 0;
    while i < symbols {
        signs |= (((dibits >> 1) & 1) as u32) << i;
        dibits >>= 2;
        i += 1;
    }
    signs
}
const FS1: u32 = sync_signs(0x57ff5f75d577, 24);
const FS2: u32 = sync_signs(0x5ff77d, 12);

// Sign bits of the 64 channel codewords in ETSI TS 102 658 table 6.1.
const CHANNEL_SIGNS: [u16; 64] = [
    0x135, 0x145, 0x1a4, 0x1d4, 0x016, 0x066, 0x087, 0x0f7, 0x303, 0x373, 0x392, 0x3e2, 0x220,
    0x250, 0x2b1, 0x2c1, 0x529, 0x559, 0x5b8, 0x5c8, 0x40a, 0x47a, 0x49b, 0x4eb, 0x71f, 0x76f,
    0x78e, 0x7fe, 0x63c, 0x64c, 0x6ad, 0x6dd, 0x90d, 0x97d, 0x99c, 0x9ec, 0x82e, 0x85e, 0x8bf,
    0x8cf, 0xb3b, 0xb4b, 0xbaa, 0xbda, 0xa18, 0xa68, 0xa89, 0xaf9, 0xd11, 0xd61, 0xd80, 0xdf0,
    0xc32, 0xc42, 0xca3, 0xcd3, 0xf27, 0xf57, 0xfb6, 0xfc6, 0xe04, 0xe74, 0xe95, 0xee5,
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Block {
    Header,
    Control,
}

// Decode the systematic (12,8) code. Each column of ETSI table 7.1 is
// the syndrome of one flipped bit, ordered from the least significant bit.
fn hamming(word: u16) -> Option<u8> {
    const COLUMNS: [u8; 12] = [1, 2, 4, 8, 3, 6, 12, 11, 5, 10, 7, 14];
    let mut syndrome = 0;
    for (i, &column) in COLUMNS.iter().enumerate() {
        if word & (1 << i) != 0 {
            syndrome ^= column;
        }
    }
    let corrected = if syndrome == 0 {
        word
    } else {
        word ^ (1 << COLUMNS.iter().position(|&s| s == syndrome)?)
    };
    Some((corrected >> 4) as u8)
}

fn unpack(wire: u128, block: Block) -> Option<u128> {
    let (columns, width, polynomial, mut crc) = match block {
        Block::Control => (6, 7, 0x09, 0),
        Block::Header => (10, 8, 0x07, 0xff),
    };
    let mut words = [0u16; 10];
    let mut pn = 0x1ffu16;
    for bit in (0..columns * 12).rev() {
        let value = ((wire >> bit) as u16 ^ pn) & 1;
        pn = (pn >> 1) | (((pn ^ (pn >> 4)) & 1) << 8);
        let column = columns - 1 - bit % columns;
        words[column] = (words[column] << 1) | value;
    }
    let mut decoded = 0u128;
    for &word in &words[..columns] {
        let byte = hamming(word)?;
        decoded = (decoded << 8) | u128::from(byte);
        for bit in (0..8).rev() {
            let feedback = ((crc >> (width - 1)) ^ (byte >> bit)) & 1;
            crc <<= 1;
            if feedback != 0 {
                crc ^= polynomial;
            }
        }
    }
    (crc & (0xff >> (8 - width)) == 0).then_some(decoded >> width)
}

#[derive(Clone, Copy)]
struct Field {
    block: Block,
    bits: u128,
    channel: Option<u16>,
}

#[derive(Default)]
struct Lane {
    signs: u32,
    history: [i16; 24],
    cursor: usize,
    filled: u8,
    center: i32,
    boundary: i32,
    invert: bool,
    block: Option<Block>,
    skip: u16,
    count: usize,
    repeat: bool,
    wire: u128,
    channel: Option<u16>,
}

impl Lane {
    fn dibit(&self, sample: i16) -> u8 {
        let level = i32::from(sample) - self.center;
        (u8::from((level < 0) ^ self.invert) << 1) | u8::from(level.abs() > self.boundary)
    }

    fn symbol(&mut self, sample: i16, dc: i32) -> Option<Field> {
        self.signs = (self.signs << 1) | u32::from(i32::from(sample) < dc);
        self.history[self.cursor] = sample;
        self.cursor = (self.cursor + 1) % 24;
        self.filled = (self.filled + 1).min(24);
        if self.skip != 0 {
            self.skip -= 1;
            if self.skip == 0 {
                let mut cc = 0;
                for i in 12..24 {
                    let dibit = self.dibit(self.history[(self.cursor + i) % 24]);
                    if dibit & 1 == 0 {
                        return None;
                    }
                    cc = (cc << 1) | u16::from(dibit >> 1);
                }
                self.channel = Some(cc);
            }
            return None;
        }
        if let Some(block) = self.block {
            self.wire = (self.wire << 2) | u128::from(self.dibit(sample));
            self.count += 1;
            let symbols = if block == Block::Header { 60 } else { 36 };
            if self.count < symbols {
                return None;
            }
            let mut bits = unpack(self.wire, block);
            // FS4 is the polarity complement of FS1. CRC disambiguates
            // packet headers from receiver discriminator inversion.
            if bits.is_none() && block == Block::Header {
                bits = unpack(self.wire ^ (u128::MAX / 3 * 2), block);
                if bits.is_some() {
                    self.invert = !self.invert;
                    self.channel = self.channel.map(|cc| cc ^ 0xfff);
                }
            }
            let field = bits
                .filter(|b| block == Block::Header || (((b >> 39) & 1) != 0) == self.repeat)
                .map(|bits| Field {
                    block,
                    bits,
                    channel: self.channel,
                });
            self.count = 0;
            self.wire = 0;
            if !self.repeat && (field.is_some() || block == Block::Header) {
                self.repeat = true;
                self.skip = if block == Block::Header { 12 } else { 156 };
                self.channel = None;
            } else {
                self.block = None;
            }
            return field;
        }
        let header = self.signs & 0xffffff;
        let sync = self.signs & 0xfff;
        let (block, symbols, inverted) =
            if self.filled == 24 && (header == FS1 || header == (!FS1 & 0xffffff)) {
                (Block::Header, 24, header != FS1)
            } else if self.filled >= 12 && (sync == FS2 || sync == (!FS2 & 0xfff)) {
                (Block::Control, 12, sync != FS2)
            } else {
                return None;
            };

        // Sync uses the outer tones only. Estimate the two centroids and
        // reject random sign matches with inner tones or inadequate deviation.
        let mut sums = [0i32; 2];
        let mut counts = [0i32; 2];
        for i in 24 - symbols..24 {
            let s = i32::from(self.history[(self.cursor + i) % 24]);
            let idx = usize::from(s < dc);
            sums[idx] += s;
            counts[idx] += 1;
        }
        // The slow DC estimate may have moved during acquisition.
        if counts.contains(&0) {
            return None;
        }
        let high = sums[0] / counts[0];
        let low = sums[1] / counts[1];
        let span = high - low;
        if !(900..=3600).contains(&span) {
            return None;
        }
        let center = (high + low) / 2;
        let boundary = span / 3;
        for i in 24 - symbols..24 {
            if (i32::from(self.history[(self.cursor + i) % 24]) - center).abs() < boundary {
                return None;
            }
        }
        self.center = center;
        self.boundary = boundary;
        self.invert = inverted;
        self.block = Some(block);
        self.count = 0;
        self.wire = 0;
        self.channel = None;
        self.repeat = false;
        None
    }
}

#[derive(Default)]
pub struct Decoder {
    lanes: [Lane; 4],
    lane: usize,
    tick: u32,
    sum: i32,
    previous_sum: i32,
    samples: u8,
    dc: i32,
    last: Option<u32>,
    upper: Option<(u8, u32, u32)>,
    source: Option<u32>,
    target: Option<u32>,
    channel: Option<u16>,
    mode: u8,
    blocks: u32,
    header_type: Option<u8>,
    frame: u8,
}

impl Decoder {
    pub fn push(&mut self, hz: i16) {
        self.tick = self.tick.wrapping_add(1);
        self.sum += i32::from(hz);
        self.samples += 1;
        if self.samples < 5 {
            return;
        }
        self.samples = 0;
        let smoothed = (self.sum + self.previous_sum) / 10;
        self.previous_sum = core::mem::take(&mut self.sum);
        self.dc += smoothed - (self.dc >> 8);
        let field = self.lanes[self.lane].symbol(smoothed as i16, self.dc >> 8);
        self.lane = (self.lane + 1) % 4;
        let Some(field) = field else {
            return;
        };
        let age = self.last.map(|t| self.tick.wrapping_sub(t));
        if age.is_some_and(|age| age < SYMBOL_SAMPLES) {
            return;
        }
        if age.is_none_or(|age| age > FRAME_SAMPLES * 2 + SYMBOL_SAMPLES) {
            self.source = None;
            self.target = None;
            self.channel = None;
            self.upper = None;
        }
        self.last = Some(self.tick);
        self.blocks = self.blocks.saturating_add(1);
        if let Some(signs) = field.channel {
            self.channel = CHANNEL_SIGNS
                .iter()
                .position(|&s| s == signs)
                .map(|n| n as u16);
        }
        let b = field.bits;
        match field.block {
            Block::Header => {
                let kind = (b >> 68) as u8;
                self.header_type = Some(kind);
                self.upper = None;
                if kind > 1 {
                    // Other message types can repurpose the two ID fields.
                    self.source = None;
                    self.target = None;
                    return;
                }
                self.source = Some(((b >> 20) & 0xffffff) as u32);
                self.target = Some(((b >> 44) & 0xffffff) as u32);
                self.mode = ((b >> 17) & 7) as u8;
            }
            Block::Control => {
                let frame = (b >> 39) as u8;
                self.frame = frame + 1;
                self.header_type = None;
                let id = ((b >> 27) & 0xfff) as u32;
                self.mode = ((b >> 24) & 7) as u8;
                if frame & 1 == 0 {
                    self.upper = Some((frame, id, self.tick));
                } else if let Some((first, high, at)) = self.upper.take()
                    && frame == first + 1
                    && self.tick.wrapping_sub(at).abs_diff(FRAME_SAMPLES) < SYMBOL_SAMPLES
                {
                    let address = Some(high << 12 | id);
                    if frame == 1 {
                        self.target = address;
                    } else {
                        self.source = address;
                    }
                }
            }
        }
    }

    pub fn report(&self) -> heapless::String<96> {
        let mut text = heapless::String::new();
        let lock = self
            .last
            .is_some_and(|t| self.tick.wrapping_sub(t) < 24_000);
        let state = if lock { "LOCK" } else { "SEARCH" };
        let _ = write!(text, "{state}  {}", self.blocks);
        if self.last.is_some() {
            if let Some(kind) = self.header_type {
                let _ = write!(text, " H{kind:X}");
                if kind > 1 {
                    let _ = text.push_str("\nSIGNALLING");
                    return text;
                }
            } else {
                let _ = write!(text, " F{}", self.frame);
            }
            let _ = write!(
                text,
                "\nSRC {}\nDST {}\n{}",
                address(self.source),
                address(self.target),
                [
                    "VOICE",
                    "VOICE+DATA",
                    "DATA 1",
                    "DATA 2",
                    "PACKET",
                    "VOICE+APP",
                    "SERVICE",
                    "RESERVED"
                ][usize::from(self.mode)]
            );
            if let Some(channel) = self.channel {
                let _ = write!(text, " CC {channel}");
            }
        }
        text
    }
}

fn address(raw: Option<u32>) -> heapless::String<10> {
    let mut text = heapless::String::new();
    let Some(mut id) = raw else {
        let _ = text.push('-');
        return text;
    };
    // ETSI Annex A B2 addressing uses base 10 for three digits and
    // base 11 for the last four (10 is a talkgroup wildcard).
    if id >= 14_641_000 {
        let _ = write!(text, "0x{id:06X}");
    } else {
        for divisor in [1464100, 146410, 14641, 1331, 121, 11, 1] {
            let digit = (id / divisor) as u8;
            id %= divisor;
            let _ = text.push(if digit == 10 {
                '*'
            } else {
                char::from(b'0' + digit)
            });
        }
    }
    text
}
