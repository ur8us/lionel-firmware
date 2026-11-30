//! Streaming 57 kHz RDS receiver for a 160 ksample/s FM multiplex.
//! Parallel timing hypotheses recover biphase symbols without a stereo pilot.
//! Block syndromes provide framing and reject corrupted groups.
pub const PAGE_COUNT: u8 = 6;
pub const STATS_PAGE: u8 = 5;
pub const AF_PAGE: u8 = 2;
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Quality {
    pub age_ms: u32,
    pub groups_per_second_tenths: u16,
}

pub const AF_CAPACITY: u8 = 25;
const RATE: u32 = 160_000;
const TIMING_RATE: u32 = 40_000;
const CHIP_RATE: u32 = 2_375;
const HYPOTHESES: usize = 16;
const OFFSET: [u16; 5] = [0x0fc, 0x198, 0x168, 0x350, 0x1b4];
fn sin(phase: u32) -> f32 {
    f32::from(crate::dsp_tables::SINE[(phase >> 22) as usize]) / 32768.0
}
fn syndrome(mut value: u32) -> u16 {
    for bit in (10..26).rev() {
        if value & (1 << bit) != 0 {
            value ^= 0x5b9 << (bit - 10);
        }
    }
    (value & 0x3ff) as u16
}
#[derive(Clone, Copy, Default)]
struct Framer {
    shift: u32,
    remaining: u8,
    block: u8,
    words: [u16; 4],
}
impl Framer {
    fn push(&mut self, value: bool) -> Option<[u16; 4]> {
        self.shift = ((self.shift << 1) | u32::from(value)) & 0x03ff_ffff;
        if self.block == 0 {
            if self.remaining != 0 {
                self.remaining -= 1;
                if self.remaining != 0 {
                    return None;
                }
            }
            if syndrome(self.shift) == OFFSET[0] {
                self.words[0] = (self.shift >> 10) as u16;
                self.block = 1;
                self.remaining = 26;
            }
            return None;
        }
        self.remaining -= 1;
        if self.remaining != 0 {
            return None;
        }
        let check = syndrome(self.shift);
        let valid = match self.block {
            1 => check == OFFSET[1],
            2 => check == OFFSET[2] || check == OFFSET[3],
            3 => check == OFFSET[4],
            _ => false,
        };
        if !valid {
            self.block = 0;
            return None;
        }
        self.words[usize::from(self.block)] = (self.shift >> 10) as u16;
        self.block += 1;
        if self.block == 4 {
            self.block = 0;
            // After a valid group, the next A block is 26 bits away. A
            // sliding search here could mistake part of that block for A.
            self.remaining = 26;
            return Some(self.words);
        }
        self.remaining = 26;
        None
    }
}
#[derive(Clone, Copy, Default)]
struct Timing {
    clock: u32,
    i: f32,
    q: f32,
    last_chip: (f32, f32),
    have_chip: bool,
    parity: usize,
    symbols: [Option<(f32, f32)>; 2],
    framing: [Framer; 2],
}

impl Timing {
    fn process(&mut self, i: f32, q: f32) -> Option<[u16; 4]> {
        self.i += i;
        self.q += q;
        self.clock += CHIP_RATE;
        if self.clock < TIMING_RATE {
            return None;
        }
        self.clock -= TIMING_RATE;
        let chip = (core::mem::take(&mut self.i), core::mem::take(&mut self.q));
        let previous = core::mem::replace(&mut self.last_chip, chip);
        if !self.have_chip {
            self.have_chip = true;
            return None;
        }
        // Arrival can start on either half of a biphase symbol. Keep both
        // pairings until a complete group validates its block checkwords.
        let parity = self.parity;
        self.parity ^= 1;
        let symbol = (previous.0 - chip.0, previous.1 - chip.1);
        let old = self.symbols[parity].replace(symbol)?;
        let bit = (symbol.0 * old.0 + symbol.1 * old.1) < 0.0;
        self.framing[parity].push(bit)
    }
}

/// Common RDS fields. Arrays may contain spaces until their segments arrive.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Data {
    pub pi: u16,
    pub pty: u8,
    pub tp: bool,
    pub ta: bool,
    pub music: bool,
    pub ps: [u8; 8],
    pub radiotext: [u8; 64],
    pub alternative_frequencies: [u8; 25],
    pub af_len: u8,
    advertised_af_count: Option<u8>,
    last_af_codes: Option<[u8; 2]>,
    af_next_is_lf_mf: bool,
    pub groups: u32,
    pub group_counts: [u32; 32],
    pub last_group: u8,
    pub last_version_b: bool,
    pub last_words: [u16; 4],
    pub clock_mjd: Option<u32>,
    pub clock_hour: u8,
    pub clock_minute: u8,
    pub clock_offset_half_hours: i8,
    text_ab: Option<(bool, bool)>,
    text_mask: u16,
    saved_text: [u8; 64],
    saved_text_len: u8,
}
impl Default for Data {
    fn default() -> Self {
        Self {
            pi: 0,
            pty: 0,
            tp: false,
            ta: false,
            music: false,
            ps: [b' '; 8],
            radiotext: [b' '; 64],
            alternative_frequencies: [0; 25],
            af_len: 0,
            advertised_af_count: None,
            last_af_codes: None,
            af_next_is_lf_mf: false,
            groups: 0,
            group_counts: [0; 32],
            last_group: 0,
            last_version_b: false,
            last_words: [0; 4],
            clock_mjd: None,
            clock_hour: 0,
            clock_minute: 0,
            clock_offset_half_hours: 0,
            text_ab: None,
            text_mask: 0,
            saved_text: [b' '; 64],
            saved_text_len: 0,
        }
    }
}
impl Data {
    pub fn group(&mut self, w: [u16; 4]) {
        let [a, b, c, d] = w;
        let kind = (b >> 12) as u8;
        let version_b = b & 0x0800 != 0;
        if self.groups > 0 && self.pi != a {
            *self = Self::default();
        }
        self.pi = a;
        self.pty = ((b >> 5) & 31) as u8;
        self.tp = b & 0x0400 != 0;
        self.groups = self.groups.saturating_add(1);
        let count = &mut self.group_counts[usize::from(kind) * 2 + usize::from(version_b)];
        *count = count.saturating_add(1);
        self.last_group = kind;
        self.last_version_b = version_b;
        self.last_words = w;
        match (kind, version_b) {
            (0, _) => {
                self.ta = b & 0x10 != 0;
                self.music = b & 8 != 0;
                let idx = usize::from(b & 3) * 2;
                self.ps[idx] = (d >> 8) as u8;
                self.ps[idx + 1] = d as u8;
                if !version_b {
                    let codes = c.to_be_bytes();
                    self.last_af_codes = Some(codes);
                    for code in codes {
                        if core::mem::take(&mut self.af_next_is_lf_mf) {
                            continue;
                        }
                        if (224..=249).contains(&code) {
                            self.advertised_af_count = Some(code - 224);
                        }
                        self.af_next_is_lf_mf = code == 250;
                        if (1..=204).contains(&code)
                            && !self.alternative_frequencies[..usize::from(self.af_len)]
                                .contains(&code)
                            && usize::from(self.af_len) < 25
                        {
                            self.alternative_frequencies[usize::from(self.af_len)] = code;
                            self.af_len += 1;
                        }
                    }
                }
            }
            (2, version_b) => {
                let ab = (b & 0x10 != 0, version_b);
                if self.text_ab != Some(ab) {
                    self.radiotext = [b' '; 64];
                    self.text_mask = 0;
                    self.text_ab = Some(ab);
                }
                let segment = b & 15;
                let idx = usize::from(segment) * if version_b { 2 } else { 4 };
                if !version_b {
                    self.radiotext[idx..idx + 2].copy_from_slice(&c.to_be_bytes());
                }
                let last = idx + if version_b { 0 } else { 2 };
                self.radiotext[last..last + 2].copy_from_slice(&d.to_be_bytes());
                self.text_mask |= 1 << segment;
                let prefix = self.text_prefix();
                let end = prefix.iter().position(|&byte| byte == 0x0d);
                let text = &prefix[..end.unwrap_or(prefix.len())];
                let complete = prefix.len() == if version_b { 32 } else { 64 } || end.is_some();
                if complete && text.iter().any(|&byte| byte > b' ') {
                    let len = text.len() as u8;
                    self.saved_text = self.radiotext;
                    self.saved_text_len = len;
                }
            }
            (4, false) => {
                let mjd = (u32::from(b & 3) << 15) | u32::from(c >> 1);
                let hour = (((c & 1) << 4) | (d >> 12)) as u8;
                let minute = ((d >> 6) & 63) as u8;
                if hour < 24 && minute < 60 {
                    self.clock_mjd = Some(mjd);
                    self.clock_hour = hour;
                    self.clock_minute = minute;
                    self.clock_offset_half_hours = if d & 0x20 != 0 {
                        -((d & 31) as i8)
                    } else {
                        (d & 31) as i8
                    };
                }
            }
            _ => {}
        }
    }

    fn text_width(&self) -> usize {
        if self.text_ab.is_some_and(|(_, version_b)| version_b) { 2 } else { 4 }
    }

    fn text_prefix(&self) -> &[u8] {
        &self.radiotext[..self.text_mask.trailing_ones() as usize * self.text_width()]
    }

    pub fn radio_text(&self) -> &[u8] {
        let available = if self.saved_text_len != 0 {
            &self.saved_text[..usize::from(self.saved_text_len)]
        } else {
            // When segment zero was missed, show the first received run
            // while the rest of the message is still being assembled.
            let width = self.text_width();
            let first = (0..16).find(|&segment| {
                self.text_mask & (1 << segment) != 0
                    && self.radiotext[segment * width..(segment + 1) * width]
                        .iter().take_while(|&&byte| byte != 0x0d).any(|&byte| byte > b' ')
            });
            let Some(first) = first else { return &[]; };
            let count = (self.text_mask >> first).trailing_ones() as usize;
            &self.radiotext[first * width..(first + count) * width]
        };
        &available[..available.iter().position(|&b| b == 0x0d).unwrap_or(available.len())]
    }

    pub fn alternate_frequencies(&self) -> AfList {
        AfList {
            codes: self.alternative_frequencies,
            collected: self.af_len,
            advertised: self.advertised_af_count,
            last_codes: self.last_af_codes,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct AfList {
    codes: [u8; 25],
    pub collected: u8,
    pub advertised: Option<u8>,
    pub last_codes: Option<[u8; 2]>,
}

impl AfList {
    pub fn frequency(&self, slot: u8) -> Option<u32> {
        (slot < self.collected)
            .then(|| 87_500_000 + u32::from(self.codes[usize::from(slot)]) * 100_000)
    }
}

// IEC 62106-4:2018, table 4. PS and ordinary RadioText use these bytes.
pub fn decode_character(code: u8) -> char {
    const HIGH: [[char; 16]; 8] = [
        ['á', 'à', 'é', 'è', 'í', 'ì', 'ó', 'ò', 'ú', 'ù', 'Ñ', 'Ç', 'Ş', 'ß', '¡', 'Ĳ'],
        ['â', 'ä', 'ê', 'ë', 'î', 'ï', 'ô', 'ö', 'û', 'ü', 'ñ', 'ç', 'ş', 'ğ', 'ı', 'ĳ'],
        ['ª', 'α', '©', '‰', 'Ğ', 'ě', 'ň', 'ő', 'π', '€', '£', '$', '←', '↑', '→', '↓'],
        ['º', '¹', '²', '³', '±', 'İ', 'ń', 'ű', 'µ', '¿', '÷', '°', '¼', '½', '¾', '§'],
        ['Á', 'À', 'É', 'È', 'Í', 'Ì', 'Ó', 'Ò', 'Ú', 'Ù', 'Ř', 'Č', 'Š', 'Ž', 'Đ', 'Ŀ'],
        ['Â', 'Ä', 'Ê', 'Ë', 'Î', 'Ï', 'Ô', 'Ö', 'Û', 'Ü', 'ř', 'č', 'š', 'ž', 'đ', 'ŀ'],
        ['Ã', 'Å', 'Æ', 'Œ', 'ŷ', 'Ý', 'Õ', 'Ø', 'Þ', 'Ŋ', 'Ŕ', 'Ć', 'Ś', 'Ź', 'Ŧ', 'ð'],
        ['ã', 'å', 'æ', 'œ', 'ŵ', 'ý', 'õ', 'ø', 'þ', 'ŋ', 'ŕ', 'ć', 'ś', 'ź', 'ŧ', ' '],
    ];
    match code {
        0x0a => '\n',
        0x00..=0x1f => ' ',
        0x24 => '¤',
        0x5e => '―',
        0x60 => '║',
        0x7e => '¯',
        0x7f => ' ',
        0x20..=0x7d => char::from(code),
        _ => HIGH[usize::from((code - 0x80) / 16)][usize::from(code % 16)],
    }
}

const PTY_EU: [&str; 32] = [
    "None", "News", "Current Affairs", "Information", "Sport", "Education", "Drama",
    "Culture", "Science", "Varied", "Pop Music", "Rock Music", "Easy Listening",
    "Light Classical", "Serious Classical", "Other Music", "Weather", "Finance",
    "Children's Programmes", "Social Affairs", "Religion", "Phone In", "Travel",
    "Leisure", "Jazz", "Country", "National Music", "Oldies", "Folk", "Documentary",
    "Alarm Test", "Alarm",
];

// North American RBDS, IEC 62106-9.
const PTY_US: [&str; 32] = [
    "None", "News", "Information", "Sports", "Talk", "Rock", "Classic Rock", "Adult Hits",
    "Soft Rock", "Top 40", "Country", "Oldies", "Soft", "Nostalgia", "Jazz", "Classical",
    "R&B", "Soft R&B", "Foreign Language", "Religious Music", "Religious Talk",
    "Personality", "Public", "College", "Spanish Talk", "Spanish Music", "Hip-Hop",
    "Unassigned", "Unassigned", "Weather", "Emergency Test", "Emergency",
];

pub fn format_page(data: &Data, page: u8) -> heapless::String<208> {
    use core::fmt::Write;
    let mut out = heapless::String::new();
    if data.groups == 0 {
        let _ = out.push_str("SEARCHING RDS");
        return out;
    }
    match page % PAGE_COUNT {
        0 => {
            let pty = usize::from(data.pty & 31);
            let _ = write!(out, "PI {:04X} PTY {}", data.pi, pty);
            let _ = out.push_str("\nPS ");
            for &byte in &data.ps {
                let _ = out.push(if byte == 0x0a { ' ' } else { decode_character(byte) });
            }
            let _ = write!(out, "\nEU {}\nUS {}\nGROUPS {}", PTY_EU[pty], PTY_US[pty], data.groups);
        }
        1 => {
            let _ = out.push_str("RADIOTEXT\n");
            let text = data.radio_text();
            if text.iter().all(|&byte| byte <= b' ') {
                let status = if data.group_counts[4] != 0 || data.group_counts[5] != 0 {
                    "BLANK TEXT RECEIVED"
                } else {
                    "WAITING FOR TEXT"
                };
                let _ = out.push_str(status);
            } else {
                for &byte in text {
                    let _ = out.push(decode_character(byte));
                }
            }
            out.truncate(out.trim_end().len());
        }
        AF_PAGE => {
            for slot in 0..data.af_len {
                let tenths = 875 + u16::from(data.alternative_frequencies[usize::from(slot)]);
                let _ = write!(out, "{}.{} ", tenths / 10, tenths % 10);
            }
        }
        3 => {
            let _ = write!(
                out,
                "TP {} TA {} MUSIC {}\n",
                u8::from(data.tp),
                u8::from(data.ta),
                u8::from(data.music)
            );
            if let Some(mjd) = data.clock_mjd {
                let _ = write!(
                    out,
                    "UTC {:02}:{:02} MJD {}\nOFFSET {} x 30 MIN",
                    data.clock_hour, data.clock_minute, mjd, data.clock_offset_half_hours
                );
            } else {
                let _ = out.push_str("CLOCK NOT RECEIVED");
            }
        }
        STATS_PAGE => {
            let [g0a, g0b, g1a, g1b, g2a, g2b, _, _, g4a, ..] = data.group_counts;
            let _ = write!(out, "0A {g0a}  0B {g0b}\n2A {g2a}  2B {g2b}\n1A {g1a}  1B {g1b}\n4A {g4a}  OTHER {}",
                data.groups.saturating_sub([g0a, g0b, g1a, g1b, g2a, g2b, g4a].into_iter().fold(0, u32::saturating_add)));
        }
        _ => {
            let [a, b, c, d] = data.last_words;
            let _ = write!(
                out,
                "GROUP {}{}\n{:04X} {:04X}\n{:04X} {:04X}",
                data.last_group,
                if data.last_version_b { 'B' } else { 'A' },
                a,
                b,
                c,
                d
            );
        }
    }
    out
}

pub struct Decoder {
    phase: u32,
    baseband: (f32, f32),
    remainder: (f32, f32),
    tail: (f32, f32),
    integrated: u32,
    timings: [Timing; HYPOTHESES],
    input_rate: u32,
    decimation: u32,
    phase_step: u32,
    since_group: u32,
    pub data: Data,
}
impl Default for Decoder {
    fn default() -> Self {
        Self::at_rate(RATE)
    }
}

impl Decoder {
    /// Decode either the reference 160 ksps MPX or the live 240 ksps discriminator.
    pub fn at_rate(rate: u32) -> Self {
        assert!(matches!(rate, 160_000 | 240_000));
        let mut timings = [Timing::default(); HYPOTHESES];
        for (i, t) in timings.iter_mut().enumerate() {
            t.clock = (i as u32 * TIMING_RATE) / (HYPOTHESES as u32);
        }
        Self {
            phase: 0,
            baseband: (0.0, 0.0),
            remainder: (0.0, 0.0),
            tail: (0.0, 0.0),
            integrated: 0,
            timings,
            input_rate: rate,
            decimation: rate / TIMING_RATE,
            phase_step: ((57_000u64 << 32) / u64::from(rate)) as u32,
            since_group: rate,
            data: Data::default(),
        }
    }

    pub fn reset_stream(&mut self) {
        let data = core::mem::take(&mut self.data);
        let since_group = self.since_group;
        *self = Self::at_rate(self.input_rate);
        self.data = data;
        self.since_group = since_group;
    }

    pub fn age_ms(&self) -> u32 {
        self.since_group / (self.input_rate / 1000)
    }

    pub fn push(&mut self, sample: i16) -> bool {
        let v = f32::from(sample) / 32768.;
        let i = v * sin(self.phase.wrapping_add(1 << 30));
        let q = v * sin(self.phase);
        self.phase = self.phase.wrapping_add(self.phase_step);
        self.since_group = self.since_group.saturating_add(1);
        // Two cascaded boxcars reject aliases before dropping to 40 ksps.
        let rise = (self.integrated + 1) as f32;
        let fall = (self.decimation - 1 - self.integrated) as f32;
        self.baseband.0 += i * rise;
        self.baseband.1 += q * rise;
        self.remainder.0 += i * fall;
        self.remainder.1 += q * fall;
        self.integrated += 1;
        if self.integrated < self.decimation {
            return false;
        }
        self.integrated = 0;
        let baseband = core::mem::take(&mut self.baseband);
        let tail = core::mem::replace(&mut self.tail, core::mem::take(&mut self.remainder));
        let (i, q) = (baseband.0 + tail.0, baseband.1 + tail.1);
        let mut decoded = None;
        for timing in &mut self.timings {
            decoded = timing.process(i, q).or(decoded);
        }
        // All four checkwords qualify a candidate. Adjacent timing phases
        // can report that same group within a chip, so suppress duplicates
        // briefly while still accepting later groups from any phase.
        if let Some(group) = decoded && self.since_group >= self.input_rate / 250 {
            self.since_group = 0;
            self.data.group(group);
            true
        } else {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn word(data: u16, off: u16) -> u32 {
        let p = u32::from(data) << 10;
        p | u32::from(syndrome(p) ^ off)
    }
    #[test]
    fn crc_rejects_corruption() {
        let w = word(0x1234, OFFSET[0]);
        assert_eq!(syndrome(w), OFFSET[0]);
        assert_ne!(syndrome(w ^ (1 << 7)), OFFSET[0]);
    }
    #[test]
    fn extracts_station_name_and_radio_text() {
        let mut d = Data::default();
        for n in 0..4 {
            let p = b"TEST FM ";
            d.group([
                0x1234,
                n as u16,
                0,
                u16::from_be_bytes([p[n * 2], p[n * 2 + 1]]),
            ]);
        }
        assert_eq!(&d.ps, b"TEST FM ");
        d.group([
            0x1234,
            0x2000,
            u16::from_be_bytes(*b"HE"),
            u16::from_be_bytes(*b"LO"),
        ]);
        assert_eq!(&d.radiotext[..4], b"HELO");
    }

    #[test]
    fn radio_text_shows_a_received_fragment_even_if_segment_zero_is_missing() {
        let mut data = Data::default();
        data.group([0x9357, 0x2002, u16::from_be_bytes(*b"HI"), u16::from_be_bytes(*b"T ")]);
        assert_eq!(data.radio_text(), b"HIT ");
        assert_eq!(format_page(&data, 1), "RADIOTEXT\nHIT");
    }

    #[test]
    fn radio_text_stays_visible_while_the_next_message_assembles() {
        let mut data = Data::default();
        let push = |data: &mut Data, header, text: &[u8; 4]| {
            data.group([0x9357, header, u16::from_be_bytes([text[0], text[1]]),
                u16::from_be_bytes([text[2], text[3]])]);
        };
        push(&mut data, 0x2000, b"TEST");
        push(&mut data, 0x2001, b" FM\r");
        assert_eq!(data.radio_text(), b"TEST FM");
        push(&mut data, 0x2011, b"TXT\r");
        assert_eq!(data.radio_text(), b"TEST FM");
        push(&mut data, 0x2010, b"NEW ");
        assert_eq!(data.radio_text(), b"NEW TXT");
        assert_eq!(data.group_counts[4], 4);
        push(&mut data, 0x2000, b" \r  ");
        assert_eq!(data.radio_text(), b"NEW TXT");
    }

    #[test]
    fn rds_blank_text_is_distinct_from_missing_groups() {
        let mut data = Data::default();
        data.group([0x9357, 0, 0, 0]);
        assert!(format_page(&data, 1).contains("WAITING FOR TEXT"));
        data.group([0x9357, 0x2000, u16::from_be_bytes(*b"  "), u16::from_be_bytes(*b"\r ")]);
        assert!(format_page(&data, 1).contains("BLANK TEXT RECEIVED"));
    }

    #[test]
    fn traffic_and_clock_groups_render_on_their_page() {
        let mut data = Data::default();
        data.group([0x9201, 0x0418, 0, u16::from_be_bytes(*b"PR")]);
        let mjd = 61_373u16;
        let hour = 13;
        let minute = 42;
        data.group([
            0x9201,
            0x4400 | (mjd >> 15),
            (mjd << 1) | (hour >> 4),
            ((hour & 15) << 12) | (minute << 6) | 2,
        ]);
        let page = format_page(&data, 3);
        assert!(page.contains("TP 1 TA 1 MUSIC 1"));
        assert!(page.contains("UTC 13:42 MJD 61373"));
        assert!(page.contains("OFFSET 2 x 30 MIN"));
    }
    #[test]
    fn alternative_frequencies_preserve_packet_count_and_all_25_entries() {
        let mut data = Data::default();
        data.group([0x9201, 0, u16::from_be_bytes([249, 1]), 0]);
        for code in (2..=25).step_by(2) {
            data.group([0x9201, 0, u16::from_be_bytes([code, code + 1]), 0]);
        }
        data.group([0x9201, 0, u16::from_be_bytes([250, 26]), 0]);
        let af = data.alternate_frequencies();
        assert_eq!(af.advertised, Some(25));
        assert_eq!(af.last_codes, Some([250, 26]));
        assert_eq!(af.collected, 25);
        assert_eq!(af.frequency(0), Some(87_600_000));
        assert_eq!(af.frequency(24), Some(90_000_000));
        assert_eq!(af.frequency(25), None);
    }

    #[test]
    fn rds_text_retains_european_accents_and_uses_both_pty_tables() {
        let mut data = Data::default();
        data.group([0x9201, 9 << 5, 0, u16::from_be_bytes(*b"\xcb\xdc")]);
        for (index, chunk) in b"SIMFONI\xcbNI ORKESTER\r\x82 ".chunks_exact(4).enumerate() {
            data.group([0x9201, 0x2000 | 9 << 5 | index as u16,
                u16::from_be_bytes([chunk[0], chunk[1]]),
                u16::from_be_bytes([chunk[2], chunk[3]])]);
        }
        assert_eq!(format_page(&data, 1), "RADIOTEXT\nSIMFONIČNI ORKESTER");
        let overview = format_page(&data, 0);
        assert!(overview.contains("PS Čš"));
        assert!(overview.contains("EU Varied\nUS Top 40"));
        assert_eq!(decode_character(0x24), '¤');
        assert_eq!(decode_character(0xa9), '€');
        assert_eq!(decode_character(0xab), '$');
        assert_eq!(decode_character(0xce), 'Đ');
        assert_eq!(decode_character(0xe8), 'Þ');
    }
    #[test]
    fn recovers_biphase_rds_multiplex() {
        let words = [
            word(0x1234, OFFSET[0]),
            word(0x0400, OFFSET[1]),
            word(0x0102, OFFSET[2]),
            word(u16::from_be_bytes(*b"TE"), OFFSET[4]),
        ];
        let mut bits: heapless::Vec<bool, 1024> = heapless::Vec::new();
        for _ in 0..5 {
            for w in words {
                for n in (0..26).rev() {
                    bits.push(w & (1 << n) != 0).unwrap();
                }
            }
        }
        let mut decoders = [Decoder::default(), Decoder::default()];
        let mut symbol = false;
        let mut chip_clock = 0u32;
        let mut chip = 0usize;
        let mut phase = 0u32;
        let mut pilot_phase = 0u32;
        for sample_index in 0..((bits.len() as u32 + 1) * RATE / 1187) {
            if chip_clock >= RATE {
                chip_clock -= RATE;
                chip += 1;
                if chip % 2 == 0 && chip / 2 < bits.len() {
                    symbol ^= bits[chip / 2];
                }
            }
            if chip / 2 >= bits.len() {
                break;
            }
            chip_clock += CHIP_RATE;
            let sign = if (chip % 2 == 0) ^ symbol { 1.0 } else { -1.0 };
            let carrier = sin(phase);
            phase = phase.wrapping_add(((57_000u64 << 32) / u64::from(RATE)) as u32);
            let multiplex = (sign * carrier * 4500. + sin(pilot_phase) * 8000.) as i16;
            pilot_phase = pilot_phase.wrapping_add(((19_000u64 << 32) / u64::from(RATE)) as u32);
            decoders[0].push(multiplex);
            if sample_index >= RATE.div_ceil(CHIP_RATE) {
                decoders[1].push(multiplex);
            }
        }
        for decoder in decoders {
            assert!(decoder.data.groups >= 3, "only {} valid groups", decoder.data.groups);
            assert_eq!(decoder.data.pi, 0x1234);
        }
    }
    #[test]
    fn fm_discriminator_preserves_rds_and_pilot() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_dsp::ReceiveDsp;
        let words = [
            word(0x1234, OFFSET[0]),
            word(0x0400, OFFSET[1]),
            word(0x0102, OFFSET[2]),
            word(u16::from_be_bytes(*b"TE"), OFFSET[4]),
        ];
        let mut bits: heapless::Vec<bool, 1024> = heapless::Vec::new();
        for _ in 0..6 {
            for w in words {
                for n in (0..26).rev() {
                    bits.push(w & (1 << n) != 0).unwrap();
                }
            }
        }
        let settings = Settings {
            mode: Mode::Wfm,
            ..Settings::default()
        };
        let mut fm = ReceiveDsp::new(&settings).unwrap();
        let mut rds = Decoder::default();
        let mut chip_clock = 0u32;
        let mut chip = 0usize;
        let mut sym = false;
        let mut phase = 0f32;
        for n in 0..(bits.len() * 405) {
            if chip_clock >= 480_000 {
                chip_clock -= 480_000;
                chip += 1;
                if chip % 2 == 0 && chip / 2 < bits.len() {
                    sym ^= bits[chip / 2];
                }
            }
            if chip / 2 >= bits.len() {
                break;
            }
            chip_clock += 2375;
            let sign = if (chip % 2 == 0) ^ sym { 1.0 } else { -1.0 };
            let t = n as f32 / 480_000.;
            let mpx = 0.06 * sign * libm::sinf(core::f32::consts::TAU * 57_000. * t)
                + 0.08 * libm::sinf(core::f32::consts::TAU * 19_000. * t)
                + 0.1 * libm::sinf(core::f32::consts::TAU * 1000. * t);
            phase += core::f32::consts::TAU * 75_000. * mpx / 480_000.;
            let i = (libm::cosf(phase) * 20000.) as i16;
            let q = (libm::sinf(phase) * 20000.) as i16;
            if let Some(sample) = fm.process_for_decoder(i, q, true).decoder {
                rds.push(sample);
            }
        }
        assert!(rds.data.groups > 0, "WFM path did not recover any group");
        assert_eq!(rds.data.pi, 0x1234);
    }
}
