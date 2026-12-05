//! Streaming 57 kHz RDS receiver for the 160 or 240 ksample/s FM multiplex.
//! Parallel timing hypotheses recover biphase symbols without a stereo pilot.
//! Block syndromes provide framing and reject corrupted groups.
pub const PAGE_COUNT: u8 = 6;
pub const STATS_PAGE: u8 = 5;
pub const AF_PAGE: u8 = 2;
pub const CLOCK_PAGE: u8 = 3;

const MJD_2000: u32 = 51_544;
const DAYS_2000_TO_2100: u32 = 36_525;
const CLOCK_MAX_AGE_US: u64 = 65_000_000;

/// A checked broadcast UTC minute and its monotonic reception time.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ClockSample {
    minute: u32,
    received_us: u64,
}

impl ClockSample {
    pub fn from_group(words: [u16; 4], received_us: u64) -> Option<Self> {
        let (mjd, hour, minute, _) = clock_fields(words)?;
        Self::from_mjd(mjd, hour, minute, received_us)
    }

    pub fn from_mjd(mjd: u32, hour: u8, minute: u8, received_us: u64) -> Option<Self> {
        let days = mjd.checked_sub(MJD_2000)?;
        // The RTC reader reserves the year 2000 for an unset calendar.
        ((366..DAYS_2000_TO_2100).contains(&days) && hour < 24 && minute < 60).then_some(Self {
            minute: days * 1440 + u32::from(hour) * 60 + u32::from(minute),
            received_us,
        })
    }

    /// Schedule the PCF85063A restart within a UTC second. Its first tick
    /// follows STOP release by 507.813–507.935 ms (datasheet section 7.2.1.2).
    pub fn restart_at(self, now_us: u64) -> Option<u64> {
        if !self.is_fresh(now_us) { return None; }
        let edge = self.second_edge(now_us) + 492_126;
        Some(if edge < now_us { edge + 1_000_000 } else { edge })
    }

    pub fn second_edge(self, now_us: u64) -> u64 {
        now_us - now_us.saturating_sub(self.received_us) % 1_000_000
    }

    pub fn is_fresh(self, now_us: u64) -> bool {
        now_us.checked_sub(self.received_us).is_some_and(|age| age < CLOCK_MAX_AGE_US)
    }

    pub fn same_minute(self, other: Self) -> bool {
        self.minute == other.minute
    }

    pub fn follows(self, previous: Self) -> bool {
        self.minute == previous.minute + 1
            && (55_000_000..=65_000_000).contains(&self.received_us.saturating_sub(previous.received_us))
    }

    pub fn utc_at(self, now_us: u64) -> Option<crate::lionel_dcf77::DateTime> {
        use crate::lionel_dcf77::{DateTime, month_days};
        if !self.is_fresh(now_us) {
            return None;
        }
        // Advance the transmitted minute by the elapsed receiver time.
        let seconds = self.minute * 60 + ((now_us - self.received_us) / 1_000_000) as u32;
        let mut days = seconds / 86_400;
        if days >= DAYS_2000_TO_2100 {
            return None;
        }
        let weekday = ((days + 5) % 7 + 1) as u8; // 2000-01-01 was Saturday.
        days -= 366;
        let mut year = 2001;
        loop {
            let year_days = 365 + u32::from(month_days(year, 2) == 29);
            if days < year_days {
                break;
            }
            days -= year_days;
            year += 1;
        }
        let mut month = 1;
        while days >= u32::from(month_days(year, month)) {
            days -= u32::from(month_days(year, month));
            month += 1;
        }
        Some(DateTime {
            year, month, day: days as u8 + 1, weekday,
            hour: (seconds / 3600 % 24) as u8,
            minute: (seconds / 60 % 60) as u8,
            second: (seconds % 60) as u8,
        })
    }
}

/// Timestamp the last bit of group 4A from its position in the RF stream.
/// The matched pulse is centred on the last bit, whose end is half a bit
/// later. Account for the matched-filter group delay at 10 kHz, the
/// two decimators (~59 us combined), and the half bit (421 us).
pub fn minute_edge_us(block_end_us: u64, remaining_mpx: usize) -> u64 {
    let delay = MATCHED_HALF.len() as u64 * 100 + 59 - 421;
    block_end_us.saturating_sub(remaining_mpx as u64 * 1_000_000 / 240_000 + delay)
}

fn clock_fields([_, b, c, d]: [u16; 4]) -> Option<(u32, u8, u8, i8)> {
    if b & 0xf800 != 0x4000 {
        return None;
    }
    let mjd = (u32::from(b & 3) << 15) | u32::from(c >> 1);
    let hour = (((c & 1) << 4) | (d >> 12)) as u8;
    let minute = ((d >> 6) & 63) as u8;
    let offset = (d & 31) as i8 * if d & 0x20 == 0 { 1 } else { -1 };
    (hour < 24 && minute < 60).then_some((mjd, hour, minute, offset))
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Quality {
    pub age_ms: u32,
    pub groups_per_second_tenths: u16,
    pub stereo: bool,
    pub programme_present: bool,
}

pub const AF_CAPACITY: u8 = 25;
const RATE: u32 = 160_000;
const TIMING_RATE: u32 = 40_000;
#[cfg(test)]
const CHIP_RATE: u32 = 2_375;
const HYPOTHESES: usize = 16;
const OFFSET: [u16; 5] = [0x0fc, 0x198, 0x168, 0x350, 0x1b4];
fn sin(phase: u32) -> f32 {
    f32::from(crate::dsp_tables::SINE[(phase >> 22) as usize]) / 32768.0
}
const fn remainder(mut value: u32) -> u16 {
    let mut bit = 26;
    while bit > 10 {
        bit -= 1;
        if value & (1 << bit) != 0 { value ^= 0x5b9 << (bit - 10); }
    }
    (value & 0x3ff) as u16
}

// Linear CRC: split the 16 payload bits into two table lookups. Acquisition
// checks every bit on both symbol pairings, including on an empty channel.
fn syndrome(value: u32) -> u16 {
    const TABLE: [[u16; 256]; 2] = {
        let mut table = [[0; 256]; 2];
        let mut i = 0;
        while i < 256 {
            table[0][i] = remainder((i as u32) << 10);
            table[1][i] = remainder((i as u32) << 18);
            i += 1;
        }
        table
    };
    (value & 1023) as u16 ^ TABLE[0][(value >> 10 & 255) as usize] ^ TABLE[1][(value >> 18) as usize]
}

// A differential symbol error often flips two consecutive bits. Only repair
// these two unambiguous patterns, on a known block boundary and PI confirmed
// by a clean group or two repeated A blocks at the expected spacing. A second repair requires lock and low-confidence bits. Clock groups require four exact blocks.
fn repair(mask: u16) -> Option<u32> {
    const ERRORS: [u8; 1024] = {
        let mut table = [0; 1024];
        let mut bit = 0;
        while bit < 26 {
            let one = remainder(1 << bit) as usize;
            assert!(table[one] == 0);
            table[one] = bit + 1;
            if bit < 25 {
                let two = remainder(3 << bit) as usize;
                assert!(table[two] == 0);
                table[two] = bit + 33;
            }
            bit += 1;
        }
        table
    };
    match ERRORS[usize::from(mask)] {
        0 => None,
        n @ 1..=26 => Some(1 << (n - 1)),
        n => Some(3 << (n - 33)),
    }
}

#[derive(Clone, Copy, Default)]
struct Framer {
    shift: u32,
    remaining: u8,
    block: u8,
    locked_pi: Option<u16>,
    last_a: Option<(u16, u16)>,
    bit_index: u16,
    repairs: u8,
    weak: u32,
    bad_blocks: u8,
    missed: u8,
    words: [u16; 4],
}
enum ReceivedGroup {
    Complete([u16; 4]),
    // In group 0 the station name is in D. C contains unrelated AF or PI.
    NameSegment { pi: u16, header: u16, chars: u16 },
}

impl Framer {
    fn push(&mut self, value: bool, uncertain: bool, known_pi: Option<u16>) -> Option<ReceivedGroup> {
        self.bit_index = self.bit_index.wrapping_add(1);
        self.weak = (self.weak << 1) | u32::from(uncertain);
        self.shift = ((self.shift << 1) | u32::from(value)) & 0x03ff_ffff;
        if self.remaining > 1 {
            self.remaining -= 1;
            return None;
        }
        self.remaining = 0;
        let offset = match self.block {
            0 => OFFSET[0],
            1 => OFFSET[1],
            2 if self.words[1] & 0x0800 != 0 => OFFSET[3],
            2 => OFFSET[2],
            _ => OFFSET[4],
        };
        let mismatch = syndrome(self.shift) ^ offset;
        let mut word = (self.shift >> 10) as u16;
        if self.block == 0 && mismatch == 0 {
            if self.last_a.is_some_and(|(pi, at)| pi == word && matches!(self.bit_index.wrapping_sub(at), 104 | 208)) {
                self.locked_pi = Some(word);
            }
            self.last_a = Some((word, self.bit_index));
        }
        if mismatch != 0 {
            let aligned = self.locked_pi.is_some();
            let trusted = if self.block == 0 { self.locked_pi } else { known_pi.or(self.locked_pi) };
            let fix = trusted.and_then(|pi| {
                let mask = repair(mismatch)?;
                let corrected = ((self.shift ^ mask) >> 10) as u16;
                let additional = self.repairs == 1 && self.locked_pi == Some(pi)
                    && mask & self.weak == mask;
                ((self.repairs == 0 || additional) && if self.block == 0 { corrected == pi } else { self.words[0] == pi })
                    .then_some(corrected)
            });
            if let Some(corrected) = fix {
                word = corrected;
                self.repairs += 1;
            } else if aligned || (self.block == 2 && known_pi == Some(self.words[0])) {
                // Keep the 26-bit cadence through a brief noise burst. Never
                // publish a group containing an uncorrectable block.
                self.bad_blocks |= 1 << self.block;
            } else {
                self.block = 0;
                self.repairs = 0;
                self.bad_blocks = 0;
                return None;
            }
        }
        self.words[usize::from(self.block)] = word;
        self.block = (self.block + 1) % 4;
        self.remaining = 26;
        if self.block != 0 { return None; }
        let repaired = core::mem::take(&mut self.repairs) != 0;
        let bad = core::mem::take(&mut self.bad_blocks);
        if bad != 0
            || (self.words[1] & 0x0800 != 0 && self.words[2] != self.words[0])
            || (self.words[1] & 0xf800 == 0x4000 && repaired)
        {
            self.missed = self.missed.saturating_add(1);
            if self.missed >= 3 {
                self.locked_pi = None;
                self.remaining = 0;
            }
            if bad == 1 << 2 && !repaired && known_pi == Some(self.words[0]) && self.words[1] >> 12 == 0 {
                return Some(ReceivedGroup::NameSegment {
                    pi: self.words[0], header: self.words[1], chars: self.words[3],
                });
            }
            return None;
        }
        self.missed = 0;
        self.locked_pi = Some(self.words[0]);
        Some(ReceivedGroup::Complete(self.words))
    }
}
// The transmitted biphase pulse has two opposite half-bit impulses and
// cosine roll-off to zero at 2375 Hz. Its matched filter is antisymmetric,
// so 12 coefficient pairs cover a 25-sample window at 10 kHz.
const MATCHED_HALF: [f32; 12] = [
    0.24035650, 0.33523468, 0.26176788, 0.11788532,
    0.01424685, -0.01498370, -0.00469654, 0.00426723,
    0.00213110, -0.00150037, -0.00107068, 0.00055854,
];
const FILTER_LENGTH: usize = 2 * MATCHED_HALF.len() + 1;
#[derive(Clone, Copy, Default)]
struct Timing {
    previous: (f32, f32),
    axis: (f32, f32),
    mean_power: f32,
    framer: Framer,
}
impl Timing {
    fn symbol(&mut self, i: f32, q: f32, known_pi: Option<u16>) -> Option<ReceivedGroup> {
        // Estimate twice the BPSK axis angle. Differential detection projected
        // onto that axis suppresses quadrature noise and needs no phase polarity.
        let (x, y) = self.previous;
        self.previous = (i, q);
        self.axis.0 += 0.037 * (i * i - q * q - self.axis.0);
        self.axis.1 += 0.037 * (2.0 * i * q - self.axis.1);
        let magnitude = libm::sqrtf(self.axis.0 * self.axis.0 + self.axis.1 * self.axis.1);
        let score = magnitude * (i * x + q * y)
            + self.axis.0 * (i * x - q * y) + self.axis.1 * (i * y + q * x);
        self.mean_power += 0.04 * (i * i + q * q - self.mean_power);
        let uncertain = score.abs() < magnitude * self.mean_power * 0.7;
        self.framer.push(score < 0.0, uncertain, known_pi)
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
    ps_mask: u8,
    complete_ps: [u8; 8],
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
            ps_mask: 0,
            complete_ps: [b' '; 8],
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
                self.music = b & 8 != 0;
                self.name_segment(b, d);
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
            (15, true) if b == d => self.ta = b & 0x10 != 0,
            (4, false) => {
                if let Some((mjd, hour, minute, offset)) = clock_fields(w)
                    && ClockSample::from_mjd(mjd, hour, minute, 0).is_some() {
                    self.clock_mjd = Some(mjd);
                    self.clock_hour = hour;
                    self.clock_minute = minute;
                    self.clock_offset_half_hours = offset;
                }
            }
            _ => {}
        }
    }

    fn name_segment(&mut self, header: u16, chars: u16) {
        self.tp = header & 0x0400 != 0;
        self.ta = header & 0x0010 != 0;
        let segment = usize::from(header & 3);
        self.ps[segment * 2..segment * 2 + 2].copy_from_slice(&chars.to_be_bytes());
        self.ps_mask |= 1 << segment;
        if self.ps_mask == 15 {
            self.complete_ps = self.ps;
            self.ps_mask = 0;
        }
    }

    pub fn station_name(&self) -> Option<[u8; 8]> {
        self.complete_ps.iter().any(|&byte| byte > b' ' && byte != 0x7f && byte != 0xff)
            .then_some(self.complete_ps)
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
        CLOCK_PAGE => {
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

/// 19 kHz coherent integration in 10 ms windows. Require agreement in
/// phase between successive windows as well as a minimum pilot amplitude.
/// This rejects broadband noise even when the discriminator is at full scale.
#[derive(Default)]
struct Pilot {
    phase: u32,
    sum: (f32, f32),
    previous: (f32, f32),
    samples: u32,
    confidence: u8,
    locked: bool,
}
impl Pilot {
    fn push(&mut self, sample: f32, step: u32, length: u32) {
        self.sum.0 += sample * sin(self.phase);
        self.sum.1 += sample * sin(self.phase.wrapping_add(1 << 30));
        self.phase = self.phase.wrapping_add(step);
        self.samples += 1;
        if self.samples < length { return; }
        self.samples = 0;
        let sum = core::mem::take(&mut self.sum);
        let old = core::mem::replace(&mut self.previous, sum);
        let product = sum.0 * old.0 + sum.1 * old.1;
        let power = sum.0 * sum.0 + sum.1 * sum.1;
        let old_power = old.0 * old.0 + old.1 * old.1;
        // The live phase tap maps 100% deviation to 0.5. A 2% pilot
        // produces a complex correlation magnitude of 0.005 * length.
        let min = 0.005 * length as f32;
        let coherent = power > min * min && product > 0.0 && product * product > 0.85 * power * old_power;
        self.confidence = if coherent { (self.confidence + 1).min(16) } else { self.confidence.saturating_sub(2) };
        if self.confidence >= 12 { self.locked = true; }
        if self.confidence == 0 { self.locked = false; }
    }
}

pub struct Decoder {
    pilot: Pilot,
    pilot_step: u32,
    phase: u32,
    baseband: (f32, f32),
    remainder: (f32, f32),
    tail: (f32, f32),
    integrated: u32,
    history: [(f32, f32); FILTER_LENGTH * 2],
    head: usize,
    summed: (f32, f32),
    quarter: u8,
    previous_filter: (f32, f32),
    symbol_clock: u32,
    timing_slot: usize,
    timings: [Timing; HYPOTHESES],
    input_rate: u32,
    decimation: u32,
    phase_step: u32,
    since_group: u32,
    since_name: u32,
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
        Self {
            pilot: Pilot::default(),
            pilot_step: ((19_000u64 << 32) / u64::from(rate)) as u32,
            phase: 0,
            baseband: (0.0, 0.0),
            remainder: (0.0, 0.0),
            tail: (0.0, 0.0),
            integrated: 0,
            timings: [Timing::default(); HYPOTHESES],
            history: [(0.0, 0.0); FILTER_LENGTH * 2],
            head: 0,
            summed: (0.0, 0.0),
            quarter: 0,
            previous_filter: (0.0, 0.0),
            symbol_clock: 0,
            timing_slot: 0,
            input_rate: rate,
            decimation: rate / TIMING_RATE,
            phase_step: ((57_000u64 << 32) / u64::from(rate)) as u32,
            since_group: rate,
            since_name: rate,
            data: Data::default(),
        }
    }

    pub fn reset_stream(&mut self) {
        let data = core::mem::take(&mut self.data);
        let since_group = self.since_group;
        let since_name = self.since_name;
        *self = Self::at_rate(self.input_rate);
        self.data = data;
        self.since_group = since_group;
        self.since_name = since_name;
    }

    pub fn stereo(&self) -> bool { self.pilot.locked }

    pub fn programme_present(&self) -> bool {
        self.data.groups != 0 && self.since_name.min(self.since_group) < self.input_rate * 7 / 2
    }

    pub fn age_ms(&self) -> u32 {
        self.since_group / (self.input_rate / 1000)
    }

    pub fn push(&mut self, sample: i16) -> bool {
        let v = f32::from(sample) / 32768.;
        self.pilot.push(v, self.pilot_step, self.input_rate / 100);
        let i = v * sin(self.phase.wrapping_add(1 << 30));
        let q = v * sin(self.phase);
        self.phase = self.phase.wrapping_add(self.phase_step);
        self.since_group = self.since_group.saturating_add(1);
        self.since_name = self.since_name.saturating_add(1);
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
        self.summed.0 += i;
        self.summed.1 += q;
        self.quarter += 1;
        if self.quarter < 4 { return false; }
        self.quarter = 0;
        let sample = core::mem::take(&mut self.summed);
        self.history[self.head] = sample;
        self.history[self.head + FILTER_LENGTH] = sample;
        self.head = (self.head + 1) % FILTER_LENGTH;
        let window = &self.history[self.head..][..FILTER_LENGTH];
        let mut filtered = (0.0, 0.0);
        for (k, &tap) in MATCHED_HALF.iter().enumerate() {
            let lo = window[MATCHED_HALF.len() - 1 - k];
            let hi = window[MATCHED_HALF.len() + 1 + k];
            filtered.0 += tap * (hi.0 - lo.0);
            filtered.1 += tap * (hi.1 - lo.1);
        }
        let old = core::mem::replace(&mut self.previous_filter, filtered);
        // Interpolate 16 timing phases per bit from the 10 kHz matched output.
        const PHASE_RATE: u32 = 19_000;
        self.symbol_clock += PHASE_RATE;
        let mut decoded = None;
        while self.symbol_clock >= 10_000 {
            self.symbol_clock -= 10_000;
            let back = self.symbol_clock as f32 * (1.0 / PHASE_RATE as f32);
            let symbol = (filtered.0 + back * (old.0 - filtered.0), filtered.1 + back * (old.1 - filtered.1));
            let known = self.programme_present().then_some(self.data.pi);
            match self.timings[self.timing_slot].symbol(symbol.0, symbol.1, known) {
                Some(ReceivedGroup::Complete(group)) => decoded = Some(group),
                Some(ReceivedGroup::NameSegment { pi, header, chars })
                    if known == Some(pi) && self.since_name.min(self.since_group) >= self.input_rate / 250 => {
                        self.data.name_segment(header, chars);
                        self.since_name = 0;
                    }
                _ => {}
            }
            self.timing_slot = (self.timing_slot + 1) % HYPOTHESES;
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
    fn acquires_cleanly_and_repairs_only_qualified_blocks() {
        fn emit(framer: &mut Framer, fields: [u16; 4], errors: [u32; 4], pi: Option<u16>) -> Option<[u16; 4]> {
            let mut result = None;
            let offsets = [OFFSET[0], OFFSET[1], OFFSET[2], OFFSET[4]];
            for ((field, error), offset) in fields.into_iter().zip(errors).zip(offsets) {
                let wire = word(field, offset) ^ error;
                for bit in (0..26).rev() {
                    if let Some(ReceivedGroup::Complete(words)) = framer.push(
                        wire & (1 << bit) != 0, error & (1 << bit) != 0, pi) {
                        result = Some(words);
                    }
                }
            }
            result
        }
        let fields = [0x9422, 0x0548, 0xe0cd, 0x204b];
        let trusted = Some(fields[0]);
        let mut f = Framer::default();
        assert_eq!(emit(&mut f, fields, [0, 0, 0, 3 << 5], None), None);
        assert_eq!(emit(&mut f, fields, [0; 4], None), Some(fields));
        assert_eq!(emit(&mut f, fields, [0, 0, 1 << 9, 3 << 5], trusted), Some(fields));
        let clock = [0x9422, 0x4001, 0x8000, 0x8000];
        assert_eq!(emit(&mut f, clock, [0, 0, 0, 1 << 3], trusted), None);
        assert_eq!(emit(&mut f, clock, [0; 4], trusted), Some(clock));
    }

    #[test]
    fn a_bad_af_block_can_only_deliver_verified_name_and_traffic_bits() {
        let mut framer = Framer::default();
        let fields = [0x9422, 0x0411, 0xe0cd, 0x4b52];
        let offsets = [OFFSET[0], OFFSET[1], OFFSET[2], OFFSET[4]];
        let mut reports = 0;
        for (i, (&field, off)) in fields.iter().zip(offsets).enumerate() {
            let bits = word(field, off) ^ if i == 2 { 0x15555 } else { 0 };
            for bit in (0..26).rev() {
                if let Some(report) = framer.push(bits & (1 << bit) != 0, false, Some(fields[0])) {
                    let ReceivedGroup::NameSegment { pi, header, chars } = report else { panic!("bad C counted as a group") };
                    assert_eq!((pi, header, chars), (fields[0], fields[1], fields[3]));
                    reports += 1;
                }
            }
        }
        assert_eq!(reports, 1);
    }

    #[test]
    fn stereo_pilot_is_independent_of_rds_and_rejects_nearby_tones_and_noise() {
        let mut d = Decoder::at_rate(240_000);
        let mut phase = 0u32;
        let mut random = 1u32;
        for (hz, locked) in [(0, false), (18_900, false), (19_001, true), (0, false)] {
            let step = ((hz as u64) << 32) / 240_000;
            for _ in 0..96_000 {
                random = random.wrapping_mul(1664525).wrapping_add(1013904223);
                let noise = (random as i32 >> 18) as f32;
                phase = phase.wrapping_add(step as u32);
                d.push((noise + if hz == 0 { 0.0 } else { sin(phase) * 1450.0 }) as i16);
            }
            assert_eq!(d.stereo(), locked, "tone {hz}");
            assert_eq!(d.data.groups, 0);
        }
    }

    #[test]
    fn station_name_changes_atomically_and_clears_on_new_pi() {
        let mut d = Data::default();
        for (name, previous) in [(b"  KRANJ ", None), (b" ANTENA ", Some(*b"  KRANJ "))] {
            for segment in [2, 0, 3, 1] {
                assert_eq!(d.station_name(), previous);
                let i = segment as usize * 2;
                d.group([0x9422, segment, 0, u16::from_be_bytes([name[i], name[i+1]])]);
            }
            assert_eq!(d.station_name(), Some(*name));
        }
        d.group([0x940b, 0x2000, 0, 0]);
        assert_eq!(d.station_name(), None);
    }

    #[test]
    fn rds_clock_uses_capture_edge_through_a_delayed_minute_rollover() {
        let end = minute_edge_us(10_000_000, 30);
        assert_eq!(end, 10_000_000 - 125 - (1200 + 59 - 421));
        let ct = ClockSample::from_mjd(61_377, 23, 59, end).unwrap();
        let drained = end + 61_740_000;
        assert_eq!(ct.restart_at(drained), Some(end + 62_492_126));
        let date = ct.utc_at(ct.restart_at(drained).unwrap()).unwrap();
        assert_eq!((date.day, date.hour, date.minute, date.second), (4, 0, 0, 2));
        assert_eq!(ct.second_edge(drained), end + 61_000_000);
        assert_eq!(ct.restart_at(end + CLOCK_MAX_AGE_US), None);
    }

    #[test]
    fn timestamps_transmitted_group_ends_on_a_noisy_stereo_multiplex() {
        const RATE: u64 = 240_000;
        let words = [0x9201, 0x4001, 0xdf82, 0xc300];
        let wire = [word(words[0], OFFSET[0]), word(words[1], OFFSET[1]),
                    word(words[2], OFFSET[2]), word(words[3], OFFSET[4])];
        let mut d = Decoder::at_rate(RATE as u32);
        let mut random = 17u32;
        let mut sign = false;
        let mut prev_bit = u64::MAX;
        let mut count = 0;
        for n in 0..(2 * RATE) {
            let chip = n * 2375 / RATE;
            let bit = chip / 2;
            if bit != prev_bit {
                let b = (bit % 104) as usize;
                sign ^= wire[b / 26] & (1 << (25 - b % 26)) != 0;
                prev_bit = bit;
            }
            random = random.wrapping_mul(1664525).wrapping_add(1013904223);
            let ph = |hz: u64| (((n * hz % RATE) << 32) / RATE) as u32;
            let rds = if sign ^ (chip & 1 == 0) { 800.0 } else { -800.0 };
            let v = rds * sin(ph(57_000)) + 1450.0 * sin(ph(19_000))
                + 4000.0 * sin(ph(38_000)) * sin(ph(6500)) + (random as i32 >> 19) as f32;
            if d.push(v as i16) {
                assert_eq!(d.data.last_words, words);
                let group = (bit + 52) / 104;
                let tx = group * 104 * 2_000_000 / 2375;
                let end = minute_edge_us(n * 1_000_000 / RATE, 0);
                assert!(end.abs_diff(tx) < 800, "transmitted {tx}, measured {end}");
                count += 1;
            }
        }
        assert!(count >= 19, "only {count} groups in two seconds");
        assert!(d.stereo());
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
        let page = format_page(&data, CLOCK_PAGE);
        assert!(page.contains("TP 1 TA 1 MUSIC 1"));
        assert!(page.contains("UTC 13:42 MJD 61373"));
        assert!(page.contains("OFFSET 2 x 30 MIN"));
    }

    #[test]
    fn clock_sample_uses_utc_and_advances_through_leap_day_midnight() {
        use crate::lionel_dcf77::DateTime;
        let mjd = 61_830u16;
        let received_us = 100_000;
        let words = [
            0x9201, 0x4400 | (mjd >> 15), (mjd << 1) | 1,
            (7 << 12) | (59 << 6) | 0x20 | 7, // 23:59 UTC, local offset -3:30
        ];
        let clock = ClockSample::from_group(words, received_us).unwrap();
        assert_eq!(clock.utc_at(received_us + 12_500_000), Some(DateTime {
            year: 2028, month: 2, day: 29, weekday: 2, hour: 23, minute: 59, second: 12,
        }));
        assert_eq!(clock.utc_at(received_us + 60_100_000), Some(DateTime {
            year: 2028, month: 3, day: 1, weekday: 3, hour: 0, minute: 0, second: 0,
        }));
        assert!(clock.utc_at(received_us - 1).is_none());
        assert!(clock.utc_at(received_us + CLOCK_MAX_AGE_US).is_none());
        assert!(ClockSample::from_group([0x9201, 0x4000, 0, 0], received_us).is_none());
        let mjd_2000 = MJD_2000 as u16;
        assert!(ClockSample::from_group(
            [0x9201, 0x4000 | (mjd_2000 >> 15), mjd_2000 << 1, 0], received_us
        ).is_none());
        assert!(ClockSample::from_group([0x9201, 0x4801, words[2], words[3]], received_us).is_none());
        assert!(ClockSample::from_group([words[0], words[1], words[2], 8 << 12], received_us).is_none());
        assert!(clock.same_minute(ClockSample::from_group(words, received_us + 400_000).unwrap()));
        assert!(ClockSample::from_mjd(61_831, 0, 0, received_us + 60_100_000).unwrap().follows(clock));
        assert!(!ClockSample::from_mjd(61_831, 0, 0, received_us + 6_000_000).unwrap().follows(clock));
        assert!(!ClockSample::from_mjd(61_831, 0, 2, received_us + 60_100_000).unwrap().follows(clock));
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
