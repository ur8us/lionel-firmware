//! Streaming 57 kHz RDS receiver for a 160 ksample/s FM multiplex.
//! Parallel timing hypotheses recover biphase symbols without a stereo pilot.
//! Block syndromes provide framing and reject corrupted groups.
pub const PAGE_COUNT: u8 = 7;
const RATE: u32 = 160_000;
const MIX_DECIMATION: u32 = 4;
const TIMING_RATE: u32 = RATE / MIX_DECIMATION;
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
    first_i: f32,
    first_q: f32,
    first: bool,
    last_i: f32,
    last_q: f32,
    have_symbol: bool,
    framing: Framer,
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
        let (i, q) = (self.i, self.q);
        self.i = 0.;
        self.q = 0.;
        if !self.first {
            self.first = true;
            self.first_i = i;
            self.first_q = q;
            return None;
        }
        self.first = false;
        let (i, q) = (self.first_i - i, self.first_q - q);
        let bit = (i * self.last_i + q * self.last_q) < 0.;
        self.last_i = i;
        self.last_q = q;
        if !self.have_symbol {
            self.have_symbol = true;
            return None;
        }
        self.framing.push(bit)
    }
}

/// Common RDS fields. Arrays may contain spaces until their segments arrive.
#[derive(Clone, Debug)]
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
    pub groups: u32,
    pub last_group: u8,
    pub last_version_b: bool,
    pub last_words: [u16; 4],
    pub clock_mjd: Option<u32>,
    pub clock_hour: u8,
    pub clock_minute: u8,
    pub clock_offset_half_hours: i8,
    text_ab: Option<bool>,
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
            groups: 0,
            last_group: 0,
            last_version_b: false,
            last_words: [0; 4],
            clock_mjd: None,
            clock_hour: 0,
            clock_minute: 0,
            clock_offset_half_hours: 0,
            text_ab: None,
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
                    for code in [(c >> 8) as u8, c as u8] {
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
                let ab = b & 0x10 != 0;
                if self.text_ab != Some(ab) {
                    self.radiotext = [b' '; 64];
                    self.text_ab = Some(ab);
                }
                let idx = usize::from(b & 15) * if version_b { 2 } else { 4 };
                if version_b {
                    self.radiotext[idx] = (d >> 8) as u8;
                    self.radiotext[idx + 1] = d as u8;
                } else {
                    self.radiotext[idx] = (c >> 8) as u8;
                    self.radiotext[idx + 1] = c as u8;
                    self.radiotext[idx + 2] = (d >> 8) as u8;
                    self.radiotext[idx + 3] = d as u8;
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
}

/// Format one of the receiver's RDS pages. Unsupported group types remain
/// visible as raw block words on the final page.
pub fn format_page(data: &Data, page: u8) -> heapless::String<96> {
    use core::fmt::Write;
    let mut out = heapless::String::new();
    let clean = |b: u8| {
        if (32..=126).contains(&b) {
            b as char
        } else {
            ' '
        }
    };
    match page % PAGE_COUNT {
        0 => {
            let _ = write!(out, "PI {:04X} PTY {}\nPS ", data.pi, data.pty);
            for &b in &data.ps {
                let _ = out.push(clean(b));
            }
            let _ = write!(out, "\nGROUPS {}", data.groups);
        }
        1 => {
            let _ = out.push_str("RADIOTEXT\n");
            for &b in &data.radiotext {
                if b == 13 {
                    break;
                }
                let _ = out.push(clean(b));
            }
        }
        2..=4 => {
            let _ = out.push_str("ALTERNATE FREQ MHz\n");
            let start = usize::from(page - 2) * 9;
            let end = (start + 9).min(usize::from(data.af_len));
            for &code in &data.alternative_frequencies[start.min(end)..end] {
                let tenths = 875 + u16::from(code);
                let _ = write!(out, "{}.{:01} ", tenths / 10, tenths % 10);
            }
        }
        5 => {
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
    integrated: u32,
    timings: [Timing; HYPOTHESES],
    locked: Option<usize>,
    lost: u32,
    pub data: Data,
}
impl Default for Decoder {
    fn default() -> Self {
        let mut timings = [Timing::default(); HYPOTHESES];
        for (i, t) in timings.iter_mut().enumerate() {
            t.clock = (i as u32 * TIMING_RATE) / (HYPOTHESES as u32);
        }
        Self {
            phase: 0,
            baseband: (0.0, 0.0),
            integrated: 0,
            timings,
            locked: None,
            lost: 0,
            data: Data::default(),
        }
    }
}
impl Decoder {
    pub fn push(&mut self, sample: i16) -> bool {
        let v = f32::from(sample) / 32768.;
        let i = v * sin(self.phase.wrapping_add(1 << 30));
        let q = v * sin(self.phase);
        self.phase = self
            .phase
            .wrapping_add(((57_000u64 << 32) / u64::from(RATE)) as u32);
        self.lost = self.lost.saturating_add(1);
        if self.lost > RATE * 5 {
            self.locked = None;
        }
        // After mixing 57 kHz down, integrate four input samples once for all
        // timing hypotheses. At 40 ksps each RDS chip still spans 16.8 samples.
        self.baseband.0 += i;
        self.baseband.1 += q;
        self.integrated += 1;
        if self.integrated < MIX_DECIMATION {
            return false;
        }
        self.integrated = 0;
        let (i, q) = core::mem::take(&mut self.baseband);
        let mut decoded = None;
        for (n, t) in self.timings.iter_mut().enumerate() {
            if let Some(group) = t.process(i, q) {
                if self.locked.is_none() || self.locked == Some(n) {
                    decoded = Some((n, group));
                }
            }
        }
        if let Some((n, group)) = decoded {
            self.locked = Some(n);
            self.lost = 0;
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
    fn alternate_frequencies_fit_across_all_three_pages() {
        let mut d = Data::default();
        for i in 0..25 {
            d.alternative_frequencies[i] = i as u8 + 1;
        }
        d.af_len = 25;
        assert!(format_page(&d, 2).contains("87.6"));
        assert!(format_page(&d, 3).contains("88.5"));
        assert!(format_page(&d, 4).contains("90.0"));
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
        let mut d = Decoder::default();
        let mut symbol = false;
        let mut chip_clock = 0u32;
        let mut chip = 0usize;
        let mut phase = 0u32;
        let mut polarity = false;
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
            let _ = sample_index;
            let _ = &mut polarity;
            d.push((sign * carrier * 12000.) as i16);
        }
        assert!(d.data.groups > 0, "no group decoded");
        assert_eq!(d.data.pi, 0x1234);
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
