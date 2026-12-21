//! Bounded messages exchanged between the receiver and a future decoder on core 1.
//! Samples are signed mono PCM before speaker volume/mute. A stream generation
//! changes on selection or receiver restart; sequence counts samples, including
//! those dropped when the bounded queue is full.
use heapless::String;

pub const TIMED_HISTORY_SAMPLES: usize = 12_000;
pub const TIMED_HISTORY_WORDS: usize = TIMED_HISTORY_SAMPLES * size_of::<i16>() / size_of::<u64>();
pub const MAX_HISTORY_LINE_BYTES: usize = 60;

pub const FT8_EXTENDED_HISTORY: usize = 13 * TIMED_HISTORY_SAMPLES;
pub const FT8_EXTRA_HISTORY: usize = 16 * TIMED_HISTORY_SAMPLES;
pub const FT8_SRAM_HISTORY: usize = 54_000;

// Buffer the pre-roll and up to six seconds of the next slot while FT4
// cancels stations. The deadline leaves about 420 ms
// per 7.5 s cycle for collecting audio. SRAM alone keeps the pre-roll.
pub const FT4_EXTENDED_HISTORY: usize = 7 * TIMED_HISTORY_SAMPLES;

pub fn ft4_handover_us(samples: usize) -> u32 {
    let extra = samples.min(FT4_EXTENDED_HISTORY).saturating_sub(TIMED_HISTORY_SAMPLES);
    (extra as u64 * 1_000_000 / TIMED_HISTORY_SAMPLES as u64) as u32
}

pub fn ft4_deadline_us(samples: usize, capture_us: u64, phase_us: u32, same_slot: bool) -> u64 {
    // All times refer to sample capture, so queueing and replay reduce
    // the available search time. Reserve 200 ms to drain the last step.
    let remaining = if same_slot { 7_500_000 } else { 0 };
    let offset = remaining + i64::from(ft4_handover_us(samples)) - 200_000 - i64::from(phase_us);
    capture_us.saturating_add_signed(offset)
}

#[derive(Clone, Copy)]
pub struct Ft8SearchWindow {
    stop_phase_us: u32,
    pub handover_phase_us: u32,
    relative_limit_us: Option<u64>,
}

impl Ft8SearchWindow {
    pub fn new(history_samples: usize, extra: bool) -> Self {
        let (stop_phase_us, handover_phase_us, relative_limit_us) =
            if extra && history_samples >= FT8_EXTRA_HISTORY {
                // In the following slot the 16 s ring still contains its 1 s pre-roll.
                // Leave at least half a second to finish a search step before handover.
                (13_250_000, 13_800_000, None)
            } else if history_samples >= FT8_EXTENDED_HISTORY {
                (11_000_000, 11_400_000, Some(11_750_000))
            } else if history_samples >= FT8_SRAM_HISTORY {
                (3_300_000, 3_550_000, Some(11_750_000))
            } else {
                (1_600_000, 1_850_000, Some(11_750_000))
            };
        Self { stop_phase_us, handover_phase_us, relative_limit_us }
    }

    /// Convert the next slot's UTC cutoff to the monotonic capture clock.
    /// If capture caught up late, that slot may already have started.
    pub fn deadline(self, now_us: u64, capture_us: u64, phase_us: u32, same_slot: bool) -> u64 {
        let offset = i64::from(self.stop_phase_us) - i64::from(phase_us)
            + if same_slot { 15_000_000 } else { 0 };
        let cutoff = capture_us.saturating_add_signed(offset);
        self.relative_limit_us.map_or(cutoff, |limit| cutoff.min(now_us.saturating_add(limit)))
    }
}

/// A short logarithmic PCM history retains two seconds of FT8 audio in
/// the same SRAM as one second of linear PCM. Live samples stay linear.
pub enum TimedHistory<'a> {
    Linear(&'a mut [i16]),
    Ft8(&'a mut [u8]),
}

impl TimedHistory<'_> {
    pub fn len(&self) -> usize {
        match self { Self::Linear(pcm) => pcm.len(), Self::Ft8(codes) => codes.len() }
    }

    pub fn write(&mut self, index: usize, sample: i16) {
        match self {
            Self::Linear(pcm) => pcm[index] = sample,
            Self::Ft8(codes) => {
                // G.711 mu-law magnitude with the sign in the high bit.
                let biased = (u32::from(sample.unsigned_abs()) + 132).min(32767);
                let exponent = 24 - biased.leading_zeros();
                let mantissa = (biased >> (exponent + 3)) & 15;
                codes[index] = ((sample < 0) as u8) << 7 | ((exponent << 4) | mantissa) as u8;
            }
        }
    }

    #[inline]
    pub fn append(&mut self, head: &mut usize, retained: &mut usize, sample: i16) {
        self.write(*head, sample);
        *head = (*head + 1) % self.len();
        *retained = (*retained + 1).min(self.len());
    }

    pub fn read(&self, index: usize) -> i16 {
        match self {
            Self::Linear(pcm) => pcm[index],
            Self::Ft8(codes) => {
                let code = codes[index];
                let magnitude = (((i32::from(code & 15) * 8 + 132) << ((code >> 4) & 7)) - 132) as i16;
                if code & 128 == 0 { magnitude } else { -magnitude }
            }
        }
    }
}

/// Recover the one-second pre-roll plus audio already received in a UTC slot.
/// A short history at startup or after a stream gap is padded on the left.
pub fn timed_replay_samples(phase_us: u32, retained: usize) -> (usize, usize) {
    let wanted = TIMED_HISTORY_SAMPLES + (u64::from(phase_us) * 12_000 / 1_000_000) as usize;
    let replay = wanted.min(retained);
    (wanted - replay, replay)
}

// Keep the linker reserve for SRAM-only decoder sessions in sync with WSPR.
const _: () = assert!(
    (TIMED_HISTORY_WORDS + crate::lionel_wspr::Decoder::WORKSPACE_WORDS) * size_of::<u64>()
        <= 234 * 1024
);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum DecoderKind {
    Ft8 = 1,
    Dcf77 = 2,
    Dcf39 = 3,
    Rds = 4,
    Cw = 5,
    Ft4 = 6,
    Wspr = 7,
    DrmHf = 8,
    Fst4w = 9,
    DrmVhf = 10,
    Sitor = 11,
    Js8 = 12,
    FreeDv700d = 13,
    FreeDv1600 = 14,
    CwDemo = 15,
    AudioSpectrum = 16,
    Ft2 = 17,
    Mt63 = 18,
    Dpmr = 19,
    Dcf49 = 20,
    Hga22 = 21,
    Ddh47 = 22,
    Ddk2 = 23,
    Ddh7 = 24,
    Ddk9 = 25,
    Ddh9 = 26,
    Ddh8 = 27,
    Als162 = 28,
    Eczas225 = 29,
    Dmr = 30,
    Spectrum = 31,
    Dsc2187 = 32,
    Dsc4207 = 33,
    Dsc6312 = 34,
    Dsc8414 = 35,
    Dsc12577 = 36,
    Dsc16804 = 37,
    DrmA = 38,
    Js8Fast = 39,
    Js8Turbo = 40,
    Js8Slow = 41,
}

// The settings journal stores the index in this list. Keep the order stable.
pub const DCF_STATIONS: [DecoderKind; 6] = [
    DecoderKind::Dcf77, DecoderKind::Dcf39, DecoderKind::Dcf49,
    DecoderKind::Hga22, DecoderKind::Als162, DecoderKind::Eczas225,
];

pub const PINNEBERG_STATIONS: [DecoderKind; 6] = [
    DecoderKind::Ddh47, DecoderKind::Ddk2, DecoderKind::Ddh7,
    DecoderKind::Ddk9, DecoderKind::Ddh9, DecoderKind::Ddh8,
];

// Standard MF/HF DSC distress and safety calling frequencies. Keep the
// order stable because the settings journal stores the channel index.
pub const DSC_CHANNELS: [DecoderKind; 6] = [
    DecoderKind::Dsc2187, DecoderKind::Dsc4207, DecoderKind::Dsc6312,
    DecoderKind::Dsc8414, DecoderKind::Dsc12577, DecoderKind::Dsc16804,
];

impl DecoderKind {
    pub fn from_code(code: u32) -> Option<Self> {
        match code {
            1 => Some(Self::Ft8),
            2 => Some(Self::Dcf77),
            3 => Some(Self::Dcf39),
            4 => Some(Self::Rds),
            5 => Some(Self::Cw),
            6 => Some(Self::Ft4),
            7 => Some(Self::Wspr),
            8 => Some(Self::DrmHf),
            9 => Some(Self::Fst4w),
            10 => Some(Self::DrmVhf),
            11 => Some(Self::Sitor),
            12 => Some(Self::Js8),
            13 => Some(Self::FreeDv700d),
            14 => Some(Self::FreeDv1600),
            15 => Some(Self::CwDemo),
            16 => Some(Self::AudioSpectrum),
            17 => Some(Self::Ft2),
            18 => Some(Self::Mt63),
            19 => Some(Self::Dpmr),
            20 => Some(Self::Dcf49),
            21 => Some(Self::Hga22),
            22 => Some(Self::Ddh47),
            23 => Some(Self::Ddk2),
            24 => Some(Self::Ddh7),
            25 => Some(Self::Ddk9),
            26 => Some(Self::Ddh9),
            27 => Some(Self::Ddh8),
            28 => Some(Self::Als162),
            29 => Some(Self::Eczas225),
            30 => Some(Self::Dmr),
            31 => Some(Self::Spectrum),
            32..=37 => Some(DSC_CHANNELS[(code - 32) as usize]),
            38 => Some(Self::DrmA),
            39 => Some(Self::Js8Fast),
            40 => Some(Self::Js8Turbo),
            41 => Some(Self::Js8Slow),
            _ => None,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Self::Ft8 => "FT8",
            Self::Dcf77 => "DCF77",
            Self::Dcf39 => "DCF39",
            Self::Dcf49 => "DCF49",
            Self::Hga22 => "HGA22",
            Self::Ddh47 => "DDH47",
            Self::Ddk2 => "DDK2",
            Self::Ddh7 => "DDH7",
            Self::Ddk9 => "DDK9",
            Self::Ddh9 => "DDH9",
            Self::Ddh8 => "DDH8",
            Self::Als162 => "ALS162",
            Self::Eczas225 => "E-CZAS",
            Self::Rds => "RDS",
            Self::Cw => "CW VISUAL",
            Self::CwDemo => "CW DEMO",
            Self::Ft4 => "FT4",
            Self::AudioSpectrum => "AUDIO SPC",
            Self::Ft2 => "FT2",
            Self::Mt63 => "MT63",
            Self::Wspr => "WSPR",
            Self::DrmHf => "DRM B",
            Self::DrmA => "DRM A",
            Self::Fst4w => "FST4W-120",
            Self::DrmVhf => "DRM E",
            Self::Sitor => "SITOR-B",
            Self::Js8 => "JS8 NORMAL",
            Self::Js8Fast => "JS8 FAST",
            Self::Js8Turbo => "JS8 TURBO",
            Self::Js8Slow => "JS8 SLOW",
            Self::FreeDv700d => "FREEDV 700D",
            Self::FreeDv1600 => "FREEDV 1600",
            Self::Dmr => "DMR",
            Self::Dpmr => "dPMR",
            Self::Spectrum => "SPECTRUM",
            Self::Dsc2187 | Self::Dsc4207 | Self::Dsc6312 | Self::Dsc8414
            | Self::Dsc12577 | Self::Dsc16804 => "DSC",
        }
    }

    pub const fn is_efr(self) -> bool {
        matches!(self, Self::Dcf39 | Self::Dcf49 | Self::Hga22)
    }

    pub const fn can_set_clock(self) -> bool {
        matches!(self, Self::Dcf77 | Self::Als162) || self.is_efr()
    }

    pub const fn is_dcf_station(self) -> bool {
        self.can_set_clock() || matches!(self, Self::Eczas225)
    }

    pub const fn is_dsc(self) -> bool {
        matches!(self, Self::Dsc2187 | Self::Dsc4207 | Self::Dsc6312
            | Self::Dsc8414 | Self::Dsc12577 | Self::Dsc16804)
    }

    pub const fn rtty_shift(self) -> Option<u16> {
        match self {
            Self::Ddh47 => Some(85),
            Self::Ddk2 | Self::Ddh7 | Self::Ddk9 | Self::Ddh9 | Self::Ddh8 => Some(450),
            _ => None,
        }
    }

    pub fn station_choices(self) -> &'static [Self] {
        if self.is_dcf_station() {
            &DCF_STATIONS
        } else if self.rtty_shift().is_some() {
            &PINNEBERG_STATIONS
        } else if self.is_dsc() {
            &DSC_CHANNELS
        } else {
            &[]
        }
    }

    pub const fn station_frequency(self) -> Option<u32> {
        Some(match self {
            Self::Dcf77 => 77_500,
            Self::Dcf39 => 139_000,
            Self::Dcf49 => 129_100,
            Self::Hga22 => 135_600,
            Self::Ddh47 => 147_300,
            Self::Ddk2 => 4_583_000,
            Self::Ddh7 => 7_646_000,
            Self::Ddk9 => 10_100_800,
            Self::Ddh9 => 11_039_000,
            Self::Ddh8 => 14_467_300,
            Self::Als162 => 162_000,
            Self::Eczas225 => 225_000,
            Self::Dsc2187 => 2_187_500,
            Self::Dsc4207 => 4_207_500,
            Self::Dsc6312 => 6_312_000,
            Self::Dsc8414 => 8_414_500,
            Self::Dsc12577 => 12_577_000,
            Self::Dsc16804 => 16_804_500,
            _ => return None,
        })
    }

    pub const fn is_freedv(self) -> bool {
        matches!(self, Self::FreeDv700d | Self::FreeDv1600)
    }

    pub const fn uses_drm_iq(self) -> bool {
        self.drm_capture_mode().is_some()
    }

    pub const fn is_drm_hf(self) -> bool {
        matches!(self, Self::DrmHf | Self::DrmA)
    }

    pub const fn drm_capture_mode(self) -> Option<Self> {
        match self {
            Self::DrmHf | Self::DrmA | Self::DrmVhf => Some(self),
            _ => None,
        }
    }

    pub fn next_js8(self) -> Option<Self> {
        match self {
            Self::Js8 => Some(Self::Js8Fast),
            Self::Js8Fast => Some(Self::Js8Turbo),
            Self::Js8Turbo => Some(Self::Js8Slow),
            Self::Js8Slow => Some(Self::Js8),
            _ => None,
        }
    }

    pub fn timed_history_words(self) -> usize {
        if self == Self::Ft2 { 2 * TIMED_HISTORY_WORDS } else { TIMED_HISTORY_WORDS }
    }

    pub fn ft_mode(self) -> Option<crate::lionel_ft8::FtMode> {
        use crate::lionel_ft8::FtMode;
        match self {
            Self::Ft8 => Some(FtMode::Ft8),
            Self::Ft4 => Some(FtMode::Ft4),
            Self::Ft2 => Some(FtMode::Ft2),
            _ => None,
        }
    }

    pub fn timed_state_words(self) -> Option<usize> {
        Some(match self {
            Self::Ft8 => crate::lionel_ft8::Decoder::workspace_words(),
            Self::Ft2 => crate::lionel_ft8::Decoder::ft2_workspace_words(),
            Self::Ft4 => crate::lionel_ft8::Decoder::ft4_workspace_words(),
            Self::Js8 | Self::Js8Fast | Self::Js8Turbo | Self::Js8Slow => crate::lionel_ft8::Decoder::other_workspace_words(),
            Self::Wspr => crate::lionel_wspr::Decoder::WORKSPACE_WORDS,
            Self::Fst4w => crate::lionel_fst4w::Decoder::WORKSPACE_WORDS,
            _ => return None,
        })
    }

    pub const fn uses_message_history(self) -> bool {
        matches!(self, Self::Ft8 | Self::Ft2 | Self::Ft4 | Self::Wspr)
    }

    pub const fn timed_audio_allows_lsb(self) -> bool {
        matches!(self, Self::Ft8 | Self::Ft2 | Self::Ft4)
    }

    pub fn slot_period_us(self) -> Option<u64> {
        match self {
            Self::Ft8 | Self::Js8 => Some(15_000_000),
            Self::Js8Fast => Some(10_000_000),
            Self::Js8Turbo => Some(6_000_000),
            Self::Js8Slow => Some(30_000_000),
            Self::Ft4 => Some(7_500_000),
            Self::Ft2 => Some(3_750_000),
            Self::Wspr | Self::Fst4w => Some(120_000_000),
            _ => None,
        }
    }

    /// Slot of the sample block, relative to an observed RTC second edge.
    /// Capture can precede that edge when an audio block is queued.
    pub fn utc_slot(self, utc_second: u32, edge_us: u64, sample_us: u64) -> Option<u64> {
        self.utc_slot_position(utc_second, edge_us, sample_us).map(|(slot, _)| slot)
    }

    /// Slot number and elapsed microseconds at the first available audio block.
    pub fn utc_slot_position(self, utc_second: u32, edge_us: u64, sample_us: u64) -> Option<(u64, u32)> {
        let period = self.slot_period_us()?;
        let utc = Self::utc_time_us(utc_second, edge_us, sample_us);
        Some((utc / period, (utc % period) as u32))
    }

    /// Elapsed percentage of the current UTC slot. Update about once per
    /// second while keeping the slot boundaries used by capture.
    pub fn cycle_percent(self, utc_second: u32, edge_us: u64, now_us: u64) -> Option<u8> {
        let period = self.slot_period_us()?;
        let phase = Self::utc_time_us(utc_second, edge_us, now_us) % period;
        let steps = (period / 1_000_000).min(100);
        Some((phase * steps / period * 100 / steps) as u8)
    }

    fn utc_time_us(utc_second: u32, edge_us: u64, sample_us: u64) -> u64 {
        let relative = sample_us as i64 - edge_us as i64;
        let timestamp = i64::from(utc_second) * 1_000_000 + relative;
        timestamp.rem_euclid(86_400_000_000) as u64
    }
}

pub const MAX_SLOT_MESSAGES: usize = 96;

/// Signed arrival time relative to the normal waveform start on Lionel's UTC clock.
/// Positive values mean late arrival. Use the actual replay/padding length even
/// when joining a slot late or starting with only the short internal history.
pub fn nominal_start_in_capture_ms(kind: DecoderKind, phase_us: u32, prefix_samples: usize) -> i32 {
    let tx_delay = match kind {
        DecoderKind::Ft4 => 300,
        DecoderKind::Ft2 => 100,
        DecoderKind::Ft8 | DecoderKind::Js8 | DecoderKind::Js8Slow => 500,
        DecoderKind::Js8Fast => 200,
        DecoderKind::Js8Turbo => 100,
        DecoderKind::Wspr | DecoderKind::Fst4w => 1000,
        _ => unreachable!(),
    };
    tx_delay + (prefix_samples as i32 * 1000 / 12_000) - (phase_us / 1000) as i32
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SlotStats {
    pub count: u8,
    pub peak: u8,
    pub offset_tenths: Option<i16>,
}

/// Take the middle of three, or a trimmed mean for busier slots. Keep both
/// observations when there are too few to identify an extreme.
pub fn slot_stats(starts: impl Iterator<Item = i16>, nominal_ms: i32) -> SlotStats {
    let mut times: heapless::Vec<i16, MAX_SLOT_MESSAGES> = starts.collect();
    times.sort_unstable();
    let n = times.len();
    let trim = if n >= 3 { (n / 10).max(1) } else { 0 };
    let kept = &times[trim..n - trim];
    let offset_tenths = if kept.is_empty() { None } else {
        let sum: i32 = kept.iter().map(|&t| i32::from(t) - nominal_ms).sum();
        let denominator = kept.len() as i32 * 100;
        Some(((sum + sum.signum() * (denominator / 2)) / denominator) as i16)
    };
    SlotStats { count: n as u8, peak: n as u8, offset_tenths }
}

/// Latest search statistics and high-water count for this decoder visit.
pub struct LastSlotCount {
    kind: Option<DecoderKind>,
    last: Option<SlotStats>,
}

impl LastSlotCount {
    pub const fn new() -> Self {
        Self { kind: None, last: None }
    }

    pub fn select(&mut self, kind: Option<DecoderKind>) -> Option<SlotStats> {
        if self.kind != kind {
            self.kind = kind;
            self.last = None;
        }
        self.last
    }

    pub fn update(&mut self, kind: DecoderKind, mut stats: SlotStats) {
        if self.kind == Some(kind) {
            stats.peak = self.last.map_or(stats.count, |last| last.peak.max(stats.count));
            self.last = Some(stats);
        }
    }
}

/// Tune a named station for its decoder or audio monitor.
pub fn station_receiver_settings(
    mut settings: crate::lionel::Settings,
    kind: DecoderKind,
) -> Option<crate::lionel::Settings> {
    use crate::lionel::Mode;
    if kind == DecoderKind::Cw && settings.mode != Mode::Cw {
        settings.mode = Mode::Cw;
        return Some(settings);
    }
    if kind.is_freedv() && !matches!(settings.mode, Mode::Usb | Mode::Lsb) {
        settings.mode = Mode::Usb;
        return Some(settings);
    }
    if matches!(kind, DecoderKind::Dmr | DecoderKind::Dpmr) {
        settings.mode = Mode::Nfm;
        return Some(settings);
    }
    let carrier = kind.station_frequency()?;
    match kind {
        DecoderKind::Dcf77 | DecoderKind::Eczas225 => {
            settings.frequency = carrier;
            settings.mode = Mode::Am;
        }
        DecoderKind::Als162 => {
            settings.frequency = carrier;
            settings.mode = Mode::Nfm;
        }
        _ => {
            let offset = if kind.is_efr() {
                // The 340 Hz EFR tones fall at 1000 and 1340 Hz.
                1_170
            } else if kind.is_dsc() {
                crate::lionel_dsc::CENTER_HZ
            } else {
                crate::lionel_rtty::CENTER_HZ
            };
            settings.frequency = carrier - offset;
            settings.mode = Mode::Usb;
        }
    }
    Some(settings)
}

/// Restore tuning while keeping the current antenna selection and volume.
pub fn restore_station_settings(
    mut current: crate::lionel::Settings,
    original: crate::lionel::Settings,
) -> crate::lionel::Settings {
    current.frequency = original.frequency;
    current.mode = original.mode;
    current
}

pub const BLOCK_SAMPLES: usize = 64;
#[derive(Clone, Copy, Debug)]
pub struct AudioBlock {
    pub generation: u32,
    pub sample_index: u32,
    pub sample_rate: u32,
    pub frequency_hz: u32,
    pub mode: crate::lionel::Mode,
    /// Monotonic source-block read time. For RDS this is the reconstructed
    /// acquisition time of the last MPX sample in this message.
    pub capture_read_us: u64,
    pub len: u8,
    pub samples: [i16; BLOCK_SAMPLES],
}

/// Checks the ordered stream before handing it to a future algorithm.
#[derive(Default)]
pub struct StreamTracker {
    generation: Option<u32>,
    next_index: u32,
}
impl StreamTracker {
    /// Returns false on a new stream or missing samples; the decoder must reset.
    pub fn accept(&mut self, block: &AudioBlock) -> bool {
        let continuous =
            self.generation == Some(block.generation) && self.next_index == block.sample_index;
        self.generation = Some(block.generation);
        self.next_index = block.sample_index.wrapping_add(u32::from(block.len));
        continuous
    }
}

/// The worker owns formatting; core 0 displays the bounded UTF-8 result.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DecoderResult {
    pub generation: u32,
    pub kind: DecoderKind,
    pub page: u8,
    pub page_count: u8,
    pub text: String<96>,
}
impl DecoderResult {
    pub fn received_message(
        generation: u32,
        kind: DecoderKind,
        slot: u64,
        message: &crate::lionel_ft8::Message,
    ) -> Self {
        use core::fmt::Write;
        let mut text = String::new();
        if let Some(period) = kind.slot_period_us() {
            let sec = slot * period / 1_000_000;
            let _ = write!(text, "{:02}:{:02}:{:02}\t", sec / 3600, sec / 60 % 60, sec % 60);
        }
        let _ = text.push_str(&message.text);
        if let Some(snr) = message.snr_db {
            let _ = write!(text, "\t{snr:+} dB");
        }
        // A received line belongs in the history rather than a replaceable page.
        Self { generation, kind, page: 0, page_count: 0, text }
    }

    pub fn history_text(&self) -> Option<&str> {
        (self.kind.uses_message_history() && self.page_count == 0).then_some(self.text.as_str())
    }

    pub fn placeholder(generation: u32, kind: DecoderKind) -> Self {
        let mut text = String::new();
        let _ = text.push_str(match kind {
            DecoderKind::Rds => "SEARCHING RDS",
            DecoderKind::Dcf77 | DecoderKind::Dcf39 | DecoderKind::Dcf49
            | DecoderKind::Hga22 | DecoderKind::Als162 => {
                "SEARCHING  PACKETS 0"
            }
            DecoderKind::Eczas225 => "AM MONITOR\nTUNE ONLY",
            DecoderKind::Ddh47 | DecoderKind::Ddk2 | DecoderKind::Ddh7
            | DecoderKind::Ddk9 | DecoderKind::Ddh9 | DecoderKind::Ddh8 => "LISTENING FOR RTTY",
            DecoderKind::Ft8 | DecoderKind::Ft2 | DecoderKind::Ft4 | DecoderKind::Wspr => "STARTING AUDIO",
            DecoderKind::Fst4w => "WAITING FOR UTC SLOT",
            DecoderKind::Cw => "LISTENING FOR CW",
            DecoderKind::CwDemo => "STARTING CW DEMO",
            DecoderKind::DrmHf => "SEARCHING DRM",
            DecoderKind::DrmA => "SEARCHING WIDE DRM",
            DecoderKind::DrmVhf => "SEARCHING MODE E",
            DecoderKind::Mt63 => "SEARCHING MT63",
            DecoderKind::Sitor => "SEARCHING SITOR-B",
            DecoderKind::Js8 | DecoderKind::Js8Fast | DecoderKind::Js8Turbo | DecoderKind::Js8Slow => "WAITING FOR UTC SLOT",
            DecoderKind::FreeDv700d | DecoderKind::FreeDv1600 => "SEARCHING FREEDV",
            DecoderKind::AudioSpectrum | DecoderKind::Spectrum => "MEASURING",
            DecoderKind::Dmr => "SEARCHING DMR",
            DecoderKind::Dpmr => "SEARCHING dPMR",
            DecoderKind::Dsc2187 | DecoderKind::Dsc4207 | DecoderKind::Dsc6312
            | DecoderKind::Dsc8414 | DecoderKind::Dsc12577 | DecoderKind::Dsc16804 => "LISTENING FOR DSC",
        });
        Self {
            generation,
            kind,
            page: 0,
            page_count: if kind == DecoderKind::Rds {
                crate::lionel_rds::PAGE_COUNT
            } else {
                1
            },
            text,
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    #[test]
    fn ft4_cutoff_preserves_preroll_with_and_without_psram() {
        let start = 100_000_000;
        for (samples, grace) in [(12_000, 0), (72_000, 5_000_000), (84_000, 6_000_000), (96_000, 6_000_000)] {
            assert_eq!(ft4_handover_us(samples), grace);
            for (shift, phase) in [(0, 6_224_000), (0, 7_499_000), (7_500_000, 300_000)] {
                let capture = start + shift + u64::from(phase);
                assert_eq!(ft4_deadline_us(samples, capture, phase, shift == 0),
                           start + 7_300_000 + u64::from(grace));
            }
        }
        assert_eq!(ft4_deadline_us(0, 0, 0, false), 0);
    }

    #[test]
    fn ft8_extra_stops_at_the_same_utc_edge_even_if_capture_runs_late() {
        let window = Ft8SearchWindow::new(FT8_EXTRA_HISTORY, true);
        let edge = 50_000_000;
        for (now, phase, same_slot) in [(63_560_000, 13_560_000, true),
            (64_600_000, 14_500_000, true), (65_300_000, 300_000, false)] {
            let capture = edge + u64::from(phase) + if same_slot { 0 } else { 15_000_000 };
            assert_eq!(window.deadline(now, capture, phase, same_slot), 78_250_000);
        }
        assert!(window.deadline(78_350_000, 78_350_000, 13_350_000, false) < 78_350_000);
        assert!(window.handover_phase_us > 13_250_000);
        let deep = Ft8SearchWindow::new(FT8_EXTRA_HISTORY, false);
        assert_eq!(deep.deadline(edge, edge, 0, true), edge + 11_750_000);
        let small = Ft8SearchWindow::new(2 * TIMED_HISTORY_SAMPLES, true);
        assert_eq!(small.deadline(edge, edge, 0, false), edge + 1_600_000);
    }

    #[test]
    fn synchronous_search_preserves_next_slot_preroll_across_block_boundaries() {
        let mut pcm = [0; TIMED_HISTORY_SAMPLES];
        let mut history = TimedHistory::Linear(&mut pcm);
        let (mut head, mut retained) = (0, 0);
        // The last 17 samples of the capture block precede the 56 blocks
        // that arrived while WSPR was searching on the receiver.
        let end = TIMED_HISTORY_SAMPLES + 17 + 56 * BLOCK_SAMPLES;
        for i in 0..end {
            history.append(&mut head, &mut retained, i as i16);
        }
        assert_eq!(timed_replay_samples(0, retained), (0, TIMED_HISTORY_SAMPLES));
        for i in 0..retained {
            assert_eq!(history.read((head + i) % retained), (end - retained + i) as i16);
        }
    }

    #[test]
    fn ft8_history_compands_extremes_and_retains_the_next_slot() {
        let mut bytes = std::vec![0u8; 2 * TIMED_HISTORY_SAMPLES];
        let mut history = TimedHistory::Ft8(&mut bytes);
        let mut previous = i16::MIN;
        for value in i16::MIN..=i16::MAX {
            history.write(0, value);
            let restored = history.read(0);
            assert!(restored >= previous);
            // Half a quantizer step, including the mu-law bias.
            assert!(u32::from(restored.abs_diff(value)) <= (u32::from(value.unsigned_abs()) + 132) / 32);
            previous = restored;
        }
        history.write(0, 0);
        assert_eq!(history.read(0), 0);
        // Even when the previous scan uses all of its 1.6 second grace
        // period, the ring contains every sample since the UTC boundary.
        let (padding, replay) = timed_replay_samples(1_600_000, history.len());
        assert_eq!((padding, replay), (7_200, 24_000));
        assert!(padding <= TIMED_HISTORY_SAMPLES);
    }

    #[test]
    fn ft2_replays_previous_second_and_new_slot_while_finishing_fec() {
        let retained = 2 * TIMED_HISTORY_SAMPLES;
        assert_eq!(timed_replay_samples(0, retained), (0, 12_000));
        assert_eq!(timed_replay_samples(650_000, retained), (0, 19_800));
        assert_eq!(timed_replay_samples(650_000, 6_000), (13_800, 6_000));
        assert_eq!(timed_replay_samples(1_100_000, retained), (1_200, retained));
    }

    #[test]
    fn last_slot_count_includes_empty_completed_searches() {
        let mut count = LastSlotCount::new();
        for kind in [DecoderKind::Ft8, DecoderKind::Ft4, DecoderKind::Ft2, DecoderKind::Wspr, DecoderKind::Fst4w, DecoderKind::Js8] {
            assert_eq!(count.select(Some(kind)), None);
            for (n, peak) in [(0,0), (2,2), (0,2), (0,2), (3,3)] {
                count.update(kind, SlotStats { count: n, ..Default::default() });
                assert_eq!(count.select(Some(kind)), Some(SlotStats { count: n, peak, offset_tenths: None }));
            }
            assert_eq!(count.select(None), None);
            count.update(kind, SlotStats { count: 1, ..Default::default() });
            assert_eq!(count.select(Some(kind)), None);
        }
    }

    #[test]
    fn arrival_time_uses_capture_origin_and_trims_extremes() {
        let nominal = nominal_start_in_capture_ms(DecoderKind::Ft8, 320_000, 15_840);
        assert_eq!(nominal, 1500);
        let dt = |times: &[i16]| slot_stats(times.iter().copied(), nominal).offset_tenths;
        assert_eq!(dt(&[]), None);
        assert_eq!(dt(&[1450]), Some(-1));
        assert_eq!(dt(&[1500, 2000]), Some(3));
        assert_eq!(dt(&[850, 4700, 4680, 4720, 8300]), Some(32));
        assert_eq!(nominal_start_in_capture_ms(DecoderKind::Wspr, 40_000, 12_000), 1960);
    }

    #[test]
    fn stream_boundaries_and_queue_loss_are_detected() {
        let mut block = AudioBlock {
            generation: 9,
            sample_index: 0,
            sample_rate: 12_000,
            frequency_hz: 7_074_000,
            mode: crate::lionel::Mode::Usb,
            capture_read_us: 0,
            len: 64,
            samples: [0; BLOCK_SAMPLES],
        };
        let mut tracker = StreamTracker::default();
        assert!(!tracker.accept(&block));
        block.sample_index = 64;
        assert!(tracker.accept(&block));
        block.sample_index = 192;
        assert!(!tracker.accept(&block));
        block.generation += 8;
        block.sample_index = 0;
        assert!(!tracker.accept(&block));
    }
    #[test]
    fn time_receivers_preserve_the_user_selection_and_expected_tuning() {
        use crate::controls::RfInput;
        let s = crate::lionel::Settings::default();
        let dcf = station_receiver_settings(s, DecoderKind::Dcf77).unwrap();
        assert_eq!(
            (dcf.frequency, dcf.mode, dcf.rf_input),
            (77_500, crate::lionel::Mode::Am, 2)
        );
        let efr = station_receiver_settings(s, DecoderKind::Dcf39).unwrap();
        assert_eq!(
            (efr.frequency, efr.mode, efr.rf_input),
            (137_830, crate::lionel::Mode::Usb, 2)
        );
        let changed = crate::lionel::Settings { volume: 15, rf_input: RfInput::Vhf as u8, ..dcf };
        let restored = restore_station_settings(changed, s);
        assert_eq!(
            (
                restored.frequency,
                restored.mode,
                restored.rf_input,
                restored.volume
            ),
            (s.frequency, s.mode, changed.rf_input, 15)
        );
        assert!(station_receiver_settings(s, DecoderKind::Ft8).is_none());
        for input in [RfInput::Auto, RfInput::Lf, RfInput::Hf, RfInput::Vhf] {
            let selected = crate::lionel::Settings {
                frequency: 14_200_000,
                rf_input: input as u8,
                ..s
            };
            for kind in DCF_STATIONS {
                let tuned = station_receiver_settings(selected, kind).unwrap();
                assert_eq!(tuned.controls().input, input);
                assert_eq!(restore_station_settings(tuned, selected), selected);
            }
        }
    }

    #[test]
    fn each_station_has_a_valid_receiver_profile() {
        use crate::lionel::{Mode, Receiver, Settings};
        use DecoderKind::*;
        let original = Settings { frequency: 7_240_000, rf_input: 0, ..Settings::default() };
        let mut receiver = Receiver::default();
        for (kind, dial, mode) in [
            (Dcf77, 77_500, Mode::Am),
            (Dcf39, 137_830, Mode::Usb),
            (Dcf49, 127_930, Mode::Usb),
            (Hga22, 134_430, Mode::Usb),
            (Als162, 162_000, Mode::Nfm),
            (Eczas225, 225_000, Mode::Am),
            (Ddh47, 145_800, Mode::Usb),
            (Ddk2, 4_581_500, Mode::Usb),
            (Ddh7, 7_644_500, Mode::Usb),
            (Ddk9, 10_099_300, Mode::Usb),
            (Ddh9, 11_037_500, Mode::Usb),
            (Ddh8, 14_465_800, Mode::Usb),
        ] {
            let tuned = station_receiver_settings(original, kind).unwrap();
            assert_eq!((tuned.frequency, tuned.mode, tuned.rf_input), (dial, mode, original.rf_input));
            assert!(receiver.prepare(tuned), "{kind:?}");
            receiver.finish(true);
        }
    }
    #[test]
    fn timed_decoder_states_and_history_fit_the_sram_reserve() {
        use core::mem::MaybeUninit;

        let mut arena = std::vec![MaybeUninit::uninit(); 234 * 1024 / size_of::<u64>()];
        for kind in [
            DecoderKind::Ft8,
            DecoderKind::Ft4,
            DecoderKind::Wspr,
            DecoderKind::Fst4w,
            DecoderKind::Js8,
        ] {
            let words = kind.timed_state_words().unwrap();
            let backend = &mut arena[kind.timed_history_words()..][..words];
            let initialized = match kind {
                DecoderKind::Ft8 | DecoderKind::Ft4 => {
                    crate::lionel_ft8::Decoder::new(backend, kind == DecoderKind::Ft4).is_some()
                }
                DecoderKind::Wspr => crate::lionel_wspr::Decoder::new(backend).is_some(),
                DecoderKind::Fst4w => crate::lionel_fst4w::Decoder::new(backend).is_some(),
                DecoderKind::Js8 => crate::lionel_js8::Decoder::new(backend).is_some(),
                _ => unreachable!(),
            };
            assert!(initialized, "{kind:?}");
        }
    }

    #[test]
    fn timed_modes_follow_utc_edges_with_queued_samples() {
        let edge = 42_000_000;
        assert_eq!(DecoderKind::Ft4.utc_slot(7, edge, edge + 499_999), Some(0));
        assert_eq!(DecoderKind::Ft4.utc_slot(7, edge, edge + 500_000), Some(1));
        assert_eq!(DecoderKind::Ft4.utc_slot(15, edge, edge - 1), Some(1));
        assert_eq!(DecoderKind::Ft4.utc_slot(15, edge, edge), Some(2));
        assert_eq!(DecoderKind::Wspr.utc_slot(60, edge, edge), Some(0));
        assert_eq!(DecoderKind::Wspr.utc_slot(120, edge, edge), Some(1));
        assert_eq!(DecoderKind::Wspr.utc_slot(0, edge, edge - 1), Some(719));
        assert_eq!(DecoderKind::Ft4.utc_slot_position(7, edge, edge + 875_000), Some((1, 375_000)));
        assert_eq!(DecoderKind::Wspr.utc_slot_position(0, edge, edge - 1), Some((719, 119_999_999)));
    }

    #[test]
    fn cycle_progress_follows_the_same_utc_boundaries_as_capture() {
        let edge = 42_000_000;
        for (kind, half_slot_us, halfway) in [
            (DecoderKind::Ft8, 7_500_000, 46),
            (DecoderKind::Ft4, 3_750_000, 42),
            (DecoderKind::Wspr, 60_000_000, 50),
            (DecoderKind::Fst4w, 60_000_000, 50),
            (DecoderKind::Js8, 7_500_000, 46),
        ] {
            assert_eq!(kind.cycle_percent(0, edge, edge), Some(0));
            assert_eq!(kind.cycle_percent(0, edge, edge + 999_999), Some(0));
            assert_eq!(kind.cycle_percent(0, edge, edge + half_slot_us), Some(halfway));
            assert!(kind.cycle_percent(0, edge, edge - 1).unwrap() >= 85);
            assert_eq!(kind.cycle_percent(0, edge, edge + 2 * half_slot_us), Some(0));
        }
        assert_eq!(DecoderKind::Ft4.cycle_percent(7, edge, edge + 500_000), Some(0));
    }

    #[test]
    fn selections_and_placeholder_are_unambiguous() {
        for code in 1..=7 {
            assert_eq!(DecoderKind::from_code(code).unwrap() as u32, code);
        }
        assert_eq!(DecoderKind::from_code(0), None);
        assert!(
            DecoderResult::placeholder(7, DecoderKind::Rds)
                .text
                .contains("SEARCHING")
        );
    }
}
