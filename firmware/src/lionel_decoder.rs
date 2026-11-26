//! Bounded messages exchanged between the receiver and a future decoder on core 1.
//! Samples are signed mono PCM before speaker volume/mute. A stream generation
//! changes on selection or receiver restart; sequence counts samples, including
//! those dropped when the bounded queue is full.
use heapless::String;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum DecoderKind {
    Ft8 = 1,
    Dcf77 = 2,
    Dcf138 = 3,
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
    FmAnalysis = 15,
    DrmSpectrumB = 16,
    DrmSpectrumE = 17,
    DrmInfoB = 18,
    DrmInfoE = 19,
}
impl DecoderKind {
    pub fn from_code(code: u32) -> Option<Self> {
        match code {
            1 => Some(Self::Ft8),
            2 => Some(Self::Dcf77),
            3 => Some(Self::Dcf138),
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
            15 => Some(Self::FmAnalysis),
            16 => Some(Self::DrmSpectrumB),
            17 => Some(Self::DrmSpectrumE),
            18 => Some(Self::DrmInfoB),
            19 => Some(Self::DrmInfoE),
            _ => None,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            Self::Ft8 => "FT8",
            Self::Dcf77 => "DCF-77",
            Self::Dcf138 => "DCF-138",
            Self::Rds => "RDS",
            Self::Cw => "CW TEXT",
            Self::Ft4 => "FT4",
            Self::Wspr => "WSPR",
            Self::DrmHf => "HF DRM",
            Self::Fst4w => "FST4W-120",
            Self::DrmVhf => "VHF DRM",
            Self::Sitor => "SITOR-B",
            Self::Js8 => "JS8 NORMAL",
            Self::FreeDv700d => "FREEDV 700D",
            Self::FreeDv1600 => "FREEDV 1600",
            Self::FmAnalysis => "FM ANALYSIS",
            Self::DrmSpectrumB => "DRM B SPECTRUM",
            Self::DrmSpectrumE => "DRM E SPECTRUM",
            Self::DrmInfoB => "DRM B STATION INFO",
            Self::DrmInfoE => "DRM E STATION INFO",
        }
    }

    pub const fn is_freedv(self) -> bool {
        matches!(self, Self::FreeDv700d | Self::FreeDv1600)
    }

    pub const fn uses_drm_iq(self) -> bool {
        self.drm_capture_mode().is_some()
    }

    pub const fn drm_capture_mode(self) -> Option<Self> {
        match self {
            Self::DrmHf | Self::DrmSpectrumB | Self::DrmInfoB => Some(Self::DrmHf),
            Self::DrmVhf | Self::DrmSpectrumE | Self::DrmInfoE => Some(Self::DrmVhf),
            _ => None,
        }
    }

    pub const fn drm_spectrum_profile(self) -> Option<crate::lionel_analyzer::SpectrumProfile> {
        use crate::lionel_analyzer::SpectrumProfile;
        match self {
            Self::DrmSpectrumB => Some(SpectrumProfile::B),
            Self::DrmSpectrumE => Some(SpectrumProfile::E),
            _ => None,
        }
    }

    pub fn slot_period_us(self) -> Option<u64> {
        match self {
            Self::Ft8 | Self::Js8 => Some(15_000_000),
            Self::Ft4 => Some(7_500_000),
            Self::Wspr | Self::Fst4w => Some(120_000_000),
            _ => None,
        }
    }

    /// Slot of the sample block, relative to an observed RTC second edge.
    /// Capture can precede that edge when an audio block is queued.
    pub fn utc_slot(self, utc_second: u32, edge_us: u64, sample_us: u64) -> Option<u64> {
        let period = self.slot_period_us()? as i64;
        let relative = sample_us as i64 - edge_us as i64;
        let timestamp = i64::from(utc_second) * 1_000_000 + relative;
        Some((timestamp.rem_euclid(86_400_000_000) / period) as u64)
    }
}

/// Temporary receiver configuration for the two time services. DCF-138
/// denotes the DCF39 service, nominally 139 kHz (tones 138830/139170 Hz).
pub fn time_receiver_settings(
    mut settings: crate::lionel::Settings,
    kind: DecoderKind,
) -> Option<crate::lionel::Settings> {
    use crate::lionel::Mode;
    // Freeze the current physical input before changing frequency. Auto routing
    // otherwise selects LF as soon as a time-service frequency is applied.
    let input = settings.controls().input.actual(settings.frequency);
    match kind {
        DecoderKind::Dcf77 => {
            settings.frequency = 77_500;
            settings.mode = Mode::Am;
        }
        DecoderKind::Dcf138 => {
            settings.frequency = 137_830;
            settings.mode = Mode::Usb;
        }
        _ => return None,
    }
    settings.rf_input = input as u8;
    Some(settings)
}

/// Restore the fields changed for time reception, preserving unrelated edits.
pub fn restore_time_settings(
    mut current: crate::lionel::Settings,
    original: crate::lionel::Settings,
) -> crate::lionel::Settings {
    current.frequency = original.frequency;
    current.mode = original.mode;
    current.rf_input = original.rf_input;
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
    /// Monotonic time when the source IQ block was read, not a precise
    /// per-sample UTC timestamp. FT8 will need measured clock alignment.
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
    pub fn placeholder(generation: u32, kind: DecoderKind) -> Self {
        let mut text = String::new();
        let _ = text.push_str(match kind {
            DecoderKind::Rds => "SEARCHING RDS",
            DecoderKind::Dcf77 | DecoderKind::Dcf138 => "SEARCHING  PACKETS 0",
            DecoderKind::Ft8 | DecoderKind::Ft4 | DecoderKind::Wspr | DecoderKind::Fst4w => {
                "WAITING FOR UTC SLOT"
            }
            DecoderKind::Cw => "LISTENING FOR CW",
            DecoderKind::DrmHf => "SEARCHING DRM",
            DecoderKind::DrmVhf => "SEARCHING MODE E",
            DecoderKind::Sitor => "SEARCHING SITOR-B",
            DecoderKind::Js8 => "WAITING FOR UTC SLOT",
            DecoderKind::FreeDv700d | DecoderKind::FreeDv1600 => "SEARCHING FREEDV",
            DecoderKind::FmAnalysis | DecoderKind::DrmSpectrumB | DecoderKind::DrmSpectrumE
            | DecoderKind::DrmInfoB | DecoderKind::DrmInfoE => "MEASURING",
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
    use super::*;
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
    fn time_receivers_preserve_physical_input_and_expected_tuning() {
        let s = crate::lionel::Settings::default();
        let dcf = time_receiver_settings(s, DecoderKind::Dcf77).unwrap();
        assert_eq!(
            (dcf.frequency, dcf.mode, dcf.rf_input),
            (77_500, crate::lionel::Mode::Am, 2)
        );
        let efr = time_receiver_settings(s, DecoderKind::Dcf138).unwrap();
        assert_eq!(
            (efr.frequency, efr.mode, efr.rf_input),
            (137_830, crate::lionel::Mode::Usb, 2)
        );
        let changed = crate::lionel::Settings { volume: 15, ..dcf };
        let restored = restore_time_settings(changed, s);
        assert_eq!(
            (
                restored.frequency,
                restored.mode,
                restored.rf_input,
                restored.volume
            ),
            (s.frequency, s.mode, s.rf_input, 15)
        );
        assert!(time_receiver_settings(s, DecoderKind::Ft8).is_none());
        for (frequency, expected_input) in [(100_000, 1), (14_200_000, 2), (100_000_000, 3)] {
            let auto = crate::lionel::Settings {
                frequency,
                rf_input: 0,
                ..s
            };
            for kind in [DecoderKind::Dcf77, DecoderKind::Dcf138] {
                let tuned = time_receiver_settings(auto, kind).unwrap();
                assert_eq!(tuned.rf_input, expected_input);
                assert_eq!(restore_time_settings(tuned, auto).rf_input, 0);
            }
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
