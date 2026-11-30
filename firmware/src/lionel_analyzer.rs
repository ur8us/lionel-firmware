//! Signal measurements from the receiver's pre-de-emphasis FM multiplex and DRM I/Q.

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct FmReport {
    pub positive_hz: u32,
    pub negative_hz: u32,
    pub rms_hz: u32,
    pub center_hz: i32,
    pub pilot_hz: u32,
    pub stereo_rms_hz: u32,
    pub residual_38_hz: u32,
    /// Equivalent peak deviation for the IEC 62106-1 RDS reference.
    pub rds_injection_hz: u32,
    /// Post-de-emphasis audio RMS for each channel in tenths of a dBFS.
    pub audio_dbfs: [i16; 2],
    pub stereo: bool,
}

const FM_RATE: f32 = 160_000.0;
const FM_SLICE: u32 = 1_600;
const FM_REPORT_SLICES: u32 = 25;
pub(crate) const FM_REFERENCE_DEVIATION_HZ: u32 = 75_000;
pub(crate) const ENVELOPE_COLUMNS: usize = 480;
pub(crate) const ENVELOPE_SECONDS: usize = 60;
pub(crate) const ENVELOPE_MAX_PERCENT: u8 = 100;
pub(crate) const EMPTY_ENVELOPE_COLUMN: u8 = u8::MAX;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EnvelopeTrace {
    pub(crate) levels: [u8; ENVELOPE_COLUMNS],
    pub(crate) next: usize,
}

impl EnvelopeTrace {
    pub const fn new() -> Self {
        Self { levels: [EMPTY_ENVELOPE_COLUMN; ENVELOPE_COLUMNS], next: 0 }
    }

    pub fn push(&mut self, peak: u16) {
        let percent = (u32::from(peak) * u32::from(ENVELOPE_MAX_PERCENT) + 16_384) / 32_768;
        self.levels[self.next] = percent.min(u32::from(ENVELOPE_MAX_PERCENT)) as u8;
        self.next = (self.next + 1) % ENVELOPE_COLUMNS;
    }
}

impl Default for EnvelopeTrace {
    fn default() -> Self { Self::new() }
}

/// Peak detector for the receiver's 48 ksps L+R audio.
#[derive(Default)]
pub struct EnvelopeSampler {
    filled: usize,
    peak: u16,
}

impl EnvelopeSampler {
    pub fn push(&mut self, mut samples: &[i16], mut emit: impl FnMut(u16)) {
        const WINDOW: usize = 48_000 * ENVELOPE_SECONDS / ENVELOPE_COLUMNS;
        while !samples.is_empty() {
            let (head, tail) = samples.split_at(samples.len().min(WINDOW - self.filled));
            self.peak = head.iter().fold(self.peak, |peak, &sample| peak.max(sample.unsigned_abs()));
            self.filled += head.len();
            if self.filled == WINDOW {
                emit(core::mem::take(&mut self.peak));
                self.filled = 0;
            }
            samples = tail;
        }
    }
}

const DEVIATION_HZ: f32 = FM_REFERENCE_DEVIATION_HZ as f32;
// Transfer gains through the 240 ksps discriminator and MPX resampler.
const PILOT_GAIN: f32 = 0.974_544;
const STEREO_GAIN: f32 = 0.901_347;
// RMS gain at the IEC reference's two sidebands through the discriminator,
// MPX resampler, and RDS bandpass. Each sideband is half the peak injection.
const RDS_RMS_TO_INJECTION: f32 = 2.0 / 0.743_032;
const TAU: f32 = core::f32::consts::TAU;
type Pair = (f32, f32);

fn power((i, q): Pair) -> f32 {
    i * i + q * q
}

struct Tone {
    cos: f32,
    sin: f32,
    z1: f32,
    z2: f32,
}

impl Tone {
    fn new(hz: f32) -> Self {
        let angle = TAU * hz / FM_RATE;
        Self {
            cos: libm::cosf(angle),
            sin: libm::sinf(angle),
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[inline]
    fn push(&mut self, sample: f32) {
        let state = sample + (2.0 * self.cos) * self.z1 - self.z2;
        self.z2 = self.z1;
        self.z1 = state;
    }

    fn finish(&mut self) -> Pair {
        // The window contains a whole number of cycles for all test bins.
        let scale = 2.0 / FM_SLICE as f32;
        let value = (
            (self.cos * self.z1 - self.z2) * scale,
            self.sin * self.z1 * scale,
        );
        self.z1 = 0.0;
        self.z2 = 0.0;
        value
    }
}

#[derive(Clone, Copy)]
struct Band {
    b0: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Band {
    fn new(center: f32, width: f32) -> Self {
        let angle = TAU * center / FM_RATE;
        let alpha = libm::tanf(core::f32::consts::PI * width / FM_RATE);
        let scale = 1.0 / (1.0 + alpha);
        Self {
            b0: alpha * scale,
            a1: -2.0 * libm::cosf(angle) * scale,
            a2: (1.0 - alpha) * scale,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    #[inline]
    fn push(&mut self, input: f32) -> f32 {
        let output = self.b0 * (input - self.x2) - self.a1 * self.y1 - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = input;
        self.y2 = self.y1;
        self.y1 = output;
        output
    }
}

#[derive(Clone, Copy)]
struct Biquad {
    coefficients: [f32; 5],
    z1: f32,
    z2: f32,
}

impl Biquad {
    const fn new(coefficients: [f32; 5]) -> Self {
        Self { coefficients, z1: 0.0, z2: 0.0 }
    }

    #[inline]
    fn push(&mut self, sample: f32) -> f32 {
        let [b0, b1, b2, a1, a2] = self.coefficients;
        let out = b0 * sample + self.z1;
        self.z1 = b1 * sample - a1 * out + self.z2;
        self.z2 = b2 * sample - a2 * out;
        out
    }
}

// 160 ksps, 0.1 dB ripple and 65 dB stopband. The elliptic response rejects
// stereo leakage at 37–39 kHz that previously raised the RDS meter's floor.
const RDS_FILTER: [Biquad; 4] = [
    Biquad::new([0.000_985_506_4, -0.000_507_131_7, 0.000_985_506_4, 1.099_961_6, 0.881_108_9]),
    Biquad::new([1.0, 1.875_546_2, 1.0, 1.239_86, 0.888_968_5]),
    Biquad::new([1.0, 0.504_857_4, 1.0, 1.037_720_8, 0.950_394_3]),
    Biquad::new([1.0, 1.666_110_9, 1.0, 1.366_239_7, 0.957_874_95]),
];

// 160 ksps elliptic low-pass. Keep 0–15 kHz within 0.1 dB and suppress
// MPX components from 19 kHz up by at least 68 dB before decimation.
const AUDIO_FILTER: [Biquad; 4] = [
    Biquad::new([0.001_253_881_6, 0.001_046_433_8, 0.001_253_881_6, -1.543_469_2, 0.613_390_8]),
    Biquad::new([1.0, -0.975_093_5, 1.0, -1.560_133_8, 0.734_810_2]),
    Biquad::new([1.0, -1.378_356, 1.0, -1.584_122_8, 0.866_931_56]),
    Biquad::new([1.0, -1.482_478_3, 1.0, -1.618_001_8, 0.961_210_1]),
];
pub const FM_STEREO_RATE: u32 = 160_000 / 3;

struct Stereo {
    reference: Pair,
    phase: u32,
    decimation: u8,
    filter: [[Biquad; AUDIO_FILTER.len()]; 2],
    alpha: f32,
    audio: [f32; 2],
    dc: [f32; 2],
}

impl Stereo {
    fn new(alpha: f32) -> Self {
        Self { reference: (0.0, 0.0), phase: 0, decimation: 0, filter: [AUDIO_FILTER; 2], alpha, audio: [0.0; 2], dc: [0.0; 2] }
    }

    fn synchronize(&mut self, (i, q): Pair) {
        let energy = i * i + q * q;
        self.reference = if energy >= 0.025 * 0.025 {
            let scale = 2.0 / (energy * STEREO_GAIN);
            ((q * q - i * i) * scale, -2.0 * i * q * scale)
        } else {
            (0.0, 0.0)
        };
        // Exactly 380 cycles in a 10 ms pilot correlation window.
        self.phase = 0;
    }

    fn locked(&self) -> bool {
        self.reference != (0.0, 0.0)
    }

    #[inline]
    fn push(&mut self, mpx: f32) -> Option<[f32; 2]> {
        const STEP: u32 = ((38_000u64 << 32) / 160_000) as u32;
        const TABLE: &[i16; 1024] = &crate::dsp_tables::SINE;
        let quadrant = self.phase.wrapping_add(1 << 30);
        let (s, c) = (TABLE[(self.phase >> 22) as usize], TABLE[(quadrant >> 22) as usize]);
        self.phase = self.phase.wrapping_add(STEP);
        let (i, q) = self.reference;
        let carrier = (i * f32::from(s) + q * f32::from(c)) / 32768.0;
        let [sum, diff] = core::array::from_fn(|i| {
            self.filter[i].iter_mut().fold([mpx, mpx * carrier][i], |v, stage| stage.push(v))
        });
        self.decimation += 1;
        if self.decimation < 3 { return None; }
        self.decimation = 0;
        self.audio[0] += self.alpha * (sum + diff - self.audio[0]);
        self.audio[1] += self.alpha * (sum - diff - self.audio[1]);
        // Remove constant carrier offset and leaked 38 kHz carrier from
        // the audio meter and spectra. This is a 20 Hz DC blocker.
        Some(core::array::from_fn(|channel| {
            let delta = self.audio[channel] - self.dc[channel];
            self.dc[channel] += 0.002_353 * delta;
            delta
        }))
    }
}

#[derive(Default)]
struct FmAccum {
    sum: f32,
    sum_squares: f32,
    maximum: f32,
    minimum: f32,
    pilot: f32,
    residual: f32,
    stereo: f32,
    rds: f32,
    audio_power: [f32; 2],
    audio_count: u32,
    stereo_windows: u32,
    windows: u32,
}

/// Measures MPX samples scaled by 1/2 before encoding as signed 16-bit PCM.
pub struct FmAnalyzer {
    tones: [Tone; 2],
    stereo_band: Band,
    rds_band: [Biquad; 4],
    stereo: Stereo,
    latest_audio: Option<(i16, i16)>,
    count: u32,
    total: FmAccum,
}

impl Default for FmAnalyzer {
    fn default() -> Self { Self::new(50) }
}

impl FmAnalyzer {
    pub fn new(deemphasis_us: u8) -> Self {
        let alpha = 1.0 - libm::expf(-1.0 / (160_000.0 / 3.0 * f32::from(deemphasis_us) * 1e-6));
        Self {
            tones: [19_000.0, 38_000.0].map(Tone::new),
            stereo_band: Band::new(38_000.0, 30_000.0),
            rds_band: RDS_FILTER,
            stereo: Stereo::new(alpha),
            latest_audio: None,
            count: 0,
            total: FmAccum::default(),
        }
    }

    pub fn reset(&mut self) {
        self.count = 0;
        self.total = FmAccum::default();
        for tone in &mut self.tones {
            tone.z1 = 0.0;
            tone.z2 = 0.0;
        }
        self.stereo_band = Band::new(38_000.0, 30_000.0);
        self.rds_band = RDS_FILTER;
        self.stereo = Stereo::new(self.stereo.alpha);
        self.latest_audio = None;
    }

    pub fn stereo_sample(&self) -> Option<(i16, i16)> { self.latest_audio }

    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    pub fn push(&mut self, sample: i16) -> Option<FmReport> {
        let value = f32::from(sample) / 16_383.5;
        let total = &mut self.total;
        total.sum += value;
        total.sum_squares += value * value;
        total.maximum = total.maximum.max(value);
        total.minimum = total.minimum.min(value);
        for tone in &mut self.tones {
            tone.push(value);
        }
        let stereo = self.stereo_band.push(value);
        total.stereo += stereo * stereo;
        let rds = self.rds_band.iter_mut().fold(value, |v, stage| stage.push(v));
        total.rds += rds * rds;
        self.latest_audio = self.stereo.push(value).map(|[left, right]| {
            total.audio_power[0] += left * left;
            total.audio_power[1] += right * right;
            total.audio_count += 1;
            ((left * 32768.0) as i16, (right * 32768.0) as i16)
        });
        self.count += 1;
        if self.count < FM_SLICE {
            return None;
        }
        self.count = 0;
        let [pilot, residual] = self.tones.each_mut().map(Tone::finish);
        total.pilot += power(pilot);
        total.residual += power(residual);
        self.stereo.synchronize(pilot);
        total.stereo_windows += u32::from(self.stereo.locked());
        total.windows += 1;
        if total.windows < FM_REPORT_SLICES {
            return None;
        }
        let total = core::mem::take(total);
        let samples = (FM_REPORT_SLICES * FM_SLICE) as f32;
        let windows = FM_REPORT_SLICES as f32;
        let mean = total.sum / samples;
        let hz = |normalized: f32| libm::roundf(normalized.max(0.0) * DEVIATION_HZ) as u32;
        let rms = |sum: f32| hz(libm::sqrtf(sum / samples));
        Some(FmReport {
            positive_hz: hz(total.maximum - mean),
            negative_hz: hz(mean - total.minimum),
            rms_hz: hz(libm::sqrtf((total.sum_squares / samples - mean * mean).max(0.0))),
            center_hz: libm::roundf(mean * DEVIATION_HZ) as i32,
            pilot_hz: hz(libm::sqrtf(total.pilot / windows) / PILOT_GAIN),
            stereo_rms_hz: rms(total.stereo),
            residual_38_hz: hz(libm::sqrtf(total.residual / windows) / STEREO_GAIN),
            rds_injection_hz: hz(RDS_RMS_TO_INJECTION * libm::sqrtf(total.rds / samples)),
            audio_dbfs: total.audio_power.map(|power| {
                libm::roundf(100.0 * libm::log10f((power / total.audio_count as f32).max(1e-9))) as i16
            }),
            stereo: total.stereo_windows > FM_REPORT_SLICES / 2,
        })
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum FmSpectrumView {
    #[default]
    Rf = 1,
    Mpx,
    Audio,
}

impl FmSpectrumView {
    pub const fn from_code(code: u32) -> Option<Self> {
        match code {
            1 => Some(Self::Rf),
            2 => Some(Self::Mpx),
            3 => Some(Self::Audio),
            _ => None,
        }
    }
}

pub const FM_SCOPE_COLUMNS: usize = 480;
pub const FM_AUDIO_COLUMNS: usize = (FM_SCOPE_COLUMNS - 12) / 2;
pub const FM_RF_RATE: u32 = crate::lionel::Mode::Wfm.profile().iq_rate;
pub const FM_RF_HALF_SPAN_KHZ: i32 = 100;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct FmSpectrum {
    pub view: FmSpectrumView,
    pub traces: FmSpectrumTraces,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FmSpectrumTraces {
    Wide([u8; FM_SCOPE_COLUMNS]),
    Stereo([[u8; FM_AUDIO_COLUMNS]; 2]),
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Spectrum {
    pub bins: [u8; 128],
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SpectrumProfile {
    pub bandwidth_hz: u32,
    pub rate: u32,
    pub half_span_khz: u32,
}

impl SpectrumProfile {
    pub const B: Self = Self { bandwidth_hz: 100_000, rate: 240_000, half_span_khz: 15 };
    pub const E: Self = Self { bandwidth_hz: 200_000, rate: 480_000, half_span_khz: 90 };
}

#[cfg(feature = "drm-hf")]
pub mod drm {
    use super::{Spectrum, SpectrumProfile};
    use decdrm_embedded_core::{Cplx, dsp::fft::Fft};

    const FFT_SIZE: usize = 1024;
    const ZERO: Cplx = Cplx::new(0.0, 0.0);

    pub struct Analyzer {
        fft: Fft,
        window: [f32; FFT_SIZE],
        samples: [Cplx; FFT_SIZE],
        filled: usize,
        wait_samples: usize,
        samples_per_update: usize,
        bins_per_column: usize,
    }
    impl Analyzer {
        pub fn new(profile: SpectrumProfile) -> Self {
            let span_bins = profile.half_span_khz as usize * 2000 * FFT_SIZE / profile.rate as usize;
            Self {
                fft: Fft::new(FFT_SIZE),
                window: core::array::from_fn(|i| {
                    0.5 - 0.5 * libm::cosf(super::TAU * i as f32 / FFT_SIZE as f32)
                }),
                samples: [ZERO; FFT_SIZE],
                filled: 0,
                wait_samples: 0,
                samples_per_update: profile.rate as usize / 4,
                bins_per_column: span_bins / 128,
            }
        }

        pub fn reset(&mut self) {
            self.filled = 0;
            self.wait_samples = 0;
        }

        pub fn push_block(&mut self, samples: &[(i16, i16); 64]) -> Option<Spectrum> {
            let skip = self.wait_samples.min(samples.len());
            self.wait_samples -= skip;
            let remaining = &samples[skip..];
            let count = remaining.len().min(FFT_SIZE - self.filled);
            let end = self.filled + count;
            for ((sample, &window), &(i, q)) in self.samples[self.filled..end]
                .iter_mut().zip(&self.window[self.filled..end]).zip(remaining)
            {
                *sample = Cplx::new(f32::from(i), f32::from(q)) * (window / 32768.0);
            }
            self.filled = end;
            if self.filled < FFT_SIZE {
                return None;
            }
            self.filled = 0;
            self.wait_samples = self.samples_per_update - FFT_SIZE - (remaining.len() - count);
            self.fft.forward(&mut self.samples);
            let mut bins = [0; 128];
            // FFT bins wrap around DC. A peak preserves narrow carriers and
            // keeps each column tied to its displayed frequency interval.
            let first = FFT_SIZE - self.bins_per_column * bins.len() / 2;
            for (group, level) in bins.iter_mut().enumerate() {
                let peak = (0..self.bins_per_column).fold(0.0f32, |peak, bin| {
                    peak.max(
                        self.samples[(first + group * self.bins_per_column + bin) % FFT_SIZE].norm_sqr(),
                    )
                });
                let db = 10.0 * libm::log10f(peak / (512.0 * 512.0));
                *level = (db + 100.0).clamp(0.0, 100.0) as u8;
            }
            Some(Spectrum { bins })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fm_levels_and_left_right_tone_are_measured() {
        let mut analyzer = FmAnalyzer::default();
        let input = (0..2 * FM_SLICE * FM_REPORT_SLICES)
            .filter_map(|n| {
                let phase = TAU * (n % 160) as f32 / 160.0;
                let audio = libm::cosf(phase);
                let composite = 0.165 * audio
                    + (0.165 * STEREO_GAIN) * audio * libm::sinf(38.0 * phase)
                    + 0.09 * libm::sinf(19.0 * phase)
                    + 0.03 * libm::cosf(58.0 * phase)
                    + 0.04;
                analyzer.push((composite * 16_383.5) as i16)
            })
            .last()
            .unwrap();
        assert!((input.pilot_hz as i32 - 6_926).abs() < 20);
        assert!((input.center_hz - 3_000).abs() < 20);
        assert!(input.rds_injection_hz > 3_300);
        assert!(input.residual_38_hz < 10);
        assert!(input.stereo);
        assert!(input.audio_dbfs[0] - input.audio_dbfs[1] > 150, "{input:?}");
    }

    #[test]
    fn stereo_spectra_preserve_15_khz_and_reject_the_pilot() {
        use crate::lionel_spectrum::FftAnalyzer;

        const FFT: usize = 2048;
        let mut analyzer = FmAnalyzer::default();
        let mut spectra = core::array::from_fn::<_, 2, _>(|_| FftAnalyzer::<FFT, { FFT / 2 }>::new());
        let warmup = 5 * FM_SLICE;
        for n in 0..warmup + 3 * FFT as u32 {
            let phase = TAU * (n % 160) as f32 / 160.0;
            let mpx = 0.2 * libm::cosf(15.0 * phase)
                + 0.1 * libm::sinf(19.0 * phase)
                + 0.05 * libm::sinf(57.0 * phase);
            analyzer.push((mpx * 16_383.5) as i16);
            if n >= warmup && let Some((left, right)) = analyzer.stereo_sample() {
                spectra[0].push(left, 0);
                spectra[1].push(right, 0);
            }
        }
        for spectrum in &mut spectra {
            let levels = spectrum.measure_band::<FM_AUDIO_COLUMNS>(FM_STEREO_RATE, 0, 25_000, true);
            let peak_near = |hz| {
                let column = hz * FM_AUDIO_COLUMNS / 25_000;
                levels[column - 2..=column + 2].iter().copied().max().unwrap()
            };
            let audio = peak_near(15_000);
            let pilot = peak_near(19_000);
            assert!(audio >= 70 && pilot <= 8, "audio {} dBFS, pilot {} dBFS",
                i32::from(audio) - 100, i32::from(pilot) - 100);
        }
    }

    #[test]
    fn envelope_uses_linear_pcm_peaks_and_keeps_old_columns_after_wrap() {
        let mut trace = EnvelopeTrace::default();
        let mut sampler = EnvelopeSampler::default();
        let mut audio = [0; 6000];
        audio[5250] = -16_384;
        sampler.push(&audio[..350], |peak| trace.push(peak));
        assert_eq!(trace.next, 0);
        sampler.push(&audio[350..], |peak| trace.push(peak));
        assert_eq!(trace.next, 1);
        assert_eq!(trace.levels[0], 50);
        for _ in 1..ENVELOPE_COLUMNS {
            trace.push(8192);
        }
        assert_eq!(trace.next, 0);
        trace.push(i16::MIN.unsigned_abs());
        assert_eq!(trace.levels[0], 100);
        assert_eq!(trace.levels[1..], [25; ENVELOPE_COLUMNS - 1]);
    }

    #[cfg(feature = "drm-hf")]
    #[test]
    fn spectrum_resolves_shoulders_beyond_the_old_span() {
        for (profile, fft_bin, left, right) in [
            (SpectrumProfile::B, 56, 8, 120), // ±13.125 kHz
            (SpectrumProfile::E, 160, 10, 117), // ±75 kHz
        ] {
            let mut analyzer = drm::Analyzer::new(profile);
            let spectrum = (0..16).filter_map(|block| {
                let samples = core::array::from_fn(|i| {
                    let phase = TAU * ((block * 64 + i) * fft_bin % 1024) as f32 / 1024.0;
                    // Strong tone at the center and unequal shoulders.
                    (
                        (16_384.0 + 5_120.0 * libm::cosf(phase)) as i16,
                        (3_072.0 * libm::sinf(phase)) as i16,
                    )
                });
                analyzer.push_block(&samples)
            }).last().unwrap();
            assert!((93..=94).contains(&spectrum.bins[64]));
            assert!((23..=25).contains(&(spectrum.bins[64] - spectrum.bins[left])));
            assert!((11..=13).contains(&(spectrum.bins[64] - spectrum.bins[right])));
            assert!(spectrum.bins[left - 4] < spectrum.bins[left]);
            assert!(spectrum.bins[right + 4] < spectrum.bins[right]);
        }
    }
}
