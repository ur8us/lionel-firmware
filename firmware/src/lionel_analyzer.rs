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
    pub rds_rms_hz: u32,
    /// Separation in tenths of a dB for a left-only or right-only 1 kHz source.
    pub tone_separation: Option<[i16; 2]>,
}

const FM_RATE: f32 = 160_000.0;
const FM_SLICE: u32 = 1_600;
const FM_REPORT_SLICES: u32 = 25;
pub(crate) const FM_REFERENCE_DEVIATION_HZ: u32 = 75_000;
const DEVIATION_HZ: f32 = FM_REFERENCE_DEVIATION_HZ as f32;
const TAU: f32 = core::f32::consts::TAU;
type Pair = (f32, f32);

fn power((i, q): Pair) -> f32 {
    i * i + q * q
}
fn multiply((i, q): Pair, (a, b): Pair) -> Pair {
    (i * a - q * b, i * b + q * a)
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
    left: f32,
    right: f32,
    tone_windows: u32,
    windows: u32,
}

/// Measures MPX samples scaled by 1/2 before encoding as signed 16-bit PCM.
pub struct FmAnalyzer {
    tones: [Tone; 5],
    stereo_band: Band,
    rds_band: [Band; 2],
    count: u32,
    total: FmAccum,
}

impl Default for FmAnalyzer {
    fn default() -> Self {
        Self {
            tones: [1_000.0, 19_000.0, 37_000.0, 38_000.0, 39_000.0].map(Tone::new),
            stereo_band: Band::new(38_000.0, 30_000.0),
            rds_band: [Band::new(57_000.0, 4_800.0); 2],
            count: 0,
            total: FmAccum::default(),
        }
    }
}

impl FmAnalyzer {
    pub fn reset(&mut self) {
        self.count = 0;
        self.total = FmAccum::default();
        for tone in &mut self.tones {
            tone.z1 = 0.0;
            tone.z2 = 0.0;
        }
        for band in self.rds_band.iter_mut().chain(core::iter::once(&mut self.stereo_band)) {
            band.x1 = 0.0;
            band.x2 = 0.0;
            band.y1 = 0.0;
            band.y2 = 0.0;
        }
    }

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
        let rds_first = self.rds_band[0].push(value);
        let rds = self.rds_band[1].push(rds_first);
        total.rds += rds * rds;
        self.count += 1;
        if self.count < FM_SLICE {
            return None;
        }
        self.count = 0;
        let [main, pilot, lower, residual, upper] = self.tones.each_mut().map(Tone::finish);
        let pilot_power = power(pilot);
        total.pilot += pilot_power;
        total.residual += power(residual);
        if pilot_power > 0.025 * 0.025 && power(main) > 0.02 * 0.02 {
            // For the ITU positive crossing, the phase of the suppressed
            // carrier is the pilot phase doubled and then advanced by 90°.
            let (i, q) = multiply(pilot, pilot);
            let inverse_carrier = (-q / pilot_power, -i / pilot_power);
            let upper = multiply(upper, inverse_carrier);
            let lower = multiply(lower, inverse_carrier);
            let difference = (upper.0 + lower.0, upper.1 - lower.1);
            total.left += power((main.0 + difference.0, main.1 + difference.1));
            total.right += power((main.0 - difference.0, main.1 - difference.1));
            total.tone_windows += 1;
        }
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
        let separation = (total.tone_windows >= FM_REPORT_SLICES / 2).then(|| {
            let floor = total.tone_windows as f32 * 1e-6;
            let db10 = 100.0 * libm::log10f(total.left.max(floor) / total.right.max(floor));
            let l_to_r = libm::roundf(db10) as i16;
            [l_to_r, -l_to_r]
        });
        Some(FmReport {
            positive_hz: hz(total.maximum - mean),
            negative_hz: hz(mean - total.minimum),
            rms_hz: hz(libm::sqrtf(
                (total.sum_squares / samples - mean * mean).max(0.0),
            )),
            center_hz: libm::roundf(mean * DEVIATION_HZ) as i32,
            pilot_hz: hz(libm::sqrtf(total.pilot / windows)),
            stereo_rms_hz: rms(total.stereo),
            residual_38_hz: hz(libm::sqrtf(total.residual / windows)),
            rds_rms_hz: rms(total.rds),
            tone_separation: separation,
        })
    }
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
        let input = (0..FM_SLICE * FM_REPORT_SLICES)
            .filter_map(|n| {
                let phase = TAU * (n % 160) as f32 / 160.0;
                let audio = libm::cosf(phase);
                let composite = 0.165 * audio
                    + 0.135 * audio * libm::sinf(38.0 * phase)
                    + 0.09 * libm::sinf(19.0 * phase)
                    + 0.03 * libm::cosf(58.0 * phase)
                    + 0.04;
                analyzer.push((composite * 16_383.5) as i16)
            })
            .last()
            .unwrap();
        assert!((input.pilot_hz as i32 - 6_750).abs() < 20);
        assert!((input.center_hz - 3_000).abs() < 20);
        assert!(input.rds_rms_hz > 1000);
        assert!(input.residual_38_hz < 10);
        assert_eq!(input.tone_separation, Some([200, -200]));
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
