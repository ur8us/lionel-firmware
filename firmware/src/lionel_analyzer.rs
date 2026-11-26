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
const DEVIATION_HZ: f32 = 75_000.0;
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

#[cfg(feature = "drm-hf")]
pub mod drm {
    use super::Spectrum;
    use decdrm_embedded_core::{Cplx, dsp::fft::Fft};

    const FFT_SIZE: usize = 1024;
    const ZERO: Cplx = Cplx::new(0.0, 0.0);

    pub struct Analyzer {
        fft: Fft,
        window: [f32; FFT_SIZE],
        samples: [Cplx; FFT_SIZE],
        filled: usize,
        wait_samples: u32,
    }
    impl Default for Analyzer {
        fn default() -> Self {
            Self {
                fft: Fft::new(FFT_SIZE),
                window: core::array::from_fn(|i| {
                    0.5 - 0.5 * libm::cosf(super::TAU * i as f32 / FFT_SIZE as f32)
                }),
                samples: [ZERO; FFT_SIZE],
                filled: 0,
                wait_samples: 0,
            }
        }
    }
    impl Analyzer {
        pub fn reset(&mut self) {
            self.filled = 0;
            self.wait_samples = 0;
        }

        pub fn push(&mut self, i: i16, q: i16, rate: u32) -> Option<Spectrum> {
            if self.wait_samples > 0 {
                self.wait_samples -= 1;
                return None;
            }
            self.samples[self.filled] =
                Cplx::new(f32::from(i), f32::from(q)) * (self.window[self.filled] / 32768.0);
            self.filled += 1;
            if self.filled < FFT_SIZE {
                return None;
            }
            self.filled = 0;
            self.wait_samples = (rate / 4).saturating_sub(FFT_SIZE as u32);
            self.fft.forward(&mut self.samples);
            let mut bins = [0; 128];
            // Plot the central half of the complex spectrum with four FFT
            // bins per column. A peak preserves narrow carriers.
            for (group, level) in bins.iter_mut().enumerate() {
                let peak = (0..4).fold(0.0f32, |peak, bin| {
                    peak.max(
                        self.samples[(group * 4 + bin + 3 * FFT_SIZE / 4) % FFT_SIZE].norm_sqr(),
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
    fn spectrum_preserves_the_sign_and_location_of_an_iq_tone() {
        for (rate, direction, expected) in [(48_000, -1.0, 32), (240_000, 1.0, 96)] {
            let mut analyzer = drm::Analyzer::default();
            let spectrum = (0..1024)
                .filter_map(|n| {
                    let phase = direction * TAU * (n % 8) as f32 / 8.0;
                    analyzer.push(
                        (16_384.0 * libm::cosf(phase)) as i16,
                        (16_384.0 * libm::sinf(phase)) as i16,
                        rate,
                    )
                })
                .last()
                .unwrap();
            let (largest, level) = spectrum.bins.into_iter().enumerate()
                .max_by_key(|&(_, level)| level).unwrap();
            assert_eq!(largest, expected);
            assert!((93..=94).contains(&level));
        }
    }
}
