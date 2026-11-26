//! Mode E timing and FFT trial at 120 ksps complex, with CMX input at 240 ksps.
//! A cyclic-prefix match identifies a candidate waveform. Valid FAC is needed
//! to identify a DRM station.

use decdrm_embedded_core::{Cplx, dsp::fft::Fft};
mod fac;
pub use fac::{FacDecoder, ModeEFac, ModeESdc};

const N: usize = 270;
const GUARD: usize = 30;
const SYMBOL: usize = N + GUARD;
const INPUT_RATE: u32 = 240_000;
const OUTPUT_RATE: f32 = INPUT_RATE as f32 / 2.0;
const FILTER_TAPS: usize = 63;
const ZERO: Cplx = Cplx::new(0.0, 0.0);

// Symmetric Kaiser-windowed half-band FIR (63 taps, beta 6). Every other tap
// except the center is zero. At 48 kHz the gain is -0.001 dB, and at 72 kHz
// (the start of the image that aliases into ±48 kHz) it is -75 dB.
const HALF_BAND: [f32; 16] = [
    -1.527_296_3e-4,
    4.052_021_5e-4,
    -8.206_875e-4,
    1.454_729_2e-3,
    -2.372_874_2e-3,
    3.652_961_7e-3,
    -5.389_866_4e-3,
    7.705_013e-3,
    -1.076_531e-2,
    1.482_167_1e-2,
    -2.029_181_2e-2,
    2.795_564_4e-2,
    -3.948_736_6e-2,
    5.926_528e-2,
    -1.034_187_7e-1,
    3.174_237e-1,
];

#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// End of the useful symbol, modulo 300 samples at 120 ksps.
    pub phase: usize,
    /// Normalized cyclic-prefix correlation in 0..=1.
    pub confidence: f32,
    /// Fractional carrier offset, modulo the carrier spacing of 444.44 Hz.
    pub offset_hz: f32,
}

pub struct Frontend {
    fir: [Cplx; FILTER_TAPS * 2],
    fir_head: usize,
    half: bool,
    ring: [Cplx; SYMBOL],
    corr: [Cplx; SYMBOL],
    energy: [f32; SYMBOL],
    phase: usize,
    symbols: u32,
    rolling_corr: Cplx,
    rolling_energy: f32,
    timing: Option<Timing>,
    fft: Fft,
    carriers: [Cplx; N],
}

impl Default for Frontend {
    fn default() -> Self {
        Self {
            fir: [ZERO; FILTER_TAPS * 2],
            fir_head: 0,
            half: false,
            ring: [ZERO; SYMBOL],
            corr: [ZERO; SYMBOL],
            energy: [0.0; SYMBOL],
            phase: 0,
            symbols: 0,
            rolling_corr: ZERO,
            rolling_energy: 0.0,
            timing: None,
            fft: Fft::new(N),
            carriers: [ZERO; N],
        }
    }
}

impl Frontend {
    pub fn reset(&mut self) {
        self.fir.fill(ZERO);
        self.fir_head = 0;
        self.half = false;
        self.ring.fill(ZERO);
        self.corr.fill(ZERO);
        self.energy.fill(0.0);
        self.phase = 0;
        self.symbols = 0;
        self.rolling_corr = ZERO;
        self.rolling_energy = 0.0;
        self.timing = None;
    }

    pub fn timing(&self) -> Option<Timing> {
        self.timing
    }

    /// A true result makes one CFO-corrected symbol available to a pilot
    /// tracker. Frame identity, sample-clock tracking and integer CFO are
    /// outside this timing trial.
    pub fn push(&mut self, i: i16, q: i16) -> bool {
        let value = Cplx::new(f32::from(i) / 32768.0, f32::from(q) / 32768.0);
        self.fir[self.fir_head] = value;
        self.fir[self.fir_head + FILTER_TAPS] = value;
        self.fir_head += 1;
        if self.fir_head == FILTER_TAPS {
            self.fir_head = 0;
        }
        self.half = !self.half;
        if self.half {
            return false;
        }
        let samples = &self.fir[self.fir_head..][..FILTER_TAPS];
        let mut filtered = samples[31] * 0.500_003_5;
        for (tap, &gain) in HALF_BAND.iter().enumerate() {
            filtered += (samples[2 * tap] + samples[62 - 2 * tap]) * gain;
        }
        self.push_decimated(filtered)
    }

    fn push_decimated(&mut self, sample: Cplx) -> bool {
        let phase = self.phase;
        let delayed = self.ring[(phase + GUARD) % SYMBOL];
        let tail = self.ring[(phase + N) % SYMBOL];
        let oldest = self.ring[phase];
        self.rolling_corr += sample * delayed.conj() - tail * oldest.conj();
        self.rolling_energy +=
            sample.norm_sqr() + delayed.norm_sqr() - tail.norm_sqr() - oldest.norm_sqr();
        self.ring[phase] = sample;

        if self.symbols > 0 {
            self.corr[phase] += (self.rolling_corr - self.corr[phase]) * 0.0625;
            self.energy[phase] += (self.rolling_energy - self.energy[phase]) * 0.0625;
        }
        self.phase = (phase + 1) % SYMBOL;
        if self.phase == 0 {
            self.symbols = self.symbols.saturating_add(1);
            if self.symbols >= 32 && self.symbols % 16 == 0 {
                self.update_timing();
            }
        }

        if let Some(timing) = self.timing
            && phase == timing.phase
        {
            self.transform(timing.offset_hz);
            return true;
        }
        false
    }

    fn update_timing(&mut self) {
        let (mut best, mut peak, mut sum) = (0, 0.0, 0.0);
        for (phase, (corr, &energy)) in self.corr.iter().zip(&self.energy).enumerate() {
            let score = (4.0 * corr.norm_sqr() / (energy * energy).max(1e-12)).min(1.0);
            sum += score;
            if score > peak {
                peak = score;
                best = phase;
            }
        }
        self.timing = if peak > 0.09 && peak > 4.0 * sum / SYMBOL as f32 {
            let corr = self.corr[best];
            Some(Timing {
                phase: best,
                confidence: libm::sqrtf(peak),
                offset_hz: libm::atan2f(corr.im, corr.re) * OUTPUT_RATE
                    / (core::f32::consts::TAU * N as f32),
            })
        } else {
            None
        };
    }

    fn transform(&mut self, offset_hz: f32) {
        let step = -core::f32::consts::TAU * offset_hz / OUTPUT_RATE;
        let rotation = Cplx::new(libm::cosf(step), libm::sinf(step));
        let mut phasor = Cplx::new(1.0, 0.0);
        for (i, carrier) in self.carriers.iter_mut().enumerate() {
            *carrier = self.ring[(self.phase + GUARD + i) % SYMBOL] * phasor;
            phasor *= rotation;
        }
        self.fft.forward(&mut self.carriers);
    }

    pub fn carriers(&self) -> &[Cplx; N] {
        &self.carriers
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn recovers_prefix_timing_and_fractional_carrier_offset() {
        let mut frontend = Frontend::default();
        let mut rng = 367u32;
        let offset = 73.0;
        let mut sample_index = 0;
        for _ in 0..64 {
            let symbol: [Cplx; N] = core::array::from_fn(|_| {
                let mut rand = || {
                    rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                    (rng >> 16) as f32 / 32768.0 - 1.0
                };
                Cplx::new(rand(), rand())
            });
            for iq in symbol[N - GUARD..].iter().chain(&symbol) {
                let angle = core::f32::consts::TAU * offset * sample_index as f32 / OUTPUT_RATE;
                frontend.push_decimated(*iq * Cplx::new(libm::cosf(angle), libm::sinf(angle)));
                sample_index += 1;
            }
        }
        let timing = frontend.timing().unwrap();
        assert_eq!(timing.phase, SYMBOL - 1);
        assert!((timing.offset_hz - offset).abs() < 0.1);
        assert!(timing.confidence > 0.98);
        assert!(frontend.carriers().iter().any(|v| v.norm_sqr() > 1.0));
        frontend.reset();
        assert!(frontend.timing().is_none());
        // A CW tone generates high prefix correlation at every phase.
        for _ in 0..64 * SYMBOL {
            frontend.push_decimated(Cplx::new(0.3, 0.0));
        }
        assert!(frontend.timing().is_none());
    }

    #[test]
    #[ignore = "requires stereo PCM converted from a 192 ksps Mode E capture"]
    fn replay_240k_iq() {
        let path = std::env::var_os("LIONEL_MODE_E_PCM").unwrap();
        let data = std::fs::read(path).unwrap();
        let mut frontend = Frontend::default();
        let mut locked = 0u32;
        let mut fac = FacDecoder::default();
        let mut crc_good = 0;
        let mut sdc_good = 0;
        for frame in data.chunks_exact(4) {
            if frontend.push(
                i16::from_le_bytes([frame[0], frame[1]]),
                i16::from_le_bytes([frame[2], frame[3]]),
            ) {
                locked += 1;
                if let Some(frame) = fac.push_symbol(frontend.carriers()) {
                    if crc_good == 0 {
                        std::println!("First CRC-valid Mode E FAC {frame:?}");
                    }
                    crc_good += 1;
                }
                if let Some(sdc) = fac.take_sdc() {
                    if sdc_good == 0 {
                        std::println!("First CRC-valid Mode E SDC {sdc:?}");
                    }
                    sdc_good += 1;
                }
            }
        }
        std::println!("FFT symbols {locked}, timing {:?}", frontend.timing());
        assert!(locked > (data.len() / 4 / 600) as u32 * 9 / 10);
        assert!(frontend.timing().is_some());
        std::println!("Mode E FAC CRC passes {crc_good}");
        std::println!("Mode E SDC CRC passes {sdc_good}");
        assert!(crc_good >= 10);
        assert!(sdc_good >= 2);
    }
}
