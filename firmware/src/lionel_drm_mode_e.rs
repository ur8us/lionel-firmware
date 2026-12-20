//! Mode E timing and FFT trial at 120 ksps complex, with CMX input at 240 ksps.
//! A cyclic-prefix match identifies a candidate waveform. Valid FAC is needed
//! to identify a DRM station.

use decdrm_embedded_core::Cplx;
mod fac;
mod fft;
mod msc;
use fft::SymbolFft;
pub use fac::{FrameDecoder, ModeEFac, ModeESdc, SDC_CELLS};
pub use msc::{ModeEMsc, MscMetrics};

const N: usize = 270;
/// Every bin from -106 through 106 carries a Mode E cell, including DC.
pub const CARRIER_COUNT: u16 = 213;
pub const FFT_BINS: usize = N;
pub const MAX_INTEGER_OFFSET: i32 = 8;

/// Encode one FFT bin as two rounded bfloat16 values for inter-core transport.
/// The exponent range stays unchanged; each component retains eight
/// significant bits. An FFT of normalized receiver samples is finite.
#[inline(always)]
pub fn pack_symbol_bin(bin: Cplx) -> u32 {
    let round = |value: f32| {
        let bits = value.to_bits();
        (bits + 0x7fff + ((bits >> 16) & 1)) >> 16
    };
    round(bin.re) | (round(bin.im) << 16)
}

#[inline(always)]
pub fn unpack_symbol_bin(pair: u32) -> Cplx {
    Cplx::new(f32::from_bits(pair << 16), f32::from_bits(pair & 0xffff_0000))
}
const GUARD: usize = 30;
const SYMBOL: usize = N + GUARD;
const INPUT_RATE: u32 = 240_000;
const OUTPUT_RATE: f32 = INPUT_RATE as f32 / 2.0;
const FILTER_TAPS: usize = 35;
const TRACK_PERIOD: u32 = 16;
const TRACK_OBSERVED: u32 = 4;
const ZERO: Cplx = Cplx::new(0.0, 0.0);

// Symmetric Kaiser-windowed half-band FIR (35 taps, beta 5), following the
// CMX918's 100 kHz channel filter. Ripple is under ±0.02 dB to 48 kHz.
// The image band starts at 72 kHz and is rejected by at least 54 dB here.
// Q15 taps on the occupied half-band phases. The sum of absolute taps,
// including the centre, is below 2, so full-scale samples fit in i32.
const HALF_BAND: [i32; 9] = [23, -75, 172, -335, 593, -1005, 1713, -3242, 10350];

#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// End of the useful symbol, modulo 300 samples at 120 ksps.
    pub phase: usize,
    /// Normalized cyclic-prefix correlation in 0..=1.
    pub confidence: f32,
    /// Fractional carrier offset, modulo the carrier spacing of 444.44 Hz.
    pub offset_hz: f32,
}

impl Timing {
    /// The two copies of the cyclic prefix share signal power. With
    /// uncorrelated noise their normalized correlation is S/(S+N).
    pub fn snr_db(self) -> i16 {
        Self::snr_for_confidence(self.confidence)
    }

    pub fn snr_for_confidence(confidence: f32) -> i16 {
        let signal_fraction = confidence.clamp(0.001, 0.9999);
        libm::roundf(10.0 * libm::log10f(signal_fraction / (1.0 - signal_fraction))) as i16
    }
}

pub struct Frontend {
    fir: [(i16, i16); FILTER_TAPS * 2],
    fir_head: usize,
    half: bool,
    ring: [Cplx; SYMBOL],
    prefix_products: [Cplx; GUARD],
    prefix_powers: [f32; GUARD],
    corr: [Cplx; SYMBOL],
    energy: [f32; SYMBOL],
    phase: usize,
    symbols: u32,
    samples: u32,
    next_fft: u32,
    measure_prefix: bool,
    rolling_corr: Cplx,
    rolling_energy: f32,
    timing: Option<Timing>,
    missed_timing_update: bool,
    fft: SymbolFft,
    correction: [Cplx; N],
    carriers: [Cplx; N],
}

impl Default for Frontend {
    fn default() -> Self {
        Self {
            fir: [(0, 0); FILTER_TAPS * 2],
            fir_head: 0,
            half: false,
            ring: [ZERO; SYMBOL],
            prefix_products: [ZERO; GUARD],
            prefix_powers: [0.0; GUARD],
            corr: [ZERO; SYMBOL],
            energy: [0.0; SYMBOL],
            phase: 0,
            symbols: 0,
            samples: 0,
            next_fft: 0,
            measure_prefix: true,
            rolling_corr: ZERO,
            rolling_energy: 0.0,
            timing: None,
            missed_timing_update: false,
            fft: SymbolFft::default(),
            correction: [ZERO; N],
            carriers: [ZERO; N],
        }
    }
}

impl Frontend {
    pub fn reset(&mut self) {
        self.fir.fill((0, 0));
        self.fir_head = 0;
        self.half = false;
        self.ring.fill(ZERO);
        self.prefix_products.fill(ZERO);
        self.prefix_powers.fill(0.0);
        self.corr.fill(ZERO);
        self.energy.fill(0.0);
        self.phase = 0;
        self.symbols = 0;
        self.samples = 0;
        self.next_fft = 0;
        self.measure_prefix = true;
        self.rolling_corr = ZERO;
        self.rolling_energy = 0.0;
        self.timing = None;
        self.missed_timing_update = false;
    }

    pub fn timing(&self) -> Option<Timing> {
        self.timing
    }

    /// A true result makes one CFO-corrected symbol available to a pilot
    /// tracker. Frame identity, sample-clock tracking and integer CFO are
    /// outside this timing trial.
    pub fn push(&mut self, i: i16, q: i16) -> bool {
        self.fir[self.fir_head] = (i, q);
        self.fir[self.fir_head + FILTER_TAPS] = (i, q);
        self.fir_head += 1;
        if self.fir_head == FILTER_TAPS {
            self.fir_head = 0;
        }
        self.half = !self.half;
        if self.half {
            return false;
        }
        let samples = &self.fir[self.fir_head..][..FILTER_TAPS];
        let (i, q) = samples[FILTER_TAPS / 2];
        let mut sum_i = i32::from(i) * 16384;
        let mut sum_q = i32::from(q) * 16384;
        for (tap, &gain) in HALF_BAND.iter().enumerate() {
            let (left_i, left_q) = samples[2 * tap];
            let (right_i, right_q) = samples[FILTER_TAPS - 1 - 2 * tap];
            sum_i += (i32::from(left_i) + i32::from(right_i)) * gain;
            sum_q += (i32::from(left_q) + i32::from(right_q)) * gain;
        }
        const Q30: f32 = 1.0 / (1 << 30) as f32;
        self.push_decimated(Cplx::new(sum_i as f32 * Q30, sum_q as f32 * Q30))
    }

    /// Accept one sample already filtered and decimated to 120 ksps by capture.
    pub fn push_filtered(&mut self, i: i16, q: i16) -> bool {
        const Q15: f32 = 1.0 / 32768.0;
        self.push_decimated(Cplx::new(f32::from(i) * Q15, f32::from(q) * Q15))
    }

    #[inline(always)]
    fn push_decimated(&mut self, sample: Cplx) -> bool {
        let phase = self.phase;
        if self.measure_prefix {
            let delayed_index = if phase < N { phase + GUARD } else { phase - N };
            let delayed = self.ring[delayed_index];
            let slot = phase % GUARD;
            // The pair leaving the prefix window was added GUARD samples ago.
            let product = sample * delayed.conj();
            let power = sample.norm_sqr() + delayed.norm_sqr();
            self.rolling_corr += product - self.prefix_products[slot];
            self.rolling_energy += power - self.prefix_powers[slot];
            self.prefix_products[slot] = product;
            self.prefix_powers[slot] = power;

            if self.symbols > 0 {
                let alpha = if self.timing.is_some() { 0.2 } else { 0.0625 };
                self.corr[phase] += (self.rolling_corr - self.corr[phase]) * alpha;
                self.energy[phase] += (self.rolling_energy - self.energy[phase]) * alpha;
            }
        }
        self.ring[phase] = sample;
        self.phase = if phase + 1 == SYMBOL { 0 } else { phase + 1 };
        self.samples = self.samples.wrapping_add(1);
        if self.phase == 0 {
            self.symbols = self.symbols.saturating_add(1);
            let cycle = self.symbols % TRACK_PERIOD;
            if self.symbols >= 32 && cycle == 0 {
                self.update_timing();
            }
            // Acquisition observes every symbol. Once locked, refresh the
            // full phase search on four adjacent symbols out of sixteen.
            let measure = self.timing.is_none() || cycle >= TRACK_PERIOD - TRACK_OBSERVED;
            if measure && !self.measure_prefix {
                self.restart_prefix();
            }
            self.measure_prefix = measure;
        }

        if self.timing.is_some() && self.samples.wrapping_sub(self.next_fft) as i32 >= 0 {
            self.next_fft = self.next_fft.wrapping_add(SYMBOL as u32);
            self.transform();
            return true;
        }
        false
    }

    #[inline(never)]
    fn restart_prefix(&mut self) {
        // At a ring wrap, the guard pairs are still in the symbol history.
        self.rolling_corr = ZERO;
        self.rolling_energy = 0.0;
        for i in 0..GUARD {
            let first = self.ring[i];
            let last = self.ring[N + i];
            let product = last * first.conj();
            let power = last.norm_sqr() + first.norm_sqr();
            self.prefix_products[i] = product;
            self.prefix_powers[i] = power;
            self.rolling_corr += product;
            self.rolling_energy += power;
        }
    }

    // Keep the symbol-rate work out of the per-sample register save/restore.
    #[inline(never)]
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
        if peak <= 0.09 || peak <= 4.0 * sum / SYMBOL as f32 {
            if self.timing.is_some() && !self.missed_timing_update {
                // Use the previous phase and carrier correction until the next
                // 40 ms estimate. Skipping FFTs here would also lose framing.
                self.missed_timing_update = true;
            } else {
                self.timing = None;
            }
            return;
        }
        let corr = self.corr[best];
        let timing = Timing {
            phase: best,
            confidence: libm::sqrtf(peak),
            offset_hz: libm::atan2f(corr.im, corr.re) * OUTPUT_RATE
                / (core::f32::consts::TAU * N as f32),
        };
        self.schedule_fft(timing);
        self.missed_timing_update = false;
        let step = -core::f32::consts::TAU * timing.offset_hz / OUTPUT_RATE;
        let rotation = Cplx::new(libm::cosf(step), libm::sinf(step));
        let mut phasor = Cplx::new(1.0, 0.0);
        for value in &mut self.correction {
            *value = phasor;
            phasor *= rotation;
        }
    }

    fn schedule_fft(&mut self, timing: Timing) {
        if let Some(previous) = self.timing {
            // Shift the next symbol by the shortest circular phase change.
            // Comparing phases directly could skip or repeat an FFT when a
            // new estimate moves between sample 299 and sample 0.
            let half = SYMBOL as i32 / 2;
            let adjustment = (timing.phase as i32 - previous.phase as i32 + half)
                .rem_euclid(SYMBOL as i32) - half;
            self.next_fft = self.next_fft.wrapping_add_signed(adjustment);
        } else {
            let last = if self.phase == 0 { SYMBOL - 1 } else { self.phase - 1 };
            let wait = (timing.phase + SYMBOL - last) % SYMBOL;
            self.next_fft = self.samples.wrapping_add(wait as u32);
        }
        self.timing = Some(timing);
    }

    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_e_fft"))]
    fn transform(&mut self) {
        self.fft.forward(&self.ring, self.phase, &self.correction, &mut self.carriers);
    }

    pub fn carriers(&self) -> &[Cplx; N] {
        &self.carriers
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use decdrm_embedded_core::dsp::fft::Fft;

    #[test]
    fn prefix_correlation_reports_snr_in_db() {
        for (ratio, expected) in [(0.5, -3), (1.0, 0), (10.0, 10), (100.0, 20)] {
            let timing = Timing { phase: 0, confidence: ratio / (1.0 + ratio), offset_hz: 0.0 };
            assert_eq!(timing.snr_db(), expected);
        }
    }

    #[test]
    fn an_isolated_bad_prefix_estimate_does_not_stop_fft_symbols() {
        let mut frontend = Frontend {
            timing: Some(Timing { phase: 17, confidence: 0.9, offset_hz: 7.0 }),
            next_fft: 18,
            ..Frontend::default()
        };
        let correction = frontend.correction;
        frontend.update_timing();
        assert_eq!(frontend.timing().unwrap().phase, 17);
        assert_eq!(frontend.timing().unwrap().offset_hz, 7.0);
        assert_eq!(frontend.correction, correction);
        let outputs = (0..SYMBOL).filter(|_| frontend.push_decimated(ZERO)).count();
        assert_eq!(outputs, 1);
        frontend.update_timing();
        assert!(frontend.timing().is_none());
    }

    #[test]
    fn prefix_phase_wrap_preserves_the_next_symbol() {
        let mut frontend = Frontend::default();
        let timing = |phase| Timing { phase, confidence: 0.9, offset_hz: 0.0 };
        frontend.schedule_fft(timing(0));
        assert!(frontend.push_decimated(ZERO));
        for _ in 0..SYMBOL - 2 {
            assert!(!frontend.push_decimated(ZERO));
        }
        // A one-sample shift earlier moves the next FFT into the current
        // period without emitting a second copy of the previous symbol.
        frontend.schedule_fft(timing(SYMBOL - 1));
        assert!(frontend.push_decimated(ZERO));
        for _ in 0..SYMBOL - 1 {
            assert!(!frontend.push_decimated(ZERO));
        }
        // Move across the same wrap in the opposite direction.
        frontend.schedule_fft(timing(0));
        assert!(!frontend.push_decimated(ZERO));
        assert!(frontend.push_decimated(ZERO));
    }

    #[test]
    fn linear_qam_costs_match_constellation_search() {
        use decdrm_embedded_core::{
            fec::qam::{EqCell, Mapping, MetricKind},
            tables::{QAM4, QAM16},
        };

        let cells: alloc::vec::Vec<_> = (0..64)
            .map(|i| EqCell {
                sig: Cplx::new(i as f32 * 0.051 - 1.6, i as f32 * 0.035 - 1.1),
                chan: [0.0, 0.001, 0.5, 3.0, f32::INFINITY, -1.0][i % 6],
            })
            .collect();
        let known: alloc::vec::Vec<_> = (0..2 * cells.len())
            .map(|i| ((i * 53 + i / 3) >> 1) as u8 & 1)
            .collect();
        let mut metrics = alloc::vec::Vec::new();
        for (mapping, points) in [(Mapping::Qam4, &QAM4[..]), (Mapping::Qam16, &QAM16[..])] {
            for level in 0..mapping.levels() {
                let target = 1 << (mapping.levels() - 1 - level);
                for constrained in [false, true] {
                    if constrained && mapping == Mapping::Qam4 {
                        continue;
                    }
                    let mut decided = alloc::vec![alloc::vec::Vec::new(); mapping.levels()];
                    if constrained {
                        decided[1 - level].clone_from(&known);
                    }
                    mapping.metrics(
                        &cells, level, &decided, true, MetricKind::DreamLinear, &mut metrics,
                    );
                    assert_eq!(metrics.len(), 2 * cells.len());
                    for (index, &metric) in metrics.iter().enumerate() {
                        let cell = cells[index / 2];
                        let signal = if index % 2 == 0 { cell.sig.re } else { cell.sig.im };
                        let weight = cell.chan.sqrt();
                        let mut expected = [f32::INFINITY; 2];
                        for (i, &point) in points.iter().enumerate() {
                            if constrained && (i & (3 ^ target) != 0) != (known[index] != 0) {
                                continue;
                            }
                            let cost = (signal - point).abs() * weight;
                            let hypothesis = usize::from(i & target != 0);
                            if cost < expected[hypothesis] {
                                expected[hypothesis] = cost;
                            }
                        }
                        assert_eq!([metric.to0, metric.to1], expected, "{mapping:?} level {level}");
                    }
                }
            }
        }
    }

    #[test]
    fn mixed_radix_fft_keeps_drm_carrier_order() {
        const FIRST: Cplx = Cplx::new(0.7, 0.2);
        const SECOND: Cplx = Cplx::new(0.1, -0.3);
        for length in [67, 103, 107, 176, N, 512, 704, 1024, 1152, 6144] {
            let mut data = alloc::vec![ZERO; length];
            data[3] = FIRST;
            data[length - 5] = SECOND;
            let mut fft = Fft::new(length);
            fft.forward(&mut data);
            for (k, &value) in data.iter().enumerate() {
                let phase = -core::f32::consts::TAU * k as f32 / length as f32;
                let phasor = |angle| Cplx::new(libm::cosf(angle), libm::sinf(angle));
                let expected = FIRST * phasor(3.0 * phase) + SECOND * phasor(-5.0 * phase);
                assert!((value - expected).norm_sqr() < 1e-9, "{length} bins, bin {k}");
            }
            fft.inverse(&mut data);
            for (index, &value) in data.iter().enumerate() {
                let expected = if index == 3 {
                    FIRST
                } else if index == length - 5 {
                    SECOND
                } else {
                    ZERO
                };
                assert!((value / length as f32 - expected).norm_sqr() < 1e-9);
            }
        }
    }

    #[test]
    fn mode_e_msc_payload_sizes_and_fec() {
        use decdrm_embedded_core::fec::{
            BitMetric,
            mlc::{MlcDecoder, MlcEncoder, MlcParams, ModeEOrders, MscProtection},
            qam::{EqCell, Mapping, PackedEqCell},
        };
        // Zeroes initialize the permutation cache and disable its optional guard.
        let mut orders = alloc::boxed::Box::<ModeEOrders>::new_uninit();
        let mut orders = unsafe {
            orders.as_mut_ptr().write_bytes(0, 1);
            orders.assume_init()
        };
        for (mapping, sizes) in [
            (Mapping::Qam4, [3727, 4969, 5962, 7454]),
            (Mapping::Qam16, [9938, 12243, 14907, 18635]),
        ] {
            for (part_b, bits) in sizes.into_iter().enumerate() {
                let protection = MscProtection { part_b, ..MscProtection::default() };
                let params = MlcParams::msc_mode_e(mapping, protection, 0).unwrap();
                assert_eq!(params.bits_lpp, bits);
                let source: alloc::vec::Vec<_> = (0..bits)
                    .map(|n| ((n as u32).wrapping_mul(2_654_435_761) >> 25) as u8 & 1)
                    .collect();
                let mut symbols = alloc::vec::Vec::new();
                MlcEncoder::new(params.clone()).encode(&source, &mut symbols);
                let mut cells: alloc::vec::Vec<_> = symbols
                    .into_iter()
                    .map(|sig| EqCell { sig, chan: 1.0 })
                    .collect();
                cells[113].chan = 0.0; // Erasure forces the soft decoder.
                let mut output = alloc::vec::Vec::new();
                let mut decoder = MlcDecoder::new(params, 1);
                decoder.decode(&cells, &mut output);
                assert_eq!(output, source, "{mapping:?}, protection {part_b}");
                let mut workspace = alloc::vec![BitMetric::ERASURE; mapping.coded_bits_per_level(cells.len())];
                decoder.decode_with_metrics(&cells, &mut output, &mut workspace);
                assert_eq!(output, source, "borrowed metrics, {mapping:?}, protection {part_b}");
                let packed: alloc::vec::Vec<_> = cells.into_iter().map(PackedEqCell::pack).collect();
                let mut weights = alloc::vec![0; workspace.len()];
                output.clear();
                assert!(decoder.decode_mode_e_compact(&packed, &mut output, &mut weights, &mut orders));
                assert_eq!(output, source, "compact metrics, {mapping:?}, protection {part_b}");
            }
        }
    }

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
        // Sparse tracking must lose lock when timing disappears.
        for _ in 0..64 * SYMBOL {
            frontend.push_decimated(Cplx::new(0.3, 0.0));
        }
        assert!(frontend.timing().is_none());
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
        use decdrm_embedded_core::mux::{
            TextMessageDecoder, audio::{AacSuperFrameFormat, parse_aac_super_frame},
            sdc::StreamLengths, text::TextEvent,
        };
        let path = std::env::var_os("LIONEL_MODE_E_PCM").unwrap();
        let data = std::fs::read(path).unwrap();
        let mut frontend = Frontend::default();
        let mut locked = 0u32;
        let mut fac = FrameDecoder::default();
        let mut metrics = alloc::boxed::Box::<MscMetrics>::new_uninit();
        // SAFETY: The workspace contains only integers and finite f32
        // zero values. The target receiver initializes it the same way.
        let mut metrics = unsafe {
            metrics.as_mut_ptr().write_bytes(0, 1);
            metrics.assume_init()
        };
        let mut services = crate::lionel_drm::receiver::Services::for_firmware();
        let mut crc_good = 0;
        let mut sdc_good = 0;
        let mut msc_frames = 0;
        let mut signalling_before_payload = false;
        let mut access_units = 0;
        let mut offered_units = 0;
        #[cfg(feature = "drm-hf-audio")]
        let (mut native_codec, mut nonzero_pcm) = (None, 0usize);
        let mut first_half = None;
        let mut text = TextMessageDecoder::new();
        let mut messages = 0;
        let format = AacSuperFrameFormat::aac(5, StreamLengths { part_a: 0, part_b: 3052 });
        for frame in data.chunks_exact(4) {
            if frontend.push(
                i16::from_le_bytes([frame[0], frame[1]]),
                i16::from_le_bytes([frame[2], frame[3]]),
            ) {
                locked += 1;
                if let Some(frame) = fac.push_symbol_with_metrics(frontend.carriers(), Some(&mut metrics)) {
                    services.update_mode_e_fac(frame);
                    if crc_good == 0 {
                        std::println!("First CRC-valid Mode E FAC {frame:?}");
                    }
                    crc_good += 1;
                }
                if let Some(sdc) = fac.take_sdc() {
                    services.update_sdc(&sdc.data);
                    let (fac_ready, sdc_ready, msc_ready) = services.stage();
                    signalling_before_payload |= fac_ready && sdc_ready && !msc_ready;
                    if sdc_good < 2 {
                        std::println!("Mode E SDC entities {:?}", decdrm_embedded_core::mux::parse_sdc(&sdc.data));
                    }
                    sdc_good += 1;
                }
                if let Some(msc) = fac.take_msc() {
                    msc_frames += 1;
                    services.push_mode_e(&msc, |_id, _params, _data, _crc| {
                        offered_units += 1;
                        #[cfg(feature = "drm-hf-audio")]
                        {
                            let codec = native_codec.get_or_insert_with(|| {
                                crate::lionel_drm_audio::Audio::new(&_params.type9_bytes).unwrap()
                            });
                            let mut packet = alloc::vec::Vec::with_capacity(_data.len() + 1);
                            packet.extend(_crc);
                            packet.extend_from_slice(_data);
                            codec.decode(&mut packet, crate::lionel_drm::Channel::Mix, |sample| {
                                nonzero_pcm += usize::from(sample != 0);
                            });
                        }
                    });
                    let mut streams = decdrm_embedded_core::mux::demultiplex(
                        &msc.frame, fac.multiplex().unwrap(),
                    );
                    if let Some(mut stream) = streams[0].take() {
                        // This reference broadcast has one 24 kHz AAC stream
                        // and puts a text fragment at the end of each 100 ms block.
                        let end = stream.data.len() - 4;
                        if let Some(TextEvent::Message(message)) = text.push(stream.data[end..].try_into().unwrap()) {
                            messages += 1;
                            std::println!("Mode E recovered text {:?}", message.text());
                        }
                        stream.data.truncate(end);
                        if !msc.second_half {
                            first_half = Some(stream.data);
                        } else if let Some(mut bytes) = first_half.take() {
                            bytes.extend_from_slice(&stream.data);
                            if let Ok(frames) = parse_aac_super_frame(&bytes, &format) {
                                access_units += frames.iter().filter(|frame| !frame.data.is_empty()).count();
                            }
                        }
                    }
                }
            }
        }
        std::println!("FFT symbols {locked}, timing {:?}", frontend.timing());
        assert!(locked > (data.len() / 4 / 600) as u32 * 9 / 10);
        assert!(frontend.timing().is_some());
        std::println!("Mode E FAC CRC passes {crc_good}");
        std::println!("Mode E SDC CRC passes {sdc_good}");
        std::println!("Mode E multiplex frames {msc_frames}, AAC units {access_units}, CRC-checked text messages {messages}");
        assert!(crc_good >= 10);
        assert!(sdc_good >= 2);
        assert!(signalling_before_payload);
        assert!(msc_frames >= 10);
        assert!(access_units >= 10);
        assert!(messages >= 1);
        assert_eq!(offered_units, if cfg!(feature = "drm-hf-audio") { access_units } else { 0 });
        #[cfg(feature = "drm-hf-audio")]
        assert!(nonzero_pcm >= 12_000, "recovered {nonzero_pcm} nonzero PCM samples");
        let info = services.status(crate::lionel_drm::Status { mode: 'E', ..Default::default() });
        assert_eq!(info.digital.fac, crc_good);
        assert_eq!(info.digital.sdc, sdc_good);
        assert_eq!(info.digital.msc, msc_frames);
        assert_eq!(info.digital.modulation, "16-QAM");
        assert_eq!(info.digital.streams, 1);
        assert_eq!(info.digital.bitrate, 122_400);
        let service = &info.services[0];
        assert_eq!(info.selected, Some(0));
        assert_eq!(service.label, "Magnifico -");
        assert_eq!(service.codec, "AAC");
        assert_eq!(service.rate_hz, 24_000);
        assert_eq!(service.channels, 1);
    }
}
