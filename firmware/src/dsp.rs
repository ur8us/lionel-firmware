//! Bounded two-stage complex channelizer. Coefficients are built only on configure.
use crate::dsp_tables::SINE;
use crate::{astra::Settings, cat::Mode};
const DEC_TAPS: usize = 129;
const SSB_TAPS: usize = 513;
const PI: f32 = core::f32::consts::PI;

fn channel_increment(hz: i64) -> i64 {
    (-hz * (1i64 << 32)) / 120_000
}

/// Actual channel selection minus requested offset, in nominal microhertz.
pub fn channel_error_micro_hz(offset: i32) -> i64 {
    let scale = 1i64 << 32;
    let residual = -channel_increment(i64::from(offset)) * 120_000 - i64::from(offset) * scale;
    let numerator = residual * 1_000_000;
    numerator.signum() * ((numerator.abs() + scale / 2) / scale)
}

#[derive(Default)]
pub(crate) struct Nco {
    phase: u32,
    increment: u32,
}
impl Nco {
    pub(crate) fn new(hz: i64) -> Self {
        Self {
            phase: 0,
            increment: channel_increment(hz) as u32,
        }
    }
    pub(crate) fn set_frequency(&mut self, hz: i64) {
        self.increment = channel_increment(hz) as u32;
    }
    pub(crate) fn rotate(&mut self, i: f32, q: f32) -> (f32, f32) {
        if self.increment == 0 {
            return (i, q);
        }
        let index = (self.phase >> 22) as usize;
        self.phase = self.phase.wrapping_add(self.increment);
        let sin = f32::from(SINE[index]) / 32768.;
        let cos = f32::from(SINE[(index + 256) & 1023]) / 32768.;
        (i * cos - q * sin, i * sin + q * cos)
    }
}
fn window(n: usize, taps: usize) -> f32 {
    let a = 2. * PI * n as f32 / (taps - 1) as f32;
    0.42 - 0.5 * libm::cosf(a) + 0.08 * libm::cosf(2. * a)
}
fn sinc(x: f32) -> f32 {
    if libm::fabsf(x) < 0.00001 {
        1.
    } else {
        libm::sinf(PI * x) / (PI * x)
    }
}
pub struct Demodulator {
    channel: Nco,
    // Mirrored rings make each convolution contiguous, without a wrap branch
    // per tap. The real filter is symmetric; the complex filter is conjugate
    // symmetric, so pairs require half as many multiplications.
    dec_history: [(f32, f32); DEC_TAPS * 2],
    dec_coeff: [f32; DEC_TAPS],
    dec_head: usize,
    dec_phase: usize,
    ssb: Sideband,
    pub clipped: u32,
}
impl Demodulator {
    pub fn new(settings: Settings) -> Self {
        let mut s = Self {
            channel: Nco::new(i64::from(settings.offset)),
            dec_history: [(0., 0.); DEC_TAPS * 2],
            dec_coeff: [0.; DEC_TAPS],
            dec_head: 0,
            dec_phase: 0,
            ssb: Sideband::empty(),
            clipped: 0,
        };
        let mut total = 0.;
        for n in 0..DEC_TAPS {
            let t = n as f32 - (DEC_TAPS - 1) as f32 / 2.;
            s.dec_coeff[n] =
                (16_000. / 120_000.) * sinc(16_000. * t / 120_000.) * window(n, DEC_TAPS);
            total += s.dec_coeff[n];
        }
        for c in &mut s.dec_coeff {
            *c /= total;
        }
        s.ssb.configure(settings.mode, settings.low, settings.high);
        s
    }
    fn sample(&mut self, v: f32) -> i16 {
        if !(-32768. ..=32767.).contains(&v) {
            self.clipped = self.clipped.saturating_add(1);
        }
        v.clamp(-32768., 32767.) as i16
    }
    /// Wide I/Q plus an audio sample every ten inputs. The PLL tunes the RF
    /// center directly; only the separate audio/CAT channel needs translation.
    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.rx_dsp"))]
    pub fn process(&mut self, i: i16, q: i16) -> ((i16, i16), Option<i16>) {
        let wide = (i, q);
        let channel = self.channel.rotate(f32::from(i), f32::from(q));
        self.dec_history[self.dec_head] = channel;
        self.dec_history[self.dec_head + DEC_TAPS] = channel;
        let newest = self.dec_head;
        self.dec_head = (self.dec_head + 1) % DEC_TAPS;
        self.dec_phase += 1;
        if self.dec_phase != 5 {
            return (wide, None);
        }
        self.dec_phase = 0;
        let (mut di, mut dq) = (0., 0.);
        let history = &self.dec_history[newest + 1..newest + 1 + DEC_TAPS];
        for ((&c, &(i1, q1)), &(i2, q2)) in self.dec_coeff[..DEC_TAPS / 2]
            .iter()
            .zip(history.iter().rev())
            .zip(history.iter())
        {
            di += c * (i1 + i2);
            dq += c * (q1 + q2);
        }
        di += self.dec_coeff[DEC_TAPS / 2] * history[DEC_TAPS / 2].0;
        dq += self.dec_coeff[DEC_TAPS / 2] * history[DEC_TAPS / 2].1;
        (wide, self.process_24k(di, dq))
    }

    /// Process one complex sample at 24 ksps, producing 12 ksps SSB audio.
    ///
    /// The input is already channel-selected and centered by the CMX918.
    /// Unlike `process`, this entry point does not use the 120 ksps NCO or
    /// the first decimator.
    pub fn process_24k(&mut self, di: f32, dq: f32) -> Option<i16> {
        let value = self.ssb.process(di, dq)?;
        Some(self.sample(value))
    }
}

/// The 24 kHz channel filter shared by Astra and Lionel.
pub(crate) struct Sideband {
    // Float mode stores one bit pattern per word. FT mode packs the signed
    // 16-bit I/Q in the first word so both paths can share the same history.
    history: [[u32; 2]; SSB_TAPS * 2],
    coeff: [(f32, f32); SSB_TAPS / 2 + 1],
    head: usize,
    phase: bool,
    packed: bool,
    ft_mix_phase: u8,
    ft_audio_head: usize,
}

impl Sideband {
    pub(crate) const fn empty() -> Self {
        Self {
            history: [[0; 2]; SSB_TAPS * 2],
            coeff: [(0., 0.); SSB_TAPS / 2 + 1],
            head: 0,
            phase: false,
            packed: false,
            ft_mix_phase: 0,
            ft_audio_head: 0,
        }
    }

    pub(crate) fn reset_history(&mut self) {
        self.history.fill([0; 2]);
        self.head = 0;
        self.phase = false;
        self.packed = false;
    }

    pub(crate) fn configure(&mut self, mode: Mode, low: u16, high: u16) {
        self.reset_history();
        let width = f32::from(high - low);
        let center = f32::from(high + low) / 2.;
        let sign = if mode == Mode::Usb { 1. } else { -1. };
        for n in 0..self.coeff.len() {
            let t = n as f32 - (SSB_TAPS - 1) as f32 / 2.;
            let amplitude = width / 24_000. * sinc(width * t / 24_000.) * window(n, SSB_TAPS);
            let angle = sign * 2. * PI * center * t / 24_000.;
            self.coeff[n] = (amplitude * libm::cosf(angle), amplitude * libm::sinf(angle));
        }
    }

    #[inline]
    pub(crate) fn push_iq(&mut self, di: f32, dq: f32) {
        if self.packed {
            self.unpack_history();
        }
        self.push_history([di.to_bits(), dq.to_bits()]);
    }

    #[inline]
    fn push_history(&mut self, sample: [u32; 2]) {
        self.history[self.head] = sample;
        self.history[self.head + SSB_TAPS] = sample;
        self.head = (self.head + 1) % SSB_TAPS;
    }

    #[inline]
    fn half_rate_tick(&mut self) -> bool {
        self.phase = !self.phase;
        !self.phase
    }

    #[inline]
    pub(crate) fn push_ft_iq(&mut self, i: i16, q: i16) -> bool {
        if !self.packed {
            self.pack_history();
            // The output samples must land on even mixer phases.
            self.ft_mix_phase = u8::from(!self.phase);
            self.ft_audio_head = 0;
        }
        let sample = pack_iq(i, q);
        self.history[self.head][0] = sample;
        self.history[self.head + SSB_TAPS][0] = sample;
        self.head = (self.head + 1) % SSB_TAPS;
        self.ft_mix_phase = (self.ft_mix_phase + 1) & 7;
        self.half_rate_tick()
    }

    #[cold]
    #[inline(never)]
    fn unpack_history(&mut self) {
        for entry in &mut self.history {
            let i = entry[0] as i16;
            let q = (entry[0] >> 16) as i16;
            *entry = [f32::from(i).to_bits(), f32::from(q).to_bits()];
        }
        self.packed = false;
    }

    #[cold]
    #[inline(never)]
    fn pack_history(&mut self) {
        for entry in &mut self.history {
            let [i, q] = entry.map(f32::from_bits);
            *entry = [pack_iq(i as i16, q as i16), 0];
        }
        self.packed = true;
    }

    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.rx_dsp"))]
    pub(crate) fn process(&mut self, di: f32, dq: f32) -> Option<f32> {
        self.push_iq(di, dq);
        if !self.half_rate_tick() {
            return None;
        }
        let mut value = 0.;
        let history = &self.history[self.head..self.head + SSB_TAPS];
        for ((&(re, im), &a), &b) in self.coeff[..SSB_TAPS / 2]
            .iter()
            .zip(history.iter().rev())
            .zip(history.iter())
        {
            let [i1, q1] = a.map(f32::from_bits);
            let [i2, q2] = b.map(f32::from_bits);
            value += re * (i1 + i2) + im * (q2 - q1);
        }
        value += self.coeff[SSB_TAPS / 2].0 * f32::from_bits(history[SSB_TAPS / 2][0]);
        Some(value)
    }

    /// Quarter-rate sideband filter on the CW monitor's float I/Q history.
    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.rx_dsp"))]
    pub(crate) fn ft_audio(&self, lower: bool) -> i16 {
        const HALF: usize = SSB_TAPS / 2;
        #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.rx_dsp_weights"))]
        static WEIGHTS: [f32; HALF] =
            include!(concat!(env!("OUT_DIR"), "/ft_sideband_weights.rs"));
        let history = &self.history[self.head..self.head + SSB_TAPS];
        let mut real = 0.25 * f32::from_bits(history[HALF][0]);
        let mut imag = 0.0;
        // At Fs/4 the sine and cosine kernels repeat every four taps.
        // The fourth coefficient is zero in both kernels.
        for (group, w) in WEIGHTS.chunks_exact(4).enumerate() {
            let t = group * 4 + 1;
            let (a, b) = (history[HALF + t].map(f32::from_bits), history[HALF - t].map(f32::from_bits));
            let (c, d) = (history[HALF + t + 1][1], history[HALF - t - 1][1]);
            let (e, f) = (history[HALF + t + 2].map(f32::from_bits), history[HALF - t - 2].map(f32::from_bits));
            real += w[0] * (a[0] + b[0]) - w[2] * (e[0] + f[0]);
            imag += w[0] * (a[1] - b[1]) + (2.0 * w[1]) * (f32::from_bits(c) - f32::from_bits(d))
                + w[2] * (e[1] - f[1]);
        }
        (if lower { real - imag } else { real + imag }) as i16
    }

    /// Reference sideband filter for the multistage filter's regression test.
    #[cfg(test)]
    #[inline(never)]
    pub(crate) fn ft_audio_fixed(&self, lower: bool) -> i16 {
        const HALF: usize = SSB_TAPS / 2;
        static WEIGHTS: [[[u32; 2]; 3]; HALF / 4] =
            include!(concat!(env!("OUT_DIR"), "/ft_sideband_fixed.rs"));
        let center = self.head + HALF;
        let mut sum = i64::from(self.history[center][0] as i16) * (1 << 15);
        let forward = &self.history[center + 1..=center + HALF];
        let backward = &self.history[center - HALF..center];
        // Swapping the mirrored coefficients conjugates the filter for LSB.
        let side = usize::from(lower);
        for ((newer, older), weights) in forward.chunks_exact(4)
            .zip(backward.rchunks_exact(4)).zip(WEIGHTS.iter())
        {
            for j in 0..3 {
                sum = dual_mac(sum, newer[j][0], weights[j][side]);
                sum = dual_mac(sum, older[3 - j][0], weights[j][side ^ 1]);
            }
        }
        (sum / (1 << 17)).clamp(i64::from(i16::MIN), i64::from(i16::MAX)) as i16
    }
    /// Split the sideband selection into two half-band filters. The first
    /// decimates translated complex audio. The second runs at 12 kHz and
    /// computes only the component needed by the quarter-rate output mixer.
    #[inline(never)]
    pub(crate) fn ft_audio_multistage(&mut self, lower: bool) -> i16 {
        const FAST_TAPS: usize = 25;
        const AUDIO_TAPS: usize = 255;
        // Blackman-windowed half-band kernels at 24 and 12 kHz. INPUT
        // includes the odd-phase mixer gain of sqrt(1/2).
        const INPUT: [f32; 6] = [2.188319969e-01,
            -5.803689491e-02,
            2.161333067e-02,
            -7.115985860e-03,
            1.661749072e-03,
            -1.293001382e-04];
        const AUDIO: [f32; 64] = [3.182300356e-01,
            -1.058639556e-01,
            6.326378321e-02,
            -4.491684728e-02,
            3.465544085e-02,
            -2.807048305e-02,
            2.346641424e-02,
            -2.005217344e-02,
            1.740913158e-02,
            -1.529506573e-02,
            1.356014718e-02,
            -1.210676098e-02,
            1.086861149e-02,
            -9.799113843e-03,
            8.864588475e-03,
            -8.040089777e-03,
            7.306751337e-03,
            -6.650041260e-03,
            6.058583255e-03,
            -5.523340462e-03,
            5.037038215e-03,
            -4.593748006e-03,
            4.188582547e-03,
            -3.817468883e-03,
            3.476977310e-03,
            -3.164190805e-03,
            2.876604317e-03,
            -2.612046336e-03,
            2.368617304e-03,
            -2.144640897e-03,
            1.938625236e-03,
            -1.749231838e-03,
            1.575250659e-03,
            -1.415579950e-03,
            1.269209966e-03,
            -1.135209767e-03,
            1.012716507e-03,
            -9.009267495e-04,
            7.990894330e-04,
            -7.065001780e-04,
            6.224966952e-04,
            -5.464550908e-04,
            4.777869072e-04,
            -4.159367593e-04,
            3.603804556e-04,
            -3.106235061e-04,
            2.661999388e-04,
            -2.266713569e-04,
            1.916261781e-04,
            -1.606790096e-04,
            1.334701157e-04,
            -1.096649447e-04,
            8.895368460e-05,
            -7.105082373e-05,
            5.569469589e-05,
            -4.264699268e-05,
            3.169223005e-05,
            -2.263715846e-05,
            1.531010871e-05,
            -9.560267974e-06,
            5.256882818e-06,
            -2.288387698e-06,
            5.614594912e-07,
            0.000000000e+00];

        let osc = self.ft_mix_phase.wrapping_sub(1) & 7;
        let raw = &self.history[self.head + SSB_TAPS - FAST_TAPS..self.head + SSB_TAPS];
        let (i, q) = shift_ft_iq(raw[12][0], osc.wrapping_sub(12), lower);
        let (mut band_i, mut band_q) = (0.5 * i, 0.5 * q);
        for (pair, &weight) in INPUT.iter().enumerate() {
            let offset = 2 * pair + 1;
            let (new_i, new_q) = shift_ft_iq(raw[12 + offset][0],
                                             osc.wrapping_sub((12 - offset) as u8), lower);
            let (old_i, old_q) = shift_ft_iq(raw[12 - offset][0],
                                             osc.wrapping_sub((12 + offset) as u8), lower);
            band_i += weight * (new_i + old_i);
            band_q += weight * (new_q + old_q);
        }
        // On the FT path the raw packed I/Q uses only word zero of each
        // history entry. Reuse word one for the shorter complex filter.
        let position = 2 * self.ft_audio_head;
        let mirror = position + 2 * AUDIO_TAPS;
        self.history[position][1] = band_i.to_bits();
        self.history[position + 1][1] = band_q.to_bits();
        self.history[mirror][1] = band_i.to_bits();
        self.history[mirror + 1][1] = band_q.to_bits();
        self.ft_audio_head = (self.ft_audio_head + 1) % AUDIO_TAPS;

        let audio = &self.history[2 * self.ft_audio_head..2 * (self.ft_audio_head + AUDIO_TAPS)];
        let axis = usize::from((osc & 2) != 0);
        let center = 2 * (AUDIO_TAPS / 2) + axis;
        let mut sample = 0.5 * f32::from_bits(audio[center][1]);
        for (pair, &weight) in AUDIO.iter().enumerate() {
            let offset = 4 * pair + 2;
            sample += weight * (f32::from_bits(audio[center + offset][1])
                               + f32::from_bits(audio[center - offset][1]));
        }
        let negative = osc == 2 || osc == 4;
        (if negative { -sample } else { sample }) as i16
    }

}

// For odd oscillator phases, the filter coefficient supplies sqrt(1/2).
fn shift_ft_iq(sample: u32, oscillator: u8, lower: bool) -> (f32, f32) {
    let i = f32::from(sample as i16);
    let mut q = f32::from((sample >> 16) as i16);
    if lower { q = -q; }
    match oscillator & 7 {
        0 => (i, q),
        1 => (i + q, q - i),
        2 => (q, -i),
        3 => (q - i, -i - q),
        4 => (-i, -q),
        5 => (-i - q, i - q),
        6 => (-q, i),
        _ => (i - q, i + q),
    }
}

fn pack_iq(i: i16, q: i16) -> u32 {
    u32::from(i as u16) | (u32::from(q as u16) << 16)
}

#[cfg(test)]
#[inline(always)]
fn dual_mac(sum: i64, samples: u32, weights: u32) -> i64 {
    #[cfg(target_arch = "arm")]
    {
        let mut low = sum as u32;
        let mut high = (sum >> 32) as u32;
        // Both words contain two signed 16-bit lanes. The long accumulator
        // holds the worst-case sum even with full-scale I and Q on every tap.
        unsafe {
            core::arch::asm!(
                ".cpu cortex-m33",
                "smlald {low}, {high}, {samples}, {weights}",
                low = inout(reg) low,
                high = inout(reg) high,
                samples = in(reg) samples,
                weights = in(reg) weights,
                options(pure, nomem, nostack, preserves_flags),
            );
        }
        i64::from(high as i32) << 32 | i64::from(low)
    }
    #[cfg(not(target_arch = "arm"))]
    {
        sum + i64::from(samples as i16) * i64::from(weights as i16)
            + i64::from((samples >> 16) as i16) * i64::from((weights >> 16) as i16)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn switching_to_packed_ft_history_keeps_listening_phase_and_samples() {
        let mut reference = Sideband::empty();
        let mut shared = Sideband::empty();
        reference.configure(Mode::Usb, 300, 2700);
        shared.configure(Mode::Usb, 300, 2700);
        for n in 0i32..2000 {
            let i = (n * 733) as i16;
            let q = (n * 1031) as i16;
            let expected = reference.process(f32::from(i), f32::from(q));
            if (515..1514).contains(&n) {
                assert_eq!(shared.push_ft_iq(i, q), expected.is_some());
            } else {
                assert_eq!(shared.process(f32::from(i), f32::from(q)), expected);
            }
        }
    }

    #[test]
    fn multistage_ft_preserves_the_audio_band_and_rejects_the_image() {
        fn measure(frequency: f32, lower: bool) -> (f64, f64) {
            let mut reference = Sideband::empty();
            let mut trial = Sideband::empty();
            let (mut original_power, mut new_power) = (0., 0.);
            let mut samples = 0;
            for k in 0..24_000 {
                let t = 2. * PI * frequency * k as f32 / 24_000.;
                let i = (12_000. * libm::cosf(t)) as i16;
                let q = (12_000. * libm::sinf(t)) as i16;
                let old_ready = reference.push_ft_iq(i, q);
                let new_ready = trial.push_ft_iq(i, q);
                assert_eq!(old_ready, new_ready);
                if old_ready {
                    let old = reference.ft_audio_fixed(lower);
                    let new = trial.ft_audio_multistage(lower);
                    if k > 2000 {
                        original_power += f64::from(old).powi(2);
                        new_power += f64::from(new).powi(2);
                        samples += 1;
                    }
                }
            }
            (libm::sqrt(original_power / f64::from(samples)), libm::sqrt(new_power / f64::from(samples)))
        }
        for f in [100., 500., 1500., 2950., 5850.] {
            for lower in [false, true] {
                let signed = if lower { -f } else { f };
                let (old, new) = measure(signed, lower);
                assert!((old - new).abs() < 0.06 * old, "audio {signed} Hz {old} / {new}");
            }
        }
        for f in [500., 1500., 2950., 5850.] {
            let (_, image) = measure(-f, false);
            assert!(image < 5., "image {f} Hz {image}");
        }
    }

    #[test]
    fn narrow_input_selects_sideband_and_delivers_half_rate() {
        fn tone(mode: Mode, frequency: f64) -> (f64, usize) {
            let settings = Settings {
                mode,
                low: 300,
                high: 2700,
                ..Settings::default()
            };
            let mut decoder = Demodulator::new(settings);
            let mut energy = 0.0;
            let mut count = 0;
            let mut total = 0;
            for n in 0..24_000 {
                let phase = core::f64::consts::TAU * frequency * f64::from(n) / 24_000.0;
                if let Some(sample) = decoder.process_24k(
                    (12_000.0 * libm::cos(phase)) as f32,
                    (12_000.0 * libm::sin(phase)) as f32,
                ) {
                    total += 1;
                    if n >= 2_000 {
                        energy += f64::from(sample).powi(2);
                        count += 1;
                    }
                }
            }
            (libm::sqrt(energy / count as f64), total)
        }
        for (mode, wanted_hz) in [(Mode::Usb, 1500.0), (Mode::Lsb, -1500.0)] {
            let (wanted, count) = tone(mode, wanted_hz);
            let (opposite, _) = tone(mode, -wanted_hz);
            assert_eq!(count, 12_000);
            assert!((8000.0..9000.0).contains(&wanted), "{wanted}");
            assert!(opposite < wanted / 1000.0, "{opposite}/{wanted}");
        }
    }
    #[test]
    fn channel_error_tracks_nco_quantization_sign_and_zero() {
        assert_eq!(channel_error_micro_hz(0), 0);
        assert_eq!(channel_error_micro_hz(15_000), 0);
        assert_eq!(channel_error_micro_hz(10_000), -9);
        assert_eq!(channel_error_micro_hz(-10_000), 9);
    }
    // Straight convolution oracle: deliberately does not use mirrored rings or
    // coefficient symmetry. Exercise wrap boundaries with broadband input.
    fn full_convolution(d: &mut Demodulator, i: i16, q: i16) -> ((i16, i16), Option<i16>) {
        let wide = (i, q);
        d.dec_history[d.dec_head] = d.channel.rotate(f32::from(i), f32::from(q));
        let newest = d.dec_head;
        d.dec_head = (d.dec_head + 1) % DEC_TAPS;
        d.dec_phase += 1;
        if d.dec_phase != 5 {
            return (wide, None);
        }
        d.dec_phase = 0;
        let (mut di, mut dq) = (0., 0.);
        for (n, &c) in d.dec_coeff.iter().enumerate() {
            let (i, q) = d.dec_history[(newest + DEC_TAPS - n) % DEC_TAPS];
            di += c * i;
            dq += c * q;
        }
        let ssb = &mut d.ssb;
        ssb.history[ssb.head] = [di.to_bits(), dq.to_bits()];
        let newest = ssb.head;
        ssb.head = (ssb.head + 1) % SSB_TAPS;
        ssb.phase = !ssb.phase;
        if ssb.phase {
            return (wide, None);
        }
        let mut value = 0.;
        for n in 0..SSB_TAPS {
            let (re, im) = ssb.coeff[n.min(SSB_TAPS - 1 - n)];
            let im = if n > SSB_TAPS / 2 { -im } else { im };
            let [i, q] = ssb.history[(newest + SSB_TAPS - n) % SSB_TAPS].map(f32::from_bits);
            value += re * i - im * q;
        }
        (wide, Some(d.sample(value)))
    }
    #[test]
    fn symmetric_convolution_matches_full_filter() {
        for offset in [-45_000, 0, 45_000] {
            for mode in [Mode::Usb, Mode::Lsb] {
                let settings = Settings {
                    dial: 14_200_049,
                    offset,
                    mode,
                    low: 0,
                    high: 5000,
                    ..Settings::default()
                };
                let mut fast = Demodulator::new(settings);
                let mut reference = Demodulator::new(settings);
                let mut random = 0x918u32;
                for _ in 0..20_000 {
                    random = random.wrapping_mul(1664525).wrapping_add(1013904223);
                    let i = (random >> 16) as i16;
                    random = random.wrapping_mul(1664525).wrapping_add(1013904223);
                    let q = (random >> 16) as i16;
                    let (wide, audio) = fast.process(i, q);
                    let (expected_wide, expected_audio) = full_convolution(&mut reference, i, q);
                    assert_eq!(wide, expected_wide);
                    match (audio, expected_audio) {
                        (Some(a), Some(b)) => assert!((i32::from(a) - i32::from(b)).abs() <= 1),
                        (None, None) => {}
                        _ => panic!("Decimation phase differs"),
                    }
                }
            }
        }
    }
    fn tone(s: Settings, hz: f64) -> f64 {
        let mut d = Demodulator::new(s);
        let mut e = 0.;
        let mut count = 0;
        for n in 0..24_000 {
            let p = core::f64::consts::TAU * hz * n as f64 / 120_000.;
            if let (_, Some(v)) = d.process(
                (12_000. * libm::cos(p)) as i16,
                (12_000. * libm::sin(p)) as i16,
            ) && n > 12_000
            {
                e += f64::from(v).powi(2);
                count += 1;
            }
        }
        libm::sqrt(e / count as f64)
    }
    #[test]
    fn translated_sidebands_and_aliases() {
        for offset in [-45_000, 0, 45_000] {
            for mode in [Mode::Usb, Mode::Lsb] {
                let s = Settings {
                    offset,
                    mode,
                    dial: 14_200_049,
                    ..Settings::default()
                };
                assert_eq!(s.center(), i64::from(s.hardware().frequency));
                let sign = if mode == Mode::Usb { 1. } else { -1. };
                let f = offset as f64;
                let wanted = tone(s, f + sign * 1500.);
                assert!(
                    (8000. ..9000.).contains(&wanted),
                    "{offset} {mode:?}: {wanted}"
                );
                assert!(tone(s, f - sign * 1500.) < wanted / 1000.);
                assert!(tone(s, f + sign * 25_500.) < wanted / 1000.);
            }
        }
    }
    #[test]
    fn configurable_filter_and_reset() {
        let s = Settings {
            low: 1200,
            high: 1800,
            ..Settings::default()
        };
        assert!(tone(s, 1500.) > 8000.);
        assert!(tone(s, 800.) < 10.);
        let mut d = Demodulator::new(s);
        let mut count = 0;
        for _ in 0..12_000 {
            if let (_, Some(v)) = d.process(0, 0) {
                assert_eq!(v, 0);
                count += 1;
            }
        }
        assert_eq!(count, 1200);
    }
}
