//! Receiver demodulators and anti-aliasing audio filters.

const INPUT_RATE: f32 = 480_000.0;
const AUDIO_RATE: f32 = 48_000.0;
const WIDE_TAPS: usize = 201;
const USB_TAPS: usize = 129;

/// Fast phase angle with a bounded polynomial over the reduced interval.
fn phase_angle(y: f32, x: f32) -> f32 {
    if x == 0.0 && y == 0.0 {
        return 0.0;
    }
    let ax = libm::fabsf(x);
    let ay = libm::fabsf(y);
    let swapped = ay > ax;
    let z = if swapped { ax / ay } else { ay / ax };
    let z2 = z * z;
    let angle = z
        * (0.999_866
            + z2 * (-0.330_299_5 + z2 * (0.180_141 + z2 * (-0.085_133 + z2 * 0.020_835_1))));
    let mut angle = if swapped {
        core::f32::consts::FRAC_PI_2 - angle
    } else {
        angle
    };
    if x < 0.0 {
        angle = core::f32::consts::PI - angle;
    }
    if y < 0.0 { -angle } else { angle }
}

/// Construct Astra's sideband filter for the selected Lionel passband.
pub fn sideband(settings: &crate::lionel::Settings) -> Option<crate::dsp::Demodulator> {
    let mode = match settings.mode {
        crate::lionel::Mode::Lsb => crate::cat::Mode::Lsb,
        crate::lionel::Mode::Usb => crate::cat::Mode::Usb,
        _ => return None,
    };
    let width = settings.filter();
    if !settings.mode.filters().contains(&width) {
        return None;
    }
    Some(crate::dsp::Demodulator::new(crate::astra::Settings {
        mode,
        low: 300,
        high: 300 + width,
        offset: 0,
        ..crate::astra::Settings::default()
    }))
}

/// A single pair of audio samples generated from one input I/Q frame.
/// The speaker is 12 ksps except in WFM, where it is 48 ksps.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct AudioFrame {
    pub speaker: Option<i16>,
    pub usb: Option<i16>,
    /// Unfiltered AM envelope or 160 ksample/s FM multiplex when requested.
    pub decoder: Option<i16>,
}

pub enum ReceiveDsp {
    Sideband(crate::dsp::Demodulator),
    Cw(Cw),
    Am(Am),
    Nfm(Nfm),
    Wfm(Wfm),
}

impl ReceiveDsp {
    pub fn new(settings: &crate::lionel::Settings) -> Option<Self> {
        use crate::lionel::Mode;
        match settings.mode {
            Mode::Lsb | Mode::Usb => sideband(settings).map(Self::Sideband),
            Mode::Cw => Cw::new(settings.filter(), settings.cw_pitch).map(Self::Cw),
            Mode::Am => Am::new(settings.filter()).map(Self::Am),
            Mode::Nfm => {
                Nfm::new(settings.filter(), f32::from(settings.squelch) / 100.0).map(Self::Nfm)
            }
            Mode::Wfm => Wfm::with_squelch(
                settings.filter(),
                settings.wfm_deemphasis_us,
                f32::from(settings.squelch) / 100.0,
            )
            .map(Self::Wfm),
        }
    }

    pub fn process(&mut self, i: i16, q: i16) -> AudioFrame {
        self.process_for_decoder(i, q, false)
    }
    /// Selects an auxiliary signal without altering speaker or USB output.
    pub fn process_for_decoder(&mut self, i: i16, q: i16, enabled: bool) -> AudioFrame {
        fn pcm(value: f32) -> i16 {
            (value * 32767.0).clamp(-32768.0, 32767.0) as i16
        }
        match self {
            Self::Am(decoder) => {
                let (audio, envelope) = decoder.process_with_envelope(i, q);
                AudioFrame {
                    speaker: audio.map(pcm),
                    usb: audio.map(pcm),
                    decoder: if enabled { envelope.map(pcm) } else { None },
                }
            }
            Self::Wfm(decoder) => {
                let (speaker, usb, mpx) = decoder.process_with_multiplex(i, q, enabled);
                AudioFrame {
                    speaker: speaker.map(pcm),
                    usb: usb.map(pcm),
                    decoder: mpx.map(pcm),
                }
            }
            other => {
                let audio = match other {
                    Self::Sideband(d) => d.process_24k(f32::from(i), f32::from(q)),
                    Self::Cw(d) => Some(pcm(d.process(i, q))),
                    Self::Nfm(d) => d.process(i, q).map(pcm),
                    _ => unreachable!(),
                };
                AudioFrame {
                    speaker: audio,
                    usb: audio,
                    decoder: if enabled { audio } else { None },
                }
            }
        }
    }
}

fn lowpass<const N: usize>(cutoff: f32, rate: f32) -> [f32; N] {
    let mut coefficients = [0.0; N];
    let mut sum = 0.0;
    let pi = core::f32::consts::PI;
    for (index, value) in coefficients.iter_mut().enumerate() {
        let position = index as f32 - (N - 1) as f32 / 2.0;
        let normalized = 2.0 * cutoff / rate;
        let sinc = if position == 0.0 {
            normalized
        } else {
            libm::sinf(pi * normalized * position) / (pi * position)
        };
        let angle = 2.0 * pi * index as f32 / (N - 1) as f32;
        let window = 0.42 - 0.5 * libm::cosf(angle) + 0.08 * libm::cosf(2.0 * angle);
        *value = sinc * window;
        sum += *value;
    }
    for value in &mut coefficients {
        *value /= sum;
    }
    coefficients
}

struct Fir<const N: usize> {
    coefficients: [f32; N],
    samples: [f32; N],
    next: usize,
}

impl<const N: usize> Fir<N> {
    fn new(cutoff: f32, rate: f32) -> Self {
        Self {
            coefficients: lowpass(cutoff, rate),
            samples: [0.0; N],
            next: 0,
        }
    }

    fn push(&mut self, value: f32) {
        self.samples[self.next] = value;
        self.next = (self.next + 1) % N;
    }

    fn output(&self) -> f32 {
        let mut sum = 0.0;
        let mut newest = if self.next == 0 { N - 1 } else { self.next - 1 };
        let mut oldest = self.next;
        let mut offset = 0;
        while offset < N / 2 {
            // Process contiguous spans on either side of the ring. This
            // moves both wrap decisions out of the per-tap inner loop.
            let count = (N / 2 - offset).min(N - oldest).min(newest + 1);
            let older = &self.samples[oldest..oldest + count];
            let newer = &self.samples[newest + 1 - count..=newest];
            for ((old, new), coefficient) in older
                .iter()
                .zip(newer.iter().rev())
                .zip(&self.coefficients[offset..offset + count])
            {
                sum += coefficient * (new + old);
            }
            offset += count;
            oldest += count;
            if oldest == N {
                oldest = 0;
            }
            newest = if newest + 1 == count {
                N - 1
            } else {
                newest - count
            };
        }
        if N % 2 != 0 {
            sum += self.coefficients[N / 2] * self.samples[newest];
        }
        sum
    }
}

pub struct Wfm {
    previous: Option<(f32, f32)>,
    wide: Fir<WIDE_TAPS>,
    usb: Fir<USB_TAPS>,
    multiplex: Fir<65>,
    multiplex_phase: u8,
    wide_phase: u8,
    usb_phase: u8,
    deemphasis: f32,
    deemphasis_alpha: f32,
    pilot_x1: f32,
    pilot_x2: f32,
    pilot_y1: f32,
    pilot_y2: f32,
    pilot_cos: f32,
    pilot_gain: f32,
    squelch_power: f32,
    squelch_threshold: f32,
    squelch_open: bool,
}

impl Wfm {
    /// The cutoff must be 8, 12 or 15 kHz, and de-emphasis 50 or 75 µs.
    pub fn new(cutoff: u16, deemphasis_us: u8) -> Option<Self> {
        Self::with_squelch(cutoff, deemphasis_us, 0.0)
    }

    /// Squelch threshold is normalized I/Q amplitude, as for narrow FM.
    pub fn with_squelch(cutoff: u16, deemphasis_us: u8, threshold: f32) -> Option<Self> {
        if ![8000, 12000, 15000].contains(&cutoff)
            || ![50, 75].contains(&deemphasis_us)
            || !(0.0..=1.0).contains(&threshold)
        {
            return None;
        }
        let alpha = 1.0 - libm::expf(-1.0 / (AUDIO_RATE * f32::from(deemphasis_us) * 1e-6));
        let pilot_cos = libm::cosf(2.0 * core::f32::consts::PI * 19_000.0 / AUDIO_RATE);
        const RADIUS: f32 = 0.97;
        let pilot_gain =
            (1.0 - 2.0 * RADIUS * pilot_cos + RADIUS * RADIUS) / (2.0 - 2.0 * pilot_cos);
        Some(Self {
            previous: None,
            wide: Fir::new(f32::from(cutoff), INPUT_RATE),
            usb: Fir::new(4500.0, AUDIO_RATE),
            multiplex: Fir::new(68_000.0, INPUT_RATE),
            multiplex_phase: 0,
            wide_phase: 0,
            usb_phase: 0,
            deemphasis: 0.0,
            deemphasis_alpha: alpha,
            pilot_x1: 0.0,
            pilot_x2: 0.0,
            pilot_y1: 0.0,
            pilot_y2: 0.0,
            pilot_cos,
            pilot_gain,
            squelch_power: 0.0,
            squelch_threshold: threshold * threshold,
            squelch_open: threshold == 0.0,
        })
    }

    /// Values are normalized to ±1 at ±75 kHz deviation.
    pub fn process(&mut self, i: i16, q: i16) -> (Option<f32>, Option<f32>) {
        let (speaker, usb, _) = self.process_with_multiplex(i, q, false);
        (speaker, usb)
    }
    /// 160 ksample/s FM composite, before mono filtering and de-emphasis.
    pub fn process_with_multiplex(
        &mut self,
        i: i16,
        q: i16,
        enabled: bool,
    ) -> (Option<f32>, Option<f32>, Option<f32>) {
        let current = (f32::from(i), f32::from(q));
        let phase = match self.previous.replace(current) {
            Some((previous_i, previous_q)) => {
                let real = previous_i * current.0 + previous_q * current.1;
                let imaginary = previous_i * current.1 - previous_q * current.0;
                phase_angle(imaginary, real) * INPUT_RATE / (2.0 * core::f32::consts::PI * 75_000.0)
            }
            None => 0.0,
        };
        // Sample signal power at 48 kHz to avoid a square root at the 480 kHz
        // input rate. The squared closing threshold represents 80% amplitude.
        if self.wide_phase == 0 {
            let power = (current.0 * current.0 + current.1 * current.1) / (32768.0 * 32768.0);
            self.squelch_power += 0.001 * (power - self.squelch_power);
            let threshold = if self.squelch_open {
                self.squelch_threshold * 0.64
            } else {
                self.squelch_threshold
            };
            self.squelch_open = self.squelch_power >= threshold;
        }
        let mpx = if enabled {
            self.multiplex.push(phase);
            self.multiplex_phase += 1;
            if self.multiplex_phase == 3 {
                self.multiplex_phase = 0;
                Some(self.multiplex.output())
            } else {
                None
            }
        } else {
            None
        };
        self.wide.push(if self.squelch_open { phase } else { 0.0 });
        self.wide_phase += 1;
        if self.wide_phase < 10 {
            return (None, None, mpx);
        }
        self.wide_phase = 0;
        let filtered = self.wide.output();
        // Suppress the broadcast stereo pilot before it reaches the mono output.
        const RADIUS: f32 = 0.97;
        let notched = self.pilot_gain
            * (filtered - 2.0 * self.pilot_cos * self.pilot_x1 + self.pilot_x2)
            + 2.0 * RADIUS * self.pilot_cos * self.pilot_y1
            - RADIUS * RADIUS * self.pilot_y2;
        self.pilot_x2 = self.pilot_x1;
        self.pilot_x1 = filtered;
        self.pilot_y2 = self.pilot_y1;
        self.pilot_y1 = notched;
        self.deemphasis += self.deemphasis_alpha * (notched - self.deemphasis);
        self.usb.push(self.deemphasis);
        self.usb_phase += 1;
        let usb = if self.usb_phase == 4 {
            self.usb_phase = 0;
            Some(self.usb.output())
        } else {
            None
        };
        (Some(self.deemphasis), usb, mpx)
    }
}

/// AM envelope demodulation from 24 ksps I/Q to 12 ksps audio.
pub struct Am {
    i: Fir<81>,
    q: Fir<81>,
    audio: Fir<81>,
    carrier: f32,
    phase: bool,
}

impl Am {
    pub fn new(cutoff: u16) -> Option<Self> {
        if ![2500, 3500, 4500].contains(&cutoff) {
            return None;
        }
        Some(Self {
            i: Fir::new(f32::from(cutoff), 24_000.0),
            q: Fir::new(f32::from(cutoff), 24_000.0),
            audio: Fir::new(f32::from(cutoff), 24_000.0),
            carrier: 0.0,
            phase: false,
        })
    }

    pub fn process(&mut self, i: i16, q: i16) -> Option<f32> {
        self.process_with_envelope(i, q).0
    }
    pub fn process_with_envelope(&mut self, i: i16, q: i16) -> (Option<f32>, Option<f32>) {
        self.i.push(f32::from(i) / 32768.0);
        self.q.push(f32::from(q) / 32768.0);
        let (i, q) = (self.i.output(), self.q.output());
        let envelope = libm::sqrtf(i * i + q * q);
        self.carrier += 0.001 * (envelope - self.carrier);
        self.audio.push(envelope - self.carrier);
        self.phase = !self.phase;
        if self.phase {
            (None, None)
        } else {
            (Some(self.audio.output()), Some(envelope))
        }
    }
}

/// Narrow-FM demodulation from 48 ksps I/Q to 12 ksps audio.
pub struct Nfm {
    i: Fir<81>,
    q: Fir<81>,
    audio: Fir<81>,
    previous: Option<(f32, f32)>,
    phase: u8,
    deemphasis: f32,
    audio_dc: f32,
    level: f32,
    threshold: f32,
    open: bool,
    deemphasis_alpha: f32,
}

impl Nfm {
    /// Threshold is the normalized complex RMS amplitude, from 0 to 1.
    pub fn new(cutoff: u16, threshold: f32) -> Option<Self> {
        if ![2200, 2700, 3000].contains(&cutoff) || !(0.0..=1.0).contains(&threshold) {
            return None;
        }
        Some(Self {
            i: Fir::new(7500.0, 48_000.0),
            q: Fir::new(7500.0, 48_000.0),
            audio: Fir::new(f32::from(cutoff), 48_000.0),
            previous: None,
            phase: 0,
            deemphasis: 0.0,
            audio_dc: 0.0,
            level: 0.0,
            threshold,
            open: false,
            deemphasis_alpha: 1.0 - libm::expf(-1.0 / (12_000.0 * 750e-6)),
        })
    }

    pub fn process(&mut self, i: i16, q: i16) -> Option<f32> {
        self.i.push(f32::from(i) / 32768.0);
        self.q.push(f32::from(q) / 32768.0);
        let current = (self.i.output(), self.q.output());
        let amplitude = libm::sqrtf(current.0 * current.0 + current.1 * current.1);
        self.level += 0.001 * (amplitude - self.level);
        if self.open {
            self.open = self.level >= self.threshold * 0.8;
        } else {
            self.open = self.level >= self.threshold;
        }
        let phase = match self.previous.replace(current) {
            Some((i, q)) if amplitude > 0.00001 => {
                phase_angle(i * current.1 - q * current.0, i * current.0 + q * current.1) * 48_000.0
                    / (2.0 * core::f32::consts::PI * 2500.0)
            }
            _ => 0.0,
        };
        self.audio.push(if self.open { phase } else { 0.0 });
        self.phase += 1;
        if self.phase != 4 {
            return None;
        }
        self.phase = 0;
        let sample = self.audio.output();
        // Remove discriminator DC and apply 750 us voice de-emphasis.
        self.audio_dc += 0.01 * (sample - self.audio_dc);
        self.deemphasis += self.deemphasis_alpha * (sample - self.audio_dc - self.deemphasis);
        Some(self.deemphasis)
    }
}

/// CW channel selection and beat-frequency oscillator at 12 ksps.
pub struct Cw {
    i: Fir<513>,
    q: Fir<513>,
    phase: u32,
    increment: u32,
}

impl Cw {
    pub fn new(width: u16, pitch: u16) -> Option<Self> {
        if ![250, 500, 800].contains(&width) || ![500, 700, 900].contains(&pitch) {
            return None;
        }
        Some(Self {
            i: Fir::new(f32::from(width) / 2.0, 12_000.0),
            q: Fir::new(f32::from(width) / 2.0, 12_000.0),
            phase: 0,
            increment: ((u64::from(pitch) << 32) / 12_000) as u32,
        })
    }

    pub fn process(&mut self, i: i16, q: i16) -> f32 {
        self.i.push(f32::from(i) / 32768.0);
        self.q.push(f32::from(q) / 32768.0);
        let index = (self.phase >> 22) as usize;
        self.phase = self.phase.wrapping_add(self.increment);
        let sin = f32::from(crate::dsp_tables::SINE[index]) / 32768.0;
        let cos = f32::from(crate::dsp_tables::SINE[(index + 256) & 1023]) / 32768.0;
        self.i.output() * cos - self.q.output() * sin
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phase_approximation_matches_reference_in_all_quadrants() {
        for n in -4000..=4000 {
            let angle = n as f32 * core::f32::consts::PI / 4000.0;
            let (sin, cos) = (libm::sinf(angle), libm::cosf(angle));
            let error = (phase_angle(sin, cos) - libm::atan2f(sin, cos)).abs();
            assert!(error < 0.0001, "angle={angle} error={error}");
        }
        assert_eq!(phase_angle(0.0, 0.0), 0.0);
    }

    #[test]
    fn common_receive_path_emits_the_expected_rates_for_all_modes() {
        use crate::lionel::{Mode, Settings};
        for mode in [
            Mode::Lsb,
            Mode::Usb,
            Mode::Cw,
            Mode::Am,
            Mode::Nfm,
            Mode::Wfm,
        ] {
            let settings = Settings {
                mode,
                ..Settings::default()
            };
            let mut decoder = ReceiveDsp::new(&settings).unwrap();
            let input_count = mode.profile().iq_rate / 10;
            let mut speaker = 0;
            let mut usb = 0;
            for _ in 0..input_count {
                let frame = decoder.process(8000, 0);
                speaker += usize::from(frame.speaker.is_some());
                usb += usize::from(frame.usb.is_some());
                if mode != Mode::Wfm {
                    assert_eq!(frame.speaker, frame.usb);
                }
            }
            assert_eq!(
                speaker,
                (mode.profile().audio_rate / 10) as usize,
                "{mode:?}"
            );
            assert_eq!(usb, 1200, "{mode:?}");
        }
    }

    #[test]
    fn symmetric_filter_matches_direct_convolution_across_wraps() {
        let mut filter = Fir::<81>::new(2700.0, 48_000.0);
        let mut history = [0.0f32; 81];
        let mut next = 0usize;
        for n in 0..500 {
            let sample = libm::sinf(n as f32 * 0.723);
            filter.push(sample);
            history[next] = sample;
            next = (next + 1) % history.len();
            let mut expected = 0.0;
            for (tap, coefficient) in filter.coefficients.iter().enumerate() {
                expected += coefficient * history[(next + history.len() - 1 - tap) % history.len()];
            }
            assert!((filter.output() - expected).abs() < 1e-5);
        }
    }

    #[test]
    fn am_recovers_modulation_and_produces_12_ksps() {
        fn rms(depth: f64) -> (f64, usize) {
            let mut demod = Am::new(3500).unwrap();
            let mut energy = 0.0;
            let mut measured = 0;
            let mut outputs = 0;
            for n in 0..48_000 {
                let envelope = 12_000.0
                    * (1.0
                        + depth
                            * libm::sin(
                                2.0 * core::f64::consts::PI * 1000.0 * n as f64 / 24_000.0,
                            ));
                if let Some(value) = demod.process(envelope as i16, 0) {
                    outputs += 1;
                    if n > 24_000 {
                        energy += f64::from(value).powi(2);
                        measured += 1;
                    }
                }
            }
            (libm::sqrt(energy / f64::from(measured)), outputs)
        }
        let (half, count) = rms(0.5);
        let (quarter, _) = rms(0.25);
        assert_eq!(count, 24_000);
        assert!((half / quarter - 2.0).abs() < 0.02);
    }

    #[test]
    fn cw_beat_pitch_and_adjacent_rejection() {
        fn energy(offset: f64) -> f64 {
            let mut decoder = Cw::new(500, 700).unwrap();
            let mut energy = 0.0;
            for n in 0..12_000 {
                let angle = 2.0 * core::f64::consts::PI * offset * n as f64 / 12_000.0;
                let value = decoder.process(
                    (12000.0 * libm::cos(angle)) as i16,
                    (12000.0 * libm::sin(angle)) as i16,
                );
                if n > 3000 {
                    energy += f64::from(value).powi(2);
                }
            }
            libm::sqrt(energy / 8999.0)
        }
        let wanted = energy(0.0);
        let rejected = energy(1000.0);
        assert!(wanted > 0.2);
        assert!(rejected < wanted * 0.005, "{rejected} / {wanted}");
        let mut decoder = Cw::new(500, 700).unwrap();
        let mut at_700 = (0.0f64, 0.0f64);
        let mut at_900 = (0.0f64, 0.0f64);
        for n in 0..12_000 {
            let sample = f64::from(decoder.process(12_000, 0));
            if n >= 6000 {
                let phase = 2.0 * core::f64::consts::PI * n as f64 / 12_000.0;
                at_700.0 += sample * libm::cos(700.0 * phase);
                at_700.1 += sample * libm::sin(700.0 * phase);
                at_900.0 += sample * libm::cos(900.0 * phase);
                at_900.1 += sample * libm::sin(900.0 * phase);
            }
        }
        assert!(at_700.0.hypot(at_700.1) > 100.0 * at_900.0.hypot(at_900.1));
    }

    #[test]
    fn nfm_squelch_tracks_signal_and_mutes_lost_carrier() {
        let mut demod = Nfm::new(2700, 0.1).unwrap();
        let mut phase = 0.0f64;
        let mut output_count = 0;
        let mut energy = 0.0;
        for n in 0..96_000 {
            let modulation = libm::sin(2.0 * core::f64::consts::PI * 1000.0 * n as f64 / 48_000.0);
            phase += 2.0 * core::f64::consts::PI * 2500.0 * modulation / 48_000.0;
            if let Some(value) = demod.process(
                (16000.0 * libm::cos(phase)) as i16,
                (16000.0 * libm::sin(phase)) as i16,
            ) {
                output_count += 1;
                if n > 48_000 {
                    energy += f64::from(value).powi(2);
                }
            }
        }
        assert_eq!(output_count, 24_000);
        assert!(energy > 10.0);
        for _ in 0..96_000 {
            demod.process(0, 0);
        }
        assert!(!demod.open);
        assert!(demod.deemphasis.abs() < 0.001);
    }

    #[test]
    fn nfm_squelch_hysteresis_is_repeatable_on_both_audio_paths() {
        let settings = crate::lionel::Settings {
            mode: crate::lionel::Mode::Nfm,
            squelch: 25,
            ..crate::lionel::Settings::default()
        };
        let mut decoder = ReceiveDsp::new(&settings).unwrap();
        let mut phase = 0.0_f64;
        let mut sample_index = 0_u64;
        // Exercise the hysteresis band from both sides, then reopen.
        for (amplitude, audible) in [
            (0.22, false),
            (0.30, true),
            (0.22, true),
            (0.15, false),
            (0.30, true),
        ] {
            let mut energy = 0.0_f64;
            for n in 0..24_000 {
                let modulation = libm::sin(
                    2.0 * core::f64::consts::PI * 1000.0 * sample_index as f64 / 48_000.0,
                );
                phase += 2.0 * core::f64::consts::PI * 1_000.0 * modulation / 48_000.0;
                sample_index += 1;
                let frame = decoder.process(
                    (32767.0 * amplitude * libm::cos(phase)) as i16,
                    (32767.0 * amplitude * libm::sin(phase)) as i16,
                );
                assert_eq!(frame.speaker, frame.usb);
                if n >= 18_000 {
                    energy += f64::from(frame.speaker.unwrap_or(0)).powi(2);
                }
            }
            if audible {
                assert!(energy > 1e7, "{amplitude}: {energy}");
            } else {
                assert!(energy < 1e5, "{amplitude}: {energy}");
            }
        }
    }

    #[test]
    fn wfm_squelch_hysteresis_gates_both_audio_outputs() {
        let settings = crate::lionel::Settings {
            mode: crate::lionel::Mode::Wfm,
            squelch: 25,
            ..crate::lionel::Settings::default()
        };
        let mut decoder = ReceiveDsp::new(&settings).unwrap();
        let mut phase = 0.0_f64;
        let mut sample_index = 0_u64;
        // 22% stays closed before opening, but remains open after 30%.
        for (amplitude, audible) in [(0.22, false), (0.30, true), (0.22, true), (0.15, false)] {
            let (mut speaker_energy, mut usb_energy) = (0.0_f64, 0.0_f64);
            for n in 0..96_000 {
                let modulation = libm::sin(
                    2.0 * core::f64::consts::PI * 1000.0 * sample_index as f64 / 480_000.0,
                );
                phase += 2.0 * core::f64::consts::PI * 30_000.0 * modulation / 480_000.0;
                sample_index += 1;
                let frame = decoder.process(
                    (32767.0 * amplitude * libm::cos(phase)) as i16,
                    (32767.0 * amplitude * libm::sin(phase)) as i16,
                );
                if n >= 72_000 {
                    speaker_energy += f64::from(frame.speaker.unwrap_or(0)).powi(2);
                    usb_energy += f64::from(frame.usb.unwrap_or(0)).powi(2);
                }
            }
            if audible {
                assert!(
                    speaker_energy > 1e8 && usb_energy > 1e7,
                    "{amplitude}: {speaker_energy}, {usb_energy}"
                );
            } else {
                assert!(
                    speaker_energy < 1e5 && usb_energy < 1e5,
                    "{amplitude}: {speaker_energy}, {usb_energy}"
                );
            }
        }
    }

    #[test]
    fn discriminator_tracks_known_deviation_and_sample_rates() {
        let mut decoder = Wfm::new(15000, 50).unwrap();
        let mut phase = 0.0f64;
        let mut sum = 0.0f64;
        let mut speaker = 0;
        let mut usb = 0;
        for n in 0..48_000 {
            phase += 2.0 * core::f64::consts::PI * 37_500.0 / 480_000.0;
            let i = (16_000.0 * libm::cos(phase)) as i16;
            let q = (16_000.0 * libm::sin(phase)) as i16;
            let (a, b) = decoder.process(i, q);
            if let Some(a) = a {
                speaker += 1;
                if n > 24_000 {
                    sum += f64::from(a);
                }
            }
            usb += usize::from(b.is_some());
        }
        assert_eq!(speaker, 4_800);
        assert_eq!(usb, 1_200);
        assert!((sum / 2400.0 - 0.5).abs() < 0.001);
        assert!(Wfm::new(9000, 50).is_none());
    }

    #[test]
    fn usb_branch_rejects_program_audio_that_would_alias() {
        fn measure(hz: f64) -> (f64, f64) {
            let mut decoder = Wfm::new(15000, 50).unwrap();
            let mut phase = 0.0;
            let mut speaker_energy = 0.0;
            let mut usb_energy = 0.0;
            let mut speaker_count = 0;
            let mut usb_count = 0;
            for n in 0..240_000 {
                let modulation = libm::sin(2.0 * core::f64::consts::PI * hz * n as f64 / 480_000.0);
                phase += 2.0 * core::f64::consts::PI * 60_000.0 * modulation / 480_000.0;
                let (speaker, usb) = decoder.process(
                    (16_000.0 * libm::cos(phase)) as i16,
                    (16_000.0 * libm::sin(phase)) as i16,
                );
                if n >= 24_000 {
                    if let Some(value) = speaker {
                        speaker_energy += f64::from(value).powi(2);
                        speaker_count += 1;
                    }
                    if let Some(value) = usb {
                        usb_energy += f64::from(value).powi(2);
                        usb_count += 1;
                    }
                }
            }
            (
                libm::sqrt(speaker_energy / f64::from(speaker_count)),
                libm::sqrt(usb_energy / f64::from(usb_count)),
            )
        }
        let (speaker_1k, usb_1k) = measure(1000.0);
        let (speaker_9k, usb_9k) = measure(9000.0);
        assert!(speaker_9k > speaker_1k * 0.2);
        assert!(usb_9k < usb_1k * 0.003, "{usb_9k} / {usb_1k}");
    }

    #[test]
    fn stereo_pilot_is_rejected_from_mono_output() {
        fn speaker_rms(frequency: f64) -> f64 {
            let mut decoder = Wfm::new(15000, 50).unwrap();
            let mut phase = 0.0;
            let mut energy = 0.0;
            let mut count = 0;
            for n in 0..240_000 {
                let input =
                    libm::sin(2.0 * core::f64::consts::PI * frequency * n as f64 / 480_000.0);
                phase += 2.0 * core::f64::consts::PI * 30_000.0 * input / 480_000.0;
                let (speaker, _) = decoder.process(
                    (16_000.0 * libm::cos(phase)) as i16,
                    (16_000.0 * libm::sin(phase)) as i16,
                );
                if n > 24_000
                    && let Some(sample) = speaker
                {
                    energy += f64::from(sample).powi(2);
                    count += 1;
                }
            }
            libm::sqrt(energy / f64::from(count))
        }
        let audio = speaker_rms(1000.0);
        let pilot = speaker_rms(19_000.0);
        assert!(pilot < audio * 0.003_162, "pilot={pilot} audio={audio}");
    }
}
