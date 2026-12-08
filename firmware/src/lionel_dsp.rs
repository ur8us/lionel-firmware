//! Receiver demodulators and anti-aliasing audio filters.

const INPUT_RATE: f32 = 480_000.0;
const DISCRIMINATOR_RATE: f32 = INPUT_RATE / 2.0;
const AUDIO_RATE: f32 = 48_000.0;
// Blackman transition reaches its stopband before the 48/12 kHz Nyquist
// limits, without spending cycles on a much longer redundant stopband.
const WIDE_TAPS: usize = 81;
const USB_TAPS: usize = 97;

/// FM deviation in hertz for the DMR 48 ksps discriminator tap.
pub fn dmr_discriminator(previous: (i16, i16), now: (i16, i16)) -> i16 {
    let (i, q) = (f32::from(previous.0), f32::from(previous.1));
    let (next_i, next_q) = (f32::from(now.0), f32::from(now.1));
    let scale = crate::lionel_dmr::SAMPLE_RATE as f32 / (2.0 * core::f32::consts::PI);
    (phase_angle(i * next_q - q * next_i, i * next_i + q * next_q) * scale) as i16
}

/// Fast phase angle with a bounded polynomial over the reduced interval.
#[inline(always)]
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
    sideband_settings(settings).map(crate::dsp::Demodulator::new)
}

fn sideband_settings(settings: &crate::lionel::Settings) -> Option<crate::astra::Settings> {
    let mode = match settings.mode {
        crate::lionel::Mode::Lsb => crate::cat::Mode::Lsb,
        crate::lionel::Mode::Usb => crate::cat::Mode::Usb,
        _ => return None,
    };
    let width = settings.filter();
    if !settings.mode.filters().contains(&width) {
        return None;
    }
    Some(crate::astra::Settings {
        mode,
        low: 300,
        high: 300 + width,
        offset: 0,
        ..crate::astra::Settings::default()
    })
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

#[derive(Default, Debug, PartialEq)]
pub struct BlockAudio {
    pub speaker: usize,
    pub usb: usize,
    pub power: u32,
    pub speaker_full_scale: u32,
    pub usb_full_scale: u32,
}

/// Peak-tracking gain for the 12 ksps speaker path.
#[derive(Default)]
pub struct NarrowSpeakerGain {
    peak: f32,
}

impl NarrowSpeakerGain {
    pub fn apply(&mut self, samples: &mut [i16], max_gain: f32, profile: crate::lionel::AudioAgc) {
        use crate::lionel::AudioAgc;
        const CEILING: f32 = 16_000.0;
        // All profiles catch peaks immediately. The release time sets how
        // quickly gain returns in a keying gap or between syllables.
        let release = match profile {
            AudioAgc::Fast => 1.0 - 1.0 / (12_000.0 * 0.080),
            AudioAgc::Slow => 1.0 - 1.0 / (12_000.0 * 0.500),
            AudioAgc::Off => 1.0 - 1.0 / (12_000.0 * 0.250),
        };
        let floor = CEILING / max_gain;
        for sample in samples {
            let level = f32::from(*sample);
            self.peak = (self.peak * release).max(level.abs()).max(floor);
            let gain = CEILING / self.peak;
            *sample = (level * gain).clamp(-CEILING, CEILING) as i16;
        }
    }
}

pub struct ReceiveDsp {
    active: ActiveDsp,
    sideband: crate::dsp::Sideband,
    gate_threshold:f32,
    gate_power:f32,
    gate_gain:f32,
    gate_open:bool,
}

enum ActiveDsp {
    Sideband,
    Cw(Cw),
    Am(Am),
    Nfm(Nfm),
    Wfm(Wfm),
}

impl ReceiveDsp {
    pub const fn idle() -> Self {
        Self {
            active: ActiveDsp::Sideband,
            sideband: crate::dsp::Sideband::empty(),
            gate_threshold:0.0,gate_power:0.0,gate_gain:1.0,gate_open:true,
        }
    }

    pub fn new(settings: &crate::lionel::Settings) -> Option<Self> {
        let mut dsp = Self::idle();
        dsp.configure(settings).then_some(dsp)
    }

    // Keep retune temporaries out of the async task's polling stack. SSB and
    // synchronous AM share one channel filter and configure its state in place.
    #[inline(never)]
    pub fn configure(&mut self, settings: &crate::lionel::Settings) -> bool {
        use crate::lionel::AmDetector;
        use crate::lionel::Mode;
        let active = match settings.mode {
            Mode::Lsb | Mode::Usb => sideband_settings(settings).map(|config| {
                self.sideband
                    .configure(config.mode, config.low, config.high);
                ActiveDsp::Sideband
            }),
            Mode::Cw => Cw::new(settings.filter(), settings.cw_pitch).map(ActiveDsp::Cw),
            Mode::Am => Am::with_detector(settings.filter(), settings.am_detector).map(|am| {
                let side = match settings.am_detector {
                    AmDetector::SyncUsb => Some(crate::cat::Mode::Usb),
                    AmDetector::SyncLsb => Some(crate::cat::Mode::Lsb),
                    AmDetector::Envelope | AmDetector::Sync => None,
                };
                if let Some(mode) = side {
                    self.sideband.configure(mode, 300, settings.filter());
                }
                ActiveDsp::Am(am)
            }),
            Mode::Nfm => {
                Nfm::new(settings.filter(), f32::from(settings.effective_squelch()) / 100.0).map(ActiveDsp::Nfm)
            }
            Mode::Wfm => Wfm::with_squelch(
                settings.filter(),
                settings.wfm_deemphasis_us,
                f32::from(settings.effective_squelch()) / 100.0,
            )
            .map(ActiveDsp::Wfm),
        };
        if let Some(active) = active {
            self.active = active;
            self.gate_power=0.0;
            self.set_squelch(settings.effective_squelch());
            true
        } else {
            false
        }
    }

    pub fn set_squelch(&mut self, percent:u8) {
        let threshold=f32::from(percent.min(100))/100.0;
        self.gate_threshold=threshold*threshold;
        if threshold==0.0 {self.gate_open=true;self.gate_gain=1.0;}
        match &mut self.active {
            ActiveDsp::Wfm(w) => { w.squelch_threshold=threshold*threshold; if threshold==0.0 { w.squelch_open=true; } }
            ActiveDsp::Nfm(n) => { n.threshold=threshold; if threshold==0.0 { n.open=true; } }
            _=>{}
        }
    }

    /// Actual gating decision, independent of the user's enabled flag.
    pub fn squelch_closed(&self)->bool {
        match &self.active {
            ActiveDsp::Wfm(w)=>w.squelch_threshold>0.0 && !w.squelch_open,
            ActiveDsp::Nfm(n)=>n.threshold>0.0 && !n.open,
            _=>self.gate_threshold>0.0 && !self.gate_open,
        }
    }

    pub fn fm_seek_measurement(&self) -> Option<(u32, i32)> {
        if let ActiveDsp::Wfm(wfm) = &self.active {
            Some(((wfm.seek_noise * 1000.0).max(0.0) as u32, (wfm.seek_dc * 1000.0) as i32))
        } else { None }
    }
    pub fn set_fm_seek_enabled(&mut self, enabled: bool) {
        if let ActiveDsp::Wfm(wfm) = &mut self.active { wfm.seek_enabled = enabled; }
    }
    pub fn reset_fm_seek_measurement(&mut self) {
        if let ActiveDsp::Wfm(wfm) = &mut self.active {
            wfm.seek_noise = 4.0;
            wfm.seek_dc = 2.0;
        }
    }

    /// Batch the high-rate WFM path without a mode dispatch and large
    /// per-sample call frame for each of the 480,000 input frames per second.
    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    pub fn process_audio_block(
        &mut self,
        input: &[(i16, i16)],
        speaker: &mut [i16],
        usb: &mut [i16],
    ) -> BlockAudio {
        assert!(speaker.len() >= input.len() && usb.len() >= input.len());
        let mut result = BlockAudio::default();
        if let ActiveDsp::Wfm(wfm) = &mut self.active {
            for &(i, q) in input {
                let (a, b) = wfm.process(i, q);
                result.store(i, q, a.map(pcm), b.map(pcm), speaker, usb);
            }
        } else {
            for &(i, q) in input {
                let audio = self.process(i, q);
                result.store(i, q, audio.speaker, audio.usb, speaker, usb);
            }
        }
        result
    }

    /// Batch both audio and the optional composite on the configured WFM path.
    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    pub fn process_wfm_multiplex_block(
        &mut self,
        input: &[(i16, i16)],
        speaker: &mut [i16],
        usb: &mut [i16],
        multiplex: &mut [i16],
        scale: f32,
    ) -> Option<(BlockAudio, usize)> {
        let ActiveDsp::Wfm(wfm) = &mut self.active else { return None };
        assert!(speaker.len() >= input.len() && usb.len() >= input.len());
        assert!(multiplex.len() >= input.len().div_ceil(3));
        let mut result = BlockAudio::default();
        let mut count = 0;
        for &(i, q) in input {
            let (audio, recording, auxiliary) = wfm.process_with_multiplex(i, q, true);
            result.store(i, q, audio.map(pcm), recording.map(pcm), speaker, usb);
            if let Some(auxiliary) = auxiliary {
                multiplex[count] = pcm(auxiliary * scale);
                count += 1;
            }
        }
        Some((result, count))
    }

    /// Send the discriminator at 240 ksps to core 1. S16 uses half scale
    /// so the full ±120 kHz discriminator span fits without clipping.
    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    pub fn process_wfm_phase_block(
        &mut self,
        input: &[(i16, i16)],
        speaker: &mut [i16],
        usb: &mut [i16],
        phases: &mut [i16],
    ) -> Option<(BlockAudio, usize)> {
        let ActiveDsp::Wfm(wfm) = &mut self.active else { return None };
        assert!(speaker.len() >= input.len() && usb.len() >= input.len());
        assert!(phases.len() >= input.len().div_ceil(2));
        let mut result = BlockAudio::default();
        let mut count = 0;
        for &(i, q) in input {
            let (audio, recording, phase) = wfm.process_with_tap(i, q, WfmTap::Phase);
            result.store(i, q, audio.map(pcm), recording.map(pcm), speaker, usb);
            if let Some(phase) = phase {
                phases[count] = pcm(phase * 0.5);
                count += 1;
            }
        }
        Some((result, count))
    }

    pub fn process(&mut self, i: i16, q: i16) -> AudioFrame {
        self.process_for_decoder(i, q, false)
    }
    /// Selects an auxiliary signal without altering speaker or USB output.
    #[inline]
    pub fn process_for_decoder(&mut self, i: i16, q: i16, enabled: bool) -> AudioFrame {
        self.process_for_decoder_scaled(i, q, enabled, 1.0)
    }

    /// Share the wide FT sideband with the speaker and USB audio.
    pub fn process_ft_sideband(&mut self, i: i16, q: i16, lower: bool) -> AudioFrame {
        let gated = self.gate_needed();
        if gated {
            self.update_gate(i, q);
        }
        if !self.sideband.push_ft_iq(i, q) {
            return AudioFrame::default();
        }
        let sample = self.sideband.ft_audio_multistage(lower);
        let monitor = if gated { (f32::from(sample) * self.gate_gain) as i16 } else { sample };
        AudioFrame { speaker: Some(monitor), usb: Some(monitor), decoder: Some(sample) }
    }

    pub fn reset_cw_monitor(&mut self) {
        self.sideband.reset_history();
        if let ActiveDsp::Cw(cw) = &mut self.active {
            // The narrow filter is idle during CW Visual. Clear its history
            // before leaving old samples behind for a later return to CW.
            for filter in [&mut cw.i, &mut cw.q] {
                filter.samples.fill([0.0; 513]);
                filter.next = 0;
            }
        }
    }

    /// Translate signed I/Q to the visual decoder's audio scale before selecting
    /// its positive 0..3 kHz band for both outputs. The ordinary CW listening
    /// filter stays out of this path.
    pub fn process_cw_visual(&mut self, i: i16, q: i16) -> AudioFrame {
        if !matches!(self.active, ActiveDsp::Cw(_)) {
            return self.process(i, q);
        }
        let gated = self.gate_needed();
        if gated {
            self.update_gate(i, q);
        }
        let ActiveDsp::Cw(cw) = &mut self.active else { unreachable!() };
        let (sin, cos) = cw.oscillator();
        cw.phase = cw.phase.wrapping_add(cw.increment);
        let (di, dq) = (f32::from(i), f32::from(q));
        self.sideband.push_iq(di * cos - dq * sin, di * sin + dq * cos);
        let monitor = self.sideband.ft_audio(false);
        let audio = if gated { (f32::from(monitor) * self.gate_gain) as i16 } else { monitor };
        AudioFrame { speaker: Some(audio), usb: Some(audio), decoder: None }
    }

    /// ALS162 needs the sub-audible phase modulation before the NFM voice
    /// path removes discriminator DC.
    pub fn process_nfm_discriminator(&mut self, i: i16, q: i16) -> AudioFrame {
        let ActiveDsp::Nfm(nfm) = &mut self.active else { return AudioFrame::default() };
        let (audio, discriminator) = nfm.process_with_discriminator(i, q, true);
        AudioFrame { speaker: audio.map(pcm), usb: audio.map(pcm), decoder: discriminator.map(pcm) }
    }

    fn gate_needed(&self) -> bool {
        self.gate_threshold > 0.0 && !matches!(self.active, ActiveDsp::Wfm(_) | ActiveDsp::Nfm(_))
    }

    fn update_gate(&mut self, i: i16, q: i16) {
        let i = f32::from(i) / 32768.0;
        let q = f32::from(q) / 32768.0;
        self.gate_power += 0.001 * ((i * i + q * q) - self.gate_power);
        let threshold = self.gate_threshold * if self.gate_open { 0.64 } else { 1.0 };
        self.gate_open = self.gate_power >= threshold;
        self.gate_gain += 0.01 * ((if self.gate_open { 1.0 } else { 0.0 }) - self.gate_gain);
    }

    // Keep the high-rate discriminator/filter loop in internal SRAM. Its
    // execution time must not depend on LCD code evicting XIP cache lines.
    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    pub fn process_for_decoder_scaled(
        &mut self, i: i16, q: i16, enabled: bool, multiplex_scale: f32,
    ) -> AudioFrame {
        let gate_needed = self.gate_needed();
        if gate_needed {
            self.update_gate(i, q);
        }
        let mut frame=match &mut self.active {
            ActiveDsp::Am(decoder) => {
                let (audio, envelope) =
                    decoder.process_with_sideband(i, q, Some(&mut self.sideband));
                AudioFrame {
                    speaker: audio.map(pcm),
                    usb: audio.map(pcm),
                    decoder: if enabled { envelope.map(pcm) } else { None },
                }
            }
            ActiveDsp::Wfm(decoder) => {
                let (speaker, usb, mpx) = decoder.process_with_multiplex(i, q, enabled);
                AudioFrame {
                    speaker: speaker.map(pcm),
                    usb: usb.map(pcm),
                    decoder: mpx.map(|value| pcm(value * multiplex_scale)),
                }
            }
            other => {
                let audio = match other {
                    ActiveDsp::Sideband => self.sideband.process(f32::from(i), f32::from(q))
                        .map(|v| v.clamp(-32768., 32767.) as i16),
                    ActiveDsp::Cw(d) => Some(pcm(d.process(i, q))),
                    ActiveDsp::Nfm(d) => d.process(i, q).map(pcm),
                    _ => unreachable!(),
                };
                AudioFrame {
                    speaker: audio,
                    usb: audio,
                    decoder: if enabled { audio } else { None },
                }
            }
        };
        if gate_needed {
            frame.speaker=frame.speaker.map(|v|(f32::from(v)*self.gate_gain) as i16);
            frame.usb=frame.usb.map(|v|(f32::from(v)*self.gate_gain) as i16);
        }
        frame
    }
}

fn pcm(value: f32) -> i16 {
    (value * 32767.0).clamp(-32768.0, 32767.0) as i16
}
impl BlockAudio {
    #[inline(always)]
    fn store(
        &mut self,
        i: i16,
        q: i16,
        a: Option<i16>,
        b: Option<i16>,
        speaker: &mut [i16],
        usb: &mut [i16],
    ) {
        let i = i32::from(i) >> 8;
        let q = i32::from(q) >> 8;
        self.power += (i * i + q * q) as u32;
        if let Some(sample) = a {
            self.speaker_full_scale += u32::from(sample == i16::MIN || sample == i16::MAX);
            speaker[self.speaker] = sample;
            self.speaker += 1;
        }
        if let Some(sample) = b {
            self.usb_full_scale += u32::from(sample == i16::MIN || sample == i16::MAX);
            usb[self.usb] = sample;
            self.usb += 1;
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

pub(crate) struct Fir<const N: usize> {
    coefficients: [f32; N],
    // Mirrored history makes each convolution contiguous across ring wrap.
    // Keep boundary checks out of the per-tap loop at broadcast-FM rates.
    samples: [[f32; N]; 2],
    next: usize,
}

impl<const N: usize> Fir<N> {
    pub(crate) fn new(cutoff: f32, rate: f32) -> Self {
        Self {
            coefficients: lowpass(cutoff, rate),
            samples: [[0.0; N]; 2],
            next: 0,
        }
    }

    pub(crate) fn push(&mut self, value: f32) {
        self.samples[0][self.next] = value;
        self.samples[1][self.next] = value;
        self.next += 1;
        if self.next == N {
            self.next = 0;
        }
    }

    pub(crate) fn output(&self) -> f32 {
        let samples = &self.samples.as_flattened()[self.next..self.next + N];
        let mut sum = symmetric_dot(samples, &self.coefficients);
        if N % 2 != 0 {
            sum += self.coefficients[N / 2] * samples[N / 2];
        }
        sum
    }
}

/// A shared loop with a runtime length avoids LLVM's large constant-length
/// unrolls, which spilled many history addresses to the Cortex-M33 stack.
#[inline(never)]
#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
fn symmetric_dot(samples: &[f32], coefficients: &[f32]) -> f32 {
    let count = core::hint::black_box(samples.len() / 2);
    let mut sum = 0.0;
    for ((older, newer), coefficient) in samples[..count]
        .iter()
        .zip(samples[samples.len() - count..].iter().rev())
        .zip(coefficients[..count].iter())
    {
        sum += coefficient * (newer + older);
    }
    sum
}

pub struct Wfm {
    iq_first: (i16, i16),
    iq_half: bool,
    held_phase: f32,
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
    seek_enabled: bool,
    seek_previous: f32,
    seek_noise: f32,
    seek_dc: f32,
}

#[derive(Clone, Copy)]
enum WfmTap {
    Off,
    Multiplex,
    Phase,
}

/// Convert the 240 ksps discriminator into a 160 ksps FM multiplex. The
/// even/odd holds preserve the phase of the existing 480 ksps tap.
pub struct FmMultiplex {
    coefficients: [[f32; 33]; 2],
    samples: [[f32; 33]; 2],
    next: usize,
    cadence: u8,
}

impl Default for FmMultiplex {
    fn default() -> Self {
        let kernel = lowpass::<65>(68_000.0, INPUT_RATE);
        // A discriminator sample is held for two ticks in the 480 kHz
        // reference filter. Fold adjacent coefficients that see the same
        // value, using the phase that applies before/after the new sample.
        let before = core::array::from_fn(|i| {
            if i == 0 { kernel[0] } else { kernel[2 * i - 1] + kernel[2 * i] }
        });
        let after = core::array::from_fn(|i| {
            if i == 32 { kernel[64] } else { kernel[2 * i] + kernel[2 * i + 1] }
        });
        Self { coefficients: [before, after], samples: [[0.0; 33]; 2], next: 0, cadence: 0 }
    }
}

impl FmMultiplex {
    pub fn reset(&mut self) {
        self.samples = [[0.0; 33]; 2];
        self.next = 0;
        self.cadence = 0;
    }

    #[inline(always)]
    fn output(&self, phase: usize) -> f32 {
        let history = &self.samples.as_flattened()[self.next..self.next + 33];
        let kernel = &self.coefficients[phase];
        let mut sum = [0.; 4];
        for start in (0..32).step_by(4) {
            sum[0] += history[start] * kernel[start];
            sum[1] += history[start + 1] * kernel[start + 1];
            sum[2] += history[start + 2] * kernel[start + 2];
            sum[3] += history[start + 3] * kernel[start + 3];
        }
        (sum[0] + sum[1]) + (sum[2] + sum[3]) + history[32] * kernel[32]
    }

    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    pub fn push_pair(&mut self, phase: i16, half_scale: bool) -> Option<i16> {
        let before = (self.cadence == 1).then(|| self.output(0));
        let value = f32::from(phase) / 32768.0;
        self.samples[0][self.next] = value;
        self.samples[1][self.next] = value;
        self.next = if self.next == 32 { 0 } else { self.next + 1 };
        let after = (self.cadence == 2).then(|| self.output(1));
        self.cadence = if self.cadence == 2 { 0 } else { self.cadence + 1 };
        before.or(after).map(|sample| pcm(if half_scale { sample } else { sample * 2.0 }))
    }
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
            iq_first: (0, 0),
            iq_half: false,
            held_phase: 0.0,
            previous: None,
            wide: Fir::new(f32::from(cutoff), DISCRIMINATOR_RATE),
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
            seek_enabled: false,
            seek_previous: 0.0,
            seek_noise: 4.0,
            seek_dc: 2.0,
        })
    }

    /// Values are normalized to ±1 at ±75 kHz deviation.
    #[inline(always)]
    pub fn process(&mut self, i: i16, q: i16) -> (Option<f32>, Option<f32>) {
        let (speaker, usb, _) = self.process_with_tap(i, q, WfmTap::Off);
        (speaker, usb)
    }
    /// 160 ksample/s FM composite, before mono filtering and de-emphasis.
    #[inline(always)]
    pub fn process_with_multiplex(
        &mut self,
        i: i16,
        q: i16,
        enabled: bool,
    ) -> (Option<f32>, Option<f32>, Option<f32>) {
        self.process_with_tap(i, q, if enabled { WfmTap::Multiplex } else { WfmTap::Off })
    }

    #[inline(always)]
    fn process_with_tap(
        &mut self,
        i: i16,
        q: i16,
        tap: WfmTap,
    ) -> (Option<f32>, Option<f32>, Option<f32>) {
        self.iq_half = !self.iq_half;
        if self.iq_half {
            self.iq_first = (i, q);
            let multiplex = if matches!(tap, WfmTap::Multiplex) {
                self.multiplex_sample(self.held_phase)
            } else {
                None
            };
            return (None, None, multiplex);
        }

        // The RF channel fits in 240 ksps complex I/Q. The discriminator
        // already operates on pairs. Run the mono FIR at that actual rate
        // instead of filtering duplicated phase samples at 480 ksps. The
        // 81-tap kernel spans the same time as the former 161-tap kernel.
        let averaged = (
            (i32::from(self.iq_first.0) + i32::from(i)) as f32 * 0.5,
            (i32::from(self.iq_first.1) + i32::from(q)) as f32 * 0.5,
        );
        let phase = match self.previous.replace(averaged) {
            Some((previous_i, previous_q)) => {
                let real = previous_i * averaged.0 + previous_q * averaged.1;
                let imaginary = previous_i * averaged.1 - previous_q * averaged.0;
                phase_angle(imaginary, real)
                    * (DISCRIMINATOR_RATE / (2.0 * core::f32::consts::PI * 75_000.0))
            }
            None => 0.0,
        };
        self.held_phase = phase;
        // Sample signal power at 48 kHz to avoid a square root at the 480 kHz
        // input rate. The squared closing threshold represents 80% amplitude.
        if self.wide_phase == 0 {
            if self.seek_enabled {
                let difference = phase - self.seek_previous;
                self.seek_previous = phase;
                self.seek_noise += 0.002 * (difference * difference - self.seek_noise);
                self.seek_dc += 0.001 * (phase - self.seek_dc);
            }
            if self.squelch_threshold > 0.0 {
                let i = f32::from(i);
                let q = f32::from(q);
                let power = (i * i + q * q) / (32768.0 * 32768.0);
                self.squelch_power += 0.001 * (power - self.squelch_power);
                let threshold = if self.squelch_open {
                    self.squelch_threshold * 0.64
                } else {
                    self.squelch_threshold
                };
                self.squelch_open = self.squelch_power >= threshold;
            }
        }
        let mpx = match tap {
            WfmTap::Off => None,
            WfmTap::Multiplex => self.multiplex_sample(phase),
            WfmTap::Phase => Some(phase),
        };
        self.wide.push(if self.squelch_open { phase } else { 0.0 });
        self.wide_phase += 1;
        if self.wide_phase < 5 {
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
            let out = self.usb.output();
            Some(out)
        } else {
            None
        };
        (Some(self.deemphasis), usb, mpx)
    }

    #[inline(always)]
    fn multiplex_sample(&mut self, phase: f32) -> Option<f32> {
        self.multiplex.push(phase);
        self.multiplex_phase += 1;
        if self.multiplex_phase != 3 {
            return None;
        }
        self.multiplex_phase = 0;
        Some(self.multiplex.output())
    }
}

/// AM envelope demodulation from 24 ksps I/Q to 12 ksps audio.
pub struct Am {
    i: Fir<81>,
    q: Fir<81>,
    audio: Fir<81>,
    carrier: f32,
    phase: bool,
    sync: Option<AmSync>,
}

impl Am {
    pub fn new(cutoff: u16) -> Option<Self> {
        Self::with_detector(cutoff, crate::lionel::AmDetector::Envelope)
    }

    fn with_detector(cutoff: u16, mode: crate::lionel::AmDetector) -> Option<Self> {
        if ![2500, 3500, 4500].contains(&cutoff) {
            return None;
        }
        Some(Self {
            i: Fir::new(f32::from(cutoff), 24_000.0),
            q: Fir::new(f32::from(cutoff), 24_000.0),
            audio: Fir::new(f32::from(cutoff), 24_000.0),
            carrier: 0.0,
            phase: false,
            sync: AmSync::new(mode, cutoff),
        })
    }

    pub fn process(&mut self, i: i16, q: i16) -> Option<f32> {
        self.process_with_envelope(i, q).0
    }

    pub fn process_with_envelope(&mut self, i: i16, q: i16) -> (Option<f32>, Option<f32>) {
        self.process_with_sideband(i, q, None)
    }

    fn process_with_sideband(
        &mut self,
        i: i16,
        q: i16,
        sideband: Option<&mut crate::dsp::Sideband>,
    ) -> (Option<f32>, Option<f32>) {
        self.i.push(f32::from(i) / 32768.0);
        self.q.push(f32::from(q) / 32768.0);
        let (i, q) = (self.i.output(), self.q.output());
        let envelope = libm::sqrtf(i * i + q * q);
        self.carrier += 0.001 * (envelope - self.carrier);
        self.audio.push(envelope - self.carrier);
        let coherent = self
            .sync
            .as_mut()
            .and_then(|sync| sync.push(i, q, sideband));
        self.phase = !self.phase;
        if self.phase {
            (None, None)
        } else {
            let envelope_audio = self.audio.output();
            let audio = if let Some((sample, mix)) = coherent {
                envelope_audio + mix * (sample - envelope_audio)
            } else {
                envelope_audio
            };
            (Some(audio), Some(envelope))
        }
    }
}

/// Carrier rotation shared by synchronous AM playback and the unfiltered AF monitor.
pub(crate) struct AmCarrier {
    osc_i: f32,
    osc_q: f32,
    frequency: f32,
}

impl Default for AmCarrier {
    fn default() -> Self { Self { osc_i: 1.0, osc_q: 0.0, frequency: 0.0 } }
}

impl AmCarrier {
    pub(crate) fn rotate(&mut self, i: f32, q: f32) -> (f32, f32, f32) {
        let re = i * self.osc_i + q * self.osc_q;
        let im = q * self.osc_i - i * self.osc_q;
        let error = phase_angle(im, re);
        if re * re + im * im > 1e-8 {
            self.frequency = (self.frequency + 0.000_012 * error).clamp(-0.11, 0.11);
        }
        let step = (self.frequency + 0.009 * error).clamp(-0.14, 0.14);
        let cosine = 1.0 - 0.5 * step * step;
        let sine = step * (1.0 - step * step / 6.0);
        let next_i = self.osc_i * cosine - self.osc_q * sine;
        let next_q = self.osc_i * sine + self.osc_q * cosine;
        let norm = 1.5 - 0.5 * (next_i * next_i + next_q * next_q);
        self.osc_i = next_i * norm;
        self.osc_q = next_q * norm;

        (re, im, error)
    }
}

struct AmSync {
    oscillator: AmCarrier,
    quality: f32,
    mix: f32,
    carrier: f32,
    phase: bool,
    audio: Fir<61>,
    use_sideband: bool,
}

impl AmSync {
    fn new(mode: crate::lionel::AmDetector, cutoff: u16) -> Option<Self> {
        use crate::lionel::AmDetector;
        if mode == AmDetector::Envelope {
            return None;
        }
        Some(Self {
            oscillator: AmCarrier::default(),
            quality: 0.0,
            mix: 0.0,
            carrier: 0.0,
            phase: false,
            audio: Fir::new(f32::from(cutoff), 24_000.0),
            use_sideband: matches!(mode, AmDetector::SyncUsb | AmDetector::SyncLsb),
        })
    }

    fn push(
        &mut self,
        i: f32,
        q: f32,
        sideband: Option<&mut crate::dsp::Sideband>,
    ) -> Option<(f32, f32)> {
        let (re, im, error) = self.oscillator.rotate(i, q);
        let good = re * re + im * im > 1e-8 && error.abs() < 0.8;
        self.quality += 0.0008 * (f32::from(u8::from(good)) - self.quality);
        let locked = self.quality > 0.72;
        self.mix += 0.001 * (f32::from(u8::from(locked)) - self.mix);
        self.carrier += 0.001 * (re - self.carrier);
        let ac = re - self.carrier;
        if self.use_sideband {
            let sample = sideband?.process(ac * 65536.0, im * 65536.0)?;
            Some((
                f32::from(sample.clamp(-32768., 32767.) as i16) / 32768.0,
                self.mix,
            ))
        } else {
            self.audio.push(ac);
            self.phase = !self.phase;
            (!self.phase).then(|| (self.audio.output(), self.mix))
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
        self.process_with_discriminator(i, q, false).0
    }

    #[inline]
    fn process_with_discriminator(
        &mut self,
        i: i16,
        q: i16,
        monitor: bool,
    ) -> (Option<f32>, Option<f32>) {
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
        self.audio.push(if self.open || monitor { phase } else { 0.0 });
        self.phase += 1;
        if self.phase != 4 {
            return (None, None);
        }
        self.phase = 0;
        let raw = self.audio.output();
        let sample = if monitor && !self.open { 0.0 } else { raw };
        // Remove discriminator DC and apply 750 us voice de-emphasis.
        self.audio_dc += 0.01 * (sample - self.audio_dc);
        self.deemphasis += self.deemphasis_alpha * (sample - self.audio_dc - self.deemphasis);
        (Some(self.deemphasis), monitor.then_some(raw))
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
        if ![250, 500, 800].contains(&width) || !crate::lionel::CW_PITCHES.contains(&pitch) {
            return None;
        }
        Some(Self {
            i: Fir::new(f32::from(width) / 2.0, 12_000.0),
            q: Fir::new(f32::from(width) / 2.0, 12_000.0),
            phase: 0,
            increment: ((u64::from(pitch) << 32) / 12_000) as u32,
        })
    }

    fn oscillator(&self) -> (f32, f32) {
        let index = (self.phase >> 22) as usize;
        let sin = f32::from(crate::dsp_tables::SINE[index]) / 32768.0;
        let cos = f32::from(crate::dsp_tables::SINE[(index + 256) & 1023]) / 32768.0;
        (sin, cos)
    }

    pub fn process(&mut self, i: i16, q: i16) -> f32 {
        self.i.push(f32::from(i) / 32768.0);
        self.q.push(f32::from(q) / 32768.0);
        let (sin, cos) = self.oscillator();
        self.phase = self.phase.wrapping_add(self.increment);
        self.i.output() * cos - self.q.output() * sin
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cw_visual_outputs_follow_display_pitch_and_reject_mirrored_tones() {
        use crate::lionel::{Mode, Settings};
        // Audio frequencies after adding the user's CW pitch to signed I/Q.
        let tones = [75, 1200, 2925, -450, 3375];
        for pitch in [500, 900] {
            let settings = Settings { mode: Mode::Cw, cw_pitch: pitch, ..Settings::default() };
            let mut monitor = ReceiveDsp::new(&settings).unwrap();
            let mut normal = ReceiveDsp::new(&settings).unwrap();
            let mut power = [(0.0, 0.0); 5];
            let mut narrow_peak = 0;
            for n in 0..3600 {
                let t = core::f64::consts::TAU * f64::from(n) / 12000.0;
                let (mut i, mut q) = (0.0, 0.0);
                for hz in tones {
                    let phase = f64::from(hz - i32::from(pitch)) * t;
                    i += 2500.0 * phase.cos();
                    q += 2500.0 * phase.sin();
                }
                let (i, q) = (i as i16, q as i16);
                let frame = monitor.process_cw_visual(i, q);
                let filtered = normal.process(i, q);
                assert_eq!(frame.usb, frame.speaker);
                if n >= 1200 {
                    narrow_peak = narrow_peak.max(filtered.speaker.unwrap().unsigned_abs());
                    for (hz, (re, im)) in tones.iter().zip(&mut power) {
                        let phase = f64::from(*hz) * t;
                        let sample = f64::from(frame.speaker.unwrap());
                        *re += sample * phase.cos();
                        *im += sample * phase.sin();
                    }
                }
            }
            for (hz, (re, im)) in tones.into_iter().zip(power) {
                let amplitude = re.hypot(im) / 1200.0;
                if (0..3000).contains(&hz) {
                    assert!((2400.0..2600.0).contains(&amplitude), "{pitch} {hz} {amplitude}");
                } else {
                    assert!(amplitude < 15.0, "{pitch} {hz} {amplitude}");
                }
            }
            assert!(narrow_peak < 100);
        }
    }

    #[test]
    fn ft_tap_feeds_wide_sideband_to_all_outputs() {
        use crate::lionel::{Mode, Settings};
        for mode in [Mode::Usb, Mode::Lsb] {
            let lower = mode == Mode::Lsb;
            for hz in [125.0, 1500.0, 2975.0, 4200.0, -180.0, -2900.0, 9850.0] {
                let mut settings = Settings { mode, ..Settings::default() };
                assert!(settings.set_filter(1800));
                let mut tapped = ReceiveDsp::new(&settings).unwrap();
                let mut normal = ReceiveDsp::new(&settings).unwrap();
                let mut peaks = [0u16; 2];
                let mut count = 0;
                for n in 0..4096 {
                    let phase = core::f64::consts::TAU * hz * f64::from(n) / 24000.0;
                    let i = (12000.0 * phase.cos()) as i16;
                    let q = (12000.0 * phase.sin() * if lower { -1.0 } else { 1.0 }) as i16;
                    let ft = tapped.process_ft_sideband(i, q, lower);
                    let reference = normal.process(i, q);
                    assert_eq!(ft.decoder.is_some(), reference.speaker.is_some());
                    assert_eq!((ft.speaker, ft.usb), (ft.decoder, ft.decoder));
                    if let Some(sample) = ft.decoder {
                        count += 1;
                        if n > 1024 {
                            peaks[0] = peaks[0].max(sample.unsigned_abs());
                            peaks[1] = peaks[1].max(reference.speaker.unwrap().unsigned_abs());
                        }
                    }
                }
                assert_eq!(count, 2048);
                if (0.0..6000.0).contains(&hz) {
                    assert!(peaks[0] > 11000, "{mode:?} {hz} Hz {peaks:?}");
                } else {
                    assert!(peaks[0] < 12, "{mode:?} {hz} Hz {peaks:?}");
                }
                if [125.0, 2975.0, 4200.0].contains(&hz) {
                    assert!(peaks[1] < 12);
                }
            }
        }
    }

    #[test]
    fn narrow_speaker_boosts_weak_audio_and_releases_after_strong_peaks() {
        use crate::lionel::AudioAgc::{Fast, Off};
        let mut gain = NarrowSpeakerGain::default();
        let mut soft = [0, 30, -100, 1500];
        gain.apply(&mut soft, 10.0, Off);
        assert_eq!(soft, [0, 300, -1000, 15_000]);

        let mut transient = [i16::MIN, i16::MAX, 100];
        gain.apply(&mut transient, 100.0, Fast);
        assert_eq!(&transient[..2], &[-16_000, 16_000]);
        assert!((40..60).contains(&transient[2]));
        let mut silence = [0; 24_000];
        gain.apply(&mut silence, 100.0, Fast);
        assert!(silence.iter().all(|&sample| sample == 0));
        let mut recovered = [100];
        gain.apply(&mut recovered, 100.0, Fast);
        assert_eq!(recovered, [10_000]);
        let mut weak = [100, -100];
        NarrowSpeakerGain::default().apply(&mut weak, 100.0, Fast);
        assert_eq!(weak, [10_000, -10_000]);
    }

    #[test]
    fn fast_agc_recovers_more_gain_in_a_keying_gap() {
        use crate::lionel::AudioAgc;

        let measure = |profile| {
            let mut gain = NarrowSpeakerGain::default();
            let mut loud = [12_000];
            gain.apply(&mut loud, 100.0, profile);
            assert_eq!(loud, [16_000]);
            gain.apply(&mut [0; 2_400], 100.0, profile);
            let mut weak = [100];
            gain.apply(&mut weak, 100.0, profile);
            weak[0]
        };
        assert!(measure(AudioAgc::Fast) > 1_500);
        assert!(measure(AudioAgc::Slow) < 250);
    }

    #[test]
    fn wfm_search_distinguishes_centered_fm_offset_and_noise() {
        fn measure(offset: f32, noise: bool) -> (u32, i32) {
            let mut w = Wfm::new(12000, 50).unwrap();
            w.seek_enabled = true;
            let mut phase = 0.0f32;
            let mut random = 12345u32;
            for n in 0..120_000 {
                random ^= random << 13; random ^= random >> 17; random ^= random << 5;
                let (i, q) = if noise { (random as i16, (random >> 16) as i16) } else {
                    let modulation = 50_000.0 * libm::sinf(2.0 * core::f32::consts::PI * 1000.0 * n as f32 / INPUT_RATE);
                    phase += 2.0 * core::f32::consts::PI * (offset + modulation) / INPUT_RATE;
                    ((16000.0 * libm::cosf(phase)) as i16, (16000.0 * libm::sinf(phase)) as i16)
                };
                w.process(i, q);
            }
            ((w.seek_noise * 1000.0) as u32, (w.seek_dc * 1000.0) as i32)
        }
        let (noise, dc) = measure(0.0, false);
        assert!(noise < 150 && dc.abs() < 320, "{noise} {dc}");
        assert!(measure(50_000.0, false).1.abs() > 320);
        assert!(measure(0.0, true).0 >= 150);
    }

    #[test]
    fn wfm_discriminator_does_not_wrap_at_broadcast_deviation() {
        for hz in [-90_000.0, -75_000.0, 75_000.0, 90_000.0] {
            let mut fm = Wfm::new(15_000, 50).unwrap();
            let (mut phase, mut sum, mut count) = (0.0_f64, 0.0_f64, 0);
            for n in 0..48_000 {
                phase += 2.0 * core::f64::consts::PI * hz / 480_000.0;
                let (audio, _) = fm.process(
                    (16_000.0 * libm::cos(phase)) as i16,
                    (16_000.0 * libm::sin(phase)) as i16,
                );
                if n >= 24_000
                    && let Some(audio) = audio
                {
                    sum += f64::from(audio);
                    count += 1;
                }
            }
            assert!((sum / f64::from(count) - hz / 75_000.0).abs() < 0.001);
        }
    }

    #[test]
    fn multiplex_from_core_one_preserves_audio_and_composite_phase() {
        use crate::lionel::{Mode, Settings};
        let settings = Settings { mode: Mode::Wfm, ..Settings::default() };
        let mut reference = ReceiveDsp::new(&settings).unwrap();
        let mut producer = ReceiveDsp::new(&settings).unwrap();
        let mut worker = FmMultiplex::default();
        let mut phase = 0.0f32;
        let mut expected_mpx = heapless::Deque::<i16, 87>::new();
        for block in 0..32 {
            let count = [31, 64, 17, 256][block % 4];
            let mut iq = [(0, 0); 256];
            for (index, sample) in iq[..count].iter_mut().enumerate() {
                phase += 0.45 * libm::sinf((256 * block + index) as f32 * 0.17);
                *sample = ((16000.0 * libm::cosf(phase)) as i16, (16000.0 * libm::sinf(phase)) as i16);
            }
            let (mut a, mut b, mut c, mut d, mut composite, mut phases) = ([0; 256], [0; 256],
                [0; 256], [0; 256], [0; 86], [0; 128]);
            let (expected, mpx_count) =
                reference.process_wfm_multiplex_block(&iq[..count], &mut a, &mut b, &mut composite, 0.5).unwrap();
            let (actual, phase_count) =
                producer.process_wfm_phase_block(&iq[..count], &mut c, &mut d, &mut phases).unwrap();
            assert_eq!(actual, expected);
            assert_eq!(a, c);
            assert_eq!(b, d);
            for &value in &composite[..mpx_count] {
                expected_mpx.push_back(value).unwrap();
            }
            for value in phases[..phase_count].iter().filter_map(|&p| worker.push_pair(p, true)) {
                assert!(value.abs_diff(expected_mpx.pop_front().unwrap()) <= 2);
            }
            assert!(expected_mpx.len() <= 1);
        }
    }

    #[test]
    fn fm_audio_filters_reject_alias_bands_by_seventy_db() {
        fn response<const N: usize>(rate: f32, cutoff: f32, first: u32, step: u32) {
            let taps = lowpass::<N>(cutoff, rate);
            for hz in (first..=(rate as u32 / 2)).step_by(step as usize) {
                let (mut re, mut im) = (0.0, 0.0);
                for (n, &tap) in taps.iter().enumerate() {
                    let angle = 2.0 * core::f32::consts::PI * hz as f32 * n as f32 / rate;
                    re += tap * libm::cosf(angle);
                    im += tap * libm::sinf(angle);
                }
                assert!(re * re + im * im < 1e-7, "{rate} Hz, {hz} Hz alias");
            }
        }
        for cutoff in [8_000.0, 12_000.0, 15_000.0] {
            response::<WIDE_TAPS>(DISCRIMINATOR_RATE, cutoff, 33_000, 250);
        }
        response::<USB_TAPS>(AUDIO_RATE, 4500.0, 6000, 50);
    }

    #[test]
    fn audio_blocks_match_scalar_processing_in_every_mode() {
        use crate::lionel::{Mode, Settings};
        for (mode, with_multiplex) in [
            (Mode::Lsb, false),
            (Mode::Usb, false),
            (Mode::Cw, false),
            (Mode::Am, false),
            (Mode::Nfm, false),
            (Mode::Wfm, false),
            (Mode::Wfm, true),
        ] {
            let settings = Settings {
                mode,
                squelch: [0;6],
                ..Settings::default()
            };
            let mut batch = ReceiveDsp::new(&settings).unwrap();
            let mut scalar = ReceiveDsp::new(&settings).unwrap();
            let mut sample_index = 0;
            for n in 0..32 {
                let count = [31, 64, 256, 17][n % 4];
                let mut iq = [(0i16, 0i16); 256];
                for sample in &mut iq[..count] {
                    let phase = 0.13 * sample_index as f64;
                    *sample = (
                        (10000.0 * libm::cos(phase)) as i16,
                        (10000.0 * libm::sin(phase)) as i16,
                    );
                    sample_index += 1;
                }
                let (mut a, mut b) = ([0; 256], [0; 256]);
                let mut multiplex = [0; 256];
                let (result, multiplex_count) = if with_multiplex {
                    batch.process_wfm_multiplex_block(
                        &iq[..count], &mut a, &mut b, &mut multiplex, 0.5,
                    ).unwrap()
                } else {
                    (batch.process_audio_block(&iq[..count], &mut a, &mut b), 0)
                };
                let (mut na, mut nb, mut nx, mut power) = (0, 0, 0, 0);
                for &(i, q) in &iq[..count] {
                    let frame = scalar.process_for_decoder_scaled(i, q, with_multiplex, 0.5);
                    if let Some(sample) = frame.speaker {
                        assert!(
                            (i32::from(sample) - i32::from(a[na])).abs() <= 1,
                            "{mode:?}"
                        );
                        na += 1;
                    }
                    if let Some(sample) = frame.usb {
                        assert!(
                            (i32::from(sample) - i32::from(b[nb])).abs() <= 1,
                            "{mode:?}"
                        );
                        nb += 1;
                    }
                    if let Some(sample) = frame.decoder {
                        assert_eq!(sample, multiplex[nx]);
                        nx += 1;
                    }
                    let i = i32::from(i) >> 8;
                    let q = i32::from(q) >> 8;
                    power += (i * i + q * q) as u32;
                }
                assert_eq!((result.speaker, result.usb, result.power), (na, nb, power));
                assert_eq!(multiplex_count, nx);
            }
        }
    }

    #[test]
    fn mirrored_fir_matches_convolution_across_ring_wrap() {
        fn check<const N: usize>() {
            let mut fir = Fir::<N>::new(4_500.0, 48_000.0);
            let mut history = [0.0f32; N];
            for n in 0..N * 5 {
                let sample = ((n * 37 % 257) as f32 - 128.0) / 128.0;
                history.rotate_left(1);
                history[N - 1] = sample;
                fir.push(sample);
                let expected: f32 = history
                    .iter()
                    .rev()
                    .zip(fir.coefficients.iter())
                    .map(|(sample, coefficient)| sample * coefficient)
                    .sum();
                assert!((fir.output() - expected).abs() < 2e-6, "N={N}, n={n}");
            }
        }
        check::<3>();
        check::<8>();
        check::<65>();
        check::<129>();
        check::<201>();
    }

    #[test]
    fn synchronous_am_tracks_carrier_and_selects_either_sideband() {
        use crate::lionel::{AmDetector, Mode, Settings};
        for mode in [AmDetector::Sync, AmDetector::SyncUsb, AmDetector::SyncLsb] {
            let mut decoder = ReceiveDsp::new(&Settings {
                am_detector: mode,
                mode: Mode::Am,
                ..Settings::default()
            })
            .unwrap();
            let mut result = [0.0f64; 2];
            let tones = [900.0, 1300.0];
            let tau = core::f64::consts::TAU;
            for index in 0..30_000 {
                let t = index as f64 / 24_000.0;
                let mut i = 0.0;
                let mut q = 0.0;
                for (amplitude, hz) in [(8500.0, 67.0), (2400.0, 967.0), (2400.0, -1233.0)] {
                    let phase = tau * hz * t;
                    i += amplitude * libm::cos(phase);
                    q += amplitude * libm::sin(phase);
                }
                if let Some(y) = decoder.process(i as i16, q as i16).speaker
                    && index >= 18_000
                {
                    for (sum, tone) in result.iter_mut().zip(tones) {
                        *sum += f64::from(y) * libm::cos(tau * tone * t);
                    }
                }
            }
            let [usb, lsb] = result.map(f64::abs);
            match mode {
                AmDetector::Sync => assert!(usb.min(lsb) > 300_000.0, "{result:?}"),
                AmDetector::SyncUsb => assert!(usb > 300_000.0 && usb > lsb * 10.0, "{result:?}"),
                AmDetector::SyncLsb => assert!(lsb > 300_000.0 && lsb > usb * 10.0, "{result:?}"),
                AmDetector::Envelope => unreachable!(),
            }
        }
    }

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
            squelch: [25;6],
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
            squelch: [25;6],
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
    fn live_squelch_changes_keep_both_audio_clocks_running() {
        for (mode, rate, deviation) in [
            (crate::lionel::Mode::Nfm,48_000_u32,1_000.0),
            (crate::lionel::Mode::Wfm,480_000_u32,30_000.0),
        ] {
            let settings=crate::lionel::Settings { mode, squelch: [100;6], ..crate::lionel::Settings::default() };
            let mut decoder=ReceiveDsp::new(&settings).unwrap();
            let mut reference=ReceiveDsp::new(&settings).unwrap();
            let mut phase=0.0_f64;
            let mut energies=[0.0_f64;2];
            for n in 0..rate/2 {
                if n==rate/4 { decoder.set_squelch(0); }
                let modulation=libm::sin(2.0*core::f64::consts::PI*1000.0*f64::from(n)/f64::from(rate));
                phase+=2.0*core::f64::consts::PI*deviation*modulation/f64::from(rate);
                let (i,q)=((10_000.0*libm::cos(phase)) as i16,(10_000.0*libm::sin(phase)) as i16);
                let frame=decoder.process(i,q); let unchanged=reference.process(i,q);
                assert_eq!(frame.speaker.is_some(),unchanged.speaker.is_some());
                assert_eq!(frame.usb.is_some(),unchanged.usb.is_some());
                if n% (rate/4)>rate/8 { energies[usize::from(n>=rate/4)]+=f64::from(frame.speaker.unwrap_or(0)).powi(2); }
            }
            assert!(energies[0]<1e5,"closed {mode:?}: {energies:?}");
            assert!(energies[1]>1e7,"open {mode:?}: {energies:?}");
        }
    }

    #[test]
    fn narrowband_squelch_gates_audio_without_resetting_demodulator_or_cadence() {
        use crate::lionel::{Mode,Settings};
        for mode in [Mode::Lsb,Mode::Usb,Mode::Cw,Mode::Am] {
            let settings=Settings {mode,squelch:[90;6],..Settings::default()};
            let mut gated=ReceiveDsp::new(&settings).unwrap();
            let mut open_settings=settings;open_settings.set_squelch_enabled(false);
            let mut reference=ReceiveDsp::new(&open_settings).unwrap();
            let rate=mode.profile().iq_rate;
            let mut closed_energy=0.0_f64;let mut open_energy=0.0_f64;
            for n in 0..rate/2 {
                if n==rate/4 {gated.set_squelch(0);}
                let amplitude=0.2+0.08*libm::sin(2.0*core::f64::consts::PI*1000.0*f64::from(n)/f64::from(rate));
                let i=(amplitude*32767.0) as i16;
                let actual=gated.process(i,0);let expected=reference.process(i,0);
                assert_eq!(actual.speaker.is_some(),expected.speaker.is_some());
                assert_eq!(actual.usb.is_some(),expected.usb.is_some());
                if n>=rate/4 {assert_eq!(actual,expected);open_energy+=f64::from(actual.speaker.unwrap_or(0)).powi(2);}
                else if n>=rate/8 {closed_energy+=f64::from(actual.speaker.unwrap_or(0)).powi(2);}
            }
            assert!(closed_energy<1e4,"closed {mode:?}: {closed_energy}");
            assert!(open_energy>1e5,"open {mode:?}: {open_energy}");
        }
    }

    #[test]
    fn squelch_telemetry_follows_actual_gate_and_unmutes_without_filter_reset() {
        for mode in [crate::lionel::Mode::Lsb,crate::lionel::Mode::Usb,crate::lionel::Mode::Cw,crate::lionel::Mode::Am,crate::lionel::Mode::Nfm,crate::lionel::Mode::Wfm] {
            let settings=crate::lionel::Settings {mode,squelch:[80;6],..crate::lionel::Settings::default()};
            let mut dsp=ReceiveDsp::new(&settings).unwrap();
            for _ in 0..5000 {dsp.process(0,0);}
            assert!(dsp.squelch_closed(),"{mode:?}");
            dsp.set_squelch(0);assert!(!dsp.squelch_closed(),"{mode:?}");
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
