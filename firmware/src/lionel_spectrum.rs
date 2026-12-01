//! Complex spectrum measurements and RF sweep geometry for Lionel.
use crate::lionel::{MAX_FREQUENCY, MIN_FREQUENCY};

pub const COLUMNS: usize = 480;
pub const NATIVE_SPAN: u32 = 200_000;
pub const IQ_RATE: u32 = 480_000;
pub const UNMEASURED: u8 = u8::MAX;
pub const SPANS: [u32; 17] = [
    COLUMNS as u32,
    1_000,
    2_000,
    5_000,
    12_000,
    30_000,
    60_000,
    120_000,
    NATIVE_SPAN,
    500_000,
    1_000_000,
    2_000_000,
    5_000_000,
    10_000_000,
    20_000_000,
    50_000_000,
    100_000_000,
];
pub const DEFAULT_ZOOM: u8 = 8;
const HOP_SPAN: u32 = 160_000;
pub type Analyzer = FftAnalyzer<1024, 512>;
type Complex = (f32, f32);

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Window {
    pub low: u32,
    pub span: u32,
}

impl Window {
    pub fn new(center: u32, zoom: u8) -> Self {
        let span = SPANS[usize::from(zoom).min(SPANS.len() - 1)];
        let low = center
            .saturating_sub(span / 2)
            .clamp(MIN_FREQUENCY, MAX_FREQUENCY - span);
        Self { low, span }
    }

    pub const fn scanning(self) -> bool {
        self.span > NATIVE_SPAN
    }

    pub fn hops(self) -> u32 {
        if self.scanning() {
            self.span.div_ceil(HOP_SPAN)
        } else {
            1
        }
    }

    pub fn segment(self, index: u32) -> (u32, u32) {
        let count = self.hops();
        (
            self.low + index * (self.span / count) + index.min(self.span % count),
            self.low + (index + 1) * (self.span / count) + (index + 1).min(self.span % count),
        )
    }

    pub fn tune(self, index: u32) -> u32 {
        let (start, end) = self.segment(index);
        start + (end - start) / 2
    }

    pub fn decimation(self) -> u32 {
        // Keep the visible edges well inside the decimated passband.
        if self.scanning() {
            1
        } else {
            (IQ_RATE * 5 / 8 / self.span).max(1)
        }
    }

    pub(crate) fn column(self, hz: u32) -> usize {
        ((u64::from(hz - self.low) * COLUMNS as u64) / u64::from(self.span)) as usize
    }

    fn column_edge(self, column: usize) -> u32 {
        self.low + (column as u64 * u64::from(self.span) / COLUMNS as u64) as u32
    }

    pub(crate) fn frequency_at(self, column: usize) -> u32 {
        let start = self.column_edge(column);
        let end = self.column_edge(column + 1);
        start + (end - start) / 2
    }
}

pub const fn audio_window(mode: crate::lionel::Mode) -> Window {
    use crate::lionel::Mode;
    Window { low: 0, span: match mode {
        Mode::Usb | Mode::Lsb | Mode::Cw => 3_000,
        Mode::Am | Mode::Nfm => 8_000,
        Mode::Wfm => 15_000,
    }}
}

/// FFT rate after any fixed measurement-only anti-alias decimation.
pub const fn audio_rate(mode: crate::lionel::Mode) -> u32 {
    if matches!(mode, crate::lionel::Mode::Wfm) { 48_000 } else { mode.profile().iq_rate }
}

/// Feed the plot ahead of the selected listening filter. Narrow modes receive
/// original I/Q. WFM receives the existing half-scale, 240 ksps discriminator.
pub struct AudioProbe {
    mode: crate::lionel::Mode,
    detector: crate::lionel::AmDetector,
    oscillator: crate::lionel_dsp::AmCarrier,
    dc: f32,
    previous: Option<(i16, i16)>,
    bfo_phase: u32,
    bfo_increment: u32,
    wfm_filter: crate::lionel_dsp::Fir<81>,
    wfm_phase: u8,
}

impl AudioProbe {
    pub fn new(settings: &crate::lionel::Settings) -> Self {
        Self {
            mode: settings.mode, detector: settings.am_detector,
            oscillator: Default::default(), dc: 0.0, previous: None, bfo_phase: 0,
            bfo_increment: ((u64::from(settings.cw_pitch) << 32) / 12_000) as u32,
            wfm_filter: crate::lionel_dsp::Fir::new(22_000.0, 240_000.0), wfm_phase: 0,
        }
    }

    pub fn is_real(&self) -> bool {
        use crate::lionel::{Mode, AmDetector};
        !matches!(self.mode, Mode::Usb | Mode::Lsb)
            && !(self.mode == Mode::Am && matches!(self.detector, AmDetector::SyncUsb | AmDetector::SyncLsb))
    }

    pub fn iq(&mut self, i: i16, q: i16) -> (i16, i16) {
        use crate::lionel::{Mode, AmDetector};
        match self.mode {
            Mode::Usb => (i, q),
            Mode::Lsb => (i, q.saturating_neg()),
            Mode::Cw => {
                let k = (self.bfo_phase >> 22) as usize;
                self.bfo_phase = self.bfo_phase.wrapping_add(self.bfo_increment);
                let sine = &crate::dsp_tables::SINE;
                let sample = (f32::from(i) * f32::from(sine[(k + 256) & 1023])
                    - f32::from(q) * f32::from(sine[k])) / 32768.0;
                (sample as i16, 0)
            }
            Mode::Am => {
                let (i, q) = (f32::from(i) / 32768.0, f32::from(q) / 32768.0);
                let (audio, imag) = match self.detector {
                    AmDetector::Envelope => (libm::sqrtf(i*i + q*q), 0.0),
                    detector => {
                        let (re, im, _) = self.oscillator.rotate(i, q);
                        (re, match detector {
                            AmDetector::SyncUsb => im, AmDetector::SyncLsb => -im, _ => 0.0
                        })
                    }
                };
                self.dc += 0.001 * (audio - self.dc);
                (((audio - self.dc) * 32768.0) as i16, (imag * 32768.0) as i16)
            }
            Mode::Nfm => {
                let hz = self.previous.replace((i, q)).map_or(0, |previous|
                    crate::lionel_dsp::dmr_discriminator(previous, (i, q)));
                ((f32::from(hz) * (32768.0 / 2500.0)) as i16, 0)
            }
            Mode::Wfm => unreachable!(),
        }
    }

    pub fn wfm(&mut self, phase: i16) -> Option<(i16, i16)> {
        self.wfm_filter.push(2.0 * f32::from(phase));
        self.wfm_phase += 1;
        if self.wfm_phase != 5 { return None; }
        self.wfm_phase = 0;
        Some((self.wfm_filter.output() as i16, 0))
    }
}

pub type Row = [u8; COLUMNS];

/// Display limits in sixteenths of a dB, offset from −100 dBFS.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DisplayScale {
    bottom: u16,
    top: u16,
}

impl Default for DisplayScale {
    fn default() -> Self {
        Self { bottom: 0, top: 100 * 16 }
    }
}

impl DisplayScale {
    pub fn update(previous: Option<Self>, row: &Row) -> Option<Self> {
        let mut histogram = [0u16; 101];
        let mut measured = 0u16;
        for &level in row.iter().filter(|&&level| level != UNMEASURED) {
            histogram[usize::from(level.min(100))] += 1;
            measured += 1;
        }
        if measured < 16 {
            return previous;
        }
        let percentile = |percent: u32| {
            let rank = u32::from(measured - 1) * percent / 100;
            let mut seen = 0;
            histogram.iter().position(|&count| {
                seen += u32::from(count);
                seen > rank
            }).unwrap_or(100) as u16
        };
        // Keep the noise near the bottom and let isolated strong carriers
        // reach the top without reducing the contrast of weaker signals.
        let bottom = percentile(35).saturating_sub(4).min(70);
        let top = (percentile(98) + 8).clamp(bottom + 30, 100);
        let target = Self { bottom: bottom * 16, top: top * 16 };
        let Some(old) = previous else { return Some(target); };
        let steps = if old.bottom.abs_diff(target.bottom) >= 12 * 16 { 2 } else { 6 };
        let smooth = |old, new| (old * (steps - 1) + new + steps / 2) / steps;
        Some(Self { bottom: smooth(old.bottom, target.bottom), top: smooth(old.top, target.top) })
    }

    pub fn dbfs_bounds(self) -> (i16, i16) {
        (((self.bottom + 8) / 16) as i16 - 100, ((self.top + 8) / 16) as i16 - 100)
    }

    pub fn position(self, level: u8, extent: u16) -> u16 {
        let value = (u16::from(level) * 16).clamp(self.bottom, self.top);
        (u32::from(value - self.bottom) * u32::from(extent) / u32::from(self.top - self.bottom)) as u16
    }
}

pub struct FftAnalyzer<const FFT: usize, const HALF: usize> {
    samples: [Complex; FFT],
    twiddles: [Complex; HALF],
    window: [f32; FFT],
    integrators: [[i64; 2]; 3],
    delays: [[i64; 2]; 3],
    factor: u32,
    gain: f32,
    phase: u32,
    warmup: u8,
    used: usize,
}

impl<const FFT: usize, const HALF: usize> FftAnalyzer<FFT, HALF> {
    pub fn new() -> Self {
        let mut storage = core::mem::MaybeUninit::uninit();
        Self::initialize(&mut storage);
        // SAFETY: All fields were initialized above.
        unsafe { storage.assume_init() }
    }

    /// Initialize the FFT directly in a workspace without a large temporary.
    pub fn initialize(storage: &mut core::mem::MaybeUninit<Self>) -> &mut Self {
        let ptr = storage.as_mut_ptr();
        assert!(FFT.is_power_of_two() && HALF == FFT / 2);
        // SAFETY: Every array element and scalar is written before any
        // reference to the initialized state is returned.
        unsafe {
            let samples = core::ptr::addr_of_mut!((*ptr).samples).cast::<Complex>();
            let twiddles = core::ptr::addr_of_mut!((*ptr).twiddles).cast::<Complex>();
            let window = core::ptr::addr_of_mut!((*ptr).window).cast::<f32>();
            samples.write_bytes(0, FFT);
            if FFT == 2048 {
                // Half-sample interpolation of the existing Q15 sine table
                // keeps full-spectrum snapshots cheap to prepare in SRAM.
                let sine = |step: usize| {
                    let i = (step / 2) & 1023;
                    let table = &crate::dsp_tables::SINE;
                    let a = f32::from(table[i]);
                    let b = f32::from(table[(i + 1) & 1023]);
                    (a + (b - a) * (step % 2) as f32 * 0.5) / 32767.0
                };
                for i in 0..HALF {
                    twiddles.add(i).write((sine(i + 512), -sine(i)));
                }
                for i in 0..FFT {
                    window.add(i).write((0.5 - 0.5 * sine(i + 512)) / 32768.0);
                }
            } else {
                for i in 0..HALF {
                    let angle = -core::f32::consts::TAU * i as f32 / FFT as f32;
                    twiddles.add(i).write((libm::cosf(angle), libm::sinf(angle)));
                }
                for i in 0..FFT {
                    let angle = core::f32::consts::TAU * i as f32 / FFT as f32;
                    window.add(i).write((0.5 - 0.5 * libm::cosf(angle)) / 32768.0);
                }
            }
            core::ptr::addr_of_mut!((*ptr).integrators).write([[0; 2]; 3]);
            core::ptr::addr_of_mut!((*ptr).delays).write([[0; 2]; 3]);
            core::ptr::addr_of_mut!((*ptr).factor).write(1);
            core::ptr::addr_of_mut!((*ptr).gain).write(1.0);
            core::ptr::addr_of_mut!((*ptr).phase).write(0);
            core::ptr::addr_of_mut!((*ptr).warmup).write(0);
            core::ptr::addr_of_mut!((*ptr).used).write(0);
            &mut *ptr
        }
    }

    pub fn reset(&mut self, factor: u32) {
        self.factor = factor;
        let gain = factor as f32;
        self.gain = 1.0 / (gain * gain * gain);
        self.integrators = [[0; 2]; 3];
        self.delays = [[0; 2]; 3];
        self.phase = 0;
        self.warmup = if factor > 1 { 3 } else { 0 };
        self.used = 0;
    }

    /// Returns true when one complete, contiguous FFT input is available.
    pub fn push(&mut self, i: i16, q: i16) -> bool {
        let mut sample = [i64::from(i), i64::from(q)];
        if self.factor > 1 {
            for stage in &mut self.integrators {
                stage[0] = stage[0].wrapping_add(sample[0]);
                stage[1] = stage[1].wrapping_add(sample[1]);
                sample = *stage;
            }
            self.phase += 1;
            if self.phase != self.factor {
                return false;
            }
            self.phase = 0;
            for delay in &mut self.delays {
                let old = *delay;
                *delay = sample;
                sample = [
                    sample[0].wrapping_sub(old[0]),
                    sample[1].wrapping_sub(old[1]),
                ];
            }
            if self.warmup != 0 {
                self.warmup -= 1;
                return false;
            }
        }
        let index = self.used;
        let scale = self.window[index] * self.gain;
        self.samples[index.reverse_bits() >> (usize::BITS - FFT.trailing_zeros())] =
            (sample[0] as f32 * scale, sample[1] as f32 * scale);
        self.used += 1;
        self.used == FFT
    }

    fn transform(&mut self) {
        let mut half = 1;
        while half < FFT {
            let width = 2 * half;
            for chunk in self.samples.chunks_exact_mut(width) {
                for i in 0..half {
                    let (a, b) = chunk[i];
                    let (c, d) = chunk[half + i];
                    let (x, y) = self.twiddles[i * (FFT / width)];
                    let (c, d) = (c * x - d * y, c * y + d * x);
                    chunk[i] = (a + c, b + d);
                    chunk[half + i] = (a - c, b - d);
                }
            }
            half = width;
        }
        self.used = 0;
    }

    /// dBFS spectrum over the specified band. Real inputs have conjugate bins
    /// so the positive-frequency magnitudes are doubled away from DC.
    pub fn measure_band<const N: usize>(
        &mut self, rate: u32, low: i32, high: i32, real: bool,
    ) -> [u8; N] {
        self.transform();
        let bin = |hz: i32| libm::roundf(hz as f32 * FFT as f32 / rate as f32) as i32;
        let start = bin(low);
        let available = bin(high) + 1 - start;
        assert!(available > 0 && N > 0);
        core::array::from_fn(|x| {
            // Peak-pool disjoint bins where possible. If the panel has more
            // pixels than bins, repeat bins rather than inventing resolution.
            let edge = |x: usize| start + (available * x as i32) / N as i32;
            let first = edge(x);
            let peak = (first..edge(x + 1).max(first + 1)).fold(0.0_f32, |peak, bin| {
                let (i, q) = self.samples[(bin as usize) & (FFT - 1)];
                let gain = if real && bin != 0 && bin != FFT as i32 / 2 { 4.0 } else { 1.0 };
                peak.max(gain * (i * i + q * q))
            });
            let level = 100.0 + 10.0 * libm::log10f(peak / ((FFT / 2) * (FFT / 2)) as f32);
            level.clamp(0.0, 100.0) as u8
        })
    }

    /// Stitch only the useful middle of this hop into absolute-frequency pixels.
    pub fn measure(&mut self, view: Window, hop: u32, inverted: bool, row: &mut Row) {
        self.transform();
        let (low, high) = view.segment(hop);
        let center = view.tune(hop);
        let first = view.column(low);
        let last = view.column(high - 1);
        let bin_hz = IQ_RATE as f32 / (self.factor as f32 * FFT as f32);
        for (x, pixel) in row.iter_mut().enumerate().take(last + 1).skip(first) {
            let left = view.column_edge(x).max(low);
            let right = view.column_edge(x + 1).min(high);
            let a = (left as i32 - center as i32) as f32 / bin_hz;
            let b = (right as i32 - center as i32) as f32 / bin_hz;
            let midpoint = libm::roundf((a + b) * 0.5) as i32;
            let first_bin = (libm::ceilf(a) as i32).min(midpoint);
            let last_bin = ((libm::ceilf(b) as i32) - 1).max(midpoint);
            let peak = (first_bin..=last_bin).fold(0.0_f32, |peak, bin| {
                let index = if inverted { -bin } else { bin } as usize & (FFT - 1);
                let (i, q) = self.samples[index];
                peak.max(i * i + q * q)
            });
            let level = (100.0 + 10.0 * libm::log10f(peak / ((FFT / 2) * (FFT / 2)) as f32))
                .clamp(0.0, 100.0) as u8;
            *pixel = if *pixel == UNMEASURED {
                level
            } else {
                (*pixel).max(level)
            };
        }
    }
}

/// Ring of packed 4-bit rows in the shared display workspace.
#[derive(Default)]
pub struct History {
    pub epoch: u32,
    row: u32,
    head: usize,
    count: usize,
}

impl History {
    pub const ROWS: usize = 114;
    pub const BYTES: usize = Self::ROWS * COLUMNS / 2;

    pub fn push(&mut self, storage: &mut [u8], serial: u32, row: &Row, scale: DisplayScale) {
        if self.count != 0 && serial == self.row {
            return;
        }
        let color = |level: u8| {
            if level == UNMEASURED {
                0
            } else {
                1 + scale.position(level, 14) as u8
            }
        };
        let width = COLUMNS / 2;
        for (out, pair) in storage[self.head * width..][..width]
            .iter_mut()
            .zip(row.chunks_exact(2))
        {
            *out = color(pair[0]) << 4 | color(pair[1]);
        }
        self.row = serial;
        self.head = (self.head + 1) % Self::ROWS;
        self.count = (self.count + 1).min(Self::ROWS);
    }

    pub fn level(&self, storage: &[u8], x: usize, y: usize) -> u8 {
        if y >= self.count {
            return 0;
        }
        let row = (self.head + Self::ROWS - y - 1) % Self::ROWS;
        let packed = storage[row * (COLUMNS / 2) + x / 2];
        if x.is_multiple_of(2) {
            packed >> 4
        } else {
            packed & 15
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FFT: usize = 1024;

    #[test]
    fn audio_fft_peaks_at_the_correct_cursor_frequency_in_every_span() {
        use crate::lionel::Mode;
        for (mode, tone) in [(Mode::Cw, 700), (Mode::Am, 7200), (Mode::Nfm, 7300), (Mode::Wfm, 14_000)] {
            let view = audio_window(mode);
            let rate = audio_rate(mode);
            let mut fft = FftAnalyzer::<2048, 1024>::new();
            for n in 0..2048 {
                let phase = core::f32::consts::TAU * (n * tone) as f32 / rate as f32;
                assert_eq!(fft.push((16_000.0 * libm::sinf(phase)) as i16, 0), n == 2047);
            }
            let row: Row = fft.measure_band(rate, 0, view.span as i32, true);
            let (peak, level) = row.iter().enumerate().max_by_key(|(_, value)| *value).unwrap();
            assert!(view.frequency_at(peak).abs_diff(tone) < 2 * view.span / COLUMNS as u32);
            assert!(*level >= 91 && *level <= 95);
        }
    }

    #[test]
    fn prefilter_probe_displays_tones_above_each_listening_passband() {
        use crate::lionel::{AmDetector, Mode, Settings};
        use core::f32::consts::TAU;
        for (mode, detector, tone) in [
            (Mode::Usb, AmDetector::Envelope, 2700),
            (Mode::Lsb, AmDetector::Envelope, 2700),
            (Mode::Cw, AmDetector::Envelope, 1900),
            (Mode::Am, AmDetector::Envelope, 4200),
            (Mode::Am, AmDetector::Sync, 4200),
            (Mode::Am, AmDetector::SyncUsb, 4200),
            (Mode::Am, AmDetector::SyncLsb, 4200),
            (Mode::Nfm, AmDetector::Envelope, 5800),
            (Mode::Wfm, AmDetector::Envelope, 13_500),
        ] {
            let mut settings = Settings { mode, am_detector: detector, ..Default::default() };
            assert!(settings.set_filter(mode.filters()[0]));
            let mut probe = AudioProbe::new(&settings);
            let mut fft = FftAnalyzer::<2048, 1024>::new();
            let input_rate = if mode == Mode::Wfm { 240_000 } else { audio_rate(mode) };
            let mut count = 0;
            for n in 0..50_000 {
                let t = TAU * n as f32 / input_rate as f32;
                let signal = t * tone as f32;
                let sample = match mode {
                    Mode::Wfm => probe.wfm((7000.0 * signal.sin()) as i16),
                    Mode::Am => {
                        let re = 15000.0 + 5000.0 * signal.cos();
                        let sign = if detector == AmDetector::SyncLsb { -1.0 } else { 1.0 };
                        Some(probe.iq(re as i16, (sign * 5000.0 * signal.sin()) as i16))
                    }
                    mode => {
                        let angle = match mode {
                            Mode::Nfm => 0.2 * signal.sin(),
                            Mode::Lsb => -signal,
                            Mode::Cw => t * (tone - u32::from(settings.cw_pitch)) as f32,
                            _ => signal,
                        };
                        Some(probe.iq((15000.0 * angle.cos()) as i16, (15000.0 * angle.sin()) as i16))
                    }
                };
                if let Some((i, q)) = sample {
                    count += 1;
                    if count > 2048 && fft.push(i, q) { break; }
                }
            }
            assert_eq!(count, 4096);
            let view = audio_window(mode);
            let row: Row = fft.measure_band(audio_rate(mode), 0, view.span as i32, probe.is_real());
            let (peak, &level) = row.iter().enumerate().max_by_key(|(_, v)| *v).unwrap();
            assert!(view.frequency_at(peak).abs_diff(tone) < 40 && level > 75,
                "{mode:?} {detector:?} peak {} level {level}", view.frequency_at(peak));
        }
    }

    #[test]
    fn narrowing_usb_audio_rejects_a_tone_that_remains_on_the_plot() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_dsp::ReceiveDsp;
        let measure = |bandwidth| {
            let mut settings = Settings { mode: Mode::Usb, ..Default::default() };
            assert!(settings.set_filter(bandwidth));
            let mut playback = ReceiveDsp::new(&settings).unwrap();
            let mut probe = AudioProbe::new(&settings);
            let mut fft = FftAnalyzer::<2048, 1024>::new();
            let mut speaker_peak = 0;
            for n in 0..4096 {
                let phase = core::f32::consts::TAU * 2650.0 * n as f32 / 24000.0;
                let iq = ((15000.0 * phase.cos()) as i16, (15000.0 * phase.sin()) as i16);
                let frame = playback.process(iq.0, iq.1);
                let (i, q) = probe.iq(iq.0, iq.1);
                if n >= 2048 {
                    if let Some(s) = frame.speaker { speaker_peak = speaker_peak.max(s.unsigned_abs()); }
                    fft.push(i,q);
                }
            }
            let row: Row = fft.measure_band(24_000, 0, 3_000, false);
            (speaker_peak, row)
        };
        let (narrow, narrow_plot) = measure(1800);
        let (wide, wide_plot) = measure(3000);
        assert!(wide > 1000 && narrow < wide / 8, "wide {wide}, narrow {narrow}");
        assert_eq!(wide_plot, narrow_plot);
    }

    #[test]
    fn fm_plot_pixels_have_separate_fft_bins_across_every_span() {
        use crate::lionel_analyzer::{FM_AUDIO_COLUMNS, FM_RF_HALF_SPAN_KHZ, FM_RF_RATE, FM_SCOPE_COLUMNS, FM_STEREO_RATE};
        const SIZE: usize = 2048;
        let rf_half = FM_RF_HALF_SPAN_KHZ * 1_000;
        for (rate, low, high, width) in [
            (FM_RF_RATE as i32, -rf_half, rf_half, FM_SCOPE_COLUMNS),
            (160_000, 0, 80_000, FM_SCOPE_COLUMNS),
            (FM_STEREO_RATE as i32, 0, 25_000, FM_AUDIO_COLUMNS),
        ] {
            let mut fft = FftAnalyzer::<SIZE, { SIZE / 2 }>::new();
            let tone = (low + (high - low) / 5) * SIZE as i32 / rate;
            for n in 0..SIZE {
                let phase = core::f32::consts::TAU * n as f32 * tone as f32 / SIZE as f32;
                fft.push((libm::cosf(phase) * 12000.) as i16, (libm::sinf(phase) * 12000.) as i16);
            }
            let peak = |row: &[u8]| row.iter().enumerate().max_by_key(|&(_, value)| *value).unwrap().0;
            let pixel = if width == FM_AUDIO_COLUMNS {
                peak(&fft.measure_band::<FM_AUDIO_COLUMNS>(rate as u32, low, high, false))
            } else {
                peak(&fft.measure_band::<FM_SCOPE_COLUMNS>(rate as u32, low, high, false))
            };
            assert!(pixel.abs_diff(width / 5) <= 2, "peak pixel {pixel}");
        }
    }

    #[test]
    fn sweep_covers_the_plot_and_hardware_limits() {
        for dial in [MIN_FREQUENCY, 96_800_000, MAX_FREQUENCY] {
            let view = Window::new(dial, SPANS.len() as u8 - 1);
            assert_eq!(view.span, 100_000_000);
            assert!(view.scanning());
            let mut edge = view.low;
            for i in 0..view.hops() {
                let (low, high) = view.segment(i);
                assert_eq!(edge, low);
                assert!(high - low <= HOP_SPAN);
                edge = high;
            }
            assert_eq!(edge, view.low + view.span);
            assert!(edge <= MAX_FREQUENCY);
        }
    }

    #[test]
    fn stitching_keeps_peaks_and_leaves_unlocked_slices_unmeasured() {
        let view = Window::new(100_000_000, DEFAULT_ZOOM + 1);
        let mut analyzer = Analyzer::new();
        let mut row = [UNMEASURED; COLUMNS];
        for hop in [0, 2, 3] {
            analyzer.reset(1);
            for n in 0..FFT {
                let phase = core::f32::consts::TAU * (n * 100 % FFT) as f32 / FFT as f32;
                assert_eq!(
                    analyzer.push(
                        (libm::cosf(phase) * 16000.0) as i16,
                        (libm::sinf(phase) * 16000.0) as i16,
                    ),
                    n + 1 == FFT
                );
            }
            analyzer.measure(view, hop, false, &mut row);
            let peak = view.column(view.tune(hop) + 46_875);
            assert!(row[peak] >= 93, "column {peak}: {}", row[peak]);
        }
        assert_eq!(row[view.column(view.tune(1))], UNMEASURED);
        assert_ne!(row[0], UNMEASURED);
        assert_ne!(row[COLUMNS - 1], UNMEASURED);
    }

    #[test]
    fn auto_contrast_resolves_weak_signals_and_tracks_a_changing_noise_floor() {
        let mut row = [18; COLUMNS];
        row[0..30].fill(UNMEASURED);
        row[64] = 24;
        row[256] = 96;
        let quiet = DisplayScale::update(None, &row).unwrap();
        assert_eq!(quiet.dbfs_bounds(), (-86, -56));
        assert_eq!(quiet.position(96, 100), 100);
        assert!(quiet.position(24, 100) - quiet.position(18, 100) >= 20);
        assert_eq!(DisplayScale::update(Some(quiet), &[UNMEASURED; COLUMNS]), Some(quiet));

        row.fill(38);
        row[64] = 44;
        let mut tracking = DisplayScale::update(Some(quiet), &row).unwrap();
        assert_eq!(tracking.dbfs_bounds(), (-76, -46));
        for _ in 0..30 {
            tracking = DisplayScale::update(Some(tracking), &row).unwrap();
        }
        assert_eq!(tracking.dbfs_bounds(), (-66, -36));
        assert!(tracking.position(44, 100).abs_diff(quiet.position(24, 100)) <= 1);
    }

    #[test]
    fn waterfall_scrolls_once_per_completed_row_and_retains_gaps() {
        let mut history = History::default();
        let mut storage = [0; History::BYTES];
        let mut row = [UNMEASURED; COLUMNS];
        row[1] = 100;
        history.push(&mut storage, 51, &row, DisplayScale::default());
        assert_eq!(history.level(&storage, 0, 0), 0);
        assert_eq!(history.level(&storage, 1, 0), 15);
        history.push(&mut storage, 51, &row, DisplayScale::default());
        assert_eq!(history.level(&storage, 1, 1), 0);
        row[0] = 45;
        let scale = DisplayScale::update(None, &[35; COLUMNS]).unwrap();
        history.push(&mut storage, 52, &row, scale);
        assert_eq!(history.level(&storage, 0, 0), 7);
        assert_eq!(history.level(&storage, 1, 1), 15);
    }

    #[test]
    fn deepest_zoom_measures_signed_tones_at_one_hz_per_column() {
        let view = Window::new(14_200_000, 0);
        assert_eq!(view.span, COLUMNS as u32);
        assert!(IQ_RATE as f32 / (FFT as f32 * view.decimation() as f32) <= 1.0);
        for inverted in [false, true] {
            let mut analyzer = Analyzer::new();
            analyzer.reset(view.decimation());
            for n in 0.. {
                let phase = core::f32::consts::TAU * (n * 137 % IQ_RATE) as f32 / IQ_RATE as f32;
                let i = (libm::cosf(phase) * 16000.0) as i16;
                let q = (libm::sinf(phase) * 16000.0) as i16;
                if analyzer.push(i, if inverted { -q } else { q }) {
                    break;
                }
            }
            let mut row = [UNMEASURED; COLUMNS];
            analyzer.measure(view, 0, inverted, &mut row);
            let (x, _) = row
                .into_iter()
                .enumerate()
                .max_by_key(|&(_, peak)| peak)
                .unwrap();
            assert!(x.abs_diff(COLUMNS / 2 + 137) <= 1, "peak {x}");
        }
    }
}
