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

pub type Row = [u8; COLUMNS];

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
        assert!(available >= N as i32);
        core::array::from_fn(|x| {
            // Each pixel owns a disjoint, nonempty range of FFT bins.
            let edge = |x: usize| start + (available * x as i32) / N as i32;
            let peak = (edge(x)..edge(x + 1)).fold(0.0_f32, |peak, bin| {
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

    pub fn push(&mut self, storage: &mut [u8], serial: u32, row: &Row) {
        if self.count != 0 && serial == self.row {
            return;
        }
        let color = |level: u8| {
            if level == UNMEASURED {
                0
            } else {
                1 + (u16::from(level.min(100)) * 14 / 100) as u8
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
    fn waterfall_scrolls_once_per_completed_row_and_retains_gaps() {
        let mut history = History::default();
        let mut storage = [0; History::BYTES];
        let mut row = [UNMEASURED; COLUMNS];
        row[1] = 100;
        history.push(&mut storage, 51, &row);
        assert_eq!(history.level(&storage, 0, 0), 0);
        assert_eq!(history.level(&storage, 1, 0), 15);
        history.push(&mut storage, 51, &row);
        assert_eq!(history.level(&storage, 1, 1), 0);
        row[0] = 50;
        history.push(&mut storage, 52, &row);
        assert_eq!(history.level(&storage, 0, 0), 8);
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
