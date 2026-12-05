//! WSPR-2 receive, using the published WSJT-X WSPR protocol (Appendix B).
use core::{fmt::Write, mem::MaybeUninit};

use crate::lionel_ft8::Message;

const SYMBOLS: usize = 162;
pub(crate) const FFT: usize = 512;
const SYMBOL_SAMPLES: usize = FFT / 2;
const HOP: usize = SYMBOL_SAMPLES / 4;
pub(crate) const RATE: f32 = 375.0;
// Both 375 Hz spectrograms use this hop and the same decimation FIR.
pub(crate) fn row_start_ms(row: usize) -> i16 {
    ((row as i32 * (HOP as i32 * 32) - 128) / 12) as i16
}

const BINS: usize = 301;
const ROWS: usize = 680;
const POLY: [u32; 2] = [0xf2d05351, 0xe4613c47];
const SYNC: [u8; SYMBOLS] = [
    1, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0,
    0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0,
    0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0,
    0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 1,
    0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 1, 1, 0,
    0, 0,
];

// 176 Hz cutoff, Hamming window, 12 kHz input. Only the symmetric half is stored.
const LOWPASS: [f32; 129] = [
    -1.385969856e-04,
    -1.525964832e-04,
    -1.661260953e-04,
    -1.791739297e-04,
    -1.917073310e-04,
    -2.036702898e-04,
    -2.149813856e-04,
    -2.255323283e-04,
    -2.351871534e-04,
    -2.437821152e-04,
    -2.511263129e-04,
    -2.570030706e-04,
    -2.611720829e-04,
    -2.633723206e-04,
    -2.633256814e-04,
    -2.607413557e-04,
    -2.553208633e-04,
    -2.467637060e-04,
    -2.347735668e-04,
    -2.190649745e-04,
    -1.993703436e-04,
    -1.754472863e-04,
    -1.470860869e-04,
    -1.141172217e-04,
    -7.641879873e-05,
    -3.392379137e-05,
    1.337306541e-05,
    6.540884758e-05,
    1.220466130e-04,
    1.830702976e-04,
    2.481804598e-04,
    3.169909863e-04,
    3.890268680e-04,
    4.637231406e-04,
    5.404250731e-04,
    6.183896758e-04,
    6.967885811e-04,
    7.747123355e-04,
    8.511761241e-04,
    9.251269291e-04,
    9.954521059e-04,
    1.060989339e-03,
    1.120537924e-03,
    1.172871296e-03,
    1.216750712e-03,
    1.250939971e-03,
    1.274221045e-03,
    1.285410459e-03,
    1.283376267e-03,
    1.267055446e-03,
    1.235471505e-03,
    1.187752114e-03,
    1.123146553e-03,
    1.041042739e-03,
    9.409836447e-04,
    8.226828615e-04,
    6.860391021e-04,
    5.311494243e-04,
    3.583209698e-04,
    1.680810195e-04,
    -3.881482033e-05,
    -2.613764702e-04,
    -4.983754232e-04,
    -7.483431168e-04,
    -1.009571744e-03,
    -1.280117594e-03,
    -1.557806979e-03,
    -1.840244803e-03,
    -2.124825751e-03,
    -2.408748116e-03,
    -2.689030188e-03,
    -2.962529140e-03,
    -3.225962308e-03,
    -3.475930713e-03,
    -3.708944689e-03,
    -3.921451401e-03,
    -4.109864054e-03,
    -4.270592552e-03,
    -4.400075338e-03,
    -4.494812146e-03,
    -4.551397369e-03,
    -4.566553718e-03,
    -4.537165872e-03,
    -4.460313774e-03,
    -4.333305251e-03,
    -4.153707612e-03,
    -3.919377910e-03,
    -3.628491520e-03,
    -3.279568743e-03,
    -2.871499111e-03,
    -2.403563121e-03,
    -1.875451125e-03,
    -1.287279136e-03,
    -6.396013267e-04,
    6.658095602e-05,
    8.298138383e-04,
    1.648189337e-03,
    2.519347648e-03,
    3.440483357e-03,
    4.408355593e-03,
    5.419302103e-03,
    6.469257185e-03,
    7.553773396e-03,
    8.668046886e-03,
    9.806946200e-03,
    1.096504433e-02,
    1.213665379e-02,
    1.331586444e-02,
    1.449658372e-02,
    1.567257909e-02,
    1.683752209e-02,
    1.798503398e-02,
    1.910873221e-02,
    2.020227761e-02,
    2.125942172e-02,
    2.227405394e-02,
    2.324024800e-02,
    2.415230742e-02,
    2.500480944e-02,
    2.579264719e-02,
    2.651106954e-02,
    2.715571841e-02,
    2.772266306e-02,
    2.820843125e-02,
    2.861003674e-02,
    2.892500302e-02,
    2.915138312e-02,
    2.928777512e-02,
    2.933333333e-02,
];

#[derive(Clone, Copy, Default)]
struct Iq {
    i: f32,
    q: f32,
}

impl Iq {
    fn angle(angle: f32) -> Self {
        Self {
            i: libm::cosf(angle),
            q: libm::sinf(angle),
        }
    }

    fn mul(self, rhs: Self) -> Self {
        Self {
            i: self.i * rhs.i - self.q * rhs.q,
            q: self.i * rhs.q + self.q * rhs.i,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Candidate {
    bin: usize,
    row: usize,
    sync: i32,
}

struct Workspace<const CELLS: usize, const MIX_PERIOD: usize, const POWER_GROUPS: usize> {
    spectrum: [u8; CELLS],
    power_by_group: [f32; POWER_GROUPS],
    mix: [Iq; MIX_PERIOD],
    image_delay: [Iq; 12],
    twiddle: [Iq; FFT / 2],
    filter: [Iq; 2 * LOWPASS.len() - 1],
    symbol: [Iq; SYMBOL_SAMPLES],
    transform: [Iq; FFT],
}

pub(crate) struct Spectrogram<
    'a,
    const ROWS: usize,
    const BINS: usize,
    const CELLS: usize,
    const MIX_PERIOD: usize = 8,
    const POWER_GROUPS: usize = 0,
> {
    workspace: &'a mut Workspace<CELLS, MIX_PERIOD, POWER_GROUPS>,
    input: usize,
    decimated: usize,
    rows: usize,
}

impl<
    'a,
    const ROWS: usize,
    const BINS: usize,
    const CELLS: usize,
    const MIX_PERIOD: usize,
    const POWER_GROUPS: usize,
> Spectrogram<'a, ROWS, BINS, CELLS, MIX_PERIOD, POWER_GROUPS>
{
    pub const WORKSPACE_WORDS: usize =
        size_of::<Workspace<CELLS, MIX_PERIOD, POWER_GROUPS>>().div_ceil(size_of::<u64>());

    pub fn new(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        let buffer = memory.get_mut(..Self::WORKSPACE_WORDS)?;
        const {
            assert!(align_of::<u64>() >= align_of::<Workspace<CELLS, MIX_PERIOD, POWER_GROUPS>>());
            assert!(MIX_PERIOD > 0);
            assert!(
                (CELLS == ROWS * BINS && POWER_GROUPS == 0)
                    || (BINS % 2 == 1 && CELLS == ROWS * BINS.div_ceil(2) && POWER_GROUPS == BINS.div_ceil(8))
            );
        };
        // SAFETY: The exclusive buffer has the size and alignment of Workspace.
        // Its arrays contain only floats and bytes, all valid after zeroing.
        // Initialize in place to keep the workspace off the core-1 stack.
        let workspace = unsafe {
            let ptr = buffer
                .as_mut_ptr()
                .cast::<Workspace<CELLS, MIX_PERIOD, POWER_GROUPS>>();
            ptr.write_bytes(0, 1);
            &mut *ptr
        };
        for (n, v) in workspace.mix.iter_mut().enumerate() {
            *v = Iq::angle(-core::f32::consts::TAU * n as f32 / MIX_PERIOD as f32);
        }
        for (n, v) in workspace.twiddle.iter_mut().enumerate() {
            *v = Iq::angle(-core::f32::consts::TAU * n as f32 / FFT as f32);
        }
        Some(Self {
            workspace,
            input: 0,
            decimated: 0,
            rows: 0,
        })
    }

    pub fn reset(&mut self) {
        self.workspace.filter.fill(Iq::default());
        self.workspace.image_delay.fill(Iq::default());
        self.workspace.power_by_group.fill(0.0);
        self.input = 0;
        self.decimated = 0;
        self.rows = 0;
    }

    pub fn push(&mut self, sample: i16) -> bool {
        if self.rows == ROWS {
            return true;
        }
        let mixed = self.workspace.mix[self.input % self.workspace.mix.len()];
        let sample = f32::from(sample) / 32768.0;
        let pos = self.input % self.workspace.filter.len();
        let input = Iq {
            i: sample * mixed.i,
            q: sample * mixed.q,
        };
        self.workspace.filter[pos] = if CELLS == ROWS * BINS {
            input
        } else {
            // Double zero at ±1 kHz before decimation. A loud station in the
            // other search window must not alias into this one at n × 375 Hz.
            let delay = &mut self.workspace.image_delay;
            let index = self.input % 12;
            let six = delay[(index + 6) % 12];
            let twelve = core::mem::replace(&mut delay[index], input);
            Iq {
                i: 0.25 * (input.i + 2.0 * six.i + twelve.i),
                q: 0.25 * (input.q + 2.0 * six.q + twelve.q),
            }
        };
        self.input += 1;
        if self.input % 32 != 0 {
            return false;
        }

        let middle = LOWPASS.len() - 1;
        let center = self.workspace.filter
            [(pos + self.workspace.filter.len() - middle) % self.workspace.filter.len()];
        let mut out = Iq {
            i: center.i * LOWPASS[middle],
            q: center.q * LOWPASS[middle],
        };
        for (tap, gain) in LOWPASS[..middle].iter().enumerate() {
            let a = self.workspace.filter
                [(pos + self.workspace.filter.len() - tap) % self.workspace.filter.len()];
            let b = self.workspace.filter[(pos + 1 + tap) % self.workspace.filter.len()];
            out.i += (a.i + b.i) * gain;
            out.q += (a.q + b.q) * gain;
        }
        self.workspace.symbol[self.decimated % SYMBOL_SAMPLES] = out;
        self.decimated += 1;
        if self.decimated >= SYMBOL_SAMPLES && self.decimated % HOP == 0 {
            self.record_spectrum();
        }
        self.rows == ROWS
    }

    fn record_spectrum(&mut self) {
        let head = self.decimated % SYMBOL_SAMPLES;
        self.workspace.transform.fill(Iq::default());
        for i in 0..SYMBOL_SAMPLES {
            self.workspace.transform[i.reverse_bits() >> (usize::BITS - FFT.ilog2())] =
                self.workspace.symbol[(head + i) % SYMBOL_SAMPLES];
        }
        for stage in 1..=FFT.ilog2() {
            let width = 1 << stage;
            let half = width / 2;
            for group in self.workspace.transform.chunks_exact_mut(width) {
                for j in 0..half {
                    let a = group[j];
                    let b = group[j + half].mul(self.workspace.twiddle[j * FFT / width]);
                    group[j] = Iq {
                        i: a.i + b.i,
                        q: a.q + b.q,
                    };
                    group[j + half] = Iq {
                        i: a.i - b.i,
                        q: a.q - b.q,
                    };
                }
            }
        }

        let powers = |bin: usize| {
            let z = self.workspace.transform[(FFT + bin - BINS / 2) % FFT];
            (z.i * z.i + z.q * z.q).max(1e-12)
        };
        let stride = CELLS / ROWS;
        let row = &mut self.workspace.spectrum[self.rows * stride..][..stride];
        if stride == BINS {
            for (bin, cell) in row.iter_mut().enumerate() {
                *cell = (160.0 + 20.0 * libm::log10f(powers(bin))).clamp(0.0, 255.0) as u8;
            }
        } else {
            // The four tones use only within-row contrasts. Follow the row
            // noise floor and keep the peak in range. The unused high nibble
            // of the last byte carries the scale without a second allocation.
            let mut levels = [0u8; BINS];
            let mut sum = 0u32;
            let mut peak = 0u8;
            for (bin, power) in (0..BINS).map(powers).enumerate() {
                self.workspace.power_by_group[bin / 8] += power;
                let level = (160.0 + 20.0 * libm::log10f(power)).clamp(0.0, 255.0) as u8;
                levels[bin] = level;
                sum += u32::from(level);
                peak = peak.max(level);
            }
            // One level represents 0.5 dB. Nine dB below the logarithmic mean
            // retains weak-tone contrast without spending codes on deep nulls.
            let floor = (sum / BINS as u32).saturating_sub(18) as u8;
            let scale = peak.saturating_sub(floor).div_ceil(15).clamp(1, 15);
            for (bin, level) in levels.into_iter().enumerate() {
                let value = u16::from(level.saturating_sub(floor)) + u16::from(scale / 2);
                let code = (value / u16::from(scale)).min(15) as u8;
                if bin & 1 == 0 {
                    row[bin / 2] = code;
                } else {
                    row[bin / 2] |= code << 4;
                }
            }
            row[stride - 1] |= scale << 4;
        }
        self.rows += 1;
    }

    pub(crate) fn level(&self, row: usize, bin: usize) -> i32 {
        debug_assert!(row < self.rows && bin < BINS);
        debug_assert_eq!(CELLS, ROWS * BINS);
        i32::from(self.workspace.spectrum[row * BINS + bin])
    }

    pub(crate) fn four_tone_levels(&self, row: usize, base: usize) -> [i32; 4] {
        debug_assert!(row < self.rows && base + 6 < BINS);
        let packed = &self.workspace.spectrum[row * BINS.div_ceil(2)..];
        let scale = i32::from(packed[BINS / 2] >> 4);
        core::array::from_fn(|tone| {
            let bin = base + 2 * tone;
            i32::from((packed[bin / 2] >> (4 * (bin & 1))) & 15) * scale
        })
    }

    pub(crate) fn tone_power(&self, bin: usize) -> f32 {
        // Four tones occupy about seven adjacent bins. Include each group once.
        self.workspace.power_by_group[bin / 8..=(bin + 6).min(BINS - 1) / 8]
            .iter()
            .sum()
    }

    pub(crate) fn complete(&self) -> bool {
        self.rows == ROWS
    }
}

type WsprSpectrum<'a> = Spectrogram<'a, ROWS, BINS, { ROWS * BINS }>;

pub struct Decoder<'a> {
    spectrum: WsprSpectrum<'a>,
}

impl<'a> Decoder<'a> {
    pub const WORKSPACE_WORDS: usize = WsprSpectrum::WORKSPACE_WORDS;

    pub fn new(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        Some(Self {
            spectrum: WsprSpectrum::new(memory)?,
        })
    }

    pub fn reset(&mut self) {
        self.spectrum.reset();
    }

    /// Prime the filter and spectrum with silence without running its FFTs.
    pub fn start_after_silence(&mut self, samples: u32) -> bool {
        let input = samples as usize;
        let decimated = input / 32;
        let rows = decimated.checked_sub(SYMBOL_SAMPLES).map_or(0, |n| n / HOP + 1);
        self.spectrum.reset();
        if rows >= ROWS {
            return false;
        }

        self.spectrum.input = input;
        self.spectrum.decimated = decimated;
        self.spectrum.rows = rows;
        self.spectrum.workspace.symbol.fill(Iq::default());
        self.spectrum.workspace.spectrum[..rows * BINS].fill(0);
        true
    }

    pub fn push(&mut self, sample: i16) -> bool {
        self.spectrum.push(sample)
    }

    /// Higher sync score means received energy favors the fixed sync bits.
    fn sync_score(&self, row: usize, bin: usize) -> i32 {
        SYNC.iter()
            .enumerate()
            .map(|(symbol, &bit)| {
                let row = row + 4 * symbol;
                let correct = bin + 2 * usize::from(bit);
                let other = bin + 2 * usize::from(1 - bit);
                self.spectrum
                    .level(row, correct)
                    .max(self.spectrum.level(row, correct + 4))
                    - self
                        .spectrum
                        .level(row, other)
                        .max(self.spectrum.level(row, other + 4))
            })
            .sum()
    }

    pub fn decode(&self, mut active: impl FnMut() -> bool) -> heapless::Vec<Message, 16> {
        let mut messages = heapless::Vec::new();
        if !self.spectrum.complete() {
            return messages;
        }
        let last_row = ROWS - 1 - 4 * (SYMBOLS - 1);
        let mut candidates = [Candidate::default(); BINS - 6];
        for (bin, candidate) in candidates.iter_mut().enumerate() {
            if !active() {
                return messages;
            }
            *candidate = (0..=last_row)
                .map(|row| Candidate {
                    bin,
                    row,
                    sync: self.sync_score(row, bin),
                })
                .max_by_key(|candidate| candidate.sync)
                .unwrap();
        }
        candidates.sort_unstable_by_key(|c| core::cmp::Reverse(c.sync));

        let mut attempts = 0;
        for i in 0..candidates.len() {
            let c = candidates[i];
            if !active() || attempts == 24 || c.sync < (SYMBOLS as i32) * 2 {
                break;
            }
            if candidates[..i]
                .iter()
                .any(|other| other.bin.abs_diff(c.bin) <= 1)
            {
                continue;
            }
            attempts += 1;
            if let Some(message) = self.decode_candidate(c) {
                let already_seen = messages.iter().any(|previous: &Message| {
                    previous.audio_hz.abs_diff(message.audio_hz) <= 3
                        && previous.text == message.text
                });
                if !already_seen && messages.push(message).is_err() {
                    break;
                }
            }
        }
        messages
    }

    fn decode_candidate(&self, candidate: Candidate) -> Option<Message> {
        let mut metrics = [0i32; SYMBOLS];
        let mut coded_index = 0;
        for index in 0..=u8::MAX {
            let symbol = usize::from(index.reverse_bits());
            if symbol < SYMBOLS {
                let bin = candidate.bin + 2 * usize::from(SYNC[symbol]);
                let row = candidate.row + symbol * 4;
                metrics[coded_index] =
                    self.spectrum.level(row, bin + 4) - self.spectrum.level(row, bin);
                coded_index += 1;
            }
        }

        let payload = recover_payload(&metrics)?;
        let text = unpack(payload)?;
        let audio_hz =
            1500.0 + (candidate.bin as f32 - (BINS / 2) as f32 + 3.0) * RATE / FFT as f32;
        Some(Message {
            audio_hz: (audio_hz + 0.5) as u16,
            start_ms: Some(row_start_ms(candidate.row)),
            snr_db: self.estimate_snr(candidate, payload),
            text,
        })
    }

    fn estimate_snr(&self, candidate: Candidate, payload: u64) -> Option<i8> {
        // Re-encode the decoded payload to recover the transmitted tone per
        // symbol. The off-channel bins estimate local noise power.
        let neighbors = [candidate.bin.checked_sub(10), candidate.bin.checked_sub(6),
            Some(candidate.bin + 12), Some(candidate.bin + 16)];
        let bins = || neighbors.into_iter().flatten().filter(|&bin| bin < BINS);
        let count = bins().count() as f32;
        let mut air_order = (0..=u8::MAX).map(|i| usize::from(i.reverse_bits())).filter(|&i| i < SYMBOLS);
        let mut register = 0u32;
        let mut on = 0.0f32;
        let mut off = 0.0f32;
        for bit in 0..SYMBOLS / 2 {
            register <<= 1;
            if bit < 50 {
                register |= (payload >> (49 - bit)) as u32 & 1;
            }
            for polynomial in POLY {
                let symbol = air_order.next()?;
                // A quarter of the symbols covers the whole receive window.
                if symbol % 4 != 0 {
                    continue;
                }
                let coded = (polynomial & register).count_ones() as usize & 1;
                let row = candidate.row + symbol * 4;
                let tone = candidate.bin + 2 * usize::from(SYNC[symbol]) + 4 * coded;
                let peak = self.spectrum.level(row, tone);
                let power = |bin| libm::powf(10.0, 0.05 * self.spectrum.level(row, bin) as f32);
                let noise: f32 = bins().map(power).sum();
                if peak != 0 || noise > count {
                    on += libm::powf(10.0, 0.05 * peak as f32);
                    off += noise / count;
                }
            }
        }

        if off == 0.0 {
            return None;
        }
        let ratio = (on / off - 1.0) * (RATE / SYMBOL_SAMPLES as f32 / 2500.0);
        let db = 10.0 * libm::log10f(ratio.max(1e-5));
        Some(libm::roundf(db).min(49.0) as i8)
    }
}

#[derive(Clone, Copy, Default)]
struct Path {
    bits: u64,
    register: u32,
    score: i32,
}

fn recover_payload(metrics: &[i32; SYMBOLS]) -> Option<u64> {
    const BEAM: usize = 64;
    let mut paths = [Path::default(); BEAM * 2];
    let mut count = 1;
    for (bit, metric) in metrics.chunks_exact(2).enumerate() {
        let choices = if bit < 50 { 2 } else { 1 };
        for j in (0..count).rev() {
            let p = paths[j];
            for value in 0..choices {
                let register = (p.register << 1) | value as u32;
                let score = POLY
                    .iter()
                    .zip(metric)
                    .map(|(mask, value)| {
                        if (mask & register).count_ones() & 1 == 0 {
                            -*value
                        } else {
                            *value
                        }
                    })
                    .sum::<i32>();
                paths[j * choices + value] = Path {
                    bits: if bit < 50 {
                        (p.bits << 1) | value as u64
                    } else {
                        p.bits
                    },
                    register,
                    score: p.score + score,
                };
            }
        }
        let expanded = count * choices;
        if expanded > BEAM {
            paths[..expanded].select_nth_unstable_by_key(BEAM, |p| core::cmp::Reverse(p.score));
        }
        count = expanded.min(BEAM);
    }
    let best = paths[..count].iter().max_by_key(|p| p.score)?;
    let ideal: i32 = metrics.iter().map(|metric| metric.abs()).sum();
    // WSPR has no CRC. Require the best terminated path to explain the tone
    // contrasts and to stand above the runner-up before reporting a spot.
    let second = paths[..count]
        .iter()
        .filter(|p| p.bits != best.bits)
        .map(|p| p.score)
        .max()?;
    (ideal > 0 && best.score * 4 > ideal * 3 && best.score - second >= 12).then_some(best.bits)
}

const ALPHABET: &[u8; 37] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ ";

pub(crate) fn call_chars(mut value: u32) -> Option<[u8; 6]> {
    if value >= 37 * 36 * 10 * 27 * 27 * 27 {
        return None;
    }
    let mut call = [b' '; 6];
    for field in (0..6).rev() {
        let (radix, offset) = [(37, 0), (36, 0), (10, 0), (27, 10), (27, 10), (27, 10)][field];
        call[field] = ALPHABET[(value % radix + offset) as usize];
        value /= radix;
    }
    Some(call)
}

fn unpack(payload: u64) -> Option<heapless::String<43>> {
    fn power(dbm: u32) -> bool {
        dbm <= 60 && matches!(dbm % 10, 0 | 3 | 7)
    }

    let raw = (payload & ((1 << 22) - 1)) as u32;
    let kind = (raw % 128) as i32 - 64;
    let location = raw / 128;
    let call = call_chars((payload >> 22) as u32)?;
    let call_text = core::str::from_utf8(&call).ok()?.trim();
    let mut out = heapless::String::new();
    if kind < 0 {
        let dbm = (-kind - 1) as u32;
        let [a, b, c, d, e, f] = call;
        if !power(dbm)
            || !(b'A'..=b'R').contains(&f)
            || !(b'A'..=b'R').contains(&a)
            || !b.is_ascii_digit()
            || !c.is_ascii_digit()
            || !(e == b' ' || (b'A'..=b'X').contains(&e) && (b'A'..=b'X').contains(&d))
        {
            return None;
        }
        let grid = [f, a, b, c, d, e];
        write!(
            out,
            "<{:04X}> {} {}DBM",
            location,
            core::str::from_utf8(&grid).ok()?.trim_end(),
            dbm
        )
        .ok()?;
    } else if call_text.len() >= 3 && !call_text.contains(' ') {
        let dbm = kind as u32;
        if power(dbm) {
            if location >= 32400 {
                return None;
            }
            let lon = 179 - location / 180;
            let lat = location % 180;
            write!(
                out,
                "{} {}{}{}{} {}DBM",
                call_text,
                char::from(b'A' + (lon / 10) as u8),
                char::from(b'A' + (lat / 10) as u8),
                lon % 10,
                lat % 10,
                dbm
            )
            .ok()?;
        } else {
            let delta = dbm % 10
                - if dbm % 10 > 7 {
                    7
                } else if dbm % 10 > 3 {
                    3
                } else {
                    0
                };
            let dbm = dbm - delta;
            if !power(dbm) || delta == 0 || delta > 2 {
                return None;
            }
            let prefix = location + 32768 * (delta - 1);
            if prefix < 37 * 37 * 37 {
                let code = [
                    ALPHABET[(prefix / (37 * 37)) as usize],
                    ALPHABET[(prefix / 37 % 37) as usize],
                    ALPHABET[(prefix % 37) as usize],
                ];
                let code = core::str::from_utf8(&code).ok()?.trim();
                if code.is_empty() || code.contains(' ') {
                    return None;
                }
                write!(out, "{}/{} {}DBM", code, call_text, dbm).ok()?;
            } else if let Some(suffix) = prefix.checked_sub(60000) {
                if suffix < 36 {
                    write!(
                        out,
                        "{}/{} {}DBM",
                        call_text,
                        char::from(ALPHABET[suffix as usize]),
                        dbm
                    )
                    .ok()?;
                } else if (36..=125).contains(&suffix) {
                    write!(out, "{}/{} {}DBM", call_text, suffix - 26, dbm).ok()?;
                } else {
                    return None;
                }
            } else {
                return None;
            }
        }
    } else {
        return None;
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    // Independently generated by WSJT-X wsprsim for K1ABC FN42 33.
    const REFERENCE: [u8; SYMBOLS] = [
        3, 3, 0, 2, 2, 2, 0, 0, 1, 0, 2, 0, 1, 1, 1, 0, 2, 2, 1, 2, 0, 1, 2, 1, 1, 1, 3, 0, 2, 2,
        2, 2, 0, 0, 3, 2, 0, 1, 2, 3, 2, 0, 0, 0, 2, 0, 3, 0, 1, 1, 0, 2, 3, 1, 2, 3, 0, 2, 2, 3,
        3, 2, 1, 2, 2, 2, 0, 3, 3, 0, 3, 2, 3, 2, 1, 0, 1, 0, 2, 3, 2, 0, 3, 2, 1, 3, 2, 0, 0, 1,
        3, 0, 3, 2, 3, 2, 2, 0, 3, 0, 2, 2, 2, 0, 1, 0, 2, 3, 0, 2, 1, 3, 1, 2, 3, 3, 0, 2, 3, 1,
        2, 1, 2, 2, 2, 3, 3, 3, 2, 0, 0, 0, 0, 1, 0, 3, 2, 0, 1, 3, 2, 2, 2, 0, 2, 0, 2, 3, 3, 2,
        3, 2, 3, 3, 2, 2, 0, 1, 1, 2, 2, 2,
    ];

    #[test]
    fn streaming_reference_slot_and_noise_only() {
        let mut memory = std::vec![MaybeUninit::uninit(); Decoder::WORKSPACE_WORDS];
        assert!(Decoder::new(&mut memory[..1]).is_none());
        let mut decoder = Decoder::new(&mut memory).unwrap();
        for (amplitude, missing) in [(900.0, 0), (900.0, 31_019), (0.0, 0)] {
            assert!(!decoder.start_after_silence(((SYMBOL_SAMPLES + (ROWS - 1) * HOP) * 32) as u32));
            assert!(decoder.start_after_silence(missing));
            let mut phase = 0.0f64;
            let mut rng = 1u32;
            for i in 0..120 * 12_000 {
                let symbol = (i - 22_710) / 8192;
                let tone = if i >= 22_710 && (0..SYMBOLS as i32).contains(&symbol) {
                    let hz = 1474.78 + f64::from(REFERENCE[symbol as usize]) * 375.0 / 256.0;
                    phase =
                        (phase + core::f64::consts::TAU * hz / 12_000.0) % core::f64::consts::TAU;
                    libm::sin(phase) * amplitude
                } else {
                    0.0
                };
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                let noise = f64::from((rng >> 16) as i32 - 32768) * 0.2;
                if i >= missing as i32 && decoder.push((tone + noise) as i16) {
                    break;
                }
            }
            let messages = decoder.decode(|| true);
            if amplitude == 0.0 {
                assert!(messages.is_empty());
            } else {
                assert!(
                    messages.iter().any(|m| {
                        m.text == "K1ABC FN42 33DBM" && m.audio_hz.abs_diff(1477) <= 1
                            && m.start_ms.unwrap().abs_diff(1893) <= 171
                            && m.snr_db.is_some_and(|snr| (-17..=-7).contains(&snr))
                    }),
                    "{messages:?}"
                );
            }
        }
    }
}
