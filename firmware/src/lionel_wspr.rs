//! WSPR-2 receive, using the published WSJT-X WSPR protocol (Appendix B).
use core::{fmt::Write, mem::MaybeUninit};

use crate::lionel_ft8::Message;

const SYMBOLS: usize = 162;
pub(crate) const FFT: usize = 512;
const SYMBOL_SAMPLES: usize = FFT / 2;
const HOP: usize = SYMBOL_SAMPLES / 4;
// FST4W stores blocks of narrowband complex samples instead of FFT magnitudes.
const BLOCK_BYTES: usize = HOP * 2 + size_of::<f32>();
pub(crate) const fn iq_bytes(rows: usize) -> usize {
    (rows + SYMBOL_SAMPLES / HOP - 1) * BLOCK_BYTES
}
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
pub(crate) struct Iq {
    pub(crate) i: f32,
    pub(crate) q: f32,
}

impl Iq {
    pub(crate) fn angle(angle: f32) -> Self {
        Self {
            i: libm::cosf(angle),
            q: libm::sinf(angle),
        }
    }

    pub(crate) fn mul(self, rhs: Self) -> Self {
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
                    || (CELLS == iq_bytes(ROWS) && POWER_GROUPS == BINS.div_ceil(8))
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
        self.workspace.filter[pos] = if POWER_GROUPS == 0 {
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
        if self.decimated % HOP == 0 {
            if POWER_GROUPS != 0 {
                self.store_iq();
            }
            if self.decimated >= SYMBOL_SAMPLES {
                if POWER_GROUPS == 0 {
                    self.record_spectrum();
                }
                self.rows += 1;
            }
        }
        self.rows == ROWS
    }

    // One scale per block preserves phase and keeps both FST4W windows in
    // the same SRAM allocation as the WSPR decoder, even during fading.
    fn store_iq(&mut self) {
        let start = self.decimated - HOP;
        let samples = &self.workspace.symbol[start % SYMBOL_SAMPLES..][..HOP];
        let peak = samples
            .iter()
            .fold(0.0f32, |p, z| p.max(z.i.abs()).max(z.q.abs()));
        let gain = 127.0 / peak.max(1e-12);
        let block = &mut self.workspace.spectrum[start / HOP * BLOCK_BYTES..][..BLOCK_BYTES];
        block[..4].copy_from_slice(&(1.0 / gain).to_le_bytes());
        for (pair, z) in block[4..].chunks_exact_mut(2).zip(samples) {
            pair[0] = libm::roundf(z.i * gain) as i8 as u8;
            pair[1] = libm::roundf(z.q * gain) as i8 as u8;
        }
    }

    fn unpack_iq(data: &[u8]) -> impl Iterator<Item = Iq> + '_ {
        data.chunks_exact(BLOCK_BYTES).flat_map(|block| {
            let gain = f32::from_le_bytes(block[..4].try_into().unwrap());
            block[4..].chunks_exact(2).map(move |pair| Iq {
                i: f32::from(pair[0] as i8) * gain,
                q: f32::from(pair[1] as i8) * gain,
            })
        })
    }

    pub(crate) fn samples(&self) -> impl Iterator<Item = Iq> + '_ {
        Self::unpack_iq(&self.workspace.spectrum)
    }

    fn transform(&mut self, head: usize) {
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
    }

    fn powers(data: &[Iq; FFT]) -> impl Fn(usize) -> f32 + '_ {
        // A strong station can mask weaker ones through rectangular
        // window sidelobes. Fade in a Hann taper as the dominant FFT
        // bin grows from 1/4 to 5/12 of total power. Two bins here
        // correspond to one unpadded bin.

        let power = |z: Iq| z.i * z.i + z.q * z.q;
        let mut peak = 0.0f32;
        let mut sum = 0.0;
        for &z in data {
            let v = power(z);
            sum += v;
            peak = peak.max(v);
        }
        // FST4W starts tapering earlier to protect weak sync bursts.
        let (threshold, slope) = if POWER_GROUPS == 0 {
            (0.25, 6.0)
        } else {
            (0.18, 5.0)
        };
        let taper = ((peak / sum.max(1e-12) - threshold) * slope).clamp(0.0, 1.0) * 0.5;
        move |bin: usize| {
            let k = (FFT + bin - BINS / 2) % FFT;
            let mut z = data[k];
            if taper > 0.0 {
                let a = data[(k + FFT - 2) % FFT];
                let b = data[(k + 2) % FFT];
                z.i -= taper * (a.i + b.i);
                z.q -= taper * (a.q + b.q);
            }
            power(z)
        }
    }

    fn record_spectrum(&mut self) {
        self.transform(self.decimated % SYMBOL_SAMPLES);
        let powers = Self::powers(&self.workspace.transform);
        let row = &mut self.workspace.spectrum[self.rows * BINS..][..BINS];
        for (bin, cell) in row.iter_mut().enumerate() {
            *cell = (160.0 + 20.0 * libm::log10f(powers(bin).max(1e-12))).clamp(0.0, 255.0) as u8;
        }
    }

    pub(crate) fn level(&self, row: usize, bin: usize) -> i32 {
        debug_assert!(row < self.rows && bin < BINS);
        debug_assert_eq!(CELLS, ROWS * BINS);
        i32::from(self.workspace.spectrum[row * BINS + bin])
    }

    // Only the five sync bursts need a spectrum. Bound each bin's
    // contribution so a short carrier cannot dominate all 40 sync symbols.
    pub(crate) fn sync_levels(&mut self, row: usize) -> [i16; BINS] {
        let start = row * BLOCK_BYTES;
        let samples = Self::unpack_iq(&self.workspace.spectrum[start..]);
        for (z, v) in self.workspace.symbol.iter_mut().zip(samples) {
            *z = v;
        }
        self.transform(0);
        let powers = Self::powers(&self.workspace.transform);
        let mut amplitudes = [0.0; BINS];
        let mut sum = 0.0;
        for (bin, amplitude) in amplitudes.iter_mut().enumerate() {
            let power = powers(bin);
            self.workspace.power_by_group[bin / 8] += power;
            *amplitude = libm::sqrtf(power);
            sum += *amplitude;
        }
        // Local normalization prevents a single strong WSPR station
        // from filling every candidate position in a quiet window.
        let floor = 0.1 * sum / BINS as f32 + 1e-12;
        let mut local: f32 = amplitudes[..16].iter().sum();
        core::array::from_fn(|bin| {
            if bin > 16 {
                local -= amplitudes[bin - 17];
            }
            if bin + 16 < BINS {
                local += amplitudes[bin + 16];
            }
            let count = (bin + 17).min(BINS) - bin.saturating_sub(16);
            (48.0 * amplitudes[bin] / (floor + local / count as f32)).clamp(0.0, 255.0) as i16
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
        let rows = decimated
            .checked_sub(SYMBOL_SAMPLES)
            .map_or(0, |n| n / HOP + 1);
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

    // Cache one sync contrast per time step. Neighboring starts reuse
    // nearly all the same rows, especially costly from external memory.
    fn contrasts(&self, bin: usize) -> [i16; ROWS] {
        core::array::from_fn(|r| {
            let at = |i| self.spectrum.level(r, bin + i);
            (at(0).max(at(4)) - at(2).max(at(6))) as i16
        })
    }

    fn sync_score(contrast: &[i16; ROWS], row: usize) -> i32 {
        SYNC.iter()
            .enumerate()
            .map(|(i, &sync)| {
                let x = i32::from(contrast[row + 4 * i]);
                if sync == 0 { x } else { -x }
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
            let contrast = self.contrasts(bin);
            *candidate = (0..=last_row)
                .map(|row| Candidate {
                    bin,
                    row,
                    sync: Self::sync_score(&contrast, row),
                })
                .max_by_key(|candidate| candidate.sync)
                .unwrap();
        }
        candidates.sort_unstable_by_key(|c| core::cmp::Reverse(c.sync));

        // Bound the end-of-slot burst and service incoming audio between
        // trials. One row is 171 ms and half a bin is 0.366 Hz.
        let mut trials = 0;
        const MIN_SYNC: i32 = 400;
        const MAX_TRIALS: usize = 64;
        for i in 0..candidates.len() {
            let c = candidates[i];
            if trials == MAX_TRIALS || !active() || c.sync < MIN_SYNC {
                break;
            }
            if candidates[..i]
                .iter()
                .any(|other| other.bin.abs_diff(c.bin) <= 1)
            {
                continue;
            }
            let contrast = self.contrasts(c.bin);
            let mut runner_up = 0.0f32;
            let mut best: Option<(Message, f32)> = None;
            'timing: for dr in [0, 1, -1] {
                let Some(row) = c.row.checked_add_signed(dr) else {
                    continue;
                };
                if row > last_row || Self::sync_score(&contrast, row) < MIN_SYNC {
                    continue;
                }
                let c = Candidate { row, ..c };
                for shift in [0, -1, 1] {
                    if trials == MAX_TRIALS {
                        break 'timing;
                    }
                    if !active() {
                        return messages;
                    }
                    if c.bin
                        .checked_add_signed(shift)
                        .is_none_or(|b| b + 6 >= BINS)
                    {
                        continue;
                    }
                    trials += 1;
                    if let Some((message, evidence)) = self.decode_candidate(c, shift) {
                        if let Some((previous, score)) = &best {
                            if previous.text != message.text {
                                runner_up = runner_up.max(score.min(evidence));
                            }
                            if evidence <= *score {
                                continue;
                            }
                        }
                        best = Some((message, evidence));
                        // A weak first match can be a different valid codeword.
                        // Compare nearby alignments unless the signal is clear.
                        if evidence >= 150.0 {
                            break 'timing;
                        }
                    }
                }
            }
            if let Some((message, evidence)) = best {
                // Inconsistent valid payloads at the same peak are common
                // near the noise floor. Discard ambiguous decodes.
                if evidence < 84.0 || evidence - runner_up < 20.0 {
                    continue;
                }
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

    fn decode_candidate(&self, candidate: Candidate, shift: isize) -> Option<(Message, f32)> {
        let mut tones = [[0.0; 4]; SYMBOLS];
        for (symbol, row) in tones.iter_mut().enumerate() {
            for (tone, power) in row.iter_mut().enumerate() {
                let bin = candidate.bin + 2 * tone;
                let at = |b| AMPLITUDE[self.spectrum.level(candidate.row + 4 * symbol, b) as usize];
                *power = if shift == 0 {
                    at(bin)
                } else {
                    0.5 * (at(bin) + at(bin.checked_add_signed(shift)?))
                };
            }
        }
        let (payload, evidence) = recover(&tones)?;
        let text = unpack(payload)?;
        let audio_hz = 1500.0
            + (candidate.bin as f32 + shift as f32 * 0.5 - (BINS / 2) as f32 + 3.0) * RATE
                / FFT as f32;
        Some((
            Message {
                audio_hz: (audio_hz + 0.5) as u16,
                start_ms: Some(row_start_ms(candidate.row)),
                snr_db: self.estimate_snr(candidate, payload),
                text,
            },
            evidence,
        ))
    }

    fn estimate_snr(&self, candidate: Candidate, payload: u64) -> Option<i8> {
        // Re-encode the decoded payload to recover the transmitted tone per
        // symbol. Use the other data tone as a noise bound if a
        // neighboring station contaminates the off-channel reference.
        let mut on = 0.0;
        let mut alternate = 0.0;
        let mut off = 0.0;
        let neighbors = [
            candidate.bin.checked_sub(10),
            candidate.bin.checked_sub(6),
            Some(candidate.bin + 12),
            Some(candidate.bin + 16),
        ];
        let bins = || neighbors.into_iter().flatten().filter(|&bin| bin < BINS);
        for (&symbol, &col) in AIR_ORDER.iter().zip(&GENERATOR) {
            let coded = (col & payload).count_ones() as usize & 1;
            let row = candidate.row + symbol * 4;
            let tone = candidate.bin + 2 * usize::from(SYNC[symbol]) + 4 * coded;
            let power = |bin| {
                let v = AMPLITUDE[self.spectrum.level(row, bin) as usize];
                v * v
            };
            on += power(tone);
            off += bins().map(power).sum::<f32>();
            alternate += power(candidate.bin + 2 * usize::from(SYNC[symbol]) + 4 * (1 - coded));
        }
        let off = (off / bins().count() as f32).min(alternate);
        if off == 0.0 {
            return None;
        }
        let ratio = (on / off - 1.0) * (RATE / SYMBOL_SAMPLES as f32 / 2500.0);
        let db = 10.0 * libm::log10f(ratio.max(1e-5));
        Some(libm::roundf(db).min(49.0) as i8)
    }
}

// The stored spectrum uses half-dB steps. Undo the logarithm before
// comparing tones: an arbitrarily deep null is not strong evidence.
const AMPLITUDE: [f32; 256] = {
    let mut a = [1.0; 256];
    let mut i = 1;
    while i < 256 {
        a[i] = a[i - 1] * 1.0592537;
        i += 1;
    }
    a
};

const AIR_ORDER: [usize; SYMBOLS] = {
    let mut order = [0; SYMBOLS];
    let mut n = 0;
    let mut i = 0u8;
    while n < SYMBOLS {
        let j = i.reverse_bits() as usize;
        if j < SYMBOLS {
            order[n] = j;
            n += 1;
        }
        i = i.wrapping_add(1);
    }
    order
};

// Each coded bit is the parity of a subset of the 50 message bits.
// The last 31 shifts feed zeros into the encoder.
const GENERATOR: [u64; SYMBOLS] = {
    let mut cols = [0; SYMBOLS];
    let mut i = 0;
    while i < SYMBOLS {
        let p = POLY[i % 2] as u64;
        cols[i] = if i < 100 {
            (p << (49 - i / 2)) & ((1 << 50) - 1)
        } else {
            p >> (i / 2 - 49)
        };
        i += 1;
    }
    cols
};

// Ordered statistics decoding. Choose a reliable, independent set of
// received bits and solve for the payload and the effect of each flip.
#[inline(never)]
fn ordered(diffs: &[f32; SYMBOLS], scale: f32, budget: u32) -> Option<u64> {
    let mut order: [usize; SYMBOLS] = core::array::from_fn(|i| i);
    order.sort_unstable_by_key(|&i| core::cmp::Reverse(diffs[i].abs().to_bits()));
    let mut basis = [0u64; 50];
    let mut inverse = [0u64; 50];
    let mut selected = 0u64;
    let mut n = 0;
    for &i in &order {
        let mut v = GENERATOR[i];
        let mut flips = 1u64 << n;
        while v != 0 {
            let j = v.trailing_zeros() as usize;
            if basis[j] == 0 {
                basis[j] = v;
                inverse[j] = flips;
                if diffs[i] > 0.0 {
                    selected |= 1u64 << n;
                }
                n += 1;
                break;
            }
            v ^= basis[j];
            flips ^= inverse[j];
        }
        if n == 50 {
            break;
        }
    }
    // Back substitution yields a bit mask of the decisions influencing
    // each payload bit. Transpose these masks to toggle one decision.
    let mut delta = [0u64; 50];
    let mut base = 0;
    for j in (0..50).rev() {
        let mut v = basis[j] & (basis[j] - 1);
        while v != 0 {
            inverse[j] ^= inverse[v.trailing_zeros() as usize];
            v &= v - 1;
        }
        base |= (u64::from((inverse[j] & selected).count_ones() & 1)) << j;
        let mut v = inverse[j];
        while v != 0 {
            delta[v.trailing_zeros() as usize] |= 1u64 << j;
            v &= v - 1;
        }
    }

    // Score XOR masks in groups of eight. Strongest bits come first, so
    // uncompetitive hypotheses can usually be rejected after a few bytes.
    const N: usize = SYMBOLS.div_ceil(8);
    let mut cost = [[0u16; 256]; N];
    let mut residual = [0u8; N];
    let mut masks = [[0u8; N]; 50];
    for (k, &i) in order.iter().enumerate() {
        let b = k / 8;
        let bit = 1 << (k % 8);
        let weight = (diffs[i].abs() * scale * 64.0 + 0.5) as u16;
        for v in 0..bit {
            cost[b][v + bit] = cost[b][v] + weight;
        }
        let col = GENERATOR[i];
        residual[b] |=
            ((((col & base).count_ones() & 1) != 0) != (diffs[i] > 0.0)) as u8 * bit as u8;
        for (m, &d) in masks.iter_mut().zip(&delta) {
            m[b] |= ((col & d).count_ones() & 1) as u8 * bit as u8;
        }
    }
    let mut best = budget;
    let mut payload = base;
    let mut score = |a: &[u8; N], b: &[u8; N], value: u64| {
        let mut sum = 0u32;
        for k in 0..N {
            sum += u32::from(cost[k][(a[k] ^ b[k]) as usize]);
            if sum >= best {
                return;
            }
        }
        best = sum;
        payload = value;
    };
    // Try up to three flips. With enough evidence for a deeper
    // search, also try four among the 34 least certain basis bits.
    score(&residual, &[0; N], base);
    for a in 0..50 {
        score(&residual, &masks[a], base ^ delta[a]);
        let one = core::array::from_fn(|k| residual[k] ^ masks[a][k]);
        for b in 0..a {
            score(&one, &masks[b], base ^ delta[a] ^ delta[b]);
            let two = core::array::from_fn(|k| one[k] ^ masks[b][k]);
            for c in 0..b {
                score(&two, &masks[c], base ^ delta[a] ^ delta[b] ^ delta[c]);
                // Skip the expensive fourth order when the best possible
                // tone match has less than ~37 bits of headroom.
                if c > 16 && budget > 900 {
                    let three = core::array::from_fn(|k| two[k] ^ masks[c][k]);
                    for d in 16..c {
                        score(
                            &three,
                            &masks[d],
                            base ^ delta[a] ^ delta[b] ^ delta[c] ^ delta[d],
                        );
                    }
                }
            }
        }
    }
    (best < budget).then_some(payload)
}

fn recover(tones: &[[f32; 4]; SYMBOLS]) -> Option<(u64, f32)> {
    let mut diffs = [0.0; SYMBOLS];
    let mut energy = 0.0;
    for (i, &symbol) in AIR_ORDER.iter().enumerate() {
        let sync = usize::from(SYNC[symbol]);
        let diff = tones[symbol][sync + 2] - tones[symbol][sync];
        energy += diff * diff;
        diffs[i] = diff;
    }
    if energy == 0.0 {
        return None;
    }
    let scale = libm::sqrtf(SYMBOLS as f32 / energy);
    // WSPR has no CRC. Compare the preferred sync-compatible tone
    // with all four tones, including the pair excluded by the sync bit.
    // The softmax score here is an upper bound in bits. Each departure
    // from a hard decision costs 2 * |diff| * scale / ln(2) bits.
    const MIN_EVIDENCE: f32 = 80.0;
    let mut evidence = 0.0;
    for (t, &sync) in tones.iter().zip(&SYNC) {
        let j = usize::from(sync);
        let peak = t[j].max(t[j + 2]);
        let mut sum = 0.0;
        for &v in t {
            sum += libm::expf((v - peak) * (2.0 * scale));
        }
        evidence += 2.0 - libm::log2f(sum);
    }
    if evidence < MIN_EVIDENCE {
        return None;
    }
    // Allow half a quantization step per symbol, then check exactly.
    let cost_per_bit = 32.0 * core::f32::consts::LN_2;
    let budget = ((evidence - MIN_EVIDENCE) * cost_per_bit) as u32 + SYMBOLS as u32 / 2 + 1;
    let payload = ordered(&diffs, scale, budget)?;

    // A strong station displaced by two tones can mimic sync. Require
    // both data values to be supported independently, even during fading.
    let mut sums = [0.0; 2];
    let mut weights = [0.0; 2];
    for (&col, &diff) in GENERATOR.iter().zip(&diffs) {
        let bit = (col & payload).count_ones() as usize & 1;
        let support = if bit == 0 { -diff } else { diff };
        sums[bit] += support;
        weights[bit] += diff.abs();
        evidence += support.min(0.0) * (2.0 * scale * core::f32::consts::LOG2_E);
    }
    (evidence >= MIN_EVIDENCE && (0..2).all(|i| sums[i] > 0.43 * weights[i]))
        .then_some((payload, evidence))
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
    fn correct_three_unreliable_decisions_and_reject_one_sided_sync() {
        let mut tones = [[1.0; 4]; SYMBOLS];
        for (t, &symbol) in tones.iter_mut().zip(&REFERENCE) {
            t[symbol as usize] = 4.0;
        }
        // Three independent hard decisions are all wrong, and also
        // stronger than every other observation.
        for bit in [0, 2, 4] {
            let i = AIR_ORDER[bit];
            tones[i][REFERENCE[i] as usize ^ 2] = 8.0;
        }
        let (payload, _) = recover(&tones).unwrap();
        assert_eq!(unpack(payload).unwrap(), "K1ABC FN42 33DBM");
        assert!(recover(&[[1.0; 4]; SYMBOLS]).is_none());
        for (t, &sync) in tones.iter_mut().zip(&SYNC) {
            *t = [1.0; 4];
            t[sync as usize] = 4.0;
        }
        assert!(recover(&tones).is_none());
    }

    #[test]
    fn streaming_reference_slot_and_noise_only() {
        let mut memory = std::vec![MaybeUninit::uninit(); Decoder::WORKSPACE_WORDS];
        assert!(Decoder::new(&mut memory[..1]).is_none());
        let mut decoder = Decoder::new(&mut memory).unwrap();
        for (amplitude, missing) in [(900.0, 0), (900.0, 31_019), (145.0, 0), (0.0, 0)] {
            assert!(
                !decoder.start_after_silence(((SYMBOL_SAMPLES + (ROWS - 1) * HOP) * 32) as u32)
            );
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
            assert!(decoder.decode(|| false).is_empty());
            let messages = decoder.decode(|| true);
            assert_eq!(messages.len(), usize::from(amplitude > 0.0), "{messages:?}");
            if amplitude != 0.0 {
                assert!(
                    messages.iter().any(|m| {
                        m.text == "K1ABC FN42 33DBM"
                            && m.audio_hz.abs_diff(1477) <= 1
                            && m.start_ms.unwrap().abs_diff(1893) <= 171
                            && m.snr_db.is_some_and(|snr| {
                                if amplitude < 200.0 {
                                    snr < -20
                                } else {
                                    (-17..=-7).contains(&snr)
                                }
                            })
                    }),
                    "{messages:?}"
                );
            }
        }
    }
}
