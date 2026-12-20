//! FST4W-120 receiver. A 12 kHz stream feeds 500 Hz and 1,500 Hz search windows.
//! Block-scaled 375 Hz I/Q preserves phase until the last sync burst.
//! Both windows share one incremental search and require no PSRAM.

use core::{f32::consts::TAU, fmt::Write, mem::MaybeUninit};

use crate::{
    lionel_ft8::Message,
    lionel_wspr::{FFT, Iq, RATE, Spectrogram, iq_bytes},
};

#[path = "third_party/wsjtx/fst4w_checks.rs"]
mod parity;
use parity::CHECKS;

const BINS: usize = 277;
const ROWS: usize = 680;
const FRAME_SYMBOLS: usize = 160;
const SYNC: [[usize; 8]; 2] = [[0, 1, 3, 2, 1, 0, 2, 3], [2, 3, 1, 0, 3, 2, 0, 1]];
const CODE_BITS: usize = 240;
const PAYLOAD_BITS: usize = 50;

type Spectrum<'a, const PERIOD: usize> =
    Spectrogram<'a, ROWS, BINS, { iq_bytes(ROWS) }, PERIOD, { BINS.div_ceil(8) }>;

struct Window<'a, const PERIOD: usize> {
    spectrum: Spectrum<'a, PERIOD>,
}

pub struct Decoder<'a> {
    standard: Window<'a, 8>,
    low: Window<'a, 24>,
    search: &'a mut Search,
}

#[derive(Clone, Copy, Default)]
struct Candidate {
    bin: usize,
    row: usize,
    score: i32,
}

#[derive(Default)]
struct Search {
    best: [Candidate; 24],
    cursor: usize,
    first_low: Option<usize>,
}

// A 120-second-mode symbol is 8,200 samples. Each spectrogram hop is
// 2,048 input samples. Round absolute time to avoid accumulating error.
const fn symbol_row(symbol: usize) -> usize {
    (symbol * 8200 + 1024) / 2048
}

impl<'a> Decoder<'a> {
    pub const WORKSPACE_WORDS: usize = Spectrum::<8>::WORKSPACE_WORDS
        + Spectrum::<24>::WORKSPACE_WORDS
        + size_of::<Search>().div_ceil(size_of::<u64>());

    pub fn new(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        let (standard, low) = memory.split_at_mut_checked(Spectrum::<8>::WORKSPACE_WORDS)?;
        let (low, search) = low.split_at_mut_checked(Spectrum::<24>::WORKSPACE_WORDS)?;
        let search = search.get_mut(..size_of::<Search>().div_ceil(size_of::<u64>()))?;
        const { assert!(align_of::<Search>() <= align_of::<u64>()) };
        // SAFETY: The exclusive, aligned tail holds one fully initialized search.
        let search = unsafe {
            let ptr = search.as_mut_ptr().cast::<Search>();
            ptr.write(Search::default());
            &mut *ptr
        };
        Some(Self {
            search,
            standard: Window {
                spectrum: Spectrum::new(standard)?,
            },
            low: Window {
                spectrum: Spectrum::new(low)?,
            },
        })
    }

    pub fn reset(&mut self) {
        self.standard.spectrum.reset();
        self.low.spectrum.reset();
        *self.search = Search::default();
    }

    pub fn push(&mut self, sample: i16) -> bool {
        let standard_complete = self.standard.spectrum.push(sample);
        self.low.spectrum.push(sample) && standard_complete
    }

    pub fn decode(&mut self, mut active: impl FnMut() -> bool) -> heapless::Vec<Message, 16> {
        let mut messages = heapless::Vec::new();
        *self.search = Search::default();
        while active() && !self.poll(&mut messages) {}
        messages
    }

    /// Do a bounded amount of work so core 1 can drain the live audio queue.
    pub fn poll<const N: usize>(&mut self, messages: &mut heapless::Vec<Message, N>) -> bool {
        if let Some(first_low) = self.search.first_low {
            if !self.low.search_step(self.search, messages) {
                return false;
            }
            self.reject_images(first_low, messages);
            true
        } else {
            if self.standard.search_step(self.search, messages) {
                *self.search = Search {
                    first_low: Some(messages.len()),
                    ..Search::default()
                };
            }
            false
        }
    }

    fn reject_images<const N: usize>(
        &self,
        first_low: usize,
        messages: &mut heapless::Vec<Message, N>,
    ) {
        // A very strong signal may survive the stopband and appear again an
        // integer multiple of the decimated rate away. Compare absolute powers
        // only for identical payloads at that exact image frequency.
        let mut reject = [false; N];
        for i in 0..first_low {
            for j in first_low..messages.len() {
                let high = &messages[i];
                let low = &messages[j];
                let offset = high.audio_hz.abs_diff(low.audio_hz) % RATE as u16;
                if high.text != low.text || offset.min(RATE as u16 - offset) > 2 {
                    continue;
                }
                let a = self.standard.power(high.audio_hz);
                let b = self.low.power(low.audio_hz);
                if a > 1_000.0 * b {
                    reject[j] = true;
                } else if b > 1_000.0 * a {
                    reject[i] = true;
                }
            }
        }
        for i in (0..messages.len()).rev() {
            if reject[i] {
                messages.remove(i);
            }
        }
    }
}

impl<const PERIOD: usize> Window<'_, PERIOD> {
    fn power(&self, audio_hz: u16) -> f32 {
        let offset = f32::from(audio_hz) - 12_000.0 / PERIOD as f32;
        let bin = (BINS / 2) as f32 + offset * FFT as f32 / RATE;
        self.spectrum
            .tone_power((bin + 0.5).clamp(0.0, (BINS - 7) as f32) as usize)
    }

    // All eight symbols of each sync word have the same rounding offset
    // in symbol_row(). For a given start modulo four hops, an FFT can
    // therefore contribute to as many as eight different start times.
    #[inline(never)]
    fn acquire(&mut self, search: &mut Search, residue: usize) {
        const LAST_ROW: usize = ROWS - 1 - symbol_row(FRAME_SYMBOLS - 1);
        let starts = (LAST_ROW - residue) / 4 + 1;
        let mut scores = [[0i16; BINS - 6]; LAST_ROW / 4 + 1];
        for block in 0..5 {
            for n in 0..starts + 7 {
                let row = residue + symbol_row(block * 38) + n * 4;
                let levels = self.spectrum.sync_levels(row);
                for t in n.saturating_sub(7)..starts.min(n + 1) {
                    let offset = SYNC[block % 2][n - t] * 2;
                    for (b, score) in scores[t].iter_mut().enumerate() {
                        // At most 40 * 3 * 255 = 30,600 in either direction.
                        *score += 4 * levels[b + offset]
                            - levels[b]
                            - levels[b + 2]
                            - levels[b + 4]
                            - levels[b + 6];
                    }
                }
            }
        }
        for bin in 0..BINS - 6 {
            let t = (0..starts).max_by_key(|&t| scores[t][bin]).unwrap();
            let peak = Candidate {
                bin,
                row: residue + 4 * t,
                score: i32::from(scores[t][bin]),
            };
            let pos = search
                .best
                .partition_point(|other| other.score >= peak.score);
            if pos == search.best.len() {
                continue;
            }
            let end = search
                .best
                .iter()
                .position(|other| other.bin == bin && other.score > 0)
                .unwrap_or(search.best.len() - 1);
            if pos <= end {
                search.best[pos..=end].rotate_right(1);
                search.best[pos] = peak;
            }
        }
    }

    fn search_step<const N: usize>(
        &mut self,
        search: &mut Search,
        messages: &mut heapless::Vec<Message, N>,
    ) -> bool {
        if !self.spectrum.complete() || messages.len() >= 16 || messages.is_full() {
            return true;
        }
        let step = search.cursor;
        search.cursor += 1;
        if step < 4 {
            self.acquire(search, step);
            return false;
        }
        let i = step - 4;
        let Some(&candidate) = search.best.get(i) else {
            return true;
        };
        if candidate.score == 0 {
            return true;
        }
        if search.best[..i].iter().any(|other| {
            other.bin.abs_diff(candidate.bin) <= 1 && other.row.abs_diff(candidate.row) <= 3
        }) {
            return false;
        }
        if let Some(message) = self.decode_candidate(candidate)
            && !messages.iter().any(|other| {
                other.audio_hz.abs_diff(message.audio_hz) <= 3 && other.text == message.text
            })
        {
            let _ = messages.push(message);
        }
        false
    }

    #[inline(never)]
    fn decode_candidate(&self, candidate: Candidate) -> Option<Message> {
        let mut tones = [[Iq::default(); 4]; FRAME_SYMBOLS];
        let (start, frequency) = self.demodulate(candidate, &mut tones);
        let (payload, snr) = recover(&tones)?;
        Some(Message {
            text: unpack(payload)?,
            audio_hz: (frequency + 0.5) as u16,
            // FIR and image-rejection delay minus the decimator sampling offset.
            start_ms: Some(((start as i32 * 1025 - 103) / 12) as i16),
            snr_db: Some(snr),
        })
    }

    // Release the 8-samples/symbol buffer before the LDPC step so the
    // two large stack frames never overlap on the receiver's second core.
    #[inline(never)]
    fn demodulate(&self, candidate: Candidate, tones: &mut Tones) -> (usize, f32) {
        // Mix to the midpoint of the four tones. A symbol spans 256.25
        // narrowband samples. Round absolute boundaries for 8 samples per
        // symbol so that the last sync burst is still in phase.
        let base = (candidate.bin as f32 - (BINS / 2) as f32) * RATE / FFT as f32;
        let step = Iq::angle(-TAU * (base + 1.5 * BAUD) / RATE);
        let mut phase = Iq { i: 1.0, q: 0.0 };
        let mut raw = self.spectrum.samples();
        let mut data = [Iq::default(); SAMPLES];
        // A 127-tap symmetric Blackman-windowed sinc (5.7 Hz cutoff
        // at 375 Hz) rejects strong stations that would fold into the
        // four tones when we downsample. Evaluate only retained samples.
        const FIR: [f32; 64] = [
            6.0845941e-19,
            -1.3421301e-05,
            -6.8243399e-05,
            -1.8646276e-04,
            -3.9004938e-04,
            -7.0058496e-04,
            -1.1388075e-03,
            -1.7240451e-03,
            -2.4735257e-03,
            -3.4015560e-03,
            -4.5185697e-03,
            -5.8300504e-03,
            -7.3353477e-03,
            -9.0264074e-03,
            -1.0886449e-02,
            -1.2888633e-02,
            -1.4994756e-02,
            -1.7154041e-02,
            -1.9302058e-02,
            -2.1359862e-02,
            -2.3233371e-02,
            -2.4813081e-02,
            -2.5974141e-02,
            -2.6576840e-02,
            -2.6467564e-02,
            -2.5480222e-02,
            -2.3438175e-02,
            -2.0156661e-02,
            -1.5445709e-02,
            -9.1134988e-03,
            -9.7013826e-04,
            9.1682155e-03,
            2.1474963e-02,
            3.6108487e-02,
            5.3207493e-02,
            7.2886382e-02,
            9.5230767e-02,
            1.2029325e-01,
            1.4808961e-01,
            1.7859545e-01,
            2.1174350e-01,
            2.4742162e-01,
            2.8547163e-01,
            3.2568897e-01,
            3.6782334e-01,
            4.1158026e-01,
            4.5662365e-01,
            5.0257933e-01,
            5.4903943e-01,
            5.9556773e-01,
            6.4170565e-01,
            6.8697905e-01,
            7.3090545e-01,
            7.7300168e-01,
            8.1279185e-01,
            8.4981528e-01,
            8.8363442e-01,
            9.1384247e-01,
            9.4007059e-01,
            9.6199451e-01,
            9.7934039e-01,
            9.9188985e-01,
            9.9948394e-01,
            1.0020261e+00,
        ];
        let mut ring = [Iq::default(); 128];
        let mut pos = 0;
        for (i, sample) in data.iter_mut().enumerate() {
            let end = (i * 1025 + 16) / 32 + 16 + 64;
            while pos < end {
                ring[pos % 128] = raw.next().unwrap_or_default().mul(phase);
                phase = phase.mul(step);
                pos += 1;
            }
            let mid = ring[(pos - 64) % 128];
            sample.i = mid.i * FIR[63];
            sample.q = mid.q * FIR[63];
            for j in 0..63 {
                let a = ring[(pos - 127 + j) % 128];
                let b = ring[(pos - 1 - j) % 128];
                sample.i += (a.i + b.i) * FIR[j];
                sample.q += (a.q + b.q) * FIR[j];
            }
        }
        let filters = core::array::from_fn(|k| {
            core::array::from_fn(|j| Iq::angle(-TAU * (k as f32 - 1.5) * (j as f32 + 0.5) / 8.0))
        });
        let (start, delta) = refine(&data, candidate.row * 2, &filters);
        let frame = &mut data[start..][..FRAME_SYMBOLS * 8];
        let step = Iq::angle(-TAU * delta / (8.0 * BAUD));
        let mut phase = Iq { i: 1.0, q: 0.0 };
        for sample in frame.iter_mut() {
            *sample = sample.mul(phase);
            phase = phase.mul(step);
        }
        for (i, symbol) in tones.iter_mut().enumerate() {
            *symbol = core::array::from_fn(|k| correlate(frame, i, &filters[k]));
        }
        (start, 12_000.0 / PERIOD as f32 + base + delta)
    }
}

const BAUD: f32 = 12_000.0 / 8200.0;
const SAMPLES: usize = (ROWS + 3) * 2048 / 1025;
type Tones = [[Iq; 4]; FRAME_SYMBOLS];

fn energy(z: Iq) -> f32 {
    z.i * z.i + z.q * z.q
}

fn correlate(frame: &[Iq], sym: usize, filter: &[Iq; 8]) -> Iq {
    let mut total = Iq::default();
    for (&sample, &tap) in frame[sym * 8..].iter().zip(filter) {
        let v = sample.mul(tap);
        total.i += v.i;
        total.q += v.q;
    }
    // With the mixer at tone 1.5, every tone advances half a cycle
    // modulo one cycle per symbol. Undo that common phase reversal.
    if sym % 2 != 0 {
        total.i = -total.i;
        total.q = -total.q;
    }
    total
}

#[inline(never)]
fn refine(data: &[Iq; SAMPLES], center: usize, filters: &[[Iq; 8]; 4]) -> (usize, f32) {
    // Coherently combine each sync word. Separate magnitudes allow the
    // phase and signal strength to vary between widely separated bursts.
    let mut best = (0.0, center, 0.0);
    for start in center.saturating_sub(3)..=(center + 3).min(SAMPLES - FRAME_SYMBOLS * 8) {
        let mut sync = [[Iq::default(); 8]; 5];
        for (b, word) in sync.iter_mut().enumerate() {
            for (j, z) in word.iter_mut().enumerate() {
                *z = correlate(&data[start..], 38 * b + j, &filters[SYNC[b % 2][j]]);
            }
        }
        for k in -12..=12 {
            let step = Iq::angle(-TAU * k as f32 / 32.0);
            let mut score = 0.0;
            for word in &sync {
                let mut z = Iq::default();
                for &v in word {
                    z = z.mul(step);
                    z.i += v.i;
                    z.q += v.q;
                }
                score += libm::sqrtf(energy(z));
            }
            if score > best.0 {
                best = (score, start, -k as f32 * BAUD / 32.0);
            }
        }
    }
    (best.1, best.2)
}

fn data_symbol(n: usize) -> usize {
    n + 8 * (n / 30 + 1)
}

#[inline(never)]
fn recover(tones: &Tones) -> Option<(u64, i8)> {
    let mut signal = 0.0;
    let mut noise = 0.0;
    let mut hits = 0;
    for block in 0..5 {
        for (j, &k) in SYNC[block % 2].iter().enumerate() {
            let p = tones[block * 38 + j].map(energy);
            signal += p[k];
            noise += p.iter().sum::<f32>() - p[k];
            hits += usize::from(p.iter().all(|&x| x <= p[k]));
        }
    }
    if hits < 14 || signal <= 0.0 {
        return None;
    }
    // Average off-tone energy per sync symbol is the noise in one
    // matched-filter bin. Express the estimate in a 2500 Hz bandwidth.
    let ratio = (3.0 * signal / noise.max(1e-20) - 1.0).max(0.01);
    let snr = libm::roundf(10.0 * libm::log10f(ratio * BAUD / 2500.0)) as i8;
    let scale = 48.0 / libm::sqrtf((signal + noise) / 160.0);
    let mut metrics = [0i16; CODE_BITS];
    for (n, pair) in metrics.chunks_exact_mut(2).enumerate() {
        let [a, b, c, d] = tones[data_symbol(n)].map(|z| libm::sqrtf(energy(z)));
        pair[0] = ((a.max(b) - c.max(d)) * scale) as i16;
        pair[1] = ((a.max(d) - b.max(c)) * scale) as i16;
    }
    if let Some(v) = decode_bits(metrics) {
        return Some((v, snr));
    }
    // Every possible tone advances the same phase at the next symbol
    // boundary. Treat the sum of the four matched outputs as a noisy
    // pilot on data symbols and give known sync tones four times the
    // weight. Use a fine grid since 0.01 Hz is a full turn in this slot.
    let mut best = 0.0;
    let mut reference = Iq::default();
    let mut step = Iq::default();
    let mut pilots = [Iq::default(); FRAME_SYMBOLS];
    for (i, pilot) in pilots.iter_mut().enumerate() {
        if i % 38 < 8 {
            let z = tones[i][SYNC[i / 38 % 2][i % 38]];
            *pilot = Iq {
                i: z.i * 4.0,
                q: z.q * 4.0,
            };
        } else {
            for z in tones[i] {
                pilot.i += z.i;
                pilot.q += z.q;
            }
        }
    }
    // 1/8 cycle spacing across 160 symbols. The fine search covers
    // approximately +/- 0.064 Hz after the eight-symbol acquisition.
    for k in -56..=56 {
        let turn = Iq::angle(TAU * k as f32 / (FRAME_SYMBOLS as f32 * 8.0));
        let mut phase = Iq { i: 1.0, q: 0.0 };
        let mut total = Iq::default();
        for pilot in &pilots {
            let v = pilot.mul(phase);
            total.i += v.i;
            total.q += v.q;
            phase = phase.mul(turn);
        }
        let score = energy(total);
        if score > best {
            best = score;
            step = turn;
            reference = total;
        }
    }
    // Only spend a soft LDPC pass on a distinct coherent peak.
    if best > 12.0 * pilots.iter().map(|z| energy(*z)).sum::<f32>() {
        let gain = 2.0 * 16.0 * libm::sqrtf(ratio.max(1.0) / (noise / 120.0).max(1e-20))
            / libm::sqrtf(best);
        let mut soft = [[0i16; 4]; 120];
        let mut phase = Iq {
            i: reference.i * gain,
            q: -reference.q * gain,
        };
        for (i, symbol) in tones.iter().enumerate() {
            if i % 38 >= 8 {
                let j = i - 8 * (i / 38 + 1);
                soft[j] = symbol.map(|z| z.mul(phase).i.clamp(-240.0, 240.0) as i16);
            }
            phase = phase.mul(step);
        }
        if let Some(v) = soft_decode(soft) {
            return Some((v, snr));
        }
    }
    // If phase wandered over the frame, try local nine-symbol windows.
    decode_bits(phase_metrics(tones, 4, scale)).map(|v| (v, snr))
}

// Test a small set of possible carrier phases over sliding symbol windows.
// For each phase, maximize over the unknown surrounding data, constraining
// sync symbols to their known tones. Retain the best score for either
// value of each Gray-coded bit. No sequence tree or extra audio buffer.
#[inline(never)]
fn phase_metrics(tones: &Tones, radius: usize, scale: f32) -> [i16; CODE_BITS] {
    let mut scores = [[f32::NEG_INFINITY; 4]; CODE_BITS / 2];
    for p in 0..12 {
        let phase = Iq::angle(TAU * p as f32 / 12.0);
        let proj = |z: Iq| z.i * phase.i + z.q * phase.q;
        let mut sum = [0.0; FRAME_SYMBOLS + 1];
        for (i, y) in tones.iter().enumerate() {
            let v = if i % 38 < 8 {
                proj(y[SYNC[i / 38 % 2][i % 38]])
            } else {
                y.map(proj).into_iter().fold(f32::NEG_INFINITY, f32::max)
            };
            sum[i + 1] = sum[i] + v;
        }
        for (n, best) in scores.iter_mut().enumerate() {
            let i = data_symbol(n);
            let rest = sum[(i + radius + 1).min(FRAME_SYMBOLS)]
                - sum[i.saturating_sub(radius)]
                - (sum[i + 1] - sum[i]);
            for (v, &z) in best.iter_mut().zip(&tones[i]) {
                *v = v.max(rest + proj(z));
            }
        }
    }
    let mut metrics = [0i16; CODE_BITS];
    for (pair, [a, b, c, d]) in metrics.chunks_exact_mut(2).zip(scores) {
        pair[0] = ((a.max(b) - c.max(d)) * scale) as i16;
        pair[1] = ((a.max(d) - b.max(c)) * scale) as i16;
    }
    metrics
}
fn logadd(a: i16, b: i16) -> i16 {
    // log(exp(a) + exp(b)), in units of 1/16 nat.
    const C: [i16; 33] = [
        11, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 4, 3, 3, 3, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0,
        0, 0, 0,
    ];
    a.max(b) + C[((a.abs_diff(b) as usize + 1) / 2).min(32)]
}
fn combine(a: i16, b: i16) -> i16 {
    logadd(a + b, 0) - logadd(a, b)
}

#[inline(never)]
fn soft_decode(soft: [[i16; 4]; 120]) -> Option<u64> {
    // Layered sum-product. Every third iteration, pass just the
    // extrinsic bit information back to the four-tone demapper.
    // Tone order in each symbol is 00, 01, 11, 10. Only a codeword
    // passing every parity check and the original CRC can be published.
    let mut belief = [0i16; CODE_BITS];
    let mut prior = [0i16; CODE_BITS];
    let mut check_msgs = [[0i16; 5]; 166];
    for iter in 0..45 {
        if iter % 3 == 0 {
            for (j, &[a, b, c, d]) in soft.iter().enumerate() {
                let x = 2 * j;
                let y = x + 1;
                let lx = (belief[x] - prior[x]).clamp(-160, 160);
                let ly = (belief[y] - prior[y]).clamp(-160, 160);
                let px = logadd(a + ly, b) - logadd(d + ly, c);
                let py = logadd(a + lx, d) - logadd(b + lx, c);
                belief[x] += px - prior[x];
                belief[y] += py - prior[y];
                prior[x] = px;
                prior[y] = py;
            }
        }
        let mut bad = 0;
        for (row, msgs) in CHECKS.iter().zip(&mut check_msgs) {
            let mut inb = [0i16; 5];
            let mut prefix = [0i16; 5];
            let mut n = 0;
            let mut parity = false;
            for (k, &bit) in row.iter().enumerate() {
                if bit == 0 {
                    break;
                }
                let x = belief[bit as usize - 1];
                parity ^= x < 0;
                inb[k] = (x - msgs[k]).clamp(-256, 256);
                prefix[k] = if k == 0 {
                    inb[k]
                } else {
                    combine(prefix[k - 1], inb[k])
                };
                n += 1;
            }
            bad += usize::from(parity);
            let mut tail = 0;
            for k in (0..n).rev() {
                let idx = row[k] as usize - 1;
                let out = if k == 0 {
                    tail
                } else if k == n - 1 {
                    prefix[k - 1]
                } else {
                    combine(prefix[k - 1], tail)
                };
                tail = if k == n - 1 {
                    inb[k]
                } else {
                    combine(tail, inb[k])
                };
                belief[idx] += out - msgs[k];
                msgs[k] = out;
            }
        }
        if bad < 12 {
            let bits = belief.map(|x| x < 0);
            if CHECKS.iter().all(|row| {
                !row.iter()
                    .take_while(|&&v| v != 0)
                    .fold(false, |a, &v| a ^ bits[v as usize - 1])
            }) {
                return verified_payload(&bits);
            }
        }
        if iter >= 12 && bad > 50 {
            break;
        }
    }
    None
}

fn verified_payload(bits: &[bool; CODE_BITS]) -> Option<u64> {
    let mut remainder = 0u32;
    let mut payload = 0u64;
    for (i, &bit) in bits[..PAYLOAD_BITS + 24].iter().enumerate() {
        remainder = (remainder << 1) | u32::from(bit);
        if remainder & (1 << 24) != 0 {
            remainder ^= 0x100065b;
        }
        if i < PAYLOAD_BITS {
            payload = (payload << 1) | u64::from(bit);
        }
    }
    (remainder == 0).then_some(payload)
}

fn decode_bits(metrics: [i16; CODE_BITS]) -> Option<u64> {
    crate::lionel_ldpc::decode(metrics, &CHECKS, verified_payload)
}

fn grid(mut value: usize, extended: bool) -> Option<heapless::String<6>> {
    let mut letters = [b' '; 6];
    if extended {
        for index in [5, 4] {
            let digit = value % 25;
            letters[index] = if digit == 24 {
                b' '
            } else {
                b'a' + digit as u8
            };
            value /= 25;
        }
    }
    for (index, radix, first) in [(3, 10, b'0'), (2, 10, b'0'), (1, 18, b'A'), (0, 18, b'A')] {
        letters[index] = first + (value % radix) as u8;
        value /= radix;
    }
    let grid = core::str::from_utf8(&letters).ok()?.trim_end();
    if value != 0 {
        return None;
    }
    heapless::String::try_from(grid).ok()
}

fn standard_call(mut value: u32) -> Option<heapless::String<13>> {
    const ALPHABETS: [&[u8]; 6] = [
        b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ",
        b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ",
        b"0123456789",
        b" ABCDEFGHIJKLMNOPQRSTUVWXYZ",
        b" ABCDEFGHIJKLMNOPQRSTUVWXYZ",
        b" ABCDEFGHIJKLMNOPQRSTUVWXYZ",
    ];
    let mut letters = [0; 6];
    for (letter, alphabet) in letters.iter_mut().zip(ALPHABETS).rev() {
        *letter = alphabet[value as usize % alphabet.len()];
        value /= alphabet.len() as u32;
    }
    let call = core::str::from_utf8(&letters).ok()?.trim();
    if value != 0 || call.len() < 3 || call.contains(' ') {
        return None;
    }
    heapless::String::try_from(call).ok()
}

fn unpack(payload: u64) -> Option<heapless::String<43>> {
    const STANDARD_CALL_OFFSET: u32 = 2_063_592 + (1 << 22);
    const AFFIX: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    let mut out = heapless::String::new();
    if payload & 3 == 2 {
        if payload & 7 != 2 {
            return None;
        }
        let hash = payload >> 28;
        let locator = grid(((payload >> 3) & 0x1ff_ffff) as usize, true)?;
        write!(out, "<#{hash:06X}> {locator}").ok()?;
        return Some(out);
    }
    let value = ((payload >> 22) as u32).checked_sub(STANDARD_CALL_OFFSET)?;
    let call = standard_call(value)?;
    if payload & 1 == 0 {
        let power = ((payload >> 2) & 31) as u32;
        let locator = grid(((payload >> 7) & 0x7fff) as usize, false)?;
        if power > 18 {
            return None;
        }
        write!(out, "{call} {locator} {}DBM", (power * 10 + 1) / 3).ok()?;
    } else {
        let power = ((payload >> 1) & 31) as u32;
        let affix = ((payload >> 6) & 0xffff) as usize;
        if power > 18 {
            return None;
        }
        let dbm = (power * 10 + 1) / 3;
        if affix < 46_656 {
            let mut value = affix;
            let mut text = [b' '; 3];
            for letter in text.iter_mut().rev() {
                *letter = AFFIX[value % 36];
                value /= 36;
                if value == 0 {
                    break;
                }
            }
            let prefix = core::str::from_utf8(&text).ok()?.trim_start();
            write!(out, "{prefix}/{call} {dbm}DBM").ok()?;
        } else {
            let suffix = affix - 46_656;
            let mut text = heapless::String::<3>::new();
            match suffix {
                0..=35 => text.push(char::from(AFFIX[suffix])).ok()?,
                36..=1295 => {
                    text.push(char::from(AFFIX[suffix / 36])).ok()?;
                    text.push(char::from(AFFIX[suffix % 36])).ok()?;
                }
                1296..=12959 => {
                    text.push(char::from(AFFIX[suffix / 360])).ok()?;
                    text.push(char::from(AFFIX[suffix / 10 % 36])).ok()?;
                    text.push(char::from(AFFIX[suffix % 10])).ok()?;
                }
                _ => return None,
            }
            write!(out, "{call}/{text} {dbm}DBM").ok()?;
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    // WSJT-X fst4sim, "K1ABC FN42 30", FST4W-120.
    const REFERENCE: &[u8; FRAME_SYMBOLS] = b"0132102300313221230211110020203101302123103201311100202231232231212233013002013210232313103001013323033232001112102310320123000221030121101132020210001001321023";

    #[test]
    fn reference_and_empty_slots() {
        let mut memory = std::vec![MaybeUninit::uninit(); Decoder::WORKSPACE_WORDS];
        let mut decoder = Decoder::new(&mut memory).unwrap();
        // At this noise level 90 counts is about -29 dB in 2.5 kHz.
        // Both weak cases require the phase-preserving decoder.
        for (base, amplitude) in [
            (1542.4, 420.0),
            (508.2, 420.0),
            (1542.4, 90.0),
            (508.2, 90.0),
            (1542.4, 0.0),
        ] {
            decoder.reset();
            let mut phase = 0.0f64;
            let mut rng = 7u32;
            for index in 0usize..120 * 12_000 {
                let tone = index
                    .checked_sub(28_440usize)
                    .and_then(|index| REFERENCE.get(index / 8200));
                let signal = tone.map_or(0.0, |&tone| {
                    let hz = base + f64::from(tone - b'0') * 12_000.0 / 8200.0;
                    phase += core::f64::consts::TAU * hz / 12_000.0;
                    phase %= core::f64::consts::TAU;
                    libm::sin(phase) * amplitude
                });
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                let noise = f64::from((rng >> 16) as i32 - 32768) * 0.15;
                if decoder.push((signal + noise) as i16) {
                    break;
                }
            }
            let messages = decoder.decode(|| true);
            if amplitude == 0.0 {
                assert!(messages.is_empty());
            } else {
                assert_eq!(messages.len(), 1, "{messages:?}");
                let expected = if amplitude < 100.0 { -29 } else { -16 };
                assert!(
                    messages[0].snr_db.unwrap().abs_diff(expected) <= 3,
                    "{messages:?}"
                );
                assert!(
                    messages
                        .iter()
                        .any(|message| message.text == "K1ABC FN42 30DBM"
                            && message.start_ms.unwrap().abs_diff(2370) <= 171
                            && message.audio_hz.abs_diff(base as u16) <= 1),
                    "{messages:?}",
                );
            }
        }
    }

    #[test]
    #[ignore = "requires an external WSJT-X fst4sim WAV fixture"]
    fn replay_fst4sim() {
        let wav = std::env::var_os("LIONEL_FST4W_WAV").unwrap();
        let wav = std::fs::read(wav).unwrap();
        let mut memory = std::vec![MaybeUninit::uninit(); Decoder::WORKSPACE_WORDS];
        let mut decoder = Decoder::new(&mut memory).unwrap();
        assert_eq!(&wav[36..40], b"data");
        assert_eq!(u32::from_le_bytes(wav[24..28].try_into().unwrap()), 12_000);
        for _ in 0..12_000 {
            decoder.push(0);
        }
        for pair in wav[44..].chunks_exact(2) {
            if decoder.push(i16::from_le_bytes([pair[0], pair[1]])) {
                break;
            }
        }
        let messages = decoder.decode(|| true);
        std::println!("{messages:?}");
        assert!(
            messages
                .iter()
                .any(|message| message.text == "K1ABC FN42 30DBM")
        );
    }
}
