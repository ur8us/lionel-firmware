//! Streaming MT63 reception from 12 kHz demodulated audio.
//! Four overlapping timing hypotheses directly score the deinterleaved Walsh
//! codewords. Carrier phase is measured a symbol apart, with the two sets of
//! staggered carriers sampled half a symbol apart.
use core::mem::MaybeUninit;

pub const WIDTHS: [u16; 3] = [500, 1000, 2000];
const FFT: usize = 512;
const CARRIERS: usize = 64;
const PHASES: usize = 4;
const OFFSETS: usize = 5;
const LANES: usize = PHASES * OFFSETS;
const SYMBOL: usize = 200;
const HOP: usize = SYMBOL / PHASES;
type Complex = (f32, f32);

struct Workspace {
    input: [Complex; FFT],
    fft: [Complex; FFT],
    window: [f32; FFT],
    twiddle: [Complex; FFT],
    previous: [[Complex; CARRIERS]; LANES],
    even: [[i8; CARRIERS / 2]; LANES],
    history: [[[i8; CARRIERS]; 64]; LANES],
}

pub struct Decoder<'a> {
    work: &'a mut Workspace,
    decimation: usize,
    depth: usize,
    delay: [usize; CARRIERS],
    mixer_step: u32,
    mixer: u32,
    // Three cascaded integrate-and-dump stages reject decimation images.
    integrals: [[i32; 2]; 3],
    comb: [[i32; 2]; 3],
    input_count: usize,
    head: usize,
    hop: usize,
    slice: usize,
    symbols: usize,
    score: [f32; LANES],
    chars: [u8; LANES],
    quality: [f32; LANES],
    best: usize,
    pub locked: bool,
}

impl<'a> Decoder<'a> {
    pub const WORDS: usize = size_of::<Workspace>().div_ceil(8);

    pub fn new(memory: &'a mut [MaybeUninit<u64>], width: u16, short: bool) -> Option<Self> {
        if !WIDTHS.contains(&width) {
            return None;
        }
        let storage = memory.get_mut(..Self::WORDS)?;
        const {
            assert!(align_of::<Workspace>() <= align_of::<u64>());
        }
        // SAFETY: The lease is exclusive and aligned. Zeros initialize every
        // float and integer in the workspace without a large stack temporary.
        let work = unsafe {
            let ptr = storage.as_mut_ptr().cast::<Workspace>();
            ptr.write_bytes(0, 1);
            &mut *ptr
        };
        for n in 0..FFT {
            let angle = core::f32::consts::TAU * n as f32 / FFT as f32;
            let c = libm::cosf(angle);
            work.twiddle[n] = (c, -libm::sinf(angle));
            work.window[n] = (0.5 - 0.5 * c) * (0.5 - 0.5 * c);
        }
        let depth = if short { 32 } else { 64 };
        let mut delay = [0; CARRIERS];
        for i in 1..CARRIERS {
            let stride = if short { 4 + (i - 1) % 4 } else { i };
            delay[i] = (delay[i - 1] + stride) % depth;
        }
        Some(Self {
            work,
            depth,
            delay,
            decimation: 6000 / usize::from(width),
            mixer_step: (((500 + u64::from(width) / 2) << 32) / 12000) as u32,
            mixer: 0,
            integrals: [[0; 2]; 3],
            comb: [[0; 2]; 3],
            input_count: 0,
            head: 0,
            hop: 0,
            slice: 0,
            symbols: 0,
            score: [0.; LANES],
            chars: [0; LANES],
            quality: [0.; LANES],
            best: 0,
            locked: false,
        })
    }

    /// Discard pre-gap samples. All delay lines are overwritten during warmup.
    pub fn reset(&mut self) {
        self.mixer = 0;
        self.integrals = [[0; 2]; 3];
        self.comb = [[0; 2]; 3];
        self.input_count = 0;
        self.head = 0;
        self.hop = 0;
        self.slice = 0;
        self.symbols = 0;
        self.score.fill(0.);
        self.quality.fill(0.);
        self.locked = false;
    }

    pub fn push(&mut self, pcm: i16) -> Option<u8> {
        let index = (self.mixer >> 22) as usize;
        self.mixer = self.mixer.wrapping_add(self.mixer_step);
        let sine = &crate::dsp_tables::SINE;
        let mut iq = [
            i32::from(pcm) * i32::from(sine[(index + 256) & 1023]) >> 15,
            -(i32::from(pcm) * i32::from(sine[index]) >> 15),
        ];
        for pair in &mut self.integrals {
            for c in 0..2 {
                pair[c] = pair[c].wrapping_add(iq[c]);
                iq[c] = pair[c];
            }
        }
        self.input_count += 1;
        if self.input_count != self.decimation {
            return None;
        }
        self.input_count = 0;
        for previous in &mut self.comb {
            for c in 0..2 {
                let v = iq[c];
                iq[c] = v.wrapping_sub(previous[c]);
                previous[c] = v;
            }
        }
        self.work.input[self.head] = (iq[0] as f32, iq[1] as f32);
        self.head = (self.head + 1) % FFT;
        self.hop += 1;
        if self.hop != HOP {
            return None;
        }
        self.hop = 0;
        self.process_slice()
    }

    fn process_slice(&mut self) -> Option<u8> {
        let w = &mut self.work;
        for n in 0..FFT {
            let (i, q) = w.input[(self.head + n) % FFT];
            w.fft[n.reverse_bits() >> (usize::BITS - 9)] = (i * w.window[n], q * w.window[n]);
        }
        let mut half = 1;
        while half < FFT {
            for group in w.fft.chunks_exact_mut(2 * half) {
                for j in 0..half {
                    let (i, q) = group[j + half];
                    let (c, s) = w.twiddle[j * FFT / (2 * half)];
                    let (x, y) = (i * c - q * s, i * s + q * c);
                    let (a, b) = group[j];
                    group[j] = (a + x, b + y);
                    group[j + half] = (a - x, b - y);
                }
            }
            half *= 2;
        }
        let phase = self.slice % PHASES;
        let row = self.symbols % 64;
        for offset in 0..OFFSETS {
            let lane = phase * OFFSETS + offset;
            let earlier = ((phase + PHASES / 2) % PHASES) * OFFSETS + offset;
            let first = FFT - 128 + offset - OFFSETS / 2;
            let energy_floor = (0..CARRIERS)
                .map(|k| {
                    let (x, y) = w.fft[(first + 4 * k) % FFT];
                    x * x + y * y
                })
                .sum::<f32>()
                * (0.08 / CARRIERS as f32);
            for k in 0..CARRIERS {
                let bin = (first + 4 * k) % FFT;
                let (x, y) = w.fft[bin];
                let (i, q) = w.previous[lane][k];
                w.previous[lane][k] = (x, y);
                let (c, s) = w.twiddle[bin * SYMBOL % FFT];
                let re = x * i + y * q;
                let im = y * i - x * q;
                let energy = x * x + y * y + i * i + q * q;
                let soft = (250. * (re * c - im * s) / (energy + energy_floor).max(1.)) as i8;
                if k % 2 == 0 {
                    w.history[lane][row][k] = w.even[earlier][k / 2];
                    w.even[lane][k / 2] = soft;
                } else {
                    w.history[lane][row][k] = soft;
                }
            }
            if self.symbols >= self.depth + 4 {
                let values = core::array::from_fn(|k| {
                    i32::from(w.history[lane][(row + 64 - self.delay[k]) % 64][k])
                });
                let (ch, quality, strength) = walsh_character(values);
                self.chars[lane] = ch;
                self.quality[lane] = quality;
                // An adjacent bin can yield an equally coherent, inverted
                // Walsh word. Rank candidates by differential amplitude as
                // well as codeword quality and use the MT63 NUL idle to
                // resolve the remaining phase ambiguity during acquisition.
                let rank = strength * quality + if ch == 0 { 0.13 * quality } else { 0.0 };
                self.score[lane] += 0.18 * (rank - self.score[lane]);
            }
        }
        self.slice = (self.slice + 1) % PHASES;
        if self.slice != 0 {
            return None;
        }
        self.symbols = self.symbols.wrapping_add(1);
        let mut winner = self.best;
        for lane in 0..LANES {
            // Hysteresis prevents moving the character boundary on each fade.
            if self.score[lane] > self.score[winner] + 0.08 {
                winner = lane;
            }
        }
        self.best = winner;
        self.locked = self.score[winner] > if self.locked { 0.24 } else { 0.4 };
        (self.locked && self.quality[winner] > 0.21).then_some(self.chars[winner])
    }
}

/// Map the strongest signed Walsh codeword to 7-bit ASCII. A random set
/// of carrier decisions distributes its energy over many different codewords.
fn walsh_character(mut data: [i32; CARRIERS]) -> (u8, f32, f32) {
    let energy: i32 = data.iter().map(|x| x * x).sum();
    let mut half = 1;
    while half < CARRIERS {
        for group in data.chunks_exact_mut(2 * half) {
            for j in 0..half {
                let (a, b) = (group[j], group[j + half]);
                group[j] = a + b;
                group[j + half] = b - a;
            }
        }
        half *= 2;
    }
    let mut peak = 0;
    for i in 1..CARRIERS {
        if data[i].abs() > data[peak].abs() {
            peak = i;
        }
    }
    let value = data[peak];
    (
        (peak + if value > 0 { 64 } else { 0 }) as u8,
        (value * value) as f32 / (64 * energy).max(1) as f32,
        value.unsigned_abs() as f32 / (125.0 * CARRIERS as f32),
    )
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::{string::String, vec};

    fn decode(width: u16, short: bool, input: impl Iterator<Item = i16>) -> String {
        let mut memory = vec![MaybeUninit::uninit(); Decoder::WORDS];
        let mut decoder = Decoder::new(&mut memory, width, short).unwrap();
        input
            .filter_map(|sample| decoder.push(sample))
            .filter(|c| (32..127).contains(c))
            .map(char::from)
            .collect()
    }

    #[test]
    fn fldigi_waveforms_decode_at_every_bandwidth_and_interleave() {
        for (short, reference) in [
            (
                true,
                include_bytes!("../tests/data/mt63-short-iq.s8").as_slice(),
            ),
            (
                false,
                include_bytes!("../tests/data/mt63-long-iq.s8").as_slice(),
            ),
        ] {
            for width in WIDTHS {
                // Both fixtures are complex 2 ksps envelopes of real fldigi
                // transmissions. Scale their clock and audio center for each
                // bandwidth; add tuning error and enter partway into idle.
                let repeat = 6000 / usize::from(width);
                let mut n = 0usize;
                let frequency = 500.0 + f32::from(width) / 2.0 + f32::from(width) * 0.003;
                let input = reference
                    .chunks_exact(2)
                    .flat_map(|iq| {
                        let i = f32::from(iq[0] as i8) * 100.;
                        let q = f32::from(iq[1] as i8) * 100.;
                        core::iter::repeat_n((i, q), repeat)
                    })
                    .map(|(i, q)| {
                        let t = core::f32::consts::TAU * frequency * n as f32 / 12000.;
                        n += 1;
                        (i * libm::cosf(t) - q * libm::sinf(t)) as i16
                    })
                    .skip(1217);
                let text = decode(width, short, input);
                assert!(
                    text.trim() == "CQ LIONEL MT63 TEST 73 DE S51X",
                    "{width} short={short}: {text:?}"
                );
            }
        }
    }

    #[test]
    fn silence_and_white_noise_do_not_print_characters() {
        let mut prng = 1234567u32;
        let noise = (0..100_000).map(|_| {
            prng = prng.wrapping_mul(1664525).wrapping_add(1013904223);
            (prng >> 17) as i16 - 16384
        });
        assert!(decode(2000, true, core::iter::repeat_n(0, 100000).chain(noise)).is_empty());
    }
}
