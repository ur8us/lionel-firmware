//! Streaming SITOR-B collective FEC / NAVTEX receiver for 12 ksps USB audio.
use core::fmt::Write;
use heapless::{Deque, String};

pub const CENTER_HZ: u32 = 1500;
const BIT_SAMPLES: i16 = 120;
const CORRELATION: usize = 80;
const REP: u8 = 0x66;
const ALPHA: u8 = 0x0f;
const PREAMBLE: u64 = REP as u64
    | (ALPHA as u64) << 7
    | (REP as u64) << 14
    | (ALPHA as u64) << 21
    | (REP as u64) << 28
    | (ALPHA as u64) << 35;
const MASK: u64 = (1 << 42) - 1;

// ITU-R M.476 (CCIR 476), encoded in alphabetic letter order.
const LETTERS: [u8; 26] = [
    0x47, 0x72, 0x1d, 0x53, 0x56, 0x1b, 0x35, 0x69, 0x4d, 0x17, 0x1e, 0x65, 0x39, 0x59, 0x71, 0x2d,
    0x2e, 0x55, 0x4b, 0x74, 0x4e, 0x3c, 0x27, 0x3a, 0x2b, 0x63,
];
const FIGURES: &[u8; 26] = b"-?:$3!&#8'().,9014\x0757;2/6\"";

struct TonePair {
    phase: [(f32, f32); 2],
    rotation: [(f32, f32); 2],
    ring: [[f32; 4]; CORRELATION],
    sum: [f32; 4],
    head: usize,
}

impl Default for TonePair {
    fn default() -> Self {
        Self {
            phase: [(1.0, 0.0); 2],
            rotation: [CENTER_HZ - 85, CENTER_HZ + 85].map(|frequency| {
                let step = core::f32::consts::TAU * frequency as f32 / 12_000.0;
                (libm::cosf(step), libm::sinf(step))
            }),
            ring: [[0.0; 4]; CORRELATION],
            sum: [0.0; 4],
            head: 0,
        }
    }
}

impl TonePair {
    fn push(&mut self, pcm: i16) -> (f32, f32) {
        let mut products = [0.0; 4];
        let sample = f32::from(pcm) / 32768.0;
        for ((phase, (c, s)), pair) in self
            .phase
            .iter_mut()
            .zip(self.rotation)
            .zip(products.chunks_exact_mut(2))
        {
            let (i, q) = *phase;
            pair[0] = sample * i;
            pair[1] = sample * q;
            let a = i * c - q * s;
            let b = q * c + i * s;
            let norm = 1.5 - 0.5 * (a * a + b * b);
            *phase = (a * norm, b * norm);
        }
        for (sum, (old, new)) in self
            .sum
            .iter_mut()
            .zip(self.ring[self.head].iter_mut().zip(products))
        {
            *sum += new - *old;
            *old = new;
        }
        self.head = (self.head + 1) % CORRELATION;
        let [a, b, c, d] = self.sum;
        let low = a * a + b * b;
        let high = c * c + d * d;
        (high - low, high + low)
    }
}

// Signed confidence per bit. A fade is an erasure, not a missing bit.
#[derive(Clone, Copy, Default)]
struct Word([i8; 7]);

impl Word {
    fn hard(self) -> u8 {
        self.0
            .iter()
            .enumerate()
            .fold(0, |v, (i, &x)| v | (u8::from(x > 0) << i))
    }

    fn valid(self) -> bool {
        !self.0.contains(&0) && self.hard().count_ones() == 4
    }

    fn resolve(self, earlier: Self) -> Option<u8> {
        // Preserve the single intact copy when the other fails the 4-of-7 test.
        let (a, b) = (self.hard(), earlier.hard());
        match (self.valid(), earlier.valid() && b != REP) {
            (true, false) => return Some(a),
            (false, true) => return Some(b),
            (true, true) if a == b => return Some(a),
            _ => {}
        }
        if b == REP || earlier.0 == [0; 7] {
            return None;
        }
        // Independent, complementary damage can leave both words invalid.
        // Require strong evidence on every bit. Never guess a tied bit just
        // to make the character satisfy the weight constraint.
        let mut code = 0u8;
        for i in 0..7 {
            let vote = i16::from(self.0[i]) + i16::from(earlier.0[i]);
            if vote.abs() < 24 {
                return None;
            }
            code |= u8::from(vote > 0) << i;
        }
        (code.count_ones() == 4).then_some(code)
    }
}

#[derive(Default)]
pub struct Decoder {
    tones: TonePair,
    phase: i16,
    level: Option<bool>,
    dry: usize,
    bit_history: u64,
    polarity: Option<bool>,
    bit_valid: u64,
    energy: f32,
    vote: f32,
    weight: f32,
    word: Word,
    bits: u8,
    primary: bool,
    history: [Word; 5],
    cursor: usize,
    figures: bool,
    errors: u8,
    recovered: u32,
    messages: u32,
    header: u32,
    text: Deque<u8, 768>,
}

impl Decoder {
    fn unlock(&mut self) {
        self.polarity = None;
        self.bit_history = 0;
        self.bit_valid = 0;
        self.vote = 0.0;
        self.weight = 0.0;
        self.header = 0;
        self.level = None;
    }

    pub fn push(&mut self, pcm: i16) -> bool {
        let (signal, power) = self.tones.push(pcm);
        if power < 1e-4 {
            self.dry += 1;
            if self.dry == 12_000 {
                let changed = self.polarity.is_some();
                self.unlock();
                return changed;
            }
        } else {
            self.dry = 0;
        }
        // The midpoint of the transition in the correlation output defines
        // the timing origin. Use hysteresis and a small phase correction so
        // a noisy transition cannot pull the sampling point far off centre.
        if power >= 1e-4 && signal.abs() > power * 0.35 {
            let high = signal > 0.0;
            if Some(high) != self.level {
                if self.level.is_none() {
                    self.phase = 0;
                } else {
                    let error =
                        (self.phase + BIT_SAMPLES / 2).rem_euclid(BIT_SAMPLES) - BIT_SAMPLES / 2;
                    // Once locked, correct only near a bit boundary. An
                    // in-bit noise edge must never jump past the slice at 80.
                    if self.polarity.is_none() || error.abs() <= BIT_SAMPLES / 4 {
                        self.phase =
                            (self.phase - (error / 8).clamp(-10, 10)).rem_euclid(BIT_SAMPLES);
                    }
                }
                self.level = Some(high);
            }
        }
        self.energy += (power - self.energy) * (1.0 / 480.0);
        self.phase = (self.phase + 1) % BIT_SAMPLES;
        // Average across the centre of each bit. Keep the clock running
        // through a short fade so the repeated word stays five symbols away.
        if self.phase == 40 {
            self.vote = 0.0;
            self.weight = 0.0;
        }
        if (40..=80).contains(&self.phase) {
            self.vote += signal;
            self.weight += power;
        }
        if self.phase != 80 {
            return false;
        }
        let confidence = (127.0 * self.vote
            / self.weight.max(41.0 * (0.25 * self.energy).max(1e-4)))
        .clamp(-127.0, 127.0) as i8;
        self.bit(confidence)
    }

    fn bit(&mut self, bit: i8) -> bool {
        let Some(inverted) = self.polarity else {
            self.bit_history = (self.bit_history >> 1) | (u64::from(bit > 0) << 41);
            self.bit_valid = (self.bit_valid >> 1) | (u64::from(bit.abs() >= 8) << 41);
            let mismatch = self.bit_history ^ PREAMBLE;
            let inverted = mismatch.count_ones() > 21;
            let wrong = if inverted { mismatch ^ MASK } else { mismatch };
            if (wrong | (MASK ^ self.bit_valid)).count_ones() > 2 {
                return false;
            }
            self.polarity = Some(inverted);
            self.primary = false;
            self.word = Word::default();
            self.bits = 0;
            self.history.fill(Word::default());
            self.cursor = 0;
            self.figures = false;
            self.errors = 0;
            return true;
        };
        self.word.0[self.bits as usize] = if inverted { -bit } else { bit };
        self.bits += 1;
        if self.bits != 7 {
            return false;
        }
        let word = core::mem::take(&mut self.word);
        let repeat = self.history[self.cursor];
        self.history[self.cursor] = word;
        self.cursor = (self.cursor + 1) % self.history.len();
        self.bits = 0;
        self.primary = !self.primary;
        if self.primary || word.hard() == ALPHA && word.valid() {
            return false;
        }

        let Some(code) = word.resolve(repeat) else {
            self.errors += 1;
            if self.errors >= 6 {
                self.unlock();
            }
            return true;
        };
        if !word.valid() || code != word.hard() {
            self.recovered = self.recovered.saturating_add(1);
        }
        self.errors = self.errors.saturating_sub(1);
        let symbol = match code {
            0x5a => {
                self.figures = false;
                return false;
            }
            0x36 => {
                self.figures = true;
                return false;
            }
            0x5c => b' ',
            0x6c => b'\n',
            _ => {
                let Some(index) = LETTERS.iter().position(|&value| value == code) else {
                    return false;
                };
                if self.figures {
                    FIGURES[index]
                } else {
                    b'A' + index as u8
                }
            }
        };
        if !symbol.is_ascii_graphic() && symbol != b' ' && symbol != b'\n' {
            return false;
        }
        self.header = self.header << 8 | u32::from(symbol);
        if self.header == u32::from_be_bytes(*b"NNNN") {
            self.messages = self.messages.saturating_add(1);
        }
        if self.text.is_full() {
            self.text.pop_front();
        }
        let _ = self.text.push_back(symbol);
        true
    }

    pub fn page_count(&self) -> u8 {
        self.text.len().div_ceil(70).max(1) as u8
    }

    pub fn page(&self, page: u8) -> String<96> {
        let mut text = String::new();
        let status = if self.polarity.is_some() {
            "SYNC"
        } else {
            "SEARCH"
        };
        let _ = writeln!(
            text,
            "{status} MSG {} FEC {}",
            self.messages.min(999),
            self.recovered.min(999)
        );
        let end = self
            .text
            .len()
            .saturating_sub(usize::from(page.min(self.page_count() - 1)) * 70);
        let start = end.saturating_sub(70);
        for &byte in self.text.iter().skip(start).take(end - start) {
            let _ = text.push(char::from(byte));
        }
        text
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn soft(code: u8) -> Word {
        Word(core::array::from_fn(|i| {
            if code & (1 << i) != 0 { 110 } else { -110 }
        }))
    }

    #[test]
    fn combines_complementary_errors_but_rejects_an_ambiguous_pair() {
        for c in LETTERS {
            let mut first = soft(c);
            let mut second = soft(c);
            first.0[1] = -first.0[1] / 5;
            second.0[4] = -second.0[4] / 5;
            assert!(!first.valid() && !second.valid());
            assert_eq!(second.resolve(first), Some(c));
        }
        assert_eq!(soft(LETTERS[0]).resolve(soft(LETTERS[1])), None);
        assert_eq!(Word::default().resolve(Word::default()), None);
    }

    #[test]
    fn damaged_phasing_in_both_polarities_and_erased_character() {
        for sign in [1, -1] {
            let mut d = Decoder::default();
            for w in [REP ^ 2, ALPHA, REP, ALPHA ^ 4, REP, ALPHA] {
                for b in soft(w).0 {
                    d.bit(sign * b);
                }
            }
            assert_eq!(d.polarity, Some(sign < 0));
            for w in [0x63, ALPHA, 0x1d, ALPHA, REP, 0, REP, 0x1d] {
                for b in if w == 0 { [0; 7] } else { soft(w).0 } {
                    d.bit(sign * b);
                }
            }
            assert!(d.page(0).ends_with("ZC"));
            assert_eq!(d.recovered, 1);
        }
    }

    #[test]
    fn in_bit_interference_cannot_skip_a_decision() {
        let mut d = Decoder {
            phase: 75,
            level: Some(false),
            polarity: Some(false),
            ..Decoder::default()
        };
        // Force a late crossing in the correlation output, five samples
        // before slicing. It is too far from the expected bit boundary.
        d.tones.sum[2] = 1.;
        for _ in 0..5 {
            d.push(0);
        }
        assert_eq!(d.bits, 1);
    }

    #[test]
    fn short_audio_fade_keeps_repeat_alignment() {
        for polarity in [false, true] {
            let mut d = Decoder::default();
            let mut phase = 0.0;
            let data = [0x63, 0x1d, 0x63, 0x1d, 0x47, 0x59, 0x59, 0x59, 0x59];
            let words = (0..5)
                .map(|_| [REP, ALPHA])
                .chain((0..data.len() + 2).map(|i: usize| {
                    [
                        data.get(i).copied().unwrap_or(REP),
                        i.checked_sub(2).map_or(ALPHA, |k| data[k]),
                    ]
                }));
            for (i, w) in words.flatten().enumerate() {
                for j in 0..7 {
                    let hz = if (w & (1 << j) != 0) ^ polarity {
                        1585.0
                    } else {
                        1415.0
                    };
                    for _ in 0..120 {
                        phase = (phase + core::f32::consts::TAU * hz / 12000.0)
                            % core::f32::consts::TAU;
                        d.push(if i == 19 {
                            0
                        } else {
                            (libm::sinf(phase) * 7000.) as i16
                        });
                    }
                }
            }
            assert!(d.page(0).ends_with("ZCZCANNNN"), "{}", d.page(0));
            assert_eq!(d.messages, 1);
        }
    }

    #[test]
    fn streaming_navtex_recovers_a_damaged_primary_and_counts_end_marker() {
        let data = [0x63, 0x1d, 0x63, 0x1d, 0x47, 0x59, 0x59, 0x59, 0x59];
        let mut decoder = Decoder::default();
        let mut phase = 0.0;
        let symbols = (0..30)
            .map(|_| [REP, ALPHA])
            .chain((0..data.len() + 2).map(|i| {
                let code = data.get(i).copied().unwrap_or(0x5c);
                let primary = i
                    .checked_sub(2)
                    .map_or(ALPHA, |j| data[j] ^ u8::from(j == 4));
                [code, primary]
            }));
        for code in symbols.flatten() {
            for bit in 0..7 {
                let hz = if code & (1 << bit) != 0 {
                    1585.0
                } else {
                    1415.0
                };
                for _ in 0..120 {
                    phase =
                        (phase + core::f32::consts::TAU * hz / 12000.0) % core::f32::consts::TAU;
                    decoder.push((libm::sinf(phase) * 8000.0) as i16);
                }
            }
        }
        // Feed the delayed correlation output of the last character.
        for _ in 0..120 {
            phase = (phase + core::f32::consts::TAU * 1415.0 / 12000.0) % core::f32::consts::TAU;
            decoder.push((libm::sinf(phase) * 8000.0) as i16);
        }
        assert_eq!(decoder.messages, 1, "{}", decoder.page(0));
        assert_eq!(decoder.recovered, 1);
        assert!(decoder.page(0).contains("ZCZCANNNN"), "{}", decoder.page(0));
    }
}
