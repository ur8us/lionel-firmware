//! FST4W-120 receiver. A 12 kHz stream becomes a narrow, quantized spectrogram;
//! decoding starts after the slot without retaining the original audio.

use core::{fmt::Write, mem::MaybeUninit};

use crate::{
    lionel_ft8::Message,
    lionel_wspr::{FFT, RATE, Spectrogram},
};

#[path = "lionel_fst4w_checks.rs"]
mod parity;
use parity::CHECKS;

const BINS: usize = 277;
const ROWS: usize = 680;
const FRAME_SYMBOLS: usize = 160;
const SYNC: [[usize; 8]; 2] = [[0, 1, 3, 2, 1, 0, 2, 3], [2, 3, 1, 0, 3, 2, 0, 1]];
const CODE_BITS: usize = 240;
const PAYLOAD_BITS: usize = 50;

type Spectrum<'a> = Spectrogram<'a, ROWS, BINS, { ROWS * BINS }>;

pub struct Decoder<'a> {
    spectrum: Spectrum<'a>,
}

#[derive(Clone, Copy, Default)]
struct Candidate {
    bin: usize,
    row: usize,
    score: i32,
}

// A 120-second-mode symbol is 8,200 samples. Each spectrogram hop is
// 2,048 input samples. Round absolute time to avoid accumulating error.
const fn symbol_row(symbol: usize) -> usize {
    (symbol * 8200 + 1024) / 2048
}

impl<'a> Decoder<'a> {
    pub const WORKSPACE_WORDS: usize = Spectrum::WORKSPACE_WORDS;

    pub fn new(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        Some(Self {
            spectrum: Spectrum::new(memory)?,
        })
    }

    pub fn reset(&mut self) {
        self.spectrum.reset();
    }

    pub fn push(&mut self, sample: i16) -> bool {
        self.spectrum.push(sample)
    }

    fn levels(&self, start: usize, base: usize, symbol: usize) -> [i32; 4] {
        let row = start + symbol_row(symbol);
        core::array::from_fn(|tone| self.spectrum.level(row, base + 2 * tone))
    }

    fn sync_score(&self, row: usize, bin: usize) -> i32 {
        let mut score = 0;
        for block in 0..5 {
            for (index, &tone) in SYNC[block % 2].iter().enumerate() {
                let levels = self.levels(row, bin, block * 38 + index);
                score += 4 * levels[tone] - levels.iter().sum::<i32>();
            }
        }
        score
    }

    pub fn decode(&self, mut active: impl FnMut() -> bool) -> heapless::Vec<Message, 16> {
        let mut messages = heapless::Vec::new();
        if !self.spectrum.complete() {
            return messages;
        }
        const LAST_ROW: usize = ROWS - 1 - symbol_row(FRAME_SYMBOLS - 1);
        let mut candidates = [Candidate::default(); BINS - 6];
        for (bin, candidate) in candidates.iter_mut().enumerate() {
            if !active() {
                return messages;
            }
            *candidate = (0..=LAST_ROW)
                .map(|row| Candidate {
                    bin,
                    row,
                    score: self.sync_score(row, bin),
                })
                .max_by_key(|c| c.score)
                .unwrap();
        }
        candidates.sort_unstable_by_key(|c| core::cmp::Reverse(c.score));

        for (i, candidate) in candidates.iter().take(24).enumerate() {
            if !active() || candidate.score < 300 || messages.is_full() {
                break;
            }
            if candidates[..i]
                .iter()
                .any(|other| other.bin.abs_diff(candidate.bin) <= 1)
            {
                continue;
            }
            // At a bin boundary, the strongest sync bin or timing row can
            // differ from the one that gives the most reliable code bits.
            let mut message = None;
            for (bin_delta, row_delta) in [(0, 0), (0, -1), (0, 1), (-1, 0), (1, 0)] {
                if !active() {
                    return messages;
                }
                let bin = candidate.bin.saturating_add_signed(bin_delta).min(BINS - 7);
                let row = candidate.row.saturating_add_signed(row_delta).min(LAST_ROW);
                message = self.decode_candidate(row, bin);
                if message.is_some() {
                    break;
                }
            }
            if let Some(message) = message {
                let duplicate = messages.iter().any(|previous: &Message| {
                    previous.audio_hz.abs_diff(message.audio_hz) <= 3
                        && previous.text == message.text
                });
                if !duplicate {
                    let _ = messages.push(message);
                }
            }
        }
        messages
    }

    fn decode_candidate(&self, row: usize, bin: usize) -> Option<Message> {
        let mut metrics = [0i16; CODE_BITS];
        for (index, pair) in metrics.chunks_exact_mut(2).enumerate() {
            let symbol = index + 8 * (index / 30 + 1);
            let [a, b, c, d] = self.levels(row, bin, symbol);
            pair[0] = (a.max(b) - c.max(d)) as i16;
            pair[1] = (a.max(d) - b.max(c)) as i16;
        }
        let payload = decode_bits(metrics)?;
        let audio_hz = 1500.0 + (bin as f32 - (BINS / 2) as f32) * RATE / FFT as f32;
        Some(Message {
            text: unpack(payload)?,
            audio_hz: (audio_hz + 0.5) as u16,
            snr_db: None,
        })
    }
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
        for amplitude in [420.0, 0.0] {
            decoder.reset();
            let mut phase = 0.0f64;
            let mut rng = 7u32;
            for index in 0usize..120 * 12_000 {
                let tone = index
                    .checked_sub(28_440usize)
                    .and_then(|index| REFERENCE.get(index / 8200));
                let signal = tone.map_or(0.0, |&tone| {
                    let hz = 1542.4 + f64::from(tone - b'0') * 12_000.0 / 8200.0;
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
                assert!(
                    messages
                        .iter()
                        .any(|message| message.text == "K1ABC FN42 30DBM"
                            && message.audio_hz.abs_diff(1542) <= 1),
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
