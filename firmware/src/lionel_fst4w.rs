//! FST4W-120 receiver. A 12 kHz stream feeds 500 Hz and 1,500 Hz search windows;
//! decoding starts after the slot without retaining the original audio.

use core::{fmt::Write, mem::MaybeUninit};

use crate::{
    lionel_ft8::Message,
    lionel_wspr::{FFT, RATE, Spectrogram},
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
    Spectrogram<'a, ROWS, BINS, { ROWS * BINS.div_ceil(2) }, PERIOD, { BINS.div_ceil(8) }>;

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

    fn levels(&self, start: usize, base: usize, symbol: usize) -> [i32; 4] {
        let row = start + symbol_row(symbol);
        self.spectrum.four_tone_levels(row, base)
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

    fn search_step<const N: usize>(
        &self,
        search: &mut Search,
        messages: &mut heapless::Vec<Message, N>,
    ) -> bool {
        const LAST_ROW: usize = ROWS - 1 - symbol_row(FRAME_SYMBOLS - 1);
        const BIN_COUNT: usize = BINS - 6;
        if !self.spectrum.complete() || messages.len() >= 16 || messages.is_full() {
            return true;
        }

        if search.cursor < BIN_COUNT {
            let end = (search.cursor + 8).min(BIN_COUNT);
            for bin in search.cursor..end {
                let peak = (0..=LAST_ROW)
                    .map(|row| Candidate {
                        bin,
                        row,
                        score: self.sync_score(row, bin),
                    })
                    .max_by_key(|candidate| candidate.score)
                    .unwrap();
                let pos = search
                    .best
                    .partition_point(|other| other.score >= peak.score);
                if pos < search.best.len() {
                    search.best[pos..].rotate_right(1);
                    search.best[pos] = peak;
                }
            }
            search.cursor = end;
            return false;
        }

        let i = search.cursor - BIN_COUNT;
        let Some(&candidate) = search.best.get(i) else {
            return true;
        };
        if candidate.score < 300 {
            return true;
        }
        search.cursor += 1;
        if search.best[..i]
            .iter()
            .any(|other| other.bin.abs_diff(candidate.bin) <= 1)
        {
            return false;
        }
        // A neighboring sync row or frequency bin can produce more reliable code bits.
        for (bin_delta, row_delta) in [(0, 0), (0, -1), (0, 1), (-1, 0), (1, 0)] {
            let bin = candidate.bin.saturating_add_signed(bin_delta).min(BINS - 7);
            let row = candidate.row.saturating_add_signed(row_delta).min(LAST_ROW);
            if let Some(message) =
                self.decode_candidate(row, bin, i < 4 && bin_delta == 0 && row_delta == 0)
            {
                if !messages.iter().any(|other| {
                    other.audio_hz.abs_diff(message.audio_hz) <= 3 && other.text == message.text
                }) {
                    let _ = messages.push(message);
                }
                break;
            }
        }
        false
    }

    fn decode_candidate(&self, row: usize, bin: usize, refine: bool) -> Option<Message> {
        let mut metrics = [0i16; CODE_BITS];
        for (index, pair) in metrics.chunks_exact_mut(2).enumerate() {
            let symbol = index + 8 * (index / 30 + 1);
            let [a, b, c, d] = self.levels(row, bin, symbol);
            pair[0] = (a.max(b) - c.max(d)) as i16;
            pair[1] = (a.max(d) - b.max(c)) as i16;
        }
        let payload = decode_bits(metrics).or_else(|| {
            if !refine || row == 0 || row + symbol_row(FRAME_SYMBOLS - 1) + 1 >= ROWS {
                return None;
            }
            // The adjacent quarter-symbol windows overlap the same transmission.
            // One bounded retry combines their energy and both tones for each bit.
            for (index, pair) in metrics.chunks_exact_mut(2).enumerate() {
                let symbol = index + 8 * (index / 30 + 1);
                let before = self.levels(row - 1, bin, symbol);
                let center = self.levels(row, bin, symbol);
                let after = self.levels(row + 1, bin, symbol);
                let [a, b, c, d] =
                    core::array::from_fn(|j| 5 * center[j] + 2 * (before[j] + after[j]));
                pair[0] = ((2 * (a.max(b) - c.max(d)) + a + b - c - d) / 9) as i16;
                pair[1] = ((2 * (a.max(d) - b.max(c)) + a + d - b - c) / 9) as i16;
            }
            decode_bits(metrics)
        })?;
        let audio_hz =
            12_000.0 / PERIOD as f32 + (bin as f32 - (BINS / 2) as f32) * RATE / FFT as f32;
        Some(Message {
            text: unpack(payload)?,
            audio_hz: (audio_hz + 0.5) as u16,
            start_ms: Some(crate::lionel_wspr::row_start_ms(row)),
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
        for (base, amplitude) in [(1542.4, 420.0), (508.2, 420.0), (1542.4, 0.0)] {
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
