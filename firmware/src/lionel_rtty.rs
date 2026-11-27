//! 50-baud ITA2 reception for the Pinneberg weather broadcasts.
use heapless::{Deque, String};

pub const CENTER_HZ: u32 = 1500;
const RATE: u32 = 12_000;
const BIT_SAMPLES: u16 = (RATE / 50) as u16;
const IDLE_SAMPLES: u16 = 20 * BIT_SAMPLES;
const LETTERS: &[u8; 32] = b"\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\0MXV\0";
const FIGURES: &[u8; 32] = b"\x003\n- '87\r\x004\x07,!:(5+)2\x006019? \x00./=\x00";

struct Tone {
    phase: u32,
    increment: u32,
    i: f32,
    q: f32,
}

impl Tone {
    fn new(frequency_half_hz: u32) -> Self {
        Self {
            phase: 0,
            increment: ((u64::from(frequency_half_hz) << 32) / u64::from(2 * RATE)) as u32,
            i: 0.0,
            q: 0.0,
        }
    }

    fn push(&mut self, pcm: f32) -> f32 {
        use crate::dsp_tables::SINE;
        let phase = (self.phase >> 22) as usize;
        self.phase = self.phase.wrapping_add(self.increment);
        let alpha = 0.022 / 32768.0;
        self.i = 0.978 * self.i + alpha * pcm * f32::from(SINE[(phase + 256) & 1023]);
        self.q = 0.978 * self.q + alpha * pcm * f32::from(SINE[phase]);
        self.i * self.i + self.q * self.q
    }
}

pub struct Decoder {
    low: Tone,
    high: Tone,
    low_tone: bool,
    mark_low: bool,
    idle_samples: u16,
    countdown: u16,
    bit: u8,
    word: u8,
    figures: bool,
    text: Deque<u8, 96>,
}

impl Decoder {
    pub fn new(shift_hz: u16) -> Self {
        let center = 2 * CENTER_HZ;
        let half_hz_shift = u32::from(shift_hz);
        Self {
            low: Tone::new(center - half_hz_shift),
            high: Tone::new(center + half_hz_shift),
            low_tone: true,
            mark_low: true,
            idle_samples: 0,
            countdown: 0,
            bit: 0,
            word: 0,
            figures: false,
            text: Deque::new(),
        }
    }

    /// Return true when the rolling text changes. A long idle tone can
    /// establish polarity since it lasts longer than any ITA2 character.
    pub fn push(&mut self, pcm: i16) -> bool {
        let low = self.low.push(f32::from(pcm));
        let high = self.high.push(f32::from(pcm));
        if low + high < 16.0 {
            self.idle_samples = 0;
            self.countdown = 0;
            return false;
        }
        let previous = self.low_tone;
        if low > 1.12 * high {
            self.low_tone = true;
        } else if high > 1.12 * low {
            self.low_tone = false;
        }
        if self.low_tone == previous {
            self.idle_samples = self.idle_samples.saturating_add(1);
            if self.idle_samples == IDLE_SAMPLES {
                self.mark_low = self.low_tone;
                self.countdown = 0;
            }
        } else {
            self.idle_samples = 0;
        }
        let mark = self.low_tone == self.mark_low;
        if self.countdown == 0 {
            if previous == self.mark_low && !mark {
                self.countdown = BIT_SAMPLES / 2;
                self.bit = 0;
                self.word = 0;
            }
            return false;
        }
        self.countdown -= 1;
        if self.countdown != 0 {
            return false;
        }
        match self.bit {
            0 if mark => return false,
            1..=5 => self.word |= u8::from(mark) << (self.bit - 1),
            6 => return mark && self.append(),
            _ => {}
        }
        self.bit += 1;
        self.countdown = BIT_SAMPLES;
        false
    }

    fn append(&mut self) -> bool {
        let byte = match self.word {
            27 | 31 => {
                self.figures = self.word == 27;
                return false;
            }
            2 | 8 => b'\n',
            word if self.figures => FIGURES[usize::from(word)],
            word => LETTERS[usize::from(word)],
        };
        if byte < b' ' && (byte != b'\n' || self.text.is_empty() || self.text.back() == Some(&byte))
        {
            return false;
        }
        if self.text.is_full() {
            self.text.pop_front();
        }
        let _ = self.text.push_back(byte);
        true
    }

    pub fn text(&self) -> String<96> {
        self.text.iter().map(|&byte| char::from(byte)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn receives_weather_text_for_both_shifts_and_reversed_tones() {
        for (shift, offset, reverse) in [(85, 12.0, false), (450, -45.0, false), (450, 0.0, true)] {
            let mut decoder = Decoder::new(shift);
            let mut phase = 0.0;
            let mut tone = |mark: bool, count| {
                let sign = if mark ^ reverse { -1.0 } else { 1.0 };
                let frequency = CENTER_HZ as f32 + offset + sign * f32::from(shift) / 2.0;
                for _ in 0..count {
                    phase += core::f32::consts::TAU * frequency / RATE as f32;
                    decoder.push((12_000.0 * libm::sinf(phase)) as i16);
                }
            };
            tone(true, IDLE_SAMPLES + BIT_SAMPLES);
            // LTRS D W D SPACE FIGS 1 2 / = CR LF LTRS C Q.
            for word in [31u8, 9, 19, 9, 4, 27, 23, 19, 29, 30, 8, 2, 31, 14, 23] {
                tone(false, BIT_SAMPLES);
                for bit in 0..5 {
                    tone(word & (1 << bit) != 0, BIT_SAMPLES);
                }
                tone(true, BIT_SAMPLES * 3 / 2);
            }
            assert_eq!(decoder.text().as_str(), "DWD 12/=\nCQ", "{shift} Hz");
        }
    }
}
