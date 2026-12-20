//! 50-baud ITA2 reception for the Pinneberg weather broadcasts.
use heapless::{Deque, String};

pub const CENTER_HZ: u32 = 1500;
const RATE: u32 = 12_000;
const BIT_SAMPLES: u16 = (RATE / 50) as u16;
const IDLE_SAMPLES: u16 = 20 * BIT_SAMPLES;
const LETTERS: &[u8; 32] = b"\0E\nA SIU\rDRJNFCKTZLWHYPQOBG\0MXV\0";
const FIGURES: &[u8; 32] = b"\x003\n- '87\r\x004\x07,!:(5+)2\x006019? \x00./=\x00";

// Integrate 2 ms at a time. Six adjacent blocks cover 60% of a bit,
// close to one full beat between DDH47's 85 Hz spaced tones.
const HOP: u16 = BIT_SAMPLES / 10;
const BLOCKS: usize = 6;
const PER_HZ: f32 = 4294967296.0 / RATE as f32;

#[derive(Clone, Copy, Default)]
struct Iq {
    i: f32,
    q: f32,
}

impl Iq {
    fn energy(self) -> f32 {
        self.i * self.i + self.q * self.q
    }

    fn add(&mut self, z: Self) {
        self.i += z.i;
        self.q += z.q;
    }
}

struct Tone {
    phase: u32,
    increment: u32,
    current: Iq,
    blocks: [Iq; BLOCKS],
}

impl Tone {
    fn new(frequency_half_hz: u32) -> Self {
        Self {
            phase: 0,
            increment: ((u64::from(frequency_half_hz) << 32) / u64::from(2 * RATE)) as u32,
            current: Iq::default(),
            blocks: [Iq::default(); BLOCKS],
        }
    }

    fn push(&mut self, pcm: f32, correction: i32) {
        use crate::dsp_tables::SINE;
        let phase = (self.phase >> 22) as usize;
        self.phase = self
            .phase
            .wrapping_add(self.increment.wrapping_add_signed(correction));
        self.current.i += pcm * f32::from(SINE[(phase + 256) & 1023]);
        self.current.q += pcm * f32::from(SINE[phase]);
    }

    fn finish(&mut self) -> f32 {
        self.blocks.rotate_left(1);
        self.blocks[BLOCKS - 1] = core::mem::take(&mut self.current);
        let mut sum = Iq::default();
        for z in self.blocks {
            sum.add(z);
        }
        sum.energy()
    }

    // The rotation between adjacent integrations estimates the residual
    // carrier offset. A short lag extends the capture range on 450 Hz FSK.
    fn residual(&self, len: usize, floor: f32) -> Option<(f32, f32)> {
        let mut a = Iq::default();
        let mut b = Iq::default();
        for i in 0..len {
            a.add(self.blocks[BLOCKS - 2 * len + i]);
            b.add(self.blocks[BLOCKS - len + i]);
        }
        let power = a.energy().min(b.energy());
        if power <= floor {
            return None;
        }
        let angle = libm::atan2f(b.i * a.q - b.q * a.i, b.i * a.i + b.q * a.q);
        Some((
            power,
            angle * RATE as f32 / (core::f32::consts::TAU * f32::from(HOP) * len as f32),
        ))
    }
}

pub struct Decoder {
    low: Tone,
    high: Tone,
    samples: u16,
    energy: [f32; BLOCKS],
    offset: f32,
    correction: i32,
    wide: bool,
    dry: u16,
    low_tone: bool,
    mark_low: bool,
    idle_samples: u16,
    countdown: u16,
    bit: u8,
    word: u8,
    reliable: u8,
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
            samples: 0,
            energy: [0.; BLOCKS],
            offset: 0.,
            correction: 0,
            wide: shift_hz == 450,
            dry: 0,
            low_tone: true,
            mark_low: true,
            idle_samples: 0,
            countdown: 0,
            bit: 0,
            word: 0,
            reliable: 0,
            figures: false,
            text: Deque::new(),
        }
    }

    /// Return true when the rolling text changes. A long idle tone can
    /// establish polarity since it lasts longer than any ITA2 character.
    pub fn push(&mut self, pcm: i16) -> bool {
        let x = f32::from(pcm);
        self.low.push(x / 32768., self.correction);
        self.high.push(x / 32768., self.correction);
        self.energy[BLOCKS - 1] += x * x;
        self.samples += 1;
        if self.samples < HOP {
            return false;
        }
        self.samples = 0;
        let low = self.low.finish();
        let high = self.high.finish();
        let total = self.energy.iter().sum::<f32>().max(1.);
        self.energy.rotate_left(1);
        self.energy[BLOCKS - 1] = 0.;
        let strong = low.max(high) > 0.018 * total * BLOCKS as f32 * f32::from(HOP);
        let previous = self.low_tone;
        if low > 1.5 * high {
            self.low_tone = true;
        } else if high > 1.5 * low {
            self.low_tone = false;
        }
        let clear = strong && low.max(high) > 1.5 * low.min(high);
        if strong && self.low_tone == previous {
            self.idle_samples = self.idle_samples.saturating_add(HOP);
            if self.idle_samples == IDLE_SAMPLES {
                self.mark_low = self.low_tone;
                self.countdown = 0;
            }
        } else {
            self.idle_samples = 0;
        }
        if strong {
            self.dry = 0;
        } else {
            self.dry = self.dry.saturating_add(HOP);
            if self.dry == IDLE_SAMPLES {
                self.offset = 0.;
                self.correction = 0;
            }
        }
        // Acquire on either tone, then follow slow drift with one correction
        // for the pair. Ignore transitions and do not chase broadband noise.
        let len = if self.wide { 2 } else { 3 };
        if self.idle_samples >= 4 * HOP || self.wide && !strong {
            let floor = total * f32::from(HOP) * (len * len) as f32 * 0.009;
            let a = self.low.residual(len, floor);
            let b = self.high.residual(len, floor);
            let error = match (a, b) {
                (Some((p, e)), Some((q, _))) if p > 2. * q => Some(e),
                (Some((p, _)), Some((q, e))) if q > 2. * p => Some(e),
                (Some((_, e)), None) | (None, Some((_, e))) => Some(e),
                _ => None,
            };
            if let Some(error) = error {
                let max = if self.wide { 115. } else { 39. };
                let gain = if self.idle_samples > BIT_SAMPLES || !strong {
                    0.09
                } else {
                    0.015
                };
                self.offset = (self.offset + gain * error).clamp(-max, max);
                self.correction = (self.offset * PER_HZ) as i32;
            }
        }
        let mark = self.low_tone == self.mark_low;
        if self.countdown == 0 {
            if previous == self.mark_low && !mark && self.dry < BIT_SAMPLES {
                self.countdown = BIT_SAMPLES / 2;
                self.bit = 0;
                self.word = 0;
                self.reliable = 0;
            }
            return false;
        }
        self.countdown -= HOP;
        // Require strong framing and a majority of confident data bits.
        // One dip below the threshold must not abort the whole character.
        if self.countdown != 0 || ((self.bit == 0 || self.bit == 6) && !clear) {
            return false;
        }
        match self.bit {
            0 if mark => return false,
            1..=5 => {
                self.reliable += u8::from(clear);
                self.word |= u8::from(mark) << (self.bit - 1);
            }
            6 => return mark && self.reliable >= 3 && self.append(),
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
    fn weather(shift: u16, offset: f32, drift: f32, reverse: bool, noise: f32) -> String<96> {
        let mut d = Decoder::new(shift);
        let mut phase = 0.0;
        let mut n = 0;
        let mut seed = 76281u32;
        let mut feed = |mark: bool, samples| {
            let sign = if mark ^ reverse { -1.0 } else { 1.0 };
            for _ in 0..samples {
                let hz = 1500. + offset + drift * n as f32 / 12_000. + sign * f32::from(shift) / 2.;
                phase = (phase + core::f32::consts::TAU * hz / 12_000.) % core::f32::consts::TAU;
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let random = f32::from((seed >> 16) as i16) / 32768.;
                d.push((libm::sinf(phase) * 3500.0 + noise * random) as i16);
                n += 1;
            }
        };
        feed(true, IDLE_SAMPLES + 3 * BIT_SAMPLES);
        for word in [31u8, 9, 19, 9, 4, 27, 23, 19, 29, 30, 8, 2, 31, 14, 23] {
            feed(false, BIT_SAMPLES);
            for bit in 0..5 {
                feed(word & (1 << bit) != 0, BIT_SAMPLES);
            }
            feed(true, BIT_SAMPLES * 3 / 2);
        }
        d.text()
    }

    #[test]
    fn tracks_offset_and_drift_for_both_polarities() {
        // With identical noise and timing, require almost every complete
        // weather line, including the letters/figures transitions.
        for shift in [85, 450] {
            for noise in [0., 5000., 8500.] {
                let mut ok = 0;
                for offset in [-1., -0.5, 0., 0.5, 1.] {
                    for reverse in [false, true] {
                        for rate in [-4., 4.] {
                            let s = weather(
                                shift,
                                offset * if shift == 85 { 32. } else { 100. },
                                rate,
                                reverse,
                                noise,
                            );
                            ok += usize::from(s == "DWD 12/=\nCQ");
                        }
                    }
                }
                assert!(ok >= 18, "{shift} Hz shift, noise {noise}, {ok}/20");
            }
        }
    }

    #[test]
    fn broadband_noise_does_not_print_text() {
        for shift in [85, 450] {
            let mut d = Decoder::new(shift);
            let mut seed = 3782u32;
            for _ in 0..1_200_000 {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                d.push(((seed >> 16) as i16) / 4);
            }
            assert!(d.text().is_empty(), "{shift} Hz: {}", d.text());
        }
    }
}
