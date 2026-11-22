//! Streaming Morse decoder for the receiver's CW audio.
use heapless::String;

pub struct Decoder {
    amplitude: f32,
    peak: f32,
    keyed: bool,
    duration: u32,
    dot: u32,
    code: u16,
    text: String<96>,
    character_sent: bool,
    word_sent: bool,
}

impl Default for Decoder {
    fn default() -> Self {
        Self {
            amplitude: 0.0,
            peak: 0.0,
            keyed: false,
            duration: 0,
            dot: 720, // 20 words per minute at 12 kHz
            code: 1,
            text: String::new(),
            character_sent: false,
            word_sent: false,
        }
    }
}

impl Decoder {
    fn append(&mut self, ch: char) {
        if self.text.len() >= 94 {
            self.text.clear();
        }
        let _ = self.text.push(ch);
    }

    fn character(&mut self) {
        let ch = match self.code {
            2 => 'E',
            3 => 'T',
            4 => 'I',
            5 => 'A',
            6 => 'N',
            7 => 'M',
            8 => 'S',
            9 => 'U',
            10 => 'R',
            11 => 'W',
            12 => 'D',
            13 => 'K',
            14 => 'G',
            15 => 'O',
            16 => 'H',
            17 => 'V',
            18 => 'F',
            20 => 'L',
            22 => 'P',
            23 => 'J',
            24 => 'B',
            25 => 'X',
            26 => 'C',
            27 => 'Y',
            28 => 'Z',
            29 => 'Q',
            32 => '5',
            33 => '4',
            35 => '3',
            39 => '2',
            47 => '1',
            48 => '6',
            56 => '7',
            60 => '8',
            62 => '9',
            63 => '0',
            _ => '?',
        };
        if self.code != 1 {
            self.append(ch);
        }
        self.code = 1;
    }

    pub fn push(&mut self, sample: i16) -> bool {
        let value = (sample as f32).abs();
        self.amplitude += 0.008 * (value - self.amplitude);
        self.peak = (self.peak * 0.99996).max(self.amplitude);
        let on = self.amplitude > (self.peak * if self.keyed { 0.25 } else { 0.4 }).max(100.0);
        self.duration = self.duration.saturating_add(1);
        let mut changed = false;
        if on != self.keyed {
            if self.keyed {
                if self.duration > self.dot / 4 {
                    let dash = self.duration > self.dot * 2;
                    self.code = (self.code << 1 | u16::from(dash)).min(127);
                    let estimate = if dash {
                        self.duration / 3
                    } else {
                        self.duration
                    };
                    self.dot = ((self.dot * 7 + estimate) / 8).clamp(240, 4800);
                }
                self.character_sent = false;
                self.word_sent = false;
            }
            self.duration = 0;
            self.keyed = on;
        }
        if !self.keyed && !self.character_sent && self.duration > self.dot * 2 {
            self.character();
            self.character_sent = true;
            changed = true;
        }
        if !self.keyed && self.character_sent && !self.word_sent && self.duration > self.dot * 6 {
            if !self.text.is_empty() && !self.text.ends_with(' ') {
                self.append(' ');
                changed = true;
            }
            self.word_sent = true;
        }
        changed
    }

    pub fn text(&self) -> &str {
        &self.text
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn decodes_sos() {
        let mut decoder = Decoder::default();
        let mut sample = 0usize;
        let mut tone = |on: bool, duration: usize| {
            for _ in 0..duration {
                let value = if on && sample % 17 < 8 {
                    12_000
                } else if on {
                    -12_000
                } else {
                    0
                };
                decoder.push(value);
                sample += 1;
            }
        };
        for (i, duration) in [720, 720, 720, 2160, 2160, 2160, 720, 720, 720]
            .into_iter()
            .enumerate()
        {
            tone(true, duration);
            tone(false, if i == 2 || i == 5 { 2160 } else { 720 });
        }
        tone(false, 6000);
        assert_eq!(decoder.text().trim(), "SOS");
    }
}
