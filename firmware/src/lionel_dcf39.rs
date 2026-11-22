//! DCF39/EFR 200-baud, 340 Hz FSK and FT1.2 telegram framing.
//! USB tuning 137.830 kHz places mark/space at 1000/1340 Hz.
const RATE: u32 = 12_000;
fn sine(phase: u32) -> f32 {
    f32::from(crate::dsp_tables::SINE[(phase >> 22) as usize]) / 32768.0
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Telegram {
    pub length: u8,
    pub bytes: [u8; 32],
}

impl Telegram {
    /// Decode the documented seven-byte EFR civil-time message. All frame
    /// checksum and parity checks must have completed before this is called.
    pub fn utc(self) -> Option<crate::lionel_dcf77::DateTime> {
        if self.length != 16 || self.bytes[5] != 0 || self.bytes[6] != 0 {
            return None;
        }
        let d = &self.bytes[7..14];
        if d[0] != 0
            || d[1] & 3 != 0
            || d[2] & 0xc0 != 0
            || d[3] & 0x60 != 0
            || d[5] & 0xf0 != 0
            || d[6] & 0x80 != 0
        {
            return None;
        }
        crate::lionel_dcf77::local_to_utc(
            crate::lionel_dcf77::DateTime {
                year: 2000 + u16::from(d[6]),
                month: d[5],
                day: d[4] & 31,
                weekday: d[4] >> 5,
                hour: d[3] & 31,
                minute: d[2],
                second: d[1] >> 2,
            },
            d[3] & 0x80 != 0,
        )
    }
}

/// FT1.2 receiver: validates duplicate length, framing and the modulo-256 checksum.
#[derive(Default)]
pub struct Framer {
    buffer: [u8; 32],
    len: usize,
    expected: usize,
    pub errors: u32,
}
impl Framer {
    pub fn push(&mut self, byte: u8) -> Option<Telegram> {
        if self.len == 0 {
            if byte == 0x68 {
                self.buffer[0] = byte;
                self.len = 1;
            }
            return None;
        }
        if self.len == self.buffer.len() {
            self.len = 0;
            self.errors += 1;
            return None;
        }
        self.buffer[self.len] = byte;
        self.len += 1;
        if self.len == 2 {
            self.expected = usize::from(byte) + 6;
            if !(9..=32).contains(&self.expected) {
                self.len = 0;
                self.errors += 1;
            }
        } else if (self.len == 3 && self.buffer[1] != byte) || (self.len == 4 && byte != 0x68) {
            self.len = 0;
            self.errors += 1;
        } else if self.len == self.expected {
            let count = self.len;
            self.len = 0;
            let sum = self.buffer[4..count - 2]
                .iter()
                .fold(0u8, |s, &n| s.wrapping_add(n));
            if byte == 0x16 && sum == self.buffer[count - 2] {
                return Some(Telegram {
                    length: count as u8,
                    bytes: self.buffer,
                });
            }
            self.errors += 1;
        }
        None
    }
}

pub struct Decoder {
    phase_mark: u32,
    phase_space: u32,
    mark_i: f32,
    mark_q: f32,
    space_i: f32,
    space_q: f32,
    high: bool,
    in_byte: bool,
    countdown: u8,
    bit: u8,
    value: u8,
    parity: bool,
    pub framing_errors: u32,
    pub packets: u32,
    pub framer: Framer,
}
impl Default for Decoder {
    fn default() -> Self {
        Self {
            phase_mark: 0,
            phase_space: 0,
            mark_i: 0.,
            mark_q: 0.,
            space_i: 0.,
            space_q: 0.,
            high: true,
            in_byte: false,
            countdown: 0,
            bit: 0,
            value: 0,
            parity: false,
            framing_errors: 0,
            packets: 0,
            framer: Framer::default(),
        }
    }
}
impl Decoder {
    /// Feed 12 ksample/s audio; return a fully checked telegram when available.
    pub fn push(&mut self, value: i16) -> Option<Telegram> {
        let x = f32::from(value) / 32768.0;
        self.phase_mark = self
            .phase_mark
            .wrapping_add(((1000u64 << 32) / u64::from(RATE)) as u32);
        self.phase_space = self
            .phase_space
            .wrapping_add(((1340u64 << 32) / u64::from(RATE)) as u32);
        let alpha = 0.08;
        self.mark_i += alpha * (x * sine(self.phase_mark.wrapping_add(1 << 30)) - self.mark_i);
        self.mark_q += alpha * (x * sine(self.phase_mark) - self.mark_q);
        self.space_i += alpha * (x * sine(self.phase_space.wrapping_add(1 << 30)) - self.space_i);
        self.space_q += alpha * (x * sine(self.phase_space) - self.space_q);
        let mark = self.mark_i * self.mark_i + self.mark_q * self.mark_q;
        let space = self.space_i * self.space_i + self.space_q * self.space_q;
        let old = self.high;
        if mark > space * 1.15 {
            self.high = true;
        } else if space > mark * 1.15 {
            self.high = false;
        }
        if !self.in_byte {
            if old && !self.high {
                self.in_byte = true;
                self.countdown = 30;
                self.bit = 0;
                self.value = 0;
                self.parity = false;
            }
            return None;
        }
        self.countdown -= 1;
        if self.countdown != 0 {
            return None;
        }
        self.countdown = 60;
        match self.bit {
            0 => {
                if self.high {
                    self.in_byte = false;
                }
            } // start bit
            1..=8 => {
                if self.high {
                    self.value |= 1 << (self.bit - 1);
                    self.parity = !self.parity;
                }
            }
            9 => {
                if self.high {
                    self.parity = !self.parity;
                }
            }
            10 => {
                self.in_byte = false;
                if !self.high || self.parity {
                    self.framing_errors += 1;
                } else if let Some(frame) = self.framer.push(self.value) {
                    self.packets += 1;
                    return Some(frame);
                }
            }
            _ => unreachable!(),
        }
        self.bit += 1;
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn decodes_recorded_efr_time_with_validated_calendar() {
        let bytes = [
            0x68, 0x0a, 0x0a, 0x68, 0xd7, 0, 0, 0, 0x08, 0x05, 0x15, 0xf0, 0x01, 0x16, 0, 0x16,
        ];
        let mut f = Framer::default();
        let mut frame = None;
        for b in bytes {
            frame = f.push(b).or(frame);
        }
        assert_eq!(
            frame.unwrap().utc(),
            Some(crate::lionel_dcf77::DateTime {
                year: 2022,
                month: 1,
                day: 16,
                weekday: 7,
                hour: 20,
                minute: 5,
                second: 2
            })
        );
    }
    #[test]
    fn validates_ft12_checksum_and_lengths() {
        let mut f = Framer::default();
        let data = [0x68, 3, 3, 0x68, 0x07, 0, 0, 0x07, 0x16];
        let mut result = None;
        for b in data {
            result = f.push(b).or(result);
        }
        assert_eq!(result.unwrap().bytes[..9], data);
        let mut bad = data;
        bad[7] ^= 1;
        for b in bad {
            assert!(f.push(b).is_none());
        }
        assert_eq!(f.errors, 1);
    }
    #[test]
    fn recovers_fsk_and_checks_a_complete_telegram() {
        let bytes: [u8; 9] = [0x68, 3, 3, 0x68, 0x07, 0, 0, 0x07, 0x16];
        let mut bits: heapless::Vec<bool, 256> = heapless::Vec::new();
        for _ in 0..20 {
            bits.push(true).unwrap();
        }
        for byte in bytes {
            bits.push(false).unwrap();
            for i in 0..8 {
                bits.push(byte & (1 << i) != 0).unwrap();
            }
            bits.push(byte.count_ones() % 2 != 0).unwrap();
            bits.push(true).unwrap();
        }
        for _ in 0..4 {
            bits.push(true).unwrap();
        }
        let mut d = Decoder::default();
        let mut phase = 0f32;
        let mut out = None;
        for bit in bits {
            for _ in 0..60 {
                phase += core::f32::consts::TAU * (if bit { 1000.0 } else { 1340.0 }) / 12000.0;
                let s = (libm::sinf(phase) * 15000.0) as i16;
                out = d.push(s).or(out);
            }
        }
        assert_eq!(out.unwrap().bytes[..9], bytes);
    }
}
