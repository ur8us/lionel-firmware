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

// Integrate each pair of quadrature tones over one entire 200-baud bit.
// Twelve staggered symbol clocks acquire independently, without a noise edge
// committing all following bytes to the wrong sampling instant.
const PHASES: usize = 12;
const CHUNK: u8 = (RATE / 200 / PHASES as u32) as u8;

#[derive(Default)]
struct SymbolClock {
    bits: u16,
    until_byte: u8,
    framer: Framer,
}

impl SymbolClock {
    fn push(&mut self, mark: bool, uart_errors: &mut u32) -> Option<Telegram> {
        self.bits = (self.bits >> 1) | (u16::from(mark) << 10);
        if self.until_byte > 0 {
            self.until_byte -= 1;
            if self.until_byte > 0 {
                return None;
            }
        }
        if self.framer.len != 0 && self.bits & 1 != 0 {
            return None;
        }
        let byte = (self.bits >> 1) as u8;
        let valid =
            self.bits & 0x401 == 0x400 && ((self.bits >> 1) & 0x1ff).count_ones().is_multiple_of(2);
        if !valid {
            if self.framer.len > 0 {
                *uart_errors = uart_errors.saturating_add(1);
                self.framer.len = 0;
            }
            return None;
        }
        let frame = self.framer.push(byte);
        if self.framer.len > 0 {
            self.until_byte = 11;
        } else if frame.is_none() && byte == 0x68 {
            // A false header can end just as a genuine header arrives.
            self.framer.push(byte);
            self.until_byte = 11;
        }
        frame
    }
}

// A space lasts 6.7 cycles and a mark lasts exactly five. Accumulate the
// phase-corrected tone projections across seven bits. The maximum energy
// for each possible middle bit gives a decision independent of carrier phase.
const WINDOW: usize = 7;
type Pair = [f32; 2];

fn rotate([x, y]: Pair, [c, s]: Pair) -> Pair {
    [x * c - y * s, x * s + y * c]
}

#[derive(Default)]
struct CoherentClock {
    history: [[Pair; 2]; WINDOW],
    uart: SymbolClock,
}

impl CoherentClock {
    fn decide(&mut self, tones: [Pair; 2]) -> bool {
        self.history.rotate_left(1);
        self.history[WINDOW - 1] = tones;
        let mut peaks = [0.0; 2];
        Self::paths(&self.history, [0.0, 0.0], 0, &mut peaks);
        peaks[1] > peaks[0]
    }

    fn paths(bits: &[[Pair; 2]], sum: Pair, middle: usize, best: &mut Pair) {
        let Some((tones, tail)) = bits.split_first() else {
            best[middle] = best[middle].max(sum[0] * sum[0] + sum[1] * sum[1]);
            return;
        };
        for (bit, tone) in tones.iter().enumerate() {
            let v = [sum[0] + tone[0], sum[1] + tone[1]];
            // Express the accumulated sum in the next bit's reference frame.
            let v = if bit == 0 {
                rotate(v, [-0.309016994, -0.951056516])
            } else {
                v
            };
            Self::paths(
                tail,
                v,
                if bits.len() == WINDOW / 2 + 1 {
                    bit
                } else {
                    middle
                },
                best,
            );
        }
    }
}

#[derive(Default)]
pub struct Decoder {
    phase_mark: u32,
    phase_space: u32,
    chunks: [[f32; 4]; PHASES],
    partial: [f32; 4],
    samples: u8,
    clock: usize,
    clocks: [SymbolClock; PHASES],
    coherent: [CoherentClock; PHASES],
    duplicate_window: u8,
    pub framing_errors: u32,
    pub frame_errors: u32,
    pub packets: u32,
}

impl Decoder {
    /// Feed 12 ksample/s audio; return a fully checked telegram when available.
    pub fn push(&mut self, value: i16) -> Option<Telegram> {
        self.phase_mark = self
            .phase_mark
            .wrapping_add(((1000u64 << 32) / u64::from(RATE)) as u32);
        self.phase_space = self
            .phase_space
            .wrapping_add(((1340u64 << 32) / u64::from(RATE)) as u32);
        let x = f32::from(value);
        for (sum, phase) in self.partial.iter_mut().zip([
            self.phase_mark.wrapping_add(1 << 30),
            self.phase_mark,
            self.phase_space.wrapping_add(1 << 30),
            self.phase_space,
        ]) {
            *sum += x * sine(phase);
        }
        self.samples += 1;
        if self.samples < CHUNK {
            return None;
        }
        self.samples = 0;
        self.chunks[self.clock] = core::mem::take(&mut self.partial);
        // Sum the short history afresh to avoid long-term floating point drift.
        let mut v = [0.0; 4];
        for chunk in &self.chunks {
            for (sum, x) in v.iter_mut().zip(chunk) {
                *sum += x;
            }
        }
        let mark = v[0] * v[0] + v[1] * v[1] > v[2] * v[2] + v[3] * v[3];
        let decoder = &mut self.clocks[self.clock];
        let errors = decoder.framer.errors;
        let frame = decoder.push(mark, &mut self.framing_errors);
        self.frame_errors = self
            .frame_errors
            .saturating_add(decoder.framer.errors - errors);
        let referenced = |real, imag: f32, phase: u32, hz: u64| {
            let step = ((hz << 32) / u64::from(RATE)) as u32;
            let phase = phase.wrapping_sub(step.wrapping_mul(RATE / 200 - 1));
            rotate(
                [real, -imag],
                [sine(phase.wrapping_add(1 << 30)), sine(phase)],
            )
        };
        let clock = &mut self.coherent[self.clock];
        let decision = clock.decide([
            referenced(v[2], v[3], self.phase_space, 1340),
            referenced(v[0], v[1], self.phase_mark, 1000),
        ]);
        let errors = clock.uart.framer.errors;
        let coherent = clock.uart.push(decision, &mut self.framing_errors);
        self.frame_errors = self
            .frame_errors
            .saturating_add(clock.uart.framer.errors - errors);
        let frame = frame.or(coherent);
        self.clock = (self.clock + 1) % PHASES;
        self.duplicate_window = self.duplicate_window.saturating_sub(1);
        if frame.is_some() && self.duplicate_window == 0 {
            self.duplicate_window = PHASES as u8 * (WINDOW as u8 / 2 + 2);
            self.packets = self.packets.saturating_add(1);
            return frame;
        }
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
        for (index, byte) in bytes.into_iter().enumerate() {
            for _ in 0..index % 3 {
                bits.push(true).unwrap();
            }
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
        assert_eq!(d.packets, 1);
    }
}
