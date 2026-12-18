//! Receive-only MF/HF DSC (ITU-R M.493, annex 1). The audio input is USB
//! at 12 ksps with the two tones centred at 1700 Hz.
use core::fmt::Write;
use heapless::String;

pub const CENTER_HZ: u32 = 1700;
pub const SAMPLE_RATE: u32 = 12_000;
const PHASES: usize = 10;
const SAMPLES_PER_PHASE: usize = SAMPLE_RATE as usize / 100 / PHASES;
const BAD: u8 = 255;
const MAX_SYMBOLS: usize = 76;
const MAX_WIRE_SYMBOLS: usize = 2 * MAX_SYMBOLS + 8;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Call {
    symbols: [u8; MAX_SYMBOLS],
    len: usize,
}

impl Call {
    /// Format once, followed by the body, EOS and the verified check character.
    pub fn symbols(&self) -> &[u8] {
        &self.symbols[..self.len]
    }

    pub fn text(&self) -> String<96> {
        let b = &self.symbols[..self.len - 2];
        let format = b[0];
        let to = matches!(format, 114 | 120 | 123).then(|| mmsi(&b[1..]));
        let at = if matches!(format, 102 | 114 | 120 | 123) {
            6
        } else {
            1
        };
        let alert = format == 112;
        let category = if alert { 112 } else { b[at] };
        let sender_at = at + usize::from(!alert);
        let from = mmsi(&b[sender_at..]);
        let fields = b.get(sender_at + 5..).unwrap_or_default();
        let command = fields.first().copied();
        let distress_ack = !alert && category == 112 && command == Some(110);
        let distress_relay = !alert && category == 112 && command == Some(112);
        let mut text = String::new();
        let heading = if alert {
            "DISTRESS ALERT"
        } else if distress_ack {
            "DISTRESS ACK"
        } else if distress_relay {
            "DISTRESS RELAY"
        } else if command == Some(118) {
            if self.symbols[self.len - 2] == 122 {
                "TEST ACK"
            } else {
                "TEST CALL"
            }
        } else {
            match (category, self.symbols[self.len - 2] == 122) {
                (112, _) => "DISTRESS CALL",
                (110, true) => "URGENCY ACK",
                (110, false) => "URGENCY CALL",
                (108, true) => "SAFETY ACK",
                (108, false) => "SAFETY CALL",
                (106, true) => "SHIP BUSINESS ACK",
                (106, false) => "SHIP BUSINESS",
                (_, true) => "ROUTINE ACK",
                (_, false) => "ROUTINE CALL",
            }
        };
        let _ = write!(text, "{heading}\nFROM {from}");
        if let Some(to) = to {
            let _ = write!(text, "\nTO   {to}");
        } else if !alert && !distress_ack && !distress_relay {
            let destination = if format == 116 {
                "ALL SHIPS"
            } else {
                "AREA CALL"
            };
            let _ = write!(text, "\n{destination}");
        }
        let distress = if alert {
            Some(fields)
        } else if distress_ack || distress_relay {
            if let Some(s) = fields.get(1..) {
                let ship = mmsi(s);
                let _ = write!(text, "\nSHIP {ship}");
            }
            fields.get(6..)
        } else {
            None
        };
        if let Some(f) = distress
            && let Some(nature) = f.first()
        {
            let nature = match nature {
                100 => "FIRE/EXPLOSION",
                101 => "FLOODING",
                102 => "COLLISION",
                103 => "GROUNDING",
                104 => "CAPSIZE RISK",
                105 => "SINKING",
                106 => "ADRIFT",
                108 => "ABANDON SHIP",
                109 => "PIRACY",
                110 => "MAN OVERBOARD",
                _ => "UNSPECIFIED",
            };
            let _ = write!(text, "\n{nature}");
            if let Some(position) = f.get(1..6).and_then(coordinates) {
                let _ = write!(text, "\n{position}");
            }
            if let Some(time) = f.get(6..8)
                && time[0] < 24
                && time[1] < 60
            {
                let _ = write!(text, "\n{:02}:{:02} UTC", time[0], time[1]);
            }
        }
        text
    }
}

fn mmsi(symbols: &[u8]) -> String<9> {
    let mut id = String::new();
    if let Some(p) = symbols.get(..5)
        && p.iter().all(|&pair| pair < 100)
        && p[4] % 10 == 0
    {
        let _ = write!(
            id,
            "{:02}{:02}{:02}{:02}{}",
            p[0],
            p[1],
            p[2],
            p[3],
            p[4] / 10
        );
    } else {
        let _ = id.push_str("UNKNOWN");
    }
    id
}

fn coordinates(p: &[u8]) -> Option<String<15>> {
    if p.iter().any(|&v| v >= 100) {
        return None;
    }
    let quadrant = p[0] / 10;
    let lat = p[0] % 10 * 10 + p[1] / 10;
    let lat_min = p[1] % 10 * 10 + p[2] / 10;
    let lon = u16::from(p[2] % 10) * 100 + u16::from(p[3]);
    let lon_min = p[4];
    if quadrant > 3 || lat > 90 || lat_min >= 60 || lon > 180 || lon_min >= 60 {
        return None;
    }
    let mut text = String::new();
    let ns = if quadrant & 2 == 0 { 'N' } else { 'S' };
    let ew = if quadrant & 1 == 0 { 'E' } else { 'W' };
    let _ = write!(text, "{lat:02} {lat_min:02}{ns} {lon:03} {lon_min:02}{ew}");
    Some(text)
}

fn symbol(word: u16) -> u8 {
    // Information arrives LSB first. The three check bits count zeros.
    let data = ((word >> 3) as u8).reverse_bits() >> 1;
    if (word & 7) as u32 == 7 - data.count_ones() {
        data
    } else {
        BAD
    }
}

fn resolve(a: u8, b: u8) -> u8 {
    if a == b || b == BAD {
        a
    } else if a == BAD {
        b
    } else {
        BAD
    }
}

struct Timing {
    word: u16,
    history: [u16; 64],
    head: usize,
    bit: u8,
    inverse: u16,
    wire: [u8; MAX_WIRE_SYMBOLS],
    len: usize,
}

impl Timing {
    const fn new() -> Self {
        Self {
            word: 0,
            history: [0; 64],
            head: 0,
            bit: 0,
            inverse: 0,
            wire: [BAD; MAX_WIRE_SYMBOLS],
            len: 0,
        }
    }

    fn past(&self, n: usize, polarity: u16) -> u8 {
        symbol(self.history[self.head.wrapping_sub(n) & 63] ^ polarity)
    }

    fn receive(&mut self, bit: bool) -> Option<Call> {
        self.word = ((self.word << 1) | u16::from(bit)) & 1023;
        self.head = (self.head + 1) & 63;
        self.history[self.head] = self.word;
        // A complete phasing sequence can replace a lock on a damaged frame.
        // Require stronger evidence for reacquisition than for an idle decoder.
        let required = if self.len == 0 { 2 } else { 3 };
        for polarity in [0, 1023] {
            if self.past(0, polarity) == 104
                && [105, 106, 107]
                    .into_iter()
                    .enumerate()
                    .filter(|&(i, expected)| self.past(20 * (i + 1), polarity) == expected)
                    .count()
                    >= required
            {
                // The last phasing word follows the two direct format copies.
                let start = [self.past(30, polarity), 105, self.past(10, polarity), 104];
                self.wire[..4].copy_from_slice(&start);
                self.inverse = polarity;
                self.len = 4;
                self.bit = 0;
                return None;
            }
        }
        if self.len == 0 {
            return None;
        }
        self.bit += 1;
        if self.bit < 10 {
            return None;
        }
        self.bit = 0;
        self.wire[self.len] = symbol(self.word ^ self.inverse);
        self.len += 1;
        let call = self.finish();
        if self.len == MAX_WIRE_SYMBOLS || call.is_some() {
            self.len = 0;
        }
        call
    }

    fn pair(&self, index: usize) -> u8 {
        let dx = 2 * index;
        resolve(self.wire[dx], self.wire[dx + 5])
    }

    fn finish(&self) -> Option<Call> {
        // Only check when the delayed copy of the possible ECC has arrived.
        if self.len < 26 || self.len % 2 != 0 {
            return None;
        }
        let eos_index = (self.len - 6) / 2 - 1;
        let eos = self.pair(eos_index);
        if !matches!(eos, 117 | 122 | 127) || eos_index >= MAX_SYMBOLS {
            return None;
        }
        let check = self.pair(eos_index + 1);
        let format = resolve(self.pair(0), self.pair(1));
        let min_body = match format {
            112 => 15,
            116 => 9,
            102 | 114 | 120 | 123 => 14,
            _ => return None,
        };
        if eos_index - 1 < min_body || check == BAD {
            return None;
        }
        let mut call = Call {
            symbols: [0; MAX_SYMBOLS],
            len: eos_index + 1,
        };
        call.symbols[0] = format;
        let mut xor = format ^ eos;
        // M.493 Table A1-4.7 fixes the seven unused fields of a safety test
        // call to 126. A fade can erase both copies of these symbols. Fill
        // only those fields and still require the transmitted ECC.
        let test_fillers = format == 120
            && eos_index == 21
            && matches!(eos, 117 | 122)
            && self.pair(7) == 108
            && self.pair(13) == 118;
        for i in 2..eos_index {
            let value = if test_fillers && i >= 14 {
                if [self.wire[2 * i], self.wire[2 * i + 5]]
                    .into_iter()
                    .any(|value| !matches!(value, BAD | 126))
                {
                    return None;
                }
                126
            } else {
                self.pair(i)
            };
            if value == BAD || matches!(value, 117 | 122 | 127) {
                return None;
            }
            call.symbols[i - 1] = value;
            xor ^= value;
        }
        if xor != check {
            return None;
        }
        call.symbols[eos_index - 1] = eos;
        call.symbols[eos_index] = check;
        Some(call)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    fn replay(
        decoder: &mut Decoder,
        body: &[u8],
        eos: u8,
        reverse: bool,
        corrupt: impl Fn(usize, u8) -> u8,
    ) -> std::vec::Vec<Call> {
        let check = body.iter().copied().fold(eos, |xor, value| xor ^ value);
        let mut direct = std::vec![body[0]];
        direct.extend_from_slice(body);
        direct.extend_from_slice(&[eos, check, eos, eos, eos]);
        let mut wire = std::vec![125; 12 + direct.len() * 2];
        for (i, phase) in (104..=111).rev().enumerate() {
            wire[2 * i + 1] = phase;
        }
        for (i, &v) in direct.iter().enumerate() {
            wire[12 + 2 * i] = corrupt(i, v);
            if let Some(delayed) = wire.get_mut(17 + 2 * i) {
                *delayed = corrupt(i, v);
            }
        }
        let mut calls = std::vec::Vec::new();
        let mut phase = 0.3;
        for value in wire {
            let check_bits = 7 - (value & 127).count_ones();
            let mut word = ((value & 127).reverse_bits() as u16 >> 1) << 3 | check_bits as u16;
            if value == BAD {
                word ^= 1;
            }
            for bit in (0..10).rev() {
                let mark = (word & (1 << bit) != 0) ^ reverse;
                let frequency = if mark { 1615.0 } else { 1785.0 };
                let increment = core::f32::consts::TAU * frequency / SAMPLE_RATE as f32;
                for _ in 0..SAMPLE_RATE / 100 {
                    if let Some(call) = decoder.push((libm::sinf(phase) * 12_000.0) as i16) {
                        calls.push(call);
                    }
                    phase = (phase + increment) % core::f32::consts::TAU;
                }
            }
        }
        calls
    }

    const SAFETY_TEST: [u8; 20] = [
        120, 0, 27, 11, 0, 10, 108, 35, 20, 3, 67, 50, 118, 126, 126, 126, 126, 126, 126, 126,
    ];

    #[test]
    fn checks_crc_and_reacquires_after_a_damaged_call() {
        let mut decoder = Decoder::default();
        let wrong_check = replay(&mut decoder, &SAFETY_TEST, 117, false, |i, value| {
            if i == 22 { value ^ 1 } else { value }
        });
        assert!(wrong_check.is_empty());
        let erased_sender = replay(&mut decoder, &SAFETY_TEST, 117, false, |i, value| {
            if i == 9 { BAD } else { value }
        });
        assert!(erased_sender.is_empty());
        let erased_filler = replay(&mut decoder, &SAFETY_TEST, 117, true, |i, value| {
            if i == 16 { BAD } else { value }
        });
        assert_eq!(erased_filler.len(), 1);
        assert_eq!(
            erased_filler[0].text(),
            "TEST CALL\nFROM 352003675\nTO   002711001"
        );
        assert_eq!(&erased_filler[0].symbols()[20..], &[117, 54]);
    }

    #[test]
    fn decodes_distress_position_and_event_time() {
        let alert = [112, 63, 60, 26, 91, 70, 100, 2, 61, 90, 56, 14, 9, 22, 109];
        let calls = replay(&mut Decoder::default(), &alert, 127, false, |_, value| {
            value
        });
        assert_eq!(calls.len(), 1);
        assert_eq!(
            calls[0].text(),
            "DISTRESS ALERT\nFROM 636026917\nFIRE/EXPLOSION\n26 19N 056 14E\n09:22 UTC",
        );
    }
}

/// A sliding one-bit matched filter is sampled at ten phases. Independent
/// timing hypotheses recover bursts without assuming a fixed audio phase.
pub struct Decoder {
    tones: [u32; 2],
    bucket: [f32; 4],
    history: [[f32; 4]; PHASES],
    sum: [f32; 4],
    timing: [Timing; PHASES],
    phase: usize,
    samples: u32,
    last: Option<(Call, u32)>,
}

impl Default for Decoder {
    fn default() -> Self {
        Self {
            tones: [0; 2],
            bucket: [0.0; 4],
            history: [[0.0; 4]; PHASES],
            sum: [0.0; 4],
            timing: [const { Timing::new() }; PHASES],
            phase: 0,
            samples: 0,
            last: None,
        }
    }
}

impl Decoder {
    pub fn push(&mut self, sample: i16) -> Option<Call> {
        use crate::dsp_tables::SINE;
        const INCREMENTS: [u32; 2] = [
            (((CENTER_HZ as u64 - 85) << 32) / SAMPLE_RATE as u64) as u32,
            (((CENTER_HZ as u64 + 85) << 32) / SAMPLE_RATE as u64) as u32,
        ];
        let pcm = f32::from(sample);
        for (i, phase) in self.tones.iter_mut().enumerate() {
            let p = (*phase >> 22) as usize;
            *phase = phase.wrapping_add(INCREMENTS[i]);
            self.bucket[2 * i] += pcm * f32::from(SINE[p]);
            self.bucket[2 * i + 1] += pcm * f32::from(SINE[(p + 256) & 1023]);
        }
        self.samples = self.samples.wrapping_add(1);
        if self.samples % SAMPLES_PER_PHASE as u32 != 0 {
            return None;
        }
        for i in 0..4 {
            self.sum[i] += self.bucket[i] - self.history[self.phase][i];
        }
        self.history[self.phase] = core::mem::take(&mut self.bucket);
        let [li, lq, hi, hq] = self.sum;
        let call = self.timing[self.phase].receive(li * li + lq * lq > hi * hi + hq * hq);
        self.phase = (self.phase + 1) % PHASES;
        let call = call?;
        if self.last.is_some_and(|(previous, at)| {
            self.samples.wrapping_sub(at) < SAMPLE_RATE / 5 && previous == call
        }) {
            return None;
        }
        self.last = Some((call, self.samples));
        Some(call)
    }
}
