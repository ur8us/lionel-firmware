//! DCF77 AM time-code validation and streaming pulse-width receiver.
//! Input is the carrier envelope, before AM DC removal or speaker gain.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct DateTime {
    pub year: u16,
    pub month: u8,
    pub day: u8,
    pub weekday: u8, // Monday = 1
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
}

impl DateTime {
    /// Monotonic UTC minute number for successive-frame checks (2000..2099).
    pub fn minute_number(self) -> Option<u32> {
        if !(2000..=2099).contains(&self.year)
            || self.month == 0
            || self.month > 12
            || self.day == 0
            || self.day > month_days(self.year, self.month)
            || self.hour > 23
            || self.minute > 59
        {
            return None;
        }
        let mut days = 0u32;
        for y in 2000..self.year {
            days += if leap(y) { 366 } else { 365 };
        }
        for m in 1..self.month {
            days += u32::from(month_days(self.year, m));
        }
        days += u32::from(self.day - 1);
        Some((days * 24 + u32::from(self.hour)) * 60 + u32::from(self.minute))
    }
}

fn leap(year: u16) -> bool {
    year % 4 == 0 && (year % 100 != 0 || year % 400 == 0)
}
pub(crate) fn month_days(year: u16, month: u8) -> u8 {
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if leap(year) => 29,
        2 => 28,
        _ => 0,
    }
}
fn number(bits: &[bool; 59], start: usize, weights: &[u8]) -> u8 {
    weights
        .iter()
        .enumerate()
        .filter(|(n, _)| bits[start + n])
        .map(|(_, w)| *w)
        .sum()
}
fn parity(bits: &[bool; 59], range: core::ops::RangeInclusive<usize>) -> bool {
    range.filter(|&n| bits[n]).count() % 2 == 0
}
/// Validate a complete 59-bit telegram and convert CET/CEST to UTC.
/// The encoded time is the minute beginning at the following minute marker.
pub fn decode(bits: &[bool; 59]) -> Option<DateTime> {
    if bits[0]
        || !bits[20]
        || bits[17] == bits[18]
        || bits[19]
        || !parity(bits, 21..=28)
        || !parity(bits, 29..=35)
        || !parity(bits, 36..=58)
    {
        return None;
    }
    let minute = number(bits, 21, &[1, 2, 4, 8, 10, 20, 40]);
    let hour = number(bits, 29, &[1, 2, 4, 8, 10, 20]);
    let day = number(bits, 36, &[1, 2, 4, 8, 10, 20]);
    let weekday = number(bits, 42, &[1, 2, 4]);
    let month = number(bits, 45, &[1, 2, 4, 8, 10]);
    let year = 2000 + u16::from(number(bits, 50, &[1, 2, 4, 8, 10, 20, 40, 80]));
    // Reject illegal BCD nibbles even if their weighted sum is in range.
    for (start, len) in [(21, 4), (29, 4), (36, 4), (45, 4), (50, 4), (54, 4)] {
        if number(bits, start, &[1, 2, 4, 8][..len]) > 9 {
            return None;
        }
    }
    local_to_utc(
        DateTime {
            year,
            month,
            day,
            weekday,
            hour,
            minute,
            second: 0,
        },
        bits[17],
    )
}

/// Validate a CET/CEST calendar and convert it to UTC.
pub fn local_to_utc(local: DateTime, summer: bool) -> Option<DateTime> {
    let DateTime {
        mut year,
        mut month,
        mut day,
        mut weekday,
        hour,
        minute,
        second,
    } = local;
    if minute > 59
        || second > 59
        || hour > 23
        || day == 0
        || day > month_days(year, month)
        || !(1..=7).contains(&weekday)
    {
        return None;
    }
    let (mut y, m) = (i32::from(year), i32::from(month));
    let table = [0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4];
    if m < 3 {
        y -= 1;
    }
    let sunday_zero =
        (y + y / 4 - y / 100 + y / 400 + table[(m - 1) as usize] + i32::from(day)) % 7;
    if weekday
        != if sunday_zero == 0 {
            7
        } else {
            sunday_zero as u8
        }
    {
        return None;
    }
    let offset = if summer { 2 } else { 1 };
    let utc_hour = (hour + 24 - offset) % 24;
    if hour < offset {
        weekday = if weekday == 1 { 7 } else { weekday - 1 };
        if day == 1 {
            if month == 1 {
                month = 12;
                year = year.checked_sub(1)?;
            } else {
                month -= 1;
            }
            day = month_days(year, month);
        } else {
            day -= 1;
        }
    }
    Some(DateTime {
        year,
        month,
        day,
        weekday,
        hour: utc_hour,
        minute,
        second,
    })
}

/// Envelope detector is sampled at 12 kHz and integrates into 10 ms bins.
/// Only a fully synchronized, parity-checked telegram produces a time.
pub struct Decoder {
    sum: u32,
    samples: u16,
    baseline: f32,
    ticks: u32,
    last_start: Option<u32>,
    low_start: Option<u32>,
    synchronized: bool,
    bits: [bool; 59],
    bit_count: usize,
    pub packets: u32,
    pub errors: u32,
}
impl Default for Decoder {
    fn default() -> Self {
        Self {
            sum: 0,
            samples: 0,
            baseline: 0.0,
            ticks: 0,
            last_start: None,
            low_start: None,
            synchronized: false,
            bits: [false; 59],
            bit_count: 0,
            packets: 0,
            errors: 0,
        }
    }
}
impl Decoder {
    pub fn push(&mut self, envelope: i16) -> Option<DateTime> {
        self.sum += envelope.max(0) as u32;
        self.samples += 1;
        if self.samples < 120 {
            return None;
        }
        let level = self.sum as f32 / f32::from(self.samples);
        self.sum = 0;
        self.samples = 0;
        self.ticks = self.ticks.wrapping_add(1);
        if self.baseline == 0.0 && level > 20.0 {
            self.baseline = level;
        }
        if self.baseline < 20.0 {
            return None;
        }
        let low = level < self.baseline * 0.65;
        if !low {
            self.baseline += 0.01 * (level - self.baseline);
        }
        let mut output = None;
        if low && self.low_start.is_none() {
            let gap = self.last_start.map(|start| self.ticks.wrapping_sub(start));
            if let Some(gap) = gap {
                if (170..=230).contains(&gap) {
                    if self.synchronized && self.bit_count == 59 {
                        output = decode(&self.bits);
                        if output.is_some() {
                            self.packets = self.packets.saturating_add(1);
                        } else {
                            self.errors = self.errors.saturating_add(1);
                        }
                    }
                    self.bit_count = 0;
                    self.synchronized = true;
                } else if !(80..=120).contains(&gap) {
                    self.synchronized = false;
                    self.bit_count = 0;
                    self.errors = self.errors.saturating_add(1);
                }
            }
            self.low_start = Some(self.ticks);
            self.last_start = Some(self.ticks);
        } else if !low && let Some(start) = self.low_start.take() {
            let width = self.ticks.wrapping_sub(start);
            let bit = match width {
                6..=14 => Some(false),
                16..=26 => Some(true),
                _ => None,
            };
            if self.synchronized {
                if let Some(bit) = bit.filter(|_| self.bit_count < 59) {
                    self.bits[self.bit_count] = bit;
                    self.bit_count += 1;
                } else {
                    self.synchronized = false;
                    self.bit_count = 0;
                    self.errors = self.errors.saturating_add(1);
                }
            }
        }
        output
    }
    pub fn bit_count(&self) -> usize {
        self.bit_count
    }
    pub fn synchronized(&self) -> bool {
        self.synchronized
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn set(bits: &mut [bool; 59], start: usize, weights: &[u8], n: u8) {
        let mut n = n;
        for (i, &w) in weights.iter().enumerate().rev() {
            if n >= w {
                bits[start + i] = true;
                n -= w;
            }
        }
        assert_eq!(n, 0);
    }
    fn frame() -> [bool; 59] {
        let mut b = [false; 59];
        b[18] = true;
        b[20] = true;
        set(&mut b, 21, &[1, 2, 4, 8, 10, 20, 40], 34);
        set(&mut b, 29, &[1, 2, 4, 8, 10, 20], 1);
        set(&mut b, 36, &[1, 2, 4, 8, 10, 20], 1);
        set(&mut b, 42, &[1, 2, 4], 3);
        set(&mut b, 45, &[1, 2, 4, 8, 10], 1);
        set(&mut b, 50, &[1, 2, 4, 8, 10, 20, 40, 80], 25);
        for (start, end, p) in [(21, 27, 28), (29, 34, 35), (36, 57, 58)] {
            b[p] = (start..=end).filter(|&i| b[i]).count() % 2 != 0;
        }
        b
    }
    #[test]
    fn checks_parity_and_converts_previous_day() {
        let b = frame();
        assert_eq!(
            decode(&b),
            Some(DateTime {
                year: 2025,
                month: 1,
                day: 1,
                weekday: 3,
                hour: 0,
                minute: 34,
                second: 0
            })
        );
        let mut bad = b;
        bad[21] = !bad[21];
        assert_eq!(decode(&bad), None);
        bad = b;
        bad[17] = true;
        assert_eq!(decode(&bad), None);
    }
    #[test]
    fn decodes_synthetic_two_minute_envelope() {
        let b = frame();
        let mut d = Decoder::default();
        let mut found = None;
        // One minute establishes the missing-pulse marker, the next carries the frame.
        for second in 0..=120 {
            let position = second % 60;
            let bit = if second < 60 {
                false
            } else {
                b[position.min(58)]
            };
            let low = if position == 59 {
                0
            } else if bit {
                20
            } else {
                10
            };
            for tick in 0..100 {
                for _ in 0..120 {
                    if let Some(t) = d.push(if tick < low { 4000 } else { 16000 }) {
                        found = Some(t);
                    }
                }
            }
        }
        assert_eq!(found, decode(&b));
        assert_eq!(d.packets, 1);
    }

    #[test]
    fn als162_phase_code_survives_discriminator_offset_and_noise() {
        let bits = frame();
        let mut phase = crate::lionel_als162::PhasePulse::default();
        let mut decoder = Decoder::default();
        let mut found = None;
        for second in 57..=120 {
            let position = second % 60;
            let duration = match position {
                59 => 0,
                position if second >= 60 && bits[position] => 2400,
                _ => 1200,
            };
            for sample in 0..12_000 {
                // The 25/50/25 ms phase slopes produce ±6.37 Hz deviation.
                let slope = if sample < duration {
                    if (300..900).contains(&((sample + 31) % 1200)) { -83 } else { 83 }
                } else {
                    0
                };
                let noise = (sample * 997 % 131) as i16 - 65;
                let envelope = phase.envelope(420 + slope + noise);
                found = decoder.push(envelope).or(found);
            }
        }
        assert_eq!(found, decode(&bits));
        assert_eq!(decoder.packets, 1);
    }
}
