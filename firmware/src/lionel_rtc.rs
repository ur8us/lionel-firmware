//! PCF85063A RTC time-of-day operations. All displayed times are UTC.
use embedded_hal_async::i2c::I2c;

pub const ADDRESS: u8 = 0x51;
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Time {
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub valid: bool,
}

#[derive(Clone, Copy)]
pub struct Reading {
    pub time: Time,
    pub weekday: Option<u8>, // Monday = 1
    pub utc: Option<crate::lionel_dcf77::DateTime>,
}

impl Time {
    /// Keep the display ticking from the last valid RTC observation while
    /// the bus owner is busy with radio control.
    pub fn from_utc_anchor(second_of_day: u32, elapsed_us: u64) -> Self {
        let seconds = (u64::from(second_of_day) + elapsed_us / 1_000_000) % 86_400;
        Self {
            hour: (seconds / 3600) as u8,
            minute: (seconds / 60 % 60) as u8,
            second: (seconds % 60) as u8,
            valid: true,
        }
    }
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Action {
    HourDown,
    HourUp,
    MinuteDown,
    MinuteUp,
    RoundMinute,
}
fn bcd(value: u8) -> u8 {
    (value / 10) << 4 | value % 10
}
fn decimal(value: u8, max: u8) -> Option<u8> {
    if value & 15 > 9 || value >> 4 > 9 {
        return None;
    }
    let n = (value >> 4) * 10 + (value & 15);
    (n <= max).then_some(n)
}
pub fn decode(raw: [u8; 3]) -> Option<Time> {
    Some(Time {
        second: decimal(raw[0] & 0x7f, 59)?,
        minute: decimal(raw[1] & 0x7f, 59)?,
        hour: decimal(raw[2] & 0x3f, 23)?,
        valid: raw[0] & 0x80 == 0,
    })
}
fn decode_reading([second, minute, hour, day, weekday, month, year]: [u8; 7]) -> Option<Reading> {
    let time = decode([second, minute, hour])?;
    let calendar = || {
        let year = decimal(year, 99)?;
        // An oscillator-starting manual time edit leaves the reset year in place.
        if !time.valid || year == 0 {
            return None;
        }
        let date = crate::lionel_dcf77::DateTime {
            year: 2000 + u16::from(year),
            month: decimal(month & 0x1f, 12)?,
            day: decimal(day & 0x3f, 31)?,
            weekday: 0,
            hour: time.hour,
            minute: time.minute,
            second: time.second,
        };
        let days = date.minute_number()? / 1440;
        let expected = ((days + 5) % 7 + 1) as u8; // 2000-01-01 was Saturday.
        (weekday & 7 == expected % 7).then_some(crate::lionel_dcf77::DateTime {
            weekday: expected,
            ..date
        })
    };
    let utc = calendar();
    Some(Reading { time, weekday: utc.map(|date| date.weekday), utc })
}

pub async fn read<I: I2c>(bus: &mut I) -> Result<Option<Reading>, I::Error> {
    let mut raw = [0; 7];
    bus.write_read(ADDRESS, &[4], &mut raw).await?;
    Ok(decode_reading(raw))
}
pub async fn initialize<I: I2c>(bus: &mut I) -> Result<(), I::Error> {
    let mut control = [0];
    bus.write_read(ADDRESS, &[0], &mut control).await?;
    // Preserve unrelated control bits; run the oscillator in 24-hour mode.
    bus.write(ADDRESS, &[0, (control[0] & !0x32) | 0x01]).await
}
/// Set UTC date and time together. Input has already passed the radio decoder's
/// parity, calendar, zone and consecutive-frame checks.
pub async fn set_utc<I: I2c>(
    bus: &mut I,
    utc: crate::lionel_dcf77::DateTime,
) -> Result<bool, I::Error> {
    if utc.minute_number().is_none() || utc.second > 59 || !(1..=7).contains(&utc.weekday) {
        return Ok(false);
    }
    bus.write(
        ADDRESS,
        &[
            4,
            bcd(utc.second),
            bcd(utc.minute),
            bcd(utc.hour),
            bcd(utc.day),
            utc.weekday % 7,
            bcd(utc.month),
            bcd((utc.year - 2000) as u8),
        ],
    )
    .await?;
    Ok(true)
}

/// Reset the subsecond divider and start the clock immediately after the
/// calendar write. The caller schedules this at UTC second + 492.126 ms.
pub async fn set_phase_aligned_utc<I: I2c>(bus: &mut I, utc: crate::lionel_dcf77::DateTime) -> Result<bool, I::Error> {
    let mut ctrl = [0];
    bus.write_read(ADDRESS, &[0], &mut ctrl).await?;
    let run = ctrl[0] & !0x20;
    bus.write(ADDRESS, &[0, run | 0x20]).await?;
    let result = set_utc(bus, utc).await;
    bus.write(ADDRESS, &[0, run]).await?;
    result
}

/// Hour and minute controls write only their own register on a valid clock.
pub async fn adjust<I: I2c>(bus: &mut I, action: Action) -> Result<bool, I::Error> {
    let (register, increment, modulus) = match action {
        Action::HourDown => (6, 23, 24),
        Action::HourUp => (6, 1, 24),
        Action::MinuteDown => (5, 59, 60),
        Action::MinuteUp => (5, 1, 60),
        Action::RoundMinute => return round_minute(bus).await,
    };
    let mut raw = [0; 3];
    bus.write_read(ADDRESS, &[4], &mut raw).await?;
    let valid = decode(raw).filter(|time| time.valid);
    let current = valid.map_or(0, |time| if register == 6 { time.hour } else { time.minute });
    let value = (current + increment) % modulus;
    if valid.is_some() {
        bus.write(ADDRESS, &[register, bcd(value)]).await?;
    } else {
        // The first edit establishes a time of day and clears the oscillator
        // stop flag. Leave the calendar registers alone.
        let mut initial = [4, 0, 0, 0];
        initial[usize::from(register - 3)] = bcd(value);
        bus.write(ADDRESS, &initial).await?;
    }
    Ok(true)
}

async fn round_minute<I: I2c>(bus: &mut I) -> Result<bool, I::Error> {
    let Some(reading) = read(bus).await?.filter(|reading| reading.time.valid) else {
        bus.write(ADDRESS, &[4, 0, 0, 0]).await?;
        return Ok(true);
    };
    let Time { hour, minute, second, .. } = reading.time;
    if second < 30 {
        bus.write(ADDRESS, &[4, 0]).await?;
        return Ok(true);
    }

    let next_minute = (minute + 1) % 60;
    let next_hour = (hour + u8::from(next_minute == 0)) % 24;
    if next_hour == 0 && next_minute == 0 && let Some(mut utc) = reading.utc {
        // A single write advances both the clock and the known calendar.
        utc.hour = 0;
        utc.minute = 0;
        utc.second = 0;
        utc.weekday = utc.weekday % 7 + 1;
        if utc.day == crate::lionel_dcf77::month_days(utc.year, utc.month) {
            utc.day = 1;
            if utc.month == 12 {
                utc.month = 1;
                utc.year = if utc.year == 2099 { 2000 } else { utc.year + 1 };
            } else {
                utc.month += 1;
            }
        } else {
            utc.day += 1;
        }
        return set_utc(bus, utc).await;
    }
    bus.write(ADDRESS, &[4, 0, bcd(next_minute), bcd(next_hour)]).await?;
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::convert::Infallible;
    use embedded_hal::i2c::{ErrorType, Operation};
    use futures::executor::block_on;

    #[test]
    fn display_clock_advances_between_rtc_reads_and_wraps_at_midnight() {
        let before = Time { hour: 23, minute: 59, second: 58, valid: true };
        assert_eq!(Time::from_utc_anchor(86_398, 999_999), before);
        let after = Time { hour: 0, minute: 0, second: 2, valid: true };
        assert_eq!(Time::from_utc_anchor(86_398, 4_120_000), after);
    }
    struct Bus {
        regs: [u8; 16],
        pointer: u8,
    }
    impl ErrorType for Bus {
        type Error = Infallible;
    }
    impl I2c for Bus {
        async fn transaction(
            &mut self,
            address: u8,
            ops: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            assert_eq!(address, ADDRESS);
            for op in ops {
                match op {
                    Operation::Write(b) => {
                        self.pointer = b[0];
                        for (i, v) in b[1..].iter().enumerate() {
                            self.regs[self.pointer as usize + i] = *v;
                        }
                    }
                    Operation::Read(b) => {
                        for (i, v) in b.iter_mut().enumerate() {
                            *v = self.regs[self.pointer as usize + i];
                        }
                    }
                }
            }
            Ok(())
        }
    }
    #[test]
    fn sets_validated_utc_date_and_time() {
        let mut bus = Bus {
            regs: [0; 16],
            pointer: 0,
        };
        let utc = crate::lionel_dcf77::DateTime {
            year: 2025,
            month: 12,
            day: 31,
            weekday: 3,
            hour: 23,
            minute: 59,
            second: 58,
        };
        assert!(block_on(set_utc(&mut bus, utc)).unwrap());
        assert_eq!(&bus.regs[4..11], &[0x58, 0x59, 0x23, 0x31, 3, 0x12, 0x25]);
        assert!(
            !block_on(set_utc(
                &mut bus,
                crate::lionel_dcf77::DateTime { second: 60, ..utc }
            ))
            .unwrap()
        );
    }
    #[test]
    fn validates_bcd_and_oscillator_flag() {
        assert_eq!(
            decode([0x59, 0x59, 0x23]),
            Some(Time {
                hour: 23,
                minute: 59,
                second: 59,
                valid: true
            })
        );
        assert!(!decode([0x80, 0, 0]).unwrap().valid);
        assert_eq!(decode([0, 0x6a, 0]), None);
        assert_eq!(decode([0, 0, 0x24]), None);
    }
    #[test]
    fn validates_calendar_independently_of_manual_time() {
        let raw = [0x30, 0x20, 0x19, 0x28, 6, 0x11, 0x26];
        assert_eq!(decode_reading(raw).unwrap().weekday, Some(6));
        let mut wrong_weekday = raw;
        wrong_weekday[4] = 5;
        assert_eq!(decode_reading(wrong_weekday).unwrap().weekday, None);
        let mut manual_clock = raw;
        manual_clock[6] = 0;
        let reading = decode_reading(manual_clock).unwrap();
        assert!(reading.time.valid);
        assert_eq!(reading.weekday, None);
    }
    #[test]
    fn adjusts_one_field_at_a_time_and_wraps() {
        let mut bus = Bus {
            regs: [0; 16],
            pointer: 0,
        };
        bus.regs[0] = 0x26;
        bus.regs[4] = 0x59;
        bus.regs[5] = 0x59;
        bus.regs[6] = 0x23;
        block_on(initialize(&mut bus)).unwrap();
        assert_eq!(bus.regs[0] & 0x32, 0);
        assert!(block_on(adjust(&mut bus, Action::HourUp)).unwrap());
        assert_eq!((bus.regs[4], bus.regs[5], bus.regs[6]), (0x59, 0x59, 0));
        assert!(block_on(adjust(&mut bus, Action::MinuteUp)).unwrap());
        assert_eq!((bus.regs[4], bus.regs[5], bus.regs[6]), (0x59, 0, 0));
        assert!(block_on(read(&mut bus)).unwrap().unwrap().time.valid);
        assert!(block_on(adjust(&mut bus, Action::HourDown)).unwrap());
        assert!(block_on(adjust(&mut bus, Action::MinuteDown)).unwrap());
        assert_eq!((bus.regs[5], bus.regs[6]), (0x59, 0x23));
    }

    #[test]
    fn seconds_button_rounds_to_the_nearest_minute() {
        for (before, after) in [
            ([0x29, 0x33, 0x12], [0, 0x33, 0x12]),
            ([0x30, 0x33, 0x12], [0, 0x34, 0x12]),
            ([0x46, 0x33, 0x12], [0, 0x34, 0x12]),
            ([0x59, 0x59, 0x12], [0, 0, 0x13]),
            ([0x30, 0x59, 0x23], [0, 0, 0]),
        ] {
            let mut bus = Bus { regs: [0; 16], pointer: 0 };
            bus.regs[4..7].copy_from_slice(&before);
            assert!(block_on(adjust(&mut bus, Action::RoundMinute)).unwrap());
            assert_eq!(bus.regs[4..7], after);
        }
    }

    #[test]
    fn rounding_past_midnight_updates_the_calendar_and_weekday() {
        for (before, after) in [
            ([0x28, 3, 0x02, 0x24], [0x29, 4, 0x02, 0x24]),
            ([0x28, 1, 0x02, 0x22], [0x01, 2, 0x03, 0x22]),
            ([0x31, 3, 0x12, 0x25], [0x01, 4, 0x01, 0x26]),
        ] {
            let mut bus = Bus { regs: [0; 16], pointer: 0 };
            bus.regs[4..7].copy_from_slice(&[0x46, 0x59, 0x23]);
            bus.regs[7..11].copy_from_slice(&before);
            assert!(block_on(adjust(&mut bus, Action::RoundMinute)).unwrap());
            assert_eq!(&bus.regs[4..7], &[0, 0, 0]);
            assert_eq!(bus.regs[7..11], after);
            assert!(block_on(read(&mut bus)).unwrap().unwrap().utc.is_some());
        }
    }

    #[test]
    fn any_time_control_sets_a_clock_with_invalid_startup_registers() {
        for (action, hour, minute) in [
            (Action::HourDown, 23, 0),
            (Action::HourUp, 1, 0),
            (Action::MinuteDown, 0, 59),
            (Action::MinuteUp, 0, 1),
            (Action::RoundMinute, 0, 0),
        ] {
            let mut bus = Bus { regs: [0xff; 16], pointer: 0 };
            assert!(block_on(read(&mut bus)).unwrap().is_none());
            block_on(adjust(&mut bus, action)).unwrap();
            assert_eq!(
                block_on(read(&mut bus)).unwrap().map(|reading| (reading.time, reading.weekday)),
                Some((Time { hour, minute, second: 0, valid: true }, None))
            );
            assert_eq!(&bus.regs[7..11], &[0xff; 4]);
        }
    }
}
