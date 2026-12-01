//! Kenwood-style receive-only CAT for Lionel.
use crate::lionel::{MAX_FREQUENCY, MIN_FREQUENCY, Mode, Settings};
use crate::lionel_dcf77::DateTime;
use core::fmt::Write;
use heapless::String;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Command {
    Frequency(Option<u32>),
    FrequencyB,
    Mode(Option<u8>),
    If,
    Id,
    Width(Option<u16>),
    Ai,
    Fr,
    Ft,
    Power,
    KeyerSpeed,
    LowCutoff,
    Ack,
    Utc(Option<DateTime>),
    DrmMonitor(Option<u32>),
    TouchStatus,
    Screenshot,
}

#[derive(Default)]
pub struct Parser {
    bytes: [u8; 32],
    len: usize,
    discard: bool,
}

impl Parser {
    /// Discard a partial or overflowed command at a CAT session boundary.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn expire(&mut self) {
        if self.len != 0 {
            self.discard = true;
        }
    }

    pub fn push(&mut self, byte: u8) -> Option<Result<Command, ()>> {
        if byte == b';' {
            let result = if self.discard {
                Err(())
            } else {
                parse(&self.bytes[..self.len])
            };
            self.len = 0;
            self.discard = false;
            return Some(result);
        }
        if self.discard {
            return None;
        }
        if self.len == 0 && matches!(byte, b'\r' | b'\n') {
            return None;
        }
        if !byte.is_ascii_graphic() || self.len == self.bytes.len() {
            self.discard = true;
            return None;
        }
        self.bytes[self.len] = byte.to_ascii_uppercase();
        self.len += 1;
        None
    }
}

fn parse(input: &[u8]) -> Result<Command, ()> {
    match input {
        b"FA" => Ok(Command::Frequency(None)),
        b"FB" => Ok(Command::FrequencyB),
        b"MD" => Ok(Command::Mode(None)),
        b"MD1" => Ok(Command::Mode(Some(1))),
        b"MD2" => Ok(Command::Mode(Some(2))),
        b"MD3" => Ok(Command::Mode(Some(3))),
        b"MD4" => Ok(Command::Mode(Some(4))),
        b"MD5" => Ok(Command::Mode(Some(5))),
        b"IF" => Ok(Command::If),
        b"ID" => Ok(Command::Id),
        b"FW" => Ok(Command::Width(None)),
        b"AI" => Ok(Command::Ai),
        b"FR" => Ok(Command::Fr),
        b"FT" => Ok(Command::Ft),
        b"PS" => Ok(Command::Power),
        b"KS" => Ok(Command::KeyerSpeed),
        b"SL" => Ok(Command::LowCutoff),
        b"ZZUT" => Ok(Command::Utc(None)),
        b"ZZDR" => Ok(Command::DrmMonitor(None)),
        b"ZZSC" => Ok(Command::Screenshot),
        b"ZZTP" => Ok(Command::TouchStatus),
        b"ZZDR0" => Ok(Command::DrmMonitor(Some(0))),
        b"AI0" | b"FR0" | b"RX" => Ok(Command::Ack),
        _ if input.len() == 15 && input.starts_with(b"ZZDR") => {
            let digits = core::str::from_utf8(&input[4..]).map_err(|_| ())?;
            if !digits.bytes().all(|byte| byte.is_ascii_digit()) { return Err(()); }
            let hz: u32 = digits.parse().map_err(|_| ())?;
            crate::lionel_drm_schedule::ScanBand::Hf.includes(hz)
                .then_some(Command::DrmMonitor(Some(hz))).ok_or(())
        }
        _ if input.len() == 18 && input.starts_with(b"ZZUT") => {
            let digits = &input[4..];
            if !digits.iter().all(u8::is_ascii_digit) { return Err(()); }
            let pair = |i| (digits[i] - b'0') * 10 + (digits[i + 1] - b'0');
            let mut utc = DateTime {
                year: u16::from(pair(0)) * 100 + u16::from(pair(2)),
                month: pair(4), day: pair(6), weekday: 0,
                hour: pair(8), minute: pair(10), second: pair(12),
            };
            if utc.year == 2000 || utc.second > 59 { return Err(()); }
            let days = utc.minute_number().ok_or(())? / 1440;
            utc.weekday = ((days + 5) % 7 + 1) as u8;
            Ok(Command::Utc(Some(utc)))
        }
        _ if input.len() == 6 && input.starts_with(b"FW") => {
            let mut width = 0u16;
            for &digit in &input[2..] {
                if !digit.is_ascii_digit() {
                    return Err(());
                }
                width = width * 10 + u16::from(digit - b'0');
            }
            Ok(Command::Width(Some(width)))
        }
        _ if input.len() == 13 && input.starts_with(b"FA") => {
            let mut frequency = 0u32;
            for byte in &input[2..] {
                if !byte.is_ascii_digit() {
                    return Err(());
                }
                frequency = frequency
                    .checked_mul(10)
                    .and_then(|n| n.checked_add(u32::from(*byte - b'0')))
                    .ok_or(())?;
            }
            if !(MIN_FREQUENCY..=MAX_FREQUENCY).contains(&frequency) {
                return Err(());
            }
            Ok(Command::Frequency(Some(frequency)))
        }
        _ => Err(()),
    }
}

pub fn utc_reply(utc: Option<DateTime>) -> String<64> {
    let mut reply = String::new();
    if let Some(utc) = utc {
        let _ = write!(reply, "ZZUT{:04}{:02}{:02}{:02}{:02}{:02};",
            utc.year, utc.month, utc.day, utc.hour, utc.minute, utc.second);
    } else {
        let _ = reply.push_str("?;");
    }
    reply
}

fn mode_digit(mode: Mode) -> u8 {
    match mode {
        Mode::Lsb => 1,
        Mode::Usb => 2,
        Mode::Cw => 3,
        Mode::Nfm | Mode::Wfm => 4,
        Mode::Am => 5,
    }
}

/// Create the requested settings change. FM preserves the last FM variant.
pub fn candidate(settings: Settings, command: Command, last_fm: Mode) -> Option<Settings> {
    let mut next = settings;
    match command {
        Command::Frequency(Some(hz)) => next.frequency = hz,
        Command::Width(Some(value)) => {
            let width = match settings.mode {
                Mode::Cw if settings.mode.filters().contains(&value) => value,
                Mode::Cw => return None,
                // TS-480: 0000 = normal, 0001 = narrow, 0002 = NAR2.
                // Only the first two are distinguishable in these presets.
                _ if value == 0 => settings.mode.filters()[1],
                _ if value == 1 => settings.mode.filters()[0],
                _ => return None,
            };
            next.set_filter(width);
        }
        Command::Mode(Some(digit)) => {
            next.set_mode(match digit {
                1 => Mode::Lsb,
                2 => Mode::Usb,
                3 => Mode::Cw,
                4 if last_fm == Mode::Wfm => Mode::Wfm,
                4 => Mode::Nfm,
                5 => Mode::Am,
                _ => return None,
            });
        }
        _ => return None,
    }
    Some(next)
}

/// Replies only after a setter has been applied. An empty string is an ACK.
pub fn reply(settings: Settings, command: Command) -> String<64> {
    let mut response = String::new();
    match command {
        Command::Frequency(None) => {
            let _ = write!(response, "FA{:011};", settings.frequency);
        }
        Command::FrequencyB => {
            let _ = write!(response, "FB{:011};", settings.frequency);
        }
        Command::Mode(None) => {
            let _ = write!(response, "MD{};", mode_digit(settings.mode));
        }
        Command::If => {
            let _ = write!(
                response,
                "IF{:011}     +0000000000{}000000 ;",
                settings.frequency,
                mode_digit(settings.mode)
            );
        }
        Command::Id => {
            let _ = response.push_str("ID020;");
        }
        Command::Width(None) if settings.filter() <= 9999 => {
            let _ = write!(response, "FW{:04};", settings.filter());
        }
        Command::Width(None) | Command::DrmMonitor(_) | Command::TouchStatus | Command::Screenshot => {
            let _ = response.push_str("?;");
        }
        Command::Width(Some(value))
            if candidate(settings, Command::Width(Some(value)), Mode::Nfm).is_none() =>
        {
            let _ = response.push_str("?;");
        }
        Command::Ai => {
            let _ = response.push_str("AI0;");
        }
        Command::Fr => {
            let _ = response.push_str("FR0;");
        }
        Command::Ft => {
            let _ = response.push_str("FT0;");
        }
        Command::Power => {
            let _ = response.push_str("PS1;");
        }
        Command::KeyerSpeed => {
            let _ = response.push_str("KS020;");
        }
        Command::LowCutoff if matches!(settings.mode, Mode::Lsb | Mode::Usb) => {
            // Astra's TS-570 mapping for the fixed 300 Hz SSB low edge.
            let _ = response.push_str("SL06;");
        }
        Command::LowCutoff => {
            let _ = response.push_str("?;");
        }
        _ => {}
    }
    response
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drm_monitor_accepts_only_hf_frequencies_and_an_explicit_stop() {
        assert_eq!(parse(b"ZZDR"), Ok(Command::DrmMonitor(None)));
        assert_eq!(parse(b"ZZDR0"), Ok(Command::DrmMonitor(Some(0))));
        assert_eq!(parse(b"ZZDR00006110000"), Ok(Command::DrmMonitor(Some(6_110_000))));
        assert_eq!(parse(b"ZZDR00002999999"), Err(()));
        assert_eq!(parse(b"ZZDR00030000000"), Err(()));
        assert_eq!(parse(b"ZZDR00006X10000"), Err(()));
    }

    #[test]
    fn utc_extension_validates_calendar_and_echoes_utc() {
        assert_eq!(parse(b"ZZUT"), Ok(Command::Utc(None)));
        let Command::Utc(Some(date)) = parse(b"ZZUT20261130191823").unwrap() else { panic!() };
        assert_eq!(date.weekday, 1);
        assert_eq!(utc_reply(Some(date)), "ZZUT20261130191823;");
        assert_eq!(parse(b"ZZUT20260229191823"), Err(()));
        assert_eq!(parse(b"ZZUT20261130241823"), Err(()));
        assert_eq!(parse(b"ZZUT20261130191860"), Err(()));
    }

    #[test]
    fn session_reset_discards_partial_and_overflowed_commands() {
        let mut parser = Parser::default();
        for byte in b"FA000070" {
            assert_eq!(parser.push(*byte), None);
        }
        parser.reset();
        assert_eq!(parser.push(b'F'), None);
        assert_eq!(parser.push(b'A'), None);
        assert_eq!(parser.push(b';'), Some(Ok(Command::Frequency(None))));
        for _ in 0..40 {
            assert_eq!(parser.push(b'X'), None);
        }
        parser.reset();
        assert_eq!(parser.push(b'I'), None);
        assert_eq!(parser.push(b'D'), None);
        assert_eq!(parser.push(b';'), Some(Ok(Command::Id)));
    }

    #[test]
    fn fragmented_commands_and_mode_readback() {
        let mut parser = Parser::default();
        let mut settings = Settings::default();
        let mut replies: String<64> = String::new();
        for byte in b"FA00007074000;MD5;FA;MD;IF;" {
            if let Some(result) = parser.push(*byte) {
                let command = result.unwrap();
                if let Some(next) = candidate(settings, command, Mode::Nfm) {
                    settings = next;
                }
                replies.push_str(&reply(settings, command)).unwrap();
            }
        }
        assert!(replies.starts_with("FA00007074000;MD5;IF00007074000"));
        let info = reply(settings, Command::If);
        assert_eq!(info.as_bytes()[29], b'5');
        assert_eq!(info.len(), 38);
    }

    #[test]
    fn width_setters_map_only_supported_kenwood_choices() {
        let mut parser = Parser::default();
        let mut parse = |text: &[u8]| {
            text.iter()
                .filter_map(|b| parser.push(*b))
                .last()
                .unwrap()
                .unwrap()
        };
        for mode in [Mode::Lsb, Mode::Usb, Mode::Am, Mode::Nfm, Mode::Wfm] {
            let mut settings = Settings {
                mode,
                ..Settings::default()
            };
            for (command, index) in [(b"FW0000;".as_slice(), 1), (b"FW0001;", 0)] {
                let cmd = parse(command);
                settings = candidate(settings, cmd, Mode::Nfm).unwrap();
                assert_eq!(settings.filter(), mode.filters()[index]);
                assert!(reply(settings, cmd).is_empty());
            }
            let unsupported = parse(b"FW0002;");
            assert!(candidate(settings, unsupported, Mode::Nfm).is_none());
            assert_eq!(reply(settings, unsupported), "?;");
        }
        let cw = Settings {
            mode: Mode::Cw,
            ..Settings::default()
        };
        assert_eq!(
            candidate(cw, parse(b"FW0500;"), Mode::Nfm)
                .unwrap()
                .filter(),
            500
        );
        let unsupported = parse(b"FW0000;");
        assert!(candidate(cw, unsupported, Mode::Nfm).is_none());
        assert_eq!(reply(cw, unsupported), "?;");
    }

    #[test]
    fn all_modes_report_consistently_in_md_and_if() {
        for (mode, digit) in [
            (Mode::Lsb, b'1'),
            (Mode::Usb, b'2'),
            (Mode::Cw, b'3'),
            (Mode::Nfm, b'4'),
            (Mode::Wfm, b'4'),
            (Mode::Am, b'5'),
        ] {
            let settings = Settings {
                mode,
                ..Settings::default()
            };
            assert_eq!(reply(settings, Command::Mode(None)).as_bytes()[2], digit);
            assert_eq!(reply(settings, Command::If).as_bytes()[29], digit);
            assert_eq!(
                candidate(settings, Command::Mode(Some(digit - b'0')), mode)
                    .unwrap()
                    .mode,
                mode
            );
        }
    }

    #[test]
    fn hamlib_read_only_queries_reflect_the_shared_receiver() {
        let settings = Settings {
            frequency: 7_074_000,
            mode: Mode::Usb,
            ..Settings::default()
        };
        let mut parser = Parser::default();
        let mut replies: String<64> = String::new();
        for byte in b"FB;KS;SL;" {
            if let Some(command) = parser.push(*byte) {
                replies
                    .push_str(&reply(settings, command.unwrap()))
                    .unwrap();
            }
        }
        assert_eq!(replies, "FB00007074000;KS020;SL06;");
        for bytes in [b"FB00007074000;".as_slice(), b"KS020;", b"SL06;"] {
            let mut result = None;
            for &byte in bytes {
                result = parser.push(byte);
            }
            assert_eq!(result, Some(Err(())));
        }
    }

    #[test]
    fn malformed_and_unsupported_commands_are_rejected() {
        let mut parser = Parser::default();
        let mut result = None;
        for b in b"FA00000069999;" {
            result = parser.push(*b);
        }
        assert_eq!(result, Some(Err(())));
        for b in b"MD6;" {
            result = parser.push(*b);
        }
        assert_eq!(result, Some(Err(())));
        let mut settings = Settings::default();
        settings.mode = Mode::Wfm;
        settings.filter_hz[5] = 15000;
        assert_eq!(reply(settings, Command::Width(None)).as_str(), "?;");
        assert_eq!(
            candidate(settings, Command::Mode(Some(4)), Mode::Wfm)
                .unwrap()
                .mode,
            Mode::Wfm
        );
    }
}
