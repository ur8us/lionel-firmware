//! Portrait layout and translation to the common panel's logical actions.
use crate::lionel::{Mode, Settings};
use crate::lionel_ui::{Panel, Screen};
use core::fmt::Write;
use embedded_graphics::{
    mono_font::{MonoTextStyle, ascii::FONT_10X20},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::Text,
};
use heapless::String;

struct Double<'a, D>(&'a mut D);
impl<D: DrawTarget<Color = Rgb565>> OriginDimensions for Double<'_, D> {
    fn size(&self) -> Size {
        Size::new(86, 320)
    }
}
impl<D: DrawTarget<Color = Rgb565>> DrawTarget for Double<'_, D> {
    type Color = Rgb565;
    type Error = D::Error;
    fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(
        &mut self,
        pixels: I,
    ) -> Result<(), Self::Error> {
        for Pixel(p, c) in pixels {
            Rectangle::new(p * 2, Size::new(2, 2))
                .into_styled(PrimitiveStyle::with_fill(c))
                .draw(self.0)?;
        }
        Ok(())
    }
}

/// Map portrait controls onto the existing shared landscape state machine.
pub fn logical(screen: Screen, x: u16, y: u16) -> Option<(u16, u16)> {
    if x >= 172 || y >= 640 {
        return None;
    }
    if screen == Screen::Home {
        return match y {
            38..=122 => Some((10, 40)),
            171..=235 => Some((if x < 86 { 470 } else { 580 }, 40)),
            249..=500 => {
                let i = (y - 249) / 52;
                (i < 5 && (y - 249) % 52 < 45)
                    .then_some(([60, 180, 300, 450, 550][i as usize], 140))
            }
            _ => None,
        };
    }
    if y < 54 {
        return Some((50, 140));
    }
    if screen == Screen::Frequency {
        if (54..102).contains(&y) {
            return Some((50, 20));
        }
        if !(110..590).contains(&y) {
            return None;
        }
        let row = (y - 110) / 120;
        // Twelve keys, three columns and four rows.
        let col = if x < 57 {
            0
        } else if x < 114 {
            1
        } else {
            2
        };
        let idx = row * 3 + col;
        return (idx < 12).then_some((128 + (idx % 6) * 85 + 35, (idx / 6) * 86 + 40));
    }
    if !(60..540).contains(&y) {
        return None;
    }
    let index = (y - 60) / 80;
    (index < 6).then_some((128 + (index % 3) * 171 + 30, (index / 3) * 86 + 40))
}

pub fn draw<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    s: &Settings,
    level: u8,
    recording: bool,
    ready: bool,
) -> Result<(), D::Error> {
    let bg = PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6));
    let btn = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let accent = MonoTextStyle::new(&FONT_10X20, Rgb565::new(18, 60, 24));
    Rectangle::new(Point::zero(), Size::new(172, 640))
        .into_styled(bg)
        .draw(target)?;
    if panel.screen == Screen::Home {
        let mut clock: String<20> = String::new();
        if let Some(t) = panel.clock.filter(|t| t.valid) {
            let _ = write!(clock, "{:02}:{:02}:{:02}", t.hour, t.minute, t.second);
        } else {
            let _ = clock.push_str("--:--:--");
        }
        Text::new(&clock, Point::new(8, 20), text).draw(target)?;
        Rectangle::new(Point::new(110, 5), Size::new(30, 14))
            .into_styled(PrimitiveStyle::with_stroke(Rgb565::WHITE, 1))
            .draw(target)?;
        Rectangle::new(Point::new(140, 9), Size::new(3, 6))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::WHITE))
            .draw(target)?;
        if let Some(mv) = panel.battery_mv {
            let bars = crate::lionel::battery_bars(mv);
            for i in 0..bars {
                Rectangle::new(Point::new(113 + i32::from(i) * 6, 8), Size::new(4, 8))
                    .into_styled(PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24)))
                    .draw(target)?;
            }
        }
        crate::lionel_ui::draw_charge(target, 151, panel.charging)?;
        Rectangle::new(Point::new(5, 38), Size::new(162, 84))
            .into_styled(btn)
            .draw(target)?;
        let freq = crate::lionel::frequency_label(s.frequency);
        let color = PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24));
        let mut x = 3;
        for ch in freq.bytes() {
            if ch == b'.' {
                Rectangle::new(Point::new(x + 1, 83), Size::new(3, 3))
                    .into_styled(color)
                    .draw(target)?;
                x += 6;
                continue;
            }
            if ch == b' ' {
                x += 7;
                continue;
            }
            let seg = [
                0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110, 0b1101101, 0b1111101,
                0b0000111, 0b1111111, 0b1101111,
            ][usize::from(ch - b'0')];
            for (bit, dx, dy, w, h) in [
                (0, 2, 0, 11, 3),
                (1, 12, 3, 3, 12),
                (2, 12, 17, 3, 12),
                (3, 2, 29, 11, 3),
                (4, 0, 17, 3, 12),
                (5, 0, 3, 3, 12),
                (6, 2, 14, 11, 3),
            ] {
                if seg & (1 << bit) != 0 {
                    Rectangle::new(Point::new(x + dx, 55 + dy), Size::new(w, h))
                        .into_styled(color)
                        .draw(target)?;
                }
            }
            x += 17;
        }
        Text::new("MHz", Point::new(125, 108), text).draw(target)?;
        Text::new("SIGNAL", Point::new(8, 142), text).draw(target)?;
        if recording {
            Text::new("REC", Point::new(130, 142), text).draw(target)?;
        }
        Rectangle::new(Point::new(8, 150), Size::new(156, 8))
            .into_styled(btn)
            .draw(target)?;
        Rectangle::new(
            Point::new(8, 150),
            Size::new(156 * u32::from(level.min(100)) / 100, 8),
        )
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24)))
        .draw(target)?;
        for (x, label) in [(7, "-"), (90, "+")] {
            Rectangle::new(Point::new(x, 171), Size::new(75, 64))
                .into_styled(btn)
                .draw(target)?;
            Text::new(label, Point::new(x + 33, 210), text).draw(target)?;
        }
        for (i, label) in ["MODE", "STEP", "RF/IF", "AUDIO", "MORE"]
            .iter()
            .enumerate()
        {
            let y = 249 + i as i32 * 52;
            Rectangle::new(Point::new(7, y), Size::new(158, 45))
                .into_styled(btn)
                .draw(target)?;
            Text::new(label, Point::new(16, y + 27), text).draw(target)?;
        }
        let mode = match s.mode {
            Mode::Lsb => "LSB",
            Mode::Usb => "USB",
            Mode::Cw => "CW",
            Mode::Am => "AM",
            Mode::Nfm => "NFM",
            Mode::Wfm => "WFM",
        };
        Text::new(mode, Point::new(100, 276), accent).draw(target)?;
        let mut step: String<16> = String::new();
        let _ = write!(step, "{}Hz", s.tuning_step());
        Text::new(&step, Point::new(88, 328), accent).draw(target)?;
        let mut gain: String<12> = String::new();
        if s.rf_auto {
            let _ = gain.push_str("A/");
        } else {
            let v = if s.controls().input.actual(s.frequency) == crate::controls::RfInput::Lf {
                s.lf_gain
            } else {
                s.rf_gain
            };
            let _ = write!(gain, "{v}/");
        }
        if s.if_auto {
            let _ = gain.push('A');
        } else {
            let _ = write!(gain, "{}", s.if_gain);
        }
        Text::new(&gain, Point::new(95, 380), accent).draw(target)?;
        let mut volume: String<12> = String::new();
        if s.muted {
            let _ = volume.push_str("MUTE");
        } else {
            let _ = write!(volume, "{}%", s.volume);
        }
        Text::new(&volume, Point::new(95, 432), accent).draw(target)?;
        Text::new(
            if ready { "READY" } else { "START / ERR" },
            Point::new(8, 615),
            text,
        )
        .draw(target)?;
        if let Some(k) = panel.pressed_key() {
            use crate::lionel_ui::Action;
            let bounds = if k == Action::EnterFrequency as u8 {
                Some((5, 38, 162, 84))
            } else if k == Action::TuneDown as u8 {
                Some((7, 171, 75, 64))
            } else if k == Action::TuneUp as u8 {
                Some((90, 171, 75, 64))
            } else if k >= Action::Mode as u8 && k <= Action::Settings as u8 {
                Some((7, 249 + i32::from(k - Action::Mode as u8) * 52, 158, 45))
            } else {
                None
            };
            if let Some((x, y, w, h)) = bounds {
                Rectangle::new(Point::new(x + 1, y + 1), Size::new(w - 2, h - 2))
                    .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
                    .draw(target)?;
            }
        }
        return Ok(());
    }
    if panel.screen == Screen::Splash {
        Text::new("LIONEL", Point::new(13, 143), accent).draw(&mut Double(&mut *target))?;
        Text::new(env!("CARGO_PKG_VERSION"), Point::new(20, 340), text).draw(target)?;
        Text::new(env!("LIONEL_BUILD_DATE"), Point::new(20, 365), text).draw(target)?;
        return Ok(());
    }
    Rectangle::new(Point::new(5, 3), Size::new(162, 48))
        .into_styled(btn)
        .draw(target)?;
    Text::new("BACK", Point::new(15, 32), text).draw(target)?;
    if panel.screen == Screen::Frequency {
        Rectangle::new(Point::new(5, 54), Size::new(162, 48))
            .into_styled(btn)
            .draw(target)?;
        Text::new("ENTER", Point::new(15, 84), text).draw(target)?;
        Text::new(panel.entry(), Point::new(8, 605), accent).draw(target)?;
        for (i, label) in ["1", "2", "3", "4", "5", "<", "6", "7", "8", "9", "0", "."]
            .iter()
            .enumerate()
        {
            let x = (i % 3) as i32 * 57;
            let y = 110 + (i / 3) as i32 * 120;
            Rectangle::new(Point::new(x + 1, y), Size::new(54, 112))
                .into_styled(btn)
                .draw(target)?;
            Text::new(label, Point::new(x + 22, y + 62), text).draw(target)?;
        }
        return Ok(());
    }
    if panel.screen == Screen::Decoder {
        if let Some(kind) = panel.decoder {
            Text::new(kind.name(), Point::new(12, 95), accent).draw(target)?;
            crate::lionel_ui::draw_decoder_text(target, &panel.decoder_text, 10, 140, 15, 12)?;
            if panel.decoder_page_count > 1 {
                Rectangle::new(Point::new(5, 460), Size::new(162, 72))
                    .into_styled(btn)
                    .draw(target)?;
                Text::new("MORE", Point::new(12, 502), text).draw(target)?;
            }
        }
        return Ok(());
    }
    let labels: [&str; 6] = match panel.screen {
        Screen::More => ["DECODERS", "SETTINGS", "", "", "", ""],
        Screen::Decoders => ["FT8", "DCF-77", "DCF-138", "RDS", "CW TEXT", "MORE"],
        Screen::DecodersMore => ["FT4", "WSPR", "", "", "", ""],
        Screen::Mode => ["LSB", "USB", "CW", "AM", "NFM", "WFM"],
        Screen::Filter => match s.mode {
            Mode::Lsb | Mode::Usb => ["1800 Hz", "2400 Hz", "3000 Hz", "", "", ""],
            Mode::Cw => ["250 Hz", "500 Hz", "800 Hz", "", "", ""],
            Mode::Am => ["2500 Hz", "3500 Hz", "4500 Hz", "", "", ""],
            Mode::Nfm => ["2200 Hz", "2700 Hz", "3000 Hz", "", "", ""],
            Mode::Wfm => ["8 kHz", "12 kHz", "15 kHz", "", "", ""],
        },
        Screen::Step => ["10 Hz", "100 Hz", "1 kHz", "10 kHz", "100 kHz", ""],
        Screen::Gain => ["RF -", "RF AUTO", "RF +", "IF -", "IF AUTO", "IF +"],
        Screen::Audio => [
            "-5%",
            "MUTE",
            "+5%",
            match s.mode {
                Mode::Cw => "CW PITCH",
                Mode::Nfm | Mode::Wfm => "SQUELCH",
                _ => "",
            },
            "",
            "",
        ],
        Screen::Settings => [
            "FILTER",
            "BRIGHTNESS",
            "TIME UTC",
            "ROTATION",
            "COLOR",
            "MORE",
        ],
        Screen::SettingsMore => ["DEEMPHASIS", "RF INPUT", "", "", "", ""],
        Screen::RfInput => ["HF", "LF", "VHF", "AUTO", "", ""],
        Screen::Brightness => ["35%", "65%", "100%", "", "", ""],
        Screen::Deemphasis => ["50 us", "75 us", "", "", "", ""],
        Screen::Rotation => ["0 DEG", "90 DEG", "180 DEG", "270 DEG", "AUTO", ""],
        Screen::Theme => ["AURORA", "AMBER NIGHT", "OCEAN", "RUBY", "DAYLIGHT", ""],
        Screen::Time => ["HOUR -", "HOUR +", "MIN -", "MIN +", "SEC = 0", ""],
        Screen::CwPitch => ["500 Hz", "700 Hz", "900 Hz", "", "", ""],
        Screen::Squelch => ["OFF", "10%", "25%", "50%", "", ""],
        _ => ["", "", "", "", "", ""],
    };
    for (i, label) in labels.iter().enumerate() {
        if label.is_empty() {
            continue;
        }
        let y = 60 + i as i32 * 80;
        Rectangle::new(Point::new(5, y), Size::new(162, 72))
            .into_styled(btn)
            .draw(target)?;
        if crate::lionel_ui::selected_index(panel.screen, s) == Some(i)
            || panel.pressed_key() == Some(i as u8 + 1)
        {
            Rectangle::new(Point::new(6, y + 1), Size::new(160, 70))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
                .draw(target)?;
        }
        Text::new(label, Point::new(12, y + 42), text).draw(target)?;
    }
    if panel.screen == Screen::Time {
        let mut t: String<20> = String::new();
        if let Some(c) = panel.clock.filter(|v| v.valid) {
            let _ = write!(t, "{:02}:{:02}:{:02} UTC", c.hour, c.minute, c.second);
        } else {
            let _ = t.push_str("--:--:-- UTC");
        }
        Text::new(&t, Point::new(10, 600), text).draw(target)?;
    }
    if panel.screen == Screen::Settings {
        Text::new(panel.save_label(*s), Point::new(10, 600), text).draw(target)?;
    }
    if panel.screen == Screen::Gain {
        let mut label: String<24> = String::new();
        let _ = write!(
            label,
            "RF:{} IF:{}",
            if s.rf_auto { "A" } else { "M" },
            if s.if_auto { "A" } else { "M" }
        );
        Text::new(&label, Point::new(10, 570), text).draw(target)?;
        let rf = if s.controls().input.actual(s.frequency) == crate::controls::RfInput::Lf {
            s.lf_gain
        } else {
            s.rf_gain
        };
        let mut values: String<24> = String::new();
        let _ = write!(values, "{} / {}", rf, s.if_gain);
        Text::new(&values, Point::new(10, 600), accent).draw(target)?;
    }
    Ok(())
}
