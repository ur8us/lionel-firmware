//! Shared front-panel hit testing and drawing.
use embedded_graphics::{
    mono_font::{MonoTextStyle, ascii::FONT_10X20},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::Text,
};

use crate::lionel::{Mode, Settings, parse_mhz};
use core::fmt::Write;
use heapless::String;

/// Translate the shared renderer's semantic colors for the selected theme.
pub struct ThemeTarget<'a, D> {
    target: &'a mut D,
    theme: u8,
}
impl<'a, D> ThemeTarget<'a, D> {
    pub fn new(target: &'a mut D, theme: u8) -> Self {
        Self { target, theme }
    }
    fn color(&self, c: Rgb565) -> Rgb565 {
        let palette = match self.theme {
            1 => [
                Rgb565::new(2, 4, 2),
                Rgb565::new(6, 10, 4),
                Rgb565::new(31, 47, 8),
                Rgb565::new(31, 59, 24),
            ],
            2 => [
                Rgb565::new(0, 6, 10),
                Rgb565::new(2, 15, 18),
                Rgb565::new(4, 52, 30),
                Rgb565::new(28, 61, 31),
            ],
            3 => [
                Rgb565::new(4, 2, 3),
                Rgb565::new(9, 8, 8),
                Rgb565::new(31, 34, 19),
                Rgb565::new(31, 58, 29),
            ],
            4 => [
                Rgb565::new(29, 60, 29),
                Rgb565::new(25, 55, 26),
                Rgb565::new(0, 28, 12),
                Rgb565::new(2, 11, 7),
            ],
            _ => [
                Rgb565::new(1, 6, 6),
                Rgb565::new(3, 13, 10),
                Rgb565::new(18, 60, 24),
                Rgb565::WHITE,
            ],
        };
        if c == Rgb565::new(1, 6, 6) {
            palette[0]
        } else if c == Rgb565::new(3, 13, 10) {
            palette[1]
        } else if c == Rgb565::new(18, 60, 24) {
            palette[2]
        } else if c == Rgb565::WHITE {
            palette[3]
        } else {
            c
        }
    }
}
impl<D: DrawTarget<Color = Rgb565>> OriginDimensions for ThemeTarget<'_, D> {
    fn size(&self) -> Size {
        self.target.bounding_box().size
    }
}
impl<D: DrawTarget<Color = Rgb565>> DrawTarget for ThemeTarget<'_, D> {
    type Color = Rgb565;
    type Error = D::Error;
    fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(
        &mut self,
        pixels: I,
    ) -> Result<(), Self::Error> {
        let theme = self.theme;
        self.target.draw_iter(pixels.into_iter().map(|Pixel(p, c)| {
            let dummy = ThemeTarget {
                target: &mut (),
                theme,
            };
            Pixel(p, dummy.color(c))
        }))
    }
    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Self::Error> {
        let color = self.color(color);
        self.target.fill_solid(area, color)
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Screen {
    #[default]
    Home,
    Mode,
    More,
    Decoders,
    DecodersMore,
    Decoder,
    Filter,
    Gain,
    SettingsMore,
    RfInput,
    Step,
    Audio,
    Settings,
    Brightness,
    Deemphasis,
    Rotation,
    Theme,
    Time,
    Splash,
    Frequency,
    CwPitch,
    Squelch,
}

#[derive(Default)]
pub struct Panel {
    pub screen: Screen,
    pub decoder: Option<crate::lionel_decoder::DecoderKind>,
    pub decoder_text: String<96>,
    pub decoder_page: u8,
    pub decoder_page_count: u8,
    pressed: Option<(Screen, u8)>,
    inside_pressed: bool,
    entry: String<10>,
    saving: bool,
    save_result: Option<bool>,
    saved_settings: Option<Settings>,
    pub clock: Option<crate::lionel_rtc::Time>,
    pub battery_mv: Option<u16>,
    pub charging: Option<bool>,
    pub orientation: u8,
    pub meter: u8,
    pub recording: bool,
    pub ready: bool,
    time_action: Option<crate::lionel_rtc::Action>,
}

impl Panel {
    pub(crate) fn pressed_key(&self) -> Option<u8> {
        self.pressed
            .filter(|(screen, _)| *screen == self.screen && self.inside_pressed)
            .map(|(_, key)| key)
    }
    pub fn entry(&self) -> &str {
        &self.entry
    }
    pub fn take_time_action(&mut self) -> Option<crate::lionel_rtc::Action> {
        self.time_action.take()
    }
    pub fn save_completed(&mut self, success: bool) {
        self.saving = false;
        self.save_result = Some(success);
    }

    pub fn save_started(&mut self) {
        self.saving = true;
        self.save_result = None;
    }

    /// Synchronize the last durably saved settings with the receiver owner.
    pub fn set_saved_settings(&mut self, settings: Option<Settings>) -> bool {
        let changed = self.saved_settings != settings;
        self.saved_settings = settings;
        changed
    }

    /// A new applied state supersedes any message from an earlier save attempt.
    pub fn settings_changed(&mut self) {
        self.save_result = None;
    }

    pub(crate) fn save_label(&self, settings: Settings) -> &'static str {
        if self.saving {
            return "SAVING";
        }
        match self.save_result {
            Some(false) => "SAVE FAILED",
            _ if self.saved_settings == Some(settings) => "SAVED",
            _ => "UNSAVED",
        }
    }

    fn key(&self, x: u16, y: u16) -> Option<u8> {
        if self.screen == Screen::Home {
            return hit(x, y).map(|action| action as u8);
        }
        if x >= 640 || y >= 172 {
            return None;
        }
        if x < 128 {
            return Some(if self.screen == Screen::Frequency && y < 86 {
                13
            } else {
                0
            });
        }
        if self.screen == Screen::Frequency {
            return Some(1 + ((x - 128) / 85).min(5) as u8 + 6 * u8::from(y >= 86));
        }
        Some(1 + ((x - 128) / 171).min(2) as u8 + 3 * u8::from(y >= 86))
    }

    pub fn down(&mut self, x: u16, y: u16) {
        self.pressed = self.key(x, y).map(|key| (self.screen, key));
        self.inside_pressed = self.pressed.is_some();
    }

    /// Keep the captured key while updating its visible pressed state.
    pub fn move_to(&mut self, x: u16, y: u16) {
        self.inside_pressed = self
            .pressed
            .is_some_and(|(screen, key)| screen == self.screen && self.key(x, y) == Some(key));
    }

    pub fn cancel(&mut self) {
        self.pressed = None;
        self.inside_pressed = false;
    }

    /// Return a candidate settings change. The caller applies it transactionally.
    pub fn up(&mut self, x: u16, y: u16, settings: Settings) -> Option<Settings> {
        self.inside_pressed = false;
        let (screen, key) = self.pressed.take()?;
        if screen != self.screen || self.key(x, y) != Some(key) {
            return None;
        }
        let mut next = settings;
        if screen == Screen::Home {
            match key {
                x if x == Action::TuneDown as u8 => next.tune(false),
                x if x == Action::TuneUp as u8 => next.tune(true),
                x if x == Action::Mode as u8 => self.screen = Screen::Mode,
                x if x == Action::Gain as u8 => self.screen = Screen::Gain,
                x if x == Action::Step as u8 && settings.mode != Mode::Wfm => {
                    self.screen = Screen::Step
                }
                x if x == Action::Audio as u8 => self.screen = Screen::Audio,
                x if x == Action::Settings as u8 => self.screen = Screen::More,
                x if x == Action::EnterFrequency as u8 => {
                    self.entry.clear();
                    self.screen = Screen::Frequency;
                }
                _ => {}
            }
        } else if screen == Screen::Frequency && key == 13 {
            if let Some(frequency) = parse_mhz(&self.entry) {
                next.frequency = frequency;
                self.screen = Screen::Home;
            }
        } else if screen == Screen::Frequency && key > 0 {
            let character = [
                b'1', b'2', b'3', b'4', b'5', b'<', b'6', b'7', b'8', b'9', b'0', b'.',
            ][usize::from(key - 1)];
            if character == b'<' {
                self.entry.pop();
            } else if character != b'.' || !self.entry.contains('.') {
                let _ = self.entry.push(char::from(character));
            }
        } else if key == 0 {
            self.screen = match screen {
                Screen::More => Screen::Home,
                Screen::Settings | Screen::Decoders => Screen::More,
                Screen::DecodersMore => Screen::Decoders,
                Screen::Decoder => {
                    let from_more = matches!(
                        self.decoder,
                        Some(
                            crate::lionel_decoder::DecoderKind::Ft4
                                | crate::lionel_decoder::DecoderKind::Wspr
                        )
                    );
                    self.decoder = None;
                    if from_more {
                        Screen::DecodersMore
                    } else {
                        Screen::Decoders
                    }
                }
                Screen::SettingsMore => Screen::Settings,
                Screen::RfInput => Screen::SettingsMore,
                Screen::Brightness
                | Screen::Deemphasis
                | Screen::Rotation
                | Screen::Theme
                | Screen::Time
                | Screen::Filter => Screen::Settings,
                Screen::CwPitch | Screen::Squelch => Screen::Audio,
                _ => Screen::Home,
            };
        } else {
            let index = usize::from(key - 1);
            match screen {
                Screen::Mode => {
                    next.mode = [
                        Mode::Lsb,
                        Mode::Usb,
                        Mode::Cw,
                        Mode::Am,
                        Mode::Nfm,
                        Mode::Wfm,
                    ][index];
                    self.screen = Screen::Home;
                }
                Screen::Filter if index < 3 => {
                    next.set_filter(settings.mode.filters()[index]);
                    self.screen = Screen::Settings;
                }
                Screen::Step if settings.mode == Mode::Wfm => self.screen = Screen::Home,
                Screen::Step if index < 5 => {
                    next.set_tuning_step([10, 100, 1000, 10000, 100000][index]);
                    self.screen = Screen::Home;
                }
                Screen::Audio => match index {
                    0 => next.volume = next.volume.saturating_sub(5),
                    1 => next.muted = !next.muted,
                    2 => next.volume = next.volume.saturating_add(5).min(100),
                    3 if settings.mode == Mode::Cw => self.screen = Screen::CwPitch,
                    3 if matches!(settings.mode, Mode::Nfm | Mode::Wfm) => {
                        self.screen = Screen::Squelch
                    }
                    _ => {}
                },
                Screen::More => match index {
                    0 => self.screen = Screen::Decoders,
                    1 => self.screen = Screen::Settings,
                    _ => {}
                },
                Screen::Decoders if index == 5 => self.screen = Screen::DecodersMore,
                Screen::Decoders | Screen::DecodersMore
                    if (screen == Screen::Decoders && index < 5)
                        || (screen == Screen::DecodersMore && index < 2) =>
                {
                    let first = if screen == Screen::Decoders { 1 } else { 6 };
                    self.decoder =
                        crate::lionel_decoder::DecoderKind::from_code(index as u32 + first);
                    self.decoder_text.clear();
                    self.decoder_page = 0;
                    self.decoder_page_count =
                        if self.decoder == Some(crate::lionel_decoder::DecoderKind::Rds) {
                            crate::lionel_rds::PAGE_COUNT
                        } else {
                            1
                        };
                    let _ = self.decoder_text.push_str("STARTING CORE");
                    self.screen = Screen::Decoder;
                }
                Screen::Decoder if index == 5 && self.decoder_page_count > 1 => {
                    self.decoder_page = (self.decoder_page + 1) % self.decoder_page_count.max(1);
                    self.decoder_text.clear();
                    let _ = self.decoder_text.push_str("LOADING");
                }
                Screen::Settings => match index {
                    0 => self.screen = Screen::Filter,
                    1 => self.screen = Screen::Brightness,
                    2 => self.screen = Screen::Time,
                    3 => self.screen = Screen::Rotation,
                    4 => self.screen = Screen::Theme,
                    5 => self.screen = Screen::SettingsMore,
                    _ => {}
                },
                Screen::SettingsMore => match index {
                    0 => self.screen = Screen::Deemphasis,
                    1 => self.screen = Screen::RfInput,
                    _ => {}
                },
                Screen::RfInput if index < 4 => {
                    next.rf_input = [2, 1, 3, 0][index];
                    self.screen = Screen::SettingsMore;
                }
                Screen::Gain => match index {
                    0 | 2 => {
                        let lf = next.controls().input.actual(next.frequency)
                            == crate::controls::RfInput::Lf;
                        let v = if lf {
                            &mut next.lf_gain
                        } else {
                            &mut next.rf_gain
                        };
                        *v = if index == 0 {
                            v.saturating_sub(1)
                        } else {
                            v.saturating_add(1).min(if lf { 15 } else { 38 })
                        };
                        next.rf_auto = false;
                    }
                    1 => next.rf_auto = true,
                    3 | 5 => {
                        next.if_gain = if index == 3 {
                            next.if_gain.saturating_sub(1)
                        } else {
                            next.if_gain.saturating_add(1).min(31)
                        };
                        next.if_auto = false;
                    }
                    4 => next.if_auto = true,
                    _ => {}
                },
                Screen::Brightness if index < 3 => {
                    next.brightness = [35, 65, 100][index];
                    self.screen = Screen::Settings;
                }
                Screen::Deemphasis if index < 2 => {
                    next.wfm_deemphasis_us = [50, 75][index];
                    self.screen = Screen::Settings;
                }
                Screen::Rotation if index < 5 => {
                    next.rotation = index as u8;
                    self.screen = Screen::Settings;
                }
                Screen::Theme if index < 5 => {
                    next.theme = index as u8;
                    self.screen = Screen::Settings;
                }
                Screen::Time if index < 5 => {
                    self.time_action = Some(
                        [
                            crate::lionel_rtc::Action::HourDown,
                            crate::lionel_rtc::Action::HourUp,
                            crate::lionel_rtc::Action::MinuteDown,
                            crate::lionel_rtc::Action::MinuteUp,
                            crate::lionel_rtc::Action::ZeroSeconds,
                        ][index],
                    );
                }
                Screen::CwPitch if index < 3 => {
                    next.cw_pitch = [500, 700, 900][index];
                    self.screen = Screen::Audio;
                }
                Screen::Squelch if index < 4 => {
                    next.squelch = [0, 10, 25, 50][index];
                    self.screen = Screen::Audio;
                }
                _ => {}
            }
        }
        (next != settings).then_some(next)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Action {
    EnterFrequency,
    TuneDown,
    TuneUp,
    Mode,
    Step,
    Gain,
    Audio,
    Settings,
}

pub fn hit(x: u16, y: u16) -> Option<Action> {
    if x >= 640 || y >= 172 {
        return None;
    }
    if y < 112 {
        return match x {
            0..=415 if y < 80 => Some(Action::EnterFrequency),
            416..=527 if y >= 24 => Some(Action::TuneDown),
            528..=639 if y >= 24 => Some(Action::TuneUp),
            _ => None,
        };
    }
    Some(match x / 128 {
        0 => Action::Mode,
        1 => Action::Step,
        2 => Action::Gain,
        3 => Action::Audio,
        _ => Action::Settings,
    })
}

#[derive(Default)]
pub struct Touch {
    pressed: Option<Action>,
}

impl Touch {
    pub fn down(&mut self, x: u16, y: u16) {
        self.pressed = hit(x, y);
    }

    pub fn cancel(&mut self) {
        self.pressed = None;
    }

    pub fn up(&mut self, x: u16, y: u16) -> Option<Action> {
        let pressed = self.pressed.take()?;
        (hit(x, y) == Some(pressed)).then_some(pressed)
    }
}

/// Wrap formatted decoder text without splitting UTF-8 code points.
pub(crate) fn draw_decoder_text<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    value: &str,
    x: i32,
    y: i32,
    columns: usize,
    lines: usize,
) -> Result<(), D::Error> {
    let style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let mut line: String<96> = String::new();
    let mut count = 0usize;
    let mut row = 0usize;
    for ch in value.chars() {
        if ch == '\n' || count == columns {
            Text::new(&line, Point::new(x, y + row as i32 * 24), style).draw(target)?;
            row += 1;
            if row == lines {
                return Ok(());
            }
            line.clear();
            count = 0;
            if ch == '\n' {
                continue;
            }
        }
        let _ = line.push(ch);
        count += 1;
    }
    if !line.is_empty() && row < lines {
        Text::new(&line, Point::new(x, y + row as i32 * 24), style).draw(target)?;
    }
    Ok(())
}

pub fn draw_home<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    settings: &Settings,
) -> Result<(), D::Error> {
    let background = PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6));
    let button = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    Rectangle::new(Point::zero(), Size::new(640, 172))
        .into_styled(background)
        .draw(target)?;
    for (x, width, height) in [
        (416, 112, 112),
        (528, 112, 112),
        (0, 128, 60),
        (128, 128, 60),
        (256, 128, 60),
        (384, 128, 60),
        (512, 128, 60),
    ] {
        let y = if height == 112 { 24 } else { 112 };
        let height = if height == 112 { 88 } else { height };
        Rectangle::new(Point::new(x + 1, y + 1), Size::new(width - 2, height - 2))
            .into_styled(button)
            .draw(target)?;
    }
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let frequency = crate::lionel::frequency_label(settings.frequency);
    let digit_style = PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24));
    let mut x = 10;
    for character in frequency.bytes() {
        if character == b'.' {
            Rectangle::new(Point::new(x + 2, 71), Size::new(5, 5))
                .into_styled(digit_style)
                .draw(target)?;
            x += 10;
            continue;
        }
        if character == b' ' {
            x += 10;
            continue;
        }
        let segments = [
            0b0111111, 0b0000110, 0b1011011, 0b1001111, 0b1100110, 0b1101101, 0b1111101, 0b0000111,
            0b1111111, 0b1101111,
        ][usize::from(character - b'0')];
        for (bit, dx, dy, width, height) in [
            (0, 4, 0, 18, 4),
            (1, 22, 4, 4, 21),
            (2, 22, 30, 4, 21),
            (3, 4, 51, 18, 4),
            (4, 0, 30, 4, 21),
            (5, 0, 4, 4, 21),
            (6, 4, 26, 18, 4),
        ] {
            if segments & (1 << bit) != 0 {
                Rectangle::new(Point::new(x + dx, 24 + dy), Size::new(width, height))
                    .into_styled(digit_style)
                    .draw(target)?;
            }
        }
        x += 30;
    }
    for (label, x, y) in [
        ("MHz", 348, 76),
        ("SIGNAL", 10, 100),
        ("-", 466, 65),
        ("+", 578, 65),
        ("MODE", 10, 145),
        ("STEP", 138, 145),
        ("RF/IF", 266, 145),
        ("AUDIO", 394, 145),
        ("MORE", 522, 145),
    ] {
        Text::new(label, Point::new(x, y), text).draw(target)?;
    }
    let mode = match settings.mode {
        Mode::Lsb => "LSB",
        Mode::Usb => "USB",
        Mode::Cw => "CW",
        Mode::Am => "AM",
        Mode::Nfm => "NFM",
        Mode::Wfm => "WFM",
    };
    Text::new(mode, Point::new(10, 165), text).draw(target)?;
    for (value, x, suffix) in [(settings.tuning_step(), 138, "Hz")] {
        let mut label: String<16> = String::new();
        let _ = write!(label, "{}{}", value, suffix);
        Text::new(&label, Point::new(x, 165), text).draw(target)?;
    }
    let mut gains: String<16> = String::new();
    if settings.rf_auto {
        let _ = gains.push_str("A/");
    } else {
        let level = if settings.controls().input.actual(settings.frequency)
            == crate::controls::RfInput::Lf
        {
            settings.lf_gain
        } else {
            settings.rf_gain
        };
        let _ = write!(gains, "{}/", level);
    }
    if settings.if_auto {
        let _ = gains.push('A');
    } else {
        let _ = write!(gains, "{}", settings.if_gain);
    }
    Text::new(&gains, Point::new(266, 165), text).draw(target)?;
    let mut audio: String<16> = String::new();
    if settings.muted {
        let _ = audio.push_str("MUTED");
    } else {
        let _ = write!(audio, "{}%", settings.volume);
    }
    Text::new(&audio, Point::new(394, 165), text).draw(target)?;
    Ok(())
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReceiverStatus {
    Starting,
    Ready,
    Fault,
}

pub const fn receiver_status(rf_ready: bool, speaker_primed: bool, fault: bool) -> ReceiverStatus {
    if fault {
        ReceiverStatus::Fault
    } else if rf_ready && speaker_primed {
        ReceiverStatus::Ready
    } else {
        ReceiverStatus::Starting
    }
}

/// Paint the relative signal meter and USB-recording indication.
pub fn draw_status<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    level: u8,
    recording: bool,
    ready: bool,
) -> Result<(), D::Error> {
    draw_status_state(
        target,
        level,
        recording,
        if ready {
            ReceiverStatus::Ready
        } else {
            ReceiverStatus::Fault
        },
    )
}

pub(crate) fn draw_charge<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    x: i32,
    charging: Option<bool>,
) -> Result<(), D::Error> {
    if charging == Some(true) {
        let c = PrimitiveStyle::with_fill(Rgb565::YELLOW);
        for (dx, y, w, h) in [(6, 2, 4, 5), (3, 6, 6, 4), (5, 10, 4, 4), (2, 13, 5, 5)] {
            Rectangle::new(Point::new(x + dx, y), Size::new(w, h))
                .into_styled(c)
                .draw(target)?;
        }
    } else if charging == Some(false) {
        Text::new(
            "-",
            Point::new(x, 18),
            MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
        )
        .draw(target)?;
    }
    Ok(())
}

pub fn draw_status_state<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    level: u8,
    recording: bool,
    status: ReceiverStatus,
) -> Result<(), D::Error> {
    let muted = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let active = PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24));
    Rectangle::new(Point::new(80, 89), Size::new(224, 12))
        .into_styled(muted)
        .draw(target)?;
    let width = 224 * u32::from(level.min(100)) / 100;
    if width != 0 {
        Rectangle::new(Point::new(80, 89), Size::new(width, 12))
            .into_styled(active)
            .draw(target)?;
    }
    if status != ReceiverStatus::Ready {
        let (label, color) = match status {
            ReceiverStatus::Starting => ("START", Rgb565::YELLOW),
            ReceiverStatus::Fault => ("RX ERR", Rgb565::RED),
            ReceiverStatus::Ready => unreachable!(),
        };
        let text = MonoTextStyle::new(&FONT_10X20, color);
        Text::new(label, Point::new(350, 101), text).draw(target)?;
    }
    if recording {
        let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
        Text::new("REC", Point::new(320, 101), text).draw(target)?;
    }
    Ok(())
}

/// The editor option corresponding to the last acknowledged receiver setting.
pub(crate) fn selected_index(screen: Screen, settings: &Settings) -> Option<usize> {
    match screen {
        Screen::Mode => Some(settings.mode.index()),
        Screen::Filter => settings
            .mode
            .filters()
            .iter()
            .position(|value| *value == settings.filter()),
        Screen::Step => [10, 100, 1_000, 10_000, 100_000]
            .iter()
            .position(|value| *value == settings.tuning_step()),
        Screen::Brightness => [35, 65, 100]
            .iter()
            .position(|value| *value == settings.brightness),
        Screen::Deemphasis => [50, 75]
            .iter()
            .position(|value| *value == settings.wfm_deemphasis_us),
        Screen::Rotation => Some(usize::from(settings.rotation)),
        Screen::RfInput => [2, 1, 3, 0]
            .iter()
            .position(|value| *value == settings.rf_input),
        Screen::Theme => Some(usize::from(settings.theme)),
        Screen::CwPitch => [500, 700, 900]
            .iter()
            .position(|value| *value == settings.cw_pitch),
        Screen::Squelch => [0, 10, 25, 50]
            .iter()
            .position(|value| *value == settings.squelch),
        Screen::Audio if settings.muted => Some(1),
        _ => None,
    }
}

fn audio_level_label(settings: &Settings) -> String<16> {
    let mut label = String::new();
    let _ = write!(
        label,
        "{} {}%",
        if settings.muted { "MUTED" } else { "VOL" },
        settings.volume
    );
    label
}

fn draw_content<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    let screen = panel.screen;
    if screen == Screen::Splash {
        Rectangle::new(Point::zero(), Size::new(640, 172))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6)))
            .draw(target)?;
        struct Scale<'a, D>(&'a mut D);
        impl<D: DrawTarget<Color = Rgb565>> OriginDimensions for Scale<'_, D> {
            fn size(&self) -> Size {
                Size::new(214, 58)
            }
        }
        impl<D: DrawTarget<Color = Rgb565>> DrawTarget for Scale<'_, D> {
            type Color = Rgb565;
            type Error = D::Error;
            fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(
                &mut self,
                pixels: I,
            ) -> Result<(), Self::Error> {
                for Pixel(p, c) in pixels {
                    Rectangle::new(p * 3, Size::new(3, 3))
                        .into_styled(PrimitiveStyle::with_fill(c))
                        .draw(self.0)?;
                }
                Ok(())
            }
        }
        Text::new(
            "LIONEL",
            Point::new(76, 26),
            MonoTextStyle::new(&FONT_10X20, Rgb565::new(18, 60, 24)),
        )
        .draw(&mut Scale(&mut *target))?;
        let mut info: String<64> = String::new();
        let _ = write!(
            info,
            "v{}  {} UTC",
            env!("CARGO_PKG_VERSION"),
            env!("LIONEL_BUILD_DATE")
        );
        Text::new(
            &info,
            Point::new(175, 145),
            MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
        )
        .draw(target)?;
        return Ok(());
    }
    if screen == Screen::Home {
        draw_home(target, settings)?;
        let outline = PrimitiveStyle::with_stroke(Rgb565::WHITE, 1);
        Rectangle::new(Point::new(550, 4), Size::new(30, 14))
            .into_styled(outline)
            .draw(target)?;
        Rectangle::new(Point::new(580, 8), Size::new(3, 6))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::WHITE))
            .draw(target)?;
        if let Some(mv) = panel.battery_mv {
            let bars = crate::lionel::battery_bars(mv);
            for n in 0..bars {
                Rectangle::new(Point::new(553 + i32::from(n) * 6, 7), Size::new(4, 8))
                    .into_styled(PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24)))
                    .draw(target)?;
            }
        }
        draw_charge(target, 600, panel.charging)?;
        let mut label: String<20> = String::new();
        if let Some(t) = panel.clock.filter(|t| t.valid) {
            let _ = write!(label, "{:02}:{:02}:{:02} UTC", t.hour, t.minute, t.second);
        } else {
            let _ = label.push_str("--:--:-- UTC");
        }
        Text::new(
            &label,
            Point::new(10, 17),
            MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
        )
        .draw(target)?;
        return Ok(());
    }
    let background = PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6));
    let button = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    Rectangle::new(Point::zero(), Size::new(640, 172))
        .into_styled(background)
        .draw(target)?;
    Rectangle::new(Point::new(1, 1), Size::new(126, 170))
        .into_styled(button)
        .draw(target)?;
    Text::new(
        if screen == Screen::Frequency {
            "CANCEL"
        } else {
            "BACK"
        },
        Point::new(15, 150),
        text,
    )
    .draw(target)?;
    if screen == Screen::Settings || screen == Screen::SettingsMore {
        Text::new(panel.save_label(*settings), Point::new(5, 25), text).draw(target)?;
    }
    if screen == Screen::Frequency {
        Text::new("ENTER", Point::new(15, 45), text).draw(target)?;
        Text::new(&panel.entry, Point::new(15, 70), text).draw(target)?;
        for (index, label) in ["1", "2", "3", "4", "5", "<", "6", "7", "8", "9", "0", "."]
            .into_iter()
            .enumerate()
        {
            let x = 128 + (index % 6) as i32 * 85;
            let y = (index / 6) as i32 * 86;
            Rectangle::new(Point::new(x + 1, y + 1), Size::new(83, 84))
                .into_styled(button)
                .draw(target)?;
            Text::new(label, Point::new(x + 35, y + 48), text).draw(target)?;
        }
        return Ok(());
    }
    if screen == Screen::Decoder {
        if let Some(kind) = panel.decoder {
            Text::new(kind.name(), Point::new(145, 40), text).draw(target)?;
            draw_decoder_text(target, &panel.decoder_text, 145, 65, 32, 4)?;
            if panel.decoder_page_count > 1 {
                Rectangle::new(Point::new(470, 88), Size::new(168, 82))
                    .into_styled(button)
                    .draw(target)?;
                Text::new("MORE", Point::new(490, 135), text).draw(target)?;
            }
        }
        return Ok(());
    }
    let labels = match screen {
        Screen::More => ["DECODERS", "SETTINGS", "", "", "", ""],
        Screen::Decoders => ["FT8", "DCF-77", "DCF-138", "RDS", "CW TEXT", "MORE"],
        Screen::DecodersMore => ["FT4", "WSPR", "", "", "", ""],
        Screen::Decoder => unreachable!(),
        Screen::Mode => ["LSB", "USB", "CW", "AM", "NFM", "WFM"],
        Screen::Filter => match settings.mode {
            Mode::Lsb | Mode::Usb => ["1800 Hz", "2400 Hz", "3000 Hz", "", "", ""],
            Mode::Cw => ["250 Hz", "500 Hz", "800 Hz", "", "", ""],
            Mode::Am => ["2500 Hz", "3500 Hz", "4500 Hz", "", "", ""],
            Mode::Nfm => ["2200 Hz", "2700 Hz", "3000 Hz", "", "", ""],
            Mode::Wfm => ["8 kHz", "12 kHz", "15 kHz", "", "", ""],
        },
        Screen::Step => ["10 Hz", "100 Hz", "1 kHz", "10 kHz", "100 kHz", ""],
        Screen::Audio => [
            "-5%",
            "MUTE",
            "+5%",
            match settings.mode {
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
        Screen::Gain => ["RF -", "RF AUTO", "RF +", "IF -", "IF AUTO", "IF +"],
        Screen::Brightness => ["35%", "65%", "100%", "", "", ""],
        Screen::Deemphasis => ["50 us", "75 us", "", "", "", ""],
        Screen::Rotation => ["0 DEG", "90 DEG", "180 DEG", "270 DEG", "AUTO", ""],
        Screen::Theme => ["AURORA", "AMBER NIGHT", "OCEAN", "RUBY", "DAYLIGHT", ""],
        Screen::Time => ["HOUR -", "HOUR +", "MIN -", "MIN +", "SEC = 0", ""],
        Screen::CwPitch => ["500 Hz", "700 Hz", "900 Hz", "", "", ""],
        Screen::Squelch => ["OFF", "10%", "25%", "50%", "", ""],
        Screen::Frequency => unreachable!(),
        Screen::Home => unreachable!(),
        Screen::Splash => unreachable!(),
    };
    for (index, label) in labels.into_iter().enumerate() {
        if label.is_empty() {
            continue;
        }
        let x = 128 + (index % 3) as i32 * 171;
        let y = (index / 3) as i32 * 86;
        Rectangle::new(Point::new(x + 1, y + 1), Size::new(169, 84))
            .into_styled(button)
            .draw(target)?;
        if selected_index(screen, settings) == Some(index) {
            Rectangle::new(Point::new(x + 3, y + 3), Size::new(165, 80))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
                .draw(target)?;
        }
        Text::new(label, Point::new(x + 10, y + 48), text).draw(target)?;
    }
    if screen == Screen::Audio {
        Text::new(&audio_level_label(settings), Point::new(309, 134), text).draw(target)?;
    }
    if screen == Screen::Gain {
        let mut rf: String<16> = String::new();
        let mut if_level: String<16> = String::new();
        if settings.rf_auto {
            let _ = rf.push_str("ON");
        } else {
            let _ = write!(
                rf,
                "MAN {}",
                if settings.controls().input.actual(settings.frequency)
                    == crate::controls::RfInput::Lf
                {
                    settings.lf_gain
                } else {
                    settings.rf_gain
                }
            );
        }
        if settings.if_auto {
            let _ = if_level.push_str("ON");
        } else {
            let _ = write!(if_level, "MAN {}", settings.if_gain);
        }
        Text::new(&rf, Point::new(309, 75), text).draw(target)?;
        Text::new(&if_level, Point::new(309, 161), text).draw(target)?;
    }
    if screen == Screen::Time {
        let mut label: String<16> = String::new();
        if let Some(t) = panel.clock.filter(|t| t.valid) {
            let _ = write!(label, "{:02}:{:02}:{:02}", t.hour, t.minute, t.second);
        } else {
            let _ = label.push_str("--:--:--");
        }
        Text::new(&label, Point::new(480, 150), text).draw(target)?;
    }
    Ok(())
}

/// Render the current screen with a visible outline while a key is held.
pub fn draw<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    let target = &mut ThemeTarget::new(target, settings.theme);
    if panel.orientation % 2 == 1 {
        return crate::lionel_portrait::draw(
            target,
            panel,
            settings,
            panel.meter,
            panel.recording,
            panel.ready,
        );
    }
    draw_content(target, panel, settings)?;
    if let Some(bounds) = panel.pressed_bounds() {
        Rectangle::new(
            bounds.top_left + Point::new(2, 2),
            bounds.size - Size::new(4, 4),
        )
        .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
        .draw(target)?;
    }
    Ok(())
}

impl Panel {
    /// Logical bounds of the held key, used for clipped press feedback.
    pub fn pressed_bounds(&self) -> Option<Rectangle> {
        if !self.inside_pressed {
            return None;
        }
        let Some((screen, key)) = self.pressed.filter(|(screen, _)| *screen == self.screen) else {
            return None;
        };
        let (x, y, width, height) = if screen == Screen::Home {
            match key {
                k if k == Action::EnterFrequency as u8 => (0, 0, 416, 80),
                k if k == Action::TuneDown as u8 => (416, 24, 112, 88),
                k if k == Action::TuneUp as u8 => (528, 24, 112, 88),
                k if k >= Action::Mode as u8 && k <= Action::Settings as u8 => {
                    (i32::from(k - Action::Mode as u8) * 128, 112, 128, 60)
                }
                _ => return None,
            }
        } else if screen == Screen::Frequency {
            match key {
                0 => (0, 86, 128, 86),
                13 => (0, 0, 128, 86),
                1..=12 => {
                    let index = i32::from(key - 1);
                    (128 + index % 6 * 85, index / 6 * 86, 85, 86)
                }
                _ => return None,
            }
        } else if key == 0 {
            (0, 0, 128, 172)
        } else {
            let index = i32::from(key - 1);
            (128 + index % 3 * 171, index / 3 * 86, 171, 86)
        };
        Some(Rectangle::new(Point::new(x, y), Size::new(width, height)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn audio_editor_reports_level_even_when_muted() {
        let mut settings = Settings::default();
        assert_eq!(audio_level_label(&settings), "VOL 55%");
        settings.volume = 100;
        assert_eq!(audio_level_label(&settings), "VOL 100%");
        settings.muted = true;
        assert_eq!(audio_level_label(&settings), "MUTED 100%");
    }

    #[test]
    fn receiver_status_requires_primed_speaker_and_reports_faults() {
        assert_eq!(
            receiver_status(false, false, false),
            ReceiverStatus::Starting
        );
        assert_eq!(
            receiver_status(true, false, false),
            ReceiverStatus::Starting
        );
        assert_eq!(receiver_status(true, true, false), ReceiverStatus::Ready);
        assert_eq!(receiver_status(true, true, true), ReceiverStatus::Fault);
    }

    #[test]
    fn save_indicator_tracks_applied_and_persisted_settings() {
        let mut panel = Panel::default();
        let original = Settings::default();
        let mut changed = original;
        changed.frequency += 100;
        assert_eq!(panel.save_label(original), "UNSAVED");
        assert!(panel.set_saved_settings(Some(original)));
        panel.save_completed(true);
        assert_eq!(panel.save_label(original), "SAVED");
        panel.settings_changed();
        assert_eq!(panel.save_label(changed), "UNSAVED");
        assert_eq!(panel.save_label(original), "SAVED");
        panel.save_completed(false);
        assert_eq!(panel.save_label(changed), "SAVE FAILED");
        panel.settings_changed();
        assert_eq!(panel.save_label(changed), "UNSAVED");
        panel.set_saved_settings(Some(changed));
        panel.save_completed(true);
        assert_eq!(panel.save_label(changed), "SAVED");
    }

    #[test]
    fn editors_mark_the_acknowledged_values() {
        let mut settings = Settings::default();
        assert_eq!(selected_index(Screen::Mode, &settings), Some(1));
        assert_eq!(selected_index(Screen::Filter, &settings), Some(1));
        assert_eq!(selected_index(Screen::Step, &settings), Some(1));
        assert_eq!(selected_index(Screen::Brightness, &settings), Some(2));
        assert_eq!(selected_index(Screen::Deemphasis, &settings), Some(0));
        assert_eq!(selected_index(Screen::CwPitch, &settings), Some(1));
        assert_eq!(selected_index(Screen::Squelch, &settings), Some(0));
        assert_eq!(selected_index(Screen::Audio, &settings), None);
        settings.mode = Mode::Wfm;
        settings.set_filter(15_000);
        settings.muted = true;
        assert_eq!(selected_index(Screen::Mode, &settings), Some(5));
        assert_eq!(selected_index(Screen::Filter, &settings), Some(2));
        assert_eq!(selected_index(Screen::Audio, &settings), Some(1));
    }

    #[test]
    fn both_fm_modes_expose_and_apply_squelch() {
        for mode in [Mode::Nfm, Mode::Wfm] {
            let settings = Settings {
                mode,
                ..Settings::default()
            };
            let mut panel = Panel::default();
            panel.down(450, 160);
            panel.up(450, 160, settings);
            assert_eq!(panel.screen, Screen::Audio);
            panel.down(200, 130);
            panel.up(200, 130, settings);
            assert_eq!(panel.screen, Screen::Squelch);
            panel.down(500, 40);
            let changed = panel.up(500, 40, settings).unwrap();
            assert_eq!(changed.squelch, 25);
            assert_eq!(panel.screen, Screen::Audio);
        }
    }

    #[test]
    fn wfm_step_button_cannot_change_step_even_after_a_remote_mode_change() {
        let narrow = Settings::default();
        let wide = Settings {
            mode: Mode::Wfm,
            ..narrow
        };
        let mut panel = Panel::default();
        panel.down(180, 140);
        assert_eq!(panel.up(180, 140, wide), None);
        assert_eq!(panel.screen, Screen::Home);
        panel.down(180, 140);
        panel.up(180, 140, narrow);
        assert_eq!(panel.screen, Screen::Step);
        panel.down(200, 40);
        assert_eq!(panel.up(200, 40, wide), None);
        assert_eq!(panel.screen, Screen::Home);
        assert_eq!(wide.tuning_step(), 50_000);
    }

    #[test]
    fn activation_requires_release_on_same_key() {
        let mut touch = Touch::default();
        touch.down(527, 40);
        assert_eq!(touch.up(528, 40), None);
        touch.down(528, 40);
        assert_eq!(touch.up(528, 40), Some(Action::TuneUp));
        assert_eq!(touch.up(528, 40), None);
        assert_eq!(hit(640, 0), None);
        assert_eq!(hit(511, 171), Some(Action::Audio));
        assert_eq!(hit(512, 171), Some(Action::Settings));
    }

    #[test]
    fn mode_selection_returns_a_candidate_without_changing_receiver_state() {
        let mut panel = Panel::default();
        let original = Settings::default();
        panel.down(10, 130);
        assert_eq!(panel.up(10, 130, original), None);
        assert_eq!(panel.screen, Screen::Mode);
        panel.down(500, 130);
        let candidate = panel.up(500, 130, original).unwrap();
        assert_eq!(candidate.mode, Mode::Wfm);
        assert_eq!(original.mode, Mode::Usb);
        assert_eq!(panel.screen, Screen::Home);
    }

    #[test]
    fn keypad_commits_exact_frequency_and_cancel_preserves_latest_state() {
        let mut panel = Panel::default();
        let original = Settings::default();
        panel.down(10, 10);
        panel.up(10, 10, original);
        assert_eq!(panel.screen, Screen::Frequency);
        // 7 . 0 7 4
        for (x, y) in [(220, 130), (600, 130), (510, 130), (220, 130), (390, 40)] {
            panel.down(x, y);
            assert_eq!(panel.up(x, y, original), None);
        }
        panel.down(10, 20);
        let next = panel.up(10, 20, original).unwrap();
        assert_eq!(next.frequency, 7_074_000);
        assert_eq!(panel.screen, Screen::Home);
    }

    #[test]
    fn timed_decoders_open_from_the_second_menu_and_can_page() {
        use crate::lionel_decoder::DecoderKind;
        let settings = Settings::default();
        for (kind, x) in [(DecoderKind::Ft4, 200), (DecoderKind::Wspr, 350)] {
            let mut panel = Panel::default();
            panel.screen = Screen::Decoders;
            panel.down(550, 130);
            panel.up(550, 130, settings);
            assert_eq!(panel.screen, Screen::DecodersMore);
            panel.down(x, 40);
            panel.up(x, 40, settings);
            assert_eq!(panel.decoder, Some(kind));
            panel.decoder_page_count = 2;
            panel.down(550, 130);
            panel.up(550, 130, settings);
            assert_eq!(panel.decoder_page, 1);
            panel.down(20, 40);
            panel.up(20, 40, settings);
            assert_eq!(panel.decoder, None);
            assert_eq!(panel.screen, Screen::DecodersMore);
        }
    }

    #[test]
    fn rotation_setting_selects_and_returns() {
        let mut panel = Panel::default();
        let settings = Settings::default();
        panel.down(600, 130);
        panel.up(600, 130, settings);
        assert_eq!(panel.screen, Screen::More);
        panel.down(350, 40);
        panel.up(350, 40, settings);
        assert_eq!(panel.screen, Screen::Settings);
        panel.down(200, 130);
        assert_eq!(panel.up(200, 130, settings), None);
        assert_eq!(panel.screen, Screen::Rotation);
        panel.down(350, 40);
        let next = panel.up(350, 40, settings).unwrap();
        assert_eq!(next.rotation, 1);
        assert_eq!(panel.screen, Screen::Settings);
    }

    #[test]
    fn rotation_editor_exposes_all_four_orientations_and_auto() {
        let settings = Settings::default();
        for (value, (x, y)) in [
            (0, (200, 40)),
            (1, (350, 40)),
            (2, (550, 40)),
            (3, (200, 130)),
            (4, (350, 130)),
        ] {
            let mut panel = Panel::default();
            panel.screen = Screen::Rotation;
            panel.down(x, y);
            let next = panel.up(x, y, settings);
            if value == 0 {
                assert_eq!(next, None)
            } else {
                assert_eq!(next.unwrap().rotation, value)
            }
            assert_eq!(panel.screen, Screen::Settings);
        }
    }

    #[test]
    fn theme_editor_selects_each_saved_palette() {
        let settings = Settings::default();
        for (i, (x, y)) in [(200, 40), (350, 40), (550, 40), (200, 130), (350, 130)]
            .into_iter()
            .enumerate()
        {
            let mut panel = Panel::default();
            panel.screen = Screen::Settings;
            panel.down(350, 130);
            panel.up(350, 130, settings);
            assert_eq!(panel.screen, Screen::Theme);
            panel.down(x, y);
            let next = panel.up(x, y, settings);
            if i == 0 {
                assert_eq!(next, None);
            } else {
                assert_eq!(next.unwrap().theme, i as u8);
            }
            assert_eq!(panel.screen, Screen::Settings);
        }
    }

    #[test]
    fn time_editor_emits_all_five_actions() {
        use crate::lionel_rtc::Action;
        let settings = Settings::default();
        let mut panel = Panel::default();
        panel.screen = Screen::Settings;
        panel.down(550, 40);
        panel.up(550, 40, settings);
        assert_eq!(panel.screen, Screen::Time);
        for (x, y, expected) in [
            (200, 40, Action::HourDown),
            (350, 40, Action::HourUp),
            (550, 40, Action::MinuteDown),
            (200, 130, Action::MinuteUp),
            (350, 130, Action::ZeroSeconds),
        ] {
            panel.down(x, y);
            assert_eq!(panel.up(x, y, settings), None);
            assert_eq!(panel.take_time_action(), Some(expected));
            assert_eq!(panel.take_time_action(), None);
        }
    }

    #[test]
    fn themes_have_distinct_readable_foreground_and_background() {
        let mut colors = [(Rgb565::BLACK, Rgb565::BLACK); 5];
        for theme in 0..5 {
            let mut placeholder = ();
            let t = ThemeTarget::new(&mut placeholder, theme as u8);
            colors[theme] = (t.color(Rgb565::new(1, 6, 6)), t.color(Rgb565::WHITE));
            assert_ne!(colors[theme].0, colors[theme].1);
        }
        for i in 0..5 {
            for j in i + 1..5 {
                assert_ne!(colors[i], colors[j]);
            }
        }
    }
}
