//! Portrait layout and translation to the common panel's logical actions.
use crate::lionel::{Mode, Settings};
use crate::lionel_ui::{NAVIGATION, Panel, Screen};
use core::fmt::Write;
use embedded_graphics::{
    mono_font::{MonoTextStyle, ascii::FONT_10X20},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::Text,
};
use heapless::String;

const AUDIO_TRACK_TOP: u16 = 154;
const AUDIO_TRACK_BOTTOM: u16 = 525;
const AUDIO_VOLUME_X: i32 = 34;
const AUDIO_SQL_X: i32 = 96;
const AUDIO_METER_X: i32 = 145;
const AUDIO_AGC_TOGGLE: Rectangle = Rectangle::new(Point::new(6, 555), Size::new(56, 58));
const AUDIO_SQL_TOGGLE: Rectangle = Rectangle::new(Point::new(66, 555), Size::new(98, 58));
pub(crate) const BACK: Rectangle = Rectangle::new(Point::new(5, 3), Size::new(162, 48));

fn home_button(row: usize) -> Rectangle {
    Rectangle::new(Point::new(7, 290 + row as i32 * 70), Size::new(158, 64))
}

// The wide menus have an extra column above Back. In portrait those
// controls get their own rows, before the final navigation button.
fn menu_rows(screen: Screen, drm: bool) -> Option<impl Iterator<Item = (u8, &'static str, Rectangle)>> {
    use crate::lionel_ui::{
        CW_VISUAL_KEY, DECODERS_EXTRA_KEY, DSC_KEY, EXTRA_DECODER_LABELS,
        MORE_DEMO_KEY, MORE_USB_DRIVE, USB_DRIVE_SUPPORTED,
    };
    let (keys, labels): (&[u8], [&str; 6]) = match screen {
        Screen::More if !cfg!(feature = "basic-receiver") => (
            if USB_DRIVE_SUPPORTED {
                &[1, 2, 3, 4, 5, MORE_USB_DRIVE, MORE_DEMO_KEY, 6]
            } else {
                &[1, 2, 3, 4, 5, MORE_DEMO_KEY, 6]
            },
            ["SETTINGS", "DECODERS", "RDS", "RF SPC", "AUDIO SPC", if drm { "MORE..." } else { "" }],
        ),
        Screen::Decoders => (
            &[1, 2, 3, 4, 5, CW_VISUAL_KEY, 6],
            ["FT8", "DCF", "PINNEBERG", "RDS", "DMR", "MORE..."],
        ),
        Screen::DecodersMore => (
            &[1, 2, 3, 4, 5, 6, DECODERS_EXTRA_KEY],
            ["FT4", "WSPR", "FST4W-120", if drm { "DRM A" } else { "" },
             if drm { "DRM B" } else { "" }, if drm { "DRM E" } else { "" }],
        ),
        Screen::DecodersExtra => (&[1, 2, 3, 4, 5, 6, DSC_KEY], EXTRA_DECODER_LABELS),
        _ => return None,
    };
    let step = if keys.len() == 8 { 72 } else { 82 };
    Some(keys.iter().enumerate().filter_map(move |(row, &key)| {
        let label = match key {
            MORE_USB_DRIVE => "USB DRIVE",
            MORE_DEMO_KEY => "DEMO",
            CW_VISUAL_KEY => "CW VISUAL",
            DECODERS_EXTRA_KEY => "MORE...",
            DSC_KEY => "HF DSC",
            _ => labels[usize::from(key - 1)],
        };
        let bounds = Rectangle::new(Point::new(5, 60 + row as i32 * step), Size::new(162, step as u32 - 7));
        (!label.is_empty()).then_some((key, label, bounds))
    }))
}

fn audio_slider_point(key: u8, y: u16) -> (u16, u16) {
    let position = u32::from(AUDIO_TRACK_BOTTOM - y.clamp(AUDIO_TRACK_TOP, AUDIO_TRACK_BOTTOM));
    let length = u32::from(AUDIO_TRACK_BOTTOM - AUDIO_TRACK_TOP);
    if key == 14 {
        (168 + (position * 440 / length) as u16, 50)
    } else {
        (320 + (position * 288 / length) as u16, 141)
    }
}

pub(crate) fn audio_gesture(x: u16, y: u16, key: u8) -> Option<(u16, u16)> {
    // Take hold of a slider by starting inside its lane. Once captured,
    // vertical motion controls its value even if the finger drifts sideways.
    match key {
        14 | 16 => Some(audio_slider_point(key, y)),
        0 if BACK.offset(8).contains(Point::new(i32::from(x), i32::from(y))) => Some((50, 140)),
        _ => None,
    }
}

pub(crate) fn dmr_volume_point(x: u16, y: u16) -> Option<(u16, u16)> {
    use crate::lionel_drm::{VOLUME_DOWN, VOLUME_UP, dmr_portrait_volume_bounds, playback_control_bounds};
    let point = Point::new(i32::from(x), i32::from(y));
    let key = [VOLUME_DOWN, VOLUME_UP].into_iter().find(|&key| {
        dmr_portrait_volume_bounds(key).is_some_and(|bounds| bounds.contains(point))
    })?;
    let logical = playback_control_bounds(false, key)?.center();
    Some((logical.x as u16, logical.y as u16))
}

/// Map portrait controls onto the existing shared landscape state machine.
pub(crate) fn rds_af_point(panel: &Panel, x: u16, y: u16) -> Option<(u16, u16)> {
    use crate::lionel_analyzer_ui::{af_bounds, af_key};
    if !panel.is_rds_af_page() {
        return None;
    }
    let point = Point::new(i32::from(x), i32::from(y));
    let key = af_key(true, point)?;
    let logical = af_bounds(false, key)?.center();
    Some((logical.x as u16, logical.y as u16))
}

pub fn logical_in_mode(panel: &Panel, x: u16, y: u16, mode: Mode) -> Option<(u16, u16)> {
    let screen = panel.screen;
    if mode.supports_audio_agc() && matches!(screen, Screen::Audio | Screen::Squelch)
        && AUDIO_AGC_TOGGLE.contains(Point::new(i32::from(x), i32::from(y)))
    {
        return Some((178, 120));
    }
    logical_with_drm(screen, x, y, panel.drm_available)
}

pub fn logical(screen: Screen, x: u16, y: u16) -> Option<(u16, u16)> {
    logical_with_drm(screen, x, y, true)
}

fn logical_with_drm(screen: Screen, x: u16, y: u16, drm: bool) -> Option<(u16, u16)> {
    if x >= 172 || y >= 640 {
        return None;
    }
    if screen == Screen::DecoderHistory {
        return crate::lionel_ui::portrait_history_point(x, y);
    }
    if screen == Screen::Home {
        return match y {
            29..=133 if (5..167).contains(&x) => Some((10,40)),
            142..=205 if (7..82).contains(&x)||(90..165).contains(&x) => Some((if x<86 {470} else {580},40)),
            _ => (0..5).find(|&i| home_button(i).contains(Point::new(x.into(), y.into())))
                .map(|i| (64 + i as u16 * 128, 140)),
        };
    }
    if screen.has_playback_controls()
        && let Some(key) = crate::lionel_drm::playback_control(true, x, y)
    {
        let point = crate::lionel_drm::playback_control_bounds(false, key)?.center();
        return Some((point.x as u16, point.y as u16));
    }
    if screen == Screen::StationDecoder {
        let point = Point::new(i32::from(x), i32::from(y));
        let logical = crate::lionel_ui::station_selector_bounds(false).center();
        return crate::lionel_ui::station_selector_bounds(true)
            .contains(point).then_some((logical.x as u16, logical.y as u16));
    }
    if screen.is_drm_playback() && y >= 522 {
        return None;
    }
    if screen == Screen::DecoderPresets {
        use crate::lionel_ui::{decoder_preset_bounds, decoder_preset_key};
        let key = decoder_preset_key(true, Point::new(i32::from(x), i32::from(y)))?;
        let center = decoder_preset_bounds(false, key)?.center();
        return Some((center.x as u16, center.y as u16));
    }
    if screen == Screen::Time {
        let point = Point::new(i32::from(x), i32::from(y));
        if crate::lionel_ui::time_autoset_bounds(true).contains(point) {
            return Some((50, 40));
        }
        if crate::lionel_ui::time_back_bounds(true).contains(point) {
            return Some((50, 140));
        }
    }
    // The top strip is reserved for Back, including the bezel-side margin.
    if matches!(screen, Screen::Audio | Screen::Squelch) && y < 60 {
        return Some((50, 140));
    }
    if y < 54 {
        return (screen != Screen::Time && !screen.is_drm_playback() && BACK.contains(Point::new(i32::from(x), i32::from(y))))
            .then_some((50, if screen == Screen::Frequency { 20 } else { 140 }));
    }
    if screen == Screen::DeviceInfo {
        return None;
    }
    if screen == Screen::UsbDrive { return None; }
    if let Some(mut rows) = menu_rows(screen, drm) {
        use crate::lionel_ui::{MORE_DEMO_KEY, MORE_USB_DRIVE};
        let point = Point::new(x.into(), y.into());
        let (key, _, _) = rows.find(|(_, _, rect)| rect.contains(point))?;
        return Some(match key {
            MORE_DEMO_KEY => (510, 130),
            MORE_USB_DRIVE => (60, 40),
            6 if screen == Screen::More => (600, 130),
            1..=6 => {
                let i = u16::from(key - 1);
                (158 + (i % 3) * 171, 40 + (i / 3) * 86)
            }
            _ => (55, 40),
        });
    }
    if matches!(screen, Screen::DrmStations | Screen::DrmScan) {
        let key = crate::lionel_drm_schedule::key(true, x, y)?;
        let center = crate::lionel_drm_schedule::bounds(false, key)?.center();
        return Some((center.x as u16, center.y as u16));
    }
    if screen == Screen::RdsDetails {
        use crate::lionel_analyzer_ui::rds_more_bounds;
        let point = Point::new(i32::from(x), i32::from(y));
        return rds_more_bounds(true).contains(point).then_some((550, 130));
    }
    if screen == Screen::Decoder {
        return match y {
            460..=531 => Some((550, 130)),
            548..=619 => Some((550, 40)),
            _ => None,
        };
    }
    if screen == Screen::Drm {
        if !(5..167).contains(&x) { return None; }
        return match y {
            316..=371 => {
                use crate::lionel_drm::favorite_button_bounds;
                if favorite_button_bounds(true).contains(Point::new(i32::from(x), i32::from(y))) {
                    let p = favorite_button_bounds(false).center();
                    Some((p.x as u16, p.y as u16))
                } else {
                    (x < 83).then_some((160, 130))
                }
            }
            380..=451 => Some((330, 130)),
            460..=517 => Some((550, 130)),
            _ => None,
        };
    }
    if matches!(screen, Screen::DrmServices | Screen::DrmJournaline) {
        use crate::lionel_drm::portrait_option_bounds;
        let point = Point::new(i32::from(x), i32::from(y));
        let index = (0..6).find(|&index| portrait_option_bounds(index).contains(point))? as u16;
        return Some((128 + (index % 3) * 171 + 30, (index / 3) * 86 + 40));
    }
    if matches!(screen,Screen::Gain|Screen::LfAntenna) {
        if screen==Screen::Gain && (5..=75).contains(&x) {
            if (108..=198).contains(&y) {return Some((200,40));}
            if (228..=318).contains(&y) {return Some((200,130));}
        }
        let left=if screen==Screen::Gain {82} else {16};
        if (left..=160).contains(&x) {
            let xx=304+(u32::from(x-left)*320/u32::from(160-left)) as u16;
            if (135..=190).contains(&y) {return Some((xx,57));}
            if (255..=310).contains(&y) {return Some((xx,143));}
        }
        return None;
    }
    if matches!(screen, Screen::Audio | Screen::Squelch) {
        if AUDIO_SQL_TOGGLE.contains(Point::new(i32::from(x), i32::from(y))) {
            return Some((250, 120));
        }
        if !(AUDIO_TRACK_TOP - 12..=AUDIO_TRACK_BOTTOM + 12).contains(&y) {
            return None;
        }
        return match x {
            8..=60 => Some(audio_slider_point(14, y)),
            72..=119 => Some(audio_slider_point(16, y)),
            _ => None,
        };
    }
    if screen == Screen::Frequency {
        if (54..130).contains(&y) && (5..167).contains(&x) {
            return Some((50,100));
        }
        if !(140..620).contains(&y) || (y - 140) % 120 >= 112 || !(1..55).contains(&(x % 57)) || x >= 171 {
            return None;
        }
        let row = (y - 140) / 120;
        let col = x / 57;
        let visual=usize::from(row*3+col);
        let index=crate::lionel_ui::PORTRAIT_FREQUENCY_KEYS[visual] as u16;
        return Some(crate::lionel_ui::frequency_key_point(index as usize));
    }
    if !(60..540).contains(&y) {
        return None;
    }
    let index = (y - 60) / 80;
    let index = if screen == Screen::Time {
        *crate::lionel_ui::PORTRAIT_TIME_ORDER.get(usize::from(index))? as u16
    } else {
        index
    };
    ((5..167).contains(&x) && (y - 60) % 80 < 72)
        .then_some((128 + (index % 3) * 171 + 30, (index / 3) * 86 + 40))
}

pub(crate) fn press_outline<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    key: u8,
    bounds: Rectangle,
) -> Result<(), D::Error> {
    if panel.pressed_key() == Some(key) {
        Rectangle::new(bounds.top_left + Point::new(2, 2), bounds.size - Size::new(4, 4))
            .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
            .draw(target)?;
    }
    Ok(())
}

fn draw_audio<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    use crate::lionel_ui::{
        ACCENT, AUDIO_AGC, AUDIO_COMPACT_SQUELCH, AUDIO_SQUELCH, DIM,
        draw_audio_toggle, draw_medium_text, volume_position,
    };
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let (volume, volume_fill) = volume_position(settings);
    let enabled = settings.squelch_is_enabled();
    for (x, label) in [(AUDIO_VOLUME_X, "VOL"), (AUDIO_SQL_X, "SQL"), (AUDIO_METER_X, "SIG")] {
        draw_medium_text(target, label, Point::new(x - 22, 78), Rgb565::WHITE)?;
    }
    for (x, value, color) in [(AUDIO_VOLUME_X, volume, Rgb565::WHITE),
        (AUDIO_SQL_X, settings.squelch_level(), if enabled { Rgb565::WHITE } else { DIM })]
    {
        let mut label = String::<4>::new();
        let _ = write!(label, "{value}%");
        Text::new(&label, Point::new(x - label.len() as i32 * 5, 137),
            MonoTextStyle::new(&FONT_10X20, color)).draw(target)?;
    }
    let bottom = i32::from(AUDIO_TRACK_BOTTOM);
    let height = u32::from(AUDIO_TRACK_BOTTOM - AUDIO_TRACK_TOP);
    for (x, width, value, key, active) in [
        (AUDIO_VOLUME_X, 24, volume_fill, Some(14), true),
        (AUDIO_SQL_X, 16, u32::from(settings.squelch_level()), Some(16), enabled),
        (AUDIO_METER_X, 12, u32::from(panel.meter.min(100)), None, true),
    ] {
        let left = x - width as i32 / 2;
        let top = i32::from(AUDIO_TRACK_TOP);
        let fill = height * value / 100;
        let thumb_y = bottom - fill as i32;
        let track = Rectangle::new(Point::new(left, top), Size::new(width, height));
        track.into_styled(PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10))).draw(target)?;
        Rectangle::new(Point::new(left, thumb_y), Size::new(width, fill))
            .into_styled(PrimitiveStyle::with_fill(if active { ACCENT } else { DIM }))
            .draw(target)?;
        if let Some(key) = key {
            Rectangle::new(Point::new(left - 5, thumb_y - 5), Size::new(width + 10, 11))
                .into_styled(PrimitiveStyle::with_fill(if active { Rgb565::WHITE } else { DIM }))
                .draw(target)?;
            if active {
                press_outline(target, panel, key, Rectangle::new(
                    Point::new(left - 9, top - 10), Size::new(width + 18, height + 21),
                ))?;
            }
        }
    }
    let squelch_key = if settings.mode.supports_audio_agc() {
        draw_audio_toggle(target, "AGC", settings.audio_agc_mode().label(), AUDIO_AGC_TOGGLE)?;
        press_outline(target, panel, AUDIO_AGC, AUDIO_AGC_TOGGLE)?;
        AUDIO_COMPACT_SQUELCH
    } else {
        AUDIO_SQUELCH
    };
    AUDIO_SQL_TOGGLE.into_styled(PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10))).draw(target)?;
    let label = if enabled { "SQL ON" } else { "SQL OFF" };
    let center = AUDIO_SQL_TOGGLE.center();
    Text::new(label, Point::new(center.x - label.len() as i32 * 5, center.y + 5), text)
        .draw(target)?;
    press_outline(target, panel, squelch_key, AUDIO_SQL_TOGGLE)
}

pub fn draw_receive_status<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    recording: bool,
) -> Result<(), D::Error> {
    Rectangle::new(Point::new(5, 209), Size::new(162, 36))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6)))
        .draw(target)?;
    crate::lionel_ui::draw_signal_meter(target, panel, settings,
        Point::new(8, 226), Rectangle::new(Point::new(8,235), Size::new(156,8)))?;
    crate::lionel_ui::draw_recording(target, Point::new(122, 226), recording)
}

pub(crate) fn draw_dial<D: DrawTarget<Color = Rgb565>>(target: &mut D, panel: &Panel, s: &Settings) -> Result<(), D::Error> {
    let area = Rectangle::new(Point::new(5, 29), Size::new(162, 105));
    target.fill_solid(&area, Rgb565::new(3, 13, 10))?;
    let heading = if s.mode == Mode::Wfm && panel.home_rds(s.frequency).station.is_some() { "Station:" } else { "Frequency:" };
    Text::with_alignment(heading, Point::new(86,45), MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
        embedded_graphics::text::Alignment::Center).draw(target)?;
    crate::lionel_ui::draw_frequency(target, panel, s, true)
}

pub fn draw<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    s: &Settings,
    _level: u8,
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
        }
        Text::new(&clock, Point::new(18, 18), text).draw(target)?;
        Rectangle::new(Point::new(134, 5), Size::new(30, 14))
            .into_styled(PrimitiveStyle::with_stroke(Rgb565::WHITE, 1))
            .draw(target)?;
        Rectangle::new(Point::new(164, 9), Size::new(3, 6))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::WHITE))
            .draw(target)?;
        if let Some(mv) = panel.battery_mv {
            let bars = panel.battery_bars.unwrap_or_else(||crate::lionel::battery_bars(mv));
            for i in 0..bars {
                Rectangle::new(Point::new(137 + i32::from(i) * 6, 8), Size::new(4, 8))
                    .into_styled(PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24)))
                    .draw(target)?;
            }
        }
        crate::lionel_ui::draw_charge(target, 110, panel.charging)?;
        draw_dial(target, panel, s)?;
        draw_receive_status(target, panel, s, recording)?;
        let mut antenna=String::<16>::new();let _=write!(antenna,"Antenna: {}",s.antenna_label());
        Text::new(&antenna,Point::new((172-antenna.len() as i32*10)/2,268),text).draw(target)?;
        crate::lionel_ui::draw_home_arrows(target, true, None)?;
        let baseline = |row| home_button(row).center().y + 6;
        for (i, label) in ["MODE", "STEP", "RF/IF", "AUDIO", "MORE..."]
            .iter()
            .enumerate()
        {
            home_button(i)
                .into_styled(btn)
                .draw(target)?;
            let style = if *label == "MORE..." { MonoTextStyle::new(&FONT_10X20, NAVIGATION) } else { text };
            Text::new(label, Point::new(16, baseline(i)), style).draw(target)?;
        }
        let mode = match s.mode {
            Mode::Lsb => "LSB",
            Mode::Usb => "USB",
            Mode::Cw => "CW",
            Mode::Am => s.am_detector.mode_label(),
            Mode::Nfm => "NFM",
            Mode::Wfm => "WFM",
        };
        Text::new(mode, Point::new(93, baseline(0)), accent).draw(target)?;
        let mut step: String<16> = String::new();
        if s.tuning_step()>=1000 {let _=write!(step,"{}kHz",s.tuning_step()/1000);} else {let _=write!(step,"{}Hz",s.tuning_step());}
        Text::new(&step, Point::new(88, baseline(1)), accent).draw(target)?;
        let mut gain: String<12> = String::new();
        if s.gain().rf_auto {
            let _ = gain.push_str("A/");
        } else {
            let v = if s.controls().input.actual(s.frequency) == crate::controls::RfInput::Lf {
                s.gain_profiles[2].rf
            } else {
                s.gain().rf
            };
            let _ = write!(gain, "{v}/");
        }
        if s.gain().if_auto {
            let _ = gain.push('A');
        } else {
            let _ = write!(gain, "{}", s.gain().if_code);
        }
        Text::new(&gain, Point::new(95, baseline(2)), accent).draw(target)?;
        Text::new(&crate::lionel_ui::audio_label(s,panel.quick_muted),Point::new(95, baseline(3)),accent).draw(target)?;
        if panel.seeking || !ready {
            let status = if panel.seeking { "SEARCH" } else { "START / ERR" };
            Text::new(status, Point::new(92, baseline(4) - 2),
                MonoTextStyle::new(&embedded_graphics::mono_font::ascii::FONT_6X10, Rgb565::WHITE))
                .draw(target)?;
        }
        if let Some(k) = panel.pressed_key() {
            use crate::lionel_ui::Action;
            let bounds = if k == Action::EnterFrequency as u8 {
                Some((5,29,162,105))
            } else if k == Action::TuneDown as u8 {
                Some((7,142,75,64))
            } else if k == Action::TuneUp as u8 {
                Some((90,142,75,64))
            } else if k >= Action::Mode as u8 && k <= Action::Settings as u8 {
                let r = home_button(usize::from(k - Action::Mode as u8));
                Some((r.top_left.x, r.top_left.y, r.size.width, r.size.height))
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
    if panel.screen.is_drm_playback() {
        return crate::lionel_drm::draw(target, panel, s, true);
    }
    if panel.screen == Screen::StationDecoder {
        return crate::lionel_ui::draw_station_decoder(target, panel, s, true);
    }
    if panel.is_visual_cw() { return crate::lionel_cw_ui::draw(target, panel, s, true); }
    if panel.screen == Screen::DecoderHistory {
        return crate::lionel_ui::draw_message_history(target, panel, s, true);
    }
    if panel.screen == Screen::DecoderPresets {
        return crate::lionel_ui::draw_decoder_presets(target, panel, s, true);
    }
    let back = if panel.screen == Screen::Time { crate::lionel_ui::time_back_bounds(true) } else { BACK };
    back.into_styled(btn).draw(target)?;
    let back_label = match panel.screen { Screen::Frequency => "CANCEL", Screen::UsbDrive => "EXIT", _ => "BACK" };
    crate::lionel_ui::draw_menu_label(target, back_label, back, NAVIGATION)?;
    press_outline(target, panel, 0, back)?;
    if let Some(rows) = menu_rows(panel.screen, panel.drm_available) {
        for (key, label, bounds) in rows {
            bounds.into_styled(btn).draw(target)?;
            let color = if label == "MORE..." { NAVIGATION } else { Rgb565::WHITE };
            crate::lionel_ui::draw_menu_label(target, label, bounds, color)?;
            press_outline(target, panel, key, bounds)?;
        }
        return Ok(());
    }
    if panel.screen == Screen::UsbDrive {
        return crate::lionel_ui::draw_usb_drive(target, panel.usb_drive_status, true);
    }
    if panel.screen == Screen::DrmStations {
        return crate::lionel_drm_schedule::draw(target, panel, true);
    }
    if panel.screen == Screen::DrmScan {
        return crate::lionel_drm_schedule::draw_scan(target, panel, true);
    }
    if panel.screen == Screen::DeviceInfo {
        return crate::lionel_ui::draw_device_info(target, panel.device_info, true);
    }
    if panel.screen == Screen::DecoderStations {
        return crate::lionel_ui::draw_station_options(target, panel, true);
    }
    if matches!(panel.screen,Screen::Gain|Screen::LfAntenna) {return crate::lionel_ui::draw_gain_screen(target,panel,s,true,panel.screen==Screen::LfAntenna);}
    if matches!(panel.screen, Screen::Audio | Screen::Squelch) {
        return draw_audio(target, panel, s);
    }
    if panel.screen == Screen::Frequency {
        let enabled=panel.entry_frequency().is_some();
        Rectangle::new(Point::new(5,54),Size::new(162,76))
            .into_styled(if enabled { btn } else { bg }).draw(target)?;
        Text::new("ENTER",Point::new(15,81),MonoTextStyle::new(&FONT_10X20,
            if enabled { Rgb565::WHITE } else { Rgb565::new(16,32,16) })).draw(target)?;
        crate::lionel_ui::draw_frequency_entry(target, panel.entry(), Point::new(12, 85))?;
        Text::new("MHz",Point::new(125,128),text).draw(target)?;
        press_outline(target, panel, 13, Rectangle::new(Point::new(5, 54), Size::new(162, 76)))?;
        for (visual,index) in crate::lionel_ui::PORTRAIT_FREQUENCY_KEYS.into_iter().enumerate() {
            let x=(visual%3) as i32*57; let y=140+(visual/3) as i32*120;
            Rectangle::new(Point::new(x+1,y),Size::new(54,112)).into_styled(btn).draw(target)?;
            crate::lionel_ui::draw_large_key(target,crate::lionel_ui::FREQUENCY_KEYS[index],Point::new(x+18,y+35))?;
            press_outline(target, panel, index as u8 + 1,
                Rectangle::new(Point::new(x + 1, y), Size::new(54, 112)))?;
        }
        return Ok(());
    }
    if panel.screen == Screen::RdsDetails {
        return crate::lionel_analyzer_ui::draw_rds_details(target, panel, s, true);
    }
    if panel.screen == Screen::Decoder {
        if panel.is_dmr_view() {
            crate::lionel_drm::draw_playback_volume(target, panel, s, true)?;
        }
        if let Some(kind) = panel.decoder {
            let timed = panel.shows_decoder_cycle();
            Text::new(kind.name(), Point::new(12, if timed { 73 } else { 95 }), accent).draw(target)?;
            if timed {
                crate::lionel_ui::draw_slot_count(target, panel, true)?;
                crate::lionel_ui::draw_decoder_cycle(target, panel, true)?;
            }
            if kind == crate::lionel_decoder::DecoderKind::Dmr {
                crate::lionel_ui::draw_dmr_text(target, &panel.decoder_text, s, true)?;
            } else {
                let first_line_y = if timed { 151 } else { 140 };
                crate::lionel_ui::draw_decoder_text(target, &panel.decoder_text, 10, first_line_y, 15, 12)?;
            }
            let presets = !panel.decoder_presets().is_empty();
            if presets || matches!(kind, crate::lionel_decoder::DecoderKind::Dmr | crate::lionel_decoder::DecoderKind::Dpmr) || kind.is_freedv() {
                crate::lionel_ui::draw_decoder_frequency(
                    target,
                    s.frequency,
                    Point::new(10, if timed { 115 } else { 118 }),
                    text,
                )?;
            }
            if presets || kind.is_freedv() {
                let label = if kind.is_freedv() { "MODE" } else { "SETTINGS" };
                Rectangle::new(Point::new(5, 548), Size::new(162, 72))
                    .into_styled(btn)
                    .draw(target)?;
                Text::new(label, Point::new(12, 590), text).draw(target)?;
                press_outline(target, panel, 3, Rectangle::new(Point::new(5, 548), Size::new(162, 72)))?;
            }
            if panel.decoder_page_count > 1 || kind.next_js8().is_some() {
                Rectangle::new(Point::new(5, 460), Size::new(162, 72))
                    .into_styled(btn)
                    .draw(target)?;
                let label = crate::lionel_ui::decoder_page_button(kind, panel.decoder_page);
                let style = if label == "MORE..." { MonoTextStyle::new(&FONT_10X20, NAVIGATION) } else { text };
                Text::new(label,
                    Point::new(12, 502), style).draw(target)?;
                press_outline(target, panel, 6, Rectangle::new(Point::new(5, 460), Size::new(162, 72)))?;
            }
        }
        return Ok(());
    }
    let labels: [&str; 6] = match panel.screen {
        Screen::More | Screen::MoreNext => panel.more_labels(),
        Screen::Demo => ["CW DECODE", "", "", "", "", ""],
        Screen::Mt63Settings => crate::lionel_ui::mt63_labels(s),
        Screen::Mode => ["LSB", "USB", "CW", s.am_detector.mode_label(), "NFM", "WFM"],
        Screen::Filter => match s.mode {
            Mode::Lsb | Mode::Usb => ["1800 Hz", "2400 Hz", "3000 Hz", "", "", ""],
            Mode::Cw => ["250 Hz", "500 Hz", "800 Hz", "", "", ""],
            Mode::Am => ["2500 Hz", "3500 Hz", "4500 Hz", "", "", ""],
            Mode::Nfm => ["2200 Hz", "2700 Hz", "3000 Hz", "", "", ""],
            Mode::Wfm => ["8 kHz", "12 kHz", "15 kHz", "", "", ""],
        },
        Screen::Step => crate::lionel_ui::CW_STEP_LABELS,
        Screen::Gain | Screen::LfAntenna => unreachable!(),
        Screen::Audio => unreachable!(),
        Screen::Settings => [
            "FILTER",
            "BRIGHTNESS",
            "TIME",
            "ROTATION",
            "COLOR",
            "MORE...",
        ],
        Screen::SettingsMore => [
            "DEEMPHASIS",
            "RF INPUT",
            "DEVICE INFO",
            "CW PITCH",
            "LF ANTENNA",
            "",
        ],
        Screen::RfInput => ["HF", "LF", "VHF", "AUTO", "", ""],
        Screen::Brightness => ["35%", "65%", "100%", "", "", ""],
        Screen::Deemphasis => ["50 us", "75 us", "", "", "", ""],
        Screen::Rotation => ["0 DEG", "90 DEG", "180 DEG", "270 DEG", "AUTO", ""],
        Screen::Theme => ["AURORA", "AMBER NIGHT", "OCEAN", "RUBY", "DAYLIGHT", ""],
        Screen::Time => core::array::from_fn(|i| {
            crate::lionel_ui::PORTRAIT_TIME_ORDER.get(i).map_or("", |&index| crate::lionel_ui::TIME_LABELS[index])
        }),
        Screen::CwPitch => crate::lionel_ui::CW_PITCH_LABELS,
        Screen::Squelch => unreachable!(),
        _ => ["", "", "", "", "", ""],
    };
    let highlighted = panel.highlighted_choice(s, &labels);
    for (i, label) in labels.iter().enumerate() {
        if label.is_empty() {
            continue;
        }
        let y = 60 + i as i32 * 80;
        Rectangle::new(Point::new(5, y), Size::new(162, 72))
            .into_styled(btn)
            .draw(target)?;
        let index = if panel.screen == Screen::Time { crate::lionel_ui::PORTRAIT_TIME_ORDER[i] } else { i };
        if highlighted == Some(i)
            || (!panel.is_choice_screen() && panel.pressed_key() == Some(index as u8 + 1))
        {
            Rectangle::new(Point::new(6, y + 1), Size::new(160, 70))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
                .draw(target)?;
        }
        if panel.screen==Screen::Mode {crate::lionel_ui::draw_large_key(target,label,Point::new(5+(162-label.len() as i32*20)/2,y+16))?;}
        else {
            let color = if *label == "MORE..." { NAVIGATION } else { Rgb565::WHITE };
            crate::lionel_ui::draw_menu_label(target, label, Rectangle::new(Point::new(5,y),Size::new(162,72)), color)?;
        }
    }
    if panel.screen == Screen::Filter {
        crate::lionel_ui::draw_menu_label(target, &crate::lionel_ui::filter_mode_label(s),
            Rectangle::new(Point::new(5, 302), Size::new(162, 72)), Rgb565::WHITE)?;
    }
    if panel.screen == Screen::Time {
        let mut t: String<20> = String::new();
        if let Some(c) = panel.clock.filter(|v| v.valid) {
            let _ = write!(t, "{:02}:{:02}:{:02}", c.hour, c.minute, c.second);
        } else {
            let _ = t.push_str("--:--:--");
        }
        crate::lionel_ui::draw_menu_label(target,&t,Rectangle::new(Point::new(5,460),Size::new(162,54)),Rgb565::WHITE)?;
        let autoset = crate::lionel_ui::time_autoset_bounds(true);
        autoset.into_styled(btn).draw(target)?;
        crate::lionel_ui::draw_time_autoset(target, s, autoset)?;
        press_outline(target, panel, crate::lionel_ui::TIME_AUTO_KEY, autoset)?;
    }
    if matches!(panel.screen,Screen::Settings|Screen::SettingsMore) {
        crate::lionel_ui::draw_menu_label(target,panel.save_label(*s),Rectangle::new(Point::new(5,555),Size::new(162,72)),crate::lionel_ui::SAVE_STATUS)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn home_buttons_cover_the_lower_panel_with_separate_hit_areas() {
        use crate::lionel_ui::{Action, hit};
        for (row, expected) in [Action::Mode, Action::Step, Action::Gain, Action::Audio, Action::Settings]
            .into_iter().enumerate()
        {
            let y = 290 + row as u16 * 70;
            for (x, y) in [(7, y), (164, y+63)] {
                let (lx, ly) = logical(Screen::Home, x, y).unwrap();
                assert_eq!(hit(lx, ly), Some(expected));
            }
            assert_eq!(logical(Screen::Home, 86, y + 64), None);
        }
    }

    #[cfg(not(feature = "basic-receiver"))]
    #[test]
    fn full_width_demo_and_decoder_rows_leave_navigation_last() {
        let settings = Settings::default();
        for (screen, y, expected) in [
            (Screen::More, 518, Screen::Demo),
            (Screen::More, 598, Screen::MoreNext),
            (Screen::Decoders, 505, Screen::Decoder),
            (Screen::Decoders, 598, Screen::DecodersMore),
            (Screen::DecodersMore, 598, Screen::DecodersExtra),
        ] {
            for x in [5, 85, 166] {
                let mut panel = Panel::default();
                panel.drm_available = true;
                panel.screen = screen;
                let (lx, ly) = logical_in_mode(&panel, x, y, settings.mode).unwrap();
                panel.down(lx, ly);
                panel.up(lx, ly, settings);
                assert_eq!(panel.screen, expected);
            }
        }
        let mut panel = Panel::default();
        panel.screen = Screen::More;
        assert_eq!(logical_in_mode(&panel, 85, 598, settings.mode), None);
        if crate::lionel_ui::USB_DRIVE_SUPPORTED {
            let (x, y) = logical_in_mode(&panel, 85, 452, settings.mode).unwrap();
            panel.down(x, y);
            panel.up(x, y, settings);
            assert_eq!(panel.screen, Screen::UsbDrive);
        }
    }

    #[test]
    fn drm_controls_follow_the_portrait_buttons() {
        assert_eq!(logical(Screen::Drm, 80, 345), Some((160, 130)));
        assert_eq!(logical(Screen::Drm, 80, 416), Some((330, 130)));
        assert_eq!(logical(Screen::Drm, 80, 494), Some((550, 130)));
        assert_eq!(logical(Screen::Drm, 80, 578), None);
        assert_eq!(logical(Screen::Drm, 2, 416), None);
    }
    #[test]
    fn portrait_audio_sliders_run_bottom_to_top_with_separate_hit_areas() {
        let screen = Screen::Audio;
        let mut panel = Panel::default();
        panel.screen = screen;
        let mut settings = Settings::default();
        let mut tap = |x, y, settings| {
            let (x, y) = logical(screen, x, y).unwrap();
            panel.down(x, y);
            panel.up(x, y, settings).unwrap()
        };
        settings = tap(34, AUDIO_TRACK_TOP, settings);
        assert_eq!(settings.volume, 100);
        settings = tap(34, AUDIO_TRACK_BOTTOM, settings);
        assert_eq!(settings.volume, 0);
        settings = tap(96, AUDIO_TRACK_TOP, settings);
        assert_eq!(settings.squelch_level(), 100);
        settings = tap(96, AUDIO_TRACK_BOTTOM, settings);
        assert_eq!(settings.squelch_level(), 0);
        settings = tap(100, 580, settings);
        assert!(!settings.squelch_is_enabled());
        let (x, y) = logical(screen,96,AUDIO_TRACK_TOP).unwrap();
        panel.down(x,y);
        assert!(panel.up(x,y,settings).is_none());
        assert_eq!(logical(screen,145,260), None);
    }

    #[test]
    fn portrait_keypad_has_standard_rows_and_dot_backspace_at_bottom_corners() {
        for (row, chars) in ["123", "456", "789", ".0<"].into_iter().enumerate() {
            for (col,ch) in chars.chars().enumerate() {
                let (x,y)=logical(Screen::Frequency,(col*57+20) as u16,(row*120+170) as u16).unwrap();
                let visual=usize::from((x-128)/85+6*u16::from(y>=86));
                let index=crate::lionel_ui::HORIZONTAL_FREQUENCY_KEYS[visual];
                assert_eq!(crate::lionel_ui::FREQUENCY_KEYS[index].chars().next(),Some(ch));
            }
        }
        assert_eq!(logical(Screen::Frequency,85,110),Some((50,100)));
    }
}
