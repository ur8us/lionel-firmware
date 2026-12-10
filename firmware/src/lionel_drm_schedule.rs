//! Offline DRM station presets and their published UTC broadcast windows.
use core::fmt::Write;
use embedded_graphics::{
    geometry::{Point, Size},
    mono_font::{
        MonoTextStyle,
        ascii::{FONT_7X13, FONT_10X20},
    },
    pixelcolor::{Rgb565, RgbColor},
    prelude::{DrawTarget, Drawable},
    primitives::{Primitive, PrimitiveStyle, Rectangle},
    text::Text,
};

use crate::lionel_ui::{ACCENT, DIM, NAVIGATION, Panel};

pub const ROWS: usize = 4;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ScanHit {
    pub hz: u32,
    pub name: heapless::String<24>,
}

impl ScanHit {
    pub fn new(hz: u32, name: &str) -> Self {
        Self { hz, name: label(name) }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ScanState {
    #[default]
    Preparing,
    Checking { hz: u32, position: u16, total: u16 },
    Complete { found: u16, time_valid: bool },
    Failed,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ScanBand {
    #[default]
    Hf,
    Mf,
}

impl ScanBand {
    pub fn label(self) -> &'static str {
        match self {
            Self::Hf => "HF",
            Self::Mf => "MF",
        }
    }

    pub fn includes(self, hz: u32) -> bool {
        match self {
            Self::Hf => (3_000_000..30_000_000).contains(&hz),
            Self::Mf => (300_000..3_000_000).contains(&hz),
        }
    }
}

#[derive(Clone, Copy)]
pub struct Station<'a> {
    pub hz: u32,
    pub name: &'a str,
    pub site: &'a str,
    pub start: u16,
    pub end: u16,
    pub days: &'a str,
    week: Option<u8>,
}

impl Station<'_> {
    pub fn scheduled_at(&self, minute: u16, weekday: Option<u8>) -> bool {
        let overnight = self.end < self.start;
        let carries_over = overnight && minute < self.end;
        if !((minute >= self.start && (overnight || minute < self.end)) || carries_over) {
            return false;
        }
        let weekday = weekday.map(|day| if carries_over { (day + 5) % 7 + 1 } else { day });
        if let Some(week) = self.week {
            return week == 0x7f || weekday.is_some_and(|day| week & (1 << (day % 7)) != 0);
        }
        match self.days {
            "Daily" => true,
            "Sun-Fri" => weekday.is_some_and(|day| matches!(day, 1..=5 | 7)),
            "Tue Thu" => weekday.is_some_and(|day| matches!(day, 2 | 4)),
            _ => false,
        }
    }
}

const fn station(
    khz: u32,
    name: &'static str,
    site: &'static str,
    start: u16,
    end: u16,
    days: &'static str,
) -> Station<'static> {
    Station {
        hz: 1000 * khz,
        name,
        site,
        start,
        end,
        days,
        week: None,
    }
}

include!("lionel_drm_schedule_data.rs");

pub const MAX_SD_STATIONS: usize = 256;
pub const SCHEDULE_FILE: &str = "DRMSchedule.ini";

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SdStation {
    pub hz: u32,
    pub start: u16,
    pub end: u16,
    week: u8,
    name: heapless::String<40>,
    site: heapless::String<32>,
    days: heapless::String<7>,
}

impl SdStation {
    fn station(&self) -> Station<'_> {
        Station {
            hz: self.hz, name: &self.name, site: &self.site, start: self.start, end: self.end,
            days: match self.week { 0x7f => "Daily", 0 => "Off air", _ => &self.days },
            week: Some(self.week),
        }
    }
}

#[derive(Default)]
pub struct DreamScheduleParser {
    in_schedule: bool,
    window: Option<(u16, u16)>,
    frequency: Option<u32>,
    week: Option<u8>,
    name: heapless::String<40>,
    site: heapless::String<32>,
}

impl DreamScheduleParser {
    pub fn finish_record(&mut self) -> Option<SdStation> {
        let window = self.window.take();
        let frequency = self.frequency.take();
        let week = self.week.take();
        let name = core::mem::take(&mut self.name);
        let site = core::mem::take(&mut self.site);
        let (start, end) = window?;
        let week = week?;
        if name.is_empty() { return None; }
        let mut days = heapless::String::new();
        for (index, day) in "SMTWTFS".chars().enumerate() {
            let _ = days.push(if week & (1 << index) != 0 { day } else { '-' });
        }
        Some(SdStation { hz: frequency?, start, end, week, name, site, days })
    }

    // Dream repeats StartStopTimeUTC at the start of each record. Some
    // publishers concatenate records without a blank separator.
    pub fn line(&mut self, line: &str) -> Option<SdStation> {
        let line = line.trim_start_matches('\u{feff}').trim();
        if line.starts_with('[') {
            let previous = self.finish_record();
            self.in_schedule = line.eq_ignore_ascii_case("[DRMSchedule]");
            return previous;
        }
        if !self.in_schedule || line.starts_with([';', '#']) { return None; }
        let (key, value) = line.split_once('=')?;
        let value = value.trim();
        match key.trim() {
            "StartStopTimeUTC" => {
                let previous = self.finish_record();
                self.window = value.split_once('-').and_then(|(a, b)| {
                    let start = hhmm(a.trim())?;
                    let end = hhmm(b.trim())?;
                    (start < 1440 && start != end).then_some((start, end))
                });
                return previous;
            }
            "Frequency" => self.frequency = frequency(value),
            "Days[SMTWTFS]" => {
                self.week = (value.len() == 7).then_some(0).and_then(|_| {
                    value.bytes().enumerate().try_fold(0, |mask, (index, bit)| match bit {
                        b'0' => Some(mask), b'1' => Some(mask | 1 << index), _ => None,
                    })
                });
            }
            "Programme" => self.name = label(value),
            "Site" => self.site = label(value),
            _ => {}
        }
        None
    }
}

fn label<const N: usize>(value: &str) -> heapless::String<N> {
    let mut result = heapless::String::new();
    for ch in value.chars().filter(|ch| !ch.is_control()) {
        if result.push(ch).is_err() { break; }
    }
    result
}

fn hhmm(raw: &str) -> Option<u16> {
    if raw.len() != 4 || !raw.bytes().all(|d| d.is_ascii_digit()) { return None; }
    let time: u16 = raw.parse().ok()?;
    let hour = time / 100;
    let minute = time % 100;
    (time == 2400 || hour < 24 && minute < 60).then_some(hour * 60 + minute)
}

fn frequency(khz: &str) -> Option<u32> {
    let (main, fraction) = khz.split_once('.').unwrap_or((khz, ""));
    if main.is_empty() || fraction.len() > 3 || !main.bytes().chain(fraction.bytes()).all(|d| d.is_ascii_digit()) {
        return None;
    }
    let hz = main.parse::<u32>().ok()?.checked_mul(1000)?.checked_add(
        fraction.bytes().fold(0, |n, d| n * 10 + u32::from(d - b'0')) * 10_u32.pow(3 - fraction.len() as u32))?;
    (crate::lionel::MIN_FREQUENCY..=crate::lionel::MAX_FREQUENCY).contains(&hz).then_some(hz)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Band {
    #[default]
    Shortwave,
    Mediumwave,
    All,
}

impl Band {
    pub fn next(self) -> Self {
        match self {
            Self::Shortwave => Self::Mediumwave,
            Self::Mediumwave => Self::All,
            Self::All => Self::Shortwave,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Shortwave => "SW",
            Self::Mediumwave => "MW",
            Self::All => "All",
        }
    }

    fn includes(self, hz: u32) -> bool {
        match self {
            Self::Shortwave => hz >= 3_000_000,
            Self::Mediumwave => hz < 3_000_000,
            Self::All => true,
        }
    }

    pub fn entries(self) -> impl Iterator<Item = &'static Station<'static>> {
        SCHEDULE.iter().filter(move |entry| self.includes(entry.hz))
    }

    pub fn effective<'a>(self, cached: Option<&'a [SdStation]>) -> impl Iterator<Item = Station<'a>> + 'a {
        self.entries().filter(move |_| cached.is_none()).map(|&entry| -> Station<'a> { entry })
            .chain(cached.unwrap_or(&[]).iter().filter(move |row| self.includes(row.hz)).map(SdStation::station))
    }

    pub fn pages(self) -> usize {
        self.entries().count().div_ceil(ROWS).max(1)
    }
}

pub(crate) fn bounds(portrait: bool, key: u8) -> Option<Rectangle> {
    let (x, y, width, height) = match (portrait, key) {
        (true, 1..=4) => (5, 152 + 117 * i32::from(key - 1), 162, 105),
        (true, 5) => (60, 78, 52, 52),
        (true, 6) => (5, 78, 50, 52),
        (true, 7) => (117, 78, 50, 52),
        (true, 8) => (126, 53, 41, 23),
        (false, 1..=4) => {
            let k = i32::from(key - 1);
            (130 + 201 * (k % 2), 28 + 71 * (k / 2), 196, 67)
        }
        (false, 5..=7) => (532, 28 + 48 * i32::from(key - 5), 105, 45),
        (false, 8) => (532, 2, 105, 24),
        _ => return None,
    };
    Some(Rectangle::new(Point::new(x, y), Size::new(width, height)))
}

pub(crate) fn key(portrait: bool, x: u16, y: u16) -> Option<u8> {
    let point = Point::new(i32::from(x), i32::from(y));
    (1..=8).find(|&key| bounds(portrait, key).is_some_and(|rect| rect.contains(point)))
}

pub(crate) fn draw<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    portrait: bool,
) -> Result<(), D::Error> {
    let (band, page, failed, favorites) = panel.drm_station_view();
    let pages = if favorites { panel.drm_favorites_pages() } else { panel.drm_schedule_pages() };
    let now = panel.drm_schedule_time();
    let small = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let mut line = heapless::String::<48>::new();
    let heading = if failed {
        "Tune failed"
    } else if favorites {
        "Favorites"
    } else if panel.drm_schedule_loading {
        "Reading microSD"
    } else {
        "DRM stations"
    };
    let origin = if portrait {
        Point::new(6, 70)
    } else {
        Point::new(133, 21)
    };
    Text::new(heading, origin, title).draw(target)?;
    if favorites {
        let _ = write!(line, "{}/{}", page + 1, pages);
    } else {
        let source = if panel.drm_schedule_loaded() { "SD" } else { EDITION };
        let _ = write!(line, "{source} {}/{}", page + 1, pages);
    }
    let page_origin = if portrait {
        Point::new((172 - line.len() as i32 * 7) / 2, 145)
    } else {
        Point::new(420, 20)
    };
    Text::new(&line, page_origin, small).draw(target)?;
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let clip = |text: &str| text.char_indices().nth(if portrait { 21 } else { 26 })
        .map_or(text.len(), |(i, _)| i);
    for (i, (hz, name, station, vhf)) in panel.drm_favorites()
        .filter(|_| favorites).map(|entry| (entry.hz, entry.name(), None, entry.vhf))
        .chain(panel.drm_schedule_entries(band).filter(|_| !favorites && !panel.drm_schedule_loading)
            .map(|entry| (entry.hz, entry.name, Some(entry), false)))
        .skip(page * ROWS).take(ROWS).enumerate()
    {
        let rect = bounds(portrait, i as u8 + 1).unwrap();
        rect.into_styled(fill).draw(target)?;
        let p = rect.top_left + Point::new(6, 15);
        let on_now = station.is_some_and(|entry| now.is_some_and(|(minute, weekday)| entry.scheduled_at(minute, weekday)));
        if on_now {
            Rectangle::new(rect.top_left, Size::new(3, rect.size.height))
                .into_styled(PrimitiveStyle::with_fill(ACCENT))
                .draw(target)?;
            let label = Point::new(p.x + rect.size.width as i32 - 55, p.y + 2);
            Text::new("ON NOW", label, MonoTextStyle::new(&FONT_7X13, ACCENT)).draw(target)?;
        }
        line.clear();
        if hz.is_multiple_of(1000) {
            let _ = write!(line, "{} kHz", hz / 1000);
        } else {
            let _ = write!(line, "{}.{:03} kHz", hz / 1000, hz % 1000);
        }
        let is_favorite = !favorites && panel.drm_favorites().any(|item| item.hz == hz);
        if is_favorite {
            let badge = Point::new(p.x + rect.size.width as i32 - 34, p.y + 20);
            Text::new("FAV", badge, MonoTextStyle::new(&FONT_7X13, ACCENT)).draw(target)?;
        }
        let frequ = MonoTextStyle::new(
            &FONT_10X20,
            if station.is_some_and(|entry| entry.days == "Off air") { DIM } else { ACCENT },
        );
        Text::new(&line, p + Point::new(0, 4), frequ).draw(target)?;
        let name_bytes = if is_favorite {
            name.char_indices().nth((rect.size.width as usize - 40) / 7)
                .map_or(name.len(), |(i, _)| i)
        } else {
            clip(name)
        };
        Text::new(&name[..name_bytes], p + Point::new(0, 20), small).draw(target)?;
        if let Some(entry) = station {
            Text::new(&entry.site[..clip(entry.site)], p + Point::new(0, 34), small).draw(target)?;
            line.clear();
            let _ = write!(
                line,
                "{:02}{:02}-{:02}{:02}Z {}",
                entry.start / 60,
                entry.start % 60,
                entry.end / 60,
                entry.end % 60,
                entry.days
            );
            Text::new(&line, p + Point::new(0, 48), small).draw(target)?;
        } else {
            Text::new(if vhf { "DRM E" } else { "DRM B" }, p + Point::new(0, 34), small).draw(target)?;
        }
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, i as u8 + 1, rect)?;
        }
    }
    if favorites && panel.drm_favorites().next().is_none() {
        let p = bounds(portrait, 1).unwrap().top_left + Point::new(6, 22);
        Text::new("No favorites yet", p, small).draw(target)?;
        Text::new("Use + FAV in DRM", p + Point::new(0, 16), small).draw(target)?;
    }
    for (key, label, color) in [
        (5, band.label(), Rgb565::WHITE),
        (6, "<-Prev", if page > 0 { NAVIGATION } else { DIM }),
        (7, "Next->", if page + 1 < pages { NAVIGATION } else { DIM }),
        (8, if favorites { "LIST" } else { "FAV" }, Rgb565::WHITE),
    ] {
        if key == 5 && favorites { continue; }
        let rect = bounds(portrait, key).unwrap();
        rect.into_styled(fill).draw(target)?;
        let (font, width) = if portrait && matches!(key, 6..=8) { (&FONT_7X13, 7) } else { (&FONT_10X20, 10) };
        let center = rect.center() + Point::new(-(label.len() as i32 * width / 2), 4);
        let style = MonoTextStyle::new(font, color);
        Text::new(label, center, style).draw(target)?;
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, key, rect)?;
        }
    }
    Ok(())
}

pub(crate) fn draw_scan<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, panel: &Panel, portrait: bool,
) -> Result<(), D::Error> {
    let style = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let mut line = heapless::String::<48>::new();
    let (page, pages) = panel.drm_scan_page();
    let origin = if portrait { Point::new(6, 70) } else { Point::new(133, 21) };
    let band = panel.drm_scan_band.label();
    match (panel.drm_scan_tune_label(), panel.drm_scan_state) {
        (Some(message), _) => { let _ = line.push_str(message); }
        (_, ScanState::Preparing) => { let _ = write!(line, "Preparing {}", band); }
        (_, ScanState::Checking { hz, position, total }) => {
            let _ = write!(line, "{} {}/{}", band, position, total);
            let info = if portrait { Point::new(6, 145) } else { Point::new(270, 21) };
            let mut tuning = heapless::String::<32>::new();
            let _ = write!(tuning, "{} kHz  Found {}", hz / 1000, panel.drm_scan_found);
            Text::new(&tuning, info, style).draw(target)?;
        }
        (_, ScanState::Complete { found, time_valid }) => {
            let _ = write!(line, "{} found {}", band, found);
            let mut detail = heapless::String::<32>::new();
            if !time_valid { let _ = detail.push_str("Clock unset  "); }
            let _ = write!(detail, "{}/{}", page + 1, pages);
            Text::new(&detail, if portrait { Point::new(6, 144) } else { Point::new(300, 21) }, style).draw(target)?;
        }
        (_, ScanState::Failed) => { let _ = write!(line, "{} scan failed", band); }
    }
    Text::new(&line, origin, title).draw(target)?;
    for (i, hit) in panel.drm_scan_hits.iter().enumerate() {
        let rect = bounds(portrait, i as u8 + 1).unwrap();
        rect.into_styled(fill).draw(target)?;
        let p = rect.top_left + Point::new(6, 21);
        line.clear();
        if hit.hz.is_multiple_of(1000) {
            let _ = write!(line, "{} kHz", hit.hz / 1000);
        } else {
            let _ = write!(line, "{}.{:03} kHz", hit.hz / 1000, hit.hz % 1000);
        }
        Text::new(&line, p, title).draw(target)?;
        let end = hit.name.char_indices().nth(if portrait { 21 } else { 25 })
            .map_or(hit.name.len(), |(i, _)| i);
        Text::new(&hit.name[..end], p + Point::new(0, 20), style).draw(target)?;
        if portrait { crate::lionel_portrait::press_outline(target, panel, i as u8 + 1, rect)?; }
    }
    let available = matches!(panel.drm_scan_state, ScanState::Complete { .. } | ScanState::Failed);
    for (key, label, color) in [
        (5, "Scan", if available { Rgb565::WHITE } else { DIM }),
        (6, "<-Prev", if page > 0 { NAVIGATION } else { DIM }),
        (7, "Next->", if page + 1 < pages { NAVIGATION } else { DIM }),
    ] {
        let rect = bounds(portrait, key).unwrap();
        rect.into_styled(fill).draw(target)?;
        let (font, width) = if portrait && matches!(key, 6 | 7) { (&FONT_7X13, 7) } else { (&FONT_10X20, 10) };
        Text::new(label, rect.center() + Point::new(-(label.len() as i32 * width / 2), 4),
            MonoTextStyle::new(font, color)).draw(target)?;
        if portrait { crate::lionel_portrait::press_outline(target, panel, key, rect)?; }
    }
    Ok(())
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dream_records_are_streamed_with_the_published_sunday_first_mask() {
        let data = "\u{feff}[DRMSchedule]\r\nStartStopTimeUTC=2345-0130\nDays[SMTWTFS]=1000000\nFrequency=5990.25\nProgramme=Overnight\nSite=Station A\nStartStopTimeUTC=0000-2400\nDays[SMTWTFS]=1111111\nFrequency=549\nProgramme=Daylong";
        let mut parser = DreamScheduleParser::default();
        let mut rows = heapless::Vec::<_, 2>::new();
        for line in data.lines() {
            if let Some(row) = parser.line(line) { rows.push(row).unwrap(); }
        }
        rows.push(parser.finish_record().unwrap()).unwrap();
        let first = rows[0].station();
        assert_eq!((first.hz, first.name, first.site), (5_990_250, "Overnight", "Station A"));
        assert!(first.scheduled_at(23 * 60 + 50, Some(7)));
        assert!(first.scheduled_at(30, Some(1)));
        assert!(!first.scheduled_at(30, Some(2)));
        assert!(!first.scheduled_at(30, None));
        assert_eq!(Band::Mediumwave.effective(Some(&rows)).count(), 1);
        assert!(rows[1].station().scheduled_at(1439, None));
        assert!(parser.line("StartStopTimeUTC=2460-0200").is_none());
        assert!(parser.finish_record().is_none());
    }

    #[test]
    fn online_snapshot_keeps_regional_presets_and_schedule_order() {
        assert!(SCHEDULE.windows(2).all(|row| (row[0].start, row[0].hz) <= (row[1].start, row[1].hz)));
        assert!(
            SCHEDULE
                .iter()
                .all(|entry| entry.start < 1440 && entry.end <= 1440)
        );
        let row = Band::Shortwave
            .entries()
            .find(|row| row.hz == 9_570_000)
            .unwrap();
        assert_eq!(
            (row.name, row.start, row.end),
            ("Radio Romania Intl", 18 * 60, 19 * 60)
        );
        assert_eq!(Band::Mediumwave.entries().next().unwrap().hz, 549_000);
        assert_eq!(Band::Shortwave.entries().next().unwrap().hz, 13_790_000);
    }

    #[test]
    fn schedule_uses_utc_minute_and_broadcast_start_day() {
        let daily = station(6000, "Example", "Site", 60, 120, "Daily");
        assert!(!daily.scheduled_at(59, None));
        assert!(daily.scheduled_at(60, None));
        assert!(daily.scheduled_at(119, None));
        assert!(!daily.scheduled_at(120, None));
        assert!(Station { start: 0, end: 1440, ..daily }.scheduled_at(1439, None));
        for days in ["Irregular", "Unconfirmed", "Off air"] {
            assert!(!Station { days, ..daily }.scheduled_at(100, Some(2)));
        }

        let overnight = Station { start: 1320, end: 60, days: "Tue Thu", ..daily };
        assert!(overnight.scheduled_at(1350, Some(2)));
        assert!(overnight.scheduled_at(0, Some(3)));
        assert!(!overnight.scheduled_at(60, Some(3)));
        assert!(!overnight.scheduled_at(30, Some(2)));
        assert!(!overnight.scheduled_at(1350, None));
        let sun_fri = Station { days: "Sun-Fri", ..overnight };
        assert!(sun_fri.scheduled_at(30, Some(6)));
        assert!(!sun_fri.scheduled_at(30, Some(7)));
    }
}
