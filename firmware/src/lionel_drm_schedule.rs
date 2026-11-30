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

use crate::lionel_ui::{ACCENT, DIM, Panel};

pub const ROWS: usize = 4;

#[derive(Clone, Copy)]
pub struct Station {
    pub hz: u32,
    pub name: &'static str,
    pub site: &'static str,
    pub start: u16,
    pub end: u16,
    pub days: &'static str,
}

impl Station {
    fn scheduled_at(&self, minute: u16, weekday: Option<u8>) -> bool {
        let overnight = self.end < self.start;
        let carries_over = overnight && minute < self.end;
        if !((minute >= self.start && (overnight || minute < self.end)) || carries_over) {
            return false;
        }
        let weekday = weekday.map(|day| if carries_over { (day + 5) % 7 + 1 } else { day });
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
) -> Station {
    Station {
        hz: 1000 * khz,
        name,
        site,
        start,
        end,
        days,
    }
}

include!("lionel_drm_schedule_data.rs");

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

    pub fn entries(self) -> impl Iterator<Item = &'static Station> {
        SCHEDULE.iter().filter(move |entry| match self {
            Self::Shortwave => entry.hz >= 3_000_000,
            Self::Mediumwave => entry.hz < 3_000_000,
            Self::All => true,
        })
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
    let pages = if favorites { panel.drm_favorites_pages() } else { band.pages() };
    let now = panel.drm_schedule_time();
    let small = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let mut line = heapless::String::<48>::new();
    let heading = if failed {
        "Tune failed"
    } else if favorites {
        "Favorites"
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
        let _ = write!(line, "{EDITION} {}/{}", page + 1, pages);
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
        .chain(band.entries().filter(|_| !favorites).map(|entry| (entry.hz, entry.name, Some(entry), false)))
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
    for (key, label, ready) in [
        (5, band.label(), true),
        (6, "Prev", page > 0),
        (7, "Next", page + 1 < pages),
        (8, if favorites { "LIST" } else { "FAV" }, true),
    ] {
        if key == 5 && favorites { continue; }
        let rect = bounds(portrait, key).unwrap();
        rect.into_styled(fill).draw(target)?;
        let (font, width) = if key == 8 && portrait { (&FONT_7X13, 7) } else { (&FONT_10X20, 10) };
        let center = rect.center() + Point::new(-(label.len() as i32 * width / 2), 4);
        let style = MonoTextStyle::new(font, if ready { Rgb565::WHITE } else { DIM });
        Text::new(label, center, style).draw(target)?;
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, key, rect)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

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
