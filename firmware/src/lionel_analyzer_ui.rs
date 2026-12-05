use crate::lionel::{Mode, Settings};
use crate::lionel_ui::{Panel, Screen, draw_decoder_frequency, draw_menu_label};
use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyle,
        ascii::{FONT_7X13, FONT_10X20},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{Line, PrimitiveStyle, Rectangle},
    text::{Alignment, Text},
};
use heapless::String;

const ACCENT: Rgb565 = Rgb565::new(18, 60, 24);
const BUTTON: Rgb565 = Rgb565::new(3, 13, 10);

const AF_FIRST_KEY: u8 = 20;
pub(crate) fn af_slot(key: u8) -> Option<u8> {
    key.checked_sub(AF_FIRST_KEY).filter(|&slot| slot < crate::lionel_rds::AF_CAPACITY)
}

pub(crate) fn af_bounds(portrait: bool, key: u8) -> Option<Rectangle> {
    let slot = i32::from(af_slot(key)?);
    let (cols, x, y, span, step, width, height) = if portrait {
        (3, 5, 153, 55, 38, 52, 34)
    } else {
        (5, 135, 51, 66, 24, 63, 22)
    };
    Some(Rectangle::new(Point::new(x + slot % cols * span, y + slot / cols * step), Size::new(width, height)))
}

pub(crate) fn af_key(portrait: bool, point: Point) -> Option<u8> {
    (AF_FIRST_KEY..AF_FIRST_KEY + crate::lionel_rds::AF_CAPACITY)
        .find(|&key| af_bounds(portrait, key).unwrap().contains(point))
}

pub(crate) fn rds_more_label(page: u8, count: u8) -> String<14> {
    let mut text = String::new();
    let _ = write!(text, "MORE... {}/{}", page.saturating_add(1), count);
    text
}

pub(crate) fn rds_more_bounds(portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(5, 568), Size::new(162, 63))
    } else {
        Rectangle::new(Point::new(470, 88), Size::new(168, 82))
    }
}

fn rds_font(ch: char) -> Option<&'static embedded_graphics::mono_font::MonoFont<'static>> {
    use embedded_graphics::mono_font::{iso_8859_1, iso_8859_2, iso_8859_7, iso_8859_9, iso_8859_15, iso_8859_16};
    if ch.is_ascii() {
        return Some(&FONT_10X20);
    }
    [&iso_8859_2::FONT_10X20, &iso_8859_15::FONT_10X20, &iso_8859_1::FONT_10X20,
        &iso_8859_9::FONT_10X20, &iso_8859_16::FONT_10X20, &iso_8859_7::FONT_10X20]
        .into_iter().find(|font| font.glyph_mapping.index(ch) != font.glyph_mapping.index('�'))
}

fn rds_symbol(ch: char) -> Option<[u8; 7]> {
    Some(match ch {
        '←' => [0, 4, 8, 31, 8, 4, 0],
        '→' => [0, 4, 2, 31, 2, 4, 0],
        '↑' => [4, 14, 21, 4, 4, 4, 4],
        '↓' => [4, 4, 4, 4, 21, 14, 4],
        '―' => [0, 0, 0, 31, 0, 0, 0],
        '║' => [10; 7],
        '‰' => [25, 26, 2, 4, 8, 11, 19],
        'Ĳ' => [27, 9, 9, 9, 9, 13, 26],
        'ĳ' => [10, 0, 10, 10, 10, 26, 4],
        'Ŀ' => [16, 16, 16, 16, 18, 16, 31],
        'ŀ' => [16, 16, 16, 16, 18, 16, 8],
        'Ŋ' => [17, 25, 21, 19, 17, 1, 6],
        'ŋ' => [0, 0, 22, 25, 17, 1, 6],
        'Ŧ' => [31, 4, 4, 14, 4, 4, 4],
        'ŧ' => [4, 14, 4, 14, 4, 4, 3],
        'Ŷ' => [4, 10, 17, 10, 4, 4, 4],
        'ŷ' => [4, 10, 0, 17, 10, 4, 24],
        'ŵ' => [4, 10, 0, 17, 21, 21, 10],
        _ => return None,
    })
}

fn draw_rds_text<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, text: &str, x: i32, y: i32, columns: usize, lines: usize,
) -> Result<(), D::Error> {
    let mut col = 0;
    let mut row = 0;
    for ch in text.chars() {
        if ch == '\n' || col == columns {
            col = 0;
            row += 1;
        }
        if row >= lines { break; }
        if ch == '\n' { continue; }
        let position = Point::new(x + col as i32 * 10, y + row as i32 * 24);
        if let Some(font) = rds_font(ch) {
            let mut utf8 = [0; 4];
            Text::new(ch.encode_utf8(&mut utf8), position,
                MonoTextStyle::new(font, Rgb565::WHITE)).draw(target)?;
        } else if let Some(rows) = rds_symbol(ch) {
            for (row, bits) in rows.into_iter().enumerate() {
                for col in 0..5 {
                    if bits & (16 >> col) != 0 {
                        target.fill_solid(&Rectangle::new(
                            position + Point::new(1 + col, row as i32 * 2 - 14), Size::new(1, 2)
                        ), Rgb565::WHITE)?;
                    }
                }
            }
        }
        col += 1;
    }
    Ok(())
}

/// Render the RDS character repertoire at the height of the dial's Hz digits.
pub(crate) fn draw_station_name<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, bytes: [u8; 8], portrait: bool,
) -> Result<(), D::Error> {
    struct Enlarged<'a, D> { inner: &'a mut D, origin: Point, scale: i32 }
    impl<D> OriginDimensions for Enlarged<'_, D> {
        fn size(&self) -> Size { Size::new(80, 20) }
    }
    impl<D: DrawTarget<Color = Rgb565>> DrawTarget for Enlarged<'_, D> {
        type Color = Rgb565;
        type Error = D::Error;
        fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(&mut self, pixels: I) -> Result<(), D::Error> {
            for Pixel(p, _) in pixels {
                let left = p.x * self.scale / 2;
                let top = p.y * self.scale / 2;
                self.inner.fill_solid(&Rectangle::new(self.origin + Point::new(left, top),
                    Size::new(((p.x+1)*self.scale/2-left) as u32, ((p.y+1)*self.scale/2-top) as u32)),
                    ACCENT)?;
            }
            Ok(())
        }
    }
    let text: String<32> = bytes.into_iter().map(|b| match b {
        0..=31 => ' ', _ => crate::lionel_rds::decode_character(b),
    }).collect();
    let name = text.trim();
    let scale = if portrait { 3 } else { 5 };
    let x = if portrait { (172 - name.chars().count() as i32 * 15) / 2 } else { 4 };
    let origin = Point::new(x, if portrait { 60 } else { 0 });
    draw_rds_text(&mut Enlarged { inner: target, origin, scale }, name, 0, 15, 8, 1)
}

pub(crate) fn draw_rds_details<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, panel: &Panel, settings: &Settings, portrait: bool,
) -> Result<(), D::Error> {
    let alternate = panel.is_rds_af_page();
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let text = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let (x, y) = if portrait { (8, 84) } else { (141, 24) };
    let statistics = panel.decoder_page == crate::lionel_rds::STATS_PAGE;
    let heading = if alternate { "ALT FREQUENCIES" } else if statistics { "RDS GROUP STATS" } else { "RDS DETAILS" };
    Text::new(heading, Point::new(x, y), title).draw(target)?;
    crate::lionel_ui::draw_decoder_frequency(target, settings.frequency,
        if portrait { Point::new(8, 109) } else { Point::new(332, 24) }, title)?;
    if alternate {
        let mut label = String::<35>::new();
        let af = panel.rds_data.as_ref().map(|data| data.alternate_frequencies()).unwrap_or_default();
        if panel.rds_af_tuning {
            let _ = label.push_str("TUNING...");
        } else if panel.rds_af_failed {
            let _ = label.push_str("TUNE FAILED");
        } else {
            let _ = write!(label, "AF heard {}", af.collected);
            if let Some(count) = af.advertised {
                let _ = write!(label, "  list {count}");
            }
        }
        Text::new(&label, if portrait { Point::new(8, 130) } else { Point::new(141, 45) }, text).draw(target)?;
        if let Some([a, b]) = af.last_codes {
            label.clear();
            let _ = write!(label, "AF codes {a} {b}");
            Text::new(&label, if portrait { Point::new(8, 146) } else { Point::new(323, 45) }, text).draw(target)?;
        }
        for key in AF_FIRST_KEY..AF_FIRST_KEY + crate::lionel_rds::AF_CAPACITY {
            let Some(hz) = panel.rds_af_hz(key) else { continue };
            let bounds = af_bounds(portrait, key).unwrap();
            target.fill_solid(&bounds, BUTTON)?;
            label.clear();
            let _ = write!(label, "{}.{:01}", hz / 1_000_000, hz / 100_000 % 10);
            Text::with_alignment(&label, bounds.center() + Point::new(0, if portrait { 5 } else { 6 }),
                MonoTextStyle::new(&FONT_10X20, if hz == settings.frequency { ACCENT } else { Rgb565::WHITE }),
                Alignment::Center).draw(target)?;
            if portrait {
                crate::lionel_portrait::press_outline(target, panel, key, bounds)?;
            }
        }
    } else {
        let (x, mut y, columns, mut lines) = if portrait { (8, 141, 15, 12) } else { (141, 57, 32, 5) };
        if statistics && let Some(quality) = panel.rds_quality {
            let mut label = String::<48>::new();
            let rate = f32::from(quality.groups_per_second_tenths) / 10.0;
            let _ = write!(label, "{rate:.1} g/s  AGE {}s", quality.age_ms / 1000);
            Text::new(&label, Point::new(x, y), text).draw(target)?;
            y += 24;
            lines -= 1;
        }
        if let Some(data) = &panel.rds_data {
            let text = crate::lionel_rds::format_page(data, panel.decoder_page);
            draw_rds_text(target, &text, x, y, columns, lines)?;
        } else {
            let text = if settings.mode == Mode::Wfm { panel.decoder_text.as_str() } else { "SELECT WFM MODE" };
            draw_rds_text(target, text, x, y, columns, lines)?;
        }
    }
    if panel.decoder_page_count > 1 {
        let bounds = rds_more_bounds(portrait);
        target.fill_solid(&bounds, BUTTON)?;
        draw_menu_label(target, &rds_more_label(panel.decoder_page, panel.decoder_page_count), bounds, crate::lionel_ui::NAVIGATION)?;
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, 6, bounds)?;
        }
    }
    Ok(())
}

use crate::lionel_spectrum::{COLUMNS, History, SPANS, UNMEASURED};

const PLOT: Rectangle = Rectangle::new(Point::new(143, 29), Size::new(COLUMNS as u32, History::ROWS as u32));
pub(crate) const SPECTRUM_CURSOR: u8 = 4;

pub(crate) fn spectrum_column(x: u16) -> u16 {
    (i32::from(x) - PLOT.top_left.x).clamp(0, COLUMNS as i32 - 1) as u16
}

pub(crate) fn spectrum_bounds(key: u8) -> Option<Rectangle> {
    let (x, y, width, height) = match key {
        0 => (6, 118, 116, 48),
        1 => (6, 6, 116, 42),
        2 => (6, 61, 52, 44),
        3 => (70, 61, 52, 44),
        _ => return None,
    };
    Some(Rectangle::new(Point::new(x, y), Size::new(width, height)))
}

pub(crate) fn spectrum_key(zoom: u8, x: u16, y: u16) -> Option<u8> {
    let point = Point::new(i32::from(x), i32::from(y));
    if PLOT.contains(point) {
        return Some(SPECTRUM_CURSOR);
    }
    (0..=3).find(|&key| {
        let enabled = match key {
            2 => zoom > 0,
            3 => usize::from(zoom) + 1 < SPANS.len(),
            _ => true,
        };
        enabled && spectrum_bounds(key).unwrap().contains(point)
    })
}

fn axis_hz(hz: u32, span: u32) -> String<18> {
    let mut text = String::new();
    let mhz = hz / 1_000_000;
    let fraction = hz % 1_000_000;
    if span < 12_000 {
        let _ = write!(text, "{mhz}.{fraction:06}");
    } else {
        let _ = write!(text, "{mhz}.{:03}", fraction / 1000);
    }
    text
}

pub(crate) fn draw_spectrum<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    let audio = panel.screen == Screen::AudioSpectrum;
    let view = panel.plot_window(settings);
    let marker = panel.spectrum_marker(view);
    let small = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let accent = MonoTextStyle::new(&FONT_7X13, ACCENT);
    for (key, label, enabled) in [
        (0, "BACK", true),
        (1, if panel.spectrum_waterfall { "Waterfall" } else { "Spectrum" }, true),
        (2, if audio { "-" } else { "In" }, audio || panel.spectrum_zoom > 0),
        (3, if audio { "+" } else { "Out" }, audio || usize::from(panel.spectrum_zoom) + 1 < SPANS.len()),
    ] {
        let bounds = spectrum_bounds(key).unwrap();
        target.fill_solid(&bounds, BUTTON)?;
        let color = if enabled { Rgb565::WHITE } else { crate::lionel_ui::DIM };
        if key != 0 {
            Text::with_alignment(label, bounds.center() + Point::new(0, 5),
                MonoTextStyle::new(&FONT_10X20, color), Alignment::Center).draw(target)?;
        } else {
            draw_menu_label(target, label, bounds, crate::lionel_ui::NAVIGATION)?;
        }
    }
    let mode = if audio { "AUDIO" } else if view.scanning() { "SWEEP" } else { "LIVE" };
    let mut line = String::<24>::new();
    let _ = write!(line, "{mode}   ");
    if view.span < 1000 {
        let _ = write!(line, "{} Hz   1 Hz/px", view.span);
    } else if view.span < 1_000_000 {
        let _ = write!(line, "{} kHz", view.span / 1000);
    } else if view.span.is_multiple_of(1_000_000) {
        let _ = write!(line, "{} MHz", view.span / 1_000_000);
    } else {
        let _ = write!(line, "{} kHz", view.span / 1000);
    }
    if audio {
        let _ = write!(line, "  Vol {}%", if settings.muted { 0 } else { settings.volume });
    }
    Text::new(&line, Point::new(PLOT.top_left.x, 19), accent).draw(target)?;
    if let Some((_, frequency)) = marker {
        let x = PLOT.top_left.x + line.len() as i32 * 7 + 14;
        if audio {
            let mut hz = String::<12>::new();
            let _ = write!(hz, "{} Hz", frequency);
            Text::new(&hz, Point::new(x, 19), small).draw(target)?;
        } else {
        let rounded_hz = (frequency + 500) / 1_000 * 1_000;
        draw_decoder_frequency(target, rounded_hz, Point::new(x, 19), small)?;
        }
    }
    if !panel.spectrum_waterfall {
        Text::new("dBFS", Point::new(595, 19), small).draw(target)?;
    }
    target.fill_solid(&PLOT, Rgb565::BLACK)?;
    if !panel.spectrum_waterfall {
        let scale = panel.spectrum_scale.unwrap_or_default();
        let (bottom, top) = scale.dbfs_bounds();
        for i in 0..=4 {
            let x = PLOT.top_left.x + i * (COLUMNS as i32 - 1) / 4;
            target.fill_solid(&Rectangle::new(Point::new(x, PLOT.top_left.y), Size::new(1, PLOT.size.height)), BUTTON)?;
        }
        for i in 0..=2 {
            let y = PLOT.top_left.y + i * (PLOT.size.height as i32 - 1) / 2;
            target.fill_solid(&Rectangle::new(Point::new(PLOT.top_left.x, y), Size::new(PLOT.size.width, 1)), BUTTON)?;
            let mut level = String::<5>::new();
            let _ = write!(level, "{}", top - (top - bottom) * i as i16 / 2);
            Text::with_alignment(&level, Point::new(PLOT.top_left.x + 30, y + if i == 0 { 10 } else { -2 }), small, Alignment::Right).draw(target)?;
        }
        if let Some(row) = &panel.spectrum {
            let mut previous = None;
            for (x, &level) in row.iter().enumerate() {
                if level == UNMEASURED {
                    previous = None;
                    continue;
                }
                let height = PLOT.size.height as u16 - 1;
                let point = PLOT.top_left + Point::new(x as i32, i32::from(height - scale.position(level, height)));
                Line::new(previous.unwrap_or(point), point).into_styled(PrimitiveStyle::with_stroke(ACCENT, 1)).draw(target)?;
                previous = Some(point);
            }
        }
    }
    if panel.spectrum.is_none() || !panel.decoder_text.is_empty() {
        let message = if !panel.decoder_text.is_empty() {
            panel.decoder_text.as_str()
        } else if audio {
            "Waiting for audio"
        } else if view.scanning() {
            "Sweeping RF"
        } else {
            "Waiting for I/Q"
        };
        Text::with_alignment(message, PLOT.center(), small, Alignment::Center).draw(target)?;
    }
    for (tick, alignment) in [(0, Alignment::Left), (2, Alignment::Center), (4, Alignment::Right)] {
        let hz = view.low + tick * view.span / 4;
        let x = PLOT.top_left.x + tick as i32 * (COLUMNS as i32 - 1) / 4;
        let mut label = String::<18>::new();
        if audio {
            let _ = write!(label, "{} Hz", hz);
        } else {
            label = axis_hz(hz, view.span);
            if tick == 4 { let _ = label.push_str(" MHz"); }
        }
        Text::with_alignment(&label, Point::new(x, 162), small, alignment).draw(target)?;
    }
    let clip = target.bounding_box();
    draw_spectrum_cursor(target, clip, marker.map(|(column, _)| column))
}

fn draw_spectrum_cursor<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, clip: Rectangle, column: Option<u16>,
) -> Result<(), D::Error> {
    let Some(column) = column else { return Ok(()); };
    let x = PLOT.top_left.x + i32::from(column);
    let bounds = Rectangle::new(Point::new(x, PLOT.top_left.y), Size::new(1, PLOT.size.height));
    let visible = bounds.intersection(&clip);
    if visible.bottom_right().is_none() { return Ok(()); }
    let ink = Rgb565::new(31, 25, 29);
    for offset in (0..PLOT.size.height).step_by(7) {
        let dash = Rectangle::new(Point::new(x, PLOT.top_left.y + offset as i32),
            Size::new(1, (PLOT.size.height - offset).min(4)));
        target.fill_solid(&dash.intersection(&visible), ink)?;
    }
    Ok(())
}

pub(crate) fn draw_waterfall<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    clip: Rectangle,
    history: &History,
    pixels: &[u8],
    cursor: Option<u16>,
) -> Result<(), D::Error> {
    const COLORS: [Rgb565; 16] = [
        Rgb565::BLACK, Rgb565::new(1, 1, 5), Rgb565::new(1, 2, 9), Rgb565::new(1, 4, 13),
        Rgb565::new(2, 5, 18), Rgb565::new(3, 8, 23), Rgb565::new(5, 9, 28), Rgb565::new(8, 11, 31),
        Rgb565::new(13, 12, 31), Rgb565::new(18, 14, 30), Rgb565::new(23, 17, 25), Rgb565::new(27, 22, 19),
        Rgb565::new(31, 29, 12), Rgb565::new(31, 38, 6), Rgb565::new(31, 49, 10), Rgb565::new(31, 63, 27),
    ];
    let area = PLOT.intersection(&clip);
    let colors = area.points().map(|point| {
        let offset = point - PLOT.top_left;
        COLORS[usize::from(history.level(pixels, offset.x as usize, offset.y as usize))]
    });
    target.fill_contiguous(&area, colors)?;
    draw_spectrum_cursor(target, clip, cursor)
}

#[cfg(test)]
mod rds_display_tests {
    use super::*;

    #[test]
    fn every_basic_rds_character_has_a_display_glyph() {
        for code in 0x20..=0xfe {
            let ch = crate::lionel_rds::decode_character(code);
            assert!(rds_font(ch).is_some() || rds_symbol(ch).is_some(), "0x{code:02X}: {ch}");
        }
    }
}
