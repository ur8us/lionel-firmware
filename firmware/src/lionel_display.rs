//! Landscape-to-portrait RGB565 strip buffer for the AXS15231B panel.
use crate::{
    lionel::Settings,
    lionel_ui::{self, Panel},
};
use core::convert::Infallible;
#[cfg(test)]
use crate::lionel_ui::Screen;
use embedded_graphics::{
    pixelcolor::{Rgb565, raw::RawU16},
    prelude::*,
    primitives::Rectangle,
};

pub const NATIVE_WIDTH: usize = 172;
pub const STRIP_ROWS: usize = 32;
pub const STRIP_BYTES: usize = NATIVE_WIDTH * STRIP_ROWS * 2;
pub const FRAME_BYTES: usize = NATIVE_WIDTH * 640 * 2;
const NATIVE_ROW_BYTES: usize = NATIVE_WIDTH * 2;

#[inline]
fn fill_pixels(bytes: &mut [u8], pixel: [u8; 2]) {
    if bytes.len() == 2 {
        bytes.copy_from_slice(&pixel);
    } else if pixel[0] == pixel[1] {
        bytes.fill(pixel[0]);
    } else if bytes.as_ptr().cast::<u16>().is_aligned() {
        // SAFETY: All bit patterns are valid in u32. The aligned middle
        // contains whole pixel pairs and neither edge splits a pixel.
        let (prefix, pairs, suffix) = unsafe { bytes.align_to_mut::<u32>() };
        let word = u32::from_ne_bytes([pixel[0], pixel[1], pixel[0], pixel[1]]);
        pairs.fill(word);
        if !prefix.is_empty() {
            prefix.copy_from_slice(&pixel);
        }
        if !suffix.is_empty() {
            suffix.copy_from_slice(&pixel);
        }
    } else {
        for output in bytes.chunks_exact_mut(2) {
            output.copy_from_slice(&pixel);
        }
    }
}

/// Complete RGB565 image in the LCD's native row order, ready for DMA.
pub struct Frame {
    pixels: [u8; FRAME_BYTES],
    orientation: u8,
    clip: Option<Rectangle>,
}

impl Frame {
    pub const fn new() -> Self {
        Self { pixels: [0; FRAME_BYTES], orientation: 0, clip: None }
    }

    pub fn initialize(storage: &mut core::mem::MaybeUninit<Self>) {
        let frame = storage.as_mut_ptr();
        // SAFETY: Each field is initialized directly in exclusive storage.
        // A temporary frame would exceed the processor's stack budget.
        unsafe {
            core::ptr::addr_of_mut!((*frame).pixels).write_bytes(0, 1);
            core::ptr::addr_of_mut!((*frame).orientation).write(0);
            core::ptr::addr_of_mut!((*frame).clip).write(None);
        }
    }

    pub fn set_orientation(&mut self, orientation: u8) {
        self.orientation = orientation.min(3);
    }

    /// Restrict painting to a native row interval while retaining full logical
    /// dimensions, so layouts and text positions remain unchanged.
    pub fn set_native_rows(&mut self, rows: core::ops::Range<usize>) {
        let start = rows.start.min(640) as i32;
        let end = rows.end.min(640).max(rows.start.min(640)) as i32;
        let (origin, size) = match self.orientation {
            1 => (Point::new(0, start), Size::new(172, (end - start) as u32)),
            2 => (Point::new(start, 0), Size::new((end - start) as u32, 172)),
            3 => (Point::new(0, 640 - end), Size::new(172, (end - start) as u32)),
            _ => (Point::new(640 - end, 0), Size::new((end - start) as u32, 172)),
        };
        self.clip = Some(Rectangle::new(origin, size));
    }

    fn paint_bounds(&self) -> Rectangle {
        self.clip.map_or(self.bounding_box(), |clip| self.bounding_box().intersection(&clip))
    }

    pub fn pixels(&self) -> &[u8; FRAME_BYTES] {
        &self.pixels
    }
}

/// Native (row, column) of a point inside the oriented panel.
fn native_position(point: Point, orientation: u8) -> (usize, usize) {
    let (x, y) = (point.x as usize, point.y as usize);
    match orientation {
        1 => (y, x),
        2 => (x, 171 - y),
        3 => (639 - y, 171 - x),
        _ => (639 - x, y),
    }
}

impl OriginDimensions for Frame {
    fn size(&self) -> Size {
        if self.orientation % 2 == 1 { Size::new(172, 640) }
        else { Size::new(640, 172) }
    }
}

impl DrawTarget for Frame {
    type Color = Rgb565;
    type Error = Infallible;

    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(&mut self, pixels: I) -> Result<(), Self::Error> {
        let bounds = self.paint_bounds();
        for Pixel(point, color) in pixels {
            if bounds.contains(point) {
                let (row, column) = native_position(point, self.orientation);
                let offset = (row * NATIVE_WIDTH + column) * 2;
                self.pixels[offset..offset + 2]
                    .copy_from_slice(&RawU16::from(color).into_inner().to_be_bytes());
            }
        }
        Ok(())
    }

    #[inline(never)]
    #[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.ram_func"))]
    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Self::Error> {
        let clipped = area.intersection(&self.paint_bounds());
        let Some(last) = clipped.bottom_right() else { return Ok(()); };
        let (row_a, col_a) = native_position(clipped.top_left, self.orientation);
        let (row_b, col_b) = native_position(last, self.orientation);
        let pixel = RawU16::from(color).into_inner().to_be_bytes();
        if col_a.abs_diff(col_b) + 1 == NATIVE_WIDTH {
            let start = row_a.min(row_b) * NATIVE_ROW_BYTES;
            let end = (row_a.max(row_b) + 1) * NATIVE_ROW_BYTES;
            fill_pixels(&mut self.pixels[start..end], pixel);
            return Ok(());
        }
        for row in row_a.min(row_b)..=row_a.max(row_b) {
            let start = row * NATIVE_ROW_BYTES + col_a.min(col_b) * 2;
            let end = row * NATIVE_ROW_BYTES + (col_a.max(col_b) + 1) * 2;
            fill_pixels(&mut self.pixels[start..end], pixel);
        }
        Ok(())
    }
}

/// AXS15231B address-window bytes. Public coordinates are half-open; the
/// controller receives an inclusive end address for each axis.
pub fn native_window(first_row: usize, rows: usize) -> Option<([u8; 4], [u8; 4])> {
    let end = first_row.checked_add(rows)?;
    if rows == 0 || end > 640 {
        return None;
    }
    let start = u16::try_from(first_row).ok()?.to_be_bytes();
    let last = u16::try_from(end - 1).ok()?.to_be_bytes();
    Some(([0, 0, 0, 171], [start[0], start[1], last[0], last[1]]))
}

/// Native, strip-aligned rows covering a landscape rectangle's x extent.
pub fn rows_for_landscape_bounds(bounds: &Rectangle) -> core::ops::Range<usize> {
    let start = bounds.top_left.x.clamp(0, 640) as usize;
    let end = (bounds.top_left.x.saturating_add(bounds.size.width as i32)).clamp(0, 640) as usize;
    if end <= start {
        return 0..0;
    }
    let first = (640 - end) / STRIP_ROWS * STRIP_ROWS;
    let last = (640 - start).div_ceil(STRIP_ROWS) * STRIP_ROWS;
    first..last.min(640)
}

/// Include both the erased and newly drawn outlines, including intervening
/// moves batched by the panel before the next display transfer.
pub fn press_damage(
    pending: Option<core::ops::Range<usize>>,
    old: Option<Rectangle>,
    new: Option<Rectangle>,
) -> Option<core::ops::Range<usize>> {
    [old, new].into_iter().flatten().fold(pending, |pending, bounds| {
        let rows = rows_for_landscape_bounds(&bounds);
        Some(match pending {
            Some(pending) => pending.start.min(rows.start)..pending.end.max(rows.end),
            None => rows,
        })
    })
}

pub struct Strip<'a> {
    first_row: usize,
    rows: usize,
    orientation: u8,
    pixels: &'a mut [u8],
}

impl<'a> Strip<'a> {
    pub fn new(first_row: usize, pixels: &'a mut [u8; STRIP_BYTES]) -> Option<Self> {
        Self::tile(first_row, pixels, 0)
    }

    pub fn tile(first_row: usize, pixels: &'a mut [u8], orientation: u8) -> Option<Self> {
        let row_bytes = NATIVE_WIDTH * 2;
        let rows = pixels.len() / row_bytes;
        if rows == 0 || !pixels.len().is_multiple_of(row_bytes)
            || !first_row.is_multiple_of(rows) || first_row.checked_add(rows)? > 640
        {
            return None;
        }
        Some(Self {
            first_row,
            rows,
            pixels,
            orientation: orientation.min(3),
        })
    }

    pub fn rotated(
        first_row: usize,
        pixels: &'a mut [u8; STRIP_BYTES],
        rotated: bool,
    ) -> Option<Self> {
        Self::oriented(first_row, pixels, if rotated { 2 } else { 0 })
    }
    pub fn oriented(
        first_row: usize,
        pixels: &'a mut [u8; STRIP_BYTES],
        orientation: u8,
    ) -> Option<Self> {
        Self::tile(first_row, pixels, orientation)
    }

    fn logical_bounds(&self) -> Rectangle {
        let start = self.first_row as i32;
        let end = 640 - start - self.rows as i32;
        match self.orientation {
            1 => Rectangle::new(Point::new(0, start), Size::new(172, self.rows as u32)),
            2 => Rectangle::new(Point::new(start, 0), Size::new(self.rows as u32, 172)),
            3 => Rectangle::new(Point::new(0, end), Size::new(172, self.rows as u32)),
            _ => Rectangle::new(Point::new(end, 0), Size::new(self.rows as u32, 172)),
        }
    }

    pub fn draw_waterfall(&mut self, history: &crate::lionel_spectrum::History, pixels: &[u8], cursor: Option<u16>) {
        let _ = crate::lionel_analyzer_ui::draw_waterfall(self, self.logical_bounds(), history, pixels, cursor);
    }

    pub fn draw_panel(&mut self, panel: &Panel, settings: &Settings) {
        let clip = self.logical_bounds();
        let _ = lionel_ui::draw_clipped(self, panel, settings, &clip);
    }
}

impl OriginDimensions for Strip<'_> {
    fn size(&self) -> Size {
        if self.orientation % 2 == 1 {
            Size::new(172, 640)
        } else {
            Size::new(640, 172)
        }
    }
}

impl DrawTarget for Strip<'_> {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        let size = self.size();
        for Pixel(point, color) in pixels {
            if point.x < 0
                || point.y < 0
                || point.x >= size.width as i32
                || point.y >= size.height as i32
            {
                continue;
            }
            let (row, column) = native_position(point, self.orientation);
            if row < self.first_row || row >= self.first_row + self.rows {
                continue;
            }
            let index = ((row - self.first_row) * NATIVE_WIDTH + column) * 2;
            self.pixels[index..index + 2]
                .copy_from_slice(&RawU16::from(color).into_inner().to_be_bytes());
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        let clipped = area.intersection(&self.logical_bounds());
        let Some(bottom_right) = clipped.bottom_right() else {
            return Ok(());
        };
        let (row_a, col_a) = native_position(clipped.top_left, self.orientation);
        let (row_b, col_b) = native_position(bottom_right, self.orientation);
        let start = col_a.min(col_b) * 2;
        let end = (col_a.max(col_b) + 1) * 2;
        let pixel = RawU16::from(color).into_inner().to_be_bytes();
        if end - start == NATIVE_ROW_BYTES {
            let start = (row_a.min(row_b) - self.first_row) * NATIVE_ROW_BYTES;
            let end = (row_a.max(row_b) - self.first_row + 1) * NATIVE_ROW_BYTES;
            fill_pixels(&mut self.pixels[start..end], pixel);
            return Ok(());
        }
        for row in row_a.min(row_b)..=row_a.max(row_b) {
            let offset = (row - self.first_row) * NATIVE_ROW_BYTES;
            fill_pixels(&mut self.pixels[offset + start..offset + end], pixel);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;

    #[test]
    fn scaled_text_matches_the_original_bitmap_in_both_sizes() {
        use embedded_graphics::{
            mono_font::{MonoTextStyle, ascii::FONT_10X20},
            text::Text,
        };
        struct Reference<'a>(&'a mut super::Frame, i32);
        impl OriginDimensions for Reference<'_> {
            fn size(&self) -> Size { Size::new(320, 320) }
        }
        impl DrawTarget for Reference<'_> {
            type Color = Rgb565;
            type Error = Infallible;
            fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(
                &mut self, pixels: I,
            ) -> Result<(), Self::Error> {
                for Pixel(point, color) in pixels {
                    let scale = |v| v * self.1 / 2;
                    let start = Point::new(scale(point.x), scale(point.y));
                    let end = Point::new(scale(point.x + 1), scale(point.y + 1));
                    self.0.fill_solid(&Rectangle::new(
                        Point::new(5, 9) + start, Size::new((end.x - start.x) as u32, (end.y - start.y) as u32),
                    ), color)?;
                }
                Ok(())
            }
        }
        let label = "0123456789 ABCD\nfg?!~ .é";
        let origin = Point::new(5, 9);
        for scale in [3, 4] {
            let mut frame = super::Frame::new();
            let mut reference = super::Frame::new();
            if scale == 3 {
                lionel_ui::draw_medium_text(&mut frame, label, origin, Rgb565::WHITE).unwrap();
            } else {
                lionel_ui::draw_large_key(&mut frame, label, origin).unwrap();
            }
            Text::new(label, Point::new(0, 15), MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE))
                .draw(&mut Reference(&mut reference, scale)).unwrap();
            assert_eq!(&frame.pixels()[..], &reference.pixels()[..], "scale {scale}");
        }
    }

    #[test]
    fn cached_tuning_arrows_match_their_triangle_geometry() {
        use embedded_graphics::primitives::{PrimitiveStyle, Triangle};
        for (width, height) in [(112, 88), (75, 64)] {
            for plus in [false, true] {
                let mut frame = super::Frame::new();
                let mut reference = super::Frame::new();
                let bounds = Rectangle::new(Point::new(50, 50), Size::new(width, height));
                lionel_ui::draw_tuning_symbol(&mut frame, bounds, plus).unwrap();
                let width = (width / 2) as i32;
                let height = (height / 2) as i32;
                let left = bounds.center().x - width / 2;
                let top = bounds.center().y - height / 2;
                let stop_x = if plus { left + width - 4 } else { left };
                let style = PrimitiveStyle::with_fill(Rgb565::WHITE);
                Rectangle::new(Point::new(stop_x, top), Size::new(4, height as u32))
                    .into_styled(style).draw(&mut reference).unwrap();
                let arrow = (width - 8) / 2;
                for i in 0..2 {
                    let x = left + if plus { i * arrow } else { i * arrow + 8 };
                    let (base, tip) = if plus { (x, x + arrow) } else { (x + arrow, x) };
                    Triangle::new(Point::new(base, top), Point::new(tip, top + height / 2),
                        Point::new(base, top + height)).into_styled(style).draw(&mut reference).unwrap();
                }
                assert_eq!(frame.pixels(), reference.pixels(), "width {width}, plus {plus}");
            }
        }
    }

    #[test]
    #[cfg(feature = "touch-trace")]
    fn reported_touch_centers_land_on_the_same_glass_pixels_at_every_rotation() {
        use crate::lionel_touch::Point as TouchPoint;
        let mut frame = super::Frame::new();
        let mut panel = Panel::default();
        panel.touch_dots = [Some(TouchPoint { x: 27, y: 120 }), Some(TouchPoint { x: 639, y: 0 })];
        for rotation in 0..4 {
            frame.pixels.fill(0);
            frame.set_orientation(rotation);
            panel.orientation = rotation;
            panel.draw_touch_dots(&mut frame);
            for (row, column) in [(612,120),(0,0)] {
                let pos = (row * NATIVE_WIDTH + column) * 2;
                assert_eq!(&frame.pixels[pos..pos+2], &[0xf8,0]);
            }
            assert_ne!(frame.pixels[(612*NATIVE_WIDTH+125)*2], 0xf8);
        }
    }

    #[test]
    fn framebuffer_matches_strip_pixels_in_every_orientation() {
        let settings = Settings::default();
        for orientation in 0..4 {
            for screen in [Screen::Home, Screen::Splash, Screen::Settings] {
                let mut panel = Panel::default();
                panel.screen = screen;
                panel.orientation = orientation;
                let orientation = panel.display_orientation();
                let mut full = super::Frame::new();
                full.set_orientation(orientation);
                lionel_ui::draw(&mut full, &panel, &settings).unwrap();
                for row in (0..640).step_by(STRIP_ROWS) {
                    let mut bytes = [0; STRIP_BYTES];
                    Strip::oriented(row, &mut bytes, orientation).unwrap()
                        .draw_panel(&panel, &settings);
                    let offset = row * NATIVE_WIDTH * 2;
                    assert_eq!(&full.pixels()[offset..offset + STRIP_BYTES], &bytes,
                        "{screen:?}, orientation {orientation}, row {row}");
                }
            }
        }
    }

    #[test]
    fn waterfall_cursor_is_above_the_history_and_its_old_column_is_restored() {
        use crate::lionel_spectrum::{COLUMNS, History};
        let mut history = History::default();
        let mut data = vec![0; History::BYTES];
        history.push(&mut data, 1, &[100; COLUMNS], Default::default());
        let mut panel = Panel::default();
        panel.screen = Screen::Spectrum;
        panel.orientation = 2;
        panel.spectrum_waterfall = true;
        let settings = Settings::default();
        let mut render = |column| {
            panel.spectrum_cursor = Some(column);
            let mut bytes = [0; STRIP_BYTES];
            let mut strip = Strip::oriented(160, &mut bytes, 2).unwrap();
            strip.draw_panel(&panel, &settings);
            strip.draw_waterfall(&history, &data, panel.spectrum_cursor);
            bytes
        };
        let pixel = |buf: &[u8], x: usize| {
            let offset = ((x - 160) * NATIVE_WIDTH + 171 - 29) * 2;
            u16::from_be_bytes([buf[offset], buf[offset + 1]])
        };
        let first = render(18);
        let second = render(20);
        assert_ne!(pixel(&first, 161), pixel(&first, 163));
        assert_eq!(pixel(&first, 161), pixel(&second, 163));
        assert_eq!(pixel(&first, 163), pixel(&second, 161));
    }

    #[test]
    fn cached_decoder_cycle_matches_full_render_in_every_orientation() {
        use crate::lionel_decoder::DecoderKind;
        let mut reference = super::Frame::new();
        let mut previous = super::Frame::new();
        let mut tile = [0; STRIP_BYTES];
        let mut panel = Panel::default();
        panel.decoder_text.push_str("WAITING FOR UTC SLOT").unwrap();
        for (screen, kind, themes) in [(Screen::DecoderHistory, DecoderKind::Ft8, 5),
            (Screen::Decoder, DecoderKind::Fst4w, 1), (Screen::Decoder, DecoderKind::Js8, 1)]
        {
            panel.screen = screen;
            panel.decoder = Some(kind);
            assert!(panel.shows_decoder_cycle());
            for orientation in 0..4 {
                panel.orientation = orientation;
                reference.set_orientation(orientation);
                previous.set_orientation(orientation);
                for theme in 0..themes {
                    let settings = Settings { theme, ..Settings::default() };
                    previous.set_native_rows(0..640);
                    panel.decoder_cycle_percent = 0;
                    lionel_ui::draw(&mut previous, &panel, &settings).unwrap();
                    panel.ft_searching = false;
                    for (percent, searching) in [(33, false), (98, false), (0, false), (12, false),
                        (12, kind == DecoderKind::Ft8), (12, false)] {
                        if panel.decoder_cycle_percent == percent && panel.ft_searching == searching { continue; }
                        let search_changed = panel.ft_searching != searching;
                        panel.ft_searching = searching;
                        panel.decoder_cycle_percent = percent;
                        lionel_ui::draw(&mut reference, &panel, &settings).unwrap();
                        assert!(reference.pixels() != previous.pixels(), "bar unchanged for {kind:?}");
                        let damage = lionel_ui::decoder_cycle_damage(&panel, search_changed);
                        let rows = if orientation >= 2 {
                            640 - damage.end..640 - damage.start
                        } else {
                            damage
                        };
                        assert!(!rows.is_empty() && rows.end < 640);
                        let row_bytes = NATIVE_WIDTH * 2;
                        for first in (0..640).step_by(STRIP_ROWS) {
                            Strip::oriented(first, &mut tile, orientation).unwrap().draw_panel(&panel, &settings);
                            let start = first * row_bytes;
                            assert!(tile == reference.pixels()[start..start + STRIP_BYTES],
                                "{kind:?} tile differs at orientation {orientation}, theme {theme}, row {first}, {percent}%");
                        }
                        previous.set_native_rows(rows);
                        lionel_ui::draw(&mut previous, &panel, &settings).unwrap();
                        assert!(previous.pixels() == reference.pixels(),
                            "{kind:?} clipped frame differs at orientation {orientation}, theme {theme}, {percent}%");
                    }
                }
            }
        }
    }

    #[test]
    fn splash_edges_and_large_tiles_match_the_full_frame() {
        let mut panel = Panel::default();
        panel.screen = Screen::Splash;
        let settings = Settings::default();
        let mut frame = super::Frame::new();
        frame.set_orientation(panel.display_orientation());
        lionel_ui::draw(&mut frame, &panel, &settings).unwrap();
        let row_bytes = 2 * NATIVE_WIDTH;
        let background = &frame.pixels()[..2];
        for row in frame.pixels().chunks_exact(row_bytes) {
            assert_eq!(&row[..2], background);
            assert_eq!(&row[row_bytes - 2..], background);
        }
        for start in (0..640).step_by(160) {
            let mut bytes = [0; NATIVE_WIDTH * 160 * 2];
            Strip::tile(start, &mut bytes, panel.display_orientation())
                .unwrap()
                .draw_panel(&panel, &settings);
            assert_eq!(&frame.pixels()[start * row_bytes..(start + 160) * row_bytes], &bytes);
        }
    }

    #[test]
    fn partial_frame_preserves_other_rows_and_matches_full_redraw() {
        for orientation in 0..4 {
            for screen in [Screen::Home, Screen::Settings] {
                let mut panel = Panel::default();
                panel.screen = screen;
                panel.orientation = orientation;
                let old = Settings::default();
                let new = Settings { theme: 2, frequency: 101_500_000, ..old };
                let mut partial = super::Frame::new();
                partial.set_orientation(orientation);
                lionel_ui::draw(&mut partial, &panel, &old).unwrap();
                let before = partial.pixels().to_vec();
                let mut full = super::Frame::new();
                full.set_orientation(orientation);
                lionel_ui::draw(&mut full, &panel, &new).unwrap();
                partial.set_native_rows(80..240);
                lionel_ui::draw(&mut partial, &panel, &new).unwrap();
                for row in 0..640 {
                    let range = row * NATIVE_WIDTH * 2..(row + 1) * NATIVE_WIDTH * 2;
                    let expected = if (80..240).contains(&row) { full.pixels().as_slice() } else { &before };
                    assert_eq!(&partial.pixels()[range.clone()], &expected[range],
                        "{screen:?} orientation {orientation} row {row}");
                }
                partial.set_native_rows(0..640);
                lionel_ui::draw(&mut partial, &panel, &new).unwrap();
                assert_eq!(partial.pixels(), full.pixels());
            }
        }
    }

    #[test]
    fn meter_only_update_clears_old_labels_and_matches_full_home() {
        use lionel_ui::{ReceiverStatus, ThemeTarget, draw_status_state};
        for orientation in [0, 2] {
            for theme in 0..5 {
                let settings = Settings { theme, ..Settings::default() };
                let mut panel = Panel::default();
                panel.orientation = orientation;
                let mut partial = super::Frame::new();
                partial.set_orientation(orientation);
                lionel_ui::draw(&mut partial, &panel, &settings).unwrap();
                draw_status_state(&mut ThemeTarget::new(&mut partial, theme), 95, true, ReceiverStatus::Fault).unwrap();
                for status in [ReceiverStatus::Starting, ReceiverStatus::Ready, ReceiverStatus::Fault] {
                    let mut expected = super::Frame::new();
                    expected.set_orientation(orientation);
                    lionel_ui::draw(&mut expected, &panel, &settings).unwrap();
                    draw_status_state(&mut ThemeTarget::new(&mut expected, theme), 12, false, status).unwrap();
                    partial.set_native_rows(if orientation == 0 { 224..560 } else { 80..416 });
                    draw_status_state(&mut ThemeTarget::new(&mut partial, theme), 12, false, status).unwrap();
                    assert_eq!(partial.pixels(), expected.pixels(), "theme {theme} view {orientation}");
                }
            }
        }
    }

    #[test]
    fn input_referred_s_meter_partial_update_erases_overrange_and_unknown_labels() {
        use lionel_ui::{ReceiverStatus, ThemeTarget, draw_receive_status};
        for orientation in [0,2] {
            let settings=Settings { mode:crate::lionel::Mode::Usb,frequency:14_200_000,..Settings::default() };
            let mut panel=Panel::default(); panel.orientation=orientation;
            let mut partial=super::Frame::new(); partial.set_orientation(orientation);
            lionel_ui::draw(&mut partial,&panel,&settings).unwrap();
            for (value,closed) in [(Some(-53*16),false),(Some(-121*16),true),(None,true),(Some(-85*16),false)] {
                panel.rssi_q4=value;panel.squelched=closed;
                let mut full=super::Frame::new(); full.set_orientation(orientation);
                lionel_ui::draw(&mut full,&panel,&settings).unwrap();
                draw_receive_status(&mut ThemeTarget::new(&mut full,settings.theme),&panel,&settings,12,false,ReceiverStatus::Ready).unwrap();
                partial.set_native_rows(if orientation==0 {224..640} else {0..416});
                draw_receive_status(&mut ThemeTarget::new(&mut partial,settings.theme),&panel,&settings,12,false,ReceiverStatus::Ready).unwrap();
                assert_eq!(partial.pixels(),full.pixels(),"{orientation} {value:?}");
            }
        }
    }

    struct Frame(std::vec::Vec<u16>);
    impl OriginDimensions for Frame {
        fn size(&self) -> Size {
            Size::new(640, 172)
        }
    }
    impl DrawTarget for Frame {
        type Color = Rgb565;
        type Error = Infallible;
        fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
        where
            I: IntoIterator<Item = Pixel<Self::Color>>,
        {
            for Pixel(point, color) in pixels {
                if (0..640).contains(&point.x) && (0..172).contains(&point.y) {
                    self.0[point.y as usize * 640 + point.x as usize] =
                        RawU16::from(color).into_inner();
                }
            }
            Ok(())
        }
    }

    #[test]
    fn native_windows_cover_all_pixels_once_with_inclusive_end() {
        for row in (0..640).step_by(STRIP_ROWS) {
            let (x, y) = native_window(row, STRIP_ROWS).unwrap();
            assert_eq!(x, [0, 0, 0, 171]);
            assert_eq!(u16::from_be_bytes([y[0], y[1]]) as usize, row);
            assert_eq!(
                u16::from_be_bytes([y[2], y[3]]) as usize,
                row + STRIP_ROWS - 1
            );
        }
        assert!(native_window(640, 1).is_none());
        assert!(native_window(0, 0).is_none());
        assert!(native_window(usize::MAX, 2).is_none());
    }

    #[test]
    fn rotated_strips_map_opposite_corners_and_solid_fills() {
        let mut bytes = [0; STRIP_BYTES];
        let mut strip = Strip::rotated(0, &mut bytes, true).unwrap();
        strip
            .fill_solid(
                &Rectangle::new(Point::new(0, 171), Size::new(1, 1)),
                Rgb565::RED,
            )
            .unwrap();
        assert_eq!(
            &bytes[..2],
            &RawU16::from(Rgb565::RED).into_inner().to_be_bytes()
        );
        let mut bytes = [0; STRIP_BYTES];
        let mut strip = Strip::rotated(640 - STRIP_ROWS, &mut bytes, true).unwrap();
        strip
            .draw_iter([Pixel(Point::new(639, 0), Rgb565::GREEN)])
            .unwrap();
        let end = STRIP_BYTES - 2;
        assert_eq!(
            &bytes[end..],
            &RawU16::from(Rgb565::GREEN).into_inner().to_be_bytes()
        );
    }

    #[test]
    fn portrait_strip_maps_both_quarter_turns() {
        for (orientation, point) in [(1, Point::new(0, 0)), (3, Point::new(171, 639))] {
            let mut bytes = [0; STRIP_BYTES];
            let mut strip = Strip::oriented(0, &mut bytes, orientation).unwrap();
            strip
                .fill_solid(&Rectangle::new(point, Size::new(1, 1)), Rgb565::RED)
                .unwrap();
            assert_eq!(
                &bytes[..2],
                &RawU16::from(Rgb565::RED).into_inner().to_be_bytes()
            );
        }
    }

    #[test]
    fn portrait_strips_match_full_render_for_every_screen() {
        struct Portrait(std::vec::Vec<u16>);
        impl OriginDimensions for Portrait {
            fn size(&self) -> Size {
                Size::new(172, 640)
            }
        }
        impl DrawTarget for Portrait {
            type Color = Rgb565;
            type Error = Infallible;
            fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(
                &mut self,
                pixels: I,
            ) -> Result<(), Self::Error> {
                for Pixel(p, c) in pixels {
                    if (0..172).contains(&p.x) && (0..640).contains(&p.y) {
                        self.0[p.y as usize * 172 + p.x as usize] = RawU16::from(c).into_inner();
                    }
                }
                Ok(())
            }
        }
        let settings = Settings::default();
        for screen in [
            Screen::Home,
            Screen::Mode,
            Screen::More,
            Screen::Decoders,
            Screen::Decoder,
            Screen::DecoderPresets,
            Screen::Drm,
            Screen::DrmServices,
            Screen::DrmJournaline,
            Screen::Frequency,
            Screen::Filter,
            Screen::Step,
            Screen::Gain,
            Screen::Audio,
            Screen::Settings,
            Screen::SettingsMore,
            Screen::DeviceInfo,
            Screen::RfInput,
            Screen::Brightness,
            Screen::Deemphasis,
            Screen::Rotation,
            Screen::Theme,
            Screen::Time,
            Screen::CwPitch,
            Screen::Squelch,
            Screen::LfAntenna,
        ] {
            let mut panel = Panel::default();
            panel.screen = screen;
            panel.drm_available = true;
            panel.device_info = crate::lionel_ui::DeviceInfo {
                cpu_serial: Some("0123456789ABCDEF"),
                flash_bytes: Some(16 * 1024 * 1024),
                psram_bytes: Some(8 * 1024 * 1024),
            };
            panel.decoder = Some(if screen == Screen::DecoderPresets {
                crate::lionel_decoder::DecoderKind::Ft8
            } else {
                crate::lionel_decoder::DecoderKind::Rds
            });
            let _ = panel.decoder_text.push_str("TEST RESULT\nSECOND LINE");
            panel.orientation = 1;
            let mut full = Portrait(vec![0; 172 * 640]);
            lionel_ui::draw(&mut full, &panel, &settings).unwrap();
            for orientation in [1, 3] {
                for row in (0..640).step_by(STRIP_ROWS) {
                    let mut bytes = [0; STRIP_BYTES];
                    let mut strip = Strip::oriented(row, &mut bytes, orientation).unwrap();
                    strip.draw_panel(&panel, &settings);
                    for r in 0..STRIP_ROWS {
                        for col in 0..172 {
                            let actual = u16::from_be_bytes([
                                bytes[(r * 172 + col) * 2],
                                bytes[(r * 172 + col) * 2 + 1],
                            ]);
                            let (x, y) = if orientation == 1 {
                                (col, row + r)
                            } else {
                                (171 - col, 639 - row - r)
                            };
                            assert_eq!(
                                actual,
                                full.0[y * 172 + x],
                                "{screen:?} orientation {orientation} x{x} y{y}"
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn partial_press_redraw_covers_every_changed_pixel() {
        let settings = Settings::default();
        for screen in [
            Screen::Home,
            Screen::More,
            Screen::Decoders,
            Screen::Decoder,
            Screen::Frequency,
            Screen::Settings,
        ] {
            for (x, y) in [
                (10, 20),
                (100, 140),
                (140, 20),
                (220, 140),
                (350, 20),
                (450, 140),
                (600, 20),
                (600, 140),
            ] {
                let mut panel = Panel::default();
                panel.screen = screen;
                let mut before = Frame(vec![0; 640 * 172]);
                let mut after = Frame(vec![0; 640 * 172]);
                lionel_ui::draw(&mut before, &panel, &settings).unwrap();
                panel.down(x, y);
                let Some(bounds) = panel.pressed_bounds() else {
                    continue;
                };
                let rows = rows_for_landscape_bounds(&bounds);
                assert_eq!(rows.start % STRIP_ROWS, 0);
                assert_eq!(rows.end % STRIP_ROWS, 0);
                assert!(rows.end <= 640);
                lionel_ui::draw(&mut after, &panel, &settings).unwrap();
                let mut changed = false;
                for (index, (a, b)) in before.0.iter().zip(&after.0).enumerate() {
                    if a != b {
                        changed = true;
                        let logical_x = index % 640;
                        assert!(
                            rows.contains(&(639 - logical_x)),
                            "{screen:?} ({x},{y}) pixel {logical_x}"
                        );
                    }
                }
                assert!(changed, "{screen:?} ({x},{y})");
            }
        }
    }

    #[test]
    fn a_held_choice_temporarily_replaces_the_committed_outline() {
        use crate::lionel::Mode;

        for orientation in [0, 1, 2, 3] {
            let mut panel = Panel::default();
            panel.orientation = orientation;
            panel.screen = Screen::Mode;
            let current = Settings { mode: Mode::Lsb, ..Settings::default() };
            let preview = Settings { mode: Mode::Usb, ..current };
            let mut actual = super::Frame::new();
            let mut expected = super::Frame::new();
            actual.set_orientation(orientation);
            expected.set_orientation(orientation);
            lionel_ui::draw(&mut expected, &panel, &preview).unwrap();

            panel.down(350, 40); // USB in the shared logical grid
            lionel_ui::draw(&mut actual, &panel, &current).unwrap();
            assert_eq!(actual.pixels(), expected.pixels());

            panel.move_to(550, 40); // CW, outside the captured USB button
            lionel_ui::draw(&mut actual, &panel, &current).unwrap();
            assert_eq!(actual.pixels(), expected.pixels());
            panel.cancel();
            lionel_ui::draw(&mut actual, &panel, &current).unwrap();
            lionel_ui::draw(&mut expected, &panel, &current).unwrap();
            assert_eq!(actual.pixels(), expected.pixels());
        }
    }

    #[test]
    fn home_tuning_patch_matches_a_complete_frame_in_all_orientations() {
        for orientation in [0, 1, 2, 3] {
            let mut panel = Panel::default();
            panel.orientation = orientation;
            let current = Settings { frequency: 99_950_000, ..Settings::default() };
            let mut actual = super::Frame::new();
            let mut expected = super::Frame::new();
            actual.set_orientation(orientation);
            expected.set_orientation(orientation);
            lionel_ui::draw(&mut actual, &panel, &current).unwrap();

            panel.down(580, 66);
            lionel_ui::redraw_home_tuning(&mut actual, &panel, &current, false).unwrap();
            lionel_ui::draw(&mut expected, &panel, &current).unwrap();
            assert_eq!(actual.pixels(), expected.pixels(), "held arrow {orientation}");

            // Cross the 100 MHz boundary to exercise leading-digit emphasis.
            let next = panel.up(580, 66, current).unwrap();
            lionel_ui::redraw_home_tuning(&mut actual, &panel, &next, true).unwrap();
            lionel_ui::draw(&mut expected, &panel, &next).unwrap();
            assert_eq!(actual.pixels(), expected.pixels(), "updated dial {orientation}");
        }
    }

    #[test]
    fn wfm_station_name_patches_match_full_frames_on_acquisition_and_retune() {
        use crate::lionel_rds::{Data, Quality};
        let station = |panel: &mut Panel| {
            let mut data = Data::default();
            for (segment, pair) in b" RADIO 1".chunks_exact(2).enumerate() {
                data.group([0x9357, 0x0410 | segment as u16, 0, u16::from_be_bytes([pair[0], pair[1]])]);
            }
            data.group([0x9357, 0x4401, 0xdf82, 0x92c0]);
            panel.receive_rds(98_300_000, data, Quality { stereo: true, programme_present: true, ..Quality::default() });
        };
        for orientation in [0, 1, 2, 3] {
            let mut panel = Panel::default();
            panel.orientation = orientation;
            let mut s = Settings { mode: crate::lionel::Mode::Wfm, frequency: 98_300_000, ..Settings::default() };
            let mut frame = super::Frame::new();
            let mut full = super::Frame::new();
            frame.set_orientation(orientation);
            full.set_orientation(orientation);
            lionel_ui::draw(&mut frame, &panel, &s).unwrap();
            station(&mut panel);
            for station_known in [true, false] {
                if !station_known {
                    s.frequency = 98_400_000;
                }
                lionel_ui::redraw_home_tuning(&mut frame, &panel, &s, true).unwrap();
                lionel_ui::draw(&mut full, &panel, &s).unwrap();
                assert!(frame.pixels() == full.pixels(), "orientation {orientation}, station {station_known}");
            }
        }
    }

    #[test]
    fn home_tuning_replaces_and_clears_channel_labels_in_all_orientations() {
        use crate::lionel::Mode;

        for orientation in [0, 1, 2, 3] {
            let mut panel = Panel::default();
            panel.orientation = orientation;
            let mut actual = super::Frame::new();
            let mut expected = super::Frame::new();
            actual.set_orientation(orientation);
            expected.set_orientation(orientation);
            let mut settings = Settings { mode: Mode::Nfm, frequency: 434_775_000, ..Settings::default() };
            lionel_ui::draw(&mut actual, &panel, &settings).unwrap();

            for frequency in [439_375_000, 439_376_000, 446_081_250, 433_075_000] {
                settings.frequency = frequency;
                lionel_ui::redraw_home_tuning(&mut actual, &panel, &settings, true).unwrap();
                lionel_ui::draw(&mut expected, &panel, &settings).unwrap();
                assert_eq!(actual.pixels(), expected.pixels(), "{frequency} Hz, orientation {orientation}");
            }
        }
    }

    #[test]
    fn keypad_move_repaints_old_and_new_outline_in_both_landscape_views() {
        let settings = Settings::default();
        for orientation in [0, 2] {
            let mut panel = Panel::default();
            panel.screen = Screen::Frequency;
            panel.orientation = orientation;
            let mut incremental = super::Frame::new();
            incremental.set_orientation(orientation);

            panel.down(160, 130);
            lionel_ui::draw(&mut incremental, &panel, &settings).unwrap();
            let old = panel.pressed_bounds();
            panel.down(245, 130);
            let pending = press_damage(None, old, panel.pressed_bounds());
            let old = panel.pressed_bounds();
            panel.down(515, 40);
            let mut rows = press_damage(pending, old, panel.pressed_bounds()).unwrap();
            if orientation == 2 {
                rows = 640 - rows.end..640 - rows.start;
            }
            incremental.set_native_rows(rows);
            lionel_ui::draw(&mut incremental, &panel, &settings).unwrap();

            let mut full = super::Frame::new();
            full.set_orientation(orientation);
            lionel_ui::draw(&mut full, &panel, &settings).unwrap();
            assert_eq!(incremental.pixels(), full.pixels());
        }
    }

    #[test]
    fn touch_press_is_visible_until_cancelled() {
        let mut panel = Panel::default();
        let settings = Settings::default();
        let mut before = Frame(vec![0; 640 * 172]);
        let mut pressed = Frame(vec![0; 640 * 172]);
        let mut after = Frame(vec![0; 640 * 172]);
        lionel_ui::draw(&mut before, &panel, &settings).unwrap();
        panel.down(600, 40);
        lionel_ui::draw(&mut pressed, &panel, &settings).unwrap();
        assert_ne!(before.0, pressed.0);
        panel.cancel();
        lionel_ui::draw(&mut after, &panel, &settings).unwrap();
        assert_eq!(before.0, after.0);
    }

    #[test]
    fn strip_render_matches_full_landscape_screen() {
        let settings = Settings::default();
        for screen in [
            Screen::Home,
            Screen::Mode,
            Screen::More,
            Screen::Decoders,
            Screen::Decoder,
            Screen::Filter,
            Screen::Step,
            Screen::Audio,
            Screen::Settings,
            Screen::Brightness,
            Screen::Deemphasis,
            Screen::Frequency,
            Screen::CwPitch,
            Screen::Squelch,
            Screen::LfAntenna,
            Screen::Splash,
        ] {
            let mut full = Frame(vec![0; 640 * 172]);
            let mut panel = Panel::default();
            panel.screen = screen;
            if screen == Screen::Splash {
                for orientation in 0..4 {
                    panel.orientation = orientation;
                    assert_eq!(panel.display_orientation(), 2);
                }
            }
            panel.decoder = Some(crate::lionel_decoder::DecoderKind::Rds);
            let _ = panel.decoder_text.push_str("TEST RESULT\nSECOND LINE");
            lionel_ui::draw(&mut full, &panel, &settings).unwrap();
            let mut reconstructed = vec![0u16; 640 * 172];
            for first_row in (0..640).step_by(STRIP_ROWS) {
                let mut pixels = [0; STRIP_BYTES];
                let mut strip =
                    Strip::oriented(first_row, &mut pixels, panel.display_orientation()).unwrap();
                strip.draw_panel(&panel, &settings);
                for row in 0..STRIP_ROWS {
                    for column in 0..NATIVE_WIDTH {
                        let index = (row * NATIVE_WIDTH + column) * 2;
                        let color = u16::from_be_bytes([pixels[index], pixels[index + 1]]);
                        let (x, y) = if panel.display_orientation() == 2 {
                            (first_row + row, 171 - column)
                        } else { (639 - first_row - row, column) };
                        reconstructed[y * 640 + x] = color;
                    }
                }
            }
            assert_eq!(full.0, reconstructed, "screen {screen:?}");
        }
        assert!(Strip::new(639, &mut [0; STRIP_BYTES]).is_none());
    }

    #[test]
    fn status_states_match_full_and_strip_rendering() {
        use crate::lionel_ui::ReceiverStatus;
        let settings = Settings::default();
        let panel = Panel::default();
        let mut frames = std::vec::Vec::new();
        for status in [
            ReceiverStatus::Starting,
            ReceiverStatus::Ready,
            ReceiverStatus::Fault,
        ] {
            let mut full = Frame(vec![0; 640 * 172]);
            lionel_ui::draw(&mut full, &panel, &settings).unwrap();
            lionel_ui::draw_status_state(&mut full, 65, true, status).unwrap();
            let mut reconstructed = vec![0u16; 640 * 172];
            for first_row in (0..640).step_by(STRIP_ROWS) {
                let mut pixels = [0; STRIP_BYTES];
                let mut strip = Strip::new(first_row, &mut pixels).unwrap();
                lionel_ui::draw(&mut strip, &panel, &settings).unwrap();
                lionel_ui::draw_status_state(&mut strip, 65, true, status).unwrap();
                for row in 0..STRIP_ROWS {
                    for column in 0..NATIVE_WIDTH {
                        let index = (row * NATIVE_WIDTH + column) * 2;
                        let x = 639 - first_row - row;
                        reconstructed[column * 640 + x] =
                            u16::from_be_bytes([pixels[index], pixels[index + 1]]);
                    }
                }
            }
            assert_eq!(full.0, reconstructed, "status {status:?}");
            frames.push(full.0);
        }
        assert_ne!(frames[0], frames[1]);
        assert_ne!(frames[1], frames[2]);
        assert_ne!(frames[0], frames[2]);
    }

    #[test]
    fn audio_editor_redraw_reflects_volume_and_mute() {
        let mut panel = Panel::default();
        panel.screen = Screen::Audio;
        let mut settings = Settings::default();
        let mut base = Frame(vec![0; 640 * 172]);
        lionel_ui::draw(&mut base, &panel, &settings).unwrap();
        settings.volume = 50;
        let mut changed = Frame(vec![0; 640 * 172]);
        lionel_ui::draw(&mut changed, &panel, &settings).unwrap();
        assert_ne!(base.0, changed.0);
        settings.muted = true;
        let mut muted = Frame(vec![0; 640 * 172]);
        lionel_ui::draw(&mut muted, &panel, &settings).unwrap();
        assert_ne!(changed.0, muted.0);
    }

    #[test]
    fn save_progress_partial_redraw_covers_changed_pixels() {
        let mut panel = Panel::default();
        panel.screen = Screen::Settings;
        let settings = Settings::default();
        let mut before = Frame(vec![0; 640 * 172]);
        lionel_ui::draw(&mut before, &panel, &settings).unwrap();
        panel.save_started();
        let mut saving = Frame(vec![0; 640 * 172]);
        lionel_ui::draw(&mut saving, &panel, &settings).unwrap();
        let mut changed = false;
        for (index, (old, new)) in before.0.iter().zip(&saving.0).enumerate() {
            if old != new {
                changed = true;
                assert!((512..640).contains(&(639 - index % 640)));
            }
        }
        assert!(changed);
    }
}
