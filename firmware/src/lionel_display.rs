//! Landscape-to-portrait RGB565 strip buffer for the AXS15231B panel.
use core::convert::Infallible;
use embedded_graphics::{
    pixelcolor::{Rgb565, raw::RawU16},
    prelude::*,
    primitives::Rectangle,
};

pub const NATIVE_WIDTH: usize = 172;
pub const STRIP_ROWS: usize = 8;
pub const STRIP_BYTES: usize = NATIVE_WIDTH * STRIP_ROWS * 2;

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

pub struct Strip<'a> {
    first_row: usize,
    rotated: bool,
    orientation: u8,
    pixels: &'a mut [u8; STRIP_BYTES],
}

impl<'a> Strip<'a> {
    pub fn new(first_row: usize, pixels: &'a mut [u8; STRIP_BYTES]) -> Option<Self> {
        if first_row % STRIP_ROWS != 0 || first_row + STRIP_ROWS > 640 {
            return None;
        }
        Some(Self {
            first_row,
            pixels,
            rotated: false,
            orientation: 0,
        })
    }

    pub fn rotated(
        first_row: usize,
        pixels: &'a mut [u8; STRIP_BYTES],
        rotated: bool,
    ) -> Option<Self> {
        let mut strip = Self::new(first_row, pixels)?;
        strip.rotated = rotated;
        strip.orientation = if rotated { 2 } else { 0 };
        Some(strip)
    }
    pub fn oriented(
        first_row: usize,
        pixels: &'a mut [u8; STRIP_BYTES],
        orientation: u8,
    ) -> Option<Self> {
        let mut strip = Self::new(first_row, pixels)?;
        strip.rotated = orientation == 2;
        strip.orientation = orientation.min(3);
        Some(strip)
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
        for Pixel(point, color) in pixels {
            let size = self.size();
            if point.x < 0
                || point.y < 0
                || point.x >= size.width as i32
                || point.y >= size.height as i32
            {
                continue;
            }
            let (row, column) = match self.orientation {
                1 => (point.y as usize, point.x as usize),
                2 => (point.x as usize, 171 - point.y as usize),
                3 => (639 - point.y as usize, 171 - point.x as usize),
                _ => (639 - point.x as usize, point.y as usize),
            };
            if row < self.first_row || row >= self.first_row + STRIP_ROWS {
                continue;
            }
            let index = ((row - self.first_row) * NATIVE_WIDTH + column) * 2;
            self.pixels[index..index + 2]
                .copy_from_slice(&RawU16::from(color).into_inner().to_be_bytes());
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        if self.orientation % 2 == 1 {
            let y = if self.orientation == 1 {
                self.first_row
            } else {
                640 - self.first_row - STRIP_ROWS
            };
            let strip = Rectangle::new(Point::new(0, y as i32), Size::new(172, STRIP_ROWS as u32));
            return self.draw_iter(area.intersection(&strip).points().map(|p| Pixel(p, color)));
        }
        let strip = Rectangle::new(
            Point::new(
                if self.rotated {
                    self.first_row as i32
                } else {
                    (640 - self.first_row - STRIP_ROWS) as i32
                },
                0,
            ),
            Size::new(STRIP_ROWS as u32, 172),
        );
        self.draw_iter(
            area.intersection(&strip)
                .points()
                .map(|point| Pixel(point, color)),
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::{
        lionel::Settings,
        lionel_ui::{self, Panel, Screen},
    };
    use std::vec;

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
        let mut strip = Strip::rotated(632, &mut bytes, true).unwrap();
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
            Screen::Frequency,
            Screen::Filter,
            Screen::Step,
            Screen::Gain,
            Screen::Audio,
            Screen::Settings,
            Screen::SettingsMore,
            Screen::RfInput,
            Screen::Brightness,
            Screen::Deemphasis,
            Screen::Rotation,
            Screen::Theme,
            Screen::Time,
            Screen::CwPitch,
            Screen::Squelch,
            Screen::Splash,
        ] {
            let mut panel = Panel::default();
            panel.screen = screen;
            panel.decoder = Some(crate::lionel_decoder::DecoderKind::Rds);
            let _ = panel.decoder_text.push_str("TEST RESULT\nSECOND LINE");
            panel.orientation = 1;
            let mut full = Portrait(vec![0; 172 * 640]);
            lionel_ui::draw(&mut full, &panel, &settings).unwrap();
            for orientation in [1, 3] {
                for row in (0..640).step_by(STRIP_ROWS) {
                    let mut bytes = [0; STRIP_BYTES];
                    let mut strip = Strip::oriented(row, &mut bytes, orientation).unwrap();
                    lionel_ui::draw(&mut strip, &panel, &settings).unwrap();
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
            Screen::Mode,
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
        ] {
            let mut full = Frame(vec![0; 640 * 172]);
            let mut panel = Panel::default();
            panel.screen = screen;
            panel.decoder = Some(crate::lionel_decoder::DecoderKind::Rds);
            let _ = panel.decoder_text.push_str("TEST RESULT\nSECOND LINE");
            lionel_ui::draw(&mut full, &panel, &settings).unwrap();
            let mut reconstructed = vec![0u16; 640 * 172];
            for first_row in (0..640).step_by(STRIP_ROWS) {
                let mut pixels = [0; STRIP_BYTES];
                let mut strip = Strip::new(first_row, &mut pixels).unwrap();
                lionel_ui::draw(&mut strip, &panel, &settings).unwrap();
                for row in 0..STRIP_ROWS {
                    for column in 0..NATIVE_WIDTH {
                        let index = (row * NATIVE_WIDTH + column) * 2;
                        let color = u16::from_be_bytes([pixels[index], pixels[index + 1]]);
                        let x = 639 - first_row - row;
                        reconstructed[column * 640 + x] = color;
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
