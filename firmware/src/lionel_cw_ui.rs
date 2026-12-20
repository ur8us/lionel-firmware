//! Frequency-anchored text lanes for the visual Morse decoder.
use crate::lionel_cw::{LANES, Station, View};
use crate::lionel_ui::{NAVIGATION, Panel, Screen};
use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyle,
        ascii::{FONT_6X10, FONT_8X13_BOLD, FONT_10X20},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::Text,
};

const HOLD_MS: u32 = 4_000;
// Two FFT bins. A returning caller can drift a little between reports.
const REPLACE_HZ: u16 = 45;

struct Line {
    station: Station,
    held_since: Option<u32>,
}

/// Keep old text on the display without occupying a decoder track.
#[derive(Default)]
pub struct Display {
    generation: u32,
    spectrum: [u8; 32],
    lines: heapless::Vec<Line, LANES>,
}

impl Display {
    fn live(&self) -> impl Iterator<Item = &Station> {
        self.lines
            .iter()
            .filter(|l| l.held_since.is_none())
            .map(|l| &l.station)
    }

    pub fn update(&mut self, generation: u32, report: Option<View>, now: u32) -> bool {
        let mut dirty = false;
        if self.generation != generation {
            self.generation = generation;
            self.lines.clear();
            self.spectrum.fill(0);
            dirty = true;
        }
        let count = self.lines.len();
        self.lines
            .retain(|l| l.held_since.is_none_or(|t| now.wrapping_sub(t) < HOLD_MS));
        dirty |= self.lines.len() != count;

        let Some(view) = report else { return dirty };
        dirty |= self.spectrum != view.spectrum;
        self.spectrum = view.spectrum;
        if self.live().eq(view.stations.iter()) {
            return dirty;
        }

        // Rebuild live rows from this report. Never renew a hold just
        // because another report arrives or the spectrum changes.
        self.lines.retain_mut(|line| {
            if view
                .stations
                .iter()
                .any(|s| s.hz.abs_diff(line.station.hz) <= REPLACE_HZ)
            {
                return false;
            }
            line.held_since.get_or_insert(now);
            true
        });
        while self.lines.len() + view.stations.len() > LANES {
            let oldest = self
                .lines
                .iter()
                .enumerate()
                .max_by_key(|(_, l)| now.wrapping_sub(l.held_since.unwrap_or(now)))
                .unwrap()
                .0;
            self.lines.swap_remove(oldest);
        }
        for station in view.stations {
            let _ = self.lines.push(Line {
                station,
                held_since: None,
            });
        }
        self.lines.sort_unstable_by_key(|l| l.station.hz);
        true
    }
}

pub(crate) fn back(portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(4, 600), Size::new(164, 39))
    } else {
        Rectangle::new(Point::new(564, 1), Size::new(73, 42))
    }
}
pub(crate) fn portrait_back_point(x: u16, y: u16) -> Option<(u16, u16)> {
    back(true)
        .contains(Point::new(x.into(), y.into()))
        .then_some((600, 20))
}

// Pack nearby text lanes while preserving their frequency order.
fn pack(points: &mut [i32], sizes: &[i32], low: i32, high: i32) {
    let mut edge = low;
    for (p, &size) in points.iter_mut().zip(sizes) {
        *p = (*p - size / 2).max(edge);
        edge = *p + size + 2;
    }
    edge = high;
    for (p, &size) in points.iter_mut().zip(sizes).rev() {
        *p = (*p).min(edge - size);
        edge = *p - 2;
    }
}
fn wrapped(s: &str, columns: usize) -> heapless::Deque<&str, 5> {
    let mut rows = heapless::Deque::new();
    let mut rest = s.trim();
    while !rest.is_empty() {
        let n = if rest.len() <= columns {
            rest.len()
        } else {
            rest[..=columns]
                .rfind(' ')
                .filter(|&n| n > 0)
                .unwrap_or(columns)
        };
        if rows.is_full() {
            rows.pop_front();
        }
        let _ = rows.push_back(&rest[..n]);
        rest = rest[n..].trim_start();
    }
    rows
}
pub(crate) fn draw<D: DrawTarget<Color = Rgb565>>(
    d: &mut D,
    panel: &Panel,
    settings: &crate::lionel::Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    let green = Rgb565::new(18, 60, 24);
    let muted = Rgb565::new(16, 39, 20);
    let small = MonoTextStyle::new(&FONT_6X10, muted);
    let stations = &panel.cw_view.lines;
    let live = panel.cw_view.live().count();
    let n = stations.len();
    let demo = panel.screen == Screen::CwDemo;
    let mut label = heapless::String::<32>::new();
    Text::new(
        if demo { "CW DEMO" } else { "CW VISUAL" },
        Point::new(7, 19),
        MonoTextStyle::new(&FONT_10X20, green),
    )
    .draw(d)?;
    if demo {
        let _ = label.push_str(crate::lionel_cw_demo::BAND_LABEL);
    } else {
        let _ = write!(
            label,
            "{}.{:03} MHz",
            settings.frequency / 1_000_000,
            settings.frequency / 1000 % 1000
        );
    }
    Text::new(
        &label,
        if portrait {
            Point::new(7, 40)
        } else {
            Point::new(114, 19)
        },
        small,
    )
    .draw(d)?;
    label.clear();
    let _ = write!(label, "{} SIGNAL{}", live, if live == 1 { "" } else { "S" });
    Text::new(
        &label,
        if portrait {
            Point::new(102, 40)
        } else {
            Point::new(310, 19)
        },
        small,
    )
    .draw(d)?;
    let b = back(portrait);
    b.into_styled(PrimitiveStyle::with_fill(Rgb565::new(3, 14, 16)))
        .draw(d)?;
    let button = MonoTextStyle::new(&FONT_8X13_BOLD, NAVIGATION);
    if demo {
        label.clear();
        let _ = write!(label, "{}s", panel.cw_demo_seconds);
        Text::new("< BACK", b.center() - Point::new(24, 2), button).draw(d)?;
        Text::new(
            &label,
            b.center() + Point::new(-(label.len() as i32 * 4), 14),
            button,
        )
        .draw(d)?;
        if !panel.decoder_text.is_empty() {
            Text::new(
                &panel.decoder_text,
                if portrait {
                    Point::new(6, 73)
                } else {
                    Point::new(180, 62)
                },
                small,
            )
            .draw(d)?;
        }
    } else {
        Text::new("< BACK", b.center() - Point::new(24, -4), button).draw(d)?;
    }
    if panel.pressed_key() == Some(0) {
        b.into_styled(PrimitiveStyle::with_stroke(Rgb565::WHITE, 2))
            .draw(d)?;
    }
    let axis = |hz: i32| {
        if portrait {
            577 - hz * 510 / 3000
        } else {
            12 + hz * 614 / 3000
        }
    };
    for (i, &height) in panel.cw_view.spectrum.iter().enumerate() {
        let a = axis(i as i32 * 3000 / 32);
        let b = axis((i as i32 + 1) * 3000 / 32);
        let h = u32::from(height) + 1;
        let r = if portrait {
            Rectangle::new(Point::new(27, b), Size::new(h, (a - b) as u32))
        } else {
            Rectangle::new(Point::new(a, 151 - h as i32), Size::new((b - a) as u32, h))
        };
        r.into_styled(PrimitiveStyle::with_fill(Rgb565::new(5, 20, 19)))
            .draw(d)?;
    }
    for j in 0..=3 {
        let a = axis(j * 1000);
        let p = if portrait {
            Point::new(2, a + 3)
        } else {
            Point::new(a.min(610), 166)
        };
        Text::new(["0", "1k", "2k", "3k"][j as usize], p, small).draw(d)?;
    }
    if n == 0 {
        Text::new(
            if panel.decoder_text.contains("MEMORY") {
                "MEMORY UNAVAILABLE"
            } else {
                "Listening for CW..."
            },
            if portrait {
                Point::new(43, 311)
            } else {
                Point::new(245, 87)
            },
            MonoTextStyle::new(&FONT_6X10, muted),
        )
        .draw(d)?;
        return Ok(());
    }
    let landscape_width = (632 / n) as i32 - 2;
    let mut points = [0; LANES];
    let mut sizes = [0; LANES];
    let mut dense = [false; LANES];
    for j in 0..n {
        let i = if portrait { n - 1 - j } else { j };
        let hz = stations[i].station.hz;
        dense[j] = stations
            .iter()
            .enumerate()
            .any(|(k, s)| k != i && hz.abs_diff(s.station.hz) < 300);
        points[j] = axis(hz.into());
        sizes[j] = if portrait {
            if dense[j] { 24 } else { 34 }
        } else if dense[j] {
            60.min(landscape_width)
        } else {
            124.min(landscape_width)
        };
    }
    pack(
        &mut points[..n],
        &sizes[..n],
        if portrait { 55 } else { 4 },
        if portrait { 588 } else { 636 },
    );
    for j in 0..n {
        let line = &stations[if portrait { n - 1 - j } else { j }];
        let s = &line.station;
        let line_held = line.held_since.is_some();
        let ink = if line_held { muted } else { green };
        let start = points[j];
        let center = start + sizes[j] / 2;
        let font = if dense[j] {
            &FONT_6X10
        } else {
            &FONT_8X13_BOLD
        };
        let cell = font.character_size.width as usize;
        if portrait {
            let s = s.text.trim_end();
            let line = &s[s.len().saturating_sub(123 / cell)..];
            let x = 169 - (line.len() * cell) as i32;
            Text::new(
                line,
                Point::new(x, center + font.character_size.height as i32 / 2 - 1),
                MonoTextStyle::new(font, ink),
            )
            .draw(d)?;
        } else {
            let rows = wrapped(&s.text, (sizes[j] as usize - 2) / cell);
            for (row, line) in rows.iter().rev().enumerate() {
                Text::new(
                    line,
                    Point::new(
                        start,
                        128 - row as i32 * (font.character_size.height as i32 + 1),
                    ),
                    MonoTextStyle::new(
                        font,
                        if row == 0 || line_held {
                            ink
                        } else {
                            Rgb565::WHITE
                        },
                    ),
                )
                .draw(d)?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn report(tones: &[u16]) -> Option<View> {
        let mut v = View::default();
        for &hz in tones {
            v.stations
                .push(Station {
                    hz,
                    text: "CQ W1AW".try_into().unwrap(),
                })
                .unwrap();
        }
        Some(v)
    }

    #[test]
    fn text_remains_four_seconds_after_loss_even_across_timer_wrap() {
        let mut d = Display::default();
        let start = u32::MAX - 1000;
        assert!(d.update(1, report(&[700]), start - 160));
        assert!(d.update(1, report(&[]), start));
        assert_eq!(d.live().count(), 0);
        assert!(!d.update(1, report(&[]), start.wrapping_add(3000)));
        assert!(!d.update(1, None, start.wrapping_add(3999)));
        assert_eq!(d.lines[0].station.text, "CQ W1AW");
        assert!(d.update(1, None, start.wrapping_add(4000)));
        assert!(d.lines.is_empty());
    }

    #[test]
    fn live_callers_take_precedence_and_retuning_clears_the_hold() {
        let mut d = Display::default();
        d.update(1, report(&[300, 500]), 0);
        d.update(1, report(&[500]), 160);
        d.update(1, report(&[]), 320);
        let mut tones: [u16; LANES] = core::array::from_fn(|i| 700 + 180 * i as u16);
        d.update(1, report(&tones[1..]), 480);
        assert_eq!(d.lines.len(), LANES);
        assert_eq!(d.lines[0].station.hz, 500);
        assert_eq!(d.lines[0].held_since, Some(320));
        d.update(1, report(&tones), 640);
        assert!(d.live().map(|s| s.hz).eq(tones));
        d.update(1, report(&[]), 800);
        tones[0] += 15;
        d.update(1, report(&tones[..1]), 960);
        assert_eq!(d.lines.len(), LANES);
        assert_eq!(d.lines[0].station.hz, 715);
        assert_eq!(d.lines[0].held_since, None);
        assert_eq!(d.lines[1].held_since, Some(800));
        assert!(d.update(2, None, 1000));
        assert!(d.lines.is_empty());
    }

    #[test]
    fn dense_lanes_stay_inside_and_do_not_overlap_at_either_edge() {
        for center in [4, 300, 632] {
            let width = (632 / LANES) as i32 - 2;
            let mut p = [center; LANES];
            let widths = [width; LANES];
            pack(&mut p, &widths, 4, 636);
            assert!(p[0] >= 4 && p[LANES - 1] + width <= 636);
            assert!(p.windows(2).all(|pair| pair[0] + width + 2 <= pair[1]));
        }
    }
    #[test]
    fn long_words_and_history_scroll_from_the_bottom() {
        let lines = wrapped("A B CDEFGHI JK LM NO PQ", 3);
        assert!(lines.iter().all(|l| l.len() <= 3));
        assert_eq!(lines.back(), Some(&"PQ"));
        assert_eq!(lines.len(), 5);
    }
}

#[cfg(test)]
mod navigation {
    use super::*;
    use crate::{
        lionel::{Mode, Settings},
        lionel_decoder::{DecoderKind, restore_station_settings, station_receiver_settings},
        lionel_ui::Screen,
    };
    #[test]
    fn opens_from_both_grids_and_back_restores_the_parent_and_mode() {
        for portrait in [false, true] {
            let mut p = Panel::default();
            let settings = Settings {
                mode: Mode::Am,
                ..Settings::default()
            };
            p.screen = Screen::Decoders;
            let (x, y) = if portrait {
                crate::lionel_portrait::logical(Screen::Decoders, 85, 505).unwrap()
            } else {
                (55, 40)
            };
            p.down(x, y);
            p.up(x, y, settings);
            assert!(p.is_visual_cw());
            let cw = station_receiver_settings(settings, DecoderKind::Cw).unwrap();
            assert_eq!(cw.mode, Mode::Cw);
            assert_eq!(cw.frequency, settings.frequency);
            assert_eq!(cw.rf_input, settings.rf_input);
            let (x, y) = if portrait {
                portrait_back_point(85, 620).unwrap()
            } else {
                (600, 20)
            };
            p.down(x, y);
            p.up(x, y, cw);
            assert_eq!(p.screen, Screen::Decoders);
            assert_eq!(restore_station_settings(cw, settings), settings);
        }
    }

    #[cfg(not(feature = "basic-receiver"))]
    #[test]
    fn demo_menu_is_available_in_both_orientations_without_psram() {
        let settings = Settings {
            mode: Mode::Wfm,
            frequency: 88_400_000,
            ..Settings::default()
        };
        for portrait in [false, true] {
            let mut panel = Panel::default();
            panel.screen = Screen::More;
            for (landscape, vertical, destination) in [
                ((510, 130), (40, 518), Screen::Demo),
                ((200, 42), (86, 100), Screen::CwDemo),
                ((600, 20), (86, 620), Screen::Demo),
            ] {
                let (x, y) = if portrait && panel.screen == Screen::CwDemo {
                    portrait_back_point(vertical.0, vertical.1).unwrap()
                } else if portrait {
                    crate::lionel_portrait::logical(panel.screen, vertical.0, vertical.1).unwrap()
                } else {
                    landscape
                };
                panel.down(x, y);
                assert!(panel.up(x, y, settings).is_none());
                assert_eq!(panel.screen, destination);
                if destination == Screen::CwDemo {
                    assert_eq!(panel.active_decoder(), Some(DecoderKind::CwDemo));
                    assert_eq!(panel.cw_demo_seconds, crate::lionel_cw_demo::SECONDS);
                }
            }
            panel.screen = Screen::More;
            panel.drm_available = true;
            let (x, y) = if portrait {
                crate::lionel_portrait::logical(Screen::More, 126, 598).unwrap()
            } else {
                (600, 130)
            };
            panel.down(x, y);
            panel.up(x, y, settings);
            assert_eq!(panel.screen, Screen::MoreNext);
        }
    }
}
