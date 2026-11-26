use crate::lionel::{Mode, Settings};
use crate::lionel_ui::{Panel, draw_menu_label};
use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyle,
        ascii::{FONT_7X13, FONT_10X20},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::Rectangle,
    text::Text,
};
use heapless::String;

const ACCENT: Rgb565 = Rgb565::new(18, 60, 24);
const BUTTON: Rgb565 = Rgb565::new(3, 13, 10);

fn button<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    bounds: Rectangle,
    text: &str,
    active: bool,
) -> Result<(), D::Error> {
    target.fill_solid(&bounds, BUTTON)?;
    draw_menu_label(
        target,
        text,
        bounds,
        if active { ACCENT } else { Rgb565::WHITE },
    )
}

pub(crate) fn draw_fm<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    let text = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let (x, y) = if portrait { (9, 82) } else { (141, 26) };
    Text::new("FM ANALYSIS", Point::new(x, y), title).draw(target)?;
    let report = panel.fm_report.filter(|_| settings.mode == Mode::Wfm);
    if let Some(report) = report {
        for (index, (label, hz)) in [
            ("Peak +", report.positive_hz as i32),
            ("Peak -", report.negative_hz as i32),
            ("RMS", report.rms_hz as i32),
            ("Offset", report.center_hz),
            ("19k pilot", report.pilot_hz as i32),
            ("L-R RMS", report.stereo_rms_hz as i32),
            ("38k leak", report.residual_38_hz as i32),
            ("RDS RMS", report.rds_rms_hz as i32),
        ]
        .into_iter()
        .enumerate()
        {
            let absolute = hz.unsigned_abs();
            let mut line = String::<28>::new();
            let _ = write!(
                line,
                "{label} {}{}.{:02} kHz",
                if hz < 0 { "-" } else { "" },
                absolute / 1000,
                (absolute % 1000) / 10
            );
            let position = if portrait {
                Point::new(x, y + 39 + index as i32 * 32)
            } else {
                Point::new(
                    x + 165 * (index % 2) as i32,
                    y + 27 + 24 * (index / 2) as i32,
                )
            };
            Text::new(&line, position, text).draw(target)?;
        }
        let mut line = String::<28>::new();
        match (panel.fm_test, report.tone_separation) {
            (1 | 2, Some(separation)) => {
                let db = separation[usize::from(panel.fm_test - 1)];
                let _ = write!(line, "Isolation {:+.1} dB", f32::from(db) / 10.0);
            }
            (1 | 2, None) => {
                let _ = line.push_str("Awaiting 1 kHz tone");
            }
            _ => {
                let _ = line.push_str("Isolation via 1 kHz test");
            }
        }
        Text::new(&line, Point::new(x, if portrait { 402 } else { 148 }), text).draw(target)?;
    } else {
        let message = if settings.mode == Mode::Wfm {
            "Measuring MPX"
        } else {
            "Select WFM first"
        };
        Text::new(message, Point::new(x, y + 39), text).draw(target)?;
    }
    let (rds, test) = if portrait {
        (
            Rectangle::new(Point::new(5, 460), Size::new(162, 72)),
            Rectangle::new(Point::new(5, 548), Size::new(162, 72)),
        )
    } else {
        (
            Rectangle::new(Point::new(471, 2), Size::new(167, 82)),
            Rectangle::new(Point::new(471, 88), Size::new(167, 82)),
        )
    };
    button(target, rds, "RDS DETAILS", panel.pressed_key() == Some(3))?;
    button(
        target,
        test,
        ["L/R TEST", "1k LEFT ONLY", "1k RIGHT ONLY"][usize::from(panel.fm_test)],
        panel.fm_test != 0 || panel.pressed_key() == Some(6),
    )
}

pub(crate) fn draw_spectrum<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    let text = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let mut frequency = String::<24>::new();
    let _ = write!(
        frequency,
        "{}.{:03} MHz",
        settings.frequency / 1_000_000,
        (settings.frequency / 1000) % 1000
    );
    Text::new(&frequency, Point::new(141, 24), text).draw(target)?;
    button(
        target,
        Rectangle::new(Point::new(300, 2), Size::new(167, 32)),
        "DRM B",
        !panel.spectrum_e,
    )?;
    if settings.frequency >= 40_000_000 {
        button(
            target,
            Rectangle::new(Point::new(471, 2), Size::new(167, 32)),
            "DRM E",
            panel.spectrum_e,
        )?;
    } else {
        Text::new("DRM E: 40 MHz+", Point::new(478, 24), text).draw(target)?;
    }

    const PLOT: Rectangle = Rectangle::new(Point::new(142, 42), Size::new(448, 104));
    target.fill_solid(&PLOT, Rgb565::BLACK)?;
    for (label, y) in [("0", 42), ("-50", 93), ("-100", 142)] {
        target.fill_solid(
            &Rectangle::new(Point::new(142, y), Size::new(448, 1)),
            BUTTON,
        )?;
        Text::new(label, Point::new(594, y + 3), text).draw(target)?;
    }
    if let Some(spectrum) = &panel.spectrum {
        for (index, &level) in spectrum.bins.iter().enumerate() {
            let height = u32::from(level) * 102 / 100;
            if height != 0 {
                target.fill_solid(
                    &Rectangle::new(
                        Point::new(
                            142 + (index * 448 / spectrum.bins.len()) as i32,
                            146 - height as i32,
                        ),
                        Size::new(2, height),
                    ),
                    ACCENT,
                )?;
            }
        }
    } else {
        Text::new("Waiting for I/Q", Point::new(302, 112), text).draw(target)?;
    }
    let (left, right) = if panel.spectrum_e {
        ("-60 kHz", "+60 kHz")
    } else {
        ("-12 kHz", "+12 kHz")
    };
    Text::new(left, Point::new(142, 165), text).draw(target)?;
    Text::new("0", Point::new(363, 165), text).draw(target)?;
    Text::new(right, Point::new(540, 165), text).draw(target)?;
    Text::new("dBFS", Point::new(594, 165), text).draw(target)?;
    Ok(())
}
