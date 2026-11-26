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
        Rectangle::new(Point::new(273, 2), Size::new(104, 32)),
        "DRM B",
        !panel.spectrum_e,
    )?;
    if settings.frequency >= 40_000_000 {
        button(
            target,
            Rectangle::new(Point::new(379, 2), Size::new(104, 32)),
            "DRM E",
            panel.spectrum_e,
        )?;
    } else {
        Text::new("E: 40 MHz+", Point::new(391, 24), text).draw(target)?;
    }
    button(
        target,
        Rectangle::new(Point::new(485, 2), Size::new(153, 32)),
        "INFO",
        panel.pressed_key() == Some(4),
    )?;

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

pub(crate) fn draw_drm_test_info<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    use crate::lionel_drm::{Lock, ScanStage};
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let text = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let status = &panel.drm;
    let mode = if panel.spectrum_e { 'E' } else { 'B' };
    let mut line = String::<72>::new();
    let _ = write!(line, "DRM {mode} STATION INFO  {}.{:03} MHz",
        settings.frequency / 1_000_000, settings.frequency / 1000 % 1000);
    Text::new(&line, Point::new(142, 21), title).draw(target)?;

    let message = match panel.scan_stage {
        ScanStage::Capturing => "Capturing 4 seconds of I/Q",
        ScanStage::Decoding => "Decoding recorded FAC and SDC",
        ScanStage::NoMemory => "Insufficient PSRAM for scan",
        ScanStage::CaptureInterrupted => "I/Q interrupted. Rescan to retry",
        ScanStage::Complete if status.digital.fac == 0 => "No valid DRM FAC received",
        ScanStage::Complete if status.digital.sdc == 0 => "FAC received. No valid SDC",
        ScanStage::Complete if status.lock != Lock::Locked => "Partial result from recording",
        ScanStage::Complete => "Scan complete",
    };
    if panel.scan_stage == ScanStage::Complete {
        line.clear();
        let stream = status.digital;
        let _ = write!(line, "Mode {}  {} kHz  {}  {} streams  {:.1} kbps",
            status.mode, status.bandwidth_hz / 1000, stream.modulation, stream.streams,
            stream.bitrate as f32 / 1000.0);
        Text::new(&line, Point::new(142, 43), text).draw(target)?;
        line.clear();
        let _ = write!(line, "FAC {}  SDC {}", stream.fac, stream.sdc);
        Text::new(&line, Point::new(142, 59), text).draw(target)?;
    }
    if let Some(service) = status.services.get(panel.scan_service) {
        line.clear();
        let _ = write!(line, "{}  ({}/{})", service.label, panel.scan_service + 1, status.services.len());
        Text::new(&line, Point::new(142, 81), title).draw(target)?;
        line.clear();
        let _ = write!(line, "{}", service.codec);
        if service.rate_hz != 0 {
            let _ = write!(line, "  {} Hz  {} ch", service.rate_hz, service.channels);
        }
        if let Some(id) = service.service_id {
            let _ = write!(line, "  ID {id:06X}");
        }
        if let Some(language) = service.language {
            let _ = write!(line, "  {language}");
        }
        Text::new(&line, Point::new(142, 98), text).draw(target)?;
        if let Some(programme) = service.programme_type.filter(|_| service.rate_hz != 0) {
            Text::new(programme, Point::new(473, 98), text).draw(target)?;
        }
        for (index, app) in service.applications.iter().enumerate() {
            line.clear();
            let name = if app.id == Some(0x44a) { "Journaline" }
                else if app.packet_mode { "Data packets" } else { "Data stream" };
            let _ = write!(line, "{name} S{}", app.stream);
            if let Some(id) = app.id {
                let _ = write!(line, " {:X}:{id:04X}", app.domain);
            }
            Text::new(&line, Point::new(
                142 + 246 * (index % 2) as i32, 115 + 15 * (index / 2) as i32,
            ), text).draw(target)?;
        }
    }
    Text::new(message, Point::new(142, 155), text).draw(target)?;
    button(target, Rectangle::new(Point::new(351, 134), Size::new(134, 36)),
        "RESCAN", panel.pressed_key() == Some(2))?;
    if status.services.len() > 1 {
        button(target, Rectangle::new(Point::new(487, 134), Size::new(151, 36)),
            "NEXT", panel.pressed_key() == Some(3))?;
    }
    Ok(())
}
