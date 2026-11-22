use astra918_firmware::{
    lionel::{Receiver, Settings},
    lionel_ui::{Panel, Screen, draw},
};
use embedded_graphics::{pixelcolor::Rgb565, prelude::*};
use embedded_graphics_simulator::{
    OutputSettingsBuilder, SimulatorDisplay, SimulatorEvent, Window,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut display = SimulatorDisplay::<Rgb565>::new(Size::new(640, 172));
    // A native-size, headless rendering is useful for layout review and CI.
    let mut args = std::env::args_os().skip(1);
    if let Some(path) = args.next() {
        if path == "--screens" {
            let directory = args
                .next()
                .ok_or("--screens requires an output directory")?;
            return render_walkthrough(std::path::Path::new(&directory));
        }
        let panel = Panel::default();
        let receiver = Receiver::default();
        draw(&mut display, &panel, &receiver.applied())?;
        astra918_firmware::lionel_ui::draw_status(
            &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                &mut display,
                receiver.applied().theme,
            ),
            65,
            true,
            true,
        )?;
        let output = OutputSettingsBuilder::new().scale(1).build();
        display.to_rgb_output_image(&output).save_png(path)?;
        return Ok(());
    }
    let output = OutputSettingsBuilder::new().scale(2).build();
    let mut window = Window::new("Lionel receiver", &output);
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    loop {
        panel.ready = true;
        panel.meter = 65;
        draw(&mut display, &panel, &receiver.applied())?;
        if panel.screen == Screen::Home && panel.orientation % 2 == 0 {
            astra918_firmware::lionel_ui::draw_status(
                &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                    &mut display,
                    receiver.applied().theme,
                ),
                65,
                false,
                true,
            )?;
        }
        window.update(&display);
        let events: Vec<_> = window.events().collect();
        for event in events {
            match event {
                SimulatorEvent::Quit => return Ok(()),
                SimulatorEvent::MouseButtonDown { point, .. } => {
                    if let Some((x, y)) = panel_coordinate(&panel, point) {
                        panel.down(x, y);
                    }
                }
                SimulatorEvent::MouseMove { point } => {
                    let (x, y) = panel_coordinate(&panel, point).unwrap_or((u16::MAX, u16::MAX));
                    panel.move_to(x, y);
                }
                SimulatorEvent::MouseButtonUp { point, .. } => {
                    if let Some((x, y)) = panel_coordinate(&panel, point) {
                        let applied: Settings = receiver.applied();
                        if let Some(candidate) = panel.up(x, y, applied)
                            && receiver.prepare(candidate)
                        {
                            receiver.finish(true);
                            panel.settings_changed();
                            let orientation = if receiver.applied().rotation == 4 {
                                0
                            } else {
                                receiver.applied().rotation
                            };
                            if panel.orientation != orientation {
                                panel.orientation = orientation;
                                panel.cancel();
                                let size = if orientation % 2 == 1 {
                                    Size::new(172, 640)
                                } else {
                                    Size::new(640, 172)
                                };
                                display = SimulatorDisplay::<Rgb565>::new(size);
                                window = Window::new("Lionel receiver", &output);
                            }
                        }
                    } else {
                        panel.cancel();
                    }
                }
                _ => {}
            }
        }
        std::thread::sleep(std::time::Duration::from_millis(16));
    }
}

/// Follow the same touch transitions as the interactive simulator and save
/// native-size frames for a repeatable visual review.
fn render_walkthrough(directory: &std::path::Path) -> Result<(), Box<dyn std::error::Error>> {
    std::fs::create_dir_all(directory)?;
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    let mut display = SimulatorDisplay::<Rgb565>::new(Size::new(640, 172));
    let output = OutputSettingsBuilder::new().scale(1).build();
    let snapshot = |name: &str,
                    expected: Screen,
                    panel: &Panel,
                    receiver: &Receiver,
                    display: &mut SimulatorDisplay<Rgb565>|
     -> Result<(), Box<dyn std::error::Error>> {
        assert_eq!(panel.screen, expected, "unexpected screen at {name}");
        draw(display, panel, &receiver.applied())?;
        if expected == Screen::Home {
            astra918_firmware::lionel_ui::draw_status(
                &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                    display,
                    receiver.applied().theme,
                ),
                65,
                true,
                true,
            )?;
        }
        display
            .to_rgb_output_image(&output)
            .save_png(directory.join(format!("{name}.png")))?;
        Ok(())
    };
    let tap = |panel: &mut Panel, receiver: &mut Receiver, x, y| {
        panel.down(x, y);
        if let Some(candidate) = panel.up(x, y, receiver.applied()) {
            assert!(receiver.prepare(candidate));
            receiver.finish(true);
        }
    };
    snapshot("01-home", Screen::Home, &panel, &receiver, &mut display)?;
    tap(&mut panel, &mut receiver, 50, 20);
    snapshot(
        "02-frequency",
        Screen::Frequency,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 30, 140);
    snapshot("03-mode", Screen::Mode, &panel, &receiver, &mut display)?;
    tap(&mut panel, &mut receiver, 350, 40);
    tap(&mut panel, &mut receiver, 550, 140);
    tap(&mut panel, &mut receiver, 350, 40);
    tap(&mut panel, &mut receiver, 200, 40);
    snapshot("04-filter", Screen::Filter, &panel, &receiver, &mut display)?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 180, 140);
    snapshot("05-step", Screen::Step, &panel, &receiver, &mut display)?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 450, 140);
    snapshot("06-audio", Screen::Audio, &panel, &receiver, &mut display)?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 550, 140);
    tap(&mut panel, &mut receiver, 350, 40);
    snapshot(
        "07-settings",
        Screen::Settings,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 350, 40);
    snapshot(
        "08-brightness",
        Screen::Brightness,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 550, 130);
    tap(&mut panel, &mut receiver, 200, 40);
    snapshot(
        "09-deemphasis",
        Screen::Deemphasis,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 30, 140);
    tap(&mut panel, &mut receiver, 550, 40);
    tap(&mut panel, &mut receiver, 450, 140);
    tap(&mut panel, &mut receiver, 200, 130);
    snapshot(
        "10-cw-pitch",
        Screen::CwPitch,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 30, 140);
    tap(&mut panel, &mut receiver, 350, 130);
    tap(&mut panel, &mut receiver, 450, 140);
    tap(&mut panel, &mut receiver, 200, 130);
    snapshot(
        "11-squelch",
        Screen::Squelch,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 30, 140);
    tap(&mut panel, &mut receiver, 550, 130);
    tap(&mut panel, &mut receiver, 450, 140);
    snapshot(
        "12-wfm-audio",
        Screen::Audio,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 200, 130);
    snapshot(
        "13-wfm-squelch",
        Screen::Squelch,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 550, 140);
    tap(&mut panel, &mut receiver, 350, 40);
    for (name, x, y) in [
        ("14-aurora", 200, 40),
        ("15-amber", 350, 40),
        ("16-ocean", 550, 40),
        ("17-ruby", 200, 130),
        ("18-daylight", 350, 130),
    ] {
        tap(&mut panel, &mut receiver, 350, 130);
        tap(&mut panel, &mut receiver, x, y);
        tap(&mut panel, &mut receiver, 50, 140);
        tap(&mut panel, &mut receiver, 50, 140);
        snapshot(name, Screen::Home, &panel, &receiver, &mut display)?;
        tap(&mut panel, &mut receiver, 550, 140);
        tap(&mut panel, &mut receiver, 350, 40);
    }
    panel.screen = Screen::Splash;
    snapshot("19-splash", Screen::Splash, &panel, &receiver, &mut display)?;
    panel.screen = Screen::Time;
    panel.clock = Some(astra918_firmware::lionel_rtc::Time {
        hour: 23,
        minute: 59,
        second: 42,
        valid: true,
    });
    snapshot("20-time", Screen::Time, &panel, &receiver, &mut display)?;
    panel.screen = Screen::More;
    snapshot("21-more", Screen::More, &panel, &receiver, &mut display)?;
    panel.screen = Screen::Decoders;
    snapshot(
        "22-decoders",
        Screen::Decoders,
        &panel,
        &receiver,
        &mut display,
    )?;
    panel.screen = Screen::Decoder;
    panel.decoder = Some(astra918_firmware::lionel_decoder::DecoderKind::Ft8);
    panel.decoder_text.clear();
    let _ = panel.decoder_text.push_str("WAITING FOR UTC SLOT");
    snapshot(
        "23-ft8-placeholder",
        Screen::Decoder,
        &panel,
        &receiver,
        &mut display,
    )?;
    panel.decoder = Some(astra918_firmware::lionel_decoder::DecoderKind::Rds);
    panel.decoder_page_count = astra918_firmware::lionel_rds::PAGE_COUNT;
    panel.decoder_text.clear();
    let _ = panel
        .decoder_text
        .push_str("PI 1234 PTY 10\nPS RADIO FM\nGROUPS 42");
    snapshot("24-rds", Screen::Decoder, &panel, &receiver, &mut display)?;
    panel.orientation = 1;
    panel.meter = 65;
    panel.ready = true;
    panel.battery_mv = Some(3900);
    panel.charging = Some(true);
    let mut portrait = SimulatorDisplay::<Rgb565>::new(Size::new(172, 640));
    for (name, screen) in [
        ("portrait-home", Screen::Home),
        ("portrait-frequency", Screen::Frequency),
        ("portrait-mode", Screen::Mode),
        ("portrait-filter", Screen::Filter),
        ("portrait-gain", Screen::Gain),
        ("portrait-more", Screen::More),
        ("portrait-decoders", Screen::Decoders),
        ("portrait-decoder", Screen::Decoder),
        ("portrait-settings", Screen::Settings),
        ("portrait-rotation", Screen::Rotation),
        ("portrait-time", Screen::Time),
        ("portrait-splash", Screen::Splash),
    ] {
        panel.screen = screen;
        draw(&mut portrait, &panel, &receiver.applied())?;
        portrait
            .to_rgb_output_image(&output)
            .save_png(directory.join(format!("{name}.png")))?;
    }
    panel.screen = Screen::Home;
    for (hz, name) in [(70_000, "min"), (130_000_000, "max")] {
        let mut settings = receiver.applied();
        settings.frequency = hz;
        draw(&mut portrait, &panel, &settings)?;
        portrait
            .to_rgb_output_image(&output)
            .save_png(directory.join(format!("portrait-frequency-{name}.png")))?;
        panel.orientation = 0;
        draw(&mut display, &panel, &settings)?;
        display
            .to_rgb_output_image(&output)
            .save_png(directory.join(format!("landscape-frequency-{name}.png")))?;
        panel.orientation = 1;
    }
    Ok(())
}

fn coordinate(point: Point) -> Result<(u16, u16), std::num::TryFromIntError> {
    Ok((u16::try_from(point.x)?, u16::try_from(point.y)?))
}

fn panel_coordinate(panel: &Panel, point: Point) -> Option<(u16, u16)> {
    let (x, y) = coordinate(point).ok()?;
    if panel.orientation % 2 == 1 {
        astra918_firmware::lionel_portrait::logical(panel.screen, x, y)
    } else {
        Some((x, y))
    }
}
