use astra918_firmware::{
    lionel::{Mode, Receiver, Settings},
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
        if path == "--ft8-screens" {
            let directory = args.next().ok_or("--ft8-screens requires an output directory")?;
            return render_ft8_screens(std::path::Path::new(&directory));
        }
        if path == "--drm-screens" {
            let directory = args
                .next()
                .ok_or("--drm-screens requires an output directory")?;
            return render_drm_screens(std::path::Path::new(&directory));
        }
        let panel = Panel::default();
        let receiver = Receiver::default();
        draw(&mut display, &panel, &receiver.applied())?;
        astra918_firmware::lionel_ui::draw_receive_status(
            &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                &mut display,
                receiver.applied().theme,
            ),
            &panel, &receiver.applied(),65,
            true,
            astra918_firmware::lionel_ui::ReceiverStatus::Ready,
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
            astra918_firmware::lionel_ui::draw_receive_status(
                &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                    &mut display,
                    receiver.applied().theme,
                ),
                &panel, &receiver.applied(),65,
                false,
                astra918_firmware::lionel_ui::ReceiverStatus::Ready,
            )?;
        }
        window.update(&display);
        let events: Vec<_> = window.events().collect();
        for event in events {
            match event {
                SimulatorEvent::Quit => return Ok(()),
                SimulatorEvent::MouseButtonDown { point, .. } => {
                    let mode = receiver.applied().mode;
                    if let Some((x, y)) = panel_coordinate(&panel, point, mode) {
                        panel.down_in_mode(x, y, mode);
                    }
                }
                SimulatorEvent::MouseMove { point } => {
                    let (x, y) = panel_coordinate(&panel, point, receiver.applied().mode)
                        .unwrap_or((u16::MAX, u16::MAX));
                    panel.move_to(x, y);
                }
                SimulatorEvent::MouseButtonUp { point, .. } => {
                    let applied: Settings = receiver.applied();
                    let (x, y) = panel_coordinate(&panel, point, applied.mode)
                        .unwrap_or((u16::MAX, u16::MAX));
                    let edit = panel.up(x, y, applied);
                    let preset = panel.take_preset();
                    let candidate = preset.map(|p| p.tune(applied)).or(edit);
                    let accepted = candidate.is_some_and(|value| receiver.prepare(value));
                    if preset.is_some() {
                        panel.preset_completed(accepted);
                    }
                    if accepted {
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
            astra918_firmware::lionel_ui::draw_receive_status(
                &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                    display,
                    receiver.applied().theme,
                ),
                panel, &receiver.applied(),65,
                true,
                astra918_firmware::lionel_ui::ReceiverStatus::Ready,
            )?;
        }
        display
            .to_rgb_output_image(&output)
            .save_png(directory.join(format!("{name}.png")))?;
        Ok(())
    };
    let tap = |panel: &mut Panel, receiver: &mut Receiver, x, y| {
        panel.down_in_mode(x, y, receiver.applied().mode);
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
    tap(&mut panel, &mut receiver, 50, 20);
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
    snapshot("05-step", Screen::Home, &panel, &receiver, &mut display)?;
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
    tap(&mut panel, &mut receiver, 50, 140); // Deemphasis returns to Settings More
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 30, 140);
    tap(&mut panel, &mut receiver, 550, 40);
    tap(&mut panel, &mut receiver, 450, 140);
    tap(&mut panel, &mut receiver, 50,140); // home
    tap(&mut panel, &mut receiver, 550,140); // More
    tap(&mut panel, &mut receiver, 350,40); // Settings
    tap(&mut panel, &mut receiver, 550,130); // More
    tap(&mut panel, &mut receiver, 200,130); // CW pitch
    snapshot(
        "10-cw-pitch",
        Screen::CwPitch,
        &panel,
        &receiver,
        &mut display,
    )?;
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 30, 140);
    tap(&mut panel, &mut receiver, 350, 130);
    tap(&mut panel, &mut receiver, 450, 140);
    tap(&mut panel, &mut receiver, 464,141);
    snapshot(
        "11-squelch",
        Screen::Audio,
        &panel,
        &receiver,
        &mut display,
    )?;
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
    tap(&mut panel, &mut receiver, 464,141);
    snapshot(
        "13-wfm-squelch",
        Screen::Audio,
        &panel,
        &receiver,
        &mut display,
    )?;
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
    panel.screen = Screen::DecoderHistory;
    panel.decoder = Some(astra918_firmware::lionel_decoder::DecoderKind::Ft8);
    panel.decoder_text.clear();
    let _ = panel.decoder_text.push_str("STARTING AUDIO");
    snapshot(
        "23-ft8-placeholder",
        Screen::DecoderHistory,
        &panel,
        &receiver,
        &mut display,
    )?;
    render_ft8_screens(directory)?;
    panel.orientation = 0;
    panel.clear_received_messages();
    panel.screen = Screen::Decoder;
    panel.decoder = Some(astra918_firmware::lionel_decoder::DecoderKind::Rds);
    panel.decoder_page_count = astra918_firmware::lionel_rds::PAGE_COUNT;
    panel.decoder_text.clear();
    let _ = panel
        .decoder_text
        .push_str("PI 1234 PTY 10\nPS RADIO FM\nGROUPS 42");
    snapshot("24-rds", Screen::Decoder, &panel, &receiver, &mut display)?;
    panel.screen=Screen::Home;
    panel.rssi_q4=Some(-85*16);
    let mut ssb=receiver.applied(); ssb.mode=astra918_firmware::lionel::Mode::Usb; ssb.frequency=14_200_000;
    draw(&mut display,&panel,&ssb)?;
    display.to_rgb_output_image(&output).save_png(directory.join("ssb-s7-landscape.png"))?;
    panel.orientation = 1;
    panel.meter = 65;
    panel.ready = true;
    panel.battery_mv = Some(3900);
    panel.charging = Some(true);
    let mut portrait = SimulatorDisplay::<Rgb565>::new(Size::new(172, 640));
    for (name, screen) in [
        ("portrait-home", Screen::Home),
        ("portrait-frequency", Screen::Frequency),
        ("portrait-audio", Screen::Audio),
        ("portrait-squelch", Screen::Squelch),
        ("portrait-mode", Screen::Mode),
        ("portrait-filter", Screen::Filter),
        ("portrait-gain", Screen::Gain),
        ("portrait-more", Screen::More),
        ("portrait-decoders", Screen::Decoders),
        ("portrait-decoder", Screen::Decoder),
        ("portrait-settings", Screen::Settings),
        ("portrait-settings-more",Screen::SettingsMore),
        ("portrait-lf-antenna",Screen::LfAntenna),
        ("portrait-device-info",Screen::DeviceInfo),
        ("portrait-rotation", Screen::Rotation),
        ("portrait-time", Screen::Time),
    ] {
        panel.screen = screen;
        draw(&mut portrait, &panel, &receiver.applied())?;
        portrait
            .to_rgb_output_image(&output)
            .save_png(directory.join(format!("{name}.png")))?;
    }
    for (name,screen) in [("settings-more",Screen::SettingsMore),("gain",Screen::Gain),("lf-antenna",Screen::LfAntenna),("device-info",Screen::DeviceInfo)] {
        panel.screen=screen;panel.device_info.cpu_serial=Some("0123456789ABCDEF");panel.device_info.flash_bytes=Some(16*1024*1024);
        panel.orientation=0;draw(&mut display,&panel,&receiver.applied())?;
        display.to_rgb_output_image(&output).save_png(directory.join(format!("{name}-landscape.png")))?;
        panel.orientation=1;draw(&mut portrait,&panel,&receiver.applied())?;
        portrait.to_rgb_output_image(&output).save_png(directory.join(format!("{name}-portrait.png")))?;
    }
    for (name, digits) in [("valid","525.000"),("invalid","525.000001")] {
        let mut entry=Panel::default();
        tap(&mut entry,&mut receiver,50,20);
        for ch in digits.chars() {
            let index=astra918_firmware::lionel_ui::FREQUENCY_KEYS.iter().position(|s| s.starts_with(ch)).unwrap();
            let (x,y)=astra918_firmware::lionel_ui::frequency_key_point(index);
            tap(&mut entry,&mut receiver,x,y);
        }
        draw(&mut display,&entry,&receiver.applied())?;
        display.to_rgb_output_image(&output).save_png(directory.join(format!("keypad-{name}-landscape.png")))?;
        entry.orientation=1;
        draw(&mut portrait,&entry,&receiver.applied())?;
        portrait.to_rgb_output_image(&output).save_png(directory.join(format!("keypad-{name}-portrait.png")))?;
    }
    let mut squelch_settings=receiver.applied(); squelch_settings.set_squelch_level(37);
    for enabled in [true,false] {
        squelch_settings.set_squelch_enabled(enabled);
        panel.screen=Screen::Squelch; panel.orientation=0;
        draw(&mut display,&panel,&squelch_settings)?;
        display.to_rgb_output_image(&output).save_png(directory.join(format!("squelch-{}-landscape.png",if enabled {"on"} else {"off"})))?;
        panel.orientation=1;draw(&mut portrait,&panel,&squelch_settings)?;
        portrait.to_rgb_output_image(&output).save_png(directory.join(format!("squelch-{}-portrait.png",if enabled {"on"} else {"off"})))?;
    }
    panel.screen=Screen::Home;panel.meter=65;panel.battery_bars=Some(4);
    for (name,mode,hz,step,closed) in [
        ("wfm50",astra918_firmware::lionel::Mode::Wfm,98_300_000,50_000,false),
        ("wfm100",astra918_firmware::lionel::Mode::Wfm,98_300_000,100_000,false),
        ("usb-closed",astra918_firmware::lionel::Mode::Usb,14_074_000,100,true),
    ] {
        let mut settings=receiver.applied();settings.mode=mode;settings.frequency=hz;settings.set_tuning_step(step);
        panel.squelched=closed;panel.rssi_q4=Some(-85*16);
        for theme in 0..5 {
            settings.theme=theme;panel.orientation=0;
            draw(&mut display,&panel,&settings)?;
            astra918_firmware::lionel_ui::draw_receive_status(&mut astra918_firmware::lionel_ui::ThemeTarget::new(&mut display,theme),&panel,&settings,65,false,astra918_firmware::lionel_ui::ReceiverStatus::Ready)?;
            display.to_rgb_output_image(&output).save_png(directory.join(format!("approved-{name}-theme-{theme}-landscape.png")))?;
            panel.orientation=1;draw(&mut portrait,&panel,&settings)?;
            portrait.to_rgb_output_image(&output).save_png(directory.join(format!("approved-{name}-theme-{theme}-portrait.png")))?;
        }
    }
    panel.squelched=false;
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

fn panel_coordinate(panel: &Panel, point: Point, mode: Mode) -> Option<(u16, u16)> {
    let (x, y) = coordinate(point).ok()?;
    if panel.orientation % 2 == 1 {
        astra918_firmware::lionel_portrait::logical_in_mode(panel.screen, x, y, mode)
    } else {
        Some((x, y))
    }
}

fn render_drm_screens(directory: &std::path::Path) -> Result<(), Box<dyn std::error::Error>> {
    use astra918_firmware::lionel_drm::{DigitalStream, Lock, Service, Status};
    std::fs::create_dir_all(directory)?;
    let mut panel = Panel::default();
    panel.drm_available = true;
    panel.device_info.cpu_serial = Some("0123456789ABCDEF");
    panel.device_info.flash_bytes = Some(16 * 1024 * 1024);
    panel.device_info.psram_bytes = Some(8 * 1024 * 1024);
    let settings = Settings {
        frequency: 11_820_000,
        ..Settings::default()
    };
    let mut ktwg = Status {
        lock: Lock::Locked,
        mode: 'B',
        bandwidth_hz: 10_000,
        mer_db: Some(54),
        selected: Some(0),
        audio: true,
        audio_backend: true,
        ..Status::default()
    };
    for (id, name, codec, rate_hz) in [
        (0, "KTWG xhe", "xHE-AAC", 32_000),
        (1, "KTWG", "AAC", 12_000),
    ] {
        let mut service = Service {
            id,
            codec,
            rate_hz,
            channels: 1,
            ..Service::default()
        };
        service.label.push_str(name).unwrap();
        ktwg.services.push(service).unwrap();
    }
    let digital = Status {
        digital: DigitalStream { fac: 18, sdc: 6, msc: 12, modulation: "64-QAM", streams: 3, bitrate: 17_460 },
        audio: false,
        audio_backend: false,
        ..ktwg.clone()
    };
    let mut news = ktwg.clone();
    news.services.clear();
    let mut service = Service {
        id: 0,
        codec: "HE-AAC",
        rate_hz: 24_000,
        channels: 1,
        ..Service::default()
    };
    service.label.push_str("DecDRM Radio").unwrap();
    news.services.push(service).unwrap();
    news.journaline = true;
    news.journaline_title.push_str("DecDRM News").unwrap();
    for (id, label) in [(1, "Headlines"), (2, "Weather"), (3, "Frequencies")] {
        let name = label.parse().unwrap();
        news.journaline_links.push((id, name)).unwrap();
    }
    let mut article = news.clone();
    article.journaline_links.clear();
    article.journaline_title.clear();
    article.journaline_title.push_str("Headlines").unwrap();
    article
        .journaline_text
        .push_str("DecDRM transmits DRM30 from a TOML file. Audio, text, slideshow,")
        .unwrap();
    article.journaline_next = Some(64);
    article.journaline_view = (1, 0);

    let mut stereo = ktwg.clone();
    stereo.services[0].channels = 2;
    stereo.services[0].label.clear();
    stereo.services[0].label.push_str("Stereo test").unwrap();
    for (filename, screen, state, page) in [
        (
            "01-decoder-menu",
            Screen::DecodersMore,
            Status::default(),
            0,
        ),
        ("02-searching", Screen::Drm, Status::default(), 0),
        ("03-locked", Screen::Drm, ktwg.clone(), 0),
        ("03-digital-lock", Screen::Drm, digital, 0),
        ("04-audio-services", Screen::DrmServices, ktwg, 0),
        ("05-journaline-ready", Screen::Drm, news.clone(), 0),
        ("06-journaline-menu", Screen::DrmJournaline, news, 0),
        ("07-journaline-article", Screen::DrmJournaline, article, 1),
        ("08-device-info", Screen::DeviceInfo, Status::default(), 0),
        ("09-stereo", Screen::Drm, stereo, 0),
    ] {
        panel.screen = screen;
        panel.drm = state;
        panel.drm_page = page;
        for (orientation, width, height, suffix) in
            [(0, 640, 172, "landscape"), (1, 172, 640, "portrait")]
        {
            panel.orientation = orientation;
            let mut display = SimulatorDisplay::<Rgb565>::new(Size::new(width, height));
            draw(&mut display, &panel, &settings)?;
            display
                .to_rgb_output_image(&OutputSettingsBuilder::new().scale(1).build())
                .save_png(directory.join(format!("{filename}-{suffix}.png")))?;
        }
    }
    Ok(())
}


fn render_ft8_screens(directory: &std::path::Path) -> Result<(), Box<dyn std::error::Error>> {
    std::fs::create_dir_all(directory)?;
    let mut panel = Panel::default();
    panel.screen = Screen::DecoderHistory;
    panel.decoder = Some(astra918_firmware::lionel_decoder::DecoderKind::Ft8);
    let mut display = SimulatorDisplay::<Rgb565>::new(Size::new(640, 172));
    let output = OutputSettingsBuilder::new().scale(1).build();
    let ft8_settings = Settings { mode: Mode::Usb, frequency: 3_573_000, ..Settings::default() };
    panel.decoder_cycle_percent = 52;
    panel.last_slot = Some(astra918_firmware::lionel_decoder::SlotStats {
        count: 6,
        peak: 6,
        offset_tenths: None,
    });
    panel.add_received_messages(concat!(
        "17:14:15\tCQ K1ABC FN42\t-12 dB\n17:14:15\tG4ABC ON5ABC -11\t-8 dB\n17:14:15\tON5ABC G4ABC R-09\t-14 dB\n",
        "17:14:15\tCQ EA3ABC JN11\t-17 dB\n17:14:15\tCQ DX DL1ABC JO62\t+3 dB\n17:14:15\tDL1ABC K3ABC -06\t-2 dB\n",
        "17:14:15\tK3ABC DL1ABC R-10\t-7 dB\n17:14:15\tCQ F4ABC JN18\t-21 dB\n17:14:15\tCQ S51ABC JN76\t-16 dB\n",
        "17:14:30\tCQ PA3ABC JO22\t-14 dB\n17:14:30\tS51ABC EI2ABC -05\t-2 dB\n17:14:30\tEI2ABC S51ABC RR73\t+1 dB\n",
        "17:14:30\tCQ HB9ABC JN47\t-9 dB\n17:14:30\tCQ VK2ABC QF56\t-20 dB\n17:14:30\tCQ I2ABC JN45\t-16 dB\n"
    ));
    draw(&mut display, &panel, &ft8_settings)?;
    display.to_rgb_output_image(&output).save_png(directory.join("ft8-history-landscape.png"))?;
    panel.orientation = 1;
    let mut history_portrait = SimulatorDisplay::<Rgb565>::new(Size::new(172, 640));
    draw(&mut history_portrait, &panel, &ft8_settings)?;
    history_portrait.to_rgb_output_image(&output).save_png(directory.join("ft8-history-portrait.png"))?;
    Ok(())
}
