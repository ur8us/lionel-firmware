//! Tap-level exercise of the same UI state machine used by the device.
use astra918_firmware::lionel::{Mode, Receiver};
use astra918_firmware::lionel_ui::{Panel, Screen};

fn tap(panel: &mut Panel, receiver: &mut Receiver, x: u16, y: u16) {
    panel.down(x, y);
    if let Some(next) = panel.up(x, y, receiver.applied()) {
        assert!(receiver.prepare(next));
        receiver.finish(true);
    }
    if let Some(preset) = panel.take_preset() {
        assert!(receiver.prepare(preset.tune(receiver.applied())));
        receiver.finish(true);
        panel.preset_completed(true);
    }
}

#[test]
fn drm_saved_badge_draws_in_both_layouts_and_clears_on_new_reception() {
    use astra918_firmware::{lionel_display::Frame, lionel_ui::draw};
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    panel.screen = Screen::DecodersMore;
    panel.drm_available = true;
    tap(&mut panel, &mut receiver, 350, 130);
    assert_eq!(panel.screen, Screen::Drm);
    let mut frame = Frame::new();
    for rotation in 0..4 {
        panel.orientation = rotation;
        frame.set_orientation(rotation);
        panel.drm.offset_hz = None;
        panel.drm_sd_saved = false;
        draw(&mut frame, &panel, &receiver.applied()).unwrap();
        let hidden = frame.pixels().to_vec();
        panel.drm_sd_saved = true;
        draw(&mut frame, &panel, &receiver.applied()).unwrap();
        assert_ne!(frame.pixels().as_slice(), hidden.as_slice());
        let saved = frame.pixels().to_vec();
        panel.drm.offset_hz = Some(-10_123);
        draw(&mut frame, &panel, &receiver.applied()).unwrap();
        let both = frame.pixels().to_vec();
        assert_ne!(both, saved);
        panel.drm_sd_saved = false;
        draw(&mut frame, &panel, &receiver.applied()).unwrap();
        for (i, &byte) in frame.pixels().iter().enumerate() {
            if hidden[i] != saved[i] {
                assert_eq!(both[i], saved[i]);
                assert_eq!(byte, hidden[i]);
            } else {
                assert_eq!(byte, both[i]);
            }
        }
        panel.drm_sd_saved = true;
    }

    tap(&mut panel, &mut receiver, 60, 140);
    assert_eq!(panel.screen, Screen::DecodersMore);
    tap(&mut panel, &mut receiver, 350, 130);
    assert_eq!(panel.screen, Screen::Drm);
    assert!(!panel.drm_sd_saved);
    assert_eq!(panel.drm.offset_hz, None);
}

#[test]
fn drm_station_picker_pages_and_retunes_in_every_rotation() {
    use astra918_firmware::{
        lionel_decoder::DecoderKind,
        lionel_display::Frame,
        lionel_drm_schedule::{Band, ScanBand, ScanHit, ScanState},
        lionel_rtc::Time,
        lionel_touch::{Contact, Point, Tracker},
    };
    for rotation in 0..4 {
        let portrait = rotation % 2 == 1;
        let mut panel = Panel::default();
        let mut receiver = Receiver::default();
        panel.screen = Screen::More;
        panel.orientation = rotation;
        let mut touch = Tracker::default();
        let mut click = |panel: &mut Panel, receiver: &mut Receiver, (x, y): (u16, u16)| {
            let point = match rotation {
                1 => Point { x: 639 - y, y: x },
                2 => Point { x: 639 - x, y: 171 - y },
                3 => Point { x: y, y: 171 - x },
                _ => Point { x, y },
            };
            assert!(touch.update(panel, Contact::Pressed(point), receiver.applied()).is_none());
            assert!(touch.update(panel, Contact::Lifted(point), receiver.applied()).is_none());
        };
        let menu = if portrait { (128, 596) } else { (598, 130) };
        // Portrait keeps Demo on its own row even when DRM is available.
        click(&mut panel, &mut receiver, if portrait { (128, 518) } else { menu });
        assert_eq!(panel.screen, Screen::Demo);
        click(&mut panel, &mut receiver, if portrait { (86, 25) } else { (54, 138) });
        assert_eq!(panel.screen, Screen::More);
        panel.drm_available = true;
        click(&mut panel, &mut receiver, menu);
        assert_eq!(panel.screen, Screen::MoreNext);
        let schedule = if portrait { (86, 95) } else { (200, 40) };
        let hf_scan = if portrait { (86, 175) } else { (350, 40) };
        let mf_scan = if portrait { (86, 255) } else { (550, 40) };
        let back = if portrait { (86, 25) } else { (54, 138) };
        click(&mut panel, &mut receiver, schedule);
        assert_eq!(panel.screen, Screen::DrmStations);
        assert_eq!(panel.active_decoder(), None);
        let mut frame = Frame::new();
        frame.set_orientation(panel.orientation);
        astra918_firmware::lionel_ui::draw(&mut frame, &panel, &receiver.applied()).unwrap();
        let first_page = frame.pixels().to_vec();
        panel.clock = Some(Time { hour: 0, minute: 30, second: 0, valid: true });
        astra918_firmware::lionel_ui::draw(&mut frame, &panel, &receiver.applied()).unwrap();
        assert_ne!(frame.pixels().as_slice(), first_page.as_slice());
        panel.clock = Some(Time { valid: false, ..panel.clock.unwrap() });
        astra918_firmware::lionel_ui::draw(&mut frame, &panel, &receiver.applied()).unwrap();
        assert_eq!(frame.pixels().as_slice(), first_page.as_slice());
        let prev = if portrait { (30, 103) } else { (585, 97) };
        let next = if portrait { (142, 103) } else { (585, 146) };
        click(&mut panel, &mut receiver, prev);
        assert_eq!(panel.drm_station_view(), (Band::Shortwave, 0, false, false));
        for page in 1..Band::Shortwave.pages() {
            click(&mut panel, &mut receiver, next);
            assert_eq!(panel.drm_station_view(), (Band::Shortwave, page, false, false));
        }
        click(&mut panel, &mut receiver, next);
        assert_eq!(panel.drm_station_view().1, Band::Shortwave.pages() - 1);
        astra918_firmware::lionel_ui::draw(&mut frame, &panel, &receiver.applied()).unwrap();
        assert_ne!(frame.pixels().as_slice(), first_page.as_slice());
        for page in (0..Band::Shortwave.pages() - 1).rev() {
            click(&mut panel, &mut receiver, prev);
            assert_eq!(panel.drm_station_view(), (Band::Shortwave, page, false, false));
        }
        astra918_firmware::lionel_ui::draw(&mut frame, &panel, &receiver.applied()).unwrap();
        assert_eq!(frame.pixels().as_slice(), first_page.as_slice());

        click(&mut panel, &mut receiver, if portrait { (86, 103) } else { (550, 50) });
        let first_station = if portrait { (50, 171) } else { (180, 50) };
        click(&mut panel, &mut receiver, first_station);
        let tuned = panel.take_drm_station().unwrap();
        assert_eq!(tuned, Band::Mediumwave.entries().next().unwrap().hz);
        panel.drm_station_completed(false);
        assert_eq!(panel.screen, Screen::DrmStations);
        click(&mut panel, &mut receiver, first_station);
        assert_eq!(panel.take_drm_station(), Some(tuned));
        panel.drm_station_completed(true);
        assert_eq!(panel.screen, Screen::Drm);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmHf));
        click(&mut panel, &mut receiver, if portrait { (86, 613) } else { (54, 138) });
        assert_eq!(panel.screen, Screen::DrmStations);

        click(&mut panel, &mut receiver, back);
        assert_eq!(panel.screen, Screen::MoreNext);
        click(&mut panel, &mut receiver, hf_scan);
        assert_eq!(panel.screen, Screen::DrmScan);
        assert_eq!(panel.drm_scan_band, ScanBand::Hf);
        assert!(panel.take_drm_scan_request());
        panel.drm_scan_hits.push(ScanHit::new(6_110_000, "Radio Romania")).unwrap();
        panel.drm_scan_found = 1;
        panel.drm_scan_state = ScanState::Checking { hz: 11_690_000, position: 2, total: 5 };
        click(&mut panel, &mut receiver, first_station);
        assert!(panel.drm_scan_pick_pending());
        assert_eq!(panel.take_drm_station(), Some(6_110_000));
        // The radio completes the scan restoration before tuning the hit.
        panel.drm_scan_state = ScanState::Complete { found: 1, time_valid: true };
        panel.drm_station_completed(true);
        assert_eq!(panel.screen, Screen::Drm);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmHf));
        click(&mut panel, &mut receiver, if portrait { (86, 613) } else { (54, 138) });
        assert_eq!(panel.screen, Screen::DrmScan);
        assert_eq!(panel.drm_scan_hits.len(), 1);
        click(&mut panel, &mut receiver, back);
        assert_eq!(panel.screen, Screen::MoreNext);
        click(&mut panel, &mut receiver, mf_scan);
        assert_eq!(panel.screen, Screen::DrmScan);
        assert_eq!(panel.drm_scan_band, ScanBand::Mf);
        assert!(panel.take_drm_scan_request());
        assert!(panel.drm_scan_hits.is_empty());
        click(&mut panel, &mut receiver, back);
        assert_eq!(panel.screen, Screen::MoreNext);
        click(&mut panel, &mut receiver, back);
        assert_eq!(panel.screen, Screen::More);
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn rds_and_spectrum_keep_the_receiver_and_orientation() {
    use astra918_firmware::lionel_decoder::DecoderKind;
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    let original = receiver.applied();
    panel.orientation = 3;
    panel.screen = Screen::More;
    tap(&mut panel, &mut receiver, 598, 130);
    assert_eq!(panel.screen, Screen::Demo);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::More);
    panel.drm_available = true;
    tap(&mut panel, &mut receiver, 598, 130);
    assert_eq!(panel.screen, Screen::MoreNext);
    tap(&mut panel, &mut receiver, 200, 130);
    assert_eq!(panel.screen, Screen::MoreNext);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.screen, Screen::RdsDetails);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::More);
    tap(&mut panel, &mut receiver, 200, 140);
    assert_eq!(panel.screen, Screen::Spectrum);
    assert_eq!(panel.display_orientation(), 2);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Spectrum));
    tap(&mut panel, &mut receiver, 65, 30);
    assert!(panel.spectrum_waterfall);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::More);
    assert_eq!(panel.display_orientation(), 3);
    assert_eq!(receiver.applied(), astra918_firmware::lionel::Settings { rf_waterfall: true, ..original });
}

#[test]
fn timed_decoder_presets_retune_and_stay_selected_on_exit() {
    use astra918_firmware::{controls::RfInput, lionel::Settings, lionel_decoder::DecoderKind};

    for (kind, page_key, preset_x, hz, input) in [
        (DecoderKind::Ft8, 550, 350, 27_265_000, RfInput::Vhf),
        (DecoderKind::Ft4, 550, 350, 27_045_000, RfInput::Lf),
        (DecoderKind::Wspr, 350, 190, 136_000, RfInput::Hf),
        (DecoderKind::Fst4w, 550, 350, 474_200, RfInput::Auto),
    ] {
        let mut panel = Panel::default();
        let mut receiver = Receiver::default();
        let original = Settings {
            mode: Mode::Lsb,
            frequency: 14_200_000,
            rf_input: input as u8,
            volume: 35,
            ..Settings::default()
        };
        assert!(receiver.prepare(original));
        receiver.finish(true);
        let screen = if kind.uses_message_history() { Screen::DecoderHistory } else { Screen::Decoder };
        panel.screen = screen;
        panel.decoder = Some(kind);
        tap(&mut panel, &mut receiver, if kind.uses_message_history() { 60 } else { 550 }, 40);
        assert_eq!(panel.screen, Screen::DecoderPresets);
        assert_eq!(panel.active_decoder(), Some(kind));
        tap(&mut panel, &mut receiver, page_key, 130);
        tap(&mut panel, &mut receiver, preset_x, 40);
        assert_eq!(panel.screen, screen);
        let tuned = receiver.applied();
        assert_eq!(tuned.frequency, hz);
        assert_eq!(tuned.mode, Mode::Usb);
        assert_eq!(tuned.controls().input, input);
        assert_eq!(tuned.volume, original.volume);
        assert_eq!(tuned.filter_hz, original.filter_hz);
        tap(&mut panel, &mut receiver, 50, 140);
        assert_eq!(panel.active_decoder(), None);
        if panel.screen == Screen::DecodersMore {
            tap(&mut panel, &mut receiver, 50, 140);
        }
        for expected in [Screen::More, Screen::Home] {
            tap(&mut panel, &mut receiver, 50, 140);
            assert_eq!(panel.screen, expected);
        }
        assert_eq!(receiver.applied(), tuned);
    }
}

#[test]
fn portrait_ft8_preset_keeps_the_selected_input() {
    use astra918_firmware::{
        controls::RfInput,
        lionel::Settings,
        lionel_decoder::DecoderKind,
        lionel_touch::{Contact, Point, Tracker},
    };
    let mut panel = Panel::default();
    panel.screen = Screen::DecoderHistory;
    panel.decoder = Some(DecoderKind::Ft8);
    panel.orientation = 1;
    let mut tracker = Tracker::default();
    let settings = Settings {
        rotation: 1,
        frequency: 69_900_000,
        ..Settings::default()
    };
    let mut touch = |p: &mut Panel, x: u16, y: u16| {
        tracker.update(p, Contact::Pressed(Point { x: 639 - y, y: x }), settings);
        tracker.update(p, Contact::Released, settings);
    };
    touch(&mut panel, 80, 580);
    assert_eq!(panel.screen, Screen::DecoderPresets);
    touch(&mut panel, 80, 330);
    let preset = panel.take_preset().unwrap();
    assert_eq!(preset.hz, 70_154_000);
    panel.preset_completed(false);
    assert_eq!(panel.screen, Screen::DecoderPresets);
    touch(&mut panel, 80, 330);
    assert_eq!(panel.take_preset(), Some(preset));
    panel.preset_completed(true);
    assert_eq!(panel.screen, Screen::DecoderHistory);
    for input in [RfInput::Auto, RfInput::Lf, RfInput::Hf, RfInput::Vhf] {
        let selected = Settings { rf_input: input as u8, ..settings };
        assert_eq!(preset.tune(selected).controls().input, input);
    }
}

#[test]
fn ft8_preset_pages_match_the_buttons_in_every_orientation() {
    use astra918_firmware::{
        lionel::Settings,
        lionel_decoder::DecoderKind,
        lionel_touch::{Contact, Point, Tracker},
    };

    for orientation in 0..4 {
        let mut panel = Panel::default();
        panel.screen = Screen::DecoderHistory;
        panel.orientation = orientation;
        panel.decoder = Some(DecoderKind::Ft8);
        let settings = Settings { frequency: 1_840_000, ..Settings::default() };
        let mut tracker = Tracker::default();
        let mut press = |panel: &mut Panel, wide: (u16, u16), tall: (u16, u16)| {
            let (x, y) = if orientation % 2 == 0 { wide } else { tall };
            let (x, y) = match orientation {
                1 => (639 - y, x),
                2 => (639 - x, 171 - y),
                3 => (y, 171 - x),
                _ => (x, y),
            };
            assert!(tracker.update(panel, Contact::Pressed(Point { x, y }), settings).is_none());
            assert!(tracker.update(panel, Contact::Released, settings).is_none());
        };
        press(&mut panel, (60, 40), (80, 580));
        assert_eq!(panel.screen, Screen::DecoderPresets);
        for (expected, forward) in [(0, false), (1, true), (2, true), (3, true), (3, true), (2, false), (1, false)] {
            if forward {
                press(&mut panel, (550, 130), (80, 495));
            } else {
                press(&mut panel, (380, 130), (80, 417));
            }
            assert_eq!(panel.decoder_preset_page(), expected);
            assert!(panel.take_preset().is_none());
        }
        // The gap between the band rows and page controls must stay inactive.
        press(&mut panel, (469, 130), (80, 376));
        assert_eq!(panel.decoder_preset_page(), 1);
        assert!(panel.take_preset().is_none());
        press(&mut panel, (380, 40), (80, 176));
        assert_eq!(panel.take_preset().unwrap().hz, 14_074_000);
    }
}

#[test]
fn device_info_opens_and_returns_without_editing_settings() {
    use astra918_firmware::lionel::Settings;
    use astra918_firmware::lionel_touch::{Contact, Point, Tracker};

    for rotation in 0..4 {
        let mut panel = Panel::default();
        panel.orientation = rotation;
        let mut tracker = Tracker::default();
        let settings = Settings {
            rotation,
            ..Settings::default()
        };
        for ((lx, ly), (px, py), expected) in [
            ((550, 140), (80, 602), Screen::More),
            ((200, 40), (80, 95), Screen::Settings),
            ((550, 130), (80, 485), Screen::SettingsMore),
            ((550, 40), (80, 245), Screen::DeviceInfo),
            ((550, 40), (80, 245), Screen::DeviceInfo),
            ((50, 140), (80, 25), Screen::SettingsMore),
        ] {
            let (x, y) = match rotation {
                1 => (639 - py, px),
                2 => (639 - lx, 171 - ly),
                3 => (py, 171 - px),
                _ => (lx, ly),
            };
            assert!(
                tracker
                    .update(&mut panel, Contact::Pressed(Point { x, y }), settings)
                    .is_none()
            );
            assert!(
                tracker
                    .update(&mut panel, Contact::Released, settings)
                    .is_none()
            );
            assert_eq!(panel.screen, expected);
        }
    }
}

#[test]
fn drm_navigation_keeps_one_session_and_requires_psram() {
    use astra918_firmware::{
        lionel_decoder::DecoderKind,
        lionel_drm::{Channel, Service},
    };
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    panel.screen = Screen::DecodersMore;
    let capture = |panel: &Panel| panel.active_decoder().and_then(DecoderKind::drm_capture_mode);
    tap(&mut panel, &mut receiver, 350, 140);
    assert_eq!(panel.screen, Screen::DecodersMore);
    assert_eq!(panel.active_decoder(), None);

    tap(&mut panel, &mut receiver, 550, 140);
    assert_eq!(panel.active_decoder(), None);

    panel.drm_available = true;
    tap(&mut panel, &mut receiver, 550, 140);
    assert_eq!(panel.screen, Screen::Drm);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmVhf));
    assert_eq!(capture(&panel), Some(DecoderKind::DrmVhf));
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::DecodersMore);
    assert_eq!(panel.active_decoder(), None);
    assert_eq!(capture(&panel), None);

    tap(&mut panel, &mut receiver, 350, 140);
    assert_eq!(panel.screen, Screen::Drm);
    assert_eq!(capture(&panel), Some(DecoderKind::DrmHf));
    panel.drm.selected = Some(0);
    panel.drm.journaline = true;
    panel
        .drm
        .services
        .push(Service {
            id: 0,
            channels: 2,
            ..Service::default()
        })
        .unwrap();
    panel
        .drm
        .services
        .push(Service {
            id: 1,
            ..Service::default()
        })
        .unwrap();

    tap(&mut panel, &mut receiver, 210, 140);
    assert_eq!(panel.drm_channel, Channel::Mix);
    panel.drm.audio_backend = true;
    tap(&mut panel, &mut receiver, 210, 140);
    assert_eq!(panel.drm_channel, Channel::Left);
    tap(&mut panel, &mut receiver, 360, 140);
    assert_eq!(panel.screen, Screen::Drm);
    panel.drm.services.push(Service {
        id: 2,
        channels: 1,
        ..Service::default()
    }).unwrap();
    tap(&mut panel, &mut receiver, 360, 140);
    assert_eq!(panel.screen, Screen::DrmServices);
    tap(&mut panel, &mut receiver, 360, 65);
    assert_eq!(panel.drm_service, Some(2));
    assert_eq!(panel.drm_channel, Channel::Mix);
    tap(&mut panel, &mut receiver, 550, 140);
    if cfg!(feature = "drm-journaline") {
        assert_eq!(panel.screen, Screen::DrmJournaline);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmHf));
        tap(&mut panel, &mut receiver, 50, 140);
    }
    assert_eq!(panel.screen, Screen::Drm);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmHf));
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.active_decoder(), None);
    assert_eq!(panel.screen, Screen::DecodersMore);
}

#[test]
fn all_mode_and_filter_editors_apply_the_displayed_choices() {
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    for (mode, x, y) in [
        (Mode::Lsb, 200, 40),
        (Mode::Usb, 350, 40),
        (Mode::Cw, 550, 40),
        (Mode::Am, 200, 130),
        (Mode::Nfm, 350, 130),
        (Mode::Wfm, 550, 130),
    ] {
        tap(&mut panel, &mut receiver, 30, 140);
        assert_eq!(panel.screen, Screen::Mode);
        tap(&mut panel, &mut receiver, x, y);
        assert_eq!(receiver.applied().mode, mode);
        assert_eq!(panel.screen, Screen::Home);
        for (index, x) in [200, 350, 550].into_iter().enumerate() {
            tap(&mut panel, &mut receiver, 550, 140);
            tap(&mut panel, &mut receiver, 200, 40);
            tap(&mut panel, &mut receiver, 200, 40);
            assert_eq!(panel.screen, Screen::Filter);
            tap(&mut panel, &mut receiver, x, 40);
            assert_eq!(receiver.applied().filter(), mode.filters()[index]);
            assert_eq!(panel.screen, Screen::Settings);
            tap(&mut panel, &mut receiver, 50, 140);
            tap(&mut panel, &mut receiver, 50, 140);
        }
    }
}

#[test]
fn settings_audio_and_frequency_walkthrough() {
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    tap(&mut panel, &mut receiver, 550, 140);
    assert_eq!(panel.screen, Screen::More);
    tap(&mut panel, &mut receiver, 200, 40);
    assert_eq!(panel.screen, Screen::Settings);
    tap(&mut panel, &mut receiver, 350, 40);
    assert_eq!(panel.screen, Screen::Brightness);
    tap(&mut panel, &mut receiver, 200, 40);
    assert_eq!(receiver.applied().brightness, 35);
    assert_eq!(panel.screen, Screen::Settings);
    tap(&mut panel, &mut receiver, 550, 130);
    tap(&mut panel, &mut receiver, 200, 40);
    assert_eq!(panel.screen, Screen::Deemphasis);
    tap(&mut panel, &mut receiver, 350, 40);
    assert_eq!(receiver.applied().wfm_deemphasis_us, 75);
    tap(&mut panel, &mut receiver, 50,140);
    tap(&mut panel, &mut receiver, 200, 130);
    assert_eq!(panel.screen, Screen::Rotation);
    tap(&mut panel, &mut receiver, 350, 40);
    assert_eq!(receiver.applied().rotation, 1);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::More);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::Home);
    tap(&mut panel, &mut receiver, 450, 140);
    assert_eq!(panel.screen, Screen::Audio);
    tap(&mut panel, &mut receiver, 168, 76);
    assert_eq!(receiver.applied().volume, 0);
    tap(&mut panel, &mut receiver, 608, 76);
    assert_eq!(receiver.applied().volume, 100);
    assert!(!receiver.applied().muted);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 20);
    assert_eq!(panel.screen, Screen::Frequency);
    for ch in "7.074".chars() {
        let i=astra918_firmware::lionel_ui::FREQUENCY_KEYS.iter().position(|s|s.starts_with(ch)).unwrap();
        let (x,y)=astra918_firmware::lionel_ui::frequency_key_point(i);
        tap(&mut panel,&mut receiver,x,y);
    }
    tap(&mut panel,&mut receiver,50,100);
    assert_eq!(receiver.applied().frequency, 7_074_000);
    assert_eq!(panel.screen, Screen::Home);
}

#[test]
fn gain_and_input_controls_apply_independently() {
    let mut panel = Panel::default();
    let mut rx = Receiver::default();
    assert_eq!(rx.applied().rf_input, 2);
    tap(&mut panel, &mut rx, 300, 140);
    assert_eq!(panel.screen, Screen::Gain);
    tap(&mut panel, &mut rx, 304, 57);
    assert!(!rx.applied().gain().rf_auto && rx.applied().gain().if_auto);
    assert_eq!(rx.applied().gain().rf,0);
    tap(&mut panel, &mut rx, 624, 143);
    assert!(!rx.applied().gain().if_auto);
    assert_eq!(rx.applied().gain().if_code,31);
    tap(&mut panel, &mut rx, 200, 40);
    assert!(rx.applied().gain().rf_auto && !rx.applied().gain().if_auto);
    tap(&mut panel, &mut rx, 50, 140);
    tap(&mut panel, &mut rx, 550, 140);
    tap(&mut panel, &mut rx, 200, 40);
    tap(&mut panel, &mut rx, 550, 130);
    tap(&mut panel, &mut rx, 350, 40);
    assert_eq!(panel.screen, Screen::RfInput);
    tap(&mut panel, &mut rx, 550, 40);
    assert_eq!(rx.applied().rf_input, 3);
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn decoder_navigation_opens_each_window_and_returns_to_menu() {
    use astra918_firmware::lionel_decoder::DecoderKind;
    let mut panel = Panel::default();
    let mut rx = Receiver::default();
    tap(&mut panel, &mut rx, 550, 140);
    assert_eq!(panel.screen, Screen::More);
    tap(&mut panel, &mut rx, 350, 40);
    assert_eq!(panel.screen, Screen::Decoders);
    for (x, y, kind) in [
        (200, 40, DecoderKind::Ft8),
        (200, 130, DecoderKind::Rds),
    ] {
        tap(&mut panel, &mut rx, x, y);
        assert_eq!(panel.screen, if kind.uses_message_history() { Screen::DecoderHistory } else { Screen::RdsDetails });
        assert_eq!(panel.decoder, Some(kind));
        tap(&mut panel, &mut rx, 50, 140);
        assert_eq!(panel.screen, Screen::Decoders);
        assert_eq!(panel.decoder, None);
    }
    tap(&mut panel, &mut rx, 50, 140);
    assert_eq!(panel.screen, Screen::More);
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn dcf_choice_reopens_after_loading_settings() {
    use astra918_firmware::{
        lionel::{Edit, Settings},
        lionel_decoder::{DecoderKind, restore_station_settings, station_receiver_settings},
        lionel_persistence::{decode, record},
        persistence::commit_page,
    };

    let mut panel = Panel::default();
    panel.screen = Screen::Decoders;
    let mut receiver = Receiver::default();
    let original = Settings { mode: Mode::Usb, frequency: 14_130_000, ..receiver.applied() };
    assert!(receiver.prepare(original));
    receiver.finish(true);
    tap(&mut panel, &mut receiver, 350, 40);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Dcf77));
    tap(&mut panel, &mut receiver, 250, 35);
    tap(&mut panel, &mut receiver, 350, 40);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Dcf39));

    let tuned = station_receiver_settings(original, DecoderKind::Dcf39).unwrap();
    let active = Edit { base: original, next: receiver.applied(), relative_frequency: false }.rebase(tuned);
    assert_eq!(active.frequency, 137_830);
    let page = record(restore_station_settings(active, original), 1);
    let (saved, _) = decode(&page, &commit_page(&page)).unwrap();
    assert_eq!(saved, Settings { dcf_station: DecoderKind::Dcf39, ..original });

    let mut rebooted = Receiver::default();
    assert!(rebooted.prepare(saved));
    rebooted.finish(true);
    let mut panel = Panel::default();
    panel.screen = Screen::Decoders;
    tap(&mut panel, &mut rebooted, 350, 40);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Dcf39));
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn wide_drm_menu_uses_a_centered_rf_channel_and_returns_to_decoder_menu() {
    use astra918_firmware::{
        lionel::{Settings, Mode},
        lionel_decoder::DecoderKind,
        lionel_drm::wide_hf_settings,
        lionel_touch::{Contact, Point, Tracker},
    };
    for rotation in 0..4 {
        let settings = Settings { frequency: 1_368_000, rotation, rf_input: 1, ..Settings::default() };
        let capture = wide_hf_settings(settings).unwrap();
        assert_eq!(capture.frequency, 1_373_000);
        assert_eq!(capture.rf_input, settings.rf_input);
        assert_eq!(capture.mode, Mode::Nfm);
        assert_eq!(capture.radio_config().unwrap().rate, 48_000);
        assert_eq!(capture.radio_config().unwrap().bandwidth, 20_000);
        let mut panel = Panel::default();
        panel.screen = Screen::DecodersMore;
        panel.orientation = rotation;
        panel.drm_available = true;
        let mut tracker = Tracker::default();
        let mut touch = |p: &mut Panel, wide: (u16, u16), tall: (u16, u16)| {
            let point = match rotation {
                0 => Point { x: wide.0, y: wide.1 },
                1 => Point { x: 639 - tall.1, y: tall.0 },
                2 => Point { x: 639 - wide.0, y: 171 - wide.1 },
                _ => Point { x: tall.1, y: 171 - tall.0 },
            };
            tracker.update(p, Contact::Pressed(point), settings);
            assert!(tracker.update(p, Contact::Released, settings).is_none());
        };
        for (kind, wide, tall) in [
            (DecoderKind::DrmA, (210, 130), (86, 335)),
            (DecoderKind::DrmHf, (381, 130), (86, 415)),
            (DecoderKind::DrmVhf, (552, 130), (86, 495)),
        ] {
            touch(&mut panel, wide, tall);
            assert_eq!(panel.screen, Screen::Drm);
            assert_eq!(panel.active_decoder(), Some(kind));
            touch(&mut panel, (60, 140), (86, 615));
            assert_eq!(panel.screen, Screen::DecodersMore);
            assert!(panel.active_decoder().is_none());
        }
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn dsc_channel_picker_tunes_and_saves_in_both_layouts() {
    use astra918_firmware::{
        lionel::Settings,
        lionel_decoder::{DSC_CHANNELS, DecoderKind, restore_station_settings, station_receiver_settings},
        lionel_persistence::{decode, record},
        lionel_touch::{Contact, Point, Tracker},
        persistence::commit_page,
    };

    for rotation in 0..4 {
        let mut settings = Settings { rotation, rf_input: 3, ..Default::default() };
        let original = settings;
        let mut panel = Panel::default();
        panel.orientation = rotation;
        panel.screen = Screen::DecodersExtra;
        let mut tracker = Tracker::default();
        let mut press = |panel: &mut Panel, settings, wide: (u16, u16), tall: (u16, u16)| {
            let point = match rotation {
                0 => Point { x: wide.0, y: wide.1 },
                1 => Point { x: 639 - tall.1, y: tall.0 },
                2 => Point { x: 639 - wide.0, y: 171 - wide.1 },
                _ => Point { x: tall.1, y: 171 - tall.0 },
            };
            tracker.update(panel, Contact::Pressed(point), settings);
            tracker.update(panel, Contact::Released, settings)
        };
        press(&mut panel, settings, (60, 40), (85, 585));
        assert_eq!(panel.active_decoder(), Some(DecoderKind::Dsc8414));
        for (i, kind) in DSC_CHANNELS.into_iter().enumerate() {
            press(&mut panel, settings, (250, 35), (86, 35));
            assert_eq!(panel.screen, Screen::DecoderStations);
            let x = [200, 350, 550][i % 3];
            let y = [40, 130][i / 3];
            if let Some(next) = press(&mut panel, settings, (x, y), (86, 95 + i as u16 * 80)) {
                settings = next;
            }
            assert_eq!(panel.active_decoder(), Some(kind));
            let tuned = station_receiver_settings(settings, kind).unwrap();
            let channel_hz = [2_187_500, 4_207_500, 6_312_000, 8_414_500, 12_577_000, 16_804_500][i];
            assert_eq!(tuned.frequency, channel_hz - 1700);
            assert_eq!(tuned.mode, Mode::Usb);
            assert_eq!(tuned.rf_input, original.rf_input);
            let page = record(restore_station_settings(tuned, original), 1);
            (settings, _) = decode(&page, &commit_page(&page)).unwrap();
            assert_eq!(settings, Settings { dsc_channel: kind, ..original });
        }
        press(&mut panel, settings, (60, 140), (85, 615));
        assert_eq!(panel.screen, Screen::DecodersExtra);
        assert!(panel.active_decoder().is_none());
        press(&mut panel, settings, (60, 40), (85, 585));
        assert_eq!(panel.active_decoder(), Some(DecoderKind::Dsc16804));
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn station_decoders_select_every_frequency_with_off_button_releases() {
    use astra918_firmware::lionel_decoder::{DCF_STATIONS, PINNEBERG_STATIONS};
    use astra918_firmware::lionel_touch::{Contact, Point, Tracker};

    for orientation in 0..4 {
        for (menu, stations) in [(1, DCF_STATIONS), (2, PINNEBERG_STATIONS)] {
            let mut panel = Panel::default();
            let mut rx = Receiver::default();
            let mut tracker = Tracker::default();
            panel.orientation = orientation;
            panel.screen = Screen::Decoders;
            let mut touch = |panel: &mut Panel, wide: (u16, u16), tall: (u16, u16)| {
                let start = match orientation {
                    0 => Point { x: wide.0, y: wide.1 },
                    1 => Point { x: 639 - tall.1, y: tall.0 },
                    2 => Point { x: 639 - wide.0, y: 171 - wide.1 },
                    _ => Point { x: tall.1, y: 171 - tall.0 },
                };
                let end = Point { x: 639, y: 171 };
                let settings = rx.applied();
                assert!(tracker.update(panel, Contact::Pressed(start), settings).is_none());
                assert!(tracker.update(panel, Contact::Single(end), settings).is_none());
                if let Some(next) = tracker.update(panel, Contact::Lifted(end), settings) {
                    assert!(rx.prepare(next));
                    rx.finish(true);
                }
                rx.applied().volume
            };
            touch(&mut panel, ([200, 350, 550][menu], 40), (85, 100 + menu as u16 * 80));
            assert_eq!(panel.active_decoder(), Some(stations[0]));
            for (index, kind) in stations.iter().enumerate() {
                touch(&mut panel, (250, 35), (85, 35));
                assert_eq!(panel.screen, Screen::DecoderStations);
                assert!(panel.active_decoder().is_some());
                touch(
                    &mut panel,
                    ([200, 350, 550][index % 3], 40 + (index / 3) as u16 * 90),
                    (85, 95 + index as u16 * 80),
                );
                assert_eq!(panel.screen, Screen::StationDecoder);
                assert_eq!(panel.active_decoder(), Some(*kind));
            }
            let raised = touch(&mut panel, (95, 38), (128, 544));
            assert!(touch(&mut panel, (33, 38), (44, 544)) < raised);
            let back = ((64, 139), (86, 615));
            touch(&mut panel, (250, 35), (85, 35));
            touch(&mut panel, back.0, (86, 29));
            assert_eq!(panel.screen, Screen::StationDecoder);
            assert_eq!(panel.active_decoder(), stations.last().copied());
            touch(&mut panel, back.0, back.1);
            assert_eq!(panel.screen, Screen::Decoders);
            assert_eq!(panel.active_decoder(), None);
        }
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn rds_more_cycles_all_pages_and_back_stops_selection() {
    use astra918_firmware::lionel_decoder::DecoderKind;
    let mut p = Panel::default();
    let mut rx = Receiver::default();
    tap(&mut p, &mut rx, 550, 140);
    tap(&mut p, &mut rx, 350, 40);
    tap(&mut p, &mut rx, 200, 130);
    assert_eq!(p.decoder, Some(DecoderKind::Rds));
    for page in [1, 2, 3, 4, 5, 0] {
        tap(&mut p, &mut rx, 550, 130);
        assert_eq!(p.decoder_page, page);
    }
    tap(&mut p, &mut rx, 50, 140);
    assert_eq!(p.decoder, None);
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn fst4w_more_uses_reported_page_count() {
    let mut p = Panel::default();
    let mut rx = Receiver::default();
    tap(&mut p, &mut rx, 550, 140);
    tap(&mut p, &mut rx, 350, 40);
    tap(&mut p, &mut rx, 550, 130);
    tap(&mut p, &mut rx, 550, 40);
    p.decoder_page_count = 3;
    for page in [1, 2, 0] {
        tap(&mut p, &mut rx, 550, 130);
        assert_eq!(p.decoder_page, page);
    }
}

#[test]
fn sitor_preset_uses_nominal_label_and_usb_audio_offset() {
    use astra918_firmware::{lionel_decoder::DecoderKind, lionel_presets};
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    panel.screen = Screen::DecodersMore;
    tap(&mut panel, &mut receiver, 60, 40);
    assert_eq!(panel.screen, Screen::DecodersExtra);
    tap(&mut panel, &mut receiver, 200, 40);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Sitor));
    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.screen, Screen::DecoderPresets);
    assert_eq!(
        lionel_presets::for_decoder(DecoderKind::Sitor)[1].hz,
        518_000
    );
    tap(&mut panel, &mut receiver, 350, 40);
    assert_eq!(receiver.applied().frequency, 516_500);
    assert_eq!(receiver.applied().mode, Mode::Usb);
    assert_eq!(receiver.applied().antenna_label(), "HF");
    tap(&mut panel, &mut receiver, 50, 130);
    assert_eq!(panel.screen, Screen::DecodersExtra);
    assert_eq!(receiver.applied().frequency, 516_500);
}

#[test]
fn synchronous_detector_is_saved_and_keeps_the_regular_am_mode() {
    use astra918_firmware::{
        lionel::{AmDetector, Settings},
        lionel_persistence, persistence,
    };
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    assert!(receiver.prepare(Settings {
        mode: Mode::Am,
        ..Settings::default()
    }));
    receiver.finish(true);
    tap(&mut panel, &mut receiver, 60, 140);
    for detector in [AmDetector::Sync, AmDetector::SyncLsb, AmDetector::SyncUsb, AmDetector::Envelope] {
        assert_eq!(panel.screen, Screen::Mode);
        tap(&mut panel, &mut receiver, 200, 130);
        assert_eq!(receiver.applied().am_detector, detector);
        assert_eq!(receiver.applied().mode, Mode::Am);
    }
    assert_eq!(panel.screen, Screen::Mode);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::Home);
    tap(&mut panel, &mut receiver, 60, 140);
    tap(&mut panel, &mut receiver, 200, 130);
    assert_eq!(receiver.applied().am_detector, AmDetector::Sync);
    let record = lionel_persistence::record(receiver.applied(), 1);
    assert_eq!(
        lionel_persistence::decode(&record, &persistence::commit_page(&record)),
        Some((receiver.applied(), 1))
    );
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn dmr_slots_switch_in_both_orientations_and_preserve_the_dial() {
    use astra918_firmware::{
        lionel::Settings,
        lionel_decoder::{DecoderKind, restore_station_settings, station_receiver_settings},
        lionel_portrait::logical,
    };

    for portrait in [false, true] {
        let mut panel = Panel::default();
        let mut receiver = Receiver::default();
        let original = Settings {
            mode: Mode::Usb,
            frequency: 438_475_000,
            ..Settings::default()
        };
        assert!(receiver.prepare(original));
        receiver.finish(true);
        panel.screen = Screen::Decoders;
        panel.orientation = u8::from(portrait);
        let point = |screen, horizontal, vertical: (u16, u16)| {
            if portrait {
                logical(screen, vertical.0, vertical.1).unwrap()
            } else {
                horizontal
            }
        };

        let (x, y) = point(Screen::Decoders, (350, 130), (85, 410));
        tap(&mut panel, &mut receiver, x, y);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::Dmr));
        assert_eq!(panel.screen, Screen::Decoder);
        assert_eq!((panel.decoder_page, panel.decoder_page_count), (0, 2));
        let decoded = station_receiver_settings(original, DecoderKind::Dmr).unwrap();
        assert_eq!(decoded.frequency, original.frequency);
        assert_eq!(decoded.rf_input, original.rf_input);
        assert_eq!(decoded.mode, Mode::Nfm);
        assert!(receiver.prepare(decoded));
        receiver.finish(true);

        let (x, y) = point(Screen::Decoder, (550, 130), (85, 490));
        tap(&mut panel, &mut receiver, x, y);
        assert_eq!(panel.decoder_page, 1);
        tap(&mut panel, &mut receiver, x, y);
        assert_eq!(panel.decoder_page, 0);
        assert_eq!(receiver.applied(), decoded);

        let (x, y) = point(Screen::Decoder, (50, 140), (45, 27));
        tap(&mut panel, &mut receiver, x, y);
        assert_eq!(panel.screen, Screen::Decoders);
        assert_eq!(panel.active_decoder(), None);
        assert_eq!(restore_station_settings(decoded, original), original);
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn rds_af_buttons_cover_the_full_list_in_all_orientations() {
    use astra918_firmware::{
        lionel::{Mode, Settings},
        lionel_rds::{AF_CAPACITY, AF_PAGE, Data, PAGE_COUNT},
        lionel_touch::{Contact, Point, Tracker},
    };

    let mut rds = Data::default();
    rds.group([0x9201, 0, u16::from_be_bytes([249, 1]), 0]);
    for code in (2..=AF_CAPACITY).step_by(2) {
        rds.group([0x9201, 0, u16::from_be_bytes([code, code + 1]), 0]);
    }
    let settings = Settings { mode: Mode::Wfm, frequency: 98_300_000, ..Settings::default() };
    for orientation in 0..4 {
        let mut panel = Panel::default();
        panel.screen = Screen::RdsDetails;
        panel.orientation = orientation;
        panel.decoder_page = AF_PAGE;
        panel.decoder_page_count = PAGE_COUNT;
        panel.rds_data = Some(rds);
        let mut tracker = Tracker::default();
        for slot in 0..u16::from(AF_CAPACITY) {
            let (wide_x, wide_y) = (166 + slot % 5 * 66, 62 + slot / 5 * 24);
            let (tall_x, tall_y) = (30 + slot % 3 * 55, 170 + slot / 3 * 38);
            let point = match orientation {
                0 => Point { x: wide_x, y: wide_y },
                1 => Point { x: 639 - tall_y, y: tall_x },
                2 => Point { x: 639 - wide_x, y: 171 - wide_y },
                _ => Point { x: tall_y, y: 171 - tall_x },
            };
            assert!(tracker.update(&mut panel, Contact::Pressed(point), settings).is_none());
            assert!(panel.pressed_bounds().is_some());
            assert!(tracker.update(&mut panel, Contact::Lifted(point), settings).is_none());
            assert_eq!(panel.take_rds_af(), Some(87_600_000 + u32::from(slot) * 100_000));
            panel.rds_af_completed(true);
            assert_eq!(panel.decoder_page, AF_PAGE);
        }
    }
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn rds_af_tap_keeps_its_frequency_when_the_station_snapshot_changes() {
    use astra918_firmware::{
        lionel::{Mode, Settings},
        lionel_rds::{AF_PAGE, Data},
        lionel_touch::{Contact, Point, Tracker},
    };
    let settings = Settings { mode: Mode::Wfm, frequency: 88_400_000, ..Settings::default() };
    let mut panel = Panel::default();
    panel.screen = Screen::RdsDetails;
    panel.decoder_page = AF_PAGE;
    let mut station = Data::default();
    station.group([0x9357, 0, u16::from_be_bytes([229, 129]), 0]);
    panel.rds_data = Some(station);
    let mut tracker = Tracker::default();
    tracker.update(&mut panel, Contact::Pressed(Point { x: 166, y: 62 }), settings);
    panel.rds_data = None;
    tracker.update(&mut panel, Contact::Expired, settings);
    assert_eq!(panel.take_rds_af(), Some(100_400_000));
}

#[test]
fn autoset_toggles_and_persists_in_every_orientation() {
    use astra918_firmware::{
        lionel::{Edit, Settings},
        lionel_persistence::{decode, record},
        lionel_touch::{Contact, Point, Tracker},
        persistence::commit_page,
    };
    let settings = Settings::default();
    assert!(settings.clock_autoset);
    for (orientation, autoset, back) in [
        (0, (60, 42), (60, 130)), (1, (93, 86), (34, 86)),
        (2, (579, 129), (579, 41)), (3, (546, 85), (605, 85)),
    ] {
        let mut panel = Panel::default();
        panel.screen = Screen::Time;
        panel.orientation = orientation;
        let mut tracker = Tracker::default();
        let click = |tracker: &mut Tracker, panel: &mut Panel, (x, y), state| {
            let at = Point { x, y };
            assert!(tracker.update(panel, Contact::Pressed(at), state).is_none());
            tracker.update(panel, Contact::Lifted(at), state)
        };
        let disabled = click(&mut tracker, &mut panel, autoset, settings).unwrap();
        assert!(!disabled.clock_autoset);
        assert!(panel.take_time_action().is_none());
        let rebased = Edit { base: settings, next: disabled, relative_frequency: false }.rebase(settings);
        let page = record(rebased, 3);
        assert_eq!(decode(&page, &commit_page(&page)), Some((disabled, 3)));
        assert!(click(&mut tracker, &mut panel, autoset, disabled).unwrap().clock_autoset);
        assert!(click(&mut tracker, &mut panel, back, disabled).is_none());
        assert_eq!(panel.screen, Screen::Settings);
    }
}

#[test]
fn mt63_settings_persist_and_band_picker_keeps_the_antenna() {
    use astra918_firmware::{lionel_decoder::DecoderKind, lionel_persistence, persistence};
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    let mut initial = receiver.applied();
    initial.rf_input = 3;
    assert!(receiver.prepare(initial));
    receiver.finish(true);
    panel.screen = Screen::DecodersExtra;
    tap(&mut panel, &mut receiver, 550, 130);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Mt63));
    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.screen, Screen::Mt63Settings);
    assert_eq!(receiver.applied().mt63_width, 1000);
    for (x, hz) in [(200, 500), (350, 1000), (550, 2000)] {
        tap(&mut panel, &mut receiver, x, 40);
        assert_eq!(receiver.applied().mt63_width, hz);
    }
    tap(&mut panel, &mut receiver, 200, 130);
    assert!(receiver.applied().mt63_short);
    let record = lionel_persistence::record(receiver.applied(), 8);
    assert_eq!(lionel_persistence::decode(&record, &persistence::commit_page(&record)),
        Some((receiver.applied(), 8)));
    tap(&mut panel, &mut receiver, 350, 130);
    assert_eq!(panel.screen, Screen::DecoderPresets);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Mt63));
    tap(&mut panel, &mut receiver, 50, 130);
    assert_eq!(panel.screen, Screen::Mt63Settings);
    tap(&mut panel, &mut receiver, 350, 130);
    tap(&mut panel, &mut receiver, 200, 40);
    assert_eq!(panel.screen, Screen::Decoder);
    assert_eq!(receiver.applied().mode, Mode::Usb);
    assert_eq!(receiver.applied().rf_input, 3);
    let dial = receiver.applied().frequency;
    tap(&mut panel, &mut receiver, 50, 130);
    assert_eq!(panel.screen, Screen::DecodersExtra);
    assert_eq!(receiver.applied().frequency, dial);
}

#[test]
fn timed_decoder_headers_show_the_slot_count_in_both_orientations() {
    use astra918_firmware::{lionel_decoder::DecoderKind, lionel_display::Frame, lionel_ui::draw};
    let mut panel = Panel::default();
    let mut frame = Frame::new();
    for kind in [DecoderKind::Ft8, DecoderKind::Ft4, DecoderKind::Ft2, DecoderKind::Wspr, DecoderKind::Fst4w, DecoderKind::Js8] {
        panel.decoder = Some(kind);
        panel.screen = if kind.uses_message_history() { Screen::DecoderHistory } else { Screen::Decoder };
        for orientation in [0, 1] {
            panel.orientation = orientation;
            frame.set_orientation(orientation);
            panel.clear_received_messages();
            panel.last_slot = None;
            draw(&mut frame, &panel, &Receiver::default().applied()).unwrap();
            let pending = frame.pixels().to_vec();
            panel.last_slot = Some(Default::default());
            draw(&mut frame, &panel, &Receiver::default().applied()).unwrap();
            assert_ne!(frame.pixels().as_slice(), pending.as_slice(), "first empty search, {kind:?}, orientation {orientation}");
            if kind == DecoderKind::Ft8 {
                panel.last_slot = Some(astra918_firmware::lionel_decoder::SlotStats { count: 45, peak: 48, offset_tenths: Some(32) });
                draw(&mut frame, &panel, &Receiver::default().applied()).unwrap();
                assert_eq!(frame.pixels().as_slice(), pending.as_slice(), "empty FT8 list, orientation {orientation}");
                panel.add_received_messages("22:01:00\tCQ K1ABC FN42\t-14 dB");
            }
            panel.last_slot = Some(Default::default());
            draw(&mut frame, &panel, &Receiver::default().applied()).unwrap();
            let zero = frame.pixels().to_vec();
            panel.last_slot = Some(astra918_firmware::lionel_decoder::SlotStats { count: 45, peak: 48, offset_tenths: Some(32) });
            draw(&mut frame, &panel, &Receiver::default().applied()).unwrap();
            assert_ne!(frame.pixels().as_slice(), zero.as_slice(), "{kind:?} orientation {orientation}");
        }
    }
}

#[test]
fn digital_voice_decoder_menu_selects_modes_and_preserves_tuning() {
    use astra918_firmware::lionel_decoder::{station_receiver_settings, restore_station_settings, DecoderKind};
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    panel.screen = Screen::DecodersExtra;
    tap(&mut panel, &mut receiver, 200, 125);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Dpmr));
    let original = receiver.applied();
    let fm = station_receiver_settings(original, DecoderKind::Dpmr).unwrap();
    assert_eq!((fm.mode, fm.rf_input, fm.frequency), (Mode::Nfm, original.rf_input, original.frequency));
    assert_eq!(restore_station_settings(fm, original), original);
    tap(&mut panel, &mut receiver, 50, 130);
    assert_eq!(panel.screen, Screen::DecodersExtra);
    tap(&mut panel, &mut receiver, 550, 40);
    if cfg!(feature = "freedv") {
        assert_eq!(panel.active_decoder(), Some(DecoderKind::FreeDv700d));
        for kind in [DecoderKind::FreeDv1600, DecoderKind::FreeDv700d] {
            tap(&mut panel, &mut receiver, 550, 40);
            assert_eq!(panel.active_decoder(), Some(kind));
        }
        let ssb = station_receiver_settings(fm, DecoderKind::FreeDv700d).unwrap();
        assert_eq!((ssb.mode, ssb.rf_input, ssb.frequency), (Mode::Usb, fm.rf_input, fm.frequency));
        assert!(station_receiver_settings(astra918_firmware::lionel::Settings { mode: Mode::Lsb, ..fm },
            DecoderKind::FreeDv1600).is_none());
        tap(&mut panel, &mut receiver, 50, 130);
    }
    assert_eq!(panel.screen, Screen::DecodersExtra);
}
