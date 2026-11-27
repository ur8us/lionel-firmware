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
#[cfg(not(feature = "basic-receiver"))]
fn analysis_screens_keep_the_receiver_and_orientation() {
    use astra918_firmware::lionel_decoder::DecoderKind;
    let mut panel = Panel::default();
    let mut receiver = Receiver::default();
    let original = receiver.applied();
    panel.orientation = 3;
    panel.screen = Screen::More;
    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.screen, Screen::FmAnalysis);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::FmAnalysis));
    assert_eq!(panel.display_orientation(), 3);
    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::Rds));
    assert_eq!(panel.screen, Screen::RdsDetails);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::FmAnalysis);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 200, 140);
    assert_eq!(panel.screen, Screen::RdsDetails);
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::More);
    tap(&mut panel, &mut receiver, 350, 140);
    assert_eq!(panel.screen, Screen::More);
    panel.drm_available = true;
    tap(&mut panel, &mut receiver, 350, 140);
    assert_eq!(panel.screen, Screen::DrmSpectrum);
    assert_eq!(panel.display_orientation(), 2);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmSpectrumE));
    tap(&mut panel, &mut receiver, 350, 20);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmSpectrumB));
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::More);
    assert_eq!(panel.display_orientation(), 3);
    assert_eq!(receiver.applied(), original);
}

#[test]
fn timed_decoder_presets_retune_and_stay_selected_on_exit() {
    use astra918_firmware::{controls::RfInput, lionel::Settings, lionel_decoder::DecoderKind};

    for (kind, page_key, preset_x, hz, input) in [
        (DecoderKind::Ft8, 550, 350, 27_265_000, RfInput::Hf),
        (DecoderKind::Ft4, 550, 350, 27_045_000, RfInput::Hf),
        (DecoderKind::Wspr, 350, 190, 136_000, RfInput::Lf),
        (DecoderKind::Fst4w, 350, 350, 474_200, RfInput::Lf),
    ] {
        let mut panel = Panel::default();
        let mut receiver = Receiver::default();
        let original = Settings {
            mode: Mode::Lsb,
            frequency: 14_200_000,
            volume: 35,
            ..Settings::default()
        };
        assert!(receiver.prepare(original));
        receiver.finish(true);
        panel.screen = Screen::Decoder;
        panel.decoder = Some(kind);
        tap(&mut panel, &mut receiver, 550, 40);
        assert_eq!(panel.screen, Screen::DecoderPresets);
        assert_eq!(panel.active_decoder(), Some(kind));
        tap(&mut panel, &mut receiver, page_key, 130);
        tap(&mut panel, &mut receiver, preset_x, 40);
        assert_eq!(panel.screen, Screen::Decoder);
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
fn portrait_ft8_preset_enables_vhf_and_keeps_auto_routing() {
    use astra918_firmware::{
        controls::RfInput,
        lionel::Settings,
        lionel_decoder::DecoderKind,
        lionel_touch::{Contact, Point, Tracker},
    };
    let mut panel = Panel::default();
    panel.screen = Screen::Decoder;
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
    assert_eq!(panel.screen, Screen::Decoder);
    assert_eq!(preset.tune(settings).controls().input, RfInput::Vhf);
    let auto = Settings {
        rf_input: RfInput::Auto as u8,
        ..settings
    };
    assert_eq!(preset.tune(auto).controls().input, RfInput::Auto);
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
            ((550, 140), (80, 518), Screen::More),
            ((350, 40), (80, 165), Screen::Settings),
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
    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.screen, Screen::DecodersMore);
    assert_eq!(panel.active_decoder(), None);

    tap(&mut panel, &mut receiver, 350, 140);
    assert_eq!(panel.active_decoder(), None);

    panel.drm_available = true;
    tap(&mut panel, &mut receiver, 350, 140);
    assert_eq!(panel.screen, Screen::Drm);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmVhf));
    tap(&mut panel, &mut receiver, 50, 140);
    assert_eq!(panel.screen, Screen::DecodersMore);
    assert_eq!(panel.active_decoder(), None);

    tap(&mut panel, &mut receiver, 550, 40);
    assert_eq!(panel.screen, Screen::Drm);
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
    assert_eq!(panel.screen, Screen::DrmJournaline);
    assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmHf));
    tap(&mut panel, &mut receiver, 50, 140);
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
            tap(&mut panel, &mut receiver, 350, 40);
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
    tap(&mut panel, &mut receiver, 350, 40);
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
    tap(&mut panel, &mut rx, 350, 40);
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
    tap(&mut panel, &mut rx, 200, 40);
    assert_eq!(panel.screen, Screen::Decoders);
    for (x, y, kind) in [
        (200, 40, DecoderKind::Ft8),
        (200, 130, DecoderKind::Rds),
    ] {
        tap(&mut panel, &mut rx, x, y);
        assert_eq!(panel.screen, Screen::Decoder);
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
    tap(&mut p, &mut rx, 200, 40);
    tap(&mut p, &mut rx, 200, 130);
    assert_eq!(p.decoder, Some(DecoderKind::Rds));
    for page in [1, 2, 3, 4, 5, 6, 0] {
        tap(&mut p, &mut rx, 550, 130);
        assert_eq!(p.decoder_page, page);
    }
    tap(&mut p, &mut rx, 50, 140);
    assert_eq!(p.decoder, None);
}

#[test]
#[cfg(not(feature = "basic-receiver"))]
fn ft8_more_uses_reported_page_count() {
    let mut p = Panel::default();
    let mut rx = Receiver::default();
    tap(&mut p, &mut rx, 550, 140);
    tap(&mut p, &mut rx, 200, 40);
    tap(&mut p, &mut rx, 200, 40);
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
    tap(&mut panel, &mut receiver, 550, 130);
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
    assert_eq!(receiver.applied().antenna_label(), "LF");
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
