//! Tap-level exercise of the same UI state machine used by the device.
use astra918_firmware::lionel::{Mode, Receiver};
use astra918_firmware::lionel_ui::{Panel, Screen};

fn tap(panel: &mut Panel, receiver: &mut Receiver, x: u16, y: u16) {
    panel.down(x, y);
    if let Some(next) = panel.up(x, y, receiver.applied()) {
        assert!(receiver.prepare(next));
        receiver.finish(true);
    }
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
    tap(&mut panel, &mut receiver, 200, 40);
    assert_eq!(receiver.applied().volume, 50);
    tap(&mut panel, &mut receiver, 350, 40);
    assert!(receiver.applied().muted);
    tap(&mut panel, &mut receiver, 50, 140);
    tap(&mut panel, &mut receiver, 50, 20);
    assert_eq!(panel.screen, Screen::Frequency);
    for (x, y) in [(220, 130), (600, 130), (510, 130), (220, 130), (390, 40)] {
        tap(&mut panel, &mut receiver, x, y);
    }
    tap(&mut panel, &mut receiver, 50, 20);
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
    tap(&mut panel, &mut rx, 200, 40);
    assert!(!rx.applied().rf_auto && rx.applied().if_auto);
    assert_eq!(rx.applied().rf_gain, 37);
    tap(&mut panel, &mut rx, 200, 130);
    assert!(!rx.applied().if_auto);
    assert_eq!(rx.applied().if_gain, 30);
    tap(&mut panel, &mut rx, 350, 40);
    assert!(rx.applied().rf_auto && !rx.applied().if_auto);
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
        (350, 40, DecoderKind::Dcf77),
        (550, 40, DecoderKind::Dcf138),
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
