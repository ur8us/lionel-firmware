//! Offline control, DSP and recording-queue integration.
use astra918_firmware::{
    audio::{AudioQueue, MAX_PACKET_BYTES},
    lionel::{Mode, Receiver},
    lionel_cat::{self, Parser},
    lionel_dsp::ReceiveDsp,
    lionel_ui::{Panel, Screen},
};

#[test]
fn touch_mode_then_cat_retune_and_record_sideband_audio() {
    let mut receiver = Receiver::default();
    let mut panel = Panel::default();
    panel.down(10, 130);
    panel.up(10, 130, receiver.applied());
    assert_eq!(panel.screen, Screen::Mode);
    panel.down(200, 40);
    let candidate = panel.up(200, 40, receiver.applied()).unwrap();
    assert_eq!(candidate.mode, Mode::Lsb);
    assert!(receiver.prepare(candidate));
    receiver.finish(true);

    let mut parser = Parser::default();
    let mut replies = String::new();
    for byte in b"FA00007074000;FA;MD;" {
        if let Some(parsed) = parser.push(*byte) {
            let command = parsed.unwrap();
            if let Some(next) = lionel_cat::candidate(receiver.applied(), command, Mode::Nfm) {
                assert!(receiver.prepare(next));
                receiver.finish(true);
            }
            replies.push_str(&lionel_cat::reply(receiver.applied(), command));
        }
    }
    assert_eq!(replies, "FA00007074000;MD1;");
    let mut dsp = ReceiveDsp::new(&receiver.applied()).unwrap();
    let mut usb = AudioQueue::new();
    let mut playback_energy = 0u64;
    let mut usb_energy = 0u64;
    let mut packet = [0; MAX_PACKET_BYTES];
    let mut produced = 0;
    for millisecond in 0..500 {
        let mut pcm = [0i16; 12];
        let mut count = 0;
        for index in 0..24 {
            let sample = millisecond * 24 + index;
            let phase = -2.0 * std::f64::consts::PI * 1500.0 * sample as f64 / 24_000.0;
            let frame = dsp.process(
                (12000.0 * phase.cos()) as i16,
                (12000.0 * phase.sin()) as i16,
            );
            assert_eq!(frame.speaker, frame.usb);
            if let Some(value) = frame.usb {
                pcm[count] = value;
                count += 1;
                if millisecond >= 100 {
                    playback_energy += i64::from(value).unsigned_abs();
                }
            }
        }
        assert_eq!(count, 12);
        produced += count;
        usb.push(&pcm);
        let bytes = usb.packet(&mut packet);
        if millisecond >= 100 {
            for sample in packet[..bytes].chunks_exact(2) {
                usb_energy += i64::from(i16::from_le_bytes([sample[0], sample[1]])).unsigned_abs();
            }
        }
    }
    assert_eq!(produced, 6000);
    assert!(playback_energy > 1_000_000);
    assert!(usb_energy > 1_000_000);
    assert_eq!(usb.underruns, 0);
    assert_eq!(usb.overruns, 0);
}

#[test]
fn broadcast_fm_speaker_continues_when_usb_recording_starts_and_stops() {
    use astra918_firmware::lionel_clock::SpeakerQueue;
    use std::f64::consts::PI;

    let mut settings = Receiver::default().applied();
    settings.mode = Mode::Wfm;
    let mut decoder = ReceiveDsp::new(&settings).unwrap();
    let mut speaker = SpeakerQueue::new();
    let mut usb = AudioQueue::new();
    let mut packet = [0; MAX_PACKET_BYTES];
    let mut speaker_words = [0_u32; 192];
    let mut primed = false;
    let mut phase = 0.0_f64;
    let mut speaker_energy = [0_u64; 3];
    let mut recording_energy = 0_u64;
    for ms in 0..900 {
        if ms == 300 || ms == 600 {
            usb.clear();
        }
        let recording = (300..600).contains(&ms);
        let mut pcm_speaker = [0_i16; 48];
        let mut pcm_usb = [0_i16; 12];
        let (mut ns, mut nu) = (0, 0);
        for sample in 0..480 {
            let n = ms * 480 + sample;
            let tone = (2.0 * PI * 1_000.0 * n as f64 / 480_000.0).sin();
            phase += 2.0 * PI * 40_000.0 * tone / 480_000.0;
            let output = decoder.process(
                (15_000.0 * phase.cos()) as i16,
                (15_000.0 * phase.sin()) as i16,
            );
            if let Some(value) = output.speaker {
                pcm_speaker[ns] = value;
                ns += 1;
            }
            if let Some(value) = output.usb {
                pcm_usb[nu] = value;
                nu += 1;
            }
        }
        assert_eq!((ns, nu), (48, 12));
        speaker.push(&pcm_speaker);
        if recording {
            usb.push(&pcm_usb);
            let bytes = usb.packet(&mut packet);
            for sample in packet[..bytes].chunks_exact(2) {
                recording_energy +=
                    i64::from(i16::from_le_bytes([sample[0], sample[1]])).unsigned_abs();
            }
        }
        if !primed && speaker.len() >= 960 {
            primed = true;
        }
        if primed && ms % 4 == 3 {
            assert!(speaker.take(&mut speaker_words));
            for word in speaker_words {
                let value = (word >> 16) as u16 as i16;
                speaker_energy[ms / 300] += i64::from(value).unsigned_abs();
            }
        }
    }
    assert!(
        speaker_energy.iter().all(|energy| *energy > 1_000_000),
        "{speaker_energy:?}"
    );
    assert!(recording_energy > 1_000_000);
    assert_eq!((speaker.underruns, speaker.overruns), (0, 0));
    assert_eq!((usb.underruns, usb.overruns), (0, 0));
}

#[test]
fn captured_spi_word_order_feeds_the_same_iq_to_all_demodulators() {
    use astra918_firmware::spi_word_to_iq;
    for mode in [
        Mode::Lsb,
        Mode::Usb,
        Mode::Cw,
        Mode::Am,
        Mode::Nfm,
        Mode::Wfm,
    ] {
        let settings = astra918_firmware::lionel::Settings {
            mode,
            ..Default::default()
        };
        let mut direct = ReceiveDsp::new(&settings).unwrap();
        let mut captured = ReceiveDsp::new(&settings).unwrap();
        let mut random = 0x3276_4189_u32;
        for _ in 0..(mode.profile().iq_rate / 50) {
            random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let i = (random >> 16) as i16;
            random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let q = (random >> 16) as i16;
            let word = (u32::from(i as u16) << 16) | u32::from(q as u16);
            let bytes = spi_word_to_iq(word);
            let decoded_i = i16::from_le_bytes([bytes[0], bytes[1]]);
            let decoded_q = i16::from_le_bytes([bytes[2], bytes[3]]);
            assert_eq!((decoded_i, decoded_q), (i, q));
            assert_eq!(
                direct.process(i, q),
                captured.process(decoded_i, decoded_q),
                "{mode:?}"
            );
        }
    }
}
