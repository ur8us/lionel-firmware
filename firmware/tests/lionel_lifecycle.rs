//! Host lifecycle scenario using production settings, UI, CAT, DSP and queues.
//! The control-bus fault and hardware application are deliberately simulated.
use astra918_firmware::{
    audio::{AudioQueue, MAX_PACKET_BYTES},
    lionel::{Mode, Receiver, Settings, requires_rf_restart},
    lionel_cat::{self, Parser},
    lionel_clock::SpeakerQueue,
    lionel_dsp::ReceiveDsp,
    lionel_ui::{Panel, Screen},
};
use std::f64::consts::PI;

struct Scenario {
    receiver: Receiver,
    panel: Panel,
    parser: Parser,
    dsp: ReceiveDsp,
    speaker: SpeakerQueue,
    usb: AudioQueue,
    connected: bool,
    primed: bool,
    milliseconds: usize,
    phase: f64,
    restarts: usize,
    fail_next: bool,
}
impl Scenario {
    fn new() -> Self {
        let receiver = Receiver::default();
        Self {
            dsp: ReceiveDsp::new(&receiver.applied()).unwrap(),
            receiver,
            panel: Panel::default(),
            parser: Parser::default(),
            speaker: SpeakerQueue::new(),
            usb: AudioQueue::new(),
            connected: false,
            primed: false,
            milliseconds: 0,
            phase: 0.0,
            restarts: 0,
            fail_next: false,
        }
    }
    fn apply(&mut self, next: Settings) -> bool {
        let current = self.receiver.applied();
        if !self.receiver.prepare(next) {
            return false;
        }
        let restart = requires_rf_restart(current, next, true);
        let accepted = !std::mem::take(&mut self.fail_next);
        if restart {
            self.restarts += 1;
            self.speaker.clear();
            self.usb.clear();
            self.primed = false;
            self.milliseconds = 0;
            // A failed simulated apply restores the previously confirmed DSP.
            self.dsp = ReceiveDsp::new(if accepted { &next } else { &current }).unwrap();
        }
        self.receiver.finish(accepted);
        accepted
    }
    fn tap(&mut self, x: u16, y: u16) {
        self.panel.down(x, y);
        if let Some(next) = self.panel.up(x, y, self.receiver.applied()) {
            assert!(self.apply(next));
        }
    }
    fn cat(&mut self, input: &[u8]) -> String {
        let mut output = String::new();
        for &byte in input {
            if let Some(command) = self.parser.push(byte) {
                match command {
                    Ok(command) => {
                        let next =
                            lionel_cat::candidate(self.receiver.applied(), command, Mode::Nfm);
                        if let Some(next) = next
                            && !self.apply(next)
                        {
                            output.push_str("?;");
                        } else {
                            output.push_str(&lionel_cat::reply(self.receiver.applied(), command));
                        }
                    }
                    Err(()) => output.push_str("?;"),
                }
            }
        }
        output
    }
    fn run_ms(&mut self, ms_count: usize) -> (u64, u64) {
        let profile = self.receiver.applied().mode.profile();
        let per_ms = profile.iq_rate / 1000;
        let speaker_per_ms = (profile.audio_rate / 1000) as usize;
        let dma_count = (profile.audio_rate / 250) as usize;
        let mut speaker_energy = 0;
        let mut usb_energy = 0;
        for _ in 0..ms_count {
            let mut a = [0_i16; 48];
            let mut b = [0_i16; 12];
            let (mut na, mut nb) = (0, 0);
            for sample in 0..per_ms {
                let n = self.milliseconds as u64 * u64::from(per_ms) + u64::from(sample);
                let angle = if profile.iq_rate == 480_000 {
                    let tone = (2.0 * PI * 1000.0 * n as f64 / f64::from(profile.iq_rate)).sin();
                    self.phase += 2.0 * PI * 40_000.0 * tone / f64::from(profile.iq_rate);
                    self.phase
                } else {
                    2.0 * PI * 1200.0 * n as f64 / f64::from(profile.iq_rate)
                };
                let frame = self.dsp.process(
                    (15_000.0 * angle.cos()) as i16,
                    (15_000.0 * angle.sin()) as i16,
                );
                if let Some(value) = frame.speaker {
                    a[na] = value;
                    na += 1;
                }
                if let Some(value) = frame.usb {
                    b[nb] = value;
                    nb += 1;
                }
            }
            assert_eq!((na, nb), (speaker_per_ms, 12));
            self.speaker.push(&a[..na]);
            if self.connected {
                self.usb.push(&b[..nb]);
                let mut packet = [0_u8; MAX_PACKET_BYTES];
                let size = self.usb.packet(&mut packet);
                for bytes in packet[..size].chunks_exact(2) {
                    usb_energy +=
                        i64::from(i16::from_le_bytes([bytes[0], bytes[1]])).unsigned_abs();
                }
            }
            if !self.primed && self.speaker.len() >= 6 * dma_count {
                self.primed = true;
            }
            if self.primed && self.milliseconds % 4 == 3 {
                let mut words = [0_u32; 192];
                assert!(self.speaker.take(&mut words[..dma_count]));
                for word in &words[..dma_count] {
                    speaker_energy += i64::from((word >> 16) as u16 as i16).unsigned_abs();
                }
            }
            self.milliseconds += 1;
        }
        (speaker_energy, usb_energy)
    }
}

#[test]
fn independent_audio_cat_touch_and_simulated_failure_recovery() {
    let mut s = Scenario::new();
    let (speaker, usb) = s.run_ms(120);
    assert!(speaker > 100_000);
    assert_eq!(usb, 0);
    s.connected = true;
    let (speaker, usb) = s.run_ms(120);
    assert!(speaker > 100_000 && usb > 100_000);
    assert_eq!(s.cat(b"FA00007074000;FA;"), "FA00007074000;");
    assert_eq!(s.receiver.applied().frequency, 7_074_000);
    s.tap(10, 130);
    assert_eq!(s.panel.screen, Screen::Mode);
    s.tap(550, 130);
    assert_eq!(s.receiver.applied().mode, Mode::Wfm);
    let (speaker, usb) = s.run_ms(120);
    assert!(speaker > 100_000 && usb > 100_000);
    let restarts = s.restarts;
    s.tap(550, 130); // More
    s.tap(200, 40); // Settings
    s.tap(350, 40); // Brightness
    s.tap(200, 40); // 35 percent
    assert_eq!(s.receiver.applied().brightness, 35);
    s.tap(50, 140); // Back to More
    s.tap(50, 140); // Back to home
    s.tap(450, 140); // Audio
    s.tap(168, 76); // Silent endpoint of the volume slider
    assert_eq!(s.receiver.applied().volume, 0);
    assert_eq!(s.restarts, restarts);
    s.fail_next = true;
    assert_eq!(s.cat(b"FA00007100000;FA;"), "?;FA00007074000;");
    assert_eq!(s.receiver.applied().frequency, 7_074_000);
    let (speaker, usb) = s.run_ms(120);
    assert!(speaker > 100_000 && usb > 100_000);
    s.connected = false;
    s.usb.clear();
    let (speaker, usb) = s.run_ms(120);
    assert!(speaker > 100_000);
    assert_eq!(usb, 0);
    assert_eq!((s.speaker.underruns, s.speaker.overruns), (0, 0));
    assert_eq!((s.usb.underruns, s.usb.overruns), (0, 0));
}

#[test]
fn recording_survives_repeated_wfm_rate_transitions() {
    let mut s = Scenario::new();
    s.connected = true;
    for mode in [Mode::Usb, Mode::Wfm, Mode::Usb, Mode::Wfm, Mode::Usb] {
        let mut next = s.receiver.applied();
        next.mode = mode;
        assert!(s.apply(next));
        let (speaker, usb) = s.run_ms(120);
        assert!(speaker > 100_000, "{mode:?}: speaker {speaker}");
        assert!(usb > 100_000, "{mode:?}: USB {usb}");
        assert_eq!(s.receiver.applied().mode, mode);
        assert!(s.connected);
        assert_eq!((s.speaker.underruns, s.speaker.overruns), (0, 0));
        assert_eq!((s.usb.underruns, s.usb.overruns), (0, 0));
    }
}
