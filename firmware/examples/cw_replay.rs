//! Replay 12 ksps signed little-endian mono PCM, or interleaved I/Q with a BFO.
use astra918_firmware::lionel_cw::{Decoder, FrontEnd, Tracker, View};
use std::{
    env, fs,
    mem::{MaybeUninit, size_of},
};
fn main() {
    let mut args = env::args().skip(1);
    let path = args.next().expect("PCM path");
    let mut split = false;
    let mut pitch = None;
    for arg in args {
        if arg == "--split" {
            split = true;
        } else {
            assert!(pitch.is_none(), "one BFO pitch is supported");
            pitch = Some(arg.parse::<u16>().expect("BFO pitch"));
        }
    }
    let pcm = fs::read(path).unwrap();
    let frame = if pitch.is_some() { 4 } else { 2 };
    assert_eq!(pcm.len() % frame, 0);
    let samples = pcm.chunks_exact(frame).enumerate().map(|(n, b)| {
        let i = i16::from_le_bytes([b[0], b[1]]);
        let q = if frame == 4 {
            i16::from_le_bytes([b[2], b[3]])
        } else {
            0
        };
        (n, i, q)
    });
    let pitch = pitch.unwrap_or(0);
    let mut old = Default::default();
    let mut report = |n, view: View| {
        if view.stations != old {
            for s in &view.stations {
                println!("{:.2}\t{}\t{}", n as f32 / 12000.0, s.hz, s.text);
            }
            old = view.stations;
        }
    };
    if split {
        // The firmware uses a three-frame non-blocking queue. An offline
        // replay blocks the producer to retain all frames while running flat out.
        let (send, receive) = std::sync::mpsc::sync_channel(3);
        std::thread::scope(|scope| {
            scope.spawn(move || {
                let mut work = vec![MaybeUninit::uninit(); size_of::<FrontEnd>().div_ceil(8)];
                let front_end = FrontEnd::in_workspace(&mut work).unwrap();
                for (n, i, q) in samples {
                    if let Some(band) = front_end.push(i, q, pitch) {
                        send.send((n, band)).unwrap();
                    }
                }
            });
            let mut tracker = Tracker::default();
            for (n, band) in receive {
                if tracker.push(&band) {
                    report(n, tracker.view());
                }
            }
        });
    } else {
        let mut work = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let decoder = Decoder::in_workspace(&mut work).unwrap();
        eprintln!("Decoder workspace: {} bytes", size_of::<Decoder>());
        for (n, i, q) in samples {
            if decoder.push(i, q, pitch) {
                report(n, decoder.view());
            }
        }
    }
}
