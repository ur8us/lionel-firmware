//! Replay 12 ksps signed little-endian mono PCM, or interleaved I/Q with a BFO.
use astra918_firmware::lionel_cw::Decoder;
use std::{
    env, fs,
    mem::{MaybeUninit, size_of},
};
fn main() {
    let mut args = env::args().skip(1);
    let pcm = fs::read(args.next().expect("PCM path")).unwrap();
    let pitch = args.next().map(|a| a.parse::<u16>().expect("BFO pitch"));
    let frame = if pitch.is_some() { 4 } else { 2 };
    assert_eq!(pcm.len() % frame, 0);
    let mut work = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
    let decoder = Decoder::in_workspace(&mut work).unwrap();
    eprintln!("Decoder workspace: {} bytes", size_of::<Decoder>());
    let mut old = Default::default();
    for (n, b) in pcm.chunks_exact(frame).enumerate() {
        let i = i16::from_le_bytes([b[0], b[1]]);
        let q = if frame == 4 {
            i16::from_le_bytes([b[2], b[3]])
        } else {
            0
        };
        if decoder.push(i, q, pitch.unwrap_or(0)) {
            let view = decoder.view();
            if view.stations != old {
                for s in &view.stations {
                    println!("{:.2}\t{}\t{}", n as f32 / 12000.0, s.hz, s.text);
                }
                old = view.stations;
            }
        }
    }
}
