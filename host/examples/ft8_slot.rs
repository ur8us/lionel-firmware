//! Replay receiver-format slots (one second of pre-roll followed by 15 seconds
//! of 12 kHz mono signed little-endian PCM). One output line per decoded word.
use anyhow::{Context, Result, ensure};
use astra918_firmware::lionel_ft8::Decoder;
use std::{env, fs, mem::MaybeUninit, path::PathBuf};

fn main() -> Result<()> {
    let paths: Vec<PathBuf> = env::args_os().skip(1).map(PathBuf::from).collect();
    ensure!(!paths.is_empty(), "please supply one or more 16-second PCM slots");
    let mut memory = vec![MaybeUninit::uninit(); Decoder::workspace_words()];
    let mut decoder = Decoder::new(&mut memory, false).context("initializing FT8")?;
    for path in paths {
        let bytes = fs::read(&path).with_context(|| path.display().to_string())?;
        ensure!(bytes.len() == 16 * 12_000 * 2, "{} has the wrong length", path.display());
        decoder.reset();
        for sample in bytes.chunks_exact(2) {
            if decoder.push(i16::from_le_bytes([sample[0], sample[1]])) {
                break;
            }
        }
        decoder.prepare();
        while let Some(message) = decoder.next_message() {
            let snr = message.snr_db.map_or_else(|| "?".to_owned(), |n| n.to_string());
            println!("{} {} {snr} {}", path.display(), message.audio_hz, message.text);
        }
    }
    Ok(())
}
