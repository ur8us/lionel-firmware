//! Replay interleaved signed little-endian 16-bit I/Q through device DSP.
use anyhow::{Context, Result, bail, ensure};
use astra918_firmware::{lionel::Settings, lionel_dsp::ReceiveDsp};
use std::io::{Read, Seek, SeekFrom, Write};

#[derive(Debug, PartialEq, Eq)]
pub struct ReplayStats {
    pub iq_frames: u64,
    pub speaker_frames: u64,
    pub usb_frames: u64,
}

fn wav_header(rate: u32, samples: u64) -> Result<[u8; 44]> {
    let bytes = samples.checked_mul(2).context("audio size overflow")?;
    ensure!(
        bytes <= u64::from(u32::MAX - 36),
        "WAV exceeds RIFF size limit"
    );
    let bytes = bytes as u32;
    let mut h = [0_u8; 44];
    h[0..4].copy_from_slice(b"RIFF");
    h[4..8].copy_from_slice(&(36 + bytes).to_le_bytes());
    h[8..16].copy_from_slice(b"WAVEfmt ");
    h[16..20].copy_from_slice(&16_u32.to_le_bytes());
    h[20..22].copy_from_slice(&1_u16.to_le_bytes());
    h[22..24].copy_from_slice(&1_u16.to_le_bytes());
    h[24..28].copy_from_slice(&rate.to_le_bytes());
    h[28..32].copy_from_slice(&(rate * 2).to_le_bytes());
    h[32..34].copy_from_slice(&2_u16.to_le_bytes());
    h[34..36].copy_from_slice(&16_u16.to_le_bytes());
    h[36..40].copy_from_slice(b"data");
    h[40..44].copy_from_slice(&bytes.to_le_bytes());
    Ok(h)
}

/// Input is raw ci16le, I then Q, at the mode's CMX918 sample rate. The two
/// outputs are mono PCM16 WAV. `chunk_bytes` can be any value from 1 to 4096.
pub fn replay<R: Read, S: Write + Seek, U: Write + Seek>(
    mut input: R,
    mut speaker: S,
    mut usb: U,
    settings: Settings,
    iq_rate: u32,
    chunk_bytes: usize,
) -> Result<ReplayStats> {
    ensure!(
        iq_rate == settings.mode.profile().iq_rate,
        "I/Q sample rate does not match selected mode"
    );
    ensure!(
        (1..=4096).contains(&chunk_bytes),
        "chunk size must be 1..4096 bytes"
    );
    let mut dsp = ReceiveDsp::new(&settings).context("invalid demodulator settings")?;
    speaker.write_all(&wav_header(settings.mode.profile().audio_rate, 0)?)?;
    usb.write_all(&wav_header(12_000, 0)?)?;
    let mut data = [0_u8; 4099];
    let mut carry = 0;
    let mut stats = ReplayStats {
        iq_frames: 0,
        speaker_frames: 0,
        usb_frames: 0,
    };
    loop {
        let n = match input.read(&mut data[carry..carry + chunk_bytes]) {
            Err(error) if error.kind() == std::io::ErrorKind::Interrupted => continue,
            other => other?,
        };
        if n == 0 {
            break;
        }
        let end = carry + n;
        let complete = end / 4 * 4;
        for frame in data[..complete].chunks_exact(4) {
            let i = i16::from_le_bytes([frame[0], frame[1]]);
            let q = i16::from_le_bytes([frame[2], frame[3]]);
            let output = dsp.process(i, q);
            stats.iq_frames += 1;
            if let Some(value) = output.speaker {
                stats.speaker_frames += 1;
                ensure!(
                    stats.speaker_frames <= u64::from((u32::MAX - 36) / 2),
                    "speaker WAV too large"
                );
                speaker.write_all(&value.to_le_bytes())?;
            }
            if let Some(value) = output.usb {
                stats.usb_frames += 1;
                ensure!(
                    stats.usb_frames <= u64::from((u32::MAX - 36) / 2),
                    "USB WAV too large"
                );
                usb.write_all(&value.to_le_bytes())?;
            }
        }
        carry = end - complete;
        data.copy_within(complete..end, 0);
    }
    if carry != 0 {
        bail!("truncated I/Q frame: {carry} trailing bytes");
    }
    speaker.seek(SeekFrom::Start(0))?;
    speaker.write_all(&wav_header(
        settings.mode.profile().audio_rate,
        stats.speaker_frames,
    )?)?;
    speaker.flush()?;
    usb.seek(SeekFrom::Start(0))?;
    usb.write_all(&wav_header(12_000, stats.usb_frames)?)?;
    usb.flush()?;
    Ok(stats)
}

#[cfg(test)]
mod tests {
    use super::*;
    use astra918_firmware::lionel::Mode;
    use std::io::Cursor;

    #[test]
    fn all_modes_replay_identically_across_arbitrary_byte_partitions() {
        for mode in [
            Mode::Lsb,
            Mode::Usb,
            Mode::Cw,
            Mode::Am,
            Mode::Nfm,
            Mode::Wfm,
        ] {
            let settings = Settings {
                mode,
                ..Settings::default()
            };
            let rate = mode.profile().iq_rate;
            let mut input = Vec::new();
            for n in 0..rate / 50 {
                let phase = std::f64::consts::TAU * 900.0 * n as f64 / rate as f64;
                input.extend_from_slice(&((12_000.0 * phase.cos()) as i16).to_le_bytes());
                input.extend_from_slice(&((12_000.0 * phase.sin()) as i16).to_le_bytes());
            }
            let mut golden = None;
            for chunk in [1, 3, 7, 64, 4096] {
                let (mut a, mut b) = (Cursor::new(Vec::new()), Cursor::new(Vec::new()));
                let stats = replay(&input[..], &mut a, &mut b, settings, rate, chunk).unwrap();
                assert_eq!(stats.iq_frames, u64::from(rate / 50));
                assert_eq!(
                    stats.speaker_frames,
                    u64::from(mode.profile().audio_rate / 50)
                );
                assert_eq!(stats.usb_frames, 240);
                assert_eq!(
                    u32::from_le_bytes(a.get_ref()[24..28].try_into().unwrap()),
                    mode.profile().audio_rate
                );
                assert_eq!(
                    u32::from_le_bytes(b.get_ref()[24..28].try_into().unwrap()),
                    12_000
                );
                let actual = (a.into_inner(), b.into_inner());
                if let Some(expected) = &golden {
                    assert_eq!(&actual, expected, "{mode:?} chunk {chunk}");
                } else {
                    golden = Some(actual);
                }
            }
        }
    }

    #[test]
    fn rejects_wrong_rate_and_truncated_frame() {
        let settings = Settings::default();
        let (mut a, mut b) = (Cursor::new(Vec::new()), Cursor::new(Vec::new()));
        assert!(replay(&[0_u8; 4][..], &mut a, &mut b, settings, 48_000, 4).is_err());
        assert!(replay(&[0_u8; 3][..], &mut a, &mut b, settings, 24_000, 1).is_err());
    }
}
