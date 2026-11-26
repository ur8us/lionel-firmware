use anyhow::{Context, Result, ensure};
use astra918_firmware::lionel::{Mode, Settings};
use clap::{Parser, ValueEnum};
use std::{
    fs::{File, OpenOptions},
    io::{BufReader, BufWriter},
    path::PathBuf,
};

#[derive(Clone, Copy, ValueEnum)]
enum SelectedMode {
    Lsb,
    Usb,
    Cw,
    Am,
    Nfm,
    Wfm,
}
impl From<SelectedMode> for Mode {
    fn from(value: SelectedMode) -> Self {
        match value {
            SelectedMode::Lsb => Self::Lsb,
            SelectedMode::Usb => Self::Usb,
            SelectedMode::Cw => Self::Cw,
            SelectedMode::Am => Self::Am,
            SelectedMode::Nfm => Self::Nfm,
            SelectedMode::Wfm => Self::Wfm,
        }
    }
}

#[derive(Parser)]
#[command(about = "Replay raw little-endian interleaved i16 I/Q through the Lionel demodulator")]
struct Args {
    #[arg(long, value_enum)]
    mode: SelectedMode,
    /// Input I/Q sample rate; must match the mode's CMX918 profile.
    #[arg(long)]
    iq_rate: u32,
    #[arg(long)]
    input: PathBuf,
    /// New output files: existing paths are not overwritten.
    #[arg(long)]
    speaker: PathBuf,
    #[arg(long)]
    usb: PathBuf,
    #[arg(long)]
    filter: Option<u16>,
    #[arg(long, default_value_t = 700)]
    cw_pitch: u16,
    #[arg(long, default_value_t = 50)]
    deemphasis_us: u8,
    #[arg(long, default_value_t = 0)]
    squelch: u8,
}
fn main() -> Result<()> {
    let args = Args::parse();
    let mut settings = Settings {
        mode: args.mode.into(),
        cw_pitch: args.cw_pitch,
        wfm_deemphasis_us: args.deemphasis_us,
        squelch: [args.squelch;6],
        ..Settings::default()
    };
    if let Some(width) = args.filter {
        ensure!(settings.set_filter(width), "invalid filter for mode");
    }
    ensure!(
        settings.mode.profile().iq_rate == args.iq_rate,
        "selected mode requires {} I/Q samples/s",
        settings.mode.profile().iq_rate
    );
    ensure!(
        args.input != args.speaker && args.input != args.usb && args.speaker != args.usb,
        "input and output paths must differ"
    );
    let input = BufReader::new(File::open(&args.input).context("opening input")?);
    let create = |path: &PathBuf| OpenOptions::new().write(true).create_new(true).open(path);
    let speaker = BufWriter::new(create(&args.speaker).context("creating speaker WAV")?);
    let usb = BufWriter::new(create(&args.usb).context("creating USB WAV")?);
    let stats =
        astra918_host::lionel_replay::replay(input, speaker, usb, settings, args.iq_rate, 4096)?;
    eprintln!(
        "I/Q frames: {}, speaker frames: {}, USB frames: {}",
        stats.iq_frames, stats.speaker_frames, stats.usb_frames
    );
    Ok(())
}
