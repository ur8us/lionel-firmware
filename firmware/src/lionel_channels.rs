//! Nominal channel centers for the home dial in AM and narrow FM.

use core::fmt::Write;
use heapless::String;

use crate::lionel::Mode;

// Channel numbering published by the Ukrainian Radio League.
const CB_KHZ: [u32; 44] = [
    26_965, 26_975, 26_985, 27_005, 27_015, 27_025, 27_035, 27_055, 27_065, 27_075, 27_085, 27_105,
    27_115, 27_125, 27_135, 27_155, 27_165, 27_175, 27_185, 27_205, 27_215, 27_225, 27_235, 27_245,
    27_255, 27_265, 27_275, 27_285, 27_295, 27_305, 27_315, 27_325, 27_335, 27_345, 27_355, 27_365,
    27_375, 27_385, 27_395, 27_405, 26_995, 27_045, 27_095, 27_195,
];

fn channel_index(hz: u32, first: u32, spacing: u32, count: u32) -> Option<u32> {
    let offset = hz.checked_sub(first)?;
    (offset < spacing * count && offset.is_multiple_of(spacing)).then_some(offset / spacing)
}

fn repeater_channel(
    hz: u32,
    first_out: u32,
    shift: u32,
    spacing: u32,
    count: u32,
) -> Option<(u32, &'static str)> {
    if let Some(index) = channel_index(hz, first_out, spacing, count) {
        Some((index, "out"))
    } else {
        Some((channel_index(hz, first_out - shift, spacing, count)?, "in"))
    }
}

fn repeater_label(hz: u32) -> Option<String<8>> {
    // Ukrainian VHF/UHF chart: 2 m interleaves R0X–R7X; both RU plans
    // advance the channel number by two on each 25 kHz step.
    let mut label = String::new();
    match hz {
        145_000_000..=145_800_000 => {
            let (index, direction) = repeater_channel(hz, 145_600_000, 600_000, 12_500, 17)?;
            let interleaved = if index % 2 == 1 { "X" } else { "" };
            let _ = write!(label, "R{}{interleaved}{direction}", index / 2);
        }
        433_000_000..=433_375_000 | 434_600_000..=434_975_000 => {
            let (index, direction) = repeater_channel(hz, 434_600_000, 1_600_000, 25_000, 16)?;
            let _ = write!(label, "RU{}{direction}", 368 + 2 * index);
        }
        431_050_000..=431_800_000 | 438_650_000..=439_400_000 => {
            let (index, direction) = repeater_channel(hz, 438_650_000, 7_600_000, 25_000, 31)?;
            let _ = write!(label, "RU{}{direction}", 692 + 2 * index);
        }
        _ => return None,
    }
    Some(label)
}

fn personal_radio_label(hz: u32) -> Option<String<8>> {
    let (prefix, index) = match hz {
        26_960_000..=27_405_000 if hz.is_multiple_of(5_000) => {
            let khz = hz / 1_000 + if hz.is_multiple_of(10_000) { 5 } else { 0 };
            (
                "CB",
                CB_KHZ.iter().position(|&center| khz == center)? as u32,
            )
        }
        433_075_000..=434_775_000 => ("LPD", channel_index(hz, 433_075_000, 25_000, 69)?),
        446_003_125..=446_196_875 => match channel_index(hz, 446_006_250, 12_500, 16) {
            Some(index) => ("PMR", index),
            None => ("dPMR", channel_index(hz, 446_003_125, 6_250, 32)?),
        },
        _ => return None,
    };
    let mut label = String::new();
    let _ = write!(label, "{prefix}{}", index + 1);
    Some(label)
}

pub(crate) fn labels(hz: u32, mode: Mode) -> (Option<String<8>>, Option<String<8>>) {
    if !matches!(mode, Mode::Am | Mode::Nfm) {
        return (None, None);
    }
    let personal = personal_radio_label(hz);
    match repeater_label(hz) {
        Some(repeater) => (Some(repeater), personal),
        None => (personal, None),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_channels_are_named_in_am_and_nfm_only() {
        for (hz, expected) in [
            (26_965_000, "CB1"),
            (27_135_000, "CB15"),
            (27_110_000, "CB13"),
            (27_235_000, "CB23"),
            (27_245_000, "CB24"),
            (27_255_000, "CB25"),
            (27_405_000, "CB40"),
            (26_995_000, "CB41"),
            (27_045_000, "CB42"),
            (27_095_000, "CB43"),
            (27_195_000, "CB44"),
            (145_000_000, "R0in"),
            (145_187_500, "R7Xin"),
            (145_787_500, "R7Xout"),
            (145_200_000, "R8in"),
            (145_800_000, "R8out"),
            (433_000_000, "RU368in"),
            (434_600_000, "RU368out"),
            (433_375_000, "RU398in"),
            (434_975_000, "RU398out"),
            (431_050_000, "RU692in"),
            (438_650_000, "RU692out"),
            (431_775_000, "RU750in"),
            (439_375_000, "RU750out"),
            (439_400_000, "RU752out"),
            (434_150_000, "LPD44"),
            (446_006_250, "PMR1"),
            (446_081_250, "PMR7"),
            (446_193_750, "PMR16"),
            (446_003_125, "dPMR1"),
            (446_196_875, "dPMR32"),
        ] {
            for mode in [Mode::Am, Mode::Nfm] {
                assert_eq!(labels(hz, mode).0.as_deref(), Some(expected), "{hz} Hz");
                assert_eq!(labels(hz + 1, mode), (None, None), "{} Hz", hz + 1);
            }
            for mode in [Mode::Usb, Mode::Lsb, Mode::Cw, Mode::Wfm] {
                assert_eq!(labels(hz, mode), (None, None));
            }
        }
    }

    #[test]
    fn shared_repeater_and_lpd_frequencies_offer_both_names() {
        for (hz, repeater, lpd) in [
            (433_075_000, "RU374in", "LPD1"),
            (434_775_000, "RU382out", "LPD69"),
        ] {
            let (first, second) = labels(hz, Mode::Nfm);
            assert_eq!(first.as_deref(), Some(repeater));
            assert_eq!(second.as_deref(), Some(lpd));
        }
    }

    #[test]
    fn frequencies_between_channels_and_at_plan_edges_have_no_label() {
        for hz in [
            27_142_500,
            145_212_500,
            145_812_500,
            431_812_500,
            433_012_500,
            434_787_500,
            438_637_500,
            439_412_500,
            446_000_000,
            446_206_250,
        ] {
            assert_eq!(labels(hz, Mode::Nfm), (None, None), "{hz} Hz");
        }
    }
}
