//! USB dial presets from WSJT-X, WSPR Live and the WSJT-CB community list.

use crate::{
    controls::RfInput,
    lionel::{Mode, Settings},
    lionel_decoder::DecoderKind,
};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Preset {
    pub band: &'static str,
    pub hz: u32,
    center_hz: u32,
}

const fn dial(band: &'static str, hz: u32) -> Preset {
    Preset {
        band,
        hz,
        center_hz: 0,
    }
}

impl Preset {
    pub fn tune(self, mut settings: Settings) -> Settings {
        settings.frequency = self.hz - self.center_hz;
        settings.mode = Mode::Usb;
        let input = RfInput::Auto.actual(self.hz);
        if settings.controls().input.actual(self.hz) != input {
            settings.rf_input = input as u8;
        }
        settings
    }
}

const FT8: &[Preset] = &[
    dial("160m", 1_840_000),
    dial("80m", 3_573_000),
    dial("60m", 5_357_000),
    dial("40m", 7_074_000),
    dial("30m", 10_136_000),
    dial("20m", 14_074_000),
    dial("17m", 18_100_000),
    dial("15m", 21_074_000),
    dial("12m", 24_915_000),
    dial("11m CB", 27_265_000),
    dial("11m CB ALT", 27_045_000),
    dial("10m", 28_074_000),
    dial("8m EXP", 40_680_000),
    dial("6m", 50_313_000),
    dial("6m DX", 50_323_000),
    dial("4m R1", 70_154_000),
];

const FT4: &[Preset] = &[
    dial("80m", 3_575_000),
    dial("80m R3", 3_568_000),
    dial("60m", 5_357_000),
    dial("40m", 7_047_500),
    dial("30m", 10_140_000),
    dial("20m", 14_080_000),
    dial("17m", 18_104_000),
    dial("15m", 21_140_000),
    dial("12m", 24_919_000),
    dial("11m CB EXP", 27_045_000),
    dial("10m", 28_180_000),
    dial("6m", 50_318_000),
];

const FST4W: [Preset; 2] = [dial("2190m", 136_000), dial("630m", 474_200)];

const WSPR: &[Preset] = &[
    FST4W[0],
    FST4W[1],
    dial("160m", 1_836_600),
    dial("80m", 3_568_600),
    dial("60m", 5_287_200),
    dial("40m", 7_038_600),
    dial("30m", 10_138_700),
    dial("20m", 14_095_600),
    dial("17m", 18_104_600),
    dial("15m", 21_094_600),
    dial("12m", 24_924_600),
    dial("10m", 28_124_600),
    dial("6m", 50_293_000),
    dial("4m R1", 70_091_000),
];

const SITOR: &[Preset] = &[
    Preset {
        band: "NAVTEX LOCAL",
        hz: 490_000,
        center_hz: crate::lionel_sitor::CENTER_HZ,
    },
    Preset {
        band: "NAVTEX INTL",
        hz: 518_000,
        center_hz: crate::lionel_sitor::CENTER_HZ,
    },
    Preset {
        band: "NAVTEX HF",
        hz: 4_209_500,
        center_hz: crate::lionel_sitor::CENTER_HZ,
    },
];

const JS8: &[Preset] = &[
    dial("160m", 1_842_000),
    dial("80m", 3_578_000),
    dial("40m", 7_078_000),
    dial("30m", 10_130_000),
    dial("20m", 14_078_000),
    dial("17m", 18_104_000),
    dial("15m", 21_078_000),
    dial("12m", 24_922_000),
    dial("10m", 28_078_000),
    dial("6m", 50_318_000),
];

pub fn for_decoder(kind: DecoderKind) -> &'static [Preset] {
    match kind {
        DecoderKind::Ft8 => FT8,
        DecoderKind::Ft4 => FT4,
        DecoderKind::Wspr => WSPR,
        DecoderKind::Fst4w => &FST4W,
        DecoderKind::Sitor => SITOR,
        DecoderKind::Js8 => JS8,
        _ => &[],
    }
}
