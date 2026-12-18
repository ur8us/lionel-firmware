//! Receiver settings and sample-rate profiles for the Lionel front panel.

pub const MIN_FREQUENCY: u32 = 70_000;
pub const MAX_FREQUENCY: u32 = 525_000_000;
const EXTENDED_RF_START: u32 = 130_000_000;

pub(crate) const fn extended_rf(frequency: u32) -> bool {
    frequency > EXTENDED_RF_START
}
pub const WFM_TUNING_STEP: u32 = 100_000;
/// Supported audio beat frequencies for CW reception, in hertz.
pub const CW_PITCHES: [u16; 5] = [500, 600, 700, 850, 900];

/// Fixed-width MHz readout, with a space separating the final three Hz digits.
pub fn frequency_label(hz: u32) -> heapless::String<16> {
    use core::fmt::Write;
    let mut out = heapless::String::new();
    let _ = write!(
        out,
        "{:03}.{:03} {:03}",
        hz / 1_000_000,
        (hz / 1_000) % 1_000,
        hz % 1_000
    );
    out
}

/// Approximate four-bar state for one Li-ion cell under light load.
pub const fn battery_bars(mv: u16) -> u8 {
    if mv >= 4_100 {
        4
    } else if mv >= 3_900 {
        3
    } else if mv >= 3_700 {
        2
    } else if mv >= 3_400 {
        1
    } else {
        0
    }
}

/// Parse a decimal MHz entry without floating-point rounding.
pub fn parse_mhz(input: &str) -> Option<u32> {
    let mut parts = input.split('.');
    let whole = parts.next()?;
    let fraction = parts.next();
    if parts.next().is_some()
        || whole.is_empty()
        || !whole.bytes().all(|byte| byte.is_ascii_digit())
    {
        return None;
    }
    let mhz = whole.parse::<u32>().ok()?;
    let mut hz = mhz.checked_mul(1_000_000)?;
    if let Some(fraction) = fraction {
        if fraction.len() > 6 || !fraction.bytes().all(|byte| byte.is_ascii_digit()) {
            return None;
        }
        let mut factor = 100_000;
        for digit in fraction.bytes() {
            hz = hz.checked_add(u32::from(digit - b'0') * factor)?;
            factor /= 10;
        }
    }
    (MIN_FREQUENCY..=MAX_FREQUENCY).contains(&hz).then_some(hz)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Mode {
    Lsb,
    Usb,
    Cw,
    Am,
    Nfm,
    Wfm,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum AudioAgc {
    Off,
    Fast,
    Slow,
}

impl AudioAgc {
    const fn next(self) -> Self {
        match self {
            Self::Off => Self::Fast,
            Self::Fast => Self::Slow,
            Self::Slow => Self::Off,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Off => "OFF",
            Self::Fast => "FAST",
            Self::Slow => "SLOW",
        }
    }

    pub const fn enabled(self) -> bool {
        !matches!(self, Self::Off)
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum Ft8Depth {
    Normal,
    Deep,
    #[default]
    Extra,
}

impl Ft8Depth {
    pub const fn next(self) -> Self {
        match self { Self::Normal => Self::Deep, Self::Deep => Self::Extra, Self::Extra => Self::Normal }
    }

    pub const fn label(self) -> &'static str {
        match self { Self::Normal => "NORMAL", Self::Deep => "DEEP", Self::Extra => "EXTRA" }
    }

    pub const fn uses_deep(self) -> bool { !matches!(self, Self::Normal) }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum AmDetector {
    #[default]
    Envelope,
    Sync,
    SyncUsb,
    SyncLsb,
}

impl AmDetector {
    pub const ALL: [Self; 4] = [Self::Envelope, Self::Sync, Self::SyncUsb, Self::SyncLsb];

    /// Display order is independent of the stable byte values in flash.
    pub const fn next(self) -> Self {
        match self {
            Self::Envelope => Self::Sync,
            Self::Sync => Self::SyncLsb,
            Self::SyncLsb => Self::SyncUsb,
            Self::SyncUsb => Self::Envelope,
        }
    }

    pub const fn mode_label(self) -> &'static str {
        match self {
            Self::Envelope => "AM",
            Self::Sync => "SAM",
            Self::SyncUsb => "SAM-R",
            Self::SyncLsb => "SAM-L",
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Profile {
    pub bandwidth: u32,
    pub iq_rate: u32,
    pub audio_rate: u32,
}

impl Mode {
    pub const fn profile(self) -> Profile {
        match self {
            Self::Lsb | Self::Usb | Self::Am => Profile {
                bandwidth: 10_000,
                iq_rate: 24_000,
                audio_rate: 12_000,
            },
            Self::Cw => Profile {
                bandwidth: 5_000,
                iq_rate: 12_000,
                audio_rate: 12_000,
            },
            Self::Nfm => Profile {
                bandwidth: 20_000,
                iq_rate: 48_000,
                audio_rate: 12_000,
            },
            Self::Wfm => Profile {
                bandwidth: 200_000,
                iq_rate: 480_000,
                audio_rate: 48_000,
            },
        }
    }
}

/// A front-panel edit carries the snapshot it was based on. Rebase it on the
/// latest applied state so a concurrent CAT update is not overwritten.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Edit {
    pub base: Settings,
    pub next: Settings,
    pub relative_frequency: bool,
}

impl Edit {
    pub fn rebase(self, mut current: Settings) -> Settings {
        let mut mode_only = self.base;
        mode_only.set_mode(self.next.mode);
        if self.base.frequency != self.next.frequency && mode_only.frequency != self.next.frequency {
            if self.relative_frequency {
                current.tune(self.next.frequency > self.base.frequency);
            } else {
                current.frequency = self.next.frequency;
            }
        }
        if self.base.mode != self.next.mode {
            current.set_mode(self.next.mode);
        }
        for i in 0..current.steps.len() {
            if self.base.steps[i] != self.next.steps[i] && current.mode.step_index() == Some(i) {
                current.steps[i] = self.next.steps[i];
            }
        }
        if self.base.wfm_step != self.next.wfm_step && current.mode==Mode::Wfm { current.wfm_step=self.next.wfm_step; }
        for index in 0..6 {
            if self.base.squelch_enabled[index]!=self.next.squelch_enabled[index] {current.squelch_enabled[index]=self.next.squelch_enabled[index];}
            if self.base.squelch[index]!=self.next.squelch[index] {current.squelch[index]=self.next.squelch[index];}
        }
        for index in 0..current.audio_agc.len() {
            if self.base.audio_agc[index] != self.next.audio_agc[index] {
                current.audio_agc[index] = self.next.audio_agc[index];
            }
        }
        if self.base.mt63_width != self.next.mt63_width {
            current.mt63_width = self.next.mt63_width;
        }
        if self.base.mt63_short != self.next.mt63_short {
            current.mt63_short = self.next.mt63_short;
        }
        if self.base.ft8_depth != self.next.ft8_depth {
            current.ft8_depth = self.next.ft8_depth;
        }
        if self.base.rf_waterfall != self.next.rf_waterfall {
            current.rf_waterfall = self.next.rf_waterfall;
        }
        if self.base.audio_waterfall != self.next.audio_waterfall {
            current.audio_waterfall = self.next.audio_waterfall;
        }
        if self.base.volume != self.next.volume {
            current.volume = self.next.volume;
        }
        if self.base.brightness != self.next.brightness {
            current.brightness = self.next.brightness;
        }
        if self.base.muted != self.next.muted {
            current.muted = self.next.muted;
        }
        if self.base.cw_pitch != self.next.cw_pitch {
            current.cw_pitch = self.next.cw_pitch;
        }
        if self.base.wfm_deemphasis_us != self.next.wfm_deemphasis_us {
            current.wfm_deemphasis_us = self.next.wfm_deemphasis_us;
        }
        if self.base.am_detector != self.next.am_detector {
            current.am_detector = self.next.am_detector;
        }
        if self.base.rotation != self.next.rotation {
            current.rotation = self.next.rotation;
        }
        if self.base.theme != self.next.theme {
            current.theme = self.next.theme;
        }
        if self.base.clock_autoset != self.next.clock_autoset {
            current.clock_autoset = self.next.clock_autoset;
        }
        if self.base.dcf_station != self.next.dcf_station {
            current.dcf_station = self.next.dcf_station;
        }
        if self.base.dsc_channel != self.next.dsc_channel {
            current.dsc_channel = self.next.dsc_channel;
        }
        if self.base.rf_input != self.next.rf_input {
            current.rf_input = self.next.rf_input;
        }
        for index in 0..3 {
            let old=self.base.gain_profiles[index]; let new=self.next.gain_profiles[index];
            let current=&mut current.gain_profiles[index];
            if old.rf_auto!=new.rf_auto {current.rf_auto=new.rf_auto;}
            if old.if_auto!=new.if_auto {current.if_auto=new.if_auto;}
            if old.rf!=new.rf {current.rf=new.rf;}
            if old.if_code!=new.if_code {current.if_code=new.if_code;}
        }
        if self.base.lf_attenuator!=self.next.lf_attenuator {current.lf_attenuator=self.next.lf_attenuator;}
        if self.base.lf_capacitor!=self.next.lf_capacitor {current.lf_capacitor=self.next.lf_capacitor;}
        for index in 0..current.filter_hz.len() {
            if self.base.filter_hz[index] != self.next.filter_hz[index] {
                current.filter_hz[index] = self.next.filter_hz[index];
            }
        }
        current
    }
}

/// Independent manual codes and automatic-control flags for one RF input.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct GainProfile {pub rf:u8,pub if_code:u8,pub rf_auto:bool,pub if_auto:bool}
impl Default for GainProfile {
    fn default()->Self {Self{rf:38,if_code:31,rf_auto:true,if_auto:true}}
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Settings {
    pub frequency: u32,
    pub mode: Mode,
    pub steps: [u32; 4],
    pub wfm_step: u32,
    pub volume: u8,
    pub brightness: u8,
    pub muted: bool,
    pub squelch: [u8;6],
    pub squelch_enabled: [bool;6],
    pub cw_pitch: u16,
    pub wfm_deemphasis_us: u8,
    pub am_detector: AmDetector,
    pub rotation: u8,
    pub theme: u8,
    pub clock_autoset: bool,
    pub dcf_station: crate::lionel_decoder::DecoderKind,
    pub dsc_channel: crate::lionel_decoder::DecoderKind,
    pub rf_input: u8,
    /// HF, VHF and LF, respectively. Auto routing chooses the effective input.
    pub gain_profiles: [GainProfile;3],
    pub lf_attenuator: u8,
    pub lf_capacitor: u16,
    pub filter_hz: [u16; 6],
    /// Local speaker AGC for LSB, USB, CW and AM, respectively.
    pub mt63_width: u16,
    pub mt63_short: bool,
    pub ft8_depth: Ft8Depth,
    pub rf_waterfall: bool,
    pub audio_waterfall: bool,
    pub audio_agc: [AudioAgc; 4],
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            frequency: 98_300_000,
            mode: Mode::Wfm,
            steps: [100, 10, 1_000, 1_000],
            wfm_step: WFM_TUNING_STEP,
            volume: 55,
            brightness: 100,
            muted: false,
            squelch: [0;6],
            squelch_enabled: [true;6],
            cw_pitch: 700,
            wfm_deemphasis_us: 50,
            am_detector: AmDetector::Envelope,
            rotation: 0,
            theme: 0,
            clock_autoset: true,
            dcf_station: crate::lionel_decoder::DecoderKind::Dcf77,
            dsc_channel: crate::lionel_decoder::DecoderKind::Dsc8414,
            rf_input: crate::controls::RfInput::Hf as u8,
            gain_profiles: [GainProfile::default(),GainProfile::default(),GainProfile{rf:15,..GainProfile::default()}],
            lf_attenuator:15,
            lf_capacitor:0,
            filter_hz: [2400, 2400, 500, 3500, 2700, 12000],
            mt63_width: 1000,
            mt63_short: false,
            ft8_depth: Ft8Depth::Extra,
            rf_waterfall: false,
            audio_waterfall: false,
            audio_agc: [AudioAgc::Slow, AudioAgc::Slow, AudioAgc::Fast, AudioAgc::Slow],
        }
    }
}

/// Fine low-level steps and conventional 5% steps above 20%.
pub const VOLUME_LEVELS: &[u8] = &[
    0, 1, 2, 3, 5, 7, 10, 13, 15, 18, 20, 25, 30, 35, 40, 45,
    50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100,
];
pub(crate) const AM_NFM_STEPS: [u32; 3] = [1_000, 5_000, 10_000];
pub(crate) const CW_STEPS: [u32; 3] = [10, 100, 1_000];
pub fn volume_step(volume: u8, up: bool) -> u8 {
    if up {
        VOLUME_LEVELS.iter().copied().find(|&v| v > volume).unwrap_or(100)
    } else {
        VOLUME_LEVELS.iter().copied().rev().find(|&v| v < volume).unwrap_or(0)
    }
}

/// GPIO36 injects filtered PWM into AP3032 FB through 10k + 39k.
/// With the 5.1k sense-feed resistor, zero LED current is near 64% duty,
/// not 100%. GP37 supplies the actual off state.
pub fn backlight_compare(brightness: u8) -> u16 {
    if brightness == 0 { 101 }
    else { u16::from(100 - brightness.min(100)) * 65 / 100 }
}

/// True when an edit requires a muted RF/DSP stream transition.
pub fn requires_rf_restart(current: Settings, next: Settings, initialized: bool) -> bool {
    !initialized
        || current.frequency != next.frequency
        || current.mode != next.mode
        || current.filter() != next.filter()
        || current.cw_pitch != next.cw_pitch
        || current.squelch != next.squelch
        || current.squelch_enabled != next.squelch_enabled
        || current.wfm_deemphasis_us != next.wfm_deemphasis_us
        || (next.mode == Mode::Am && current.am_detector != next.am_detector)
        || current.rf_input != next.rf_input
        || current.controls() != next.controls()
}

/// Retune the LO in place when the demodulator, RF path and IF stay compatible.
pub fn can_live_retune(current: Settings, next: Settings) -> bool {
    let mut frequency_only = current;
    frequency_only.frequency = next.frequency;
    frequency_only == next && current.frequency != next.frequency
        && current.if_frequency() == next.if_frequency()
        && (current.frequency >= 2_000_000) == (next.frequency >= 2_000_000)
        && current.controls().input.actual(current.frequency)
            == next.controls().input.actual(next.frequency)
}

/// Gain and LF matching edits do not change sample format or PLL state.
pub fn can_live_controls(current:Settings,next:Settings)->bool {
    let mut changed=current;
    changed.gain_profiles=next.gain_profiles;changed.lf_attenuator=next.lf_attenuator;changed.lf_capacitor=next.lf_capacitor;
    changed==next && current!=next
}

/// An RF edit cannot be committed if capture stopped during hardware apply.
pub const fn capture_ready_for_edit(rf_edit: bool, capture_running: bool) -> bool {
    !rf_edit || capture_running
}

/// Alternating priority when CAT and the panel have requests at the same time.
#[derive(Default)]
pub struct RequestFairness {
    prefer_ui: bool,
}

impl RequestFairness {
    pub fn prefer_ui(&self) -> bool {
        self.prefer_ui
    }

    pub fn served(&mut self, was_ui: bool) {
        self.prefer_ui = !was_ui;
    }
}

/// Receive from the preferred queue first while retaining the selected
/// request's source. Dropping the unselected future must be cancellation-safe.
pub async fn select_fair<C: core::future::Future, U: core::future::Future>(
    cat: C,
    ui: U,
    prefer_ui: bool,
) -> embassy_futures::select::Either<C::Output, U::Output> {
    use embassy_futures::select::{Either, select};
    if prefer_ui {
        match select(ui, cat).await {
            Either::First(value) => Either::Second(value),
            Either::Second(value) => Either::First(value),
        }
    } else {
        select(cat, ui).await
    }
}

impl Settings {
    pub fn gain_index(&self)->usize {
        use crate::controls::RfInput;
        match RfInput::parse(self.rf_input).unwrap_or(RfInput::Hf).actual(self.frequency) {
            RfInput::Hf=>0,RfInput::Vhf=>1,_=>2,
        }
    }
    pub fn gain(&self)->&GainProfile {&self.gain_profiles[self.gain_index()]}
    pub fn gain_mut(&mut self)->&mut GainProfile {let index=self.gain_index();&mut self.gain_profiles[index]}
    pub fn controls(&self) -> crate::controls::Controls {
        let gain=self.gain();
        crate::controls::Controls {
            input: crate::controls::RfInput::parse(self.rf_input).unwrap_or(crate::controls::RfInput::Hf),
            rf_auto:gain.rf_auto,if_auto:gain.if_auto,
            rf_gain:gain.rf,if_gain:gain.if_code,lf_gain:self.gain_profiles[2].rf,
            lf_attenuator:self.lf_attenuator,lf_mf_capacitor:self.lf_capacitor,
        }
    }
    /// The physical input selected by the current antenna setting.
    pub fn antenna_label(&self) -> &'static str {
        use crate::controls::RfInput;
        match self.controls().input.actual(self.frequency) {
            RfInput::Hf => "HF",
            RfInput::Vhf => "VHF",
            RfInput::Lf => "LF",
            RfInput::Auto => unreachable!(),
        }
    }

    /// Receiver-only CMX918 profile. The reference is selected separately
    /// when applying the configuration to the chip.
    pub fn radio_config(&self) -> Result<crate::Config, crate::Error> {
        if !(MIN_FREQUENCY..=MAX_FREQUENCY).contains(&self.frequency) {
            return Err(crate::Error::Frequency);
        }
        let profile = self.mode.profile();
        crate::Config {
            frequency: self.frequency,
            bandwidth: profile.bandwidth,
            rate: profile.iq_rate,
            flags: crate::EXPERIMENTAL_RF | crate::UNQUALIFIED_RATE
                | if extended_rf(self.frequency) { crate::LIONEL_EXTENDED_RF } else { 0 },
        }
        .validate()
    }

    pub const fn if_frequency(&self) -> u32 {
        // With the 96 kHz high-side IF, the minimum LO allowed by the
        // 11-bit PLL divider is 183195 Hz. Use the 120 kHz IF below that
        // crossover so the full 70 kHz advertised dial range is tunable.
        // Near the 136 kHz weak-signal dial, the fifteenth LO harmonic
        // puts 80 m FT8 inside the audio passband: 15*(dial+IF)+IF.
        // Shift the IF just across the affected dial frequencies.
        let image_80m = matches!(self.frequency, 135_600..=136_200);
        // On the 630 m USB dial, a 1 Hz tune moved an unwanted comb by
        // 15 Hz. The 120 kHz IF suppressed this mixer image on the LF loop.
        let image_630m = matches!(self.frequency, 473_900..=474_500);
        if matches!(self.mode, Mode::Wfm) || self.frequency < 87_195 || image_80m || image_630m {
            120_000
        } else {
            96_000
        }
    }

    pub const fn filter(&self) -> u16 {
        self.filter_hz[self.mode.index()]
    }

    pub fn set_filter(&mut self, value: u16) -> bool {
        if !self.mode.filters().contains(&value) {
            return false;
        }
        self.filter_hz[self.mode.index()] = value;
        true
    }

    pub fn set_frequency(&mut self, frequency: u32) -> bool {
        if !(MIN_FREQUENCY..=MAX_FREQUENCY).contains(&frequency) {
            return false;
        }
        self.frequency = frequency;
        true
    }

    pub fn set_mode(&mut self, mode: Mode) {
        if self.mode != Mode::Wfm && mode == Mode::Wfm {
            self.frequency = (self.frequency + WFM_TUNING_STEP / 2)
                / WFM_TUNING_STEP
                * WFM_TUNING_STEP;
        }
        self.mode = mode;
    }

    /// Independent stored steps for WFM and the narrowband mode groups.
    pub const fn tuning_step(&self) -> u32 {
        if matches!(self.mode, Mode::Wfm) {
            self.wfm_step
        } else {
            self.steps[self.mode.step_index().unwrap()]
        }
    }

    pub const fn squelch_level(&self)->u8 {self.squelch[self.mode.index()]}
    pub const fn squelch_is_enabled(&self)->bool {self.squelch_enabled[self.mode.index()]}
    pub fn set_squelch_level(&mut self,value:u8) {self.squelch[self.mode.index()]=value.min(100);}
    pub fn set_squelch_enabled(&mut self,value:bool) {self.squelch_enabled[self.mode.index()]=value;}
    pub const fn effective_squelch(&self)->u8 { if self.squelch_is_enabled() {self.squelch_level()} else {0} }

    pub fn audio_agc_mode(&self) -> AudioAgc {
        self.audio_agc.get(self.mode.index()).copied().unwrap_or(AudioAgc::Off)
    }

    pub fn cycle_audio_agc(&mut self) {
        if let Some(profile) = self.audio_agc.get_mut(self.mode.index()) {
            *profile = profile.next();
        }
    }

    pub fn cycle_tuning_step(&mut self) {
        let choices:&[u32]=match self.mode {
            Mode::Wfm=>&[50_000,100_000],
            Mode::Lsb|Mode::Usb=>&[10,100,1_000],
            Mode::Am | Mode::Nfm => &AM_NFM_STEPS,
            Mode::Cw=>return,
        };
        let next=choices.iter().position(|&s|s==self.tuning_step()).map_or(0,|i|(i+1)%choices.len());
        self.set_tuning_step(choices[next]);
    }

    pub fn set_tuning_step(&mut self, step: u32) -> bool {
        if self.mode==Mode::Wfm {
            if [50_000,100_000].contains(&step) {self.wfm_step=step;return true;}
            return false;
        }
        if let Some(index) = self.mode.step_index() {
            let allowed: &[u32] = match self.mode {
                Mode::Am | Mode::Nfm => &AM_NFM_STEPS,
                Mode::Cw => &CW_STEPS,
                _ => &[10, 100, 1_000, 10_000, 100_000],
            };
            if allowed.contains(&step) {
                self.steps[index] = step;
                return true;
            }
        }
        false
    }

    pub fn tune(&mut self, up: bool) {
        let step = self.tuning_step();
        let remainder = self.frequency % step;
        self.frequency = if up {
            self.frequency.saturating_add(step - remainder).min(MAX_FREQUENCY)
        } else {
            let down = if remainder == 0 { step } else { remainder };
            self.frequency.saturating_sub(down).max(MIN_FREQUENCY)
        };
    }
}

impl Mode {
    pub const fn supports_audio_agc(self) -> bool {
        matches!(self, Self::Lsb | Self::Usb | Self::Cw | Self::Am)
    }

    pub const fn step_index(self) -> Option<usize> {
        match self {
            Self::Lsb | Self::Usb => Some(0),
            Self::Cw => Some(1),
            Self::Am => Some(2),
            Self::Nfm => Some(3),
            Self::Wfm => None,
        }
    }
    pub const fn index(self) -> usize {
        match self {
            Self::Lsb => 0,
            Self::Usb => 1,
            Self::Cw => 2,
            Self::Am => 3,
            Self::Nfm => 4,
            Self::Wfm => 5,
        }
    }

    pub const fn filters(self) -> [u16; 3] {
        match self {
            Self::Lsb | Self::Usb => [1800, 2400, 3000],
            Self::Cw => [250, 500, 800],
            Self::Am => [2500, 3500, 4500],
            Self::Nfm => [2200, 2700, 3000],
            Self::Wfm => [8000, 12000, 15000],
        }
    }
}

/// A candidate configuration remains separate until its hardware operation succeeds.
#[derive(Default)]
pub struct Receiver {
    applied: Settings,
    pending: Option<Settings>,
}

impl Receiver {
    pub fn applied(&self) -> Settings {
        self.applied
    }

    pub fn prepare(&mut self, settings: Settings) -> bool {
        if self.pending.is_some()
            || !(MIN_FREQUENCY..=MAX_FREQUENCY).contains(&settings.frequency)
            || ![10, 100, 1_000, 10_000, 100_000].contains(&settings.steps[0])
            || !CW_STEPS.contains(&settings.steps[1])
            || settings.steps[2..].iter().any(|step| !AM_NFM_STEPS.contains(step))
            || ![50_000,100_000].contains(&settings.wfm_step)
            || !crate::lionel_mt63::WIDTHS.contains(&settings.mt63_width)
            || settings.volume > 100
            || settings.squelch.iter().any(|v|*v>100)
            || settings.brightness > 100
            || settings.theme > 4
            || settings.rotation > 4
            || !settings.dcf_station.is_dcf_station()
            || !settings.dsc_channel.is_dsc()
            || settings.rf_input > 3
            || settings.gain_profiles.iter().enumerate().any(|(i,g)| g.rf>if i==2 {15} else {38} || g.if_code>31)
            || settings.lf_attenuator>15 || settings.lf_capacitor>4095
            || !CW_PITCHES.contains(&settings.cw_pitch)
            || ![50, 75].contains(&settings.wfm_deemphasis_us)
        {
            return false;
        }
        for mode in [
            Mode::Lsb,
            Mode::Usb,
            Mode::Cw,
            Mode::Am,
            Mode::Nfm,
            Mode::Wfm,
        ] {
            if !mode.filters().contains(&settings.filter_hz[mode.index()]) {
                return false;
            }
        }
        self.pending = Some(settings);
        true
    }

    pub fn finish(&mut self, success: bool) {
        if let Some(candidate) = self.pending.take()
            && success
        {
            self.applied = candidate;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn auto_routing_and_rebased_edits_keep_each_gain_profile() {
        let mut settings=Settings{rf_input:0,..Default::default()};
        settings.gain_profiles[0].rf=7;settings.gain_profiles[1].rf=19;settings.gain_profiles[2].rf=3;
        for (hz,index,gain) in [(137_000,2,3),(14_200_000,0,7),(98_300_000,1,19)] {
            settings.frequency=hz;assert_eq!(settings.gain_index(),index);assert_eq!(settings.gain().rf,gain);
        }
        let base=settings;let mut hf=base;hf.gain_profiles[0].if_code=11;
        let mut concurrent=base;concurrent.gain_profiles[1].rf=23;
        let rebased=Edit{base,next:hf,relative_frequency:false}.rebase(concurrent);
        assert_eq!(rebased.gain_profiles[0].if_code,11);assert_eq!(rebased.gain_profiles[1].rf,23);
        assert!(can_live_controls(base,hf));assert!(!can_live_controls(base,Settings{frequency:14_200_000,..hf}));
    }

    #[test]
    fn volume_grid_low_steps_and_backlight_operating_range() {
        assert_eq!(volume_step(1, true), 2);
        assert_eq!(volume_step(4, true), 5);
        assert_eq!(volume_step(4, false), 3);
        assert_eq!(volume_step(100, true), 100);
        assert_eq!(volume_step(0, false), 0);
        assert!(VOLUME_LEVELS.windows(2).all(|v| v[0] < v[1]));
        // Board FB network reaches zero current around 65/101 PWM duty.
        for level in 1..=100 { assert!(backlight_compare(level) < 65); }
        assert_eq!(backlight_compare(35), 42);
        assert_eq!(backlight_compare(100), 0);
        assert_eq!(backlight_compare(0), 101);
    }
    #[test]
    fn live_retune_rejects_path_if_and_demodulator_changes() {
        let s = Settings::default();
        let mut n = s; n.frequency += 50_000;
        assert!(can_live_retune(s, n));
        n.mode = Mode::Usb; assert!(!can_live_retune(s, n));
        let s = Settings { frequency: 1_999_000, mode: Mode::Usb, ..s };
        let n = Settings { frequency: 2_001_000, ..s };
        assert!(!can_live_retune(s, n));
        let s = Settings { frequency: 80_000, ..s };
        assert!(!can_live_retune(s, Settings { frequency: 90_000, ..s }));
    }

    #[test]
    fn tuning_is_bounded_and_rejects_invalid_entry() {
        let mut state = Settings::default();
        assert!(!state.set_frequency(MIN_FREQUENCY - 1));
        assert_eq!(state.frequency, 98_300_000);
        assert!(state.set_frequency(MAX_FREQUENCY));
        state.tune(true);
        assert_eq!(state.frequency, MAX_FREQUENCY);
        assert!(state.set_frequency(MIN_FREQUENCY));
        state.tune(false);
        assert_eq!(state.frequency, MIN_FREQUENCY);
    }

    #[test]
    fn manual_steps_snap_in_the_requested_direction_then_follow_the_grid() {
        for (mode, step, entered, lower, upper) in [
            (Mode::Cw, 10, 7_074_003, 7_074_000, 7_074_010),
            (Mode::Usb, 100, 7_074_065, 7_074_000, 7_074_100),
            (Mode::Nfm, 1_000, 5_991_345, 5_991_000, 5_992_000),
            (Mode::Am, 5_000, 5_991_000, 5_990_000, 5_995_000),
            (Mode::Nfm, 5_000, 145_612_500, 145_610_000, 145_615_000),
            (Mode::Am, 10_000, 5_991_000, 5_990_000, 6_000_000),
            (Mode::Wfm, 50_000, 98_325_000, 98_300_000, 98_350_000),
            (Mode::Wfm, 100_000, 98_350_000, 98_300_000, 98_400_000),
        ] {
            let mut settings = Settings { mode: Mode::Usb, ..Settings::default() };
            if mode == Mode::Wfm {
                settings.set_mode(mode);
                assert!(settings.set_frequency(entered));
            } else {
                assert!(settings.set_frequency(entered));
                settings.set_mode(mode);
            }
            assert!(settings.set_tuning_step(step));
            assert_eq!(settings.frequency, entered);
            let mut down = settings;
            settings.tune(true);
            down.tune(false);
            assert_eq!((down.frequency, settings.frequency), (lower, upper));
            settings.tune(true);
            down.tune(false);
            assert_eq!((down.frequency, settings.frequency), (lower - step, upper + step));
        }
    }

    #[test]
    fn profiles_follow_mode_bandwidth() {
        assert_eq!(Mode::Usb.profile().iq_rate, 24_000);
        assert_eq!(Mode::Cw.profile().bandwidth, 5_000);
        assert_eq!(Mode::Wfm.profile().iq_rate, 480_000);
    }

    #[test]
    fn every_mode_maps_to_an_accepted_radio_configuration() {
        let mut settings = Settings::default();
        for mode in [
            Mode::Lsb,
            Mode::Usb,
            Mode::Cw,
            Mode::Am,
            Mode::Nfm,
            Mode::Wfm,
        ] {
            settings.mode = mode;
            let config = settings.radio_config().unwrap();
            assert_eq!(config.rate, mode.profile().iq_rate);
            assert_eq!(config.bandwidth, mode.profile().bandwidth);
            assert_eq!(
                settings.if_frequency(),
                if mode == Mode::Wfm { 120_000 } else { 96_000 }
            );
        }
    }

    #[test]
    fn local_display_and_volume_edits_do_not_restart_rf() {
        let current = Settings {
            mode: Mode::Usb,
            ..Settings::default()
        };
        let mut next = current;
        next.volume = 80;
        next.brightness = 35;
        next.muted = true;
        next.steps[0] = 1000;
        assert!(!requires_rf_restart(current, next, true));
        assert!(requires_rf_restart(current, next, false));
        next.frequency += 1;
        assert!(requires_rf_restart(current, next, true));
        next = current;
        next.mode = Mode::Wfm;
        assert!(requires_rf_restart(current, next, true));
        next = current;
        assert!(next.set_filter(1800));
        assert!(requires_rf_restart(current, next, true));
    }

    #[test]
    fn rf_and_if_controls_are_independent_and_default_to_hf_with_automatic_gain() {
        let s = Settings::default();
        let controls = s.controls();
        assert_eq!(controls.input, crate::controls::RfInput::Hf);
        assert!(controls.rf_auto && controls.if_auto);
        let mut next=s;next.gain_mut().rf_auto=false;next.gain_mut().rf=10;
        assert!(!next.controls().rf_auto && next.controls().if_auto);
        assert_eq!(next.controls().rf_gain, 10);
        assert!(requires_rf_restart(s, next, true));
        let mut next=Settings{rf_input:3,..s};next.gain_mut().if_auto=false;next.gain_mut().if_code=12;
        assert!(next.controls().rf_auto && !next.controls().if_auto);
        assert_eq!(next.controls().input, crate::controls::RfInput::Vhf);
        assert!(requires_rf_restart(s, next, true));
    }

    #[test]
    fn local_edits_are_identifiable_even_when_the_radio_needs_recovery() {
        let current = Settings::default();
        for next in [
            Settings {
                brightness: 35,
                ..current
            },
            Settings {
                steps: [10_000, 10, 1_000, 1_000],
                ..current
            },
            Settings {
                volume: 20,
                ..current
            },
            Settings {
                muted: true,
                ..current
            },
        ] {
            assert!(!requires_rf_restart(current, next, true));
            assert!(requires_rf_restart(current, next, false));
        }
        let next = Settings {
            frequency: current.frequency + 100,
            ..current
        };
        assert!(requires_rf_restart(current, next, true));
    }

    #[test]
    fn rf_commit_requires_running_capture_but_local_edit_does_not() {
        assert!(!capture_ready_for_edit(true, false));
        assert!(capture_ready_for_edit(true, true));
        assert!(capture_ready_for_edit(false, false));
        assert!(capture_ready_for_edit(false, true));
    }

    #[test]
    fn request_priority_alternates_under_sustained_contention() {
        let mut fairness = RequestFairness::default();
        for index in 0..100 {
            let ui_selected = fairness.prefer_ui(); // both sources ready
            assert_eq!(ui_selected, index % 2 == 1);
            fairness.served(ui_selected);
        }
        // A lone UI request also makes the next contested choice favor CAT.
        fairness.served(true);
        assert!(!fairness.prefer_ui());
        fairness.served(false);
        assert!(fairness.prefer_ui());
    }

    #[test]
    fn fair_selection_preserves_both_async_request_streams() {
        use embassy_futures::select::Either;
        use futures::{StreamExt, channel::mpsc::unbounded, executor::block_on};
        let (cat_tx, mut cat_rx) = unbounded();
        let (ui_tx, mut ui_rx) = unbounded();
        for value in 0..50_u32 {
            cat_tx.unbounded_send(value).unwrap();
            ui_tx.unbounded_send(value).unwrap();
        }
        block_on(async {
            let mut fairness = RequestFairness::default();
            let (mut cat_count, mut ui_count) = (0, 0);
            for index in 0..100 {
                match select_fair(cat_rx.next(), ui_rx.next(), fairness.prefer_ui()).await {
                    Either::First(Some(value)) => {
                        assert_eq!(index % 2, 0);
                        assert_eq!(value, cat_count);
                        cat_count += 1;
                        fairness.served(false);
                    }
                    Either::Second(Some(value)) => {
                        assert_eq!(index % 2, 1);
                        assert_eq!(value, ui_count);
                        ui_count += 1;
                        fairness.served(true);
                    }
                    _ => panic!("unexpected closed request stream"),
                }
            }
            assert_eq!((cat_count, ui_count), (50, 50));
        });
    }

    #[test]
    fn every_mode_has_a_valid_pll_across_low_frequency_if_boundary() {
        for mode in [
            Mode::Lsb,
            Mode::Usb,
            Mode::Cw,
            Mode::Am,
            Mode::Nfm,
            Mode::Wfm,
        ] {
            for frequency in [
                70_000,
                87_194,
                87_195,
                87_196,
                1_999_999,
                2_000_000,
                130_000_000,
            ] {
                let settings = Settings {
                    mode,
                    frequency,
                    ..Settings::default()
                };
                assert!(
                    Receiver::default().prepare(settings),
                    "{mode:?} {frequency}"
                );
                assert!(
                    crate::rx_pll::plan(frequency, frequency >= 2_000_000, settings.if_frequency())
                        .is_ok(),
                    "{mode:?} {frequency}"
                );
            }
        }
        let mut narrow = Settings {
            frequency: 87_194,
            mode: Mode::Usb,
            ..Settings::default()
        };
        assert_eq!(narrow.if_frequency(), 120_000);
        narrow.frequency += 1;
        assert_eq!(narrow.if_frequency(), 96_000);
    }

    #[test]
    fn lf_image_avoidance_preserves_efr_tuning() {
        let settings = |frequency| Settings { frequency, mode: Mode::Usb, ..Settings::default() };
        for (hz, expected_if) in [
            (135_599, 96_000), (135_600, 120_000), (136_000, 120_000),
            (136_200, 120_000), (136_201, 96_000), (137_830, 96_000),
            (473_899, 96_000), (473_900, 120_000), (474_200, 120_000),
            (474_500, 120_000), (474_501, 96_000),
        ] {
            let state = settings(hz);
            assert_eq!(state.if_frequency(), expected_if);
            assert!(crate::rx_pll::plan(hz, false, state.if_frequency()).is_ok());
        }
        assert!(!can_live_retune(settings(136_200), settings(136_201)));
        assert!(can_live_retune(settings(136_000), settings(136_100)));
        assert!(!can_live_retune(settings(473_899), settings(473_900)));
        assert!(can_live_retune(settings(474_200), settings(474_201)));
        assert!(!can_live_retune(settings(474_500), settings(474_501)));
    }

    #[test]
    fn wfm_step_has_its_own_value_and_narrow_step_is_preserved() {
        let mut settings = Settings {
            mode: Mode::Wfm,
            frequency: 65_800_000,
            steps: [1_000, 10, 1_000, 1_000],
            ..Settings::default()
        };
        assert_eq!(settings.tuning_step(), 100_000);
        settings.tune(true);
        assert_eq!(settings.frequency, 65_900_000);
        settings.tune(false);
        assert_eq!(settings.frequency, 65_800_000);
        settings.mode = Mode::Usb;
        assert_eq!(settings.tuning_step(), 1_000);
        settings.tune(true);
        assert_eq!(settings.frequency, 65_801_000);

        // A pending step edit from the panel must not change the stored
        // narrowband step after CAT has switched the receiver to WFM.
        let base = settings;
        let mut next = base;
        next.steps[0] = 10_000;
        let current = Settings {
            mode: Mode::Wfm,
            ..base
        };
        let rebased = Edit {
            base,
            next,
            relative_frequency: false,
        }
        .rebase(current);
        assert_eq!(rebased.steps[0], 1_000);
        assert_eq!(rebased.tuning_step(), 100_000);
    }

    #[test]
    fn tuning_steps_follow_mode_groups_and_remember_changes() {
        let mut s = Settings::default();
        for (mode, expected) in [
            (Mode::Usb, 100),
            (Mode::Lsb, 100),
            (Mode::Cw, 10),
            (Mode::Am, 1_000),
            (Mode::Nfm, 1_000),
            (Mode::Wfm, 100_000),
        ] {
            s.mode = mode;
            assert_eq!(s.tuning_step(), expected);
        }
        s.mode = Mode::Usb;
        assert!(s.set_tuning_step(10_000));
        s.mode = Mode::Lsb;
        assert_eq!(s.tuning_step(), 10_000);
        s.mode = Mode::Cw;
        assert!(s.set_tuning_step(100));
        for invalid in [10_000, 100_000] {
            assert!(!s.set_tuning_step(invalid));
            let mut candidate = s;
            candidate.steps[1] = invalid;
            assert!(!Receiver::default().prepare(candidate));
        }
        s.mode = Mode::Am;
        assert!(!s.set_tuning_step(100));
        assert!(s.set_tuning_step(10_000));
        s.mode = Mode::Nfm;
        assert_eq!(s.tuning_step(), 1_000);
        assert!(!s.set_tuning_step(100));
        assert!(s.set_tuning_step(10_000));
        s.mode = Mode::Wfm;
        assert!(!s.set_tuning_step(10));
        s.mode = Mode::Cw;
        assert_eq!(s.tuning_step(), 100);
        s.mode = Mode::Am;
        assert_eq!(s.tuning_step(), 10_000);
    }

    #[test]
    fn oirt_frequencies_accept_the_full_wfm_radio_profile() {
        for frequency in [65_800_000, 69_500_000, 74_000_000] {
            let settings = Settings {
                mode: Mode::Wfm,
                frequency,
                ..Settings::default()
            };
            assert!(Receiver::default().prepare(settings));
            let config = settings.radio_config().unwrap();
            assert_eq!(
                (config.frequency, config.bandwidth, config.rate),
                (frequency, 200_000, 480_000)
            );
            assert!(crate::rx_pll::plan(frequency, true, settings.if_frequency()).is_ok());
        }
    }

    #[test]
    fn frequency_entry_uses_exact_hertz_and_checks_bounds() {
        assert_eq!(parse_mhz("14.200049"), Some(14_200_049));
        assert_eq!(parse_mhz("0.07"), Some(70_000));
        assert_eq!(parse_mhz("130"), Some(130_000_000));
        assert_eq!(parse_mhz("174.050001"), Some(174_050_001));
        assert_eq!(parse_mhz("525"), Some(MAX_FREQUENCY));
        for invalid in [
            "",
            ".1",
            "0.069999",
            "525.000001",
            "1.0000001",
            "1.2.3",
            "-1",
        ] {
            assert_eq!(parse_mhz(invalid), None);
        }
    }

    #[test]
    fn dial_format_and_battery_thresholds_are_consistent() {
        assert_eq!(frequency_label(70_000), "000.070 000");
        assert_eq!(frequency_label(14_200_001), "014.200 001");
        assert_eq!(frequency_label(130_000_000), "130.000 000");
        for (mv, bars) in [
            (3300, 0),
            (3400, 1),
            (3700, 2),
            (3900, 3),
            (4100, 4),
            (4200, 4),
        ] {
            assert_eq!(battery_bars(mv), bars);
        }
    }

    #[test]
    fn failed_apply_preserves_state_and_filters_are_mode_specific() {
        let mut receiver = Receiver::default();
        let mut candidate = receiver.applied();
        candidate.mode = Mode::Cw;
        assert!(candidate.set_filter(250));
        assert!(!candidate.set_filter(2400));
        assert!(receiver.prepare(candidate));
        assert!(!receiver.prepare(candidate));
        receiver.finish(false);
        assert_eq!(receiver.applied().mode, Mode::Wfm);
        assert!(receiver.prepare(candidate));
        receiver.finish(true);
        assert_eq!(receiver.applied().filter(), 250);
        candidate.mode = Mode::Usb;
        assert_eq!(candidate.filter(), 2400);
    }

    #[test]
    fn entering_wfm_rounds_the_current_dial_and_leaving_keeps_it() {
        let base = Settings { mode: Mode::Lsb, frequency: 98_269_780, ..Settings::default() };
        let mut wfm = base;
        wfm.set_mode(Mode::Wfm);
        assert_eq!(wfm.frequency, 98_300_000);
        wfm.set_mode(Mode::Usb);
        assert_eq!(wfm.frequency, 98_300_000);

        let mut next = base;
        next.set_mode(Mode::Wfm);
        let current = Settings { frequency: 88_049_999, ..base };
        let edit = Edit { base, next, relative_frequency: false };
        assert_eq!(edit.rebase(current).frequency, 88_000_000);

        for (before, rounded) in [(MIN_FREQUENCY, 100_000), (99_950_000, 100_000_000),
            (MAX_FREQUENCY, MAX_FREQUENCY)]
        {
            let mut settings = Settings { frequency: before, ..base };
            settings.set_mode(Mode::Wfm);
            assert_eq!(settings.frequency, rounded);
        }
        next.set_frequency(98_250_000);
        next.set_mode(Mode::Wfm);
        assert_eq!(next.frequency, 98_250_000);
    }

    #[test]
    fn touch_edits_rebase_on_latest_cat_frequency() {
        let base = Settings {
            mode: Mode::Usb,
            ..Settings::default()
        };
        let mut mode_edit = base;
        mode_edit.mode = Mode::Cw;
        let mut current = base;
        current.frequency = 7_074_000;
        let edit = Edit {
            base,
            next: mode_edit,
            relative_frequency: false,
        };
        assert_eq!(edit.rebase(current).frequency, 7_074_000);
        let mut step_edit = base;
        step_edit.tune(true);
        let edit = Edit {
            base,
            next: step_edit,
            relative_frequency: true,
        };
        assert_eq!(edit.rebase(current).frequency, 7_074_100);
        let mut direct_entry = base;
        direct_entry.frequency = 3_600_000;
        let edit = Edit {
            base,
            next: direct_entry,
            relative_frequency: false,
        };
        assert_eq!(edit.rebase(current).frequency, 3_600_000);
    }
}
