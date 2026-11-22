//! Receiver settings and sample-rate profiles for the Lionel front panel.

pub const MIN_FREQUENCY: u32 = 70_000;
pub const MAX_FREQUENCY: u32 = 130_000_000;
pub const WFM_TUNING_STEP: u32 = 50_000;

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
        if self.base.frequency != self.next.frequency {
            if self.relative_frequency {
                current.tune(self.next.frequency > self.base.frequency);
            } else {
                current.frequency = self.next.frequency;
            }
        }
        if self.base.mode != self.next.mode {
            current.mode = self.next.mode;
        }
        for i in 0..current.steps.len() {
            if self.base.steps[i] != self.next.steps[i] && current.mode.step_index() == Some(i) {
                current.steps[i] = self.next.steps[i];
            }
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
        if self.base.squelch != self.next.squelch {
            current.squelch = self.next.squelch;
        }
        if self.base.cw_pitch != self.next.cw_pitch {
            current.cw_pitch = self.next.cw_pitch;
        }
        if self.base.wfm_deemphasis_us != self.next.wfm_deemphasis_us {
            current.wfm_deemphasis_us = self.next.wfm_deemphasis_us;
        }
        if self.base.rotation != self.next.rotation {
            current.rotation = self.next.rotation;
        }
        if self.base.theme != self.next.theme {
            current.theme = self.next.theme;
        }
        if self.base.rf_input != self.next.rf_input {
            current.rf_input = self.next.rf_input;
        }
        if self.base.rf_auto != self.next.rf_auto {
            current.rf_auto = self.next.rf_auto;
        }
        if self.base.if_auto != self.next.if_auto {
            current.if_auto = self.next.if_auto;
        }
        if self.base.rf_gain != self.next.rf_gain {
            current.rf_gain = self.next.rf_gain;
        }
        if self.base.if_gain != self.next.if_gain {
            current.if_gain = self.next.if_gain;
        }
        if self.base.lf_gain != self.next.lf_gain {
            current.lf_gain = self.next.lf_gain;
        }
        for index in 0..current.filter_hz.len() {
            if self.base.filter_hz[index] != self.next.filter_hz[index] {
                current.filter_hz[index] = self.next.filter_hz[index];
            }
        }
        current
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Settings {
    pub frequency: u32,
    pub mode: Mode,
    pub steps: [u32; 4],
    pub volume: u8,
    pub brightness: u8,
    pub muted: bool,
    pub squelch: u8,
    pub cw_pitch: u16,
    pub wfm_deemphasis_us: u8,
    pub rotation: u8,
    pub theme: u8,
    pub rf_input: u8,
    pub rf_auto: bool,
    pub if_auto: bool,
    pub rf_gain: u8,
    pub if_gain: u8,
    pub lf_gain: u8,
    pub filter_hz: [u16; 6],
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            frequency: 14_200_000,
            mode: Mode::Usb,
            steps: [100, 10, 1_000, 1_000],
            volume: 55,
            brightness: 100,
            muted: false,
            squelch: 0,
            cw_pitch: 700,
            wfm_deemphasis_us: 50,
            rotation: 0,
            theme: 0,
            rf_input: 2,
            rf_auto: true,
            if_auto: true,
            rf_gain: 38,
            if_gain: 31,
            lf_gain: 15,
            filter_hz: [2400, 2400, 500, 3500, 2700, 12000],
        }
    }
}

/// True when an edit requires a muted RF/DSP stream transition.
pub fn requires_rf_restart(current: Settings, next: Settings, initialized: bool) -> bool {
    !initialized
        || current.frequency != next.frequency
        || current.mode != next.mode
        || current.filter() != next.filter()
        || current.cw_pitch != next.cw_pitch
        || current.squelch != next.squelch
        || current.wfm_deemphasis_us != next.wfm_deemphasis_us
        || current.rf_input != next.rf_input
        || current.rf_auto != next.rf_auto
        || current.if_auto != next.if_auto
        || current.rf_gain != next.rf_gain
        || current.if_gain != next.if_gain
        || current.lf_gain != next.lf_gain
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
    pub fn controls(&self) -> crate::controls::Controls {
        crate::controls::Controls {
            input: crate::controls::RfInput::parse(self.rf_input)
                .unwrap_or(crate::controls::RfInput::Hf),
            rf_auto: self.rf_auto,
            if_auto: self.if_auto,
            rf_gain: self.rf_gain,
            if_gain: self.if_gain,
            lf_gain: self.lf_gain,
            ..Default::default()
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
            flags: crate::EXPERIMENTAL_RF | crate::UNQUALIFIED_RATE,
        }
        .validate()
    }

    pub const fn if_frequency(&self) -> u32 {
        // With the 96 kHz high-side IF, the minimum LO allowed by the
        // 11-bit PLL divider is 183195 Hz. Use the 120 kHz IF below that
        // crossover so the full 70 kHz advertised dial range is tunable.
        if matches!(self.mode, Mode::Wfm) || self.frequency < 87_195 {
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

    /// WFM always uses 50 kHz; the stored step is retained for other modes.
    pub const fn tuning_step(&self) -> u32 {
        if matches!(self.mode, Mode::Wfm) {
            WFM_TUNING_STEP
        } else {
            self.steps[self.mode.step_index().unwrap()]
        }
    }

    pub fn set_tuning_step(&mut self, step: u32) -> bool {
        if let Some(index) = self.mode.step_index() {
            if [10, 100, 1_000, 10_000, 100_000].contains(&step) {
                self.steps[index] = step;
                return true;
            }
        }
        false
    }

    pub fn tune(&mut self, up: bool) {
        let step = self.tuning_step();
        self.frequency = if up {
            self.frequency.saturating_add(step).min(MAX_FREQUENCY)
        } else {
            self.frequency.saturating_sub(step).max(MIN_FREQUENCY)
        };
    }
}

impl Mode {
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
            || settings
                .steps
                .iter()
                .any(|step| ![10, 100, 1_000, 10_000, 100_000].contains(step))
            || settings.volume > 100
            || settings.squelch > 100
            || settings.brightness > 100
            || settings.theme > 4
            || settings.rotation > 4
            || settings.rf_input > 3
            || settings.rf_gain > 38
            || settings.if_gain > 31
            || settings.lf_gain > 15
            || ![500, 700, 900].contains(&settings.cw_pitch)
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
    fn tuning_is_bounded_and_rejects_invalid_entry() {
        let mut state = Settings::default();
        assert!(!state.set_frequency(MIN_FREQUENCY - 1));
        assert_eq!(state.frequency, 14_200_000);
        assert!(state.set_frequency(MAX_FREQUENCY));
        state.tune(true);
        assert_eq!(state.frequency, MAX_FREQUENCY);
        assert!(state.set_frequency(MIN_FREQUENCY));
        state.tune(false);
        assert_eq!(state.frequency, MIN_FREQUENCY);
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
        let current = Settings::default();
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
    fn rf_and_if_controls_are_independent_and_default_to_hf_auto() {
        let s = Settings::default();
        let controls = s.controls();
        assert_eq!(controls.input, crate::controls::RfInput::Hf);
        assert!(controls.rf_auto && controls.if_auto);
        let next = Settings {
            rf_auto: false,
            rf_gain: 10,
            ..s
        };
        assert!(!next.controls().rf_auto && next.controls().if_auto);
        assert_eq!(next.controls().rf_gain, 10);
        assert!(requires_rf_restart(s, next, true));
        let next = Settings {
            if_auto: false,
            if_gain: 12,
            rf_input: 3,
            ..s
        };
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
            ..Settings::default()
        };
        assert_eq!(narrow.if_frequency(), 120_000);
        narrow.frequency += 1;
        assert_eq!(narrow.if_frequency(), 96_000);
    }

    #[test]
    fn wfm_step_is_fixed_and_narrow_step_is_preserved() {
        let mut settings = Settings {
            mode: Mode::Wfm,
            frequency: 65_800_000,
            steps: [1_000, 10, 1_000, 1_000],
            ..Settings::default()
        };
        assert_eq!(settings.tuning_step(), 50_000);
        settings.tune(true);
        assert_eq!(settings.frequency, 65_850_000);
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
        assert_eq!(rebased.tuning_step(), 50_000);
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
            (Mode::Wfm, 50_000),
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
        s.mode = Mode::Am;
        assert!(s.set_tuning_step(10));
        s.mode = Mode::Nfm;
        assert_eq!(s.tuning_step(), 1_000);
        s.mode = Mode::Wfm;
        assert!(!s.set_tuning_step(10));
        s.mode = Mode::Cw;
        assert_eq!(s.tuning_step(), 100);
        s.mode = Mode::Am;
        assert_eq!(s.tuning_step(), 10);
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
        for invalid in [
            "",
            ".1",
            "0.069999",
            "130.000001",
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
        assert_eq!(receiver.applied().mode, Mode::Usb);
        assert!(receiver.prepare(candidate));
        receiver.finish(true);
        assert_eq!(receiver.applied().filter(), 250);
        candidate.mode = Mode::Usb;
        assert_eq!(candidate.filter(), 2400);
    }

    #[test]
    fn touch_edits_rebase_on_latest_cat_frequency() {
        let base = Settings::default();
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
