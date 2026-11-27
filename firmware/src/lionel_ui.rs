//! Shared front-panel hit testing and drawing.
use embedded_graphics::{
    image::{Image, ImageRawBE},
    mono_font::{MonoTextStyle, ascii::FONT_10X20},
    pixelcolor::{Rgb565, raw::RawU16},
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::Text,
};

use crate::lionel::{Mode, Settings, parse_mhz};
use crate::lionel_presets::{self, Preset};
use core::fmt::Write;
use heapless::String;

pub const FREQUENCY_KEYS: [&str; 12] = ["1", "2", "3", "4", "5", "<", "6", "7", "8", "9", "0", "."];
pub const HORIZONTAL_FREQUENCY_KEYS: [usize; 12] = [0, 2, 4, 7, 9, 11, 1, 3, 6, 8, 10, 5];
pub fn frequency_key_point(index:usize)->(u16,u16) {
    let visual=HORIZONTAL_FREQUENCY_KEYS.iter().position(|&i|i==index).unwrap();
    (128+(visual%6) as u16*85+35,(visual/6) as u16*86+40)
}
pub const PORTRAIT_FREQUENCY_KEYS: [usize; 12] = [0, 1, 2, 3, 4, 6, 7, 8, 9, 11, 10, 5];
pub(crate) const CW_PITCH_LABELS: [&str; 6] = ["500 Hz", "600 Hz", "700 Hz", "850 Hz", "900 Hz", ""];

pub(crate) fn filter_mode_label(settings: &Settings) -> String<16> {
    let mode = ["LSB", "USB", "CW", settings.am_detector.mode_label(), "NFM", "WFM"];
    let mut label = String::new();
    let _ = write!(label, "{} FILTER", mode[settings.mode.index()]);
    label
}

const PRESETS_PER_PAGE: usize = 4;
pub(crate) const ACCENT:Rgb565=Rgb565::new(18,60,24);
pub(crate) const DIM:Rgb565=Rgb565::new(12,30,16);

pub(crate) const AUDIO_SQUELCH: u8 = 15;
pub(crate) const AUDIO_AGC: u8 = 17;
pub(crate) const AUDIO_COMPACT_SQUELCH: u8 = 18;
const AUDIO_SQUELCH_BOUNDS: Rectangle = Rectangle::new(Point::new(144, 88), Size::new(140, 72));
const AUDIO_AGC_BOUNDS: Rectangle = Rectangle::new(Point::new(144, 88), Size::new(68, 72));
const AUDIO_COMPACT_SQUELCH_BOUNDS: Rectangle =
    Rectangle::new(Point::new(216, 88), Size::new(68, 72));

/// Translate the shared renderer's semantic colors for the selected theme.
pub struct ThemeTarget<'a, D> {
    target: &'a mut D,
    palette: [Rgb565; 5],
}
impl<'a, D> ThemeTarget<'a, D> {
    pub fn new(target: &'a mut D, theme: u8) -> Self {
        let palette = match theme {
            1 => [
                Rgb565::new(2, 4, 2),
                Rgb565::new(6, 10, 4),
                Rgb565::new(31, 47, 8),
                Rgb565::new(31, 59, 24),
                Rgb565::new(16,29,10),
            ],
            2 => [
                Rgb565::new(0, 6, 10),
                Rgb565::new(2, 15, 18),
                Rgb565::new(4, 52, 30),
                Rgb565::new(28, 61, 31),
                Rgb565::new(12,34,19),
            ],
            3 => [
                Rgb565::new(4, 2, 3),
                Rgb565::new(9, 8, 8),
                Rgb565::new(31, 34, 19),
                Rgb565::new(31, 58, 29),
                Rgb565::new(18,27,15),
            ],
            4 => [
                Rgb565::new(29, 60, 29),
                Rgb565::new(25, 55, 26),
                Rgb565::new(0, 28, 12),
                Rgb565::new(2, 11, 7),
                Rgb565::new(18,40,19),
            ],
            _ => [
                Rgb565::new(1, 6, 6),
                Rgb565::new(3, 13, 10),
                Rgb565::new(18, 60, 24),
                Rgb565::WHITE,
                DIM,
            ],
        };
        Self { target, palette }
    }
    fn color(&self, c: Rgb565) -> Rgb565 {
        Self::translate(self.palette, c)
    }
    #[inline(always)]
    fn translate(palette: [Rgb565; 5], c: Rgb565) -> Rgb565 {
        if c == Rgb565::new(1, 6, 6) {
            palette[0]
        } else if c == Rgb565::new(3, 13, 10) {
            palette[1]
        } else if c == Rgb565::new(18, 60, 24) {
            palette[2]
        } else if c == DIM {
            palette[4]
        } else if c == Rgb565::WHITE {
            palette[3]
        } else {
            c
        }
    }
}
impl<D: DrawTarget<Color = Rgb565>> OriginDimensions for ThemeTarget<'_, D> {
    fn size(&self) -> Size {
        self.target.bounding_box().size
    }
}
impl<D: DrawTarget<Color = Rgb565>> DrawTarget for ThemeTarget<'_, D> {
    type Color = Rgb565;
    type Error = D::Error;
    fn draw_iter<I: IntoIterator<Item = Pixel<Rgb565>>>(
        &mut self,
        pixels: I,
    ) -> Result<(), Self::Error> {
        let palette = self.palette;
        self.target.draw_iter(pixels.into_iter().map(|Pixel(p, c)| {
            Pixel(p, Self::translate(palette, c))
        }))
    }
    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Self::Error> {
        let color = self.color(color);
        self.target.fill_solid(area, color)
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Screen {
    #[default]
    Home,
    Mode,
    More,
    Decoders,
    DecodersMore,
    DecodersExtra,
    Decoder,
    DecoderPresets,
    Drm,
    DrmServices,
    DrmJournaline,
    Filter,
    Gain,
    SettingsMore,
    DeviceInfo = 15, // Keep screen IDs stable for bench traces.
    RfInput,
    Step,
    Audio,
    Settings,
    Brightness,
    Deemphasis,
    Rotation,
    Theme,
    Time,
    Splash,
    Frequency,
    CwPitch,
    Squelch,
    LfAntenna,
    FmAnalysis,
    RdsDetails,
    DrmSpectrum,
    DrmTestInfo,
    StationDecoder,
    DecoderStations,
}

impl Screen {
    pub const fn is_drm_playback(self) -> bool {
        matches!(self, Self::Drm | Self::DrmServices | Self::DrmJournaline)
    }

    pub const fn has_playback_controls(self) -> bool {
        self.is_drm_playback() || matches!(self, Self::StationDecoder)
    }
}

#[derive(Clone, Copy, Default)]
pub struct DeviceInfo {
    pub cpu_serial: Option<&'static str>,
    pub flash_bytes: Option<u32>,
    pub psram_bytes: Option<u32>,
}

#[derive(Default)]
pub struct Panel {
    pub screen: Screen,
    pub decoder: Option<crate::lionel_decoder::DecoderKind>,
    pub decoder_text: String<96>,
    pub decoder_page: u8,
    pub decoder_page_count: u8,
    preset_page: usize,
    preset_request: Option<Preset>,
    preset_failed: bool,
    pub drm_available: bool,
    pub drm: crate::lionel_drm::Status,
    pub fm_report: Option<crate::lionel_analyzer::FmReport>,
    pub(crate) fm_test: u8,
    rds_from_fm: bool,
    pub spectrum: Option<crate::lionel_analyzer::Spectrum>,
    pub(crate) spectrum_e: bool,
    pub scan_stage: crate::lionel_drm::ScanStage,
    pub(crate) scan_service: usize,
    pub drm_service: Option<u8>,
    pub drm_channel: crate::lionel_drm::Channel,
    pub drm_page: u16,
    pub drm_offset: u16,
    pressed: Option<(Screen, u8)>,
    inside_pressed: bool,
    entry: String<10>,
    saving: bool,
    save_result: Option<bool>,
    saved_settings: Option<Settings>,
    pub clock: Option<crate::lionel_rtc::Time>,
    pub battery_mv: Option<u16>,
    pub device_info: DeviceInfo,
    pub charging: Option<bool>,
    pub orientation: u8,
    pub meter: u8,
    pub rssi_q4: Option<i16>,
    pub quick_muted: bool,
    pub squelched:bool,
    pub battery_bars:Option<u8>,
    pub recording: bool,
    pub ready: bool,
    pub seeking: bool,
    time_action: Option<crate::lionel_rtc::Action>,
}

impl Panel {
    pub fn update_station_scan(
        &mut self,
        stage: crate::lionel_drm::ScanStage,
        status: crate::lionel_drm::Status,
    ) -> bool {
        use crate::lionel_drm::ScanStage;
        let selection = self.drm.services.get(self.scan_service)
            .and_then(|selected| status.services.iter().position(|service| {
                match (selected.service_id, service.service_id) {
                    (Some(a), Some(b)) => a == b,
                    _ => selected.id == service.id,
                }
            }));
        let keep_previous = !self.drm.services.is_empty()
            && (stage == ScanStage::Decoding || status.services.is_empty()
                || stage == ScanStage::Partial
                    && (status.services.len() < self.drm.services.len() || selection.is_none()));
        let stage = if keep_previous && status.services.is_empty() && stage != ScanStage::Decoding {
            ScanStage::NoNewInfo
        } else {
            stage
        };
        let changed = self.scan_stage != stage;
        self.scan_stage = stage;
        if keep_previous || self.drm == status {
            return changed;
        }
        self.scan_service = selection.unwrap_or(0);
        self.drm = status;
        true
    }

    pub fn active_decoder(&self) -> Option<crate::lionel_decoder::DecoderKind> {
        use crate::lionel_decoder::DecoderKind;
        match self.screen {
            Screen::Decoder | Screen::DecoderPresets | Screen::RdsDetails
            | Screen::StationDecoder | Screen::DecoderStations => self.decoder,
            Screen::FmAnalysis => Some(DecoderKind::FmAnalysis),
            Screen::DrmSpectrum => Some(if self.spectrum_e {
                DecoderKind::DrmSpectrumE
            } else {
                DecoderKind::DrmSpectrumB
            }),
            Screen::DrmTestInfo => Some(if self.spectrum_e {
                DecoderKind::DrmInfoE
            } else {
                DecoderKind::DrmInfoB
            }),
            Screen::Drm | Screen::DrmServices | Screen::DrmJournaline => {
                self.decoder.or(Some(crate::lionel_decoder::DecoderKind::DrmHf))
            }
            _ => None,
        }
    }

    fn open_rds_details(&mut self, from_fm: bool) {
        self.decoder = Some(crate::lionel_decoder::DecoderKind::Rds);
        self.decoder_page = 0;
        self.decoder_page_count = crate::lionel_rds::PAGE_COUNT;
        self.decoder_text.clear();
        let _ = self.decoder_text.push_str("SEARCHING RDS");
        self.rds_from_fm = from_fm;
        self.screen = Screen::RdsDetails;
    }

    fn open_station(&mut self, station: crate::lionel_decoder::DecoderKind) {
        if self.decoder != Some(station) {
            self.decoder = Some(station);
            self.decoder_page = 0;
            self.decoder_page_count = 1;
            self.decoder_text = crate::lionel_decoder::DecoderResult::placeholder(0, station).text;
        }
        self.screen = Screen::StationDecoder;
    }

    pub(crate) fn decoder_presets(&self) -> &'static [Preset] {
        self.decoder.map_or(&[], lionel_presets::for_decoder)
    }

    pub fn take_preset(&mut self) -> Option<Preset> {
        self.preset_request.take()
    }

    pub fn preset_completed(&mut self, success: bool) {
        self.preset_failed = !success;
        if success {
            self.screen = Screen::Decoder;
        }
    }

    pub(crate) fn pressed_key(&self) -> Option<u8> {
        self.inside_pressed.then(|| self.captured_key()).flatten()
    }

    pub(crate) fn captured_key(&self) -> Option<u8> {
        self.pressed
            .filter(|(screen, _)| *screen == self.screen)
            .map(|(_, key)| key)
    }

    pub(crate) fn slider_captured(&self) -> bool {
        matches!(self.screen, Screen::Audio | Screen::Squelch | Screen::Gain | Screen::LfAntenna)
            && matches!(self.captured_key(), Some(14 | 16))
    }
    pub fn drm_volume_pressed(&self) -> bool {
        self.screen.is_drm_playback()
            && self.captured_key().is_some_and(crate::lionel_drm::is_volume_key)
    }

    /// Editors that preview one choice at a time while the button is held.
    pub fn is_choice_screen(&self) -> bool {
        matches!(self.screen,
            Screen::Mode | Screen::Filter | Screen::Step |
            Screen::Brightness | Screen::Deemphasis | Screen::Rotation | Screen::RfInput |
            Screen::Theme | Screen::CwPitch)
    }

    pub(crate) fn highlighted_choice(&self, settings: &Settings, labels: &[&str]) -> Option<usize> {
        let committed = selected_index(self.screen, settings);
        if !self.is_choice_screen() {
            return committed;
        }
        self.pressed_key()
            .and_then(|key| key.checked_sub(1))
            .map(usize::from)
            .filter(|&index| labels.get(index).is_some_and(|label| !label.is_empty()))
            .or(committed)
    }

    pub fn entry(&self) -> &str {
        &self.entry
    }
    pub fn take_time_action(&mut self) -> Option<crate::lionel_rtc::Action> {
        self.time_action.take()
    }
    pub fn save_completed(&mut self, success: bool) {
        self.saving = false;
        self.save_result = Some(success);
    }

    pub fn set_saving(&mut self,saving:bool)->bool {
        let changed=self.saving!=saving;self.saving=saving;changed
    }

    pub fn save_started(&mut self) {
        self.saving = true;
        self.save_result = None;
    }

    /// Synchronize the last durably saved settings with the receiver owner.
    pub fn set_saved_settings(&mut self, settings: Option<Settings>) -> bool {
        let changed = self.saved_settings != settings;
        self.saved_settings = settings;
        changed
    }

    /// A new applied state supersedes any message from an earlier save attempt.
    pub fn settings_changed(&mut self) {
        self.save_result = None;
    }

    pub(crate) fn save_label(&self, settings: Settings) -> &'static str {
        if self.saving {
            return "SAVING";
        }
        match self.save_result {
            Some(false) => "SAVE FAILED",
            _ if self.saved_settings == Some(settings) => "SAVED",
            _ => "UNSAVED",
        }
    }

    fn key(&self, x: u16, y: u16) -> Option<u8> {
        if self.screen == Screen::Home {
            return hit(x, y).map(|action| action as u8);
        }
        if x >= 640 || y >= 172 {
            return None;
        }
        if self.screen.has_playback_controls() && x < 128 {
            return crate::lionel_drm::playback_control(false, x, y);
        }
        if x < 128 {
            if self.screen==Screen::Frequency {
                return if y<66 {Some(0)} else if y>=70 && self.entry_frequency().is_some() {Some(13)} else {None};
            }
            return Some(0);
        }
        if self.screen == Screen::DeviceInfo { return None; }
        if self.screen == Screen::StationDecoder {
            return station_selector_bounds(false)
                .contains(Point::new(i32::from(x), i32::from(y))).then_some(STATION_SELECT_KEY);
        }
        if self.screen == Screen::DecoderStations {
            let point = Point::new(i32::from(x), i32::from(y));
            let stations = self.decoder.map_or(&[][..], |station| station.station_choices());
            return (0..stations.len()).find(|&index| station_option_bounds(false, index).contains(point))
                .map(|index| index as u8 + 1);
        }
        if self.screen == Screen::FmAnalysis {
            return (x >= 470).then_some(if y < 86 { 3 } else { 6 });
        }
        if self.screen == Screen::DrmSpectrum {
            return (y <= 34 && x >= 272).then_some(match x {
                272..=377 => 2,
                378..=483 => 3,
                _ => 4,
            });
        }
        if self.screen == Screen::DrmTestInfo {
            return (y >= 133 && x >= 486 && self.drm.services.len() > 1).then_some(3);
        }
        if matches!(self.screen, Screen::Drm | Screen::DrmServices) {
            let col = x.checked_sub(129)?;
            if col % 171 >= 169 {
                return None;
            }
            if self.screen == Screen::Drm {
                let key = 4 + (col / 171) as u8;
                return ((123..170).contains(&y) && match key {
                    4 => self.drm.stereo(),
                    5 => self.drm.audio_services().count() > 1,
                    6 => self.drm.journaline,
                    _ => false,
                }).then_some(key);
            }
            let row = y.checked_sub(29)?;
            let index = usize::from(col / 171 + 3 * (row / 72));
            return (row % 72 < 56 && self.drm.audio_services().nth(index).is_some())
                .then_some(index as u8 + 1);
        }
        if matches!(self.screen, Screen::Audio | Screen::Squelch) {
            return if (144..=624).contains(&x) && (25..=78).contains(&y) { Some(14) }
                else if AUDIO_SQUELCH_BOUNDS.contains(Point::new(i32::from(x), i32::from(y))) { Some(AUDIO_SQUELCH) }
                else if (304..=624).contains(&x) && (126..=164).contains(&y) { Some(16) }
                else { None };
        }
        if self.screen == Screen::DrmJournaline
            && self.drm.journaline_links.is_empty()
            && x >= 470
            && y < 86
        {
            return Some(5);
        }
        if matches!(self.screen,Screen::Gain|Screen::LfAntenna) {
            return if (144..=284).contains(&x) && self.screen==Screen::Gain {
                if (4..=82).contains(&y) {Some(1)} else if (90..=170).contains(&y) {Some(2)} else {None}
            } else if (304..=624).contains(&x) {
                if (18..=82).contains(&y) {Some(14)} else if (104..=170).contains(&y) {Some(16)} else {None}
            } else {None};
        }
        if self.screen == Screen::Frequency {
            let visual=usize::from(((x-128)/85).min(5)+6*u16::from(y>=86));
            return Some(1+HORIZONTAL_FREQUENCY_KEYS[visual] as u8);
        }
        let key = 1 + ((x - 128) / 171).min(2) as u8 + 3 * u8::from(y >= 86);
        (self.screen != Screen::Decoders || key != 5).then_some(key)
    }

    pub fn entry_frequency(&self) -> Option<u32> { parse_mhz(&self.entry) }
    pub fn slider_drag(&self,x:u16,settings:Settings)->Option<Settings> {
        let (screen,key)=self.pressed?;
        if !self.inside_pressed || !matches!(key,14|16) {return None;}
        if matches!(screen,Screen::Gain|Screen::LfAntenna) {self.gain_value_at(x,settings,key==16)}
        else if matches!(screen,Screen::Audio|Screen::Squelch) {self.slider_value_at(x,settings,key==16)}
        else {None}
    }
    fn gain_value_at(&self,x:u16,settings:Settings,lower:bool)->Option<Settings> {
        let mut next=settings;
        let position=u32::from(x.clamp(304,624)-304);
        if self.screen==Screen::LfAntenna {
            if lower {next.lf_capacitor=((position*4095+160)/320) as u16;}
            else {next.lf_attenuator=((position*15+160)/320) as u8;next.gain_profiles[2].rf_auto=false;}
        } else if lower {
            let gain=next.gain_mut();gain.if_code=((position*31+160)/320) as u8;gain.if_auto=false;
        } else {
            let max=if next.gain_index()==2 {15} else {38};
            let gain=next.gain_mut();gain.rf=((position*max+160)/320) as u8;gain.rf_auto=false;
        }
        (next!=settings).then_some(next)
    }
    fn slider_value_at(&self, x: u16, settings: Settings,squelch:bool) -> Option<Settings> {
        if squelch && !settings.squelch_is_enabled() {return None;}
        let mut next = settings;
        if !squelch {
            let position=x.clamp(168,608)-168;
            let levels=crate::lionel::VOLUME_LEVELS;
            let index=(usize::from(position)*(levels.len()-1)+220)/440;
            next.volume=levels[index];next.muted=false;
        } else {
            let position=x.clamp(320,608)-320;
            next.set_squelch_level(((u32::from(position)*100+144)/288) as u8);
        }
        (next != settings).then_some(next)
    }

    pub fn audio_held(&self) -> bool {
        self.screen == Screen::Home && self.inside_pressed && self.pressed_key() == Some(Action::Audio as u8)
    }

    pub fn tuning_direction(&self) -> Option<bool> {
        if self.screen != Screen::Home { return None; }
        match self.pressed_key()? {
            k if k == Action::TuneDown as u8 => Some(false),
            k if k == Action::TuneUp as u8 => Some(true),
            _ => None,
        }
    }

    pub fn down(&mut self, x: u16, y: u16) {
        self.down_in_mode(x, y, Mode::Wfm);
    }

    pub fn down_in_mode(&mut self, x: u16, y: u16, mode: Mode) {
        self.pressed = self.key_in_mode(x, y, mode).map(|key| (self.screen, key));
        self.inside_pressed = self.pressed.is_some();
    }

    fn key_in_mode(&self, x: u16, y: u16, mode: Mode) -> Option<u8> {
        let key = self.key(x, y)?;
        if key == AUDIO_SQUELCH && mode.supports_audio_agc()
            && matches!(self.screen, Screen::Audio | Screen::Squelch)
        {
            let point = Point::new(i32::from(x), i32::from(y));
            return [
                (AUDIO_AGC, AUDIO_AGC_BOUNDS),
                (AUDIO_COMPACT_SQUELCH, AUDIO_COMPACT_SQUELCH_BOUNDS),
            ].into_iter().find_map(|(key, bounds)| bounds.contains(point).then_some(key));
        }
        Some(key)
    }

    /// Buttons retain their frame through the gesture. Sliders use position.
    pub fn move_to(&mut self, x: u16, y: u16) {
        if self.slider_captured() {
            self.inside_pressed = self.captured_key() == self.key(x, y);
        }
    }

    pub fn cancel(&mut self) {
        self.pressed = None;
        self.inside_pressed = false;
    }

    /// Activate the captured button on lift. Only sliders use the lift position.
    pub fn up(&mut self, x: u16, y: u16, settings: Settings) -> Option<Settings> {
        self.inside_pressed = false;
        let slider = self.slider_captured();
        let (screen, key) = self.pressed.take()?;
        if screen != self.screen || slider && self.key(x, y) != Some(key) {
            return None;
        }
        let mut next = settings;
        if screen == Screen::Home {
            match key {
                x if x == Action::TuneDown as u8 => next.tune(false),
                x if x == Action::TuneUp as u8 => next.tune(true),
                x if x == Action::Mode as u8 => self.screen = Screen::Mode,
                x if x == Action::Gain as u8 => self.screen = Screen::Gain,
                x if x == Action::Step as u8 => {
                    if settings.mode==Mode::Cw {self.screen=Screen::Step;} else {next.cycle_tuning_step();}
                }
                x if x == Action::Audio as u8 => {
                    self.screen = Screen::Audio;
                    if next.muted { next.volume = 0; next.muted = false; }
                },
                x if x == Action::Settings as u8 => self.screen = Screen::More,
                x if x == Action::EnterFrequency as u8 => {
                    self.entry.clear();
                    self.screen = Screen::Frequency;
                }
                _ => {}
            }
        } else if screen == Screen::Frequency && key == 13 {
            if let Some(frequency) = parse_mhz(&self.entry) {
                next.frequency = frequency;
                self.screen = Screen::Home;
            }
        } else if screen == Screen::Frequency && key > 0 {
            let character = [
                b'1', b'2', b'3', b'4', b'5', b'<', b'6', b'7', b'8', b'9', b'0', b'.',
            ][usize::from(key - 1)];
            if character == b'<' {
                self.entry.pop();
            } else if character == b'.' {
                if !self.entry.contains('.') {
                    if self.entry.is_empty() { let _ = self.entry.push('0'); }
                    let _ = self.entry.push('.');
                }
            } else {
                let fraction = self.entry.split_once('.').map(|(_, f)| f.len());
                if fraction.is_some_and(|len| len < 6) || fraction.is_none() {
                    let _ = self.entry.push(char::from(character));
                }
                if self.entry.split_once('.').is_some_and(|(_, f)| f.len() == 6) {
                    if let Some(hz) = self.entry_frequency() { next.frequency = hz; self.screen = Screen::Home; }
                }
            }
        } else if screen.has_playback_controls() && crate::lionel_drm::is_volume_key(key) {
            let up = key == crate::lionel_drm::VOLUME_UP;
            let volume = if settings.muted { 0 } else { settings.volume };
            next.volume = crate::lionel::volume_step(volume, up);
            if next.volume == volume {
                return None;
            }
            next.muted = false;
        } else if key == AUDIO_AGC && matches!(screen, Screen::Audio | Screen::Squelch) {
            next.cycle_audio_agc();
        } else if matches!(key, AUDIO_SQUELCH | AUDIO_COMPACT_SQUELCH)
            && matches!(screen, Screen::Audio | Screen::Squelch)
        {
            next.set_squelch_enabled(!settings.squelch_is_enabled());
        } else if matches!(key,14|16) && matches!(screen, Screen::Audio | Screen::Squelch) {
            return self.slider_value_at(x, settings,key==16);
        } else if matches!(key,14|16) && matches!(screen,Screen::Gain|Screen::LfAntenna) {
            return self.gain_value_at(x,settings,key==16);
        } else if screen==Screen::Gain && matches!(key,1|2) {
            let gain=next.gain_mut();
            if key==1 {gain.rf_auto=!gain.rf_auto;} else {gain.if_auto=!gain.if_auto;}
        } else if key == 0 {
            self.screen = match screen {
                Screen::More => Screen::Home,
                Screen::FmAnalysis | Screen::DrmSpectrum => Screen::More,
                Screen::DrmTestInfo => Screen::DrmSpectrum,
                Screen::RdsDetails => {
                    self.decoder = None;
                    if self.rds_from_fm { Screen::FmAnalysis } else { Screen::More }
                }
                Screen::Settings | Screen::Decoders => Screen::More,
                Screen::DecodersMore => Screen::Decoders,
                Screen::DecodersExtra => Screen::DecodersMore,
                Screen::DecoderPresets => Screen::Decoder,
                Screen::DecoderStations => Screen::StationDecoder,
                Screen::StationDecoder => {
                    self.decoder = None;
                    Screen::Decoders
                }
                Screen::Drm => {
                    self.decoder = None;
                    Screen::DecodersMore
                }
                Screen::DrmServices | Screen::DrmJournaline => Screen::Drm,
                Screen::Decoder => {
                    let from_more = matches!(
                        self.decoder,
                        Some(
                            crate::lionel_decoder::DecoderKind::Ft4
                                | crate::lionel_decoder::DecoderKind::Wspr
                                | crate::lionel_decoder::DecoderKind::Fst4w
                        )
                    );
                    let from_extra = matches!(
                        self.decoder,
                        Some(
                            crate::lionel_decoder::DecoderKind::Sitor
                                | crate::lionel_decoder::DecoderKind::Js8
                                | crate::lionel_decoder::DecoderKind::FreeDv700d
                                | crate::lionel_decoder::DecoderKind::FreeDv1600
                        )
                    );
                    self.decoder = None;
                    if from_extra {
                        Screen::DecodersExtra
                    } else if from_more {
                        Screen::DecodersMore
                    } else {
                        Screen::Decoders
                    }
                }
                Screen::SettingsMore => Screen::Settings,
                Screen::RfInput | Screen::DeviceInfo | Screen::LfAntenna | Screen::Deemphasis => Screen::SettingsMore,
                Screen::Brightness
                | Screen::Rotation
                | Screen::Theme
                | Screen::Time
                | Screen::Filter => Screen::Settings,
                Screen::CwPitch => Screen::SettingsMore,
                Screen::Squelch => Screen::Audio,
                _ => Screen::Home,
            };
        } else {
            let index = usize::from(key - 1);
            match screen {
                Screen::Mode => {
                    next.set_mode([
                        Mode::Lsb,
                        Mode::Usb,
                        Mode::Cw,
                        Mode::Am,
                        Mode::Nfm,
                        Mode::Wfm,
                    ][index]);
                    if settings.mode == Mode::Am && next.mode == Mode::Am {
                        next.am_detector = settings.am_detector.next();
                    } else {
                        self.screen = Screen::Home;
                    }
                }
                Screen::Filter if index < 3 => {
                    next.set_filter(settings.mode.filters()[index]);
                    self.screen = Screen::Settings;
                }
                Screen::Step if settings.mode == Mode::Wfm => self.screen = Screen::Home,
                Screen::Step if index < 5 => {
                    next.set_tuning_step([10, 100, 1000, 10000, 100000][index]);
                    self.screen = Screen::Home;
                }
                Screen::More => match index {
                    0 if cfg!(feature = "basic-receiver") => self.screen = Screen::Settings,
                    0 => self.screen = Screen::Decoders,
                    1 => self.screen = Screen::Settings,
                    2 if !cfg!(feature = "basic-receiver") => {
                        self.fm_report = None;
                        self.fm_test = 0;
                        self.screen = Screen::FmAnalysis;
                    }
                    3 if !cfg!(feature = "basic-receiver") => self.open_rds_details(false),
                    4 if self.drm_available => {
                        self.spectrum = None;
                        self.spectrum_e = settings.frequency >= 40_000_000;
                        self.screen = Screen::DrmSpectrum;
                    }
                    _ => {}
                },
                Screen::FmAnalysis if index == 2 => self.open_rds_details(true),
                Screen::FmAnalysis if index == 5 => self.fm_test = (self.fm_test + 1) % 3,
                Screen::DrmSpectrum if index == 1 || index == 2 && settings.frequency >= 40_000_000 => {
                    if self.spectrum_e != (index == 2) {
                        self.spectrum_e = index == 2;
                        self.spectrum = None;
                    }
                }
                Screen::DrmSpectrum if index == 3 => {
                    self.scan_stage = Default::default();
                    self.scan_service = 0;
                    self.drm = Default::default();
                    self.screen = Screen::DrmTestInfo;
                }
                Screen::DrmTestInfo if index == 2 && self.drm.services.len() > 1 => {
                    self.scan_service = (self.scan_service + 1) % self.drm.services.len();
                }
                Screen::Decoders if index == 5 => self.screen = Screen::DecodersMore,
                Screen::Decoders if index == 1 => self.open_station(crate::lionel_decoder::DecoderKind::Dcf77),
                Screen::Decoders if index == 2 => self.open_station(crate::lionel_decoder::DecoderKind::Ddh47),
                Screen::StationDecoder if key == STATION_SELECT_KEY => self.screen = Screen::DecoderStations,
                Screen::DecoderStations => {
                    if let Some(station) = self.decoder.and_then(|kind| kind.station_choices().get(index)).copied() {
                        if self.decoder == Some(station) {
                            self.screen = Screen::StationDecoder;
                        } else {
                            self.open_station(station);
                        }
                    }
                }
                Screen::DecodersMore if index == 5 => self.screen = Screen::DecodersExtra,
                Screen::DecodersMore if matches!(index, 2 | 4) && self.drm_available => {
                    use crate::lionel_decoder::DecoderKind;
                    self.decoder = Some(if index == 2 { DecoderKind::DrmHf } else { DecoderKind::DrmVhf });
                    self.drm = crate::lionel_drm::Status::default();
                    self.drm_service = None;
                    self.drm_channel = crate::lionel_drm::Channel::Mix;
                    self.drm_page = 0;
                    self.drm_offset = 0;
                    self.decoder_text.clear();
                    self.screen = Screen::Drm;
                }
                Screen::Decoders | Screen::DecodersMore | Screen::DecodersExtra
                    if (screen == Screen::Decoders && index < 4)
                        || (screen == Screen::DecodersMore
                            && (index < 2 || index == 3))
                        || (screen == Screen::DecodersExtra
                            && (index < 2 || cfg!(feature = "freedv") && index < 4)) =>
                {
                    let code = if screen == Screen::Decoders {
                        index as u32 + 1
                    } else if screen == Screen::DecodersExtra {
                        index as u32 + crate::lionel_decoder::DecoderKind::Sitor as u32
                    } else {
                        index as u32 + 6
                    };
                    self.decoder = crate::lionel_decoder::DecoderKind::from_code(code);
                    self.decoder_text.clear();
                    self.decoder_page = 0;
                    self.decoder_page_count =
                        if self.decoder == Some(crate::lionel_decoder::DecoderKind::Rds) {
                            crate::lionel_rds::PAGE_COUNT
                        } else {
                            1
                        };
                    let _ = self.decoder_text.push_str("STARTING CORE");
                    self.screen = Screen::Decoder;
                }
                Screen::Decoder | Screen::RdsDetails if index == 5 && self.decoder_page_count > 1 => {
                    self.decoder_page = (self.decoder_page + 1) % self.decoder_page_count.max(1);
                    self.decoder_text.clear();
                    let _ = self.decoder_text.push_str("LOADING");
                }
                Screen::Decoder if index == 2 && !self.decoder_presets().is_empty() => {
                    self.preset_failed = false;
                    self.preset_page = self
                        .decoder_presets()
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, preset)| preset.hz.abs_diff(settings.frequency))
                        .map_or(0, |(i, _)| i / PRESETS_PER_PAGE);
                    self.screen = Screen::DecoderPresets;
                }
                Screen::DecoderPresets => {
                    self.preset_failed = false;
                    match index {
                        0..PRESETS_PER_PAGE => {
                            self.preset_request = self
                                .decoder_presets()
                                .get(self.preset_page * PRESETS_PER_PAGE + index)
                                .copied();
                        }
                        4 => self.preset_page = self.preset_page.saturating_sub(1),
                        5 if (self.preset_page + 1) * PRESETS_PER_PAGE
                            < self.decoder_presets().len() =>
                        {
                            self.preset_page += 1;
                        }
                        _ => {}
                    }
                }
                Screen::Drm if index == 4 && self.drm.audio_services().count() > 1 => {
                    self.screen = Screen::DrmServices;
                }
                Screen::Drm if index == 3 && self.drm.stereo() => {
                    self.drm_channel = self.drm_channel.next();
                }
                Screen::Drm if index == 5 && self.drm.journaline => {
                    self.screen = Screen::DrmJournaline;
                }
                Screen::DrmServices => {
                    if let Some(id) = self.drm.audio_services().nth(index).map(|service| service.id) {
                        self.drm_service = Some(id);
                        self.drm_channel = crate::lionel_drm::Channel::Mix;
                        self.screen = Screen::Drm;
                    }
                }
                Screen::DrmJournaline => {
                    if self.drm.journaline_view != (self.drm_page, self.drm_offset) {
                        return None;
                    }
                    if let Some(link) = self.drm.journaline_links.get(index) {
                        self.drm_page = link.0;
                        self.drm_offset = 0;
                    } else if index == 4
                        && let Some(next) = self.drm.journaline_next
                    {
                        self.drm_offset = next;
                    } else if index == 5 {
                        self.drm_page = 0;
                        self.drm_offset = 0;
                    }
                }
                Screen::Settings => match index {
                    0 => self.screen = Screen::Filter,
                    1 => self.screen = Screen::Brightness,
                    2 => self.screen = Screen::Time,
                    3 => self.screen = Screen::Rotation,
                    4 => self.screen = Screen::Theme,
                    5 => self.screen = Screen::SettingsMore,
                    _ => {}
                },
                Screen::SettingsMore => match index {
                    0 => self.screen = Screen::Deemphasis,
                    1 => self.screen = Screen::RfInput,
                    2 => self.screen = Screen::DeviceInfo,
                    3 => self.screen = Screen::CwPitch,
                    4 => self.screen = Screen::LfAntenna,
                    _ => {}
                },
                Screen::RfInput if index < 4 => {
                    next.rf_input = [2, 1, 3, 0][index];
                    self.screen = Screen::SettingsMore;
                }
                Screen::Gain | Screen::LfAntenna => {},
                Screen::Brightness if index < 3 => {
                    next.brightness = [35, 65, 100][index];
                    self.screen = Screen::Settings;
                }
                Screen::Deemphasis if index < 2 => {
                    next.wfm_deemphasis_us = [50, 75][index];
                    self.screen = Screen::SettingsMore;
                }
                Screen::Rotation if index < 5 => {
                    next.rotation = index as u8;
                    self.screen = Screen::Settings;
                }
                Screen::Theme if index < 5 => {
                    next.theme = index as u8;
                    self.screen = Screen::Settings;
                }
                Screen::Time if index < 5 => {
                    self.time_action = Some(
                        [
                            crate::lionel_rtc::Action::HourDown,
                            crate::lionel_rtc::Action::HourUp,
                            crate::lionel_rtc::Action::MinuteDown,
                            crate::lionel_rtc::Action::MinuteUp,
                            crate::lionel_rtc::Action::ZeroSeconds,
                        ][index],
                    );
                }
                Screen::CwPitch if index < crate::lionel::CW_PITCHES.len() => {
                    next.cw_pitch = crate::lionel::CW_PITCHES[index];
                    self.screen = Screen::SettingsMore;
                }
                Screen::Squelch if index < 4 => {
                    next.set_squelch_level([0, 10, 25, 50][index]);
                    self.screen = Screen::Audio;
                }
                _ => {}
            }
        }
        (next != settings).then_some(next)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Action {
    EnterFrequency,
    TuneDown,
    TuneUp,
    Mode,
    Step,
    Gain,
    Audio,
    Settings,
}

pub fn hit(x: u16, y: u16) -> Option<Action> {
    if x >= 640 || y >= 172 {
        return None;
    }
    if y < 112 {
        return match x {
            0..=415 if y < 80 => Some(Action::EnterFrequency),
            416..=527 if y >= 24 => Some(Action::TuneDown),
            528..=639 if y >= 24 => Some(Action::TuneUp),
            _ => None,
        };
    }
    Some(match x / 128 {
        0 => Action::Mode,
        1 => Action::Step,
        2 => Action::Gain,
        3 => Action::Audio,
        _ => Action::Settings,
    })
}

#[derive(Default)]
pub struct Touch {
    pressed: Option<Action>,
}

impl Touch {
    pub fn down(&mut self, x: u16, y: u16) {
        self.pressed = hit(x, y);
    }

    pub fn cancel(&mut self) {
        self.pressed = None;
    }

    pub fn up(&mut self, _x: u16, _y: u16) -> Option<Action> {
        self.pressed.take()
    }
}

/// Wrap formatted decoder text without splitting UTF-8 code points.
pub(crate) fn draw_decoder_text<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    value: &str,
    x: i32,
    y: i32,
    columns: usize,
    lines: usize,
) -> Result<(), D::Error> {
    let style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let mut line: String<96> = String::new();
    let mut count = 0usize;
    let mut row = 0usize;
    for ch in value.chars() {
        if ch == '\n' || count == columns {
            Text::new(&line, Point::new(x, y + row as i32 * 24), style).draw(target)?;
            row += 1;
            if row == lines {
                return Ok(());
            }
            line.clear();
            count = 0;
            if ch == '\n' {
                continue;
            }
        }
        let _ = line.push(ch);
        count += 1;
    }
    if !line.is_empty() && row < lines {
        Text::new(&line, Point::new(x, y + row as i32 * 24), style).draw(target)?;
    }
    Ok(())
}

pub(crate) fn draw_large_key<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, label: &str, origin: Point,
) -> Result<(), D::Error> {
    draw_scaled_text::<2, 1, _>(target, label, origin, Rgb565::WHITE)
}

/// 1.5× the standard 10×20 UI font, with deterministic 15×30 cells.
/// Origin is the top-left of the cell, independent of text baselines.
pub(crate) fn draw_medium_text<D:DrawTarget<Color=Rgb565>>(
    target:&mut D,label:&str,origin:Point,color:Rgb565,
)->Result<(),D::Error> {
    draw_scaled_text::<3, 2, _>(target, label, origin, color)
}

/// Draw adjacent pixels in a glyph row with one solid fill. The table
/// contains the existing FONT_10X20 glyphs in ASCII mapping order.
fn draw_scaled_text<const N: i32, const D: i32, T: DrawTarget<Color = Rgb565>>(
    target: &mut T, label: &str, origin: Point, color: Rgb565,
) -> Result<(), T::Error> {
    const ROWS: &[u8; 96 * 20 * 2] = include_bytes!(concat!(env!("OUT_DIR"), "/lionel_font_rows.bin"));
    for (line, text) in label.split('\n').enumerate() {
        for (column, ch) in text.chars().enumerate() {
            let glyph = FONT_10X20.glyph_mapping.index(ch);
            let left = origin.x + column as i32 * (10 * N / D);
            let top = origin.y + line as i32 * (20 * N / D);
            for (row, bytes) in ROWS[glyph * 40..(glyph + 1) * 40].chunks_exact(2).enumerate() {
                let y = row as i32 * N / D;
                let height = (row as i32 + 1) * N / D - y;
                let mut ink = u16::from_le_bytes([bytes[0], bytes[1]]);
                while ink != 0 {
                    let start = ink.trailing_zeros();
                    let run = (ink >> start).trailing_ones();
                    let end = start + run;
                    ink &= u16::MAX << end;
                    let x = start as i32 * N / D;
                    let width = end as i32 * N / D - x;
                    target.fill_solid(
                        &Rectangle::new(Point::new(left + x, top + y), Size::new(width as u32, height as u32)),
                        color,
                    )?;
                }
            }
        }
    }
    Ok(())
}

/// Center the common 15x30 menu font, wrapping long labels at a word gap.
/// Geometry stays shared with the existing hit regions in both orientations.
pub(crate) fn draw_menu_label<D:DrawTarget<Color=Rgb565>>(
    target:&mut D,label:&str,bounds:Rectangle,color:Rgb565,
)->Result<(),D::Error> {
    let max_cells=((bounds.size.width.saturating_sub(10))/15).max(1) as usize;
    let split=if label.len()>max_cells {
        label[..max_cells.min(label.len())].rfind(' ').or(Some(max_cells))
    } else {None};
    let (first,second)=split.map_or((label,""),|at|(&label[..at],label[at..].trim_start()));
    let lines=if second.is_empty() {1} else {2};
    let top=bounds.top_left.y+(bounds.size.height as i32-lines*30)/2;
    for (line,y) in [(first,top),(second,top+30)] {
        if !line.is_empty() {
            draw_medium_text(target,line,Point::new(bounds.top_left.x+(bounds.size.width as i32-line.len() as i32*15)/2,y),color)?;
        }
    }
    Ok(())
}

pub(crate) fn gain_db_label(value:i16)->String<20> {
    let mut label=String::new();
    let _=write!(label,"{}{}.{:01} dB",if value<0 {"-"} else {"+"},value.abs()/10,value.abs()%10);
    label
}

pub(crate) fn draw_gain_screen<D:DrawTarget<Color=Rgb565>>(
    target:&mut D,panel:&Panel,settings:&Settings,portrait:bool,lf:bool,
)->Result<(),D::Error> {
    fn slider<D:DrawTarget<Color=Rgb565>>(target:&mut D,left:i32,right:i32,y:i32,value:u32,max:u32,auto:bool)->Result<(),D::Error> {
        let x=left+((right-left) as u32*value/max) as i32;
        let area=Rectangle::new(Point::new(left,y-5),Size::new((right-left+1) as u32,10));
        target.fill_solid(&area,Rgb565::new(3,13,10))?;
        target.fill_solid(&Rectangle::new(area.top_left,Size::new((x-left+1) as u32,10)),if auto {DIM} else {ACCENT})?;
        target.fill_solid(&Rectangle::new(Point::new(x-5,y-13),Size::new(11,26)),if auto {DIM} else {Rgb565::WHITE})
    }
    let gain=settings.gain();
    let first=if lf {crate::controls::LF_ATTENUATOR_DB10[usize::from(settings.lf_attenuator)]}
        else if settings.gain_index()==2 {crate::controls::LF_LNA_GAIN_DB10[usize::from(gain.rf)]+crate::controls::LF_MIX_GAIN_DB10[usize::from(gain.rf)]}
        else {crate::controls::RF_GAIN_DB10[usize::from(gain.rf)]};
    let top=gain_db_label(first);
    let lower=if lf {let mut value=String::new();let _=write!(value,"Code {}",settings.lf_capacitor);value}
        else {gain_db_label(crate::controls::IF_GAIN_DB10[usize::from(gain.if_code)])};
    if portrait {
        let mut title=String::<16>::new();
        if lf {let _=title.push_str("LF ANTENNA");} else {let _=write!(title,"{} GAIN",settings.antenna_label());}
        draw_menu_label(target,&title,Rectangle::new(Point::new(5,60),Size::new(162,40)),Rgb565::WHITE)?;
    }
    for (row,label,value,code,max,auto) in [
        (0,if lf {"ATTENUATOR"} else if gain.rf_auto {"RF AUTO"} else {"RF MAN"},top.as_str(),if lf {u32::from(settings.lf_attenuator)} else {u32::from(gain.rf)},if lf||settings.gain_index()==2 {15} else {38},!lf&&gain.rf_auto),
        (1,if lf {"CAPACITOR"} else if gain.if_auto {"IF AUTO"} else {"IF MAN"},lower.as_str(),if lf {u32::from(settings.lf_capacitor)} else {u32::from(gain.if_code)},if lf {4095} else {31},!lf&&gain.if_auto),
    ] {
        if portrait {
            let top=108+row*120;
            let left=if lf {16} else {82};
            if lf {
                draw_menu_label(target,label,Rectangle::new(Point::new(5,top-5),Size::new(162,32)),Rgb565::WHITE)?;
                Text::new(value,Point::new((172-value.len() as i32*10)/2,top+42),MonoTextStyle::new(&FONT_10X20,ACCENT)).draw(target)?;
            } else {
                let bounds=Rectangle::new(Point::new(5,top),Size::new(70,90));
                target.fill_solid(&bounds,Rgb565::new(3,13,10))?;
                draw_menu_label(target,label,bounds,if auto {ACCENT} else {Rgb565::WHITE})?;
                crate::lionel_portrait::press_outline(target, panel, row as u8 + 1, bounds)?;
                Text::new(value,Point::new(80,top+25),MonoTextStyle::new(&FONT_10X20,ACCENT)).draw(target)?;
            }
            slider(target,left,160,top+55,code,max,auto)?;
        } else {
            let top=4+row*86;
            let bounds=Rectangle::new(Point::new(144,top),Size::new(140,78));
            if !lf {target.fill_solid(&bounds,Rgb565::new(3,13,10))?;}
            draw_menu_label(target,label,bounds,if auto {ACCENT} else {Rgb565::WHITE})?;
            draw_medium_text(target,value,Point::new(304,top+2),ACCENT)?;
            slider(target,304,624,top+53,code,max,auto)?;
        }
    }
    if portrait {
        let hint=if lf {"Saved for LF"} else {"Slide = manual"};
        Text::new(hint,Point::new((172-hint.len() as i32*10)/2,380),MonoTextStyle::new(&FONT_10X20,Rgb565::WHITE)).draw(target)?;
    }
    Ok(())
}

pub(crate) fn volume_position(settings: &Settings) -> (u8, u32) {
    let volume = if settings.muted { 0 } else { settings.volume };
    let levels = crate::lionel::VOLUME_LEVELS;
    let index = levels.iter().position(|&v| v >= volume).unwrap_or(levels.len() - 1);
    (volume, (index * 100 / (levels.len() - 1)) as u32)
}

fn draw_level_screen<D: DrawTarget<Color=Rgb565>>(
    target:&mut D,panel:&Panel,settings:&Settings,
)->Result<(),D::Error> {
    fn track<D:DrawTarget<Color=Rgb565>>(target:&mut D,left:i32,right:i32,top:i32,height:u32,fraction:u32,disabled:bool)->Result<(),D::Error> {
        let x=left+(right-left)*fraction.min(100) as i32/100;
        Rectangle::new(Point::new(left,top-height as i32/2),Size::new((right-left+1) as u32,height))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::new(3,13,10))).draw(target)?;
        Rectangle::new(Point::new(left,top-height as i32/2),Size::new((x-left+1) as u32,height))
            .into_styled(PrimitiveStyle::with_fill(if disabled {Rgb565::new(9,18,9)} else {Rgb565::new(18,60,24)})).draw(target)?;
        Rectangle::new(Point::new(x-5,top-height as i32/2-6),Size::new(11,height+12))
            .into_styled(PrimitiveStyle::with_fill(if disabled {Rgb565::new(16,32,16)} else {Rgb565::WHITE})).draw(target)
    }
    let text=MonoTextStyle::new(&FONT_10X20,Rgb565::WHITE);
    let (volume, fraction) = volume_position(settings);
    let mut label=String::<24>::new();let _=write!(label,"VOLUME {}%",volume);
    Text::new(&label,Point::new(150,23),text).draw(target)?;
    track(target,168,608,50,30,fraction,false)?;
    let disabled=!settings.squelch_is_enabled();
    let squelch = if disabled { "OFF" } else { "ON" };
    if settings.mode.supports_audio_agc() {
        draw_audio_toggle(target, "AGC", settings.audio_agc_mode().label(), AUDIO_AGC_BOUNDS)?;
        draw_audio_toggle(target, "SQL", squelch, AUDIO_COMPACT_SQUELCH_BOUNDS)?;
    } else {
        draw_audio_toggle(target, "SQUELCH", squelch, AUDIO_SQUELCH_BOUNDS)?;
    }
    label.clear();let _=write!(label,"SQ {}%",settings.squelch_level());
    Text::new(&label,Point::new(316,121),text).draw(target)?;
    track(target,320,608,141,24,u32::from(settings.squelch_level()),disabled)?;
    let bar=Rectangle::new(Point::new(320,89),Size::new(289,12));
    bar.into_styled(PrimitiveStyle::with_fill(Rgb565::new(3,13,10))).draw(target)?;
    Rectangle::new(bar.top_left,Size::new(bar.size.width*u32::from(panel.meter.min(100))/100,bar.size.height))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(18,60,24))).draw(target)?;
    Ok(())
}

pub(crate) fn draw_audio_toggle<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, label: &str, state: &str, bounds: Rectangle,
) -> Result<(), D::Error> {
    bounds.into_styled(PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10))).draw(target)?;
    let center = bounds.center();
    let white = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    Text::new(label, Point::new(center.x - label.len() as i32 * 5, center.y - 5), white)
        .draw(target)?;
    Text::new(state, Point::new(center.x - state.len() as i32 * 5, center.y + 18),
        MonoTextStyle::new(&FONT_10X20, if state == "OFF" { Rgb565::WHITE } else { ACCENT }))
        .draw(target)?;
    Ok(())
}

/// Large geometric symbols, half the button's width and height.
pub(crate) fn draw_tuning_symbol<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, bounds: Rectangle, plus: bool,
) -> Result<(), D::Error> {
    // Frequency previous/next: two filled arrows and an end stop, like |<< / >>|.
    use embedded_graphics::primitives::Triangle;
    let size=Size::new(bounds.size.width/2,bounds.size.height/2);
    let center=bounds.center(); let left=center.x-size.width as i32/2;
    let top=center.y-size.height as i32/2; let h=size.height as i32;
    let style=PrimitiveStyle::with_fill(Rgb565::WHITE);
    let stop=4; let arrow=(size.width as i32-stop-4)/2;
    let stop_x=if plus { left+size.width as i32-stop } else { left };
    Rectangle::new(Point::new(stop_x,top),Size::new(stop as u32,size.height)).into_styled(style).draw(target)?;
    // Rasterize the two fixed icon sizes at build time using the same
    // embedded-graphics triangles. Keep the generic shape for other sizes.
    const SPANS: &[u8; 312] = include_bytes!(concat!(env!("OUT_DIR"), "/lionel_arrow_spans.bin"));
    let span_rows = match (arrow, h) {
        (24, 44) => Some(0..180),
        (14, 32) => Some(180..312),
        _ => None,
    };
    for index in 0..2 {
        let x=if plus { left+index*arrow } else { left+stop+4+index*arrow };
        if let Some(rows) = span_rows.clone() {
            let half = rows.len() / 2;
            let offset = rows.start + if plus { half } else { 0 };
            for (y, span) in SPANS[offset..offset + half].chunks_exact(2).enumerate() {
                target.fill_solid(
                    &Rectangle::new(
                        Point::new(x + i32::from(span[0]), top + y as i32),
                        Size::new(u32::from(span[1]), 1),
                    ),
                    Rgb565::WHITE,
                )?;
            }
            continue;
        }
        let (base,tip)=if plus {(x,x+arrow)} else {(x+arrow,x)};
        Triangle::new(Point::new(base,top),Point::new(tip,top+h/2),Point::new(base,top+h))
            .into_styled(style).draw(target)?;
    }
    Ok(())
}

/// A muted digit is either a leading MHz zero or below the useful tuning precision.
pub fn frequency_digit_dimmed(settings:&Settings,index:usize)->bool {
    let weights=[100_000_000,10_000_000,1_000_000,100_000,10_000,1_000,100,10,1];
    if index<2 && settings.frequency<weights[index] {return true;}
    let precision=if settings.mode==Mode::Wfm && settings.tuning_step()==50_000 {10_000} else {settings.tuning_step()};
    weights[index]<precision
}

pub(crate) fn draw_frequency<D:DrawTarget<Color=Rgb565>>(
    target:&mut D,settings:&Settings,portrait:bool,
)->Result<i32,D::Error> {
    let weights=[100_000_000,10_000_000,1_000_000,100_000,10_000,1_000,100,10,1];
    let mut x=4;
    for (index,weight) in weights.into_iter().enumerate() {
        let digit=(settings.frequency/weight%10) as usize;
        let mask=[63,6,91,79,102,109,125,7,127,111][digit];
        let (num,den)=if portrait {if index>=6 {(2,5)} else {(3,5)}} else if index>=6 {(2,3)} else {(1,1)};
        let y=if portrait {if index>=6 {69} else {58}} else if index>=6 {22} else {4};
        let style=PrimitiveStyle::with_fill(if frequency_digit_dimmed(settings,index) {DIM} else {ACCENT});
        for (bit,dx,dy,w,h) in [(0,4,0,18,4),(1,22,4,4,21),(2,22,30,4,21),(3,4,51,18,4),(4,0,30,4,21),(5,0,4,4,21),(6,4,26,18,4)] {
            if mask&(1<<bit)!=0 {
                Rectangle::new(Point::new(x+dx*num/den,y+dy*num/den),Size::new((w*num/den).max(1) as u32,(h*num/den).max(1) as u32)).into_styled(style).draw(target)?;
            }
        }
        x+=if portrait {if index>=6 {12} else {19}} else if index>=6 {20} else {30};
        if index==2 {
            Rectangle::new(Point::new(x+1,if portrait {87} else {55}),Size::new(if portrait {3} else {5},if portrait {3} else {5}))
                .into_styled(PrimitiveStyle::with_fill(ACCENT)).draw(target)?;
            x+=if portrait {6} else {10};
        }
        if index==5 {x+=if portrait {7} else {10};}
    }
    Ok(x)
}

pub(crate) fn audio_label(settings:&Settings,quick_muted:bool)->String<16> {
    let mut label=String::new();
    if settings.muted||quick_muted {let _=label.push_str("MUTE");}
    else {let _=write!(label,"{}%",settings.volume);}
    let indicators = match (settings.audio_agc_mode().enabled(), settings.squelch_is_enabled()) {
        (true, true) => " AS",
        (true, false) => " A",
        (false, true) => " S",
        (false, false) => "",
    };
    let _ = label.push_str(indicators);
    label
}

pub(crate) fn draw_home_arrows<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    portrait: bool,
    held: Option<bool>,
) -> Result<(), D::Error> {
    for plus in [false, true] {
        let bounds = if portrait {
            Rectangle::new(Point::new(if plus { 90 } else { 7 }, 142), Size::new(75, 64))
        } else {
            Rectangle::new(Point::new(if plus { 528 } else { 416 }, 24), Size::new(112, 88))
        };
        let (inset, shrink) = if portrait { (Point::zero(), Size::zero()) }
            else { (Point::new(1, 1), Size::new(2, 2)) };
        target.fill_solid(
            &Rectangle::new(bounds.top_left + inset, bounds.size - shrink),
            Rgb565::new(3, 13, 10),
        )?;
        draw_tuning_symbol(target, bounds, plus)?;
        if held == Some(plus) {
            let inset = if portrait { 1 } else { 2 };
            Rectangle::new(
                bounds.top_left + Point::new(inset, inset),
                bounds.size - Size::new(inset as u32 * 2, inset as u32 * 2),
            )
            .into_styled(PrimitiveStyle::with_stroke(ACCENT, 2))
            .draw(target)?;
        }
    }
    Ok(())
}

/// Repaint only the parts touched by a fast tune on an already drawn Home.
pub fn redraw_home_tuning<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    digits_changed: bool,
) -> Result<(), D::Error> {
    let target = &mut ThemeTarget::new(target, settings.theme);
    let portrait = panel.orientation % 2 == 1;
    if digits_changed {
        let background = Rgb565::new(1, 6, 6);
        if portrait {
            target.fill_solid(&Rectangle::new(Point::new(4, 58), Size::new(1, 35)), background)?;
            target.fill_solid(&Rectangle::new(Point::new(5, 58), Size::new(162, 35)), Rgb565::new(3, 13, 10))?;
        } else {
            target.fill_solid(&Rectangle::new(Point::new(4, 4), Size::new(260, 56)), background)?;
        }
        draw_frequency(target, settings, portrait)?;
    }
    draw_home_arrows(target, portrait, panel.tuning_direction())
}

pub fn draw_home<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    settings: &Settings,
) -> Result<(), D::Error> {
    let background = PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6));
    let button = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    Rectangle::new(Point::zero(), Size::new(640, 172))
        .into_styled(background)
        .draw(target)?;
    for x in [0, 128, 256, 384, 512] {
        Rectangle::new(Point::new(x + 1, 113), Size::new(126, 58))
            .into_styled(button)
            .draw(target)?;
    }
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let x=draw_frequency(target,settings,false)?;
    draw_medium_text(target,"MHz",Point::new(x+4,32),Rgb565::WHITE)?;
    let mut antenna=String::<12>::new();let _=write!(antenna,"Ant {}",settings.antenna_label());
    Text::new(&antenna,Point::new(416,17),text).draw(target)?;
    draw_home_arrows(target, false, None)?;
    for (index,label) in ["MODE","STEP","RF/IF","AUDIO","MORE..."].into_iter().enumerate() {
        let left=index as i32*128;
        // Two-line controls occupy two 30-pixel cells; More has one centered cell.
        let top=if index==4 {129} else {114};
        draw_medium_text(target,label,Point::new(left+10,top),Rgb565::WHITE)?;
    }
    let mode = match settings.mode {
        Mode::Lsb => "LSB",
        Mode::Usb => "USB",
        Mode::Cw => "CW",
        Mode::Am => settings.am_detector.mode_label(),
        Mode::Nfm => "NFM",
        Mode::Wfm => "WFM",
    };
    draw_medium_text(target,mode,Point::new(10,144),ACCENT)?;
    for (value, x) in [(settings.tuning_step(), 138)] {
        let mut label: String<16> = String::new();
        if value>=1000 {let _=write!(label,"{}kHz",value/1000);} else {let _=write!(label,"{}Hz",value); }
        draw_medium_text(target,&label,Point::new(x,144),ACCENT)?;
    }
    let mut gains: String<16> = String::new();
    if settings.gain().rf_auto {
        let _ = gains.push_str("A/");
    } else {
        let level = if settings.controls().input.actual(settings.frequency)
            == crate::controls::RfInput::Lf
        {
            settings.gain_profiles[2].rf
        } else {
            settings.gain().rf
        };
        let _ = write!(gains, "{}/", level);
    }
    if settings.gain().if_auto {
        let _ = gains.push('A');
    } else {
        let _ = write!(gains, "{}", settings.gain().if_code);
    }
    draw_medium_text(target,&gains,Point::new(266,144),ACCENT)?;
    draw_medium_text(target,&audio_label(settings,false),Point::new(394,144),ACCENT)?;
    Ok(())
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReceiverStatus {
    Starting,
    Ready,
    Fault,
    Searching,
}

pub const fn receiver_status(rf_ready: bool, speaker_primed: bool, fault: bool) -> ReceiverStatus {
    if fault {
        ReceiverStatus::Fault
    } else if rf_ready && speaker_primed {
        ReceiverStatus::Ready
    } else {
        ReceiverStatus::Starting
    }
}

/// Paint the relative signal meter and USB-recording indication.
pub fn draw_status<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    level: u8,
    recording: bool,
    ready: bool,
) -> Result<(), D::Error> {
    draw_status_state(
        target,
        level,
        recording,
        if ready {
            ReceiverStatus::Ready
        } else {
            ReceiverStatus::Fault
        },
    )
}

pub(crate) fn draw_charge<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    x: i32,
    charging: Option<bool>,
) -> Result<(), D::Error> {
    if charging == Some(true) {
        let c = PrimitiveStyle::with_fill(Rgb565::YELLOW);
        for (dx, y, w, h) in [(6, 2, 4, 5), (3, 6, 6, 4), (5, 10, 4, 4), (2, 13, 5, 5)] {
            Rectangle::new(Point::new(x + dx, y), Size::new(w, h))
                .into_styled(c)
                .draw(target)?;
        }
    }
    Ok(())
}

pub(crate) fn draw_recording<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    at: Point,
    active: bool,
) -> Result<(), D::Error> {
    use embedded_graphics::primitives::Circle;
    if !active {
        return Ok(());
    }
    Circle::new(at + Point::new(0, -11), 7)
        .into_styled(PrimitiveStyle::with_fill(Rgb565::RED))
        .draw(target)?;
    Text::new("REC", at + Point::new(10, 0), MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE))
        .draw(target)?;
    Ok(())
}

pub fn draw_status_state<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    level: u8,
    recording: bool,
    status: ReceiverStatus,
) -> Result<(), D::Error> {
    // This overlay can be refreshed independently of the rest of Home.
    // Clear old START/RX ERR/REC text as well as the previous meter width.
    Rectangle::new(Point::new(80, 81), Size::new(336, 25))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6)))
        .draw(target)?;
    let muted = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let active = PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24));
    Rectangle::new(Point::new(80, 89), Size::new(224, 12))
        .into_styled(muted)
        .draw(target)?;
    let width = 224 * u32::from(level.min(100)) / 100;
    if width != 0 {
        Rectangle::new(Point::new(80, 89), Size::new(width, 12))
            .into_styled(active)
            .draw(target)?;
    }
    draw_receiver_badges(target, recording, status)
}

fn draw_receiver_badges<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    recording: bool,
    status: ReceiverStatus,
) -> Result<(), D::Error> {
    if status != ReceiverStatus::Ready {
        let (label, color) = match status {
            ReceiverStatus::Starting => ("START", Rgb565::YELLOW),
            ReceiverStatus::Searching => ("SEARCH", Rgb565::YELLOW),
            ReceiverStatus::Fault => ("RX ERR", Rgb565::RED),
            ReceiverStatus::Ready => unreachable!(),
        };
        let text = MonoTextStyle::new(&FONT_10X20, color);
        Text::new(label, Point::new(350, 101), text).draw(target)?;
    }
    draw_recording(target, Point::new(310, 101), recording)
}

/// Draw either relative input level, or the nine 6 dB S-unit fragments.
pub(crate) fn draw_signal_meter<D: DrawTarget<Color=Rgb565>>(
    target:&mut D, panel:&Panel, settings:&Settings, label:Point, bar:Rectangle,
)->Result<(),D::Error> {
    let amateur=matches!(settings.mode,Mode::Usb|Mode::Lsb|Mode::Cw);
    let mut text=String::<16>::new();
    let mut segments=0;
    if amateur {
        if let Some(raw)=panel.rssi_q4 {
            let (s,over)=crate::lionel_meter::s_reading(raw,settings.frequency); segments=s;
            if over>0 { let _=write!(text,"S9+{}",over); } else { let _=write!(text,"S{}",s); }
        } else { let _=text.push_str("S--"); }
    } else { let _=text.push_str("SIGNAL"); }
    let color=if panel.squelched {DIM} else {ACCENT};
    Text::new(&text,label,MonoTextStyle::new(&FONT_10X20,if panel.squelched || amateur {color} else {Rgb565::WHITE})).draw(target)?;
    let off=PrimitiveStyle::with_fill(Rgb565::new(3,13,10));
    let on=PrimitiveStyle::with_fill(color);
    if amateur {
        for n in 0..9_u32 {
            let start=bar.size.width*n/9; let end=bar.size.width*(n+1)/9;
            Rectangle::new(bar.top_left+Point::new(start as i32,0),Size::new(end-start-2,bar.size.height))
                .into_styled(if n<u32::from(segments) {on} else {off}).draw(target)?;
        }
    } else {
        bar.into_styled(off).draw(target)?;
        Rectangle::new(bar.top_left,Size::new(bar.size.width*u32::from(panel.meter.min(100))/100,bar.size.height))
            .into_styled(on).draw(target)?;
    }
    Ok(())
}

pub fn draw_receive_status<D:DrawTarget<Color=Rgb565>>(
    target:&mut D,panel:&Panel,settings:&Settings,_level:u8,recording:bool,status:ReceiverStatus,
)->Result<(),D::Error> {
    Rectangle::new(Point::new(0,81),Size::new(416,25))
        .into_styled(PrimitiveStyle::with_fill(Rgb565::new(1,6,6))).draw(target)?;
    draw_signal_meter(target,panel,settings,Point::new(10,100),Rectangle::new(Point::new(80,89),Size::new(224,12)))?;
    draw_receiver_badges(target, recording, status)
}

/// The editor option corresponding to the last acknowledged receiver setting.
pub(crate) fn selected_index(screen: Screen, settings: &Settings) -> Option<usize> {
    match screen {
        Screen::Mode => Some(settings.mode.index()),
        Screen::Filter => settings
            .mode
            .filters()
            .iter()
            .position(|value| *value == settings.filter()),
        Screen::Step => [10, 100, 1_000, 10_000, 100_000]
            .iter()
            .position(|value| *value == settings.tuning_step()),
        Screen::Brightness => [35, 65, 100]
            .iter()
            .position(|value| *value == settings.brightness),
        Screen::Deemphasis => [50, 75]
            .iter()
            .position(|value| *value == settings.wfm_deemphasis_us),
        Screen::Rotation => Some(usize::from(settings.rotation)),
        Screen::RfInput => [2, 1, 3, 0]
            .iter()
            .position(|value| *value == settings.rf_input),
        Screen::Theme => Some(usize::from(settings.theme)),
        Screen::CwPitch => crate::lionel::CW_PITCHES
            .iter()
            .position(|value| *value == settings.cw_pitch),
        Screen::Squelch => None,
        Screen::Audio => None,
        _ => None,
    }
}

pub(crate) fn draw_device_info<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    info: DeviceInfo,
    portrait: bool,
) -> Result<(), D::Error> {
    fn capacity(bytes: u32) -> String<16> {
        let mut label = String::new();
        if bytes >= 1024 * 1024 {
            let _ = write!(label, "{} MiB", bytes / (1024 * 1024));
        } else {
            let _ = write!(label, "{} KiB", bytes / 1024);
        }
        label
    }

    let version = concat!("v", env!("CARGO_PKG_VERSION"));
    let timestamp = env!("LIONEL_BUILD_TIMESTAMP");
    let (date, time) = timestamp.split_once(' ').unwrap_or((timestamp, ""));
    let serial = info.cpu_serial.unwrap_or("Unavailable");
    let flash = info.flash_bytes.map(capacity);
    let psram = info.psram_bytes.map(capacity);
    if portrait {
        for (label,top) in [("Lionel",75),("Build",155),("CPU serial",280),("Flash",395)] {
            draw_medium_text(target,label,Point::new(6,top),ACCENT)?;
        }
        for (value,top) in [(version,110),(date,190),(time,225),(flash.as_deref().unwrap_or("Unknown"),430)] {
            draw_medium_text(target,value,Point::new(6,top),Rgb565::WHITE)?;
        }
        // The full 16-character serial needs two readable lines on 172px.
        let split=serial.len().min(8);
        draw_medium_text(target,&serial[..split],Point::new(6,315),Rgb565::WHITE)?;
        draw_medium_text(target,&serial[split..],Point::new(6,350),Rgb565::WHITE)?;
        if let Some(psram)=psram.as_deref() {
            draw_medium_text(target,"PSRAM",Point::new(6,475),ACCENT)?;
            draw_medium_text(target,psram,Point::new(6,510),Rgb565::WHITE)?;
        }
    } else {
        draw_medium_text(target,"Lionel",Point::new(148,4),ACCENT)?;
        draw_medium_text(target,version,Point::new(255,4),Rgb565::WHITE)?;
        for (label,value,top,column) in [("Build",timestamp,42,268),("CPU serial",serial,77,318),("Flash",flash.as_deref().unwrap_or("Unknown"),112,238)] {
            draw_medium_text(target,label,Point::new(148,top),ACCENT)?;
            draw_medium_text(target,value,Point::new(column,top),Rgb565::WHITE)?;
        }
        if let Some(psram)=psram.as_deref() {
            draw_medium_text(target,"PSRAM",Point::new(360,112),ACCENT)?;
            draw_medium_text(target,psram,Point::new(455,112),Rgb565::WHITE)?;
        }
    }
    Ok(())
}

pub(crate) fn draw_decoder_presets<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    let Some(kind) = panel.decoder else {
        return Ok(());
    };
    let presets = panel.decoder_presets();
    let pages = presets.len().div_ceil(PRESETS_PER_PAGE);
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let accent = MonoTextStyle::new(&FONT_10X20, Rgb565::new(18, 60, 24));
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let mut heading = String::<16>::new();
    let _ = write!(heading, "{} USB DIAL", kind.name());
    let mut page = String::<16>::new();
    let _ = write!(page, "{}/{}", panel.preset_page + 1, pages);
    let (heading_pos, page_pos, error_pos) = if portrait {
        (
            Point::new(10, 567),
            Point::new(10, 596),
            Point::new(10, 625),
        )
    } else {
        heading.clear();
        let _ = write!(heading, "{} USB", kind.name());
        (Point::new(10, 29), Point::new(10, 56), Point::new(10, 101))
    };
    Text::new(&heading, heading_pos, accent).draw(target)?;
    Text::new(&page, page_pos, text).draw(target)?;
    if panel.preset_failed {
        Text::new("TUNE FAILED", error_pos, text).draw(target)?;
    }
    for index in 0..6 {
        let preset = if index < PRESETS_PER_PAGE {
            presets.get(panel.preset_page * PRESETS_PER_PAGE + index)
        } else {
            None
        };
        let label = match (index, preset) {
            (_, Some(preset)) => preset.band,
            (4, _) if panel.preset_page > 0 => "PREV",
            (5, _) if panel.preset_page + 1 < pages => "NEXT",
            _ => continue,
        };
        let (x, y, w, h) = if portrait {
            (5, 60 + index as i32 * 80, 162, 72)
        } else {
            (
                129 + (index % 3) as i32 * 171,
                1 + (index / 3) as i32 * 86,
                169,
                84,
            )
        };
        Rectangle::new(Point::new(x, y), Size::new(w, h))
            .into_styled(fill)
            .draw(target)?;
        if let Some(preset) = preset {
            let style = if settings.frequency == preset.hz && settings.mode == Mode::Usb {
                accent
            } else {
                text
            };
            Text::new(label, Point::new(x + 7, y + 27), style).draw(target)?;
            draw_decoder_frequency(target, preset.hz, Point::new(x + 7, y + 53), style)?;
        } else {
            Text::new(label, Point::new(x + 7, y + 44), text).draw(target)?;
        }
        if portrait && panel.pressed_key() == Some(index as u8 + 1) {
            Rectangle::new(Point::new(x + 1, y + 1), Size::new(w - 2, h - 2))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
                .draw(target)?;
        }
    }
    Ok(())
}

pub(crate) fn draw_decoder_frequency<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    frequency: u32,
    point: Point,
    style: MonoTextStyle<'_, Rgb565>,
) -> Result<(), D::Error> {
    let mut dial = String::<16>::new();
    let _ = write!(dial, "{} MHz", crate::lionel::frequency_label(frequency));
    Text::new(&dial, point, style).draw(target)?;
    Ok(())
}

const STATION_SELECT_KEY: u8 = 16;

pub(crate) fn station_selector_bounds(portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(5, 7), Size::new(162, 58))
    } else {
        Rectangle::new(Point::new(142, 7), Size::new(224, 54))
    }
}

fn station_option_bounds(portrait: bool, index: usize) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(5, 60 + index as i32 * 80), Size::new(162, 72))
    } else {
        Rectangle::new(
            Point::new(129 + (index % 3) as i32 * 171, 1 + (index / 3) as i32 * 86),
            Size::new(169, 84),
        )
    }
}

fn draw_station_button<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, station: crate::lionel_decoder::DecoderKind, bounds: Rectangle,
    selected: bool,
) -> Result<(), D::Error> {
    use embedded_graphics::text::Alignment;
    let Some(hz) = station.station_frequency() else { return Ok(()) };
    let mut frequency = String::<16>::new();
    let _ = write!(frequency, "{}.{} kHz", hz / 1000, hz % 1000 / 100);
    bounds.into_styled(PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10))).draw(target)?;
    let center = bounds.center();
    Text::with_alignment(station.name(), center + Point::new(0, -3),
        MonoTextStyle::new(&FONT_10X20, if selected { ACCENT } else { Rgb565::WHITE }),
        Alignment::Center).draw(target)?;
    Text::with_alignment(&frequency, center + Point::new(0, 19),
        MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE), Alignment::Center).draw(target)?;
    Ok(())
}

pub(crate) fn draw_station_decoder<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, panel: &Panel, settings: &Settings, portrait: bool,
) -> Result<(), D::Error> {
    crate::lionel_drm::draw_playback_volume(target, panel, settings, portrait)?;
    if let Some(station) = panel.decoder {
        let bounds = station_selector_bounds(portrait);
        draw_station_button(target, station, bounds, true)?;
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, STATION_SELECT_KEY, bounds)?;
        }
        let (x, y, columns, rows) = if portrait { (8, 96, 15, 17) } else { (145, 82, 48, 4) };
        let text = if station.rtty_shift().is_some() {
            recent_rtty_lines(&panel.decoder_text, columns, rows)
        } else {
            panel.decoder_text.as_str()
        };
        draw_decoder_text(target, text, x, y, columns, rows)?;
    }
    Ok(())
}

// Keep the newest text visible as the rolling buffer wraps or receives newlines.
fn recent_rtty_lines(text: &str, columns: usize, rows: usize) -> &str {
    let mut starts = heapless::Deque::<usize, 17>::new();
    let _ = starts.push_back(0);
    let mut width = 0;
    for (index, ch) in text.char_indices() {
        if ch == '\n' || width == columns {
            if starts.len() == rows {
                starts.pop_front();
            }
            let _ = starts.push_back(index + if ch == '\n' { 1 } else { 0 });
            width = 0;
        }
        width += usize::from(ch != '\n');
    }
    &text[*starts.front().unwrap()..]
}

pub(crate) fn draw_station_options<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, panel: &Panel, portrait: bool,
) -> Result<(), D::Error> {
    if let Some(current) = panel.decoder {
        for (i, &station) in current.station_choices().iter().enumerate() {
            let bounds = station_option_bounds(portrait, i);
            draw_station_button(target, station, bounds, station == current)?;
            if portrait {
                crate::lionel_portrait::press_outline(target, panel, i as u8 + 1, bounds)?;
            }
        }
    }
    Ok(())
}

fn draw_content<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    let screen = panel.screen;
    if screen == Screen::Home {
        let shown=Settings { muted: settings.muted || panel.quick_muted, ..*settings };
        draw_home(target, &shown)?;
        draw_signal_meter(target,panel,settings,Point::new(10,100),Rectangle::new(Point::new(80,89),Size::new(224,12)))?;
        let outline = PrimitiveStyle::with_stroke(Rgb565::WHITE, 1);
        Rectangle::new(Point::new(602, 4), Size::new(30, 14))
            .into_styled(outline)
            .draw(target)?;
        Rectangle::new(Point::new(632, 8), Size::new(3, 6))
            .into_styled(PrimitiveStyle::with_fill(Rgb565::WHITE))
            .draw(target)?;
        if let Some(mv) = panel.battery_mv {
            let bars = panel.battery_bars.unwrap_or_else(||crate::lionel::battery_bars(mv));
            for n in 0..bars {
                Rectangle::new(Point::new(605 + i32::from(n) * 6, 7), Size::new(4, 8))
                    .into_styled(PrimitiveStyle::with_fill(Rgb565::new(18, 60, 24)))
                    .draw(target)?;
            }
        }
        draw_charge(target, 578, panel.charging)?;
        let mut label: String<20> = String::new();
        if let Some(t) = panel.clock.filter(|t| t.valid) {
            let _ = write!(label, "{:02}:{:02}:{:02}", t.hour, t.minute, t.second);
        }
        Text::new(
            &label,
            Point::new(496, 17),
            MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE),
        )
        .draw(target)?;
        return Ok(());
    }
    let background = PrimitiveStyle::with_fill(Rgb565::new(1, 6, 6));
    let button = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    Rectangle::new(Point::zero(), Size::new(640, 172))
        .into_styled(background)
        .draw(target)?;
    if screen.is_drm_playback() {
        return crate::lionel_drm::draw(target, panel, settings, false);
    }
    if screen == Screen::StationDecoder {
        return draw_station_decoder(target, panel, settings, false);
    }
    Rectangle::new(Point::new(1, 1), Size::new(126, 170))
        .into_styled(button)
        .draw(target)?;
    draw_menu_label(target,if screen==Screen::Frequency {"CANCEL"} else {"BACK"},
        Rectangle::new(Point::new(1,105),Size::new(126,65)),Rgb565::WHITE)?;
    if screen == Screen::Settings || screen == Screen::SettingsMore {
        draw_menu_label(target,panel.save_label(*settings),Rectangle::new(Point::new(1,1),Size::new(126,84)),Rgb565::WHITE)?;
    }
    if screen == Screen::Filter {
        draw_menu_label(target, &filter_mode_label(settings),
            Rectangle::new(Point::new(132, 89), Size::new(504, 76)), Rgb565::WHITE)?;
    }
    if screen == Screen::DeviceInfo {
        return draw_device_info(target, panel.device_info, false);
    }
    if screen == Screen::DecoderPresets {
        return draw_decoder_presets(target, panel, settings, false);
    }
    if screen == Screen::DecoderStations {
        return draw_station_options(target, panel, false);
    }
    if matches!(screen,Screen::Gain|Screen::LfAntenna) {return draw_gain_screen(target,panel,settings,false,screen==Screen::LfAntenna);}
    if matches!(screen, Screen::Audio | Screen::Squelch) {
        return draw_level_screen(target, panel, settings);
    }
    if screen == Screen::Frequency {
        Rectangle::new(Point::new(1,1),Size::new(126,170)).into_styled(background).draw(target)?;
        Rectangle::new(Point::new(1,1),Size::new(126,64)).into_styled(button).draw(target)?;
        Text::new("CANCEL",Point::new(15,40),text).draw(target)?;
        let enabled=panel.entry_frequency().is_some();
        Rectangle::new(Point::new(1,71),Size::new(126,100))
            .into_styled(PrimitiveStyle::with_fill(if enabled {Rgb565::new(3,13,10)} else {Rgb565::new(6,12,6)})).draw(target)?;
        Text::new("ENTER",Point::new(15,93),MonoTextStyle::new(&FONT_10X20,if enabled {Rgb565::WHITE} else {Rgb565::new(16,32,16)})).draw(target)?;
        Text::new(&panel.entry,Point::new(12,125),text).draw(target)?;
        Text::new("MHz",Point::new(15,157),text).draw(target)?;
        for (visual,index) in HORIZONTAL_FREQUENCY_KEYS.into_iter().enumerate() {
            let x=128+(visual%6) as i32*85;let y=(visual/6) as i32*86;
            Rectangle::new(Point::new(x+1,y+1),Size::new(83,84)).into_styled(button).draw(target)?;
            draw_large_key(target,FREQUENCY_KEYS[index],Point::new(x+32,y+20))?;
        }
        return Ok(());
    }
    if screen == Screen::FmAnalysis {
        return crate::lionel_analyzer_ui::draw_fm(target, panel, settings, false);
    }
    if screen == Screen::DrmSpectrum {
        return crate::lionel_analyzer_ui::draw_spectrum(target, panel, settings);
    }
    if screen == Screen::DrmTestInfo {
        return crate::lionel_analyzer_ui::draw_drm_test_info(target, panel, settings);
    }
    if matches!(screen, Screen::Decoder | Screen::RdsDetails) {
        if let Some(kind) = panel.decoder {
            Text::new(kind.name(), Point::new(145, 40), text).draw(target)?;
            draw_decoder_text(target, &panel.decoder_text, 145, 65, 32, 4)?;
            let presets = !panel.decoder_presets().is_empty();
            if presets {
                draw_decoder_frequency(target, settings.frequency, Point::new(300, 40), text)?;
            }
            if presets {
                Rectangle::new(Point::new(470, 2), Size::new(168, 82))
                    .into_styled(button)
                    .draw(target)?;
                Text::new("SETTINGS", Point::new(490, 49), text).draw(target)?;
            }
            if panel.decoder_page_count > 1 {
                Rectangle::new(Point::new(470, 88), Size::new(168, 82))
                    .into_styled(button)
                    .draw(target)?;
                Text::new("MORE", Point::new(490, 135), text).draw(target)?;
            }
        }
        return Ok(());
    }
    let labels = match screen {
        Screen::More if cfg!(feature = "basic-receiver") => ["SETTINGS", "", "", "", "", ""],
        Screen::More => ["DECODERS", "SETTINGS", "FM ANALYSIS", "RDS",
            if panel.drm_available { "DRM TEST" } else { "" }, ""],
        Screen::Decoders => ["FT8", "DCF", "PINNEBERG", "RDS", "", "MORE"],
        Screen::DecodersMore => [
            "FT4",
            "WSPR",
            if panel.drm_available { "DRM B" } else { "" },
            "FST4W-120",
            if panel.drm_available { "DRM E" } else { "" },
            "MORE",
        ],
        Screen::DecodersExtra => [
            "SITOR-B",
            "JS8 NORMAL",
            if cfg!(feature = "freedv") {
                "FREEDV 700D"
            } else {
                ""
            },
            if cfg!(feature = "freedv") {
                "FREEDV 1600"
            } else {
                ""
            },
            "",
            "",
        ],
        Screen::Drm | Screen::DrmServices | Screen::DrmJournaline => unreachable!(),
        Screen::Decoder => unreachable!(),
        Screen::FmAnalysis | Screen::RdsDetails | Screen::DrmSpectrum | Screen::DrmTestInfo => unreachable!(),
        Screen::DecoderPresets => unreachable!(),
        Screen::Mode => ["LSB", "USB", "CW", settings.am_detector.mode_label(), "NFM", "WFM"],
        Screen::Filter => match settings.mode {
            Mode::Lsb | Mode::Usb => ["1800 Hz", "2400 Hz", "3000 Hz", "", "", ""],
            Mode::Cw => ["250 Hz", "500 Hz", "800 Hz", "", "", ""],
            Mode::Am => ["2500 Hz", "3500 Hz", "4500 Hz", "", "", ""],
            Mode::Nfm => ["2200 Hz", "2700 Hz", "3000 Hz", "", "", ""],
            Mode::Wfm => ["8 kHz", "12 kHz", "15 kHz", "", "", ""],
        },
        Screen::Step => ["10 Hz", "100 Hz", "1 kHz", "10 kHz", "100 kHz", ""],
        Screen::Audio => unreachable!(),
        Screen::Settings => [
            "FILTER",
            "BRIGHTNESS",
            "TIME",
            "ROTATION",
            "COLOR",
            "MORE",
        ],
        Screen::SettingsMore => [
            "DEEMPHASIS",
            "RF INPUT",
            "DEVICE INFO",
            "CW PITCH",
            "LF ANTENNA",
            "",
        ],
        Screen::DeviceInfo => unreachable!(),
        Screen::RfInput => ["HF", "LF", "VHF", "AUTO", "", ""],
        Screen::Gain | Screen::LfAntenna => unreachable!(),
        Screen::Brightness => ["35%", "65%", "100%", "", "", ""],
        Screen::Deemphasis => ["50 us", "75 us", "", "", "", ""],
        Screen::Rotation => ["0 DEG", "90 DEG", "180 DEG", "270 DEG", "AUTO", ""],
        Screen::Theme => ["AURORA", "AMBER NIGHT", "OCEAN", "RUBY", "DAYLIGHT", ""],
        Screen::Time => ["HOUR -", "HOUR +", "MIN -", "MIN +", "SEC = 0", ""],
        Screen::CwPitch => CW_PITCH_LABELS,
        Screen::Squelch => unreachable!(),
        Screen::Frequency => unreachable!(),
        Screen::Home => unreachable!(),
        Screen::Splash => unreachable!(),
        Screen::StationDecoder | Screen::DecoderStations => unreachable!(),
    };
    let highlighted = panel.highlighted_choice(settings, &labels);
    for (index, label) in labels.into_iter().enumerate() {
        if label.is_empty() {
            continue;
        }
        let x = 128 + (index % 3) as i32 * 171;
        let y = (index / 3) as i32 * 86;
        Rectangle::new(Point::new(x + 1, y + 1), Size::new(169, 84))
            .into_styled(button)
            .draw(target)?;
        if highlighted == Some(index) {
            Rectangle::new(Point::new(x + 3, y + 3), Size::new(165, 80))
                .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
                .draw(target)?;
        }
        if screen==Screen::Mode {draw_large_key(target,label,Point::new(x+(171-label.len() as i32*20)/2,y+22))?;}
        else {draw_menu_label(target,label,Rectangle::new(Point::new(x+1,y+1),Size::new(169,84)),Rgb565::WHITE)?;}
    }
    if screen == Screen::Time {
        let mut label: String<16> = String::new();
        if let Some(t) = panel.clock.filter(|t| t.valid) {
            let _ = write!(label, "{:02}:{:02}:{:02}", t.hour, t.minute, t.second);
        } else {
            let _ = label.push_str("--:--:--");
        }
        draw_medium_text(target,&label,Point::new(480,128),Rgb565::WHITE)?;
    }
    Ok(())
}

pub(crate) fn draw_splash<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    clip: &Rectangle,
) -> Result<(), D::Error> {
    const ART_BYTES: &[u8] = include_bytes!("splash/lionel-tagline.rgb565");
    const ART: ImageRawBE<Rgb565> = ImageRawBE::new(ART_BYTES, 512);
    let background = Rgb565::from(RawU16::new(u16::from_be_bytes([ART_BYTES[0], ART_BYTES[1]])));
    let position = Point::new(
        (640 - ART.size().width as i32) / 2,
        (172 - ART.size().height as i32) / 2,
    );
    target.fill_solid(clip, background)?;
    let visible = clip.intersection(&Rectangle::new(position, ART.size()));
    let subsection = ART.sub_image(&Rectangle::new(visible.top_left - position, visible.size));
    Image::new(&subsection, visible.top_left).draw(target)
}

/// Render the current screen with a visible outline while a key is held.
#[inline(never)]
#[cfg_attr(all(target_arch = "arm", not(feature = "drm-hf")), unsafe(link_section = ".data.ram_func"))]
pub fn draw<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
) -> Result<(), D::Error> {
    if panel.screen == Screen::Splash {
        let clip = target.bounding_box();
        return draw_splash(target, &clip);
    }
    let target = &mut ThemeTarget::new(target, settings.theme);
    if panel.display_orientation() % 2 == 1 {
        return crate::lionel_portrait::draw(
            target,
            panel,
            settings,
            panel.meter,
            panel.recording,
            panel.ready,
        );
    }
    draw_content(target, panel, settings)?;
    let show_press_outline = if panel.is_choice_screen() {
        panel.pressed_key() == Some(0) // Back is separate from the choices.
    } else {
        !(matches!(panel.screen, Screen::Audio | Screen::Squelch)
            && !settings.squelch_is_enabled()
            && panel.pressed_key() == Some(16))
    };
    if let Some(bounds) = panel.pressed_bounds().filter(|_| show_press_outline) {
        Rectangle::new(
            bounds.top_left + Point::new(2, 2),
            bounds.size - Size::new(4, 4),
        )
        .into_styled(PrimitiveStyle::with_stroke(Rgb565::new(18, 60, 24), 2))
        .draw(target)?;
    }
    Ok(())
}

impl Panel {
    pub fn display_orientation(&self) -> u8 {
        match self.screen {
            Screen::Splash => 2,
            Screen::DrmSpectrum | Screen::DrmTestInfo => self.orientation & 2,
            _ => self.orientation.min(3),
        }
    }

    /// Logical bounds of the held key, used for clipped press feedback.
    pub fn pressed_bounds(&self) -> Option<Rectangle> {
        if !self.inside_pressed {
            return None;
        }
        let Some((screen, key)) = self.pressed.filter(|(screen, _)| *screen == self.screen) else {
            return None;
        };
        if screen.has_playback_controls()
            && let Some(bounds) = crate::lionel_drm::playback_control_bounds(false, key)
        {
            return Some(bounds);
        }
        if screen == Screen::StationDecoder && key == STATION_SELECT_KEY {
            return Some(station_selector_bounds(false));
        }
        if matches!(screen, Screen::Audio | Screen::Squelch) {
            match key {
                AUDIO_AGC => return Some(AUDIO_AGC_BOUNDS),
                AUDIO_COMPACT_SQUELCH => return Some(AUDIO_COMPACT_SQUELCH_BOUNDS),
                AUDIO_SQUELCH => return Some(AUDIO_SQUELCH_BOUNDS),
                _ => {}
            }
        }
        let (x, y, width, height) = if screen == Screen::Home {
            match key {
                k if k == Action::EnterFrequency as u8 => (0, 0, 416, 80),
                k if k == Action::TuneDown as u8 => (416, 24, 112, 88),
                k if k == Action::TuneUp as u8 => (528, 24, 112, 88),
                k if k >= Action::Mode as u8 && k <= Action::Settings as u8 => {
                    (i32::from(k - Action::Mode as u8) * 128, 112, 128, 60)
                }
                _ => return None,
            }
        } else if screen == Screen::Frequency {
            match key {
                0 => (0,0,128,66),
                13 => (0,70,128,102),
                1..=12 => {
                    let index=HORIZONTAL_FREQUENCY_KEYS.iter().position(|&i|i==usize::from(key-1)).unwrap() as i32;
                    (128 + index % 6 * 85, index / 6 * 86, 85, 86)
                }
                _ => return None,
            }
        } else if screen == Screen::DrmSpectrum && matches!(key, 2 | 3 | 4) {
            match key {
                2 => (272, 0, 106, 35),
                3 => (378, 0, 106, 35),
                _ => (484, 0, 156, 35),
            }
        } else if screen == Screen::DrmTestInfo && key == 3 {
            (486, 133, 154, 39)
        } else if screen == Screen::Drm && (4..=6).contains(&key) {
            (129 + i32::from(key - 4) * 171, 123, 169, 47)
        } else if screen == Screen::DrmServices && key != 0 {
            let index = i32::from(key - 1);
            (129 + index % 3 * 171, 29 + index / 3 * 72, 169, 56)
        } else if matches!(screen,Screen::Gain|Screen::LfAntenna) && matches!(key,14|16) {
            (304,if key==14 {40} else {126},320,34)
        } else if screen==Screen::Gain && matches!(key,1|2) {
            (144,if key==1 {4} else {90},140,80)
        } else if key==14 && matches!(screen,Screen::Audio|Screen::Squelch) {
            (144,25,480,54)
        } else if key==16 && matches!(screen,Screen::Audio|Screen::Squelch) {
            (304,126,320,39)
        } else if key == 0 {
            (0, 0, 128, 172)
        } else {
            let index = i32::from(key - 1);
            (128 + index % 3 * 171, index / 3 * 86, 171, 86)
        };
        Some(Rectangle::new(Point::new(x, y), Size::new(width, height)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn station_info_keeps_profile_and_paging_across_automatic_scans() {
        use crate::lionel_decoder::DecoderKind;
        use crate::lionel_drm::{ScanStage, Service, Status};
        let mut panel = Panel::default();
        panel.screen = Screen::More;
        panel.orientation = 1;
        panel.drm_available = true;
        let settings = Settings { frequency: 99_100_000, ..Settings::default() };
        let tap = |p: &mut Panel, x, y| {
            p.down(x, y);
            p.up(x, y, settings);
        };
        tap(&mut panel, 350, 130);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmSpectrumE));
        assert_eq!(panel.display_orientation(), 0);
        tap(&mut panel, 550, 17);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmInfoE));
        assert_eq!(panel.display_orientation(), 0);
        assert_eq!(panel.key(414, 151), None);
        assert_eq!(panel.key(550, 151), None);
        let mut status = Status { carriers: Some(213), ..Status::default() };
        for id in [1, 2] {
            status.services.push(Service {
                id, service_id: Some(u32::from(id)), ..Service::default()
            }).unwrap();
        }
        panel.update_station_scan(ScanStage::Complete, status.clone());
        tap(&mut panel, 550, 151);
        assert_eq!(panel.scan_service, 1);
        panel.update_station_scan(ScanStage::Decoding, Status::default());
        assert_eq!(panel.drm.carriers, Some(213));
        assert_eq!(panel.drm.services[panel.scan_service].id, 2);
        let mut partial = status.clone();
        partial.services.pop();
        panel.update_station_scan(ScanStage::Partial, partial);
        assert_eq!(panel.drm.services.len(), 2);
        assert_eq!(panel.drm.services[panel.scan_service].id, 2);
        panel.update_station_scan(ScanStage::Complete, Status::default());
        assert_eq!(panel.scan_stage, ScanStage::NoNewInfo);
        status.services.swap(0, 1);
        panel.update_station_scan(ScanStage::Complete, status);
        assert_eq!(panel.scan_service, 0);
        assert_eq!(panel.drm.services[panel.scan_service].id, 2);
        tap(&mut panel, 60, 100);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmSpectrumE));
        tap(&mut panel, 320, 17);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmSpectrumB));
        tap(&mut panel, 550, 17);
        assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmInfoB));
        assert!(panel.drm.services.is_empty());
    }

    fn key_character(panel:&mut Panel, settings:Settings, ch:u8)->Option<Settings> {
        let i=FREQUENCY_KEYS.iter().position(|s| s.as_bytes()[0]==ch).unwrap();
        let (x,y)=frequency_key_point(i);
        panel.down(x,y); panel.up(x,y,settings)
    }
    #[test]
    fn frequency_emphasis_matches_step_and_only_suppresses_leading_mhz_zeros() {
        for (mode,hz,step,muted) in [
            (Mode::Wfm,98_300_000,50_000,&[0,5,6,7,8][..]),
            (Mode::Wfm,98_300_000,100_000,&[0,4,5,6,7,8][..]),
            (Mode::Usb,14_074_000,100,&[0,7,8][..]),
            (Mode::Cw,137_000,10,&[0,1,8][..]),
        ] {
            let mut settings=Settings {mode,frequency:hz,..Settings::default()};settings.set_tuning_step(step);
            for index in 0..9 {assert_eq!(frequency_digit_dimmed(&settings,index),muted.contains(&index),"{mode:?} {step} {index}");}
        }
        let settings=Settings {frequency:100_000_000,..Settings::default()};
        assert!(!frequency_digit_dimmed(&settings,1));
        assert_eq!(audio_label(&settings,false),"55% S");
    }

    #[test]
    fn home_audio_shows_agc_and_squelch_independently() {
        let mut settings = Settings { mode: Mode::Usb, volume: 100, ..Settings::default() };
        assert_eq!(audio_label(&settings, false), "100% AS");
        settings.set_squelch_enabled(false);
        assert_eq!(audio_label(&settings, false), "100% A");
        settings.cycle_audio_agc();
        assert_eq!(audio_label(&settings, false), "100%");
        settings.set_squelch_enabled(true);
        assert_eq!(audio_label(&settings, true), "MUTE S");
    }

    #[test]
    fn horizontal_key_columns_and_left_buttons_match_the_display() {
        let mut panel=Panel::default();panel.screen=Screen::Frequency;
        for (column,chars) in ["12","34","56","78","90",".<"].into_iter().enumerate() {
            for (row,ch) in chars.chars().enumerate() {
                let key=panel.key(128+column as u16*85+35,row as u16*86+40).unwrap();
                assert_eq!(FREQUENCY_KEYS[usize::from(key-1)].chars().next(),Some(ch));
            }
        }
        assert_eq!(panel.key(20,20),Some(0));
        assert_eq!(panel.key(20,100),None);
        for ch in b"98.3" {key_character(&mut panel,Settings::default(),*ch);}
        assert_eq!(panel.key(20,100),Some(13));
    }

    #[test]
    fn keypad_accepts_whole_hz_only_and_keeps_invalid_full_entries_editable() {
        let settings=Settings::default();
        for (text,expected) in [("14.200049",14_200_049),("0.070000",70_000),("130.000000",130_000_000)] {
            let mut panel=Panel::default(); panel.screen=Screen::Frequency;
            let mut result=None;
            for ch in text.bytes() { result=key_character(&mut panel,settings,ch).or(result); }
            assert_eq!(result.unwrap().frequency,expected); assert_eq!(panel.screen,Screen::Home);
        }
        let mut panel=Panel::default(); panel.screen=Screen::Frequency;
        for ch in b"130.000001" { assert!(key_character(&mut panel,settings,*ch).is_none()); }
        assert!(panel.entry_frequency().is_none());
        let before=panel.entry.clone();
        key_character(&mut panel,settings,b'7'); assert_eq!(panel.entry(),before);
        panel.down(20,100); assert!(panel.pressed_bounds().is_none());
        assert!(panel.up(20,100,settings).is_none()); assert_eq!(panel.screen,Screen::Frequency);
        key_character(&mut panel,settings,b'<');
        assert_eq!(key_character(&mut panel,settings,b'0').unwrap().frequency,130_000_000);
    }
    #[test]
    fn keypad_does_not_silently_truncate_an_out_of_range_integer() {
        let settings=Settings::default();
        let mut panel=Panel::default(); panel.screen=Screen::Frequency;
        for ch in b"1000" { assert!(key_character(&mut panel,settings,*ch).is_none()); }
        assert_eq!(panel.entry(),"1000");
        assert!(panel.entry_frequency().is_none());
        panel.down(20,100); assert!(panel.up(20,100,settings).is_none());
        assert_eq!(panel.screen,Screen::Frequency);
    }

    #[test]
    fn playback_volume_and_back_work_after_drifting_off_in_each_rotation() {
        use crate::lionel::{requires_rf_restart, volume_step};
        use crate::lionel_drm::{VOLUME_DOWN, VOLUME_UP, playback_control_bounds};
        use crate::lionel_touch::{Contact, Point as TouchPoint, Tracker};

        for (screen, parent) in [
            (Screen::Drm, Screen::DecodersMore),
            (Screen::DrmServices, Screen::Drm),
            (Screen::DrmJournaline, Screen::Drm),
            (Screen::StationDecoder, Screen::Decoders),
        ] {
            for orientation in 0..4 {
                let mut panel = Panel { screen, orientation, ..Panel::default() };
                let mut tracker = Tracker::default();
                let native_point = |key| {
                    let point = playback_control_bounds(orientation % 2 == 1, key).unwrap().center();
                    let (x, y) = (point.x as u16, point.y as u16);
                    let (x, y) = match orientation {
                        1 => (639 - y, x),
                        2 => (639 - x, 171 - y),
                        3 => (y, 171 - x),
                        _ => (x, y),
                    };
                    TouchPoint { x, y }
                };
                let before = Settings { volume: 50, ..Settings::default() };
                let down = native_point(VOLUME_DOWN);
                let up = native_point(VOLUME_UP);
                let back = native_point(0);
                for (point, end, increase) in [(down, back, false), (up, down, true)] {
                    assert!(tracker.update(&mut panel, Contact::Pressed(point), before).is_none());
                    assert!(tracker.update(&mut panel, Contact::Single(end), before).is_none());
                    let after = tracker.update(&mut panel, Contact::Lifted(end), before).unwrap();
                    assert_eq!(after, Settings { volume: volume_step(50, increase), ..before });
                    assert!(!requires_rf_restart(before, after, true));
                    assert_eq!(panel.screen, screen);
                }
                tracker.update(&mut panel, Contact::Pressed(back), before);
                tracker.update(&mut panel, Contact::Single(up), before);
                assert!(tracker.update(&mut panel, Contact::Released, before).is_none());
                assert_eq!(panel.screen, parent);
            }
        }
    }

    #[test]
    fn volume_slider_has_quiet_endpoints_and_squelch_is_continuous() {
        let settings=Settings::default(); let mut p=Panel::default(); p.screen=Screen::Audio;
        p.down(168,76); assert_eq!(p.slider_drag(168,settings).unwrap().volume,0);
        assert_eq!(p.slider_drag(608,settings).unwrap().volume,100);
        p.screen=Screen::Audio; p.down(464,141);
        assert_eq!(p.slider_drag(464,settings).unwrap().squelch_level(),50);
        assert_eq!(p.slider_drag(608,settings).unwrap().squelch_level(),100);
    }

    #[test]
    fn opening_audio_converts_legacy_mute_to_silent_slider() {
        let settings = Settings { muted: true, ..Settings::default() };
        let mut panel = Panel::default();
        panel.down(450,140);
        let changed = panel.up(450,140,settings).unwrap();
        assert_eq!(panel.screen,Screen::Audio);
        assert!(!changed.muted);
        assert_eq!(changed.volume,0);
    }

    #[test]
    fn receiver_status_requires_primed_speaker_and_reports_faults() {
        assert_eq!(
            receiver_status(false, false, false),
            ReceiverStatus::Starting
        );
        assert_eq!(
            receiver_status(true, false, false),
            ReceiverStatus::Starting
        );
        assert_eq!(receiver_status(true, true, false), ReceiverStatus::Ready);
        assert_eq!(receiver_status(true, true, true), ReceiverStatus::Fault);
    }

    #[test]
    fn save_indicator_tracks_applied_and_persisted_settings() {
        let mut panel = Panel::default();
        let original = Settings::default();
        let mut changed = original;
        changed.frequency += 100;
        assert_eq!(panel.save_label(original), "UNSAVED");
        assert!(panel.set_saved_settings(Some(original)));
        panel.save_completed(true);
        assert_eq!(panel.save_label(original), "SAVED");
        panel.settings_changed();
        assert_eq!(panel.save_label(changed), "UNSAVED");
        assert_eq!(panel.save_label(original), "SAVED");
        panel.save_completed(false);
        assert_eq!(panel.save_label(changed), "SAVE FAILED");
        panel.settings_changed();
        assert_eq!(panel.save_label(changed), "UNSAVED");
        panel.set_saved_settings(Some(changed));
        panel.save_completed(true);
        assert_eq!(panel.save_label(changed), "SAVED");
    }

    #[test]
    fn editors_mark_the_acknowledged_values() {
        let mut settings = Settings {
            mode: Mode::Usb,
            ..Settings::default()
        };
        assert_eq!(selected_index(Screen::Mode, &settings), Some(1));
        assert_eq!(selected_index(Screen::Filter, &settings), Some(1));
        assert_eq!(selected_index(Screen::Step, &settings), Some(1));
        assert_eq!(selected_index(Screen::Brightness, &settings), Some(2));
        assert_eq!(selected_index(Screen::Deemphasis, &settings), Some(0));
        assert_eq!(selected_index(Screen::CwPitch, &settings), Some(2));
        assert_eq!(selected_index(Screen::Squelch, &settings), None);
        assert_eq!(selected_index(Screen::Audio, &settings), None);
        settings.mode = Mode::Wfm;
        settings.set_filter(15_000);
        settings.muted = true;
        assert_eq!(selected_index(Screen::Mode, &settings), Some(5));
        assert_eq!(selected_index(Screen::Filter, &settings), Some(2));
        assert_eq!(selected_index(Screen::Audio, &settings), None);
    }

    #[test]
    fn both_fm_modes_expose_and_apply_squelch() {
        for mode in [Mode::Nfm, Mode::Wfm] {
            let settings = Settings {
                mode,
                ..Settings::default()
            };
            let mut panel = Panel::default();
            panel.down(450, 160);
            panel.up(450, 160, settings);
            assert_eq!(panel.screen, Screen::Audio);
            panel.down(392, 141);
            let changed = panel.up(392, 141, settings).unwrap();
            assert_eq!(changed.squelch_level(), 25);
            assert_eq!(panel.screen, Screen::Audio);
            assert_eq!(changed.volume,settings.volume);
        }
    }

    #[test]
    fn main_step_cycles_in_place_and_ssb_shares_its_group() {
        for (mode,expected) in [(Mode::Wfm,&[50_000,100_000][..]),(Mode::Usb,&[1_000,10,100][..]),(Mode::Lsb,&[1_000,10,100][..]),(Mode::Am,&[10_000,1_000][..]),(Mode::Nfm,&[10_000,1_000][..])] {
            let mut settings=Settings {mode,..Settings::default()};
            let mut panel=Panel::default();
            for step in expected {panel.down(180,140);settings=panel.up(180,140,settings).unwrap(); assert_eq!(settings.tuning_step(),*step);assert_eq!(panel.screen,Screen::Home);}
        }
    }

    #[test]
    fn disabling_squelch_preserves_threshold_and_blocks_slider_edits() {
        let settings=Settings {squelch:[37;6],..Settings::default()};
        let mut panel=Panel::default(); panel.screen=Screen::Squelch;
        panel.down(210,120); let disabled=panel.up(210,120,settings).unwrap();
        assert!(!disabled.squelch_is_enabled()); assert_eq!(disabled.squelch_level(),37);assert_eq!(disabled.effective_squelch(),0);
        panel.down(608,141);assert!(panel.up(608,141,disabled).is_none());
        panel.down(210,120);let enabled=panel.up(210,120,disabled).unwrap();
        assert!(enabled.squelch_is_enabled());assert_eq!(enabled.effective_squelch(),37);
    }

    #[test]
    fn release_activates_the_key_captured_on_press() {
        let mut touch = Touch::default();
        touch.down(527, 40);
        assert_eq!(touch.up(528, 40), Some(Action::TuneDown));
        touch.down(528, 40);
        assert_eq!(touch.up(528, 40), Some(Action::TuneUp));
        assert_eq!(touch.up(528, 40), None);
        assert_eq!(hit(640, 0), None);
        assert_eq!(hit(511, 171), Some(Action::Audio));
        assert_eq!(hit(512, 171), Some(Action::Settings));
    }

    #[test]
    fn mode_selection_returns_a_candidate_without_changing_receiver_state() {
        let mut panel = Panel::default();
        let original = Settings {
            mode: Mode::Usb,
            ..Settings::default()
        };
        panel.down(10, 130);
        assert_eq!(panel.up(10, 130, original), None);
        assert_eq!(panel.screen, Screen::Mode);
        panel.down(500, 130);
        let candidate = panel.up(500, 130, original).unwrap();
        assert_eq!(candidate.mode, Mode::Wfm);
        assert_eq!(original.mode, Mode::Usb);
        assert_eq!(panel.screen, Screen::Home);
    }

    #[test]
    fn keypad_commits_exact_frequency_and_cancel_preserves_latest_state() {
        let mut panel = Panel::default();
        let original = Settings::default();
        panel.down(10, 10);
        panel.up(10, 10, original);
        assert_eq!(panel.screen, Screen::Frequency);
        for ch in b"7.074" {assert!(key_character(&mut panel,original,*ch).is_none());}
        panel.down(10,100);
        let next=panel.up(10,100,original).unwrap();
        assert_eq!(next.frequency, 7_074_000);
        assert_eq!(panel.screen, Screen::Home);
    }

    #[test]
    fn timed_decoders_open_from_the_second_menu_and_can_page() {
        use crate::lionel_decoder::DecoderKind;
        let settings = Settings::default();
        for (kind, x, y) in [
            (DecoderKind::Ft4, 200, 40),
            (DecoderKind::Wspr, 350, 40),
            (DecoderKind::Fst4w, 200, 130),
        ] {
            let mut panel = Panel::default();
            panel.screen = Screen::Decoders;
            panel.down(550, 130);
            panel.up(550, 130, settings);
            assert_eq!(panel.screen, Screen::DecodersMore);
            panel.down(x, y);
            panel.up(x, y, settings);
            assert_eq!(panel.decoder, Some(kind));
            panel.decoder_page_count = 2;
            panel.down(550, 130);
            panel.up(550, 130, settings);
            assert_eq!(panel.decoder_page, 1);
            panel.down(20, 40);
            panel.up(20, 40, settings);
            assert_eq!(panel.decoder, None);
            assert_eq!(panel.screen, Screen::DecodersMore);
        }
    }

    #[test]
    fn rotation_setting_selects_and_returns() {
        let mut panel = Panel::default();
        let settings = Settings::default();
        panel.down(600, 130);
        panel.up(600, 130, settings);
        assert_eq!(panel.screen, Screen::More);
        panel.down(350, 40);
        panel.up(350, 40, settings);
        assert_eq!(panel.screen, Screen::Settings);
        panel.down(200, 130);
        assert_eq!(panel.up(200, 130, settings), None);
        assert_eq!(panel.screen, Screen::Rotation);
        panel.down(350, 40);
        let next = panel.up(350, 40, settings).unwrap();
        assert_eq!(next.rotation, 1);
        assert_eq!(panel.screen, Screen::Settings);
    }

    #[test]
    fn rotation_editor_exposes_all_four_orientations_and_auto() {
        let settings = Settings::default();
        for (value, (x, y)) in [
            (0, (200, 40)),
            (1, (350, 40)),
            (2, (550, 40)),
            (3, (200, 130)),
            (4, (350, 130)),
        ] {
            let mut panel = Panel::default();
            panel.screen = Screen::Rotation;
            panel.down(x, y);
            let next = panel.up(x, y, settings);
            if value == 0 {
                assert_eq!(next, None)
            } else {
                assert_eq!(next.unwrap().rotation, value)
            }
            assert_eq!(panel.screen, Screen::Settings);
        }
    }

    #[test]
    fn theme_editor_selects_each_saved_palette() {
        let settings = Settings::default();
        for (i, (x, y)) in [(200, 40), (350, 40), (550, 40), (200, 130), (350, 130)]
            .into_iter()
            .enumerate()
        {
            let mut panel = Panel::default();
            panel.screen = Screen::Settings;
            panel.down(350, 130);
            panel.up(350, 130, settings);
            assert_eq!(panel.screen, Screen::Theme);
            panel.down(x, y);
            let next = panel.up(x, y, settings);
            if i == 0 {
                assert_eq!(next, None);
            } else {
                assert_eq!(next.unwrap().theme, i as u8);
            }
            assert_eq!(panel.screen, Screen::Settings);
        }
    }

    #[test]
    fn time_editor_emits_all_five_actions() {
        use crate::lionel_rtc::Action;
        let settings = Settings::default();
        let mut panel = Panel::default();
        panel.screen = Screen::Settings;
        panel.down(550, 40);
        panel.up(550, 40, settings);
        assert_eq!(panel.screen, Screen::Time);
        for (x, y, expected) in [
            (200, 40, Action::HourDown),
            (350, 40, Action::HourUp),
            (550, 40, Action::MinuteDown),
            (200, 130, Action::MinuteUp),
            (350, 130, Action::ZeroSeconds),
        ] {
            panel.down(x, y);
            assert_eq!(panel.up(x, y, settings), None);
            assert_eq!(panel.take_time_action(), Some(expected));
            assert_eq!(panel.take_time_action(), None);
        }
    }

    #[test]
    fn themes_have_distinct_readable_foreground_and_background() {
        let mut colors = [(Rgb565::BLACK, Rgb565::BLACK); 5];
        for theme in 0..5 {
            let mut placeholder = ();
            let t = ThemeTarget::new(&mut placeholder, theme as u8);
            colors[theme] = (t.color(Rgb565::new(1, 6, 6)), t.color(Rgb565::WHITE));
            assert_ne!(colors[theme].0, colors[theme].1);
        }
        for i in 0..5 {
            for j in i + 1..5 {
                assert_ne!(colors[i], colors[j]);
            }
        }
    }
}
