//! Shared front-panel hit testing and drawing.
use embedded_graphics::{
    image::{Image, ImageRawBE},
    mono_font::{MonoTextStyle, ascii::{FONT_8X13_BOLD, FONT_10X20}},
    pixelcolor::{Rgb565, raw::RawU16},
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle},
    text::{Alignment, Text},
};

use crate::lionel::{CW_STEPS, Mode, Settings, parse_mhz};
use crate::lionel_decoder::MAX_HISTORY_LINE_BYTES;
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
pub(crate) const TIME_LABELS: [&str; 6] = ["HOUR +", "MIN +", "SEC = 0", "HOUR -", "MIN -", ""];
pub(crate) const TIME_AUTO_KEY: u8 = 8;

pub(crate) fn time_autoset_bounds(portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(5, 521), Size::new(162, 50))
    } else {
        Rectangle::new(Point::new(1, 1), Size::new(126, 84))
    }
}

pub(crate) fn time_back_bounds(portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(5, 580), Size::new(162, 51))
    } else {
        Rectangle::new(Point::new(1, 87), Size::new(126, 84))
    }
}
pub(crate) const PORTRAIT_TIME_ORDER: [usize; 5] = [3, 0, 4, 1, 2];
pub(crate) const CW_STEP_LABELS: [&str; 6] = ["10 Hz", "100 Hz", "1 kHz", "", "", ""];

pub(crate) fn mt63_labels(settings: &Settings) -> [&'static str; 6] {
    ["500 Hz", "1000 Hz", "2000 Hz", if settings.mt63_short { "INT SHORT" } else { "INT LONG" }, "BANDS", ""]
}

pub(crate) const EXTRA_DECODER_LABELS: [&str; 6] = [
    "SITOR-B", "JS8", if cfg!(feature = "freedv") { "FREEDV" } else { "" },
    "dPMR", "FT2", "MT63",
];

pub(crate) fn decoder_page_button(kind: crate::lionel_decoder::DecoderKind, page: u8) -> &'static str {
    if kind.next_js8().is_some() {
        "SPEED"
    } else if kind == crate::lionel_decoder::DecoderKind::Dmr {
        if page == 0 { "SLOT 1" } else { "SLOT 2" }
    } else {
        "MORE..."
    }
}
pub(crate) const CW_PITCH_LABELS: [&str; 6] = ["500 Hz", "600 Hz", "700 Hz", "850 Hz", "900 Hz", ""];

pub(crate) fn filter_mode_label(settings: &Settings) -> String<16> {
    let mode = ["LSB", "USB", "CW", settings.am_detector.mode_label(), "NFM", "WFM"];
    let mut label = String::new();
    let _ = write!(label, "{} FILTER", mode[settings.mode.index()]);
    label
}

const PRESETS_PER_PAGE: usize = 4;
const PRESET_PREV: u8 = PRESETS_PER_PAGE as u8 + 1;
const PRESET_NEXT: u8 = PRESET_PREV + 1;
const FT8_DEPTH: u8 = PRESET_NEXT + 1;
pub(crate) const MORE_USB_DRIVE: u8 = 7;
pub const USB_DRIVE_SUPPORTED: bool = cfg!(all(feature = "usb-drive", not(feature = "basic-receiver")));
pub(crate) const CW_VISUAL_KEY: u8 = 45;
pub(crate) const MORE_DEMO_KEY: u8 = 46;
pub(crate) const DSC_KEY: u8 = 47;
pub(crate) const DECODERS_EXTRA_KEY: u8 = 48;
const MORE_LANDSCAPE_BACK: Rectangle = Rectangle::new(Point::new(1, 87), Size::new(126, 84));
pub(crate) const ACCENT:Rgb565=Rgb565::new(18,60,24);
pub(crate) const DIM:Rgb565=Rgb565::new(12,30,16);
pub(crate) const NAVIGATION: Rgb565 = Rgb565::new(9, 53, 31);
pub(crate) const SAVE_STATUS: Rgb565 = Rgb565::new(21, 42, 22);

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
    palette: [Rgb565; 7],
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
                Rgb565::new(12, 48, 31),
                Rgb565::new(22, 43, 19),
            ],
            2 => [
                Rgb565::new(0, 6, 10),
                Rgb565::new(2, 15, 18),
                Rgb565::new(4, 52, 30),
                Rgb565::new(28, 61, 31),
                Rgb565::new(12,34,19),
                Rgb565::new(31, 49, 10),
                Rgb565::new(17, 43, 24),
            ],
            3 => [
                Rgb565::new(4, 2, 3),
                Rgb565::new(9, 8, 8),
                Rgb565::new(31, 34, 19),
                Rgb565::new(31, 58, 29),
                Rgb565::new(18,27,15),
                Rgb565::new(11, 53, 27),
                Rgb565::new(22, 41, 20),
            ],
            4 => [
                Rgb565::new(29, 60, 29),
                Rgb565::new(25, 55, 26),
                Rgb565::new(0, 28, 12),
                Rgb565::new(2, 11, 7),
                Rgb565::new(18,40,19),
                Rgb565::new(2, 18, 19),
                Rgb565::new(8, 17, 10),
            ],
            _ => [
                Rgb565::new(1, 6, 6),
                Rgb565::new(3, 13, 10),
                Rgb565::new(18, 60, 24),
                Rgb565::WHITE,
                DIM,
                NAVIGATION,
                SAVE_STATUS,
            ],
        };
        Self { target, palette }
    }
    fn color(&self, c: Rgb565) -> Rgb565 {
        Self::translate(self.palette, c)
    }
    #[inline(always)]
    fn translate(palette: [Rgb565; 7], c: Rgb565) -> Rgb565 {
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
        } else if c == NAVIGATION {
            palette[5]
        } else if c == SAVE_STATUS {
            palette[6]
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
    RdsDetails = 31,
    Spectrum,
    StationDecoder = 35,
    DecoderStations,
    DecoderHistory,
    DrmStations,
    UsbDrive = 41,
    DrmScan,
    MoreNext,
    AudioSpectrum,
    Mt63Settings,
    Demo,
    CwDemo,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum UsbDriveStatus {
    #[default]
    Preparing,
    Shared,
    NoCard,
    Ejected,
}

impl Screen {
    pub const fn keeps_home_rds(self) -> bool {
        matches!(self, Self::Home | Self::Mode | Self::Step | Self::Frequency | Self::Gain | Self::Audio | Self::Squelch)
    }

    pub const fn is_spectrum(self) -> bool {
        matches!(self, Self::Spectrum | Self::AudioSpectrum)
    }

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

const MESSAGE_HISTORY_BYTES: usize = if cfg!(feature = "basic-receiver") { 1 } else { 1008 };

#[derive(Default)]
struct MessageHistory {
    bytes: heapless::Deque<u8, MESSAGE_HISTORY_BYTES>,
    count: usize,
    // None follows the latest messages. Otherwise keep the reader's first row.
    first: Option<usize>,
}

impl MessageHistory {
    fn clear(&mut self) {
        self.bytes.clear();
        self.count = 0;
        self.first = None;
    }

    fn append(&mut self, text: &str) {
        if text.len() > MAX_HISTORY_LINE_BYTES || text.len() >= MESSAGE_HISTORY_BYTES {
            return;
        }
        while self.bytes.capacity() - self.bytes.len() <= text.len() {
            while self.bytes.pop_front().is_some_and(|byte| byte != b'\n') {}
            self.count -= 1;
            self.first = self.first.map(|first| first.saturating_sub(1));
        }
        for byte in text.bytes().chain(core::iter::once(b'\n')) {
            let _ = self.bytes.push_back(byte);
        }
        self.count += 1;
    }

    fn first_row(&self, rows: usize) -> usize {
        let newest = self.count.saturating_sub(rows);
        self.first.map_or(newest, |first| first.min(newest))
    }

    fn can_scroll(&self, down: bool, rows: usize) -> bool {
        let first = self.first_row(rows);
        if down { first + rows < self.count } else { first > 0 }
    }

    fn scroll(&mut self, down: bool, rows: usize) {
        let first = self.first_row(rows);
        if down {
            self.first = (first + 1 < self.count.saturating_sub(rows)).then_some(first + 1);
        } else if first > 0 {
            self.first = Some(first - 1);
        }
    }

    fn visible(&self, rows: usize) -> impl Iterator<Item = String<MAX_HISTORY_LINE_BYTES>> + '_ {
        let mut bytes = self.bytes.iter().copied();
        core::iter::from_fn(move || {
            let mut line = heapless::Vec::new();
            for byte in bytes.by_ref() {
                if byte == b'\n' {
                    return String::from_utf8(line).ok();
                }
                let _ = line.push(byte);
            }
            None
        })
        .skip(self.first_row(rows))
        .take(rows)
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub struct HomeRds {
    pub stereo: bool,
    pub present: bool,
    pub tp: bool,
    pub ta: bool,
    pub time: bool,
    pub station: Option<[u8; 8]>,
}

#[derive(Default)]
pub struct Panel {
    pub cw_view: crate::lionel_cw_ui::Display,
    pub cw_demo_seconds: u8,
    #[cfg(feature = "touch-trace")]
    pub touch_dots: [Option<crate::lionel_touch::Point>; 2],
    pub screen: Screen,
    pub decoder: Option<crate::lionel_decoder::DecoderKind>,
    pub decoder_text: String<96>,
    pub last_slot: Option<crate::lionel_decoder::SlotStats>,
    pub decoder_page: u8,
    pub decoder_page_count: u8,
    pub decoder_cycle_percent: u8,
    pub ft_searching: bool,
    message_history: MessageHistory,
    preset_page: usize,
    pub usb_drive_status: UsbDriveStatus,
    preset_request: Option<Preset>,
    preset_failed: bool,
    pub drm_available: bool,
    pub drm: crate::lionel_drm::Status,
    pub rds_quality: Option<crate::lionel_rds::Quality>,
    pub rds_data: Option<crate::lionel_rds::Data>,
    rds_frequency: Option<u32>,
    rds_back: Screen,
    rds_af_pressed: Option<u32>,
    rds_af_origin: Option<u32>,
    pub(crate) rds_af_tuning: bool,
    pub(crate) rds_af_failed: bool,
    rds_af_request: Option<u32>,
    pub spectrum: Option<crate::lionel_spectrum::Row>,
    pub spectrum_scale: Option<crate::lionel_spectrum::DisplayScale>,
    pub spectrum_waterfall: bool,
    pub spectrum_zoom: u8,
    pub spectrum_cursor: Option<u16>,
    spectrum_center: Option<u32>,
    pub spectrum_epoch: u32,
    pub spectrum_row: u32,
    pub drm_service: Option<u8>,
    pub drm_sd_saved: bool,
    pub drm_channel: crate::lionel_drm::Channel,
    pub drm_page: u16,
    pub drm_offset: u16,
    drm_station_band: crate::lionel_drm_schedule::Band,
    drm_schedule: Option<&'static [crate::lionel_drm_schedule::SdStation]>,
    pub drm_schedule_loading: bool,
    drm_station_page: usize,
    drm_station_request: Option<u32>,
    drm_station_vhf: bool,
    drm_station_wide: bool,
    drm_station_failed: bool,
    drm_station_busy: bool,
    drm_station_return: Option<Screen>,
    pub drm_scan_state: crate::lionel_drm_schedule::ScanState,
    pub drm_scan_hits: heapless::Vec<crate::lionel_drm_schedule::ScanHit, { crate::lionel_drm_schedule::ROWS }>,
    pub drm_scan_found: u16,
    pub drm_scan_band: crate::lionel_drm_schedule::ScanBand,
    drm_scan_page: usize,
    drm_scan_requested: bool,
    drm_favorites_view: bool,
    pub drm_favorite_entries: crate::lionel_drm::Favorites,
    drm_favorites_changed: bool,
    pressed: Option<(Screen, u8)>,
    inside_pressed: bool,
    entry: String<10>,
    saving: bool,
    save_result: Option<bool>,
    saved_settings: Option<Settings>,
    pub clock: Option<crate::lionel_rtc::Time>,
    pub clock_weekday: Option<u8>,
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
    #[cfg(feature = "touch-trace")]
    pub fn draw_touch_dots<D: DrawTarget<Color = Rgb565>>(&self, target: &mut D) {
        use embedded_graphics::primitives::Circle;
        for p in self.touch_dots.iter().flatten() {
            let (x, y) = (i32::from(p.x), i32::from(p.y));
            let center = match self.display_orientation() {
                1 => Point::new(y, 639 - x),
                2 => Point::new(639 - x, 171 - y),
                3 => Point::new(171 - y, x),
                _ => Point::new(x, y),
            };
            let _ = Circle::with_center(center, 9)
                .into_styled(PrimitiveStyle::with_fill(Rgb565::RED)).draw(target);
        }
    }

    pub fn is_visual_cw(&self) -> bool {
        self.screen == Screen::CwDemo
            || self.screen == Screen::Decoder && self.decoder == Some(crate::lionel_decoder::DecoderKind::Cw)
    }
    pub(crate) fn is_dmr_view(&self) -> bool {
        self.screen == Screen::Decoder
            && self.decoder == Some(crate::lionel_decoder::DecoderKind::Dmr)
    }

    fn has_playback_controls(&self) -> bool {
        self.screen.has_playback_controls() || self.is_dmr_view()
    }

    pub fn clear_rds_reception(&mut self) {
        self.rds_frequency = None;
        self.rds_data = None;
        self.rds_quality = None;
    }

    pub fn receive_rds(&mut self, frequency: u32, data: crate::lionel_rds::Data, quality: crate::lionel_rds::Quality) {
        self.rds_frequency = Some(frequency);
        self.rds_data = Some(data);
        self.rds_quality = Some(quality);
    }

    pub fn home_rds(&self, frequency: u32) -> HomeRds {
        if self.rds_frequency != Some(frequency) { return HomeRds::default(); }
        let quality = self.rds_quality.unwrap_or_default();
        let data = self.rds_data.as_ref();
        let live = data.filter(|d| d.groups != 0 && quality.programme_present);
        HomeRds {
            stereo: quality.stereo,
            present: live.is_some(),
            tp: live.is_some_and(|d| d.tp),
            ta: live.is_some_and(|d| d.ta),
            time: data.is_some_and(|d| d.clock_mjd.is_some()),
            station: live.and_then(|d| d.station_name()),
        }
    }

    pub(crate) fn is_rds_af_page(&self) -> bool {
        self.screen == Screen::RdsDetails && self.decoder_page == crate::lionel_rds::AF_PAGE
    }

    pub(crate) fn rds_af_hz(&self, key: u8) -> Option<u32> {
        if !self.is_rds_af_page() {
            return None;
        }
        self.rds_data?.alternate_frequencies().frequency(crate::lionel_analyzer_ui::af_slot(key)?)
    }

    pub(crate) fn recovers_unreported_lift(&self) -> bool {
        self.is_rds_af_page() && self.captured_key().is_some() && self.rds_af_pressed.is_some()
    }

    pub fn rds_af_completed(&mut self, accepted: bool) {
        self.rds_af_tuning = false;
        self.rds_af_failed = !accepted;
    }

    pub fn take_rds_af(&mut self) -> Option<u32> {
        self.rds_af_request.take()
    }

    fn reset_spectrum(&mut self, zoom: u8) {
        self.spectrum_zoom = zoom;
        self.spectrum_cursor = None;
        self.spectrum_center = None;
        self.spectrum_epoch = self.spectrum_epoch.wrapping_add(1);
        self.spectrum = None;
        self.spectrum_scale = None;
        self.decoder_text.clear();
    }

    pub fn spectrum_window(&self, dial: u32) -> crate::lionel_spectrum::Window {
        crate::lionel_spectrum::Window::new(self.spectrum_center.unwrap_or(dial), self.spectrum_zoom)
    }

    pub(crate) fn spectrum_marker(&self, view: crate::lionel_spectrum::Window) -> Option<(u16, u32)> {
        if let Some(column) = self.spectrum_cursor {
            Some((column, view.frequency_at(usize::from(column))))
        } else {
            self.spectrum_center.map(|hz| (view.column(hz) as u16, hz))
        }
    }

    pub fn plot_window(&self, settings: &Settings) -> crate::lionel_spectrum::Window {
        if self.screen == Screen::AudioSpectrum {
            crate::lionel_spectrum::audio_window(settings.mode)
        } else {
            self.spectrum_window(settings.frequency)
        }
    }

    pub fn spectrum_marker_column(&self, settings: &Settings) -> Option<u16> {
        self.spectrum_marker(self.plot_window(settings)).map(|(column, _)| column)
    }

    fn zoom_spectrum(&mut self, zoom: u8, dial: u32) {
        // Preserve the selected Hz across zooms, even when the new bin is wider.
        let center = self.spectrum_marker(self.spectrum_window(dial)).map(|(_, hz)| hz);
        self.reset_spectrum(zoom);
        self.spectrum_center = center;
    }

    pub fn active_decoder(&self) -> Option<crate::lionel_decoder::DecoderKind> {
        use crate::lionel_decoder::DecoderKind;
        match self.screen {
            Screen::Decoder | Screen::DecoderHistory | Screen::DecoderPresets | Screen::Mt63Settings | Screen::RdsDetails
            | Screen::StationDecoder | Screen::DecoderStations => self.decoder,
            Screen::Spectrum => Some(DecoderKind::Spectrum),
            Screen::AudioSpectrum => Some(DecoderKind::AudioSpectrum),
            Screen::CwDemo => Some(DecoderKind::CwDemo),
            Screen::Drm | Screen::DrmServices | Screen::DrmJournaline => {
                self.decoder.or(Some(crate::lionel_decoder::DecoderKind::DrmHf))
            }
            _ => None,
        }
    }

    fn open_rds_details(&mut self, back: Screen) {
        self.decoder = Some(crate::lionel_decoder::DecoderKind::Rds);
        self.decoder_page = 0;
        self.decoder_page_count = crate::lionel_rds::PAGE_COUNT;
        self.decoder_text.clear();
        let _ = self.decoder_text.push_str("SEARCHING RDS");
        self.rds_back = back;
        self.clear_rds_reception();
        self.rds_af_tuning = false;
        self.rds_af_failed = false;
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

    pub fn decoder_preset_page(&self) -> usize {
        self.preset_page
    }

    fn decoder_preset_pages(&self) -> usize {
        self.decoder_presets().len().div_ceil(PRESETS_PER_PAGE)
    }

    fn preset_for_key(&self, key: u8) -> Option<Preset> {
        let index = usize::from(key.checked_sub(1)?);
        (index < PRESETS_PER_PAGE).then_some(())?;
        self.decoder_presets().get(self.preset_page * PRESETS_PER_PAGE + index).copied()
    }

    fn preset_key_enabled(&self, key: u8) -> bool {
        match key {
            0 => true,
            FT8_DEPTH => self.decoder == Some(crate::lionel_decoder::DecoderKind::Ft8),
            PRESET_PREV => self.preset_page > 0,
            PRESET_NEXT => self.preset_page + 1 < self.decoder_preset_pages(),
            _ => self.preset_for_key(key).is_some(),
        }
    }

    pub fn take_preset(&mut self) -> Option<Preset> {
        self.preset_request.take()
    }

    pub fn drm_station_view(&self) -> (crate::lionel_drm_schedule::Band, usize, bool, bool) {
        (self.drm_station_band, self.drm_station_page, self.drm_station_failed, self.drm_favorites_view)
    }

    pub fn drm_schedule_loaded(&self) -> bool {
        self.drm_schedule.is_some()
    }

    pub fn set_drm_schedule(&mut self, data: Option<&'static [crate::lionel_drm_schedule::SdStation]>) {
        // Only a captured schedule row can acquire a different station here.
        if self.screen == Screen::DrmStations && !self.drm_favorites_view
            && matches!(self.captured_key(), Some(1..=4))
        {
            self.cancel();
        }
        self.drm_schedule_loading = false;
        self.drm_schedule = data;
        if !self.drm_favorites_view {
            self.drm_station_page = self.drm_station_page.min(self.drm_schedule_pages() - 1);
        }
    }

    pub fn drm_schedule_entries(&self, band: crate::lionel_drm_schedule::Band) -> impl Iterator<Item = crate::lionel_drm_schedule::Station<'_>> {
        band.effective(self.drm_schedule)
    }

    pub(crate) fn drm_schedule_pages(&self) -> usize {
        self.drm_schedule_entries(self.drm_station_band).count().div_ceil(crate::lionel_drm_schedule::ROWS).max(1)
    }

    pub(crate) fn drm_favorite_index(&self, settings: &Settings) -> Option<usize> {
        let vhf = self.decoder == Some(crate::lionel_decoder::DecoderKind::DrmVhf);
        self.drm_favorite_entries.iter().position(|item| item.hz == settings.frequency && item.vhf == vhf)
    }

    fn drm_favorite_service(&self) -> Option<&crate::lionel_drm::Service> {
        self.drm.services.iter().find(|service| Some(service.id) == self.drm.selected)
            .or_else(|| self.drm.services.first())
    }

    pub(crate) fn can_edit_drm_favorite(&self, settings: &Settings) -> bool {
        self.drm_favorite_index(settings).is_some() || self.drm_favorite_service().is_some()
            && self.drm_favorite_entries.iter().any(|item| item.hz == 0)
    }

    pub(crate) fn drm_favorites_full(&self) -> bool {
        self.drm_favorite_service().is_some() && self.drm_favorite_entries.iter().all(|item| item.hz != 0)
    }

    pub fn take_drm_favorites_changed(&mut self) -> bool {
        core::mem::take(&mut self.drm_favorites_changed)
    }

    pub(crate) fn drm_favorites_pages(&self) -> usize {
        self.drm_favorites().count().div_ceil(crate::lionel_drm_schedule::ROWS).max(1)
    }

    pub fn drm_favorites(&self) -> impl Iterator<Item = &crate::lionel_drm::Favorite> {
        self.drm_favorite_entries.iter().filter(|item| item.hz != 0)
    }

    pub fn drm_schedule_time(&self) -> Option<(u16, Option<u8>)> {
        let time = self.clock.filter(|time| time.valid)?;
        Some((u16::from(time.hour) * 60 + u16::from(time.minute), self.clock_weekday))
    }

    pub fn take_drm_station(&mut self) -> Option<u32> {
        let frequency = self.drm_station_request.take()?;
        self.drm_station_busy = true;
        Some(frequency)
    }

    pub fn drm_scan_pick_pending(&self) -> bool {
        self.screen == Screen::DrmScan && self.drm_station_request.is_some()
    }

    pub(crate) fn drm_scan_tune_label(&self) -> Option<&'static str> {
        if self.drm_station_busy {
            Some("Tuning station")
        } else if self.drm_station_failed {
            Some("Tune failed")
        } else {
            None
        }
    }

    pub fn drm_station_completed(&mut self, success: bool) {
        self.drm_station_busy = false;
        self.drm_station_failed = !success;
        if success && matches!(self.screen, Screen::DrmStations | Screen::DrmScan) {
            if self.drm_station_wide {
                self.open_drm_kind(crate::lionel_decoder::DecoderKind::DrmA, Some(self.screen));
            } else {
                self.open_drm(self.drm_station_vhf, Some(self.screen));
            }
        }
    }

    pub fn take_drm_scan_request(&mut self) -> bool {
        core::mem::take(&mut self.drm_scan_requested)
    }

    fn request_drm_scan(&mut self) {
        self.drm_station_failed = false;
        self.drm_scan_page = 0;
        self.drm_scan_found = 0;
        self.drm_scan_hits.clear();
        self.drm_scan_state = Default::default();
        self.drm_scan_requested = true;
    }

    pub fn drm_scan_page(&self) -> (usize, usize) {
        let pages = usize::from(self.drm_scan_found).div_ceil(crate::lionel_drm_schedule::ROWS).max(1);
        (self.drm_scan_page, pages)
    }

    pub(crate) fn more_labels(&self) -> [&'static str; 6] {
        if self.screen == Screen::MoreNext {
            [if self.drm_available { "DRM SCHEDULE" } else { "" },
             if self.drm_available { "HF SCAN" } else { "" },
             if self.drm_available { "MF SCAN" } else { "" }, "", "", ""]
        } else if cfg!(feature = "basic-receiver") {
            ["SETTINGS", "", "", "", "", ""]
        } else {
            ["SETTINGS", "DECODERS", "RDS", "RF SPC", "AUDIO SPC", ""]
        }
    }

    fn open_drm(&mut self, vhf: bool, return_to_stations: Option<Screen>) {
        use crate::lionel_decoder::DecoderKind;
        self.open_drm_kind(if vhf { DecoderKind::DrmVhf } else { DecoderKind::DrmHf }, return_to_stations);
    }

    fn open_drm_kind(&mut self, kind: crate::lionel_decoder::DecoderKind, return_to_stations: Option<Screen>) {
        self.decoder = Some(kind);
        self.drm = crate::lionel_drm::Status::default();
        self.drm_service = None;
        self.drm_sd_saved = false;
        self.drm_channel = crate::lionel_drm::Channel::Mix;
        self.drm_page = 0;
        self.drm_offset = 0;
        self.decoder_text.clear();
        self.drm_station_return = return_to_stations;
        self.screen = Screen::Drm;
    }

    pub fn preset_completed(&mut self, success: bool) {
        self.preset_failed = !success;
        if success {
            self.screen = self.decoder_screen();
        }
    }

    fn decoder_screen(&self) -> Screen {
        if self.decoder.is_some_and(crate::lionel_decoder::DecoderKind::uses_message_history) {
            Screen::DecoderHistory
        } else {
            Screen::Decoder
        }
    }

    pub fn shows_decoder_cycle(&self) -> bool {
        matches!(self.screen, Screen::Decoder | Screen::DecoderHistory)
            && self.decoder.is_some_and(|kind| kind.slot_period_us().is_some())
    }

    pub fn add_received_messages(&mut self, text: &str) {
        if self.decoder.is_some_and(crate::lionel_decoder::DecoderKind::uses_message_history) {
            for line in text.lines().filter(|line| !line.is_empty()) {
                self.message_history.append(line);
            }
        }
    }

    pub fn clear_received_messages(&mut self) {
        self.message_history.clear();
    }

    pub(crate) fn pressed_key(&self) -> Option<u8> {
        self.inside_pressed.then(|| self.captured_key()).flatten()
    }

    pub fn captured_key(&self) -> Option<u8> {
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
        if self.screen == Screen::DecoderHistory {
            return history_key(false, x, y);
        }
        if matches!(self.screen, Screen::DrmStations | Screen::DrmScan) && self.drm_station_busy {
            return None;
        }
        if self.has_playback_controls() && x < 128 {
            return crate::lionel_drm::playback_control(false, x, y);
        }
        if self.screen.is_spectrum() {
            return crate::lionel_analyzer_ui::spectrum_key(self.spectrum_zoom, x, y);
        }
        if self.screen == Screen::DecoderPresets {
            return decoder_preset_key(false, Point::new(i32::from(x), i32::from(y)))
                .filter(|&key| self.preset_key_enabled(key));
        }
        if self.is_visual_cw() {
            return crate::lionel_cw_ui::back(false).contains(Point::new(x.into(), y.into())).then_some(0);
        }
        if self.screen == Screen::More && x >= 470 && y >= 86 && !cfg!(feature = "basic-receiver") {
            let point = Point::new(x.into(), y.into());
            return more_demo_buttons(self.drm_available)
                .find_map(|(key, bounds)| bounds.contains(point).then_some(key));
        }
        if self.screen == Screen::Decoders && more_usb_drive_bounds().contains(Point::new(x.into(), y.into())) {
            return Some(CW_VISUAL_KEY);
        }
        if self.screen == Screen::DecodersMore && more_usb_drive_bounds().contains(Point::new(x.into(), y.into())) {
            return Some(DECODERS_EXTRA_KEY);
        }
        if self.screen == Screen::DecodersExtra
            && more_usb_drive_bounds().contains(Point::new(x.into(), y.into()))
        {
            return Some(DSC_KEY);
        }
        if x < 128 {
            if self.screen == Screen::Time {
                let point = Point::new(i32::from(x), i32::from(y));
                return if time_autoset_bounds(false).contains(point) { Some(TIME_AUTO_KEY) }
                    else { time_back_bounds(false).contains(point).then_some(0) };
            }
            if self.screen == Screen::More && USB_DRIVE_SUPPORTED {
                let point = Point::new(i32::from(x), i32::from(y));
                return if more_usb_drive_bounds().contains(point) { Some(MORE_USB_DRIVE) }
                    else { MORE_LANDSCAPE_BACK.contains(point).then_some(0) };
            }
            if self.screen==Screen::Frequency {
                return if y<66 {Some(0)} else if y>=70 && self.entry_frequency().is_some() {Some(13)} else {None};
            }
            return Some(0);
        }
        if self.screen == Screen::UsbDrive { return None; }
        if self.screen == Screen::DeviceInfo { return None; }
        if self.screen == Screen::DrmStations {
            let key = crate::lionel_drm_schedule::key(false, x, y)?;
            if self.drm_favorites_view {
                return (key != 5).then_some(key);
            }
            let enabled = match key {
                1..=4 => !self.drm_schedule_loading && self.drm_schedule_entries(self.drm_station_band).nth(self.drm_station_page * crate::lionel_drm_schedule::ROWS + usize::from(key - 1)).is_some(),
                6 => self.drm_station_page > 0,
                7 => self.drm_station_page + 1 < self.drm_schedule_pages(),
                _ => true,
            };
            return enabled.then_some(key);
        }
        if self.screen == Screen::DrmScan {
            use crate::lionel_drm_schedule::ScanState;
            let key = crate::lionel_drm_schedule::key(false, x, y)?;
            let (page, pages) = self.drm_scan_page();
            return (match key {
                1..=4 => usize::from(key - 1) < self.drm_scan_hits.len(),
                5 => matches!(self.drm_scan_state, ScanState::Complete { .. } | ScanState::Failed),
                6 => page > 0,
                7 => page + 1 < pages,
                _ => false,
            }).then_some(key);
        }
        if self.is_dmr_view() {
            return (x >= 470 && y >= 86).then_some(6);
        }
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
        let position = Point::new(i32::from(x), i32::from(y));
        if self.screen == Screen::RdsDetails {
            if self.is_rds_af_page() && let Some(key) = crate::lionel_analyzer_ui::af_key(false, position) {
                return (!self.rds_af_tuning && self.rds_af_hz(key).is_some()).then_some(key);
            }
            return (self.decoder_page_count > 1 && crate::lionel_analyzer_ui::rds_more_bounds(false).contains(position)).then_some(6);
        }
        if matches!(self.screen, Screen::Drm | Screen::DrmServices) {
            if self.screen == Screen::Drm
                && crate::lionel_drm::favorite_button_bounds(false)
                    .contains(Point::new(i32::from(x), i32::from(y)))
            {
                return Some(crate::lionel_drm::FAVORITE_KEY);
            }
            let col = x.checked_sub(129)?;
            if col % 171 >= 169 {
                return None;
            }
            if self.screen == Screen::Drm {
                let key = 4 + (col / 171) as u8;
                return ((123..170).contains(&y) && match key {
                    4 => self.drm.stereo(),
                    5 => self.drm.audio_services().count() > 1,
                    #[cfg(feature = "drm-journaline")]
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
        match self.screen {
            Screen::More | Screen::MoreNext if self.more_labels()[usize::from(key - 1)].is_empty() => None,
            Screen::Demo if key != 1 => None,
            Screen::Step if usize::from(key) > CW_STEPS.len() => None,
            Screen::Time if key == 6 => None,
            _ => Some(key),
        }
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
        self.update_spectrum_cursor(x);
        self.rds_af_origin = None;
        self.rds_af_pressed = self.captured_key().and_then(|key| (!self.rds_af_tuning).then(|| self.rds_af_hz(key)).flatten());
    }

    pub fn down_with_settings(&mut self, x: u16, y: u16, settings: &Settings) {
        self.down_in_mode(x, y, settings.mode);
        if self.rds_af_pressed.is_some() {
            self.rds_af_origin = Some(settings.frequency);
        }
        let Some(key) = self.captured_key() else { return };
        if self.screen == Screen::Drm && key == crate::lionel_drm::FAVORITE_KEY
            && !self.can_edit_drm_favorite(settings)
        {
            self.cancel();
        }
        if self.screen == Screen::DrmStations && self.drm_favorites_view {
            use crate::lionel_drm_schedule::ROWS;
            let enabled = match key {
                1..=4 => self.drm_favorites().nth(self.drm_station_page * ROWS + usize::from(key - 1)).is_some(),
                6 => self.drm_station_page > 0,
                7 => self.drm_station_page + 1 < self.drm_favorites_pages(),
                _ => true,
            };
            if !enabled {
                self.cancel();
            }
        }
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
        self.update_spectrum_cursor(x);
        if self.slider_captured() {
            self.inside_pressed = self.captured_key() == self.key(x, y);
        }
    }

    fn update_spectrum_cursor(&mut self, x: u16) {
        use crate::lionel_analyzer_ui::{SPECTRUM_CURSOR, spectrum_column};
        if self.screen.is_spectrum() && self.captured_key() == Some(SPECTRUM_CURSOR) {
            self.spectrum_cursor = Some(spectrum_column(x));
        }
    }

    pub fn cancel(&mut self) {
        self.pressed = None;
        self.inside_pressed = false;
        self.rds_af_pressed = None;
        self.rds_af_origin = None;
    }

    /// Activate the captured button on lift. Only sliders use the lift position.
    pub fn up(&mut self, x: u16, y: u16, settings: Settings) -> Option<Settings> {
        self.inside_pressed = false;
        let slider = self.slider_captured();
        let af_pressed = self.rds_af_pressed.take();
        let af_origin = self.rds_af_origin.take();
        let (screen, key) = self.pressed.take()?;
        if screen != self.screen || slider && self.key(x, y) != Some(key) {
            return None;
        }
        if let Some(hz) = af_pressed {
            if settings.mode == Mode::Wfm && self.is_rds_af_page() && settings.frequency != hz
                && af_origin.is_none_or(|origin| origin == settings.frequency)
            {
                self.rds_af_request = Some(hz);
                self.rds_af_tuning = true;
                self.rds_af_failed = false;
            }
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
        } else if self.has_playback_controls() && crate::lionel_drm::is_volume_key(key) {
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
                Screen::MoreNext => Screen::More,
                Screen::Demo => Screen::More,
                Screen::CwDemo => {
                    self.decoder = None;
                    Screen::Demo
                }
                Screen::Spectrum | Screen::AudioSpectrum => Screen::More,
                Screen::RdsDetails => {
                    self.decoder = None;
                    self.rds_back
                }
                Screen::Settings | Screen::Decoders | Screen::UsbDrive => Screen::More,
                Screen::DecodersMore => Screen::Decoders,
                Screen::DecodersExtra => Screen::DecodersMore,
                Screen::Mt63Settings => Screen::Decoder,
                Screen::DecoderPresets if self.decoder == Some(crate::lionel_decoder::DecoderKind::Mt63) => Screen::Mt63Settings,
                Screen::DecoderPresets => self.decoder_screen(),
                Screen::DecoderStations => Screen::StationDecoder,
                Screen::StationDecoder => {
                    let dsc = self.decoder.is_some_and(crate::lionel_decoder::DecoderKind::is_dsc);
                    self.decoder = None;
                    if dsc { Screen::DecodersExtra } else { Screen::Decoders }
                }
                Screen::Drm => {
                    self.decoder = None;
                    if self.drm_favorites_view {
                        self.drm_station_page = self.drm_station_page.min(self.drm_favorites_pages() - 1);
                    }
                    self.drm_station_return.unwrap_or(Screen::DecodersMore)
                }
                Screen::DrmStations | Screen::DrmScan => Screen::MoreNext,
                Screen::DrmServices | Screen::DrmJournaline => Screen::Drm,
                Screen::Decoder | Screen::DecoderHistory => {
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
                                | crate::lionel_decoder::DecoderKind::Mt63
                                | crate::lionel_decoder::DecoderKind::Ft2
                                | crate::lionel_decoder::DecoderKind::Js8
                                | crate::lionel_decoder::DecoderKind::Js8Fast
                                | crate::lionel_decoder::DecoderKind::Js8Turbo
                                | crate::lionel_decoder::DecoderKind::Js8Slow
                                | crate::lionel_decoder::DecoderKind::Dpmr
                                | crate::lionel_decoder::DecoderKind::FreeDv700d
                                | crate::lionel_decoder::DecoderKind::FreeDv1600
                        )
                    );
                    self.decoder = None;
                    self.clear_received_messages();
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
                Screen::Step if index < CW_STEPS.len() => {
                    next.set_tuning_step(CW_STEPS[index]);
                    self.screen = Screen::Home;
                }
                Screen::More => match index {
                    _ if key == MORE_USB_DRIVE && USB_DRIVE_SUPPORTED => {
                        self.usb_drive_status = UsbDriveStatus::Preparing;
                        self.screen = Screen::UsbDrive;
                    }
                    _ if key == MORE_DEMO_KEY => self.screen = Screen::Demo,
                    0 => self.screen = Screen::Settings,
                    1 => self.screen = Screen::Decoders,
                    2 => self.open_rds_details(Screen::More),
                    3 | 4 => {
                        self.reset_spectrum(crate::lionel_spectrum::DEFAULT_ZOOM);
                        self.spectrum_waterfall = if index == 3 { settings.rf_waterfall } else { settings.audio_waterfall };
                        self.screen = if index == 3 { Screen::Spectrum } else { Screen::AudioSpectrum };
                    }
                    5 if self.drm_available => self.screen = Screen::MoreNext,
                    _ => {}
                },
                Screen::MoreNext => match index {
                    0 if self.drm_available => {
                        self.drm_station_failed = false;
                        self.screen = Screen::DrmStations;
                    }
                    1 | 2 if self.drm_available => {
                        use crate::lionel_drm_schedule::ScanBand;
                        self.drm_scan_band = if index == 1 { ScanBand::Hf } else { ScanBand::Mf };
                        self.request_drm_scan();
                        self.screen = Screen::DrmScan;
                    }
                    _ => {}
                },
                Screen::Demo if index == 0 && !cfg!(feature = "basic-receiver") => {
                    self.cw_view = Default::default();
                    self.decoder_text.clear();
                    self.cw_demo_seconds = crate::lionel_cw_demo::SECONDS;
                    self.screen = Screen::CwDemo;
                }
                Screen::DrmStations => {
                    self.drm_station_failed = false;
                    use crate::lionel_drm_schedule::ROWS;
                    let row = self.drm_station_page * ROWS + index;
                    match key {
                        1..=4 if self.drm_favorites_view => {
                            let favorite = self.drm_favorites().nth(row).copied();
                            if let Some(favorite) = favorite {
                                self.drm_station_request = Some(favorite.hz);
                                self.drm_station_vhf = favorite.vhf;
                                self.drm_station_wide = favorite.wide;
                            }
                        }
                        1..=4 => {
                            let frequency = self.drm_schedule_entries(self.drm_station_band).nth(row).map(|entry| entry.hz);
                            if let Some(frequency) = frequency {
                                self.drm_station_request = Some(frequency);
                                self.drm_station_vhf = frequency >= 40_000_000;
                                self.drm_station_wide = false;
                            }
                        }
                        5 => {
                            self.drm_station_band = self.drm_station_band.next();
                            self.drm_station_page = 0;
                        }
                        6 => self.drm_station_page = self.drm_station_page.saturating_sub(1),
                        7 => {
                            let pages = if self.drm_favorites_view {
                                self.drm_favorites_pages()
                            } else { self.drm_schedule_pages() };
                            self.drm_station_page = (self.drm_station_page + 1).min(pages - 1);
                        }
                        8 => {
                            self.drm_favorites_view = !self.drm_favorites_view;
                            self.drm_station_page = 0;
                        }
                        _ => {}
                    }
                }
                Screen::DrmScan => match key {
                    1..=4 => {
                        if let Some(hit) = self.drm_scan_hits.get(usize::from(key - 1)) {
                            self.drm_station_request = Some(hit.hz);
                            self.drm_station_vhf = false;
                            self.drm_station_wide = false;
                            self.drm_station_failed = false;
                            self.drm_station_busy = true;
                        }
                    }
                    5 => self.request_drm_scan(),
                    6 => self.drm_scan_page = self.drm_scan_page.saturating_sub(1),
                    7 => self.drm_scan_page = (self.drm_scan_page + 1).min(self.drm_scan_page().1 - 1),
                    _ => {}
                },
                Screen::Spectrum | Screen::AudioSpectrum => match key {
                    1 => {
                        self.spectrum_waterfall = !self.spectrum_waterfall;
                        if screen == Screen::Spectrum { next.rf_waterfall = self.spectrum_waterfall; }
                        else { next.audio_waterfall = self.spectrum_waterfall; }
                    }
                    2 | 3 if screen == Screen::AudioSpectrum => {
                        next.volume = crate::lionel::volume_step(if next.muted { 0 } else { next.volume }, key == 3);
                        next.muted = false;
                    }
                    2 => self.zoom_spectrum(self.spectrum_zoom.saturating_sub(1), settings.frequency),
                    3 => self.zoom_spectrum(
                        (self.spectrum_zoom + 1).min(crate::lionel_spectrum::SPANS.len() as u8 - 1),
                        settings.frequency,
                    ),
                    _ => {}
                },
                Screen::Decoders if key == CW_VISUAL_KEY => {
                    self.decoder = Some(crate::lionel_decoder::DecoderKind::Cw);
                    self.cw_view = Default::default();
                    self.decoder_text.clear();
                    self.decoder_page = 0;
                    self.decoder_page_count = 1;
                    self.screen = Screen::Decoder;
                }
                Screen::Decoders if index == 5 => self.screen = Screen::DecodersMore,
                Screen::Decoders if index == 1 => self.open_station(settings.dcf_station),
                Screen::Decoders if index == 2 => self.open_station(crate::lionel_decoder::DecoderKind::Ddh47),
                Screen::Decoders if index == 3 => self.open_rds_details(Screen::Decoders),
                Screen::DecodersExtra if key == DSC_KEY => self.open_station(settings.dsc_channel),
                Screen::StationDecoder if key == STATION_SELECT_KEY => self.screen = Screen::DecoderStations,
                Screen::DecoderStations => {
                    if let Some(station) = self.decoder.and_then(|kind| kind.station_choices().get(index)).copied() {
                        if station.is_dcf_station() {
                            next.dcf_station = station;
                        } else if station.is_dsc() {
                            next.dsc_channel = station;
                        }
                        if self.decoder == Some(station) {
                            self.screen = Screen::StationDecoder;
                        } else {
                            self.open_station(station);
                        }
                    }
                }
                Screen::DecodersMore if key == DECODERS_EXTRA_KEY => self.screen = Screen::DecodersExtra,
                Screen::DecodersMore if index == 3 && self.drm_available => {
                    self.open_drm_kind(crate::lionel_decoder::DecoderKind::DrmA, None);
                }
                Screen::DecodersMore if matches!(index, 4 | 5) && self.drm_available => {
                    self.open_drm(index == 5, None);
                }
                Screen::Decoders | Screen::DecodersMore | Screen::DecodersExtra
                    if (screen == Screen::Decoders && index < 4)
                        || (screen == Screen::DecodersMore
                            && index < 3)
                        || (screen == Screen::DecodersExtra
                            && (index != 2 || cfg!(feature = "freedv"))) =>
                {
                    let code = if screen == Screen::Decoders {
                        index as u32 + 1
                    } else if screen == Screen::DecodersExtra && index == 5 {
                        crate::lionel_decoder::DecoderKind::Mt63 as u32
                    } else if screen == Screen::DecodersExtra && index == 3 {
                        crate::lionel_decoder::DecoderKind::Dpmr as u32
                    } else if screen == Screen::DecodersExtra && index == 4 {
                        crate::lionel_decoder::DecoderKind::Ft2 as u32
                    } else if screen == Screen::DecodersExtra {
                        index as u32 + crate::lionel_decoder::DecoderKind::Sitor as u32
                    } else {
                        [
                            crate::lionel_decoder::DecoderKind::Ft4,
                            crate::lionel_decoder::DecoderKind::Wspr,
                            crate::lionel_decoder::DecoderKind::Fst4w,
                        ][index] as u32
                    };
                    self.decoder = crate::lionel_decoder::DecoderKind::from_code(code);
                    self.decoder_text.clear();
                    self.clear_received_messages();
                    self.decoder_page = 0;
                    self.decoder_page_count = 1;
                    let _ = self.decoder_text.push_str("STARTING CORE");
                    self.screen = self.decoder_screen();
                }
                Screen::Decoders if index == 4 => {
                    self.decoder = Some(crate::lionel_decoder::DecoderKind::Dmr);
                    self.decoder_page = 0;
                    self.decoder_page_count = 2;
                    self.decoder_text.clear();
                    let _ = self.decoder_text.push_str("SEARCHING DMR");
                    self.screen = Screen::Decoder;
                }
                Screen::Decoder if index == 5 && self.decoder.and_then(|k| k.next_js8()).is_some() => {
                    self.decoder = self.decoder.and_then(|k| k.next_js8());
                    self.decoder_page = 0;
                    self.decoder_page_count = 1;
                    self.decoder_text.clear();
                    self.clear_received_messages();
                    let _ = self.decoder_text.push_str("WAITING FOR UTC SLOT");
                }
                Screen::Decoder | Screen::RdsDetails if index == 5 && self.decoder_page_count > 1 => {
                    self.decoder_page = (self.decoder_page + 1) % self.decoder_page_count.max(1);
                    self.decoder_text.clear();
                    let _ = self.decoder_text.push_str("LOADING");
                }
                Screen::Decoder if index == 2 && self.decoder.is_some_and(|k| k.is_freedv()) => {
                    use crate::lionel_decoder::DecoderKind::{FreeDv1600, FreeDv700d};
                    self.decoder = Some(if self.decoder == Some(FreeDv700d) { FreeDv1600 } else { FreeDv700d });
                    self.decoder_text.clear();
                    let _ = self.decoder_text.push_str("SEARCHING FREEDV");
                }
                Screen::Decoder if index == 2 && self.decoder == Some(crate::lionel_decoder::DecoderKind::Mt63) => {
                    self.screen = Screen::Mt63Settings;
                }
                Screen::Mt63Settings if index < 3 => next.mt63_width = crate::lionel_mt63::WIDTHS[index],
                Screen::Mt63Settings if index == 3 => next.mt63_short = !next.mt63_short,
                Screen::Decoder | Screen::DecoderHistory | Screen::Mt63Settings
                    if ((screen == Screen::Mt63Settings && index == 4) || (screen != Screen::Mt63Settings && index == 2))
                        && !self.decoder_presets().is_empty() =>
                {
                    self.preset_failed = false;
                    self.preset_page = self
                        .decoder_presets()
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, preset)| preset.hz.abs_diff(settings.frequency))
                        .map_or(0, |(i, _)| i / PRESETS_PER_PAGE);
                    self.screen = Screen::DecoderPresets;
                }
                Screen::DecoderHistory if matches!(key, HISTORY_UP | HISTORY_DOWN) => {
                    self.message_history.scroll(key == HISTORY_DOWN, history_rows(self.display_orientation() % 2 == 1));
                }
                Screen::DecoderPresets => {
                    self.preset_failed = false;
                    match key {
                        FT8_DEPTH if self.decoder == Some(crate::lionel_decoder::DecoderKind::Ft8) => next.ft8_depth = settings.ft8_depth.next(),
                        PRESET_PREV => self.preset_page = self.preset_page.saturating_sub(1),
                        PRESET_NEXT if self.preset_key_enabled(key) => self.preset_page += 1,
                        _ => self.preset_request = self.preset_for_key(key),
                    }
                }
                Screen::Drm if key == crate::lionel_drm::FAVORITE_KEY => {
                    if let Some(index) = self.drm_favorite_index(&settings) {
                        self.drm_favorite_entries[index] = Default::default();
                        self.drm_favorites_changed = true;
                    } else if let Some(service) = self.drm_favorite_service()
                        && let Some(index) = self.drm_favorite_entries.iter().position(|item| item.hz == 0)
                    {
                        let vhf = self.decoder == Some(crate::lionel_decoder::DecoderKind::DrmVhf);
                        let mut favorite = crate::lionel_drm::Favorite::new(settings.frequency, vhf, &service.label);
                        favorite.wide = self.decoder == Some(crate::lionel_decoder::DecoderKind::DrmA);
                        self.drm_favorite_entries[index] = favorite;
                        self.drm_favorites_changed = true;
                    }
                }
                Screen::Drm if index == 4 && self.drm.audio_services().count() > 1 => {
                    self.screen = Screen::DrmServices;
                }
                Screen::Drm if index == 3 && self.drm.stereo() => {
                    self.drm_channel = self.drm_channel.next();
                }
                #[cfg(feature = "drm-journaline")]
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
                Screen::Time if key == TIME_AUTO_KEY => next.clock_autoset = !settings.clock_autoset,
                Screen::Time if index < 5 => {
                    self.time_action = Some(
                        [
                            crate::lionel_rtc::Action::HourUp,
                            crate::lionel_rtc::Action::MinuteUp,
                            crate::lionel_rtc::Action::RoundMinute,
                            crate::lionel_rtc::Action::HourDown,
                            crate::lionel_rtc::Action::MinuteDown,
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
        if next.frequency != settings.frequency || next.mode != settings.mode || self.screen == Screen::More {
            self.clear_rds_reception();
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

fn dmr_identity(line: &str) -> Option<(&str, &str, bool)> {
    let identity = line.strip_prefix("LAST ").unwrap_or(line);
    let (tag, rest) = identity.split_once(' ')?;
    if !matches!(tag, "SRC" | "TG" | "ID") {
        return None;
    }
    let (id, name) = rest.split_once(' ').unwrap_or((rest, ""));
    if id.is_empty() || !id.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    Some((&line[..line.len() - rest.len() + id.len()], name, tag == "SRC"))
}

pub(crate) fn draw_dmr_text<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, value: &str, settings: &Settings, portrait: bool,
) -> Result<(), D::Error> {
    use embedded_graphics::mono_font::ascii::FONT_7X13;
    let other = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let short = MonoTextStyle::new(&FONT_7X13, Rgb565::WHITE);
    let x = if portrait { 10 } else { 145 };
    let mut rows = value.lines();
    if let Some(status) = rows.next() {
        Text::new(status, Point::new(x, if portrait { 145 } else { 62 }), other).draw(target)?;
    }
    let mut y = if portrait { 165 } else { 67 };
    for line in rows {
        if let Some((id, name, source)) = dmr_identity(line) {
            let color = if source {
                ACCENT
            } else if settings.theme == 4 {
                Rgb565::new(1, 20, 22)
            } else {
                Rgb565::new(10, 47, 31)
            };
            if portrait {
                for (label, ink) in [(id, Rgb565::WHITE), (name, color)] {
                    let mut row = String::<40>::new();
                    for word in label.split_whitespace() {
                        if !row.is_empty() && row.chars().count() + 1 + word.chars().count() > 10 {
                            draw_medium_text(target, &row, Point::new(x, y), ink)?;
                            y += 32;
                            row.clear();
                        }
                        if !row.is_empty() { let _ = row.push(' '); }
                        for ch in word.chars() {
                            if row.chars().count() == 10 {
                                draw_medium_text(target, &row, Point::new(x, y), ink)?;
                                y += 32;
                                row.clear();
                            }
                            let _ = row.push(ch);
                        }
                    }
                    if !row.is_empty() {
                        draw_medium_text(target, &row, Point::new(x, y), ink)?;
                        y += 32;
                    }
                }
                y += 8;
            } else {
                draw_medium_text(target, id, Point::new(x, y), Rgb565::WHITE)?;
                if !name.is_empty() {
                    let offset = 15 * (id.chars().count() as i32 + 1);
                    if offset + 15 * name.chars().count() as i32 <= 320 {
                        draw_medium_text(target, name, Point::new(x + offset, y), color)?;
                    } else {
                        Text::new(name, Point::new(x, y + 40),
                            MonoTextStyle::new(&FONT_10X20, color)).draw(target)?;
                    }
                }
                y += 44;
            }
        } else {
            let tail = if portrait { Point::new(x, y + 16) } else { Point::new(x, 169) };
            Text::new(line, tail, short).draw(target)?;
        }
    }
    Ok(())
}

pub(crate) fn draw_large_key<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, label: &str, origin: Point,
) -> Result<(), D::Error> {
    draw_scaled_text::<2, 1, _>(target, label, origin, Rgb565::WHITE)
}

pub(crate) fn draw_frequency_entry<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, entry: &str, origin: Point,
) -> Result<(), D::Error> {
    draw_scaled_text::<6, 5, _>(target, entry, origin, ACCENT)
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

pub(crate) fn draw_time_autoset<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, settings: &Settings, bounds: Rectangle,
) -> Result<(), D::Error> {
    let label = if settings.clock_autoset { "AUTOSET ON" } else { "AUTOSET OFF" };
    Text::with_alignment(label, bounds.center() + Point::new(0, 5),
        MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE), Alignment::Center)
        .draw(target)?;
    Ok(())
}

pub(crate) fn gain_db_label(value:i16)->String<20> {
    let mut label=String::new();
    let _=write!(label,"{}{}.{:01} dB",if value<0 {"-"} else {"+"},value.abs()/10,value.abs()%10);
    label
}

fn lf_capacitor_label(code: u16) -> String<20> {
    // Interpolate the 3–244 pF endpoints in CMX918 DS v2.0 pp. 48–49.
    // This is the same nominal scale used for the Lionel loop tuning chart.
    let tenths_pf = 30 + (2410 * u32::from(code) + 4095 / 2) / 4095;
    let mut label = String::new();
    let _ = write!(label, "Code {code} ~{}.{} pF", tenths_pf / 10, tenths_pf % 10);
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
    let lower=if lf {lf_capacitor_label(settings.lf_capacitor)}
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
                let font = if row == 1 { &FONT_8X13_BOLD } else { &FONT_10X20 };
                Text::with_alignment(value, Point::new(86, top+42), MonoTextStyle::new(font, ACCENT), Alignment::Center)
                    .draw(target)?;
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
            let bounds = if lf {
                Rectangle::new(Point::new(132, top), Size::new(168, 78))
            } else {
                Rectangle::new(Point::new(144, top), Size::new(140, 78))
            };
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
    let step = settings.tuning_step();
    let next_place = weights[index] * 10;
    step >= next_place && step.is_multiple_of(next_place)
}

pub(crate) fn draw_frequency<D:DrawTarget<Color=Rgb565>>(
    target:&mut D,panel:&Panel,settings:&Settings,portrait:bool,
)->Result<(),D::Error> {
    if settings.mode == Mode::Wfm && !cfg!(feature = "basic-receiver") {
        let rds = panel.home_rds(settings.frequency);
        let pos = if portrait { Point::new(8, 285) } else { Point::new(240, 77) };
        target.fill_solid(&Rectangle::new(pos - Point::new(0, 12), Size::new(160, 16)), Rgb565::new(1, 6, 6))?;
        let label = if rds.present { "RDS" } else { "RDS..." };
        Text::new(label, pos, MonoTextStyle::new(&FONT_8X13_BOLD,
            if rds.present { ACCENT } else { DIM })).draw(target)?;
        let mut x = pos.x + label.len() as i32 * 8;
        for (on, label) in [(rds.tp, " TP"), (rds.ta, " TA"), (rds.time, " CT")] {
            if on {
                Text::new(label, Point::new(x, pos.y), MonoTextStyle::new(&FONT_8X13_BOLD, ACCENT)).draw(target)?;
                x += label.len() as i32 * 8;
            }
        }
        Text::new("STEREO", pos + Point::new(110, 0), MonoTextStyle::new(&FONT_8X13_BOLD,
            if rds.stereo { ACCENT } else { DIM })).draw(target)?;
        if let Some(name) = rds.station {
            crate::lionel_analyzer_ui::draw_station_name(target, name, portrait)?;
            let mut dial = String::<20>::new();
            let _ = write!(dial, "{}.{:06}", settings.frequency / 1_000_000, settings.frequency % 1_000_000);
            while dial.ends_with('0') && !dial.as_bytes().ends_with(b".0") { dial.pop(); }
            let _ = dial.push_str(" MHz");
            if portrait && dial.len() * 15 > 162 {
                draw_scaled_text::<6, 5, _>(target, &dial,
                    Point::new((172 - dial.len() as i32 * 12) / 2, 102), Rgb565::WHITE)?;
            } else {
                let pos = if portrait { Point::new((172 - dial.len() as i32 * 15) / 2, 100) } else { Point::new(4, 48) };
                draw_medium_text(target, &dial, pos, Rgb565::WHITE)?;
            }
            return Ok(());
        }
    }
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
    let (channel, shared_channel) = crate::lionel_channels::labels(settings.frequency, settings.mode);
    let channel_font = if shared_channel.is_some() { &FONT_8X13_BOLD } else { &FONT_10X20 };
    let (unit_x, top) = if portrait {
        // Center the full suffix in portrait, including MHz when there is no label.
        let width = 45 + channel.as_ref().map_or(0, |name| {
            8 + name.len() as i32 * channel_font.character_size.width as i32
        });
        ((172 - width) / 2, 102)
    } else {
        (x + 4, 32)
    };
    draw_medium_text(target, "MHz", Point::new(unit_x, top), Rgb565::WHITE)?;
    let channel_ink = MonoTextStyle::new(channel_font, ACCENT);
    if let Some(name) = channel {
        let baseline = if shared_channel.is_some() { 13 } else { 20 };
        Text::new(&name, Point::new(unit_x + 53, top + baseline), channel_ink).draw(target)?;
    }
    if let Some(name) = shared_channel {
        Text::new(&name, Point::new(unit_x + 53, top + 26), channel_ink).draw(target)?;
    }
    Ok(())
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
            crate::lionel_portrait::draw_dial(target, panel, settings)?;
        } else {
            target.fill_solid(&Rectangle::new(Point::new(0, 0), Size::new(412, 81)), background)?;
            draw_frequency(target, panel, settings, false)?;
        }
    }
    draw_home_arrows(target, portrait, panel.tuning_direction())
}

pub fn draw_home<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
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
    draw_frequency(target, panel, settings, false)?;
    let mut antenna=String::<12>::new();let _=write!(antenna,"Ant {}",settings.antenna_label());
    Text::new(&antenna,Point::new(416,17),text).draw(target)?;
    draw_home_arrows(target, false, None)?;
    for (index,label) in ["MODE","STEP","RF/IF","AUDIO","MORE..."].into_iter().enumerate() {
        let left=index as i32*128;
        // Two-line controls occupy two 30-pixel cells; More has one centered cell.
        let top=if index==4 {129} else {114};
        let color = if label == "MORE..." { NAVIGATION } else { Rgb565::WHITE };
        draw_medium_text(target,label,Point::new(left+10,top),color)?;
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
        Screen::Mt63Settings => crate::lionel_mt63::WIDTHS.iter().position(|&w| w == settings.mt63_width),
        Screen::Mode => Some(settings.mode.index()),
        Screen::Filter => settings
            .mode
            .filters()
            .iter()
            .position(|value| *value == settings.filter()),
        Screen::Step => CW_STEPS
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

pub(crate) fn decoder_preset_bounds(portrait: bool, key: u8) -> Option<Rectangle> {
    if key == 0 {
        return Some(if portrait {
            crate::lionel_portrait::BACK
        } else {
            Rectangle::new(Point::new(4, 112), Size::new(120, 56))
        });
    }
    if key == FT8_DEPTH {
        return Some(if portrait {
            Rectangle::new(Point::new(5, 584), Size::new(162, 50))
        } else {
            Rectangle::new(Point::new(4, 55), Size::new(120, 49))
        });
    }
    let index = i32::from(key.checked_sub(1)?);
    (key <= PRESET_NEXT).then(|| if portrait {
        Rectangle::new(Point::new(5, 60 + index * 80), Size::new(162, 72))
    } else {
        Rectangle::new(Point::new(129 + index % 3 * 171, 1 + index / 3 * 86), Size::new(169, 84))
    })
}

fn more_usb_drive_bounds() -> Rectangle {
    Rectangle::new(Point::new(1, 1), Size::new(126, 84))
}

fn more_demo_buttons(drm: bool) -> impl Iterator<Item = (u8, Rectangle)> {
    let (x, y, width, height) = (471, 87, 169, 84);
    let demo_width = if drm { width / 2 } else { width };
    let demo = Rectangle::new(Point::new(x, y), Size::new(demo_width, height));
    let more = Rectangle::new(
        Point::new(x + demo_width as i32 + 2, y),
        Size::new(width.saturating_sub(demo_width + 2), height),
    );
    core::iter::once((MORE_DEMO_KEY, demo)).chain(drm.then_some((6, more)))
}

fn draw_more_demo_buttons<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    style: PrimitiveStyle<Rgb565>,
) -> Result<(), D::Error> {
    for (key, bounds) in more_demo_buttons(panel.drm_available) {
        let label = if key == MORE_DEMO_KEY { "DEMO" } else { "MORE..." };
        let color = if key == MORE_DEMO_KEY { Rgb565::WHITE } else { NAVIGATION };
        bounds.into_styled(style).draw(target)?;
        Text::with_alignment(label, bounds.center() + Point::new(0, 5),
            MonoTextStyle::new(&FONT_10X20, color), Alignment::Center).draw(target)?;
        crate::lionel_portrait::press_outline(target, panel, key, bounds)?;
    }
    Ok(())
}

pub(crate) fn draw_usb_drive<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, status: UsbDriveStatus, portrait: bool,
) -> Result<(), D::Error> {
    let (status, hint, portrait_hint) = match status {
        UsbDriveStatus::Preparing => ("Preparing SD", "Reception paused", ["Reception", "paused"]),
        UsbDriveStatus::Shared => ("SD card shared", "Eject on PC before Exit", ["Eject on PC", "before Exit"]),
        UsbDriveStatus::NoCard => ("No SD card", "Insert card, then reopen", ["Insert card,", "then reopen"]),
        UsbDriveStatus::Ejected => ("SD card ejected", "Exit to resume reception", ["Exit to resume", "reception"]),
    };
    let style = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    if portrait {
        draw_menu_label(target, "USB DRIVE", Rectangle::new(Point::new(5, 80), Size::new(162, 82)), ACCENT)?;
        for (label, y) in [(status, 210), (portrait_hint[0], 300), (portrait_hint[1], 326)] {
            Text::with_alignment(label, Point::new(86, y), style, Alignment::Center).draw(target)?;
        }
    } else {
        draw_medium_text(target, "USB DRIVE", Point::new(145, 12), ACCENT)?;
        Text::new(status, Point::new(145, 77), style).draw(target)?;
        Text::new(hint, Point::new(145, 117), style).draw(target)?;
    }
    Ok(())
}

pub(crate) fn decoder_preset_key(portrait: bool, point: Point) -> Option<u8> {
    (0..=FT8_DEPTH).find(|&key| decoder_preset_bounds(portrait, key).unwrap().contains(point))
}

pub(crate) fn draw_decoder_presets<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    let back = decoder_preset_bounds(portrait, 0).unwrap();
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    back.into_styled(fill).draw(target)?;
    draw_menu_label(target, "BACK", back, NAVIGATION)?;
    if portrait { crate::lionel_portrait::press_outline(target, panel, 0, back)?; }
    let Some(kind) = panel.decoder else { return Ok(()); };
    let pages = panel.decoder_preset_pages();
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let accent = MonoTextStyle::new(&FONT_10X20, Rgb565::new(18, 60, 24));
    let mut heading = String::<16>::new();
    let _ = write!(heading, "{} USB DIAL", kind.name());
    let mut page = String::<16>::new();
    let _ = write!(page, "{}/{}", panel.preset_page + 1, pages);
    let ft8 = kind == crate::lionel_decoder::DecoderKind::Ft8;
    let (heading_pos, page_pos, error_pos) = if portrait && ft8 {
        heading.clear();
        let _ = write!(heading, "FT8");
        (Point::new(10, 565), Point::new(95, 565), Point::new(49, 565))
    } else if portrait {
        (
            Point::new(10, 567),
            Point::new(10, 596),
            Point::new(10, 625),
        )
    } else {
        heading.clear();
        let _ = write!(heading, "{} USB", kind.name());
        (Point::new(8, 21), Point::new(8, 46), Point::new(8, 95))
    };
    Text::new(&heading, heading_pos, accent).draw(target)?;
    if !(ft8 && panel.preset_failed) {
        Text::new(&page, page_pos, text).draw(target)?;
    }
    if ft8 {
        let bounds = decoder_preset_bounds(portrait, FT8_DEPTH).unwrap();
        bounds.into_styled(fill).draw(target)?;
        draw_menu_label(target, settings.ft8_depth.label(), bounds, Rgb565::WHITE)?;
        if portrait { crate::lionel_portrait::press_outline(target, panel, FT8_DEPTH, bounds)?; }
    }
    if panel.preset_failed {
        let error_pos = if ft8 && !portrait { page_pos } else { error_pos };
        Text::new("TUNE FAILED", error_pos, text).draw(target)?;
    }
    for key in 1..=PRESET_NEXT {
        let preset = panel.preset_for_key(key);
        let label = match (key, preset) {
            (_, Some(preset)) => preset.band,
            (PRESET_PREV, _) if pages > 1 => "<- PREV",
            (PRESET_NEXT, _) if pages > 1 => "NEXT ->",
            _ => continue,
        };
        let bounds = decoder_preset_bounds(portrait, key).unwrap();
        bounds.into_styled(fill).draw(target)?;
        if let Some(preset) = preset {
            let style = if settings.frequency == preset.hz && settings.mode == Mode::Usb {
                accent
            } else {
                text
            };
            Text::new(label, bounds.top_left + Point::new(7, 27), style).draw(target)?;
            draw_decoder_frequency(target, preset.hz, bounds.top_left + Point::new(7, 53), style)?;
        } else {
            let color = if panel.preset_key_enabled(key) { NAVIGATION } else { DIM };
            draw_menu_label(target, label, bounds, color)?;
        }
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, key, bounds)?;
        }
    }
    Ok(())
}

fn decoder_frequency_label(frequency: u32) -> String<16> {
    let mut dial = String::new();
    let _ = write!(dial, "{}.{:06}", frequency / 1_000_000, frequency % 1_000_000);
    let min_len = dial.len() - 3;
    while dial.len() > min_len && dial.ends_with('0') {
        dial.pop();
    }
    let _ = dial.push_str(" MHz");
    dial
}

pub(crate) fn draw_decoder_frequency<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    frequency: u32,
    point: Point,
    style: MonoTextStyle<'_, Rgb565>,
) -> Result<(), D::Error> {
    let dial = decoder_frequency_label(frequency);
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
        if station.is_dsc() && !portrait
            && let Some((split, _)) = text.match_indices('\n').nth(2)
        {
            draw_decoder_text(target, &text[..split], x, y, 23, 3)?;
            return draw_decoder_text(target, &text[split + 1..], 395, y, 23, 4);
        }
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

const HISTORY_SETTINGS: u8 = 3;
const HISTORY_UP: u8 = 4;
const HISTORY_DOWN: u8 = 5;
const HISTORY_PORTRAIT_BACK: Rectangle = Rectangle::new(Point::new(5, 3), Size::new(162, 62));

const fn history_rows(portrait: bool) -> usize {
    if portrait { 10 } else { 6 }
}

fn history_controls(portrait: bool) -> [(u8, Rectangle); 4] {
    let rect = |x, y, w, h| Rectangle::new(Point::new(x, y), Size::new(w, h));
    if portrait {
        [
            (0, HISTORY_PORTRAIT_BACK),
            (HISTORY_SETTINGS, rect(5, 533, 162, 52)),
            (HISTORY_UP, rect(5, 591, 78, 44)),
            (HISTORY_DOWN, rect(89, 591, 78, 44)),
        ]
    } else {
        [
            (0, rect(1, 88, 126, 82)),
            (HISTORY_SETTINGS, rect(1, 2, 126, 82)),
            (HISTORY_UP, rect(580, 2, 58, 82)),
            (HISTORY_DOWN, rect(580, 88, 58, 82)),
        ]
    }
}

fn history_key(portrait: bool, x: u16, y: u16) -> Option<u8> {
    let point = Point::new(i32::from(x), i32::from(y));
    // Back is the only control in this part of the screen. Include the
    // narrow bezel-side margins and a little room below the visible button.
    if portrait && x < 172 && i32::from(y) < HISTORY_PORTRAIT_BACK.top_left.y
        + HISTORY_PORTRAIT_BACK.size.height as i32 + 4
    {
        return Some(0);
    }
    history_controls(portrait).into_iter()
        .find_map(|(key, bounds)| bounds.contains(point).then_some(key))
}

pub(crate) fn portrait_history_point(x: u16, y: u16) -> Option<(u16, u16)> {
    let key = history_key(true, x, y)?;
    let point = history_controls(false).into_iter()
        .find_map(|(control, bounds)| (control == key).then(|| bounds.center()))?;
    Some((point.x as u16, point.y as u16))
}

fn decoder_cycle_bounds(panel: &Panel, portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(9, 121), Size::new(154, 8))
    } else {
        let width = if panel.screen == Screen::DecoderHistory { 428 } else { 320 };
        Rectangle::new(Point::new(141, 27), Size::new(width, 8))
    }
}

pub(crate) fn draw_slot_count<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, panel: &Panel, portrait: bool,
) -> Result<(), D::Error> {
    use embedded_graphics::mono_font::ascii::FONT_8X13;
    let Some(stats) = panel.last_slot else { return Ok(()); };
    if stats.count > 0 && panel.decoder == Some(crate::lionel_decoder::DecoderKind::Ft8)
        && panel.message_history.count == 0
    {
        return Ok(());
    }
    let history = panel.screen == Screen::DecoderHistory;
    let mut count = String::<4>::new();
    if stats.count > 0 || panel.ft_searching { let _ = count.push('+'); }
    let _ = write!(count, "{}", stats.count);
    let mut peak = String::<9>::new();
    let _ = write!(peak, "(max.{})", stats.peak);
    let right = if portrait { 162 } else if history { 568 } else { 458 };
    let y = if portrait && history { 85 } else if portrait { 95 } else { 22 };
    let small = MonoTextStyle::new(&FONT_8X13, ACCENT);
    Text::with_alignment(&peak, Point::new(right, y), small, Alignment::Right).draw(target)?;
    let count_right = right - peak.len() as i32 * 8 - 3;
    Text::with_alignment(&count, Point::new(count_right, y),
        MonoTextStyle::new(&FONT_10X20, ACCENT), Alignment::Right).draw(target)?;
    if let Some(dt) = stats.offset_tenths {
        let abs = dt.unsigned_abs();
        let mut offset = String::<9>::new();
        let _ = write!(offset, "{}{}.{}s", if dt < 0 { '-' } else { '+' }, abs / 10, abs % 10);
        let at = if portrait && history { Point::new(right, 100) }
            else { Point::new(count_right - count.len() as i32 * 10 - 8, y) };
        Text::with_alignment(&offset, at, small, Alignment::Right).draw(target)?;
    }
    Ok(())
}

pub(crate) fn draw_decoder_cycle<D: DrawTarget<Color = Rgb565>>(
    target: &mut D, panel: &Panel, portrait: bool,
) -> Result<(), D::Error> {
    let bounds = decoder_cycle_bounds(panel, portrait);
    target.fill_solid(&bounds, DIM)?;
    let width = bounds.size.width * u32::from(panel.decoder_cycle_percent.min(100)) / 100;
    if width != 0 {
        target.fill_solid(&Rectangle::new(bounds.top_left, Size::new(width, bounds.size.height)), ACCENT)?;
    }
    Ok(())
}

/// Rows to repaint in the cached frame. Repaint the entire bar, including
/// the track, before sending the frame to the panel.
pub fn decoder_cycle_damage(panel: &Panel, search_changed: bool) -> core::ops::Range<usize> {
    let portrait = panel.display_orientation() % 2 == 1;
    let bounds = decoder_cycle_bounds(panel, portrait);
    if portrait {
        let y = bounds.top_left.y as usize;
        // The portrait search label sits on the mode line above the frequency.
        let first = if search_changed { 80 } else { y };
        return first..y + bounds.size.height as usize;
    }
    let end = 640 - bounds.top_left.x as usize;
    end - bounds.size.width as usize..end
}

fn history_color(message: &str, theme: u8) -> Rgb565 {
    if message.split_ascii_whitespace().any(|token| token.trim_end_matches(';') == "RR73") {
        // A separate sign-off color that stays readable on the selected background.
        match theme {
            1 => Rgb565::new(16, 50, 31),
            2 => Rgb565::new(31, 48, 10),
            3 => Rgb565::new(15, 54, 18),
            4 => Rgb565::new(19, 10, 4),
            _ => Rgb565::new(31, 46, 8),
        }
    } else if message.split_ascii_whitespace().next() == Some("CQ") {
        ACCENT
    } else {
        Rgb565::WHITE
    }
}

fn wrap_history_message(message: &str, columns: usize) -> (&str, &str) {
    let Some((limit, _)) = message.char_indices().nth(columns) else { return (message, "") };
    let split = message[..limit].rfind(' ')
        .filter(|&at| message[at + 1..].chars().count() <= columns)
        .unwrap_or(limit);
    let (first, second) = message.split_at(split);
    (first, second.trim_start())
}

pub(crate) fn draw_message_history<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    use embedded_graphics::{mono_font::ascii::{FONT_5X8, FONT_6X12, FONT_7X13, FONT_8X13}, primitives::Triangle};

    let rows = history_rows(portrait);
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    for (key, bounds) in history_controls(portrait) {
        bounds.into_styled(fill).draw(target)?;
        match key {
            0 => draw_menu_label(target, "BACK", bounds, NAVIGATION)?,
            HISTORY_SETTINGS if !portrait => draw_medium_text(
                target, "SETTINGS", bounds.top_left + Point::new(3, 26), Rgb565::WHITE,
            )?,
            HISTORY_SETTINGS => draw_menu_label(target, "SETTINGS", bounds, Rgb565::WHITE)?,
            _ => {
                let down = key == HISTORY_DOWN;
                let color = if panel.message_history.can_scroll(down, rows) { NAVIGATION } else { DIM };
                let center = bounds.center();
                let direction = if down { 1 } else { -1 };
                Triangle::new(
                    center + Point::new(0, 10 * direction),
                    center + Point::new(-12, -7 * direction),
                    center + Point::new(12, -7 * direction),
                )
                .into_styled(PrimitiveStyle::with_fill(color))
                .draw(target)?;
            }
        }
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, key, bounds)?;
        }
    }
    let Some(kind) = panel.decoder else { return Ok(()) };
    use crate::lionel_decoder::DecoderKind;
    let match_message_font = matches!(kind, DecoderKind::Ft8 | DecoderKind::Ft4 | DecoderKind::Ft2);
    // Eight 10-pixel time glyphs plus a gap on landscape FT screens.
    let time_column = if match_message_font { 88 } else { 64 };
    let message_width = 499 - (141 + time_column) as usize;
    let title = MonoTextStyle::new(&FONT_10X20, ACCENT);
    let (heading, frequency, list) = if portrait {
        (Point::new(9, 85), Point::new(9, 118), Point::new(9, 144))
    } else {
        (Point::new(141, 22), Point::new(192, 22), Point::new(141, 50))
    };
    Text::new(kind.name(), heading, title).draw(target)?;
    if match_message_font && panel.ft_searching {
        let at = if portrait { Point::new(9, 100) } else { Point::new(345, heading.y) };
        Text::new("DECODING", at, MonoTextStyle::new(&FONT_8X13, ACCENT)).draw(target)?;
    }
    draw_decoder_frequency(target, settings.frequency, frequency, title)?;
    draw_slot_count(target, panel, portrait)?;
    draw_decoder_cycle(target, panel, portrait)?;
    if panel.message_history.count == 0 {
        draw_decoder_text(target, &panel.decoder_text, list.x, list.y, if portrait { 15 } else { 43 }, 3)?;
    }
    for (row, line) in panel.message_history.visible(rows).enumerate() {
        let origin = list + Point::new(0, row as i32 * if portrait { 39 } else { 23 });
        let (utc, data) = line.split_once('\t').unwrap_or(("", &line));
        let (message, snr) = data.split_once('\t').unwrap_or((data, ""));
        let length = message.chars().count();
        let color = history_color(message, settings.theme);
        // Keep UTC above the message in the narrow layout. Both layouts
        // preserve the full message and a fixed right-aligned signal column.
        let (font, columns) = if portrait && match_message_font {
            // Reserve the rendered SNR width plus a gap. Each history entry
            // has room for two message lines below its UTC timestamp.
            let cells = |width: usize| (158 / width).saturating_sub(snr.len() + 1);
            if length <= 2 * cells(7) { (&FONT_7X13, cells(7)) }
            else if length <= 2 * cells(6) { (&FONT_6X12, cells(6)) }
            else { (&FONT_5X8, cells(5)) }
        } else if portrait {
            if length <= 32 { (&FONT_7X13, 16) }
            else if length <= 38 { (&FONT_6X12, 19) }
            else { (&FONT_5X8, 23) }
        } else if length <= message_width / 10 {
            (&FONT_10X20, message_width / 10)
        } else if length <= message_width / 8 {
            (&FONT_8X13, message_width / 8)
        } else {
            (&FONT_6X12, message_width / 6)
        };
        let time_font = if match_message_font { font } else if portrait { &FONT_6X12 } else { &FONT_7X13 };
        let text_at = origin + if portrait {
            Point::new(0, time_font.character_size.height as i32)
        } else {
            Point::new(time_column, 0)
        };
        Text::new(utc, origin, MonoTextStyle::new(time_font, Rgb565::WHITE)).draw(target)?;
        let style = MonoTextStyle::new(font, color);
        let (first, second) = wrap_history_message(message, columns);
        Text::new(first, text_at, style).draw(target)?;
        if !second.is_empty() {
            Text::new(second, text_at + Point::new(0, 13), style).draw(target)?;
        }
        let (edge, font) = if portrait {
            (166, if match_message_font { font } else { &FONT_6X12 })
        } else {
            (568, &FONT_10X20)
        };
        Text::with_alignment(snr, Point::new(edge, text_at.y), MonoTextStyle::new(font, color),
                             Alignment::Right).draw(target)?;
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
        draw_home(target, panel, &shown)?;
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
    if screen.is_spectrum() {
        return crate::lionel_analyzer_ui::draw_spectrum(target, panel, settings);
    }
    if panel.is_visual_cw() { return crate::lionel_cw_ui::draw(target, panel, settings, false); }
    if screen.is_drm_playback() {
        return crate::lionel_drm::draw(target, panel, settings, false);
    }
    if screen == Screen::StationDecoder {
        return draw_station_decoder(target, panel, settings, false);
    }
    if screen == Screen::DecoderPresets {
        return draw_decoder_presets(target, panel, settings, false);
    }
    if screen == Screen::DecoderHistory {
        return draw_message_history(target, panel, settings, false);
    }
    if panel.has_playback_controls() {
        crate::lionel_drm::draw_playback_volume(target, panel, settings, false)?;
    } else {
        let shortcut = match screen {
            Screen::More if USB_DRIVE_SUPPORTED => Some("USB DRIVE"),
            Screen::Decoders => Some("CW VISUAL"),
            Screen::DecodersMore => Some("MORE..."),
            Screen::DecodersExtra => Some("HF DSC"),
            _ => None,
        };
        let back = if screen == Screen::Time {
            let autoset = time_autoset_bounds(false);
            autoset.into_styled(button).draw(target)?;
            draw_time_autoset(target, settings, autoset)?;
            let back = time_back_bounds(false);
            back.into_styled(button).draw(target)?;
            back
        } else if shortcut.is_some() {
            MORE_LANDSCAPE_BACK
        } else {
            Rectangle::new(Point::new(1, 105), Size::new(126, 65))
        };
        if let Some(label) = shortcut {
            back.into_styled(button).draw(target)?;
            let usb = more_usb_drive_bounds();
            usb.into_styled(button).draw(target)?;
            draw_menu_label(target, label, usb, if label == "MORE..." { NAVIGATION } else { Rgb565::WHITE })?;
        } else if screen != Screen::Time {
            Rectangle::new(Point::new(1, 1), Size::new(126, 170)).into_styled(button).draw(target)?;
        }
        let label = match screen { Screen::Frequency => "CANCEL", Screen::UsbDrive => "EXIT", _ => "BACK" };
        draw_menu_label(target, label, back, NAVIGATION)?;
    }
    if screen == Screen::UsbDrive { return draw_usb_drive(target, panel.usb_drive_status, false); }
    if screen == Screen::DrmStations {
        return crate::lionel_drm_schedule::draw(target, panel, false);
    }
    if screen == Screen::DrmScan {
        return crate::lionel_drm_schedule::draw_scan(target, panel, false);
    }
    if screen == Screen::Settings || screen == Screen::SettingsMore {
        draw_menu_label(target,panel.save_label(*settings),Rectangle::new(Point::new(1,1),Size::new(126,84)),SAVE_STATUS)?;
    }
    if screen == Screen::Filter {
        draw_menu_label(target, &filter_mode_label(settings),
            Rectangle::new(Point::new(132, 89), Size::new(504, 76)), Rgb565::WHITE)?;
    }
    if screen == Screen::DeviceInfo {
        return draw_device_info(target, panel.device_info, false);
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
        Text::new("CANCEL", Point::new(15, 40), MonoTextStyle::new(&FONT_10X20, NAVIGATION)).draw(target)?;
        let enabled=panel.entry_frequency().is_some();
        Rectangle::new(Point::new(1,71),Size::new(126,100))
            .into_styled(if enabled { button } else { background }).draw(target)?;
        Text::new("ENTER",Point::new(15,93),MonoTextStyle::new(&FONT_10X20,if enabled {Rgb565::WHITE} else {Rgb565::new(16,32,16)})).draw(target)?;
        draw_frequency_entry(target, &panel.entry, Point::new(4, 102))?;
        Text::new("MHz",Point::new(15,157),text).draw(target)?;
        for (visual,index) in HORIZONTAL_FREQUENCY_KEYS.into_iter().enumerate() {
            let x=128+(visual%6) as i32*85;let y=(visual/6) as i32*86;
            Rectangle::new(Point::new(x+1,y+1),Size::new(83,84)).into_styled(button).draw(target)?;
            draw_large_key(target,FREQUENCY_KEYS[index],Point::new(x+32,y+20))?;
        }
        return Ok(());
    }
    if screen == Screen::RdsDetails {
        return crate::lionel_analyzer_ui::draw_rds_details(target, panel, settings, false);
    }
    if screen == Screen::Decoder {
        if let Some(kind) = panel.decoder {
            let timed = panel.shows_decoder_cycle();
            let heading_y = if timed { 22 } else { 40 };
            Text::new(kind.name(), Point::new(145, heading_y), text).draw(target)?;
            if timed {
                draw_slot_count(target, panel, false)?;
                draw_decoder_cycle(target, panel, false)?;
            }
            if kind == crate::lionel_decoder::DecoderKind::Dmr {
                draw_dmr_text(target, &panel.decoder_text, settings, false)?;
            } else {
                draw_decoder_text(target, &panel.decoder_text, 145, if timed { 79 } else { 65 }, 32, 4)?;
            }
            let presets = !panel.decoder_presets().is_empty();
            if presets || matches!(kind, crate::lionel_decoder::DecoderKind::Dmr | crate::lionel_decoder::DecoderKind::Dpmr) || kind.is_freedv() {
                draw_decoder_frequency(target, settings.frequency, if timed { Point::new(145, 54) } else { Point::new(300, heading_y) }, text)?;
            }
            if presets || kind.is_freedv() {
                let label = if kind.is_freedv() { "MODE" } else { "SETTINGS" };
                Rectangle::new(Point::new(470, 2), Size::new(168, 82))
                    .into_styled(button)
                    .draw(target)?;
                Text::new(label, Point::new(490, 49), text).draw(target)?;
            }
            if panel.decoder_page_count > 1 || kind.next_js8().is_some() {
                Rectangle::new(Point::new(470, 88), Size::new(168, 82))
                    .into_styled(button)
                    .draw(target)?;
                let label = decoder_page_button(kind, panel.decoder_page);
                let style = if label == "MORE..." { MonoTextStyle::new(&FONT_10X20, NAVIGATION) } else { text };
                Text::new(label, Point::new(490, 135), style).draw(target)?;
            }
        }
        return Ok(());
    }
    let labels = match screen {
        Screen::More | Screen::MoreNext => panel.more_labels(),
        Screen::Demo => ["CW DECODE", "", "", "", "", ""],
        Screen::CwDemo => unreachable!(),
        Screen::Decoders => ["FT8", "DCF", "PINNEBERG", "RDS", "DMR", "MORE..."],
        Screen::DecodersMore => [
            "FT4",
            "WSPR",
            "FST4W-120",
            if panel.drm_available { "DRM A" } else { "" },
            if panel.drm_available { "DRM B" } else { "" },
            if panel.drm_available { "DRM E" } else { "" },
        ],
        Screen::DecodersExtra => crate::lionel_ui::EXTRA_DECODER_LABELS,
        Screen::Drm | Screen::DrmServices | Screen::DrmJournaline | Screen::DrmStations | Screen::DrmScan => unreachable!(),
        Screen::Decoder => unreachable!(),
        Screen::RdsDetails | Screen::Spectrum | Screen::AudioSpectrum => unreachable!(),
        Screen::DecoderPresets => unreachable!(),
        Screen::UsbDrive => unreachable!(),
        Screen::Mt63Settings => mt63_labels(settings),
        Screen::Mode => ["LSB", "USB", "CW", settings.am_detector.mode_label(), "NFM", "WFM"],
        Screen::Filter => match settings.mode {
            Mode::Lsb | Mode::Usb => ["1800 Hz", "2400 Hz", "3000 Hz", "", "", ""],
            Mode::Cw => ["250 Hz", "500 Hz", "800 Hz", "", "", ""],
            Mode::Am => ["2500 Hz", "3500 Hz", "4500 Hz", "", "", ""],
            Mode::Nfm => ["2200 Hz", "2700 Hz", "3000 Hz", "", "", ""],
            Mode::Wfm => ["8 kHz", "12 kHz", "15 kHz", "", "", ""],
        },
        Screen::Step => CW_STEP_LABELS,
        Screen::Audio => unreachable!(),
        Screen::Settings => [
            "FILTER",
            "BRIGHTNESS",
            "TIME",
            "ROTATION",
            "COLOR",
            "MORE...",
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
        Screen::Time => TIME_LABELS,
        Screen::CwPitch => CW_PITCH_LABELS,
        Screen::Squelch => unreachable!(),
        Screen::Frequency => unreachable!(),
        Screen::Home => unreachable!(),
        Screen::Splash => unreachable!(),
        Screen::StationDecoder | Screen::DecoderStations | Screen::DecoderHistory => unreachable!(),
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
        else {
            let color = if label == "MORE..." { NAVIGATION } else { Rgb565::WHITE };
            draw_menu_label(target, label, Rectangle::new(Point::new(x+1,y+1),Size::new(169,84)), color)?;
        }
    }
    if screen == Screen::More && !cfg!(feature = "basic-receiver") {
        draw_more_demo_buttons(target, panel, button)?;
    }
    if screen == Screen::Time {
        let mut label: String<16> = String::new();
        if let Some(t) = panel.clock.filter(|t| t.valid) {
            let _ = write!(label, "{:02}:{:02}:{:02}", t.hour, t.minute, t.second);
        } else {
            let _ = label.push_str("--:--:--");
        }
        draw_menu_label(target, &label, Rectangle::new(Point::new(471, 87), Size::new(169, 84)), Rgb565::WHITE)?;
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
    let clip = target.bounding_box();
    draw_clipped(target, panel, settings, &clip)
}

pub(crate) fn draw_clipped<D: DrawTarget<Color = Rgb565>>(
    target: &mut D,
    panel: &Panel,
    settings: &Settings,
    clip: &Rectangle,
) -> Result<(), D::Error> {
    if panel.screen == Screen::Splash {
        return draw_splash(target, clip);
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
            Screen::AudioSpectrum | Screen::Spectrum => self.orientation & 2,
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
        if self.is_visual_cw() { return Some(crate::lionel_cw_ui::back(false)); }
        if screen == Screen::More && matches!(key, MORE_DEMO_KEY | 6) {
            return more_demo_buttons(self.drm_available)
                .find_map(|(button, bounds)| (button == key).then_some(bounds));
        }
        if screen == Screen::Decoders {
            if key == CW_VISUAL_KEY { return Some(more_usb_drive_bounds()); }
            if key == 0 { return Some(MORE_LANDSCAPE_BACK); }
        }
        if screen == Screen::DecodersMore {
            if key == DECODERS_EXTRA_KEY { return Some(more_usb_drive_bounds()); }
            if key == 0 { return Some(MORE_LANDSCAPE_BACK); }
        }
        if screen == Screen::DecodersExtra {
            if key == DSC_KEY { return Some(more_usb_drive_bounds()); }
            if key == 0 { return Some(MORE_LANDSCAPE_BACK); }
        }
        if screen.is_spectrum() {
            return crate::lionel_analyzer_ui::spectrum_bounds(key);
        }
        if screen == Screen::DecoderHistory {
            return history_controls(false).into_iter()
                .find_map(|(control, bounds)| (control == key).then_some(bounds));
        }
        if screen == Screen::DecoderPresets {
            return decoder_preset_bounds(false, key);
        }
        if screen == Screen::More && USB_DRIVE_SUPPORTED {
            if key == MORE_USB_DRIVE { return Some(more_usb_drive_bounds()); }
            if key == 0 { return Some(MORE_LANDSCAPE_BACK); }
        }
        if matches!(screen, Screen::DrmStations | Screen::DrmScan) && key != 0 {
            return crate::lionel_drm_schedule::bounds(false, key);
        }
        if screen == Screen::Drm && key == crate::lionel_drm::FAVORITE_KEY {
            return Some(crate::lionel_drm::favorite_button_bounds(false));
        }
        if self.has_playback_controls()
            && let Some(bounds) = crate::lionel_drm::playback_control_bounds(false, key)
        {
            return Some(bounds);
        }
        if screen == Screen::RdsDetails && key != 0 {
            use crate::lionel_analyzer_ui::{af_bounds, rds_more_bounds};
            return match key {
                6 => Some(rds_more_bounds(false)),
                _ => af_bounds(false, key),
            };
        }
        if screen == Screen::Time {
            match key {
                0 => return Some(time_back_bounds(false)),
                TIME_AUTO_KEY => return Some(time_autoset_bounds(false)),
                _ => {}
            }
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
    fn wfm_home_flags_belong_to_one_reception() {
        use crate::lionel_rds::{Data, Quality};
        let settings = Settings { mode: Mode::Wfm, frequency: 97_300_000, clock_autoset: false, ..Settings::default() };
        let f = settings.frequency;
        let mut panel = Panel::default();
        let mut data = Data::default();
        let quality = Quality { stereo: true, programme_present: true, ..Quality::default() };
        for (i, chars) in b"  KRANJ ".chunks_exact(2).enumerate() {
            data.group([0x9422, 0x0410 | i as u16, 0, u16::from_be_bytes([chars[0], chars[1]])]);
        }
        panel.receive_rds(f, data, quality);
        let home = panel.home_rds(f);
        assert!(home.present && home.tp && home.ta && !home.time);
        assert_eq!(home.station, Some(*b"  KRANJ "));
        data.group([0x9422, 0x4400, 0, 0]); // Unusable broadcast date.
        panel.receive_rds(f, data, quality);
        assert!(!panel.home_rds(f).time);
        data.group([0x9422, 0x4401, 0xdf82, 0x92c0]);
        data.group([0x9422, 0x0400, 0, 0]);
        panel.receive_rds(f, data, quality);
        let home = panel.home_rds(f);
        assert!(home.tp && !home.ta && home.time);
        assert!(panel.home_rds(f + 100_000) == HomeRds::default());
        panel.down(445, 139);
        panel.up(445, 139, settings);
        assert!(panel.screen == Screen::Audio && panel.screen.keeps_home_rds());
        assert!(panel.home_rds(f).time);
        panel.screen = Screen::Home;
        panel.rds_quality = None;
        let faded = panel.home_rds(f);
        assert!(faded.time && !faded.present && !faded.stereo);
        panel.down(600, 130);
        panel.up(600, 130, settings);
        assert_eq!(panel.screen, Screen::More);
        assert!(!panel.screen.keeps_home_rds());
        assert!(panel.home_rds(f) == HomeRds::default());
        panel.screen = Screen::Home;
        panel.receive_rds(f, data, quality);
        panel.down(580, 66);
        assert!(panel.up(580, 66, settings).is_some());
        assert!(panel.home_rds(f) == HomeRds::default());
    }

    #[test]
    fn lf_capacitor_readout_matches_nominal_bank_endpoints() {
        assert_eq!(lf_capacitor_label(0), "Code 0 ~3.0 pF");
        assert_eq!(lf_capacitor_label(2048), "Code 2048 ~123.5 pF");
        assert_eq!(lf_capacitor_label(4095), "Code 4095 ~244.0 pF");
    }

    #[test]
    #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
    fn landscape_usb_drive_and_back_use_the_full_menu_rows() {
        let mut panel = Panel { screen: Screen::More, ..Panel::default() };
        for (y, key, top) in [(1, MORE_USB_DRIVE, 1), (84, MORE_USB_DRIVE, 1), (87, 0, 87), (170, 0, 87)] {
            panel.down(64, y);
            assert_eq!(panel.pressed_key(), Some(key));
            assert_eq!(panel.pressed_bounds(), Some(Rectangle::new(Point::new(1, top), Size::new(126, 84))));
            panel.cancel();
        }
        for y in 85..87 {
            assert_eq!(panel.key(64, y), None);
        }
    }

    #[test]
    fn decoder_frequencies_keep_significant_digits_without_padding() {
        assert_eq!(super::decoder_frequency_label(3_573_000), "3.573 MHz");
        assert_eq!(super::decoder_frequency_label(77_500), "0.0775 MHz");
        assert_eq!(super::decoder_frequency_label(14_200_001), "14.200001 MHz");
        assert_eq!(super::decoder_frequency_label(130_000_000), "130.000 MHz");
    }

    #[test]
    #[cfg(not(feature = "basic-receiver"))]
    fn audio_scope_volume_cursor_and_independent_saved_views() {
        use crate::{lionel_persistence as nv, persistence::commit_page};
        let mut settings = Settings::default();
        let mut panel = Panel { screen: Screen::More, orientation: 3, ..Default::default() };
        let tap = |panel: &mut Panel, settings: &mut Settings, x, y| {
            panel.down(x, y);
            *settings = panel.up(x, y, *settings).unwrap_or(*settings);
        };
        tap(&mut panel, &mut settings, 350, 130);
        assert_eq!(panel.screen, Screen::AudioSpectrum);
        assert_eq!(panel.display_orientation(), 2);
        let mode = settings.mode;
        let frequency = settings.frequency;
        tap(&mut panel, &mut settings, 383, 70);
        assert_eq!(panel.spectrum_cursor, Some(240));
        tap(&mut panel, &mut settings, 95, 80);
        assert_eq!(settings.volume, 60);
        tap(&mut panel, &mut settings, 35, 80);
        assert_eq!(settings.volume, 55);
        tap(&mut panel, &mut settings, 60, 25);
        let record = nv::record(settings, 1);
        settings = nv::decode(&record, &commit_page(&record)).unwrap().0;
        assert!(settings.audio_waterfall && !settings.rf_waterfall);
        for (x, expected) in [(200, false), (350, true)] {
            tap(&mut panel, &mut settings, 60, 135);
            tap(&mut panel, &mut settings, x, 130);
            assert_eq!(panel.spectrum_waterfall, expected);
        }
        assert_eq!((settings.mode, settings.frequency, settings.muted), (mode, frequency, false));
    }

    #[test]
    fn spectrum_controls_cover_every_zoom_and_keep_landscape() {
        let settings = Settings::default();
        let mut panel = Panel { screen: Screen::More, orientation: 3, ..Panel::default() };
        let tap = |panel: &mut Panel, x, y| {
            panel.down(x, y);
            assert_eq!(panel.up(x, y, settings).unwrap_or(settings), Settings { rf_waterfall: panel.spectrum_waterfall, ..settings });
        };
        tap(&mut panel, 200, 130);
        assert_eq!(panel.active_decoder(), Some(crate::lionel_decoder::DecoderKind::Spectrum));
        assert_eq!(panel.display_orientation(), 2);
        let epoch = panel.spectrum_epoch;
        for (x, y) in [(64, 80), (34, 54), (34, 111), (95, 54), (95, 111)] {
            assert_eq!(panel.key(x, y), None);
            tap(&mut panel, x, y);
        }
        assert_eq!(panel.spectrum_epoch, epoch);
        for _ in 0..17 { tap(&mut panel, 35, 80); }
        assert_eq!(panel.spectrum_zoom, 0);
        assert_ne!(panel.spectrum_epoch, epoch);
        for _ in 0..17 { tap(&mut panel, 95, 80); }
        assert_eq!(panel.spectrum_zoom, 16);
        let mut frame = crate::lionel_display::Frame::new();
        frame.set_orientation(2);
        draw(&mut frame, &panel, &settings).unwrap();
        let pixels = frame.pixels().to_vec();
        let offset = |x: usize, y: usize| (x * 172 + 171 - y) * 2;
        let margin = offset(2, 2);
        for (x, y) in [(64, 80), (34, 54), (34, 111)] {
            let i = offset(x, y);
            assert_eq!(pixels[i..i + 2], pixels[margin..margin + 2]);
        }
        tap(&mut panel, 65, 35);
        assert!(panel.spectrum_waterfall);
        draw(&mut frame, &panel, &settings).unwrap();
        for x in 143..460 {
            let start = offset(x, 24);
            let end = offset(x, 0) + 2;
            assert_eq!(&frame.pixels()[start..end], &pixels[start..end]);
        }
        tap(&mut panel, 65, 35);
        assert!(!panel.spectrum_waterfall);
        tap(&mut panel, 60, 135);
        assert_eq!(panel.screen, Screen::More);
        assert_eq!(panel.display_orientation(), 3);
    }

    #[test]
    fn spectrum_drag_reads_bins_without_retuning_or_activating_buttons() {
        use crate::{
            lionel_spectrum::Window,
            lionel_touch::{Contact, Point as TouchPoint, Tracker},
        };
        let settings = Settings { frequency: 14_074_000, ..Settings::default() };
        let window = Window::new(settings.frequency, 0);
        for orientation in [0, 2] {
            let mut panel = Panel { screen: Screen::Spectrum, orientation, ..Panel::default() };
            let mut tracker = Tracker::default();
            let position = |x, y| {
                let (x, y) = if orientation == 2 { (639 - x, 171 - y) } else { (x, y) };
                TouchPoint { x, y }
            };
            let updates = [
                (Contact::Pressed(position(143, 50)), 0, 14_073_760),
                (Contact::Single(position(383, 60)), 240, 14_074_000),
                (Contact::Single(position(639, 75)), 479, 14_074_239),
                (Contact::Lifted(position(60, 135)), 479, 14_074_239),
            ];
            for (contact, column, frequency) in updates {
                assert!(tracker.update(&mut panel, contact, settings).is_none());
                assert_eq!(panel.spectrum_cursor, Some(column));
                assert_eq!(window.frequency_at(usize::from(column)), frequency);
            }
            assert_eq!(panel.screen, Screen::Spectrum);
            assert!(!panel.spectrum_waterfall);
            assert!(tracker.update(&mut panel, Contact::Pressed(position(60, 28)), settings).is_none());
            assert!(tracker.update(&mut panel, Contact::Released, settings).unwrap().rf_waterfall);
            assert!(panel.spectrum_waterfall);
            assert_eq!(panel.spectrum_cursor, Some(479));
            assert!(tracker.update(&mut panel, Contact::Pressed(position(95, 80)), settings).is_none());
            assert!(tracker.update(&mut panel, Contact::Released, settings).is_none());
            let view = panel.spectrum_window(settings.frequency);
            assert_eq!(panel.spectrum_marker(view), Some((240, 14_074_239)));
        }
    }

    #[test]
    fn spectrum_zoom_keeps_the_exact_marker_and_respects_the_tuning_limits() {
        use crate::lionel::{MAX_FREQUENCY, MIN_FREQUENCY};
        use crate::lionel_spectrum::{COLUMNS, DEFAULT_ZOOM, SPANS};

        for (dial, x) in [(14_074_000, 472), (MIN_FREQUENCY, 143), (MAX_FREQUENCY, 622)] {
            let settings = Settings { frequency: dial, ..Settings::default() };
            let mut panel = Panel { screen: Screen::Spectrum, spectrum_zoom: DEFAULT_ZOOM, ..Panel::default() };
            let tap = |panel: &mut Panel, x, y| {
                panel.down(x, y);
                let change = panel.up(x, y, settings);
                assert!(change.is_none_or(|next| next == Settings { rf_waterfall: true, ..settings }));
            };
            tap(&mut panel, 35, 82);
            let start = panel.spectrum_window(dial);
            assert_eq!(start, crate::lionel_spectrum::Window::new(dial, DEFAULT_ZOOM - 1));
            tap(&mut panel, x, 60);
            let (_, hz) = panel.spectrum_marker(start).unwrap();
            for (key_x, step) in [(35, -1), (95, 1), (60, 0), (95, 1), (95, 1), (35, -1)] {
                let zoom = (i32::from(panel.spectrum_zoom) + step) as u8;
                let selection = panel.spectrum_epoch;
                tap(&mut panel, key_x, if step == 0 { 28 } else { 82 });
                assert_eq!(panel.spectrum_zoom, zoom);
                assert_eq!(panel.spectrum_epoch != selection, step != 0);
                let view = panel.spectrum_window(dial);
                assert_eq!(view.span, SPANS[usize::from(zoom)]);
                assert_eq!(view.low, hz.saturating_sub(view.span / 2).clamp(MIN_FREQUENCY, MAX_FREQUENCY - view.span));
                let (column, marker_hz) = panel.spectrum_marker(view).unwrap();
                assert_eq!(marker_hz, hz);
                assert!(usize::from(column) < COLUMNS);
                if dial > MIN_FREQUENCY && dial < MAX_FREQUENCY { assert_eq!(usize::from(column), COLUMNS / 2); }
            }
            // A new touch selects a frequency within the already recentered view.
            let view = panel.spectrum_window(dial);
            tap(&mut panel, 383, 80);
            let selected = view.frequency_at(COLUMNS / 2);
            tap(&mut panel, 35, 82);
            assert_eq!(panel.spectrum_marker(panel.spectrum_window(dial)).unwrap().1, selected);
        }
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
            (Mode::Am,5_995_000,5_000,&[0,1,6,7,8][..]),
            (Mode::Nfm,145_615_000,5_000,&[6,7,8][..]),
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
        for (text,expected) in [("14.200049",14_200_049),("0.070000",70_000),("525.000000",525_000_000)] {
            let mut panel=Panel::default(); panel.screen=Screen::Frequency;
            let mut result=None;
            for ch in text.bytes() { result=key_character(&mut panel,settings,ch).or(result); }
            assert_eq!(result.unwrap().frequency,expected); assert_eq!(panel.screen,Screen::Home);
        }
        let mut panel=Panel::default(); panel.screen=Screen::Frequency;
        for ch in b"525.000001" { assert!(key_character(&mut panel,settings,*ch).is_none()); }
        assert!(panel.entry_frequency().is_none());
        let before=panel.entry.clone();
        key_character(&mut panel,settings,b'7'); assert_eq!(panel.entry(),before);
        panel.down(20,100); assert!(panel.pressed_bounds().is_none());
        assert!(panel.up(20,100,settings).is_none()); assert_eq!(panel.screen,Screen::Frequency);
        key_character(&mut panel,settings,b'<');
        assert_eq!(key_character(&mut panel,settings,b'0').unwrap().frequency,525_000_000);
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
            (Screen::Decoder, Screen::Decoders),
        ] {
            for orientation in 0..4 {
                let mut panel = Panel { screen, orientation, ..Panel::default() };
                if screen == Screen::Decoder {
                    panel.decoder = Some(crate::lionel_decoder::DecoderKind::Dmr);
                }
                let mut tracker = Tracker::default();
                let native_point = |key| {
                    let portrait = orientation % 2 == 1;
                    let point = if screen == Screen::Decoder && portrait {
                        crate::lionel_drm::dmr_portrait_volume_bounds(key)
                            .map_or(Point::new(86, 26), |bounds| bounds.center())
                    } else {
                        playback_control_bounds(portrait, key).unwrap().center()
                    };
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
    fn decoded_drm_favorite_marks_the_schedule_and_tunes_in_both_layouts() {
        use crate::lionel_decoder::DecoderKind;
        use crate::lionel_display::Frame;
        use crate::lionel_drm::{Service, favorite_button_bounds, playback_control_bounds};
        use crate::lionel_drm_schedule::{Band, bounds};
        use crate::lionel_touch::{Contact, Point as TouchPoint, Tracker};

        for orientation in 0..4 {
            let portrait = orientation % 2 == 1;
            let station = Band::Shortwave.entries().next().unwrap();
            let settings = Settings { frequency: station.hz, mode: Mode::Am, ..Settings::default() };
            let mut panel = Panel { orientation, ..Panel::default() };
            panel.open_drm(false, Some(Screen::DrmStations));
            let mut tracker = Tracker::default();
            let mut click = |panel: &mut Panel, logical: Point, settings: Settings| {
                let (x, y) = (logical.x as u16, logical.y as u16);
                let (x, y) = match orientation {
                    1 => (639 - y, x),
                    2 => (639 - x, 171 - y),
                    3 => (y, 171 - x),
                    _ => (x, y),
                };
                let point = TouchPoint { x, y };
                tracker.update(panel, Contact::Pressed(point), settings);
                tracker.update(panel, Contact::Lifted(point), settings)
            };
            let button = favorite_button_bounds(portrait).center();
            assert!(click(&mut panel, button, settings).is_none());
            panel.drm.services.push(Service { label: "Decoded name".try_into().unwrap(), ..Service::default() }).unwrap();
            panel.drm.selected = Some(0);
            assert!(click(&mut panel, button, settings).is_none());
            assert!(panel.take_drm_favorites_changed());
            let added = panel.drm_favorite_entries;
            assert_eq!(added[0].hz, station.hz);
            assert_eq!(added[0].name(), "Decoded name");

            let back = playback_control_bounds(portrait, 0).unwrap().center();
            assert!(click(&mut panel, back, settings).is_none());
            assert_eq!(panel.screen, Screen::DrmStations);
            let mut frame = Frame::new();
            frame.set_orientation(orientation);
            panel.drm_favorite_entries = crate::lionel_drm::EMPTY_FAVORITES;
            draw(&mut frame, &panel, &settings).unwrap();
            let unmarked = frame.pixels().to_vec();
            panel.drm_favorite_entries = added;
            draw(&mut frame, &panel, &settings).unwrap();
            assert_ne!(&unmarked, frame.pixels());

            assert!(click(&mut panel, bounds(portrait, 8).unwrap().center(), settings).is_none());
            assert!(panel.drm_station_view().3);
            assert!(click(&mut panel, bounds(portrait, 1).unwrap().center(), settings).is_none());
            assert_eq!(panel.take_drm_station(), Some(station.hz));
            panel.drm_station_completed(true);
            assert_eq!(panel.active_decoder(), Some(DecoderKind::DrmHf));
            assert!(click(&mut panel, button, settings).is_none());
            assert!(panel.take_drm_favorites_changed());
            assert_eq!(panel.drm_favorite_entries, crate::lionel_drm::EMPTY_FAVORITES);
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
        for (mode,expected) in [(Mode::Wfm,&[50_000,100_000][..]),(Mode::Usb,&[1_000,10,100][..]),(Mode::Lsb,&[1_000,10,100][..]),(Mode::Am,&[5_000,10_000,1_000][..]),(Mode::Nfm,&[5_000,10_000,1_000][..])] {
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
    fn js8_speed_cycles_without_leaving_the_decoder() {
        use crate::lionel_decoder::DecoderKind::*;
        for (orientation, x, y) in [(0,550,130), (1,139,86), (2,89,41), (3,500,85)] {
            let mut panel = Panel { screen: Screen::Decoder, decoder: Some(Js8), orientation, ..Panel::default() };
            for kind in [Js8Fast, Js8Turbo, Js8Slow, Js8] {
                use crate::lionel_touch::{Contact, Point as TouchPoint, Tracker};
                let mut tracker = Tracker::default();
                tracker.update(&mut panel, Contact::Pressed(TouchPoint { x, y }), Settings::default());
                tracker.update(&mut panel, Contact::Released, Settings::default());
                assert_eq!(panel.decoder, Some(kind), "orientation {orientation}");
                assert_eq!(panel.screen, Screen::Decoder);
                assert!(!panel.decoder_presets().is_empty());
                assert_eq!(kind, crate::lionel_decoder::DecoderKind::from_code(kind as u32).unwrap());
            }
        }
    }

    #[test]
    fn timed_decoders_open_from_the_second_menu() {
        use crate::lionel_decoder::DecoderKind;
        let settings = Settings::default();
        for (kind, x, y) in [
            (DecoderKind::Ft4, 200, 40),
            (DecoderKind::Wspr, 350, 40),
            (DecoderKind::Fst4w, 550, 40),
        ] {
            let mut panel = Panel::default();
            panel.screen = Screen::Decoders;
            panel.down(550, 130);
            panel.up(550, 130, settings);
            assert_eq!(panel.screen, Screen::DecodersMore);
            panel.down(x, y);
            panel.up(x, y, settings);
            assert_eq!(panel.decoder, Some(kind));
            assert_eq!(panel.screen, if kind.uses_message_history() { Screen::DecoderHistory } else { Screen::Decoder });
            panel.down(20, 130);
            panel.up(20, 130, settings);
            assert_eq!(panel.decoder, None);
            assert_eq!(panel.screen, Screen::DecodersMore);
        }
    }

    #[test]
    #[cfg(not(feature = "basic-receiver"))]
    fn timed_history_follows_new_cycles_and_preserves_a_scrolled_view() {
        use crate::lionel_decoder::{DecoderKind, DecoderResult};
        use crate::lionel_ft8::Message;
        use crate::lionel_touch::{Contact, Point as TouchPoint, Tracker};

        for kind in [DecoderKind::Ft8, DecoderKind::Ft4, DecoderKind::Wspr] {
            for orientation in 0..4 {
                let portrait = orientation % 2 == 1;
                let rows = history_rows(portrait);
                let settings = Settings::default();
                let mut panel = Panel {
                    screen: Screen::DecoderHistory,
                    decoder: Some(kind),
                    orientation,
                    ..Default::default()
                };
                let mut tracker = Tracker::default();
                let mut tap = |panel: &mut Panel, key| {
                    let point = history_controls(portrait).into_iter()
                        .find(|(k, _)| *k == key).unwrap().1.center();
                    let (x, y) = (point.x as u16, point.y as u16);
                    let (x, y) = match orientation {
                        1 => (639 - y, x),
                        2 => (639 - x, 171 - y),
                        3 => (y, 171 - x),
                        _ => (x, y),
                    };
                    tracker.update(panel, Contact::Pressed(TouchPoint { x, y }), settings);
                    tracker.update(panel, Contact::Released, settings);
                };
                let add = |panel: &mut Panel, text| {
                    let result = DecoderResult::received_message(32, kind, 0, &Message {
                        text: String::try_from(text).unwrap(), audio_hz: 1500, start_ms: None, snr_db: None,
                    });
                    panel.add_received_messages(result.history_text().unwrap());
                };
                for _ in 1..rows {
                    add(&mut panel, "CQ K1ABC FN42");
                }
                add(&mut panel, "LAST FROM FIRST CYCLE");
                add(&mut panel, "FIRST FROM NEXT CYCLE");
                assert_eq!(panel.message_history.visible(rows).last().unwrap(), "00:00:00\tFIRST FROM NEXT CYCLE");
                tap(&mut panel, HISTORY_UP);
                assert_eq!(panel.message_history.visible(rows).last().unwrap(), "00:00:00\tLAST FROM FIRST CYCLE");
                add(&mut panel, "ANOTHER NEW MESSAGE");
                panel.decoder_text = String::try_from("NO MESSAGES").unwrap();
                assert_eq!(panel.message_history.visible(rows).last().unwrap(), "00:00:00\tLAST FROM FIRST CYCLE");
                tap(&mut panel, HISTORY_SETTINGS);
                assert_eq!(panel.screen, Screen::DecoderPresets);
                panel.down(60, 130);
                panel.up(60, 130, settings);
                assert_eq!(panel.screen, Screen::DecoderHistory);
                assert_eq!(panel.message_history.visible(rows).last().unwrap(), "00:00:00\tLAST FROM FIRST CYCLE");
                tap(&mut panel, HISTORY_DOWN);
                tap(&mut panel, HISTORY_DOWN);
                assert_eq!(panel.message_history.visible(rows).last().unwrap(), "00:00:00\tANOTHER NEW MESSAGE");
                add(&mut panel, "FOLLOW NEWEST AGAIN");
                assert_eq!(panel.message_history.visible(rows).last().unwrap(), "00:00:00\tFOLLOW NEWEST AGAIN");
                tap(&mut panel, 0);
                assert_eq!(panel.message_history.count, 0);
            }
        }
    }

    #[test]
    fn ft8_preset_back_and_depth_only_capture_their_visible_buttons() {
        let mut panel = Panel {
            screen: Screen::DecoderPresets,
            decoder: Some(crate::lionel_decoder::DecoderKind::Ft8),
            ..Default::default()
        };
        for portrait in [false, true] {
            let back = decoder_preset_bounds(portrait, 0).unwrap();
            let depth = decoder_preset_bounds(portrait, FT8_DEPTH).unwrap();
            let x = back.center().x as u16;
            for y in 0..if portrait { 640 } else { 172 } {
                let point = Point::new(i32::from(x), i32::from(y));
                let mapped = if portrait {
                    crate::lionel_portrait::logical(Screen::DecoderPresets, x, y)
                } else { Some((x, y)) };
                let hit = mapped.and_then(|(x, y)| panel.key(x, y));
                assert_eq!(hit == Some(0), back.contains(point));
                assert_eq!(hit == Some(FT8_DEPTH), depth.contains(point));
            }
        }
        for key in [FT8_DEPTH, 0] {
            let bounds = decoder_preset_bounds(false, key).unwrap();
            let p = bounds.center();
            panel.down(p.x as u16, p.y as u16);
            assert_eq!(panel.pressed_bounds(), Some(bounds));
            let changed = panel.up(p.x as u16, p.y as u16, Settings::default());
            assert_eq!(changed.is_some(), key == FT8_DEPTH);
            assert_eq!(panel.screen, if key == FT8_DEPTH { Screen::DecoderPresets } else { Screen::DecoderHistory });
        }
    }

    #[test]
    fn ft8_depth_toggles_from_either_layout_and_round_trips() {
        let mut panel = Panel {
            screen: Screen::DecoderPresets,
            decoder: Some(crate::lionel_decoder::DecoderKind::Ft8),
            ..Default::default()
        };
        let mut settings = Settings::default();
        use crate::lionel::Ft8Depth::{Deep, Extra, Normal};
        assert_eq!(settings.ft8_depth, Extra);
        for (portrait, expected) in [(false, Normal), (true, Deep), (false, Extra),
                                     (true, Normal), (false, Deep), (true, Extra)] {
            let point = decoder_preset_bounds(portrait, FT8_DEPTH).unwrap().center();
            let (x, y) = (point.x as u16, point.y as u16);
            let (x, y) = if portrait {
                crate::lionel_portrait::logical(panel.screen, x, y).unwrap()
            } else { (x, y) };
            panel.down(x, y);
            settings = panel.up(x, y, settings).expect("depth toggle");
            assert_eq!(settings.ft8_depth, expected);
            assert!(panel.take_preset().is_none());
            let record = crate::lionel_persistence::record(settings, 9);
            let commit = crate::persistence::commit_page(&record);
            assert_eq!(crate::lionel_persistence::decode(&record, &commit), Some((settings, 9)));
        }
    }

    #[test]
    #[cfg(not(feature = "basic-receiver"))]
    fn timed_history_evicts_complete_oldest_messages() {
        let mut history = MessageHistory::default();
        let mut row = String::<43>::new();
        for i in 0..30 {
            row.clear();
            write!(row, "DECODED MESSAGE {:02}                         ", i).unwrap();
            assert_eq!(row.len(), 43);
            history.append(&row);
        }
        assert_eq!(history.count, MESSAGE_HISTORY_BYTES / 44);
        assert!(history.visible(6).last().unwrap().starts_with("DECODED MESSAGE 29"));
        assert!(history.visible(6).next().unwrap().starts_with("DECODED MESSAGE 24"));
    }

    #[test]
    #[cfg(not(feature = "basic-receiver"))]
    fn timed_history_keeps_snr_with_a_maximum_length_message() {
        use crate::{lionel_decoder::{DecoderKind, DecoderResult}, lionel_ft8::Message};
        let kind = DecoderKind::Ft8;
        let mut panel = Panel::default();
        panel.decoder = Some(kind);
        let message = Message {
            text: String::try_from("0123456789012345678901234567890123456789012").unwrap(),
            audio_hz: 1500,
            start_ms: None,
            snr_db: Some(-17),
        };
        let result = DecoderResult::received_message(32, kind, 5759, &message);
        panel.add_received_messages(result.history_text().unwrap());
        let line = panel.message_history.visible(1).next().unwrap();
        assert_eq!(line, "23:59:45\t0123456789012345678901234567890123456789012\t-17 dB");
    }

    #[test]
    fn ft8_history_uses_distinct_colors_and_keeps_signal_reports_in_message_text() {
        for theme in 0..5 {
            let cq = history_color("CQ DX S51ABC JN76", theme);
            let final_ack = history_color("S51ABC F4ABC RR73", theme);
            let reply = history_color("S51ABC F4ABC R-17", theme);
            assert!(cq != final_ack && cq != reply && final_ack != reply);
            assert_eq!(history_color("CQ7XYZ F4ABC -12", theme), reply);
        }
        let message = "A123456789012345678901234567890123456789012";
        let (first, second) = wrap_history_message(message, 23);
        assert!(first.len() <= 23 && second.len() <= 23);
        assert_eq!(first.len() + second.len(), message.len());
    }

    #[test]
    fn rotation_setting_selects_and_returns() {
        let mut panel = Panel::default();
        let settings = Settings::default();
        panel.down(600, 130);
        panel.up(600, 130, settings);
        assert_eq!(panel.screen, Screen::More);
        panel.down(200, 40);
        panel.up(200, 40, settings);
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
    fn time_editor_maps_landscape_columns_and_portrait_rows() {
        use crate::lionel_rtc::Action;
        let settings = Settings::default();
        let mut panel = Panel::default();
        panel.screen = Screen::Settings;
        panel.down(550, 40);
        panel.up(550, 40, settings);
        assert_eq!(panel.screen, Screen::Time);
        for (x, y, expected) in [
            (200, 40, Action::HourUp),
            (200, 130, Action::HourDown),
            (350, 40, Action::MinuteUp),
            (350, 130, Action::MinuteDown),
            (550, 40, Action::RoundMinute),
        ] {
            panel.down(x, y);
            assert_eq!(panel.up(x, y, settings), None);
            assert_eq!(panel.take_time_action(), Some(expected));
            assert_eq!(panel.take_time_action(), None);
        }
        panel.down(550, 130);
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(panel.up(550, 130, settings), None);
        assert_eq!(panel.take_time_action(), None);

        for (slot, expected) in [Action::HourDown, Action::HourUp, Action::MinuteDown,
            Action::MinuteUp, Action::RoundMinute].into_iter().enumerate()
        {
            let (x, y) = crate::lionel_portrait::logical(Screen::Time, 86, 96 + 80 * slot as u16).unwrap();
            panel.down(x, y);
            assert_eq!(panel.up(x, y, settings), None);
            assert_eq!(panel.take_time_action(), Some(expected));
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
