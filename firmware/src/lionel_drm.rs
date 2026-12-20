//! Bounded information exchanged between the DRM worker and the display.
use embedded_graphics::{
    geometry::{Point, Size},
    primitives::Rectangle,
};
use heapless::String;

/// DRM30 wide occupancies (18/20 kHz) extend farther above the nominal
/// reference carrier than below it. Centre the RF passband on their energy.
pub const WIDE_HF_OFFSET_HZ: u32 = 5_000;

pub fn wide_hf_settings(
    settings: crate::lionel::Settings,
) -> Result<crate::lionel::Settings, crate::Error> {
    let frequency = settings.frequency.checked_add(WIDE_HF_OFFSET_HZ)
        .filter(|&hz| hz <= crate::lionel::MAX_FREQUENCY)
        .ok_or(crate::Error::Frequency)?;
    Ok(crate::lionel::Settings { frequency, mode: crate::lionel::Mode::Nfm, ..settings })
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Lock {
    #[default]
    Searching,
    Tracking,
    Locked,
    Fault,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum Channel {
    #[default]
    Mix,
    Left,
    Right,
}

impl Channel {
    pub fn next(self) -> Self {
        match self {
            Self::Mix => Self::Left,
            Self::Left => Self::Right,
            Self::Right => Self::Mix,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Mix => "Stereo: Mix",
            Self::Left => "Stereo: Left",
            Self::Right => "Stereo: Right",
        }
    }
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Service {
    pub label: String<24>,
    pub codec: &'static str,
    pub rate_hz: u32,
    pub channels: u8,
    pub id: u8,
    pub service_id: Option<u32>,
    pub language: Option<&'static str>,
    pub programme_type: Option<&'static str>,
    pub applications: heapless::Vec<DataApplication, 4>,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Favorite {
    pub hz: u32,
    pub vhf: bool,
    pub wide: bool,
    pub label: [u8; 16],
}

pub type Favorites = [Favorite; 8];
pub const EMPTY_FAVORITES: Favorites = [Favorite { hz: 0, vhf: false, wide: false, label: [0; 16] }; 8];

impl Favorite {
    pub fn new(hz: u32, vhf: bool, label: &str) -> Self {
        let mut favorite = Self { hz, vhf, ..Self::default() };
        for (byte, c) in favorite.label.iter_mut().zip(label.chars()) {
            *byte = if c.is_ascii_graphic() || c == ' ' { c as u8 } else { b'?' };
        }
        favorite
    }

    pub fn name(&self) -> &str {
        core::str::from_utf8(&self.label).unwrap_or("").trim_end_matches('\0').trim_end()
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct DataApplication {
    pub id: Option<u16>,
    pub stream: u8,
    pub domain: u8,
    pub packet_mode: bool,
}

impl DataApplication {
    pub const fn label(self) -> &'static str {
        // ETSI TS 101 968 and TS 101 756 define separate ID domains.
        match (self.domain, self.id) {
            (0, Some(0x0000)) => "DRM-TMC",
            (1, Some(0x002)) => "SlideShow",
            (1, Some(0x003)) => "Broadcast website",
            (1, Some(0x004)) => "TPEG",
            (1, Some(0x007)) => "SPI",
            (1, Some(0x009)) => "DMB",
            (1, Some(0x00d)) => "Filecasting",
            (1, Some(0x00e)) => "FIS",
            (1, Some(0x44a)) => "Journaline",
            _ if self.packet_mode => "Data packets",
            _ => "Data stream",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum ScanStage {
    #[default]
    Decoding,
    Complete,
    Partial,
    CaptureInterrupted,
    NoNewInfo,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct DigitalStream {
    pub fac: u32,
    pub sdc: u32,
    pub msc: u32,
    pub modulation: &'static str,
    pub streams: u8,
    pub bitrate: u32,
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Status {
    pub lock: Lock,
    pub mode: char,
    pub bandwidth_hz: u32,
    pub carriers: Option<u16>,
    /// Received DRM reference frequency minus the dial frequency, in Hz.
    pub offset_hz: Option<i32>,
    pub snr_db: Option<i16>,
    pub mer_db: Option<i16>,
    pub digital: DigitalStream,
    pub selected: Option<u8>,
    pub services: heapless::Vec<Service, 4>,
    pub journaline: bool,
    pub journaline_text: String<96>,
    pub journaline_title: String<24>,
    pub journaline_links: heapless::Vec<(u16, String<24>), 4>,
    pub journaline_next: Option<u16>,
    pub journaline_view: (u16, u16),
    pub audio: bool,
    pub audio_backend: bool,
}

impl Status {
    pub fn audio_services(&self) -> impl Iterator<Item = &Service> {
        self.services.iter().filter(|service| service.channels > 0)
    }

    pub fn stereo(&self) -> bool {
        self.audio_backend && self.services
            .iter()
            .any(|s| Some(s.id) == self.selected && s.channels > 1)
    }
}

#[cfg(feature = "drm-hf")]
pub mod receiver {
    use super::{DigitalStream, Lock, Service, Status};
    #[cfg(feature = "drm-journaline")]
    use alloc::collections::BTreeMap;
    use alloc::vec::Vec;
    #[cfg(feature = "drm-sd")]
    use crate::lionel_drm_archive::{Archive, Asset, Source, Stamp};
    pub use decdrm_embedded_core::rx::SampleRate as HfSampleRate;
    #[cfg(feature = "drm-journaline")]
    use decdrm_embedded_core::{
        drm_data::{
            datagroup::{DataGroup, group_type},
            nml::{NmlBody, NmlObject},
            packet::PacketDemux,
        },
        mux::sdc::ApplicationInfo,
    };
    use decdrm_embedded_core::{
        fac::{Fac, MscMode},
        mux::{LogicalFrame, sdc::StreamLengths},
    };
    use decdrm_embedded_core::{
        mux::{AudioCodec, AudioDeframer, AudioMode, AudioParams, Ensemble, demultiplex},
        rx::{InputFormat, MscConfig, Receiver, ReceiverConfig, ReceiverEvent, RxState},
    };

    #[derive(Default)]
    struct Program {
        key: Option<(u8, AudioParams, usize, usize)>,
        deframer: Option<AudioDeframer>,
        first_half: Option<LogicalFrame>,
    }

    // Keep averaged signalling separate from live MSC, the SD archive and
    // UTC autoset. Only direct reception may configure the audio decoder.
    struct WeakReception {
        sync: decdrm_embedded_core::rx::weak_a::WeakA,
        info: Services,
        age: usize,
    }

    pub struct Decoder {
        rx: Receiver,
        config: Option<MscConfig>,
        pub services: Services,
        metadata_only: bool,
        allow_refinement: bool,
        wide_hf: bool,
        searching: usize,
        weak: Option<alloc::boxed::Box<WeakReception>>,
    }

    impl Default for Decoder {
        fn default() -> Self {
            Self::at_rate(HfSampleRate::default())
        }
    }

    /// Budget a one-based MSC refinement against the combined HF capture queues.
    pub fn hf_refinement_allowed(queued: u32, pass: usize, sign_errors_per_mille: u32) -> bool {
        // At 24 kHz, each 400 ms frame spans 150 blocks of 64 samples.
        const FRAME: u32 = 150;
        // A high fraction of 64-QAM sign mismatches suggests a deep fade.
        // Limit such frames to one refinement only under pressure. Tighten
        // the threshold once the backlog reaches two seconds. These are
        // scheduling heuristics, never grounds for discarding a frame.
        let fade = (queued >= 2 * FRAME && sign_errors_per_mille >= 70)
            || (queued >= 5 * FRAME && sign_errors_per_mille > 45);
        if pass > 1 && fade {
            return false;
        }
        // Protect the first four passes. Shed passes five through eight
        // progressively, keeping >2 s free in the 2,176-block queues.
        let margin = if pass <= 4 { 1 } else { pass.min(8) as u32 };
        queued < 9 * FRAME - (FRAME / 2) * margin
    }

    impl Decoder {
        fn at_rate(sample_rate: HfSampleRate) -> Self {
            Self::configured(ReceiverConfig { sample_rate, ..ReceiverConfig::default() })
        }

        fn configured(config: ReceiverConfig) -> Self {
            Self {
                rx: Receiver::new(ReceiverConfig {
                    input: InputFormat::Iq { swap: false },
                    channels: 2,
                    complete_msc_only: true,
                    quantized_msc: true,
                    msc_iterations: 0,
                    ..config
                }),
                config: None,
                services: Services::default(),
                metadata_only: false,
                allow_refinement: true,
                wide_hf: false,
                searching: 0,
                weak: None,
            }
        }
    }

    /// The service layer shared by DRM30 and DRM+.
    #[derive(Default)]
    pub struct Services {
        ensemble: Ensemble,
        pending_clock: Option<decdrm_embedded_core::mux::sdc::TimeAndDate>,
        digital: DigitalStream,
        digital_only: bool,
        requested_service: Option<u8>,
        program: Program,
        pub frames: u32,
        pub access_units: u32,
        pub page: u16,
        pub offset: u16,
        #[cfg(feature = "drm-journaline")]
        journaline: Option<(ApplicationInfo, PacketDemux)>,
        #[cfg(feature = "drm-journaline")]
        pages: BTreeMap<u16, (Vec<u8>, NmlObject)>,
        #[cfg(feature = "drm-sd")]
        archive: Option<alloc::boxed::Box<Archive>>,
    }

    impl Services {
        pub fn for_firmware() -> Self {
            Self { digital_only: !cfg!(feature = "drm-hf-audio"), ..Self::default() }
        }

        pub fn stage(&self) -> (bool, bool, bool) {
            (self.digital.fac != 0, self.digital.sdc != 0, self.digital.msc != 0)
        }

        #[cfg(feature = "drm-sd")]
        pub fn archive_ready(&mut self, ready: bool, capture_has_headroom: bool, allocate: fn(usize) -> Option<Vec<u8>>) {
            if ready && self.archive.is_none() {
                self.archive = Some(alloc::boxed::Box::new(Archive::new(allocate)));
            }
            if let Some(archive) = &mut self.archive {
                archive.set_ready(ready);
                archive.capture_has_headroom = capture_has_headroom;
            }
        }

        #[cfg(feature = "drm-sd")]
        pub fn take_archive(&mut self) -> Option<Asset> {
            self.archive.as_mut()?.take()
        }

        #[cfg(feature = "drm-sd")]
        pub fn broadcast_stamp(&self) -> Option<Stamp> {
            self.ensemble.time().and_then(Stamp::from_sdc)
        }

        fn update_fac(&mut self, fac: &Fac) {
            self.digital.fac = self.digital.fac.saturating_add(1);
            self.digital.modulation = match fac.channel.msc_mode {
                MscMode::Qam16Sm => "16-QAM",
                MscMode::Qam64Sm => "64-QAM",
                MscMode::Qam64HmMix => "64-HMmix",
                MscMode::Qam64HmSym => "64-HMsym",
            };
            self.ensemble.update_fac(fac);
        }

        pub fn update_mode_e_fac(&mut self, fac: crate::lionel_drm_mode_e::ModeEFac) {
            if let Some((audio, data)) =
                decdrm_embedded_core::fac::decode_num_services(u32::from(fac.service_count_code))
            {
                self.digital.fac = self.digital.fac.saturating_add(1);
                self.digital.modulation = if fac.msc_bits_per_cell == 4 { "16-QAM" } else { "4-QAM" };
                self.ensemble
                    .update_mode_e_fac(&fac.services, audio + data, fac.reconfiguration);
            }
        }

        pub fn update_sdc(&mut self, data: &[u8]) {
            self.digital.sdc = self.digital.sdc.saturating_add(1);
            if self.ensemble.update_sdc(data).time {
                self.pending_clock = self.ensemble.time().copied();
            }
        }

        pub fn take_clock(&mut self) -> Option<decdrm_embedded_core::mux::sdc::TimeAndDate> {
            self.pending_clock.take()
        }

        pub fn reset(&mut self) {
            self.ensemble.reset();
            self.pending_clock = None;
            self.digital = DigitalStream::default();
            self.program = Program::default();
            #[cfg(feature = "drm-journaline")]
            {
                self.journaline = None;
                self.pages.clear();
            }
            #[cfg(feature = "drm-sd")]
            if let Some(archive) = &mut self.archive {
                archive.reset();
            }
        }

        pub fn select(&mut self, short_id: Option<u8>) {
            self.requested_service = short_id;
        }

        fn selected(&self) -> Option<u8> {
            self.requested_service
                .filter(|id| self.ensemble.service(*id).is_some())
                .or_else(|| {
                    self.ensemble
                        .services()
                        .find(|s| s.audio.is_some())
                        .or_else(|| self.ensemble.services().next())
                        .map(|s| s.short_id)
                })
        }

        fn push_msc(
            &mut self,
            frame: &decdrm_embedded_core::rx::MscFrame,
            second_half: Option<bool>,
            audio: &mut impl FnMut(u8, &AudioParams, &[u8], Option<u8>),
        ) {
            self.frames = self.frames.saturating_add(1);
            self.digital.msc = self.digital.msc.saturating_add(1);
            let Some(multiplex) = self.ensemble.multiplex() else {
                return;
            };
            #[cfg(feature = "drm-sd")]
            let archiving = self.archive.as_ref().is_some_and(|a| a.ready && a.capture_has_headroom);
            #[cfg(not(feature = "drm-sd"))]
            let archiving = false;
            let journaline = cfg!(feature = "drm-journaline") && self.ensemble.services().any(|s| {
                s.applications.iter().any(|a| a.packet_mode && a.user_app_id() == Some(0x44a))
            });
            if self.digital_only && !archiving && !journaline {
                return;
            }
            let mut logical = demultiplex(frame, multiplex);
            #[cfg(any(feature = "drm-journaline", feature = "drm-sd"))]
            self.feed_data(&logical);
            if self.digital_only {
                return;
            }
            let Some(id) = self.selected() else { return };
            let Some(params) = self.ensemble.service(id).and_then(|s| s.audio.as_ref()) else {
                return;
            };
            let stream_id = usize::from(params.stream_id);
            let lengths = self.ensemble.stream_lengths();
            let Some(length) = lengths.get(stream_id).copied() else {
                return;
            };
            if !self.program.key.as_ref().is_some_and(|(short, old, a, b)| {
                *short == id && old == params && *a == length.part_a && *b == length.part_b
            }) {
                self.program = Program {
                    key: Some((id, params.clone(), length.part_a, length.part_b)),
                    deframer: if second_half.is_some() {
                        let text = 4 * usize::from(params.text_flag);
                        length.part_b.checked_sub(text).and_then(|b| {
                            AudioDeframer::new_mode_e(params, StreamLengths {
                                part_a: 2 * length.part_a,
                                part_b: 2 * b,
                            }).ok()
                        })
                    } else {
                        AudioDeframer::new(params, length).ok()
                    },
                    first_half: None,
                };
            }
            let Some(frame) = logical.get_mut(stream_id).and_then(Option::take) else {
                self.program.first_half = None;
                return;
            };
            let Some(deframer) = self.program.deframer.as_mut() else { return };
            let decoded = if let Some(second_half) = second_half {
                if !second_half {
                    self.program.first_half = Some(frame);
                    return;
                }
                let Some(first) = self.program.first_half.take() else { return };
                let text = 4 * usize::from(params.text_flag);
                let mut superframe = Vec::with_capacity(first.data.len() + frame.data.len());
                superframe.extend_from_slice(first.part_a());
                superframe.extend_from_slice(frame.part_a());
                for part in [first.part_b(), frame.part_b()] {
                    let Some(end) = part.len().checked_sub(text) else { return };
                    superframe.extend_from_slice(&part[..end]);
                }
                deframer.push(&superframe)
            } else {
                deframer.push_frame(&frame)
            };
            for unit in decoded.frames {
                if unit.crc_ok != Some(false) && !unit.data.is_empty() {
                    self.access_units = self.access_units.saturating_add(1);
                    audio(id, params, &unit.data, unit.crc_byte);
                }
            }
        }

        pub fn push_mode_e(
            &mut self,
            block: &crate::lionel_drm_mode_e::ModeEMsc,
            mut audio: impl FnMut(u8, &AudioParams, &[u8], Option<u8>),
        ) {
            self.push_msc(&block.frame, Some(block.second_half), &mut audio);
        }

        #[cfg(feature = "drm-journaline")]
        fn feed_journaline(&mut self, logical: &[Option<LogicalFrame>]) {
            let app = self
                .ensemble
                .services()
                .flat_map(|s| s.applications.iter())
                .find(|a| a.packet_mode && a.user_app_id() == Some(0x44a));
            if self.journaline.as_ref().map(|(a, _)| a) != app {
                self.pages.clear();
                self.journaline = app.and_then(|a| {
                    PacketDemux::new(usize::from(a.packet_length) + 3)
                        .ok()
                        .map(|p| (a.clone(), p))
                });
            }
            if let Some((a, packets)) = self.journaline.as_mut()
                && let Some(Some(frame)) = logical.get(a.stream_id as usize)
            {
                let ext = a.user_app_data().first().copied().unwrap_or(0) as usize;
                for unit in packets.push_frame(&frame.data) {
                    if unit.packet_id == a.packet_id
                        && let Ok(group) = DataGroup::parse(&unit.data)
                        && group.with_crc
                        && group.segment.is_none()
                        && group.group_type == group_type::GENERAL_DATA
                        && let [hi, lo, ..] = group.data.as_slice()
                    {
                        // Compare the entire object. A station can rotate through
                        // all eight revision numbers between successful receptions.
                        let id = u16::from_be_bytes([*hi, *lo]);
                        if !self.pages.get(&id).is_some_and(|(raw, _)| *raw == group.data) {
                            let Ok(object) = NmlObject::parse(&group.data, ext) else { continue; };
                            if self.pages.len() >= 96 && !self.pages.contains_key(&id) {
                                if let Some(old) = self
                                    .pages
                                    .keys()
                                    .copied()
                                    .find(|&k| k != 0 && k != self.page)
                                {
                                    self.pages.remove(&old);
                                }
                            }
    self.pages.insert(id, (group.data, object));
                        }
                        // Reuse the same decoded page for the SD writer. Keep
                        // offering repeats so a busy card can catch up.
                        #[cfg(feature = "drm-sd")]
                        if let Some(archive) = self.archive.as_mut().filter(|a| a.ready && a.capture_has_headroom)
                            && let Some((_, page)) = self.pages.get(&id)
                        {
                            let stamp = self.ensemble.time().and_then(Stamp::from_sdc);
                            for service in self.ensemble.services().filter(|s| s.applications.contains(a)) {
                                archive.journaline(Source {
                                    short_id: service.short_id,
                                    id: service.service_id(),
                                    label: service.label.as_deref(),
                                    stamp,
                                }, page);
                            }
                        }
                    }
                }
            }
        }

        #[cfg(any(feature = "drm-journaline", feature = "drm-sd"))]
        fn feed_data(&mut self, logical: &[Option<LogicalFrame>]) {
            #[cfg(feature = "drm-journaline")]
            self.feed_journaline(logical);
            #[cfg(feature = "drm-sd")]
            if let Some(archive) = self.archive.as_mut().filter(|a| a.ready && a.capture_has_headroom) {
                let stamp = self.ensemble.time().and_then(Stamp::from_sdc);
                for service in self.ensemble.services() {
                    let source = Source {
                        short_id: service.short_id,
                        id: service.service_id(),
                        label: service.label.as_deref(),
                        stamp,
                    };
                    for app in service.applications.iter().filter(|a| a.packet_mode) {
                        #[cfg(feature = "drm-journaline")]
                        if self.journaline.as_ref().is_some_and(|(active, _)| active == app) {
                            continue;
                        }
                        if let Some(Some(frame)) = logical.get(usize::from(app.stream_id)) {
                            archive.data(source, app, &frame.data);
                        }
                    }
                }
            }
        }

        pub fn status(&self, mut result: Status) -> Status {
            let lengths = self.ensemble.stream_lengths();
            let block_bytes: usize = lengths.iter().map(|s| s.part_a + s.part_b).sum();
            result.digital = DigitalStream {
                streams: lengths.len() as u8,
                bitrate: block_bytes as u32 * if result.mode == 'E' { 80 } else { 20 },
                ..self.digital
            };
            result.selected = self.selected();
            result.journaline_view = (self.page, self.offset);
            for service in self.ensemble.services() {
                #[cfg(feature = "drm-journaline")]
                {
                    result.journaline |= service.applications.iter()
                        .any(|a| a.packet_mode && a.user_app_id() == Some(0x44a));
                }
                let mut label = StringLabel::from_label(service.label.as_deref());
                if label.is_empty() {
                    use core::fmt::Write;
                    let _ = write!(label, "Service {}", service.short_id + 1);
                }
                let mut entry = Service {
                    id: service.short_id,
                    service_id: service.service_id(),
                    language: service.fac_language(),
                    programme_type: service.programme_type(),
                    label,
                    ..Service::default()
                };
                for app in service.applications.iter().take(entry.applications.capacity()) {
                    let _ = entry.applications.push(super::DataApplication {
                        id: app.user_app_id(),
                        stream: app.stream_id,
                        domain: app.app_domain,
                        packet_mode: app.packet_mode,
                    });
                }
                if let Some(params) = service.audio.as_ref() {
                    entry = Service {
                        codec: match params.codec {
                            AudioCodec::XheAac => "xHE-AAC",
                            AudioCodec::Aac if params.mode == AudioMode::ParametricStereo => {
                                "HE-AAC v2"
                            }
                            AudioCodec::Aac if params.sbr => "HE-AAC",
                            AudioCodec::Aac => "AAC",
                            AudioCodec::Opus => "Opus",
                            AudioCodec::Dac => "DAC",
                            AudioCodec::Encodec => "EnCodec",
                            AudioCodec::Reserved => "Unknown",
                        },
                        rate_hz: if params.sbr {
                            2 * params.sample_rate_hz
                        } else {
                            params.sample_rate_hz
                        },
                        channels: if params.mode == AudioMode::Mono { 1 } else { 2 },
                        ..entry
                    };
                } else {
                    entry.codec = if service.is_data() { "Data" } else { "Awaiting SDC" };
                }
                let _ = result.services.push(entry);
            }
            #[cfg(feature = "drm-journaline")]
            if let Some((_, page)) = self.pages.get(&self.page) {
                result.journaline_title = StringLabel::from_label(Some(&page.title));
                match &page.body {
                    NmlBody::Menu(entries) => {
                        for item in entries.iter().skip(usize::from(self.offset)).take(4) {
                            let _ = result
                                .journaline_links
                                .push((item.link, StringLabel::from_label(Some(&item.text))));
                        }
                        if entries.len() > usize::from(self.offset) + 4 {
                            result.journaline_next = self.offset.checked_add(4);
                        }
                    }
                    NmlBody::PlainText(text) => {
                        self.text_page(text.chars(), &mut result);
                    }
                    NmlBody::List(items) => {
                        self.text_page(
                            items
                                .iter()
                                .flat_map(|item| item.text.chars().chain(core::iter::once(' '))),
                            &mut result,
                        );
                    }
                    NmlBody::TitleOnly => {
                        let _ = result.journaline_text.push_str(" ");
                    }
                }
            }
            result
        }

        #[cfg(feature = "drm-journaline")]
        fn text_page(&self, text: impl Iterator<Item = char>, result: &mut Status) {
            const PAGE_CHARS: u16 = 72;
            let mut rest = text.skip(usize::from(self.offset));
            result.journaline_text = rest
                .by_ref()
                .take(usize::from(PAGE_CHARS))
                .map(|c| {
                    if c.is_ascii_whitespace() {
                        ' '
                    } else if c.is_ascii() {
                        c
                    } else {
                        '?'
                    }
                })
                .collect();
            if rest.next().is_some() {
                let advance = result
                    .journaline_text
                    .rfind(' ')
                    .filter(|position| *position >= usize::from(PAGE_CHARS) / 2)
                    .map_or(PAGE_CHARS, |position| {
                        result.journaline_text.truncate(position);
                        position as u16 + 1
                    });
                result.journaline_next = self.offset.checked_add(advance);
            }
        }
    }

    impl Decoder {
        pub fn for_firmware() -> Self {
            Self::for_firmware_at_rate(HfSampleRate::default())
        }

        pub fn for_firmware_at_rate(rate: HfSampleRate) -> Self {
            Self { services: Services::for_firmware(), ..Self::at_rate(rate) }
        }

        pub fn for_realtime_hf(rate: HfSampleRate, guard: fn(usize, u32) -> bool) -> Self {
            Self {
                services: Services::for_firmware(),
                ..Self::configured(ReceiverConfig {
                    sample_rate: rate,
                    msc_refinement_guard: Some(guard),
                    ..ReceiverConfig::default()
                })
            }
        }

        pub fn for_wide_hf() -> Self {
            // Starting on B's guard interval discards early A symbols and can
            // miss the first multiplex description for an entire SDC cycle.
            Self {
                services: Services::for_firmware(),
                wide_hf: true,
                ..Self::configured(ReceiverConfig {
                    sample_rate: HfSampleRate::Hz24000,
                    initial_mode: decdrm_embedded_core::params::RobustnessMode::A,
                    metric: decdrm_embedded_core::fec::qam::MetricKind::DreamLinear,
                    ..ReceiverConfig::default()
                })
            }
        }

        pub fn for_metadata() -> Self {
            Self::for_metadata_at_rate(HfSampleRate::default())
        }

        pub fn for_metadata_at_rate(rate: HfSampleRate) -> Self {
            Self { metadata_only: true, ..Self::for_firmware_at_rate(rate) }
        }

        pub fn metadata_progress(&self) -> (u32, u32) {
            (self.services.digital.fac, self.services.digital.sdc)
        }

        pub fn metadata_complete(&self, status: &Status) -> bool {
            let Some(channel) = self.services.ensemble.channel() else {
                return false;
            };
            let expected = usize::from(channel.num_audio + channel.num_data);
            status.digital.sdc != 0 && expected != 0 && status.services.len() == expected
                && status.services.iter().all(|service| service.codec != "Awaiting SDC")
        }

        /// Feed interleaved I/Q at the decoder's configured rate, normalized to ±1.
        pub fn push(
            &mut self,
            input: &[f32],
            audio: impl FnMut(u8, &AudioParams, &[u8], Option<u8>),
        ) {
            self.push_with_metrics(input, None, audio);
        }

        /// The live receiver skips extra MSC passes when the input queue needs service.
        pub fn allow_msc_refinement(&mut self, allowed: bool) {
            self.allow_refinement = allowed;
        }

        pub fn push_with_metrics(
            &mut self,
            input: &[f32],
            metrics: Option<&mut [decdrm_embedded_core::fec::BitMetric]>,
            mut audio: impl FnMut(u8, &AudioParams, &[u8], Option<u8>),
        ) {
            use decdrm_embedded_core::params::RobustnessMode;
            if self.weak.as_ref().is_some_and(|weak| weak.sync.tracking()) {
                self.track_weak_a(input);
                return;
            }
            let iterations = if self.allow_refinement && !self.metadata_only {
                let mode = self.rx.status().mode;
                let mapping = self.services.ensemble.channel().map(|channel| channel.msc_mode);
                match (self.wide_hf, mode, mapping) {
                    (true, Some(RobustnessMode::A), Some(MscMode::Qam16Sm)) => 1,
                    (false, Some(RobustnessMode::B), Some(MscMode::Qam16Sm | MscMode::Qam64Sm)) => 8,
                    _ => 0,
                }
            } else { 0 };
            self.rx.set_msc_iterations(iterations);
            for event in self.rx.push_with_metrics(input, metrics) {
                match event {
                    ReceiverEvent::Fac(fac) => {
                        self.services.update_fac(&fac);
                    }
                    ReceiverEvent::Sdc(sdc) if sdc.crc_ok => self.services.update_sdc(&sdc.data),
                    ReceiverEvent::Restarted => self.services.reset(),
                    ReceiverEvent::Resynchronising => self.services.program = Program::default(),
                    ReceiverEvent::Msc(frame) if frame.complete => {
                        self.services.push_msc(&frame, None, &mut audio)
                    }
                    _ => {}
                }
                let config = if self.metadata_only { None } else { self.services.ensemble.msc_config() };
                if self.config != config {
                    self.config = config;
                    self.rx.set_msc_config(config);
                }
            }
            if self.wide_hf {
                self.track_weak_a(input);
            }
        }

        fn track_weak_a(&mut self, input: &[f32]) {
            const RATE: usize = 24_000;
            if self.rx.status().state == RxState::Locked || self.services.digital.sdc != 0 {
                self.searching = 0;
                self.weak = None;
                return;
            }
            self.searching = self.searching.saturating_add(input.len() / 2);
            if self.searching < RATE * 2 {
                return;
            }
            let weak = self.weak.get_or_insert_with(|| {
                alloc::boxed::Box::new(WeakReception {
                    sync: decdrm_embedded_core::rx::weak_a::WeakA::new(),
                    info: Services::default(),
                    age: 0,
                })
            });
            let tracking = weak.sync.tracking();
            let report = weak.sync.push(input);
            if !tracking && weak.sync.tracking() {
                // Restart the audio path at a clean boundary after any time
                // spent exclusively combining control channels.
                self.rx.restart();
                self.services.reset();
                self.config = None;
                self.rx.set_msc_config(None);
            }
            if weak.sync.direct_fac() || (tracking && !weak.sync.tracking()) {
                self.weak = None;
                self.searching = 0;
                return;
            }
            weak.info.select(self.services.requested_service);
            weak.age += input.len() / 2;
            if weak.age > RATE * 48 {
                weak.info.reset();
                weak.age = 0;
            }
            if let Some(report) = report {
                if report.new_fac {
                    for fac in &report.fac {
                        weak.info.update_fac(fac);
                    }
                }
                if let Some(block) = report.sdc {
                    weak.info.update_sdc(&block.data);
                }
                weak.age = 0;
            }
        }

        fn dial_offset_hz(&self, dc_hz: f32) -> i32 {
            // wide_hf_settings tunes above the dial to capture asymmetric occupancies.
            let shift = if self.wide_hf { super::WIDE_HF_OFFSET_HZ } else { 0 };
            libm::roundf(dc_hz + shift as f32) as i32
        }

        pub fn status(&self, audio: bool) -> Status {
            if let Some(weak) = &self.weak && weak.info.digital.fac != 0 {
                use decdrm_embedded_core::params::{ChannelLayout, RobustnessMode, SpectrumOccupancy};
                let occupancy = SpectrumOccupancy::SO_4;
                return weak.info.status(Status {
                    lock: Lock::Tracking,
                    mode: 'A',
                    offset_hz: Some(self.dial_offset_hz(weak.sync.dc_frequency_hz())),
                    bandwidth_hz: (occupancy.bandwidth_khz() * 1000.0) as u32,
                    carriers: ChannelLayout::new(RobustnessMode::A, occupancy)
                        .map(ChannelLayout::active_carriers),
                    audio_backend: cfg!(feature = "drm-hf-audio"),
                    ..Status::default()
                });
            }
            let status = self.rx.status();
            self.services.status(Status {
                lock: match status.state {
                    RxState::Acquisition => Lock::Searching,
                    RxState::Tracking => Lock::Tracking,
                    RxState::Locked => Lock::Locked,
                },
                mode: match status.mode {
                    Some(mode) => ['A', 'B', 'C', 'D'][mode as usize],
                    None => '-',
                },
                bandwidth_hz: status
                    .occupancy
                    .map_or(0, |v| (v.bandwidth_khz() * 1000.0) as u32),
                carriers: status.mode.zip(status.occupancy)
                    .filter(|_| status.fac_ok != 0)
                    .and_then(|(mode, occupancy)| decdrm_embedded_core::params::ChannelLayout::new(mode, occupancy))
                    .map(decdrm_embedded_core::params::ChannelLayout::active_carriers),
                offset_hz: status.dc_frequency_hz
                    .filter(|hz| status.state != RxState::Acquisition && hz.is_finite())
                    .map(|hz| self.dial_offset_hz(hz)),
                snr_db: (status.state == RxState::Locked)
                    .then_some(status.snr_db).flatten().map(|db| libm::roundf(db) as i16),
                mer_db: status.mer_db.map(|v| v as i16),
                audio,
                audio_backend: cfg!(feature = "drm-hf-audio"),
                ..Status::default()
            })
        }
    }

    pub fn scan_hf(samples: &[(i16, i16)], mut active: impl FnMut() -> bool) -> Status {
        scan_hf_at_rate(samples, HfSampleRate::default(), &mut active)
    }

    pub fn scan_hf_at_rate(
        samples: &[(i16, i16)],
        rate: HfSampleRate,
        mut active: impl FnMut() -> bool,
    ) -> Status {
        let mut decoder = Decoder::for_metadata_at_rate(rate);
        let mut input = [0.0f32; 512];
        for block in samples.chunks_exact(256) {
            if !active() {
                break;
            }
            for (pair, &(i, q)) in input.chunks_exact_mut(2).zip(block) {
                pair[0] = f32::from(i) / 32768.0;
                pair[1] = f32::from(q) / 32768.0;
            }
            decoder.push(&input, |_, _, _, _| {});
        }
        decoder.status(false)
    }

    pub struct ModeEInfo {
        frontend: crate::lionel_drm_mode_e::Frontend,
        decoder: crate::lionel_drm_mode_e::FrameDecoder,
        services: Services,
        expected_services: usize,
    }

    impl Default for ModeEInfo {
        fn default() -> Self {
            Self {
                frontend: Default::default(),
                decoder: crate::lionel_drm_mode_e::FrameDecoder::for_metadata(),
                services: Services::for_firmware(),
                expected_services: 0,
            }
        }
    }

    impl ModeEInfo {
        pub fn restart(&mut self) {
            self.frontend.reset();
            self.decoder.reset();
            self.services.reset();
            self.expected_services = 0;
        }

        pub fn complete(&self, status: &Status) -> bool {
            self.expected_services != 0 && status.services.len() == self.expected_services
                && status.services.iter().all(|service| service.codec != "Awaiting SDC")
        }

        /// Return true when the service description is updated.
        pub fn push(&mut self, i: i16, q: i16) -> bool {
            if !self.frontend.push(i, q) {
                return false;
            }
            if let Some(fac) = self.decoder.push_symbol(self.frontend.carriers()) {
                if let Some((audio, data)) =
                    decdrm_embedded_core::fac::decode_num_services(u32::from(fac.service_count_code))
                {
                    self.expected_services =
                        usize::from(audio + data).clamp(1, decdrm_embedded_core::params::MAX_SERVICES);
                }
                self.services.update_mode_e_fac(fac);
            }
            if let Some(block) = self.decoder.take_sdc() {
                self.services.update_sdc(&block.data);
                return true;
            }
            false
        }

        pub fn status(&self) -> Status {
            self.services.status(Status {
                lock: if self.services.stage().0 {
                    Lock::Locked
                } else if self.frontend.timing().is_some() {
                    Lock::Tracking
                } else {
                    Lock::Searching
                },
                mode: 'E',
                bandwidth_hz: 100_000,
                carriers: self.services.stage().0.then_some(crate::lionel_drm_mode_e::CARRIER_COUNT),
                offset_hz: self.frontend.timing()
                    .filter(|_| self.services.stage().0)
                    .map(|timing| self.decoder.frequency_offset_hz(timing.offset_hz)),
                ..Status::default()
            })
        }
    }

    pub fn scan_mode_e(samples: &[(i16, i16)], mut active: impl FnMut() -> bool) -> Status {
        let mut scanner = ModeEInfo::default();
        for block in samples.chunks(64) {
            if !active() {
                break;
            }
            for &(i, q) in block {
                scanner.push(i, q);
            }
        }
        scanner.status()
    }

    type StringLabel = heapless::String<24>;

    trait Label {
        fn from_label(s: Option<&str>) -> Self;
    }
    impl Label for StringLabel {
        fn from_label(s: Option<&str>) -> Self {
            s.unwrap_or("")
                .chars()
                .take(24)
                .map(|c| if c.is_ascii() { c } else { '?' })
                .collect()
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use alloc::vec;
        #[cfg(feature = "drm-journaline")]
        use decdrm_embedded_core::{
            drm_data::{
                nml::MenuItem,
                packet::{PacketHeader, build_packet},
            },
            fac::ServiceParams,
            mux::{
                EntityBody, SdcEntity, multiplex,
                audio::{AacSuperFrameFormat, AudioFrame, build_aac_super_frame},
                msc::MscGeometry,
                sdc::{AudioInfo, MultiplexDescription},
            },
            rx::MscFrame,
        };

        fn test_fac(config: decdrm_embedded_core::tx::TxConfig) -> Fac {
            use decdrm_embedded_core::fac::{ChannelParams, ServiceParams};
            Fac {
                channel: ChannelParams {
                    enhancement: false,
                    frame_index: 0,
                    afs_valid: true,
                    occupancy: config.occupancy,
                    interleaving: config.interleaving,
                    msc_mode: config.msc_mode,
                    sdc_mode: config.sdc_mode,
                    num_audio: 1,
                    num_data: 0,
                    reconfiguration_index: 0,
                    toggle: false,
                },
                service: ServiceParams {
                    service_id: 1,
                    short_id: 0,
                    audio_ca: false,
                    language: 0,
                    is_data: false,
                    descriptor: 0,
                    data_ca: false,
                },
            }
        }

        #[test]
        fn hf_refinement_budget_protects_capture_during_fades() {
            assert!(hf_refinement_allowed(299, 8, 70));
            assert!(hf_refinement_allowed(300, 1, 70));
            assert!(!hf_refinement_allowed(300, 2, 70));
            assert!(hf_refinement_allowed(749, 8, 69));
            assert!(!hf_refinement_allowed(750, 8, 0));
            assert!(hf_refinement_allowed(750, 1, 46));
            assert!(hf_refinement_allowed(750, 4, 45));
            assert!(!hf_refinement_allowed(750, 2, 46));
            assert!(hf_refinement_allowed(1274, 4, 0));
            assert!(!hf_refinement_allowed(1275, 4, 0));
            assert!(!hf_refinement_allowed(975, 5, 0));
            assert!(hf_refinement_allowed(974, 5, 0));
            assert!(!hf_refinement_allowed(1275, 1, 0));
        }

        fn exercise_weak_a(fixed_identity: Option<u8>) -> bool {
            use decdrm_embedded_core::{
                params::{RobustnessMode, SpectrumOccupancy},
                tx::{Transmitter, TxConfig},
            };
            let config = TxConfig {
                mode: RobustnessMode::A,
                occupancy: SpectrumOccupancy::SO_4,
                ..TxConfig::default()
            };
            let mut tx = Transmitter::new(config).unwrap();
            tx.set_fixed_fac_identity(fixed_identity);
            let bits = vec![0; tx.msc_capacity().total_bits()];
            let fac = test_fac(config);
            let mut decoder = Decoder::for_wide_hf();
            let mut seed = 42u32;
            let mut noise = || {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                (seed as i32 as f32) / i32::MAX as f32
            };
            let mut combined = false;
            let frames = if fixed_identity.is_some() { 80 } else { 96 };
            for frame in 0..frames {
                let wave = tx.transmit_frame(&fac, &bits, None).unwrap();
                // Mix to the wide tuner's reference bin, then add independent
                // noise to I and Q. Restore the strong signal after 32 seconds.
                let energy = wave.iter().map(|x| x.norm_sqr()).sum::<f32>();
                let rms = libm::sqrtf(energy / wave.len() as f32);
                let amplitude = if frame < 80 { 1.65 * rms } else { 0. };
                let mut samples = Vec::new();
                for (i, v) in wave.iter().step_by(2).enumerate() {
                    let phase = -core::f32::consts::TAU * (i % 24) as f32 * 5. / 24.;
                    let x = *v * decdrm_embedded_core::Cplx::from_polar(1., phase);
                    samples.extend([x.re + amplitude * noise(), x.im + amplitude * noise()]);
                }
                for block in samples.chunks(256) {
                    decoder.push(block, |_, _, _, _| {});
                }
                if let Some(weak) = &decoder.weak && weak.info.digital.sdc != 0 {
                    let status = decoder.status(false);
                    assert_eq!(status.lock, Lock::Tracking);
                    assert!(status.offset_hz.unwrap().abs() <= 3);
                    assert_eq!(status.digital.msc, 0);
                    assert_eq!(status.services[0].service_id, Some(fac.service.service_id));
                    assert_eq!(decoder.services.digital.sdc, 0);
                    combined = true;
                }
            }
            if fixed_identity.is_none() {
                assert!(decoder.weak.is_none());
                assert_eq!(decoder.status(false).lock, Lock::Locked);
                assert!(decoder.status(false).offset_hz.unwrap().abs() <= 3);
                assert!(decoder.services.digital.sdc > 0);
            } else {
                assert_eq!(decoder.status(false).digital.fac, 0);
            }
            combined
        }

        #[test]
        fn weak_a_combines_signalling_then_yields_to_direct_reception() {
            assert!(exercise_weak_a(None));
        }

        #[test]
        fn weak_a_rejects_repeated_frame_zero_with_valid_crcs() {
            assert!(!exercise_weak_a(Some(0)));
        }

        #[test]
        fn reference_offsets_use_the_dial_and_preserve_the_sign_below_one_khz() {
            use super::super::frequency_offset_label;
            let wide = Decoder::for_wide_hf();
            assert_eq!(wide.status(false).offset_hz, None);
            assert_eq!(frequency_offset_label(wide.dial_offset_hz(-5059.6)), "dF -0.060 kHz");
            assert_eq!(frequency_offset_label(wide.dial_offset_hz(-5000.0)), "dF 0.000 kHz");
            let narrow = Decoder::default();
            assert_eq!(frequency_offset_label(narrow.dial_offset_hz(1.0)), "dF +0.001 kHz");
            assert_eq!(frequency_offset_label(narrow.dial_offset_hz(-1023.2)), "dF -1.023 kHz");
        }

        #[test]
        fn mode_a_acquires_first_sdc_on_entry_and_restart() {
            use decdrm_embedded_core::{
                params::RobustnessMode,
                tx::{Transmitter, TxConfig},
            };
            let config = TxConfig { mode: RobustnessMode::A, ..TxConfig::default() };
            let mut tx = Transmitter::new(config).unwrap();
            let bits = vec![0; tx.msc_capacity().total_bits()];
            let fac = test_fac(config);
            // Join at frame 1. The next SDC starts 800 ms later. The narrow
            // synthetic signal fits the wide decoder's 24 kHz input.
            tx.transmit_frame(&fac, &bits, None).unwrap();
            let mut samples = Vec::new();
            for _ in 0..4 {
                let wave = tx.transmit_frame(&fac, &bits, None).unwrap();
                samples.extend(wave.iter().step_by(2).flat_map(|v| [v.re, v.im]));
            }
            let mut decoder = Decoder::for_wide_hf();
            for _ in 0..2 {
                for block in samples.chunks(256) {
                    decoder.push(block, |_, _, _, _| {});
                }
                assert_eq!(decoder.status(false).digital.sdc, 1);
                decoder.rx.restart();
                decoder.services.reset();
            }
        }

        #[test]
        fn hf_timing_acquires_all_four_robustness_modes() {
            use decdrm_embedded_core::{
                params::RobustnessMode,
                tx::{Transmitter, TxConfig},
            };
            for mode in RobustnessMode::ALL {
                let config = TxConfig {
                    mode,
                    ..TxConfig::default()
                };
                let mut tx = Transmitter::new(config).unwrap();
                let mut rx = Decoder::default();
                // Wrap the acquisition history before a real signal arrives.
                for _ in 0..144 {
                    rx.push(&[0.0; 512], |_, _, _, _| {});
                }
                let bits = vec![0; tx.msc_capacity().total_bits()];
                let fac = test_fac(config);
                for _ in 0..12 {
                    let wave = tx.transmit_frame(&fac, &bits, None).unwrap();
                    let iq: Vec<_> = wave.iter().flat_map(|iq| [iq.re, iq.im]).collect();
                    for block in iq.chunks(512) {
                        rx.push(block, |_, _, _, _| {});
                    }
                }
                let status = rx.status(false);
                assert_eq!(status.lock, Lock::Locked, "{mode:?}");
                assert_eq!(status.mode, ['A', 'B', 'C', 'D'][mode.index()]);
            }
        }

        #[test]
        #[cfg(feature = "drm-journaline")]
        fn mode_e_journaline_navigation_keeps_generating_audio_frames() {
            let mut services = Services::default();
            #[cfg(feature = "drm-sd")]
            services.archive_ready(true, true, |size| Some(Vec::with_capacity(size)));
            let audio = ServiceParams {
                service_id: 1,
                short_id: 0,
                audio_ca: false,
                language: 0,
                is_data: false,
                descriptor: 0,
                data_ca: false,
            };
            services.ensemble.update_mode_e_fac(&[
                audio,
                ServiceParams { service_id: 2, short_id: 1, is_data: true, ..audio },
            ], 2, 0);
            let lengths = [
                StreamLengths { part_a: 0, part_b: 32 },
                StreamLengths { part_a: 0, part_b: 67 },
            ];
            let mux = MultiplexDescription::new(0, 0, &lengths);
            let entities = [
                EntityBody::Multiplex(mux.clone()),
                EntityBody::Audio(AudioInfo { sample_rate: 3, ..AudioInfo::default() }),
                EntityBody::Application(ApplicationInfo {
                    short_id: 1,
                    stream_id: 1,
                    packet_mode: true,
                    data_unit_indicator: true,
                    packet_length: 64,
                    application_data: vec![0x04, 0x4a, 0],
                    ..ApplicationInfo::default()
                }),
            ];
            for entity in entities {
                let bytes = SdcEntity::new(false, entity).encode().unwrap();
                services.update_sdc(&bytes);
            }
            let format = AacSuperFrameFormat::aac(5, StreamLengths { part_a: 0, part_b: 64 });
            let frames: Vec<_> = [10, 10, 11, 11, 11].into_iter().map(|len| AudioFrame {
                data: vec![0x55; len],
                crc_byte: Some(0),
                crc_ok: None,
            }).collect();
            let pcm_source = build_aac_super_frame(&frames, &format, 64).unwrap();
            let pages = [
                NmlObject::menu(0, "News", vec![MenuItem::new(1, "Headlines")]),
                NmlObject::plain_text(1, "Headlines", "Lionel digital radio bench"),
            ];
            let mut delivered = 0;
            for i in 0..4 {
                let group = DataGroup::new(group_type::GENERAL_DATA, pages[i % 2].to_bytes(true).unwrap());
                let packets = build_packet(PacketHeader {
                    first: true,
                    last: true,
                    continuity: i as u8,
                    ..PacketHeader::default()
                }, &group.to_bytes(), 67).unwrap();
                let audio = &pcm_source[i % 2 * 32..][..32];
                let bits = multiplex(&[audio, &packets], &mux, MscGeometry {
                    lpp_bits: (32 + 67) * 8,
                    ..MscGeometry::default()
                }).unwrap();
                let block = crate::lionel_drm_mode_e::ModeEMsc {
                    second_half: i % 2 == 1,
                    frame: MscFrame {
                        vspp: Vec::new(),
                        bits,
                        hpp_bits: 0,
                        path_metric: 0.0,
                        complete: true,
                    },
                };
                services.push_mode_e(&block, |_, _, _, _| delivered += 1);
                #[cfg(feature = "drm-sd")]
                if i < 2 {
                    let asset = services.take_archive().unwrap();
                    assert_eq!(&asset.date, "undated");
                    assert!(asset.filename.ends_with(if i == 0 {
                        "journaline-0000.txt"
                    } else {
                        "journaline-0001.txt"
                    }));
                }
                if i == 1 {
                    let root = services.status(Status::default());
                    assert!(root.journaline);
                    assert_eq!(root.journaline_links[0].1, "Headlines");
                    assert_eq!(delivered, 5);
                    services.page = root.journaline_links[0].0;
                }
            }
            let article = services.status(Status::default());
            #[cfg(feature = "drm-sd")]
            assert!(services.take_archive().is_none(), "carousel repeats were already saved");
            assert_eq!(article.journaline_title, "Headlines");
            assert_eq!(article.journaline_text, "Lionel digital radio bench");
            assert_eq!(delivered, 10);
        }
    }
}

pub(crate) const VOLUME_DOWN: u8 = 17;
pub(crate) const VOLUME_UP: u8 = 18;
pub(crate) const FAVORITE_KEY: u8 = 19;

pub(crate) fn favorite_button_bounds(portrait: bool) -> Rectangle {
    if portrait {
        Rectangle::new(Point::new(89, 316), Size::new(78, 56))
    } else {
        Rectangle::new(Point::new(365, 2), Size::new(133, 28))
    }
}

pub(crate) const fn is_volume_key(key: u8) -> bool {
    matches!(key, VOLUME_DOWN | VOLUME_UP)
}

pub(crate) fn playback_control_bounds(portrait: bool, key: u8) -> Option<Rectangle> {
    let (x, y, w, h) = match (portrait, key) {
        (false, 0) => (5, 110, 118, 56),
        (false, VOLUME_DOWN) => (5, 12, 56, 52),
        (false, VOLUME_UP) => (67, 12, 56, 52),
        (true, 0) => (5, 595, 162, 40),
        (true, VOLUME_DOWN) => (5, 522, 78, 44),
        (true, VOLUME_UP) => (89, 522, 78, 44),
        _ => return None,
    };
    Some(Rectangle::new(Point::new(x, y), Size::new(w, h)))
}

pub(crate) fn playback_control(portrait: bool, x: u16, y: u16) -> Option<u8> {
    let point = Point::new(i32::from(x), i32::from(y));
    [VOLUME_DOWN, VOLUME_UP, 0].into_iter().find(|&key| {
        playback_control_bounds(portrait, key).is_some_and(|bounds| bounds.contains(point))
    })
}

pub(crate) fn dmr_portrait_volume_bounds(key: u8) -> Option<Rectangle> {
    if !is_volume_key(key) {
        return None;
    }
    let mut bounds = playback_control_bounds(true, key)?;
    bounds.top_left.y = 590;
    Some(bounds)
}

pub(crate) fn portrait_option_bounds(index: usize) -> Rectangle {
    Rectangle::new(Point::new(5, 65 + index as i32 * 76), Size::new(162, 66))
}

pub(crate) fn draw_playback_volume<D: embedded_graphics::prelude::DrawTarget<Color = embedded_graphics::pixelcolor::Rgb565>>(
    target: &mut D, panel: &crate::lionel_ui::Panel, settings: &crate::lionel::Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    use crate::lionel_ui::{ACCENT, DIM, NAVIGATION, draw_menu_label};
    use core::fmt::Write;
    use embedded_graphics::{
        mono_font::{MonoTextStyle, ascii::FONT_10X20},
        pixelcolor::Rgb565,
        prelude::*,
        primitives::PrimitiveStyle,
        text::{Alignment, Text},
    };
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let volume = if settings.muted { 0 } else { settings.volume };
    let mut volume_label = String::<12>::new();
    let _ = write!(volume_label, "VOL {volume}%");
    let dmr_portrait = portrait && panel.is_dmr_view();
    let label_position = if dmr_portrait {
        Point::new(86, 576)
    } else if portrait {
        Point::new(86, 587)
    } else {
        Point::new(64, 94)
    };
    Text::with_alignment(
        &volume_label,
        label_position,
        MonoTextStyle::new(&FONT_10X20, ACCENT),
        Alignment::Center,
    )
    .draw(target)?;

    for (key, label, enabled) in [
        (VOLUME_DOWN, "-", volume > 0),
        (VOLUME_UP, "+", volume < 100),
        (0, "BACK", true),
    ] {
        let bounds = if dmr_portrait {
            dmr_portrait_volume_bounds(key)
        } else {
            playback_control_bounds(portrait, key)
        };
        let Some(bounds) = bounds else { continue };
        bounds.into_styled(fill).draw(target)?;
        let color = if key == 0 { NAVIGATION } else if enabled { Rgb565::WHITE } else { DIM };
        draw_menu_label(target, label, bounds, color)?;
        if portrait {
            crate::lionel_portrait::press_outline(target, panel, key, bounds)?;
        }
    }

    Ok(())
}

fn frequency_offset_label(hz: i32) -> String<24> {
    use core::fmt::Write;
    let mut label = String::new();
    let sign = if hz < 0 { "-" } else if hz > 0 { "+" } else { "" };
    let magnitude = hz.unsigned_abs();
    let _ = write!(label, "dF {sign}{}.{:03} kHz", magnitude / 1000, magnitude % 1000);
    label
}

pub fn draw<
    D: embedded_graphics::prelude::DrawTarget<Color = embedded_graphics::pixelcolor::Rgb565>,
>(
    target: &mut D,
    panel: &crate::lionel_ui::Panel,
    settings: &crate::lionel::Settings,
    portrait: bool,
) -> Result<(), D::Error> {
    use crate::lionel_ui::{ACCENT, Screen, draw_decoder_text};
    use core::fmt::Write;
    use embedded_graphics::{
        mono_font::{MonoTextStyle, ascii::{FONT_7X13, FONT_10X20}},
        pixelcolor::Rgb565,
        prelude::*,
        primitives::{PrimitiveStyle, Rectangle},
        text::{Alignment, Text},
    };

    let status = &panel.drm;
    let accent = MonoTextStyle::new(&FONT_10X20, Rgb565::new(18, 60, 24));
    let text = MonoTextStyle::new(&FONT_10X20, Rgb565::WHITE);
    let fill = PrimitiveStyle::with_fill(Rgb565::new(3, 13, 10));
    let x = if portrait { 8 } else { 146 };
    let heading_y = if portrait { 31 } else { 25 };

    draw_playback_volume(target, panel, settings, portrait)?;

    let button = |index: usize, label: &str, second: &str, style: MonoTextStyle<'_, Rgb565>, target: &mut D| {
        let bounds = if portrait {
            portrait_option_bounds(index)
        } else {
            Rectangle::new(
                Point::new(129 + (index % 3) as i32 * 171, 29 + (index / 3) as i32 * 72),
                Size::new(169, 56),
            )
        };
        let Point { x, y } = bounds.top_left;
        let line = if portrait { 27 } else { 22 };
        bounds.into_styled(fill).draw(target)?;
        Text::new(
            label,
            Point::new(x + 7, y + line),
            style,
        )
        .draw(target)?;
        Text::new(second, Point::new(x + 7, y + line + 23), text).draw(target)
    };

    match panel.screen {
        Screen::Drm => {
            let title = panel.active_decoder().map_or("DRM B", |kind| kind.name());
            Text::new(title, Point::new(x, heading_y), accent).draw(target)?;
            if let Some(hz) = status.offset_hz {
                let position = if portrait { Point::new(70, 139) } else { Point::new(205, 21) };
                Text::new(&frequency_offset_label(hz), position, MonoTextStyle::new(&FONT_7X13, ACCENT))
                    .draw(target)?;
            }
            if panel.drm_sd_saved {
                let position = if portrait { Point::new(8, 139) } else { Point::new(307, 21) };
                Text::new("SD SAVED", position, MonoTextStyle::new(&FONT_7X13, ACCENT)).draw(target)?;
            }
            let favorite = favorite_button_bounds(portrait);
            let saved = panel.drm_favorite_index(settings).is_some();
            let label = if saved {
                "- FAV"
            } else if panel.drm_favorites_full() {
                "FULL"
            } else {
                "+ FAV"
            };
            let color = if panel.can_edit_drm_favorite(settings) { ACCENT } else { crate::lionel_ui::DIM };
            favorite.into_styled(fill).draw(target)?;
            Text::with_alignment(
                label, favorite.center() + Point::new(0, 6), MonoTextStyle::new(&FONT_10X20, color), Alignment::Center,
            ).draw(target)?;
            if portrait {
                crate::lionel_portrait::press_outline(target, panel, FAVORITE_KEY, favorite)?;
            }
            let mut snr = String::<16>::new();
            if let Some(db) = status.snr_db {
                let _ = write!(snr, "SNR {db} dB");
            } else {
                let _ = snr.push_str("SNR --");
            }
            let (snr_position, snr_font) = if portrait {
                (Point::new(90, heading_y), &FONT_7X13)
            } else {
                (Point::new(520, 18), &FONT_10X20)
            };
            Text::new(&snr, snr_position, MonoTextStyle::new(snr_font, ACCENT)).draw(target)?;
            let lock = match status.lock {
                Lock::Searching => "Searching",
                Lock::Tracking => "Tracking",
                Lock::Locked => "Locked",
                Lock::Fault => "Receiver error",
            };
            let mut line = String::<48>::new();
            let _ = write!(line, "{} MHz", crate::lionel::frequency_label(settings.frequency));
            Text::new(&line, Point::new(x, heading_y + 25), text).draw(target)?;
            if status.lock == Lock::Fault && !panel.decoder_text.is_empty() {
                return draw_decoder_text(
                    target, &panel.decoder_text, x, heading_y + 53, if portrait { 15 } else { 39 }, 4,
                );
            }
            line.clear();
            if status.bandwidth_hz == 0 {
                let _ = line.push_str(lock);
            } else {
                let _ = write!(
                    line,
                    "{} {} {}k",
                    lock,
                    status.mode,
                    status.bandwidth_hz as f32 / 1000.0
                );
            }
            Text::new(&line, Point::new(x, heading_y + 50), accent).draw(target)?;
            if let Some(carriers) = status.carriers {
                line.clear();
                let _ = write!(line, "{carriers} carriers");
                Text::new(&line, Point::new(x, heading_y + 75), text).draw(target)?;
            }
            let stream = status.digital;
            if stream.fac != 0 {
                line.clear();
                let count = |n: u32| if n > 999 { "+" } else { "" };
                let _ = write!(line, "F{}{} S{}{} M{}{}",
                    stream.fac.min(999), count(stream.fac),
                    stream.sdc.min(999), count(stream.sdc),
                    stream.msc.min(999), count(stream.msc));
                Text::new(&line, Point::new(x, heading_y + 94), text).draw(target)?;
                let [modulation, streams, bitrate, mer_position] = if portrait {
                    [Point::new(8, 276), Point::new(90, 276), Point::new(8, 298), Point::new(90, 298)]
                } else {
                    [Point::new(520, 39), Point::new(520, 62), Point::new(520, 85), Point::new(520, 108)]
                };
                let status_font = if portrait { &FONT_7X13 } else { &FONT_10X20 };
                let status_text = MonoTextStyle::new(status_font, Rgb565::WHITE);
                Text::new(stream.modulation, modulation, MonoTextStyle::new(status_font, ACCENT))
                    .draw(target)?;
                if stream.streams > 0 {
                    line.clear();
                    let _ = write!(line, "{} streams", stream.streams);
                    Text::new(&line, streams, status_text).draw(target)?;
                    line.clear();
                    let _ = write!(line, "{}.{:02} kbps", stream.bitrate / 1000,
                        stream.bitrate % 1000 / 10);
                    Text::new(&line, bitrate, status_text).draw(target)?;
                }
                if let Some(mer) = status.mer_db {
                    line.clear();
                    let _ = write!(line, "MER {mer} dB");
                    Text::new(&line, mer_position, status_text).draw(target)?;
                }
            }
            if let Some(service) = status
                .services
                .iter()
                .find(|s| Some(s.id) == status.selected)
            {
                let (sx, sy) = if portrait { (x, 160) } else { (329, 39) };
                draw_decoder_text(
                    target,
                    &service.label,
                    sx,
                    sy,
                    if portrait { 15 } else { 18 },
                    if portrait { 2 } else { 1 },
                )?;
                line.clear();
                let _ = line.push_str(service.codec);
                if service.rate_hz != 0 {
                    let channels = if service.channels == 1 { "Mono" } else { "Stereo" };
                    let _ = write!(line, "\n{} Hz {}", service.rate_hz, channels);
                    if status.audio_backend {
                        let _ = line.push_str(match (service.codec, status.audio) {
                            ("AAC" | "HE-AAC" | "HE-AAC v2" | "xHE-AAC", true) => "\nAudio playing",
                            ("AAC" | "HE-AAC" | "HE-AAC v2" | "xHE-AAC", false) => "\nAudio waiting",
                            _ => "\nCodec unsupported",
                        });
                    }
                }
                draw_decoder_text(
                    target,
                    &line,
                    sx,
                    sy + if portrait { 47 } else { 26 },
                    16,
                    3,
                )?;
            }
            for (index, label, visible) in [
                (3, panel.drm_channel.label(), status.stereo()),
                (4, "Audio service", status.audio_services().count() > 1),
                #[cfg(feature = "drm-journaline")]
                (5, "Journaline", status.journaline),
            ] {
                if visible {
                    let (bx, by, w, h) = if portrait {
                        if index == 3 {
                            (5, 316, 78, 56)
                        } else if index == 5 {
                            (5, 460, 162, 58)
                        } else {
                            (5, 380, 162, 72)
                        }
                    } else {
                        (129 + (index - 3) * 171, 123, 169, 47)
                    };
                    let bounds = Rectangle::new(Point::new(bx, by), Size::new(w, h));
                    bounds.into_styled(fill).draw(target)?;
                    let label = if portrait && index == 3 {
                        match panel.drm_channel {
                            Channel::Mix => "Mix",
                            Channel::Left => "Left",
                            Channel::Right => "Right",
                        }
                    } else { label };
                    Text::new(label, Point::new(bx + 8, by + (h as i32 / 2) + 5), accent).draw(target)?;
                    if portrait {
                        crate::lionel_portrait::press_outline(target, panel, index as u8 + 1, bounds)?;
                    }
                }
            }
        }
        Screen::DrmServices => {
            Text::new("Audio services", Point::new(x, heading_y), accent).draw(target)?;
            for (i, service) in status.audio_services().enumerate() {
                let mut description = String::<24>::new();
                let _ = description.push_str(service.codec);
                if service.rate_hz != 0 {
                    let _ = write!(description, " {:.1}k", service.rate_hz as f32 / 1000.0);
                }
                let label = label_prefix(&service.label, 15);
                button(
                    i,
                    label,
                    &description,
                    if status.selected == Some(service.id) { accent } else { text },
                    target,
                )?;
            }
        }
        #[cfg(feature = "drm-journaline")]
        Screen::DrmJournaline => {
            let navigation = MonoTextStyle::new(&FONT_10X20, crate::lionel_ui::NAVIGATION);
            let is_article = status.journaline_links.is_empty();
            let title = if status.journaline_title.is_empty() || is_article {
                "Journaline"
            } else {
                label_prefix(&status.journaline_title, if portrait { 16 } else { 24 })
            };
            Text::new(title, Point::new(x, heading_y), accent).draw(target)?;
            if !status.journaline_links.is_empty() {
                for (i, (_, label)) in status.journaline_links.iter().enumerate() {
                    button(i, label_prefix(label, 15), "", text, target)?;
                }
            } else if status.journaline_text.is_empty() {
                draw_decoder_text(target, "Waiting for pages", x, heading_y + 33, 15, 2)?;
            } else {
                draw_decoder_text(
                    target,
                    &status.journaline_title,
                    x,
                    heading_y + 30,
                    if portrait { 15 } else { 31 },
                    2,
                )?;
                draw_article(
                    target,
                    &status.journaline_text,
                    x,
                    heading_y + if portrait { 75 } else { 58 },
                    if portrait { 15 } else { 31 },
                    if portrait { 8 } else { 4 },
                    text,
                )?;
            }
            for (index, name, visible) in [
                (4, "Next ->", status.journaline_next.is_some()),
                (5, "Root menu", panel.drm_page != 0 || panel.drm_offset != 0),
            ] {
                if visible && !portrait && is_article {
                    let y = if index == 4 { 29 } else { 101 };
                    Rectangle::new(Point::new(471, y), Size::new(168, 56))
                        .into_styled(fill)
                        .draw(target)?;
                    Text::new(name, Point::new(479, y + 32), navigation).draw(target)?;
                } else if visible {
                    button(index, name, "", navigation, target)?;
                }
            }
        }
        _ => {}
    }
    Ok(())
}

fn label_prefix(value: &str, columns: usize) -> &str {
    &value[..value
        .char_indices()
        .nth(columns)
        .map_or(value.len(), |(i, _)| i)]
}

#[cfg(feature = "drm-journaline")]
fn draw_article<
    D: embedded_graphics::prelude::DrawTarget<Color = embedded_graphics::pixelcolor::Rgb565>,
>(
    target: &mut D,
    mut value: &str,
    x: i32,
    y: i32,
    columns: usize,
    rows: usize,
    style: embedded_graphics::mono_font::MonoTextStyle<'_, embedded_graphics::pixelcolor::Rgb565>,
) -> Result<(), D::Error> {
    use embedded_graphics::{prelude::*, text::Text};
    for row in 0..rows {
        value = value.trim_start();
        if value.is_empty() {
            break;
        }
        let prefix = label_prefix(value, columns);
        let count = if prefix.len() < value.len() && !value[prefix.len()..].starts_with(' ') {
            prefix
                .rfind(' ')
                .filter(|&space| space > 0)
                .unwrap_or(prefix.len())
        } else {
            prefix.len()
        };
        Text::new(&value[..count], Point::new(x, y + row as i32 * 22), style).draw(target)?;
        value = &value[count..];
    }
    Ok(())
}
