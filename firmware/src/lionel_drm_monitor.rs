//! CAT-controlled HF DRM capture for unattended SD archiving.
use super::{CAT_EPOCH, DECODER_COMMAND, DRM_CAPTURE, DRM_SCANNING, DecoderKind, Error, Settings,
    Shared, TOUCH_LAST_EDGE_MS, decoder_command, i2c_bus, restart_reception};
use astra918_firmware::{chip::Chip, lionel_drm::{Lock, Status}};
use core::{cell::RefCell, fmt::Write, sync::atomic::{AtomicU32, Ordering}};
use embassy_sync::blocking_mutex::Mutex;
use embassy_time::{Duration, Instant};
use heapless::String;

static FREQUENCY: AtomicU32 = AtomicU32::new(0);
static REPORT: Shared<(u32, bool, String<24>)> = Mutex::new(RefCell::new((0, false, String::new())));

pub(super) fn frequency() -> u32 {
    FREQUENCY.load(Ordering::Acquire)
}

pub(super) fn report(command: u32, status: &Status) {
    if frequency() == 0 { return; }
    let locked = status.lock == Lock::Locked && status.digital.fac != 0 && status.digital.sdc != 0;
    let mut name = String::new();
    if locked && let Some(service) = status.audio_services().next().or_else(|| status.services.first()) {
        for ch in service.label.chars() {
            if name.push(if ch.is_control() || matches!(ch, ',' | ';') { ' ' } else { ch }).is_err() { break; }
        }
    }
    REPORT.lock(|report| *report.borrow_mut() = (command, locked, name));
}

pub(super) fn reply() -> String<64> {
    let mut reply = String::new();
    let hz = frequency();
    let generation = DECODER_COMMAND.load(Ordering::Acquire);
    REPORT.lock(|report| {
        let report = report.borrow();
        let locked = hz != 0 && report.0 == generation && report.1;
        let name = if locked { report.2.as_str() } else { "" };
        let card = hz != 0 && super::lionel_sd::ready();
        let _ = write!(reply, "ZZDR,{hz},{},{},{},{name};",
            u8::from(locked), u8::from(card), super::lionel_sd::files_saved());
    });
    reply
}

pub(super) struct Lease {
    cat_epoch: u32,
    touch_edge: u32,
    expires: Instant,
}

impl Lease {
    pub fn new() -> Self {
        Self {
            cat_epoch: CAT_EPOCH.load(Ordering::Acquire),
            touch_edge: TOUCH_LAST_EDGE_MS.load(Ordering::Acquire),
            expires: Instant::now() + Duration::from_secs(8),
        }
    }

    pub fn renew(&mut self) {
        self.expires = Instant::now() + Duration::from_secs(8);
    }

    pub fn active(&self) -> bool {
        self.expires > Instant::now()
            && self.cat_epoch == CAT_EPOCH.load(Ordering::Acquire)
            && self.touch_edge == TOUCH_LAST_EDGE_MS.load(Ordering::Acquire)
    }
}

pub(super) fn clear() {
    FREQUENCY.store(0, Ordering::Release);
}

pub(super) async fn tune(
    chip: &mut Chip<i2c_bus::Bus, embassy_time::Delay>, settings: Settings, hz: u32,
) -> Result<(), Error> {
    decoder_command(None);
    FREQUENCY.store(hz, Ordering::Release);
    DRM_SCANNING.store(hz != 0, Ordering::Release);
    DRM_CAPTURE.store(if hz == 0 { 0 } else { DecoderKind::DrmHf as u32 }, Ordering::Release);
    let settings = if hz == 0 { settings } else { Settings { frequency: hz, ..settings } };
    let result = restart_reception(chip, settings).await;
    if hz != 0 && result.is_ok() {
        decoder_command(Some(DecoderKind::DrmHf));
    }
    result
}
