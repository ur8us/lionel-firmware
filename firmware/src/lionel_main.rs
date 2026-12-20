#![no_std]
#![no_main]
//! Receiver and UI run on core 0; decoder framework runs on core 1.

#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
extern crate alloc;

mod capture;
mod i2c_bus;
mod lcd;
mod lcd_init;
mod lionel_cat_usb;
mod lionel_device_info;
mod lionel_flash;
mod lionel_screenshot;
#[cfg(not(feature = "basic-receiver"))]
mod lionel_dmr_runtime;
#[cfg(not(feature = "basic-receiver"))]
mod lionel_voice_buffer;
#[cfg(feature = "drm-hf")]
mod lionel_drm_runtime;
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
mod lionel_ft8_extra;
#[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
mod lionel_msc;
#[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
mod lionel_sd;
#[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
mod lionel_usb_drive;
#[cfg(feature = "freedv")]
mod lionel_freedv_runtime;
mod speaker;
mod touch_bus;
mod usb_audio;
mod lionel_usb_identity {
    include!(concat!(env!("OUT_DIR"), "/lionel_usb_identity.rs"));
}

use astra918_firmware::{
    Error,
    astra::ReferenceClock,
    audio::{AudioQueue, MAX_PACKET_BYTES},
    chip::Chip,
    lionel::{Edit, Mode, Receiver, RequestFairness, Settings},
    lionel_cat::{self, Command, Parser},
    lionel_clock::{ClockSteering, DmaBankCycle, SpeakerFadeIn, SpeakerQueue, TxStallMonitor},
    lionel_codec::{self, Rate},
    lionel_dcf39, lionel_dcf77,
    lionel_decoder::{
        AudioBlock, BLOCK_SAMPLES, DecoderKind, DecoderResult, StreamTracker,
        TIMED_HISTORY_SAMPLES, TimedHistory, timed_replay_samples,
    },
    lionel_dsp::{NarrowSpeakerGain, ReceiveDsp},
    lionel_fst4w, lionel_ft8,
    lionel_meter::SignalMeter,
    lionel_persistence, lionel_rds,
    lionel_ui::DeviceInfo,
    lionel_wspr, persistence as nv,
};
use core::{
    cell::RefCell,
    mem::MaybeUninit,
    sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering},
};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_rp::{
    adc, bind_interrupts,
    flash::{Blocking, Flash},
    gpio::{Input, Level, Output, Pull},
    peripherals::{DMA_CH1, FLASH, I2C1, PIN_6, PIN_7, PIO0, PIO1, PIO2, USB},
    usb,
};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    channel::Channel,
    signal::Signal,
};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::{
    Builder, Config,
    class::cdc_acm::{CdcAcmClass, State},
    driver::{Endpoint, EndpointIn},
};
use heapless::String;
use static_cell::{ConstStaticCell, StaticCell};

// USB endpoint buffers live in device memory, where newlib's unaligned
// halfword loads can fault even with the Cortex-M unaligned trap disabled.
#[unsafe(no_mangle)]
unsafe extern "C" fn __wrap_memcpy(dst: *mut u8, src: *const u8, len: usize) -> *mut u8 {
    const DPRAM: core::ops::Range<usize> = 0x5010_0000..0x5010_1000;
    if !(DPRAM.contains(&src.addr()) || DPRAM.contains(&dst.addr())) {
        unsafe extern "C" {
            fn __real_memcpy(dst: *mut u8, src: *const u8, len: usize) -> *mut u8;
        }
        // SAFETY: The original call guarantees valid, non-overlapping buffers.
        return unsafe { __real_memcpy(dst, src, len) };
    }
    for offset in 0..len {
        // SAFETY: The USB driver owns these buffers for the duration of the copy.
        unsafe {
            dst.add(offset)
                .write_volatile(src.add(offset).read_volatile())
        };
    }
    dst
}

#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: embassy_rp::block::ImageDef = embassy_rp::block::ImageDef::secure_exe();

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    embassy_rp::pac::SIO.gpio_out(0).value_clr().write_value(1);
    defmt::error!("panic {}", defmt::Display2Format(info));
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::wfi();
    }
}

// Keep reception and audio deadlines independent of synchronous LCD drawing.
// This executor runs on core 0; core 1 remains reserved for optional decoders.
static REALTIME: embassy_executor::InterruptExecutor = embassy_executor::InterruptExecutor::new();
// A full SSB DSP block can exceed one USB frame at 150 MHz. Service USB
// packets above that work, so isochronous IN never waits for a whole block.
static USB_AUDIO_EXECUTOR: embassy_executor::InterruptExecutor =
    embassy_executor::InterruptExecutor::new();
// Control I2C and gravity sampling must also progress while a full frame is
// rasterized. Keep them below USB, alongside audio and above the renderer.
static CONTROL_EXECUTOR: embassy_executor::InterruptExecutor =
    embassy_executor::InterruptExecutor::new();
// Keep screen DMA completion and touch feedback ahead of background FT8 retries.
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
static PANEL_EXECUTOR: embassy_executor::InterruptExecutor = embassy_executor::InterruptExecutor::new();
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
struct PanelInterrupt;
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
impl embassy_rp::interrupt::typelevel::Handler<embassy_rp::interrupt::typelevel::SWI_IRQ_3> for PanelInterrupt {
    unsafe fn on_interrupt() {
        unsafe { PANEL_EXECUTOR.on_interrupt() };
    }
}
struct ControlInterrupt;
impl embassy_rp::interrupt::typelevel::Handler<embassy_rp::interrupt::typelevel::SWI_IRQ_2>
    for ControlInterrupt
{
    unsafe fn on_interrupt() {
        // SAFETY: bound only to SWI_IRQ_2 and started once in main.
        unsafe { CONTROL_EXECUTOR.on_interrupt() };
    }
}
struct UsbAudioInterrupt;
impl embassy_rp::interrupt::typelevel::Handler<embassy_rp::interrupt::typelevel::SWI_IRQ_1>
    for UsbAudioInterrupt
{
    unsafe fn on_interrupt() {
        // SAFETY: bound only to SWI_IRQ_1 and enabled by its executor start.
        unsafe { USB_AUDIO_EXECUTOR.on_interrupt() };
    }
}
struct RealtimeInterrupt;
impl embassy_rp::interrupt::typelevel::Handler<embassy_rp::interrupt::typelevel::SWI_IRQ_0>
    for RealtimeInterrupt
{
    unsafe fn on_interrupt() {
        // SAFETY: bound only to SWI_IRQ_0 and enabled by REALTIME.start().
        unsafe { REALTIME.on_interrupt() };
    }
}

bind_interrupts!(pub struct Irqs {
    #[cfg(not(feature = "basic-receiver"))]
    SIO_IRQ_BELL => lionel_flash::park::Interrupt;
    SWI_IRQ_0 => RealtimeInterrupt;
    SWI_IRQ_1 => UsbAudioInterrupt;
    SWI_IRQ_2 => ControlInterrupt;
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    SWI_IRQ_3 => PanelInterrupt;
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
    PIO0_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO0>;
    PIO2_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO2>;
    PIO1_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO1>;
    DMA_IRQ_0 => lcd::DmaInterrupt, speaker::DmaInterrupt,
        #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
        embassy_rp::dma::InterruptHandler<embassy_rp::peripherals::DMA_CH4>,
        #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
        embassy_rp::dma::InterruptHandler<embassy_rp::peripherals::DMA_CH5>;
});

// SAFETY: the DMA IRQ invokes lcd::DmaInterrupt, which handles channel 1
// errors and forwards normal completion to this exact Embassy handler.
unsafe impl
    embassy_rp::interrupt::typelevel::Binding<
        embassy_rp::interrupt::typelevel::DMA_IRQ_0,
        embassy_rp::dma::InterruptHandler<DMA_CH1>,
    > for Irqs
{
}

type UsbDriver<'d> = usb::Driver<'d, USB>;
type AudioIn<'d> = usb::Endpoint<'d, USB, usb::In>;
type Storage = Flash<'static, FLASH, Blocking, { nv::FLASH_SIZE }>;
type Shared<T> = Mutex<CriticalSectionRawMutex, RefCell<T>>;
static AUDIO: Shared<AudioQueue> = Mutex::new(RefCell::new(AudioQueue::new()));
static SPEAKER: Shared<SpeakerQueue> = Mutex::new(RefCell::new(SpeakerQueue::new()));
static AUDIO_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static ACTIVE: AtomicBool = AtomicBool::new(false);
static USB_AUDIO_PACKET_MS: AtomicU32 = AtomicU32::new(0);
static READY: AtomicBool = AtomicBool::new(false);
static CAPTURE_RUNNING: AtomicBool = AtomicBool::new(false);
static SPEAKER_PRIMED: AtomicBool = AtomicBool::new(false);
static RX_FAULT: AtomicBool = AtomicBool::new(false);
static SIGNAL_LEVEL: AtomicU32 = AtomicU32::new(0);
static SQUELCH_CLOSED: AtomicBool=AtomicBool::new(false);
static RSSI_Q4: AtomicI32 = AtomicI32::new(i32::MIN);
static QUICK_MUTED: AtomicBool = AtomicBool::new(false);
static IQ_BLOCKS: AtomicU32 = AtomicU32::new(0);
static IQ_FAULTS: AtomicU32 = AtomicU32::new(0);
static IQ_BACKLOG_MAX: AtomicU32 = AtomicU32::new(0);
static DSP_BLOCK_US_MAX: AtomicU32 = AtomicU32::new(0);
static DSP_BLOCK_US_TOTAL: AtomicU32 = AtomicU32::new(0);
static SPEAKER_FULL_SCALE: AtomicU32 = AtomicU32::new(0);
static USB_FULL_SCALE: AtomicU32 = AtomicU32::new(0);
static LCD_STRIP_US_MAX: AtomicU32 = AtomicU32::new(0);
#[cfg(any(feature = "basic-receiver", not(feature = "drm-hf")))]
static LCD_DRAW_US_MAX: AtomicU32 = AtomicU32::new(0);
static LCD_FRAME_US_MAX: AtomicU32 = AtomicU32::new(0);
static LCD_FAULTS: AtomicU32 = AtomicU32::new(0);
#[cfg(not(feature = "basic-receiver"))]
mod lionel_spectrum_runtime;
static SPEAKER_DMA_STALLS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_PIO_STALLS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_CORRECTION_PPM: AtomicI32 = AtomicI32::new(0);

static USB_EPOCH: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "drm-hf-audio")]
static USB_OFFLINE: embassy_sync::watch::Watch<CriticalSectionRawMutex, bool, 3> =
    embassy_sync::watch::Watch::new_with(false);
static USB_BOOT: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static USB_BOOT_PENDING: AtomicBool = AtomicBool::new(false);
static CAT_EPOCH: AtomicU32 = AtomicU32::new(0);
static CAT_LINE_CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static SPEAKER_RATE: AtomicU32 = AtomicU32::new(0);
static SPEAKER_IDLE: AtomicBool = AtomicBool::new(true);
static ENGINE: Channel<CriticalSectionRawMutex, (u32, Engine), 1> = Channel::new();
static ENGINE_ACK: Channel<CriticalSectionRawMutex, (u32, Result<(), Error>), 1> = Channel::new();
static ENGINE_TICKET: AtomicU32 = AtomicU32::new(0);
static CAT_REQUESTS: Channel<CriticalSectionRawMutex, Command, 1> = Channel::new();
static CAT_REPLIES: Channel<CriticalSectionRawMutex, String<64>, 1> = Channel::new();
static UI_SETTINGS: Shared<Option<(Settings, Option<Settings>)>> = Mutex::new(RefCell::new(None));
static BATTERY_MV: AtomicU32 = AtomicU32::new(0);
static BATTERY_BARS: AtomicU32=AtomicU32::new(255);
static CHARGE_STATUS: AtomicU32 = AtomicU32::new(2);
static AUTO_ORIENTATION: AtomicU32 = AtomicU32::new(0);
// Non-halting bench diagnostics for the physical touch/IMU interfaces.
static IMU_ADDRESS: AtomicU32 = AtomicU32::new(0);
static IMU_SAMPLES: AtomicU32 = AtomicU32::new(0);
static IMU_ERRORS: AtomicU32 = AtomicU32::new(0);
static IMU_AXES: [AtomicI32; 3] = [const { AtomicI32::new(0) }; 3];
static TOUCH_REPORT: [AtomicU32; 8] = [const { AtomicU32::new(0) }; 8];
static TOUCH_POLLS: AtomicU32 = AtomicU32::new(0);
static TOUCH_EDGES: AtomicU32 = AtomicU32::new(0);
static TOUCH_PRESSES: AtomicU32 = AtomicU32::new(0);
static TOUCH_POLLED_PRESSES: AtomicU32 = AtomicU32::new(0);
static TOUCH_RELEASES: AtomicU32 = AtomicU32::new(0);
static TOUCH_ERRORS: AtomicU32 = AtomicU32::new(0);
static TOUCH_BUSY: AtomicU32 = AtomicU32::new(0);
static TOUCH_LAST_ACTIVE: AtomicU32 = AtomicU32::new(0);
static TOUCH_LAST_EDGE_MS: AtomicU32 = AtomicU32::new(0);
static PANEL_SCREEN: AtomicU32 = AtomicU32::new(0);
static PANEL_STAGE: AtomicU32 = AtomicU32::new(0);
static POWER_STANDBY_REQUEST: AtomicBool = AtomicBool::new(false);
static STANDBY: AtomicBool = AtomicBool::new(false);
static SEEK_ACTIVE: AtomicBool = AtomicBool::new(false);
static SEEK_CANCEL: Signal<CriticalSectionRawMutex, ()> = Signal::new();

fn stop_seek_from_touch() -> bool {
    if !SEEK_ACTIVE.swap(false, Ordering::AcqRel) {
        return false;
    }
    SEEK_CANCEL.signal(());
    true
}
static FM_SEEK_NOISE: AtomicU32 = AtomicU32::new(4000);
static FM_SEEK_DC: AtomicI32 = AtomicI32::new(2000);
static TOUCH_PANEL_RESET: AtomicBool = AtomicBool::new(false);
#[cfg(feature = "touch-trace")]
static TOUCH_DOTS: Shared<(u64, [Option<astra918_firmware::lionel_touch::Point>; 2])> =
    Mutex::new(RefCell::new((0, [None; 2])));
static TOUCH_PANEL_RESETS: AtomicU32 = AtomicU32::new(0);
static TOUCH_READY: AtomicBool = AtomicBool::new(false);
static TOUCH_IRQ: Signal<CriticalSectionRawMutex, u64> = Signal::new();
#[cfg(feature = "basic-receiver")]
static LCD_TOUCH_BUS: embassy_sync::mutex::Mutex<CriticalSectionRawMutex, ()> =
    embassy_sync::mutex::Mutex::new(());
static TOUCH_DROPPED: AtomicU32 = AtomicU32::new(0);
static TOUCH_EVENTS: Channel<
    CriticalSectionRawMutex,
    (u32, astra918_firmware::lionel_touch::Contact),
    128,
> = Channel::new();

#[derive(Clone, Copy)]
enum UiRequest {
    Edit(Edit),
    Seek(bool),
    QuickMute(bool),
    Save,
    Time(astra918_firmware::lionel_rtc::Action),
    Decoder(Option<DecoderKind>),
    DecoderPreset(astra918_firmware::lionel_presets::Preset),
    DrmStation(u32),
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    DrmScan(Option<u32>),
    RdsAf(u32),
    DecoderTime(u32, BroadcastClock),
}
// One-shot contact injection for SWD bench verification. Zero is idle.
// Bit 31 arms a tap, bit 30 requests press only, bit 29 release only.
// Bit 28 makes the point a motion report instead of a fresh press.
// Bit 27 includes the point when releasing.
// Bits 16..25 are native X and the low byte is native Y.
// This exercises the normal panel/receiver/autosave path without I2C spoofing.
#[unsafe(no_mangle)]
static LIONEL_BENCH_TOUCH: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
static SAVED_SEQUENCE: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
static SAVED_ROTATION: AtomicU32 = AtomicU32::new(u32::MAX);
static DURABLE_SETTINGS: Shared<Option<Settings>> = Mutex::new(RefCell::new(None));
static DRM_FAVORITES: Shared<(astra918_firmware::lionel_drm::Favorites, u32)> =
    Mutex::new(RefCell::new((astra918_firmware::lionel_drm::EMPTY_FAVORITES, 0)));
static SAVED_FAVORITES_REVISION: AtomicU32 = AtomicU32::new(0);

fn drm_favorites_dirty() -> bool {
    DRM_FAVORITES.lock(|data| data.borrow().1) != SAVED_FAVORITES_REVISION.load(Ordering::Acquire)
}
static SAVE_PENDING: Shared<Option<Settings>> = Mutex::new(RefCell::new(None));
static SAVE_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static STORAGE_BUSY: AtomicBool = AtomicBool::new(false);
static STORAGE_FAILED: AtomicBool = AtomicBool::new(false);
fn request_save(settings:Settings) {
    SAVE_PENDING.lock(|pending| *pending.borrow_mut()=Some(settings));
    STORAGE_FAILED.store(false,Ordering::Release);STORAGE_BUSY.store(true,Ordering::Release);SAVE_WAKE.signal(());
}
static UI_REQUESTS: Channel<CriticalSectionRawMutex, UiRequest, 1> = Channel::new();
static UI_REPLIES: Channel<CriticalSectionRawMutex, bool, 2> = Channel::new();

#[derive(Clone, Copy)]
enum UiCompletion {
    None,
    Decoder(Option<DecoderKind>),
    Preset,
    DrmStation,
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    DrmScan,
    RdsAf,
    Save,
    Redraw,
}

type PendingUi = heapless::Deque<UiCompletion, 2>;

fn post_ui_request(pending: &mut PendingUi, request: UiRequest, completion: UiCompletion) -> bool {
    if pending.is_full() || UI_REQUESTS.try_send(request).is_err() {
        return false;
    }
    let _ = pending.push_back(completion);
    true
}

fn post_touch_request(
    pending: &mut PendingUi,
    deferred: &mut Option<(UiRequest, UiCompletion)>,
    request: UiRequest,
    completion: UiCompletion,
) {
    if !post_ui_request(pending, request, completion) {
        debug_assert!(deferred.is_none());
        *deferred = Some((request, completion));
    }
}

fn reply_to_ui(accepted: bool) {
    // Each of the two outstanding requests reserves one reply slot. The
    // panel retires the reservation only after consuming the reply.
    let sent = UI_REPLIES.try_send(accepted).is_ok();
    debug_assert!(sent);
}

// Low 6 bits select the decoder; upper bits identify the stream generation.
// Queue sends are nonblocking: a slow decoder can never stall the receiver.
const DECODER_MASK: u32 = 63;
static DRM_CAPTURE: AtomicU32 = AtomicU32::new(0);
static DRM_VIEW_ACTIVE: AtomicBool = AtomicBool::new(false);
static DRM_SCANNING: AtomicBool = AtomicBool::new(false);
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
mod lionel_drm_scan;
#[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
mod lionel_drm_monitor;

fn drm_capture() -> Option<DecoderKind> {
    DecoderKind::from_code(DRM_CAPTURE.load(Ordering::Acquire))
}
static DECODER_COMMAND: AtomicU32 = AtomicU32::new(0);
// Retain only the channel type's minimum capacity in the basic build.
// No decoder runs or claims a workspace in that configuration.
const DECODER_AUDIO_CAPACITY: usize = if cfg!(feature = "basic-receiver") {
    1
} else if cfg!(feature = "drm-hf") {
    // Leave SRAM for the WSPR spectrogram even when DRM's hot code is linked.
    48
} else {
    64
};
const DECODER_RESULT_CAPACITY: usize = if cfg!(feature = "basic-receiver") {
    1
} else {
    8
};
const DECODER_CLOCK_CAPACITY: usize = if cfg!(feature = "basic-receiver") {
    1
} else {
    2
};
static DECODER_AUDIO: Channel<CriticalSectionRawMutex, AudioBlock, DECODER_AUDIO_CAPACITY> =
    Channel::new();
static DECODER_RESULTS: Channel<CriticalSectionRawMutex, DecoderResult, DECODER_RESULT_CAPACITY> =
    Channel::new();
#[cfg(not(feature = "basic-receiver"))]
struct CwExchange {
    bands: heapless::Deque<astra918_firmware::lionel_cw::Band, 3>,
    report: Option<astra918_firmware::lionel_cw::View>,
}
#[cfg(not(feature = "basic-receiver"))]
static CW_BANDS: Shared<Option<(u32, usize)>> = Mutex::new(RefCell::new(None));
#[cfg(not(feature = "basic-receiver"))]
static CW_DEMO_SECONDS: AtomicU32 = AtomicU32::new(0);
#[cfg(not(feature = "basic-receiver"))]
static RDS_REPORT: Signal<CriticalSectionRawMutex, (u32, u32, lionel_rds::Data, lionel_rds::Quality)> =
    Signal::new();

#[derive(Clone, Copy)]
enum BroadcastClock {
    Pulse(lionel_dcf77::DateTime, u64),
    Minute(lionel_rds::ClockSample),
    Rds(lionel_rds::ClockSample),
}

#[cfg(feature = "drm-hf")]
fn offer_drm_clock(
    generation: u32,
    previous: &mut Option<lionel_rds::ClockSample>,
    time: decdrm_embedded_core::mux::sdc::TimeAndDate,
    received_us: u64,
) {
    if let Some(clock) = lionel_rds::ClockSample::from_mjd(time.mjd, time.hour, time.minute, received_us)
        && previous.is_none_or(|old| !clock.same_minute(old))
    {
        if previous.is_some_and(|old| clock.follows(old)) {
            let _ = DECODER_CLOCK.try_send((generation, BroadcastClock::Minute(clock)));
        }
        *previous = Some(clock);
    }
}

static DECODER_CLOCK: Channel<
    CriticalSectionRawMutex,
    (u32, BroadcastClock),
    DECODER_CLOCK_CAPACITY,
> = Channel::new();
static DECODER_DROPPED: AtomicU32 = AtomicU32::new(0);
// A decode is counted once when its slot finishes, independent of history
// eviction, paging, queue retries and the antenna or band in use.
use astra918_firmware::lionel_decoder::{LastSlotCount, MAX_SLOT_MESSAGES, nominal_start_in_capture_ms, slot_stats};
static TIMED_LAST_COUNT: Shared<LastSlotCount> = Mutex::new(RefCell::new(LastSlotCount::new()));
// Wall time from a completed FT8 input window to delivery of its last result.
static FT8_ASSISTED_TOTAL: AtomicU32 = AtomicU32::new(0);
static FT8_DEEP_TOTAL: AtomicU32 = AtomicU32::new(0);
static FT8_MAX_STEP_US: AtomicU32 = AtomicU32::new(0);
static FT8_MAX_REPLAY_US: AtomicU32 = AtomicU32::new(0);
// Active decoder command (including its generation), or zero between searches.
static FT_SEARCH_COMMAND: AtomicU32 = AtomicU32::new(0);
static FT4_SEARCH_US: AtomicU32 = AtomicU32::new(0);
static FT2_SEARCH_US: AtomicU32 = AtomicU32::new(0);
static FT4_LATE_SLOTS: AtomicU32 = AtomicU32::new(0);
static FT2_LATE_SLOTS: AtomicU32 = AtomicU32::new(0);
static FT8_SEARCH_US: AtomicU32 = AtomicU32::new(0);
static FT8_LATE_SLOTS: AtomicU32 = AtomicU32::new(0);
static DECODER_PAGE: AtomicU32 = AtomicU32::new(0);
// 0 = waiting, 1 = RTC updated, 2 = update rejected/failed.
static DECODER_CLOCK_STATE: AtomicU32 = AtomicU32::new(0);
static DECODER_CORE_READY: AtomicBool = AtomicBool::new(false);
// Initialize this in static storage. A temporary 48 KiB Stack on core 0
// exceeds its guarded runtime stack before the receiver can start.
#[cfg(not(feature = "basic-receiver"))]
static CORE1_STACK: ConstStaticCell<embassy_rp::multicore::Stack<49152>> =
    ConstStaticCell::new(embassy_rp::multicore::Stack::new());

fn decoder_command(kind: Option<DecoderKind>) {
    DECODER_CLOCK_STATE.store(0, Ordering::Release);
    let code = if cfg!(feature = "basic-receiver") {
        0
    } else {
        kind.map_or(0, |v| v as u32)
    };
    let old = DECODER_COMMAND.load(Ordering::Acquire);
    let next = (old.wrapping_add(DECODER_MASK + 1) & !DECODER_MASK) | code;
    DECODER_COMMAND.store(next, Ordering::Release);
    cortex_m::asm::sev();
}

fn decoder_stream_boundary() {
    let old = DECODER_COMMAND.load(Ordering::Acquire);
    // RF and UTC changes have no bearing on the flash-backed waveform.
    if old & DECODER_MASK == DecoderKind::CwDemo as u32 {
        return;
    }
    decoder_command(DecoderKind::from_code(old & DECODER_MASK));
}

unsafe extern "C" {
    static mut __decoder_workspace_start: MaybeUninit<u64>;
    static __decoder_workspace_end: u8;
}

// Each decoder selection owns the arena until it stops. The LCD can borrow it
// between selections, keeping the transfer tile available during decoding.
static WORKSPACE_IN_USE: AtomicBool = AtomicBool::new(false);
#[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
static WORKSPACE_FRAME_VALID: AtomicBool = AtomicBool::new(false);

struct Workspace { end: usize }

impl Workspace {
    fn try_acquire() -> Option<Self> {
        Self::acquire(None)
    }

    fn acquire(kind: Option<DecoderKind>) -> Option<Self> {
        WORKSPACE_IN_USE.compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed).ok()?;
        #[cfg(feature = "drm-hf")]
        let end = lionel_drm_runtime::workspace_end(kind);
        #[cfg(not(feature = "drm-hf"))]
        let end = { let _ = kind; (&raw const __decoder_workspace_end).addr() };
        Some(Self { end })
    }

    fn words(&mut self) -> &mut [MaybeUninit<u64>] {
        let start = &raw mut __decoder_workspace_start;
        let end = self.end;
        let words = (end - start.addr()) / size_of::<MaybeUninit<u64>>();
        // SAFETY: The linker reserves aligned storage below the protected
        // core-0 stack. The guard owns these bytes beyond any DRM reserve.
        unsafe { core::slice::from_raw_parts_mut(start, words) }
    }

    fn decoder(&mut self) -> &mut [MaybeUninit<u64>] {
        #[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
        WORKSPACE_FRAME_VALID.store(false, Ordering::Relaxed);
        self.words()
    }

    #[cfg(not(feature = "basic-receiver"))]
    fn spectrum_buffers(&mut self, tile_bytes: usize, clear: bool) -> Option<(&mut [u8], &mut [u8])> {
        let tile_words = tile_bytes.div_ceil(size_of::<u64>());
        let history_bytes = astra918_firmware::lionel_spectrum::History::BYTES;
        let history_words = history_bytes.div_ceil(size_of::<u64>());
        let words = self.words().get_mut(..tile_words + history_words)?;
        let (tile, history) = words.split_at_mut(tile_words);
        tile.fill(MaybeUninit::new(0));
        if clear {
            history.fill(MaybeUninit::new(0));
        }
        // The lease excludes other workspace owners. The display initializes
        // the history on the first redraw of each spectrum visit/zoom epoch.
        Some(unsafe {
            (core::slice::from_raw_parts_mut(tile.as_mut_ptr().cast(), tile_bytes),
             core::slice::from_raw_parts_mut(history.as_mut_ptr().cast(), history_bytes))
        })
    }

    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    fn display_tile(&mut self, bytes: usize) -> Option<&mut [u8]> {
        let words = self.words().get_mut(..bytes.div_ceil(size_of::<u64>()))?;
        words.fill(MaybeUninit::new(0));
        // SAFETY: A live workspace lease owns these initialized bytes.
        Some(unsafe { core::slice::from_raw_parts_mut(words.as_mut_ptr().cast(), bytes) })
    }

    #[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
    fn lcd_frame(&mut self) -> Option<(&mut astra918_firmware::lionel_display::Frame, bool)> {
        use astra918_firmware::lionel_display::Frame;
        let words = self.words();
        if size_of_val(words) < size_of::<Frame>() {
            return None;
        }
        const _: () = {
            assert!(align_of::<Frame>() <= align_of::<u64>());
            assert!(size_of::<Frame>() <= 220_192); // Linker minimum in build.rs.
        };
        // SAFETY: The arena is exclusive, aligned, and large enough for Frame.
        let storage = unsafe { &mut *words.as_mut_ptr().cast::<MaybeUninit<Frame>>() };
        let valid = WORKSPACE_FRAME_VALID.load(Ordering::Relaxed);
        if !valid {
            Frame::initialize(storage);
            WORKSPACE_FRAME_VALID.store(true, Ordering::Relaxed);
        }
        // SAFETY: The frame was initialized above or by a previous LCD
        // borrower, with no decoder writes since then.
        Some((unsafe { storage.assume_init_mut() }, valid))
    }
}

impl Drop for Workspace {
    fn drop(&mut self) {
        WORKSPACE_IN_USE.store(false, Ordering::Release);
        // Wake core 1 if its decoder was selected during an LCD transfer.
        if DECODER_COMMAND.load(Ordering::Acquire) & DECODER_MASK != 0 {
            cortex_m::asm::sev();
        }
    }
}

#[cfg(not(feature = "basic-receiver"))]
fn with_cw_exchange<T>(generation: u32, access: impl FnOnce(&mut CwExchange) -> T) -> Option<T> {
    CW_BANDS.lock(|state| {
        let (active, address) = (*state.borrow())?;
        if active != generation {
            return None;
        }
        // Both cores take this lock before borrowing the initialized queue.
        // CwCapture retracts its address under the same lock before freeing it.
        Some(access(unsafe { &mut *(address as *mut CwExchange) }))
    })
}

#[cfg(not(feature = "basic-receiver"))]
struct CwCapture {
    _workspace: Workspace,
    generation: u32,
    front_end: usize,
}

#[cfg(not(feature = "basic-receiver"))]
impl CwCapture {
    fn new(generation: u32) -> Option<Self> {
        use astra918_firmware::lionel_cw::FrontEnd;
        const FFT_WORDS: usize = size_of::<FrontEnd>().div_ceil(size_of::<u64>());
        const QUEUE_WORDS: usize = size_of::<CwExchange>().div_ceil(size_of::<u64>());
        const _: () = assert!(align_of::<CwExchange>() <= align_of::<u64>());
        let mut workspace = Workspace::acquire(Some(DecoderKind::Cw))?;
        let words = workspace.decoder().get_mut(..FFT_WORDS + QUEUE_WORDS)?;
        let (fft, queue) = words.split_at_mut(FFT_WORDS);
        let front_end = FrontEnd::in_workspace(fft)? as *mut FrontEnd as usize;
        let queue = queue.as_mut_ptr().cast::<CwExchange>();
        // This deque lives in the same exclusive arena as the FFT. Publish
        // only its disjoint address after both objects are initialized.
        unsafe { queue.write(CwExchange { bands: heapless::Deque::new(), report: None }) };
        CW_BANDS.lock(|state| *state.borrow_mut() = Some((generation, queue as usize)));
        Some(Self { _workspace: workspace, generation, front_end })
    }

    fn front_end(&mut self) -> &mut astra918_firmware::lionel_cw::FrontEnd {
        // The capture task owns this part of the arena until its lease drops.
        unsafe { &mut *(self.front_end as *mut astra918_firmware::lionel_cw::FrontEnd) }
    }

    fn forward(&mut self, i: i16, q: i16, pitch: u16) {
        if let Some(band) = self.front_end().push(i, q, pitch) {
            if with_cw_exchange(self.generation, |exchange| exchange.bands.push_back(band).is_ok()).unwrap_or(false) {
                cortex_m::asm::sev();
            } else {
                DECODER_DROPPED.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

#[cfg(not(feature = "basic-receiver"))]
impl Drop for CwCapture {
    fn drop(&mut self) {
        CW_BANDS.lock(|state| *state.borrow_mut() = None);
    }
}

use astra918_firmware::lionel_decoder::{
    FT8_EXTENDED_HISTORY, FT8_EXTRA_HISTORY, FT8_SRAM_HISTORY, Ft8SearchWindow,
    ft4_deadline_us, ft4_handover_us,
};

struct TimedSession<'a> {
    decoder: TimedDecoder<'a>,
    history: TimedHistory<'a>,
    messages: heapless::Vec<lionel_ft8::Message, MAX_SLOT_MESSAGES>,
}

impl<'a> TimedSession<'a> {
    fn new(
        memory: &'a mut [MaybeUninit<u64>],
        kind: DecoderKind,
        external_state: Option<&'a mut [MaybeUninit<u64>]>,
        external_history: Option<&'a mut [MaybeUninit<u64>]>,
    ) -> Option<Self> {
        let mut history_words = kind.timed_history_words();
        if kind == DecoderKind::Ft8 && external_state.is_some() && external_history.is_none() {
            // Reserve the hot FT8 state first. A larger capture ring lets core 1
            // finish the previous slot while core 0 continues to deliver audio.
            let spare = memory.len().saturating_sub(lionel_ft8::Decoder::hot_words(lionel_ft8::FtMode::Ft8));
            history_words = history_words.max(spare.min(FT8_SRAM_HISTORY / size_of::<u64>()));
        }
        let (history, state) = match external_history {
            Some(history) => (history, memory),
            None => memory.split_at_mut_checked(history_words)?,
        };
        let split = kind.ft_mode().filter(|&mode| external_state.is_some()
            && state.len() >= lionel_ft8::Decoder::hot_words(mode));
        let decoder = if let Some(mode) = split {
            TimedDecoder::Ft(lionel_ft8::Decoder::split(mode, state, external_state?)?)
        } else {
            let state = external_state.unwrap_or(state);
            match kind {
                DecoderKind::Wspr => TimedDecoder::Wspr(lionel_wspr::Decoder::new(state)?),
                DecoderKind::Fst4w => TimedDecoder::Fst4w(lionel_fst4w::Decoder::new(state)?),
                DecoderKind::Js8 | DecoderKind::Js8Fast | DecoderKind::Js8Turbo | DecoderKind::Js8Slow =>
                    TimedDecoder::Js8(astra918_firmware::lionel_js8::Decoder::with_speed(state, kind)?),
                DecoderKind::Ft2 => TimedDecoder::Ft(lionel_ft8::Decoder::ft2(state)?),
                _ => TimedDecoder::Ft(lionel_ft8::Decoder::new(state, kind == DecoderKind::Ft4)?),
            }
        };
        history.fill(MaybeUninit::new(0));
        // SAFETY: The words above were initialized. Every i16 bit pattern is valid
        // and the word alignment also satisfies i16.
        let bytes = size_of_val(history);
        let history = unsafe {
            if kind == DecoderKind::Ft8 {
                TimedHistory::Ft8(core::slice::from_raw_parts_mut(history.as_mut_ptr().cast(), bytes))
            } else {
                TimedHistory::Linear(core::slice::from_raw_parts_mut(history.as_mut_ptr().cast(), bytes / size_of::<i16>()))
            }
        };
        Some(Self { decoder, history, messages: heapless::Vec::new() })
    }
}

// Only one of these states is constructed. Timed modes additionally borrow
// the same linker workspace that DRM and FreeDV use in their exclusive loops.
enum DecoderSession<'a> {
    Idle,
    Timed(TimedSession<'a>),
    TimePulse(lionel_dcf77::Decoder, Option<astra918_firmware::lionel_als162::PhasePulse>),
    Efr(lionel_dcf39::Decoder),
    Rtty(astra918_firmware::lionel_rtty::Decoder),
    Dsc(astra918_firmware::lionel_dsc::Decoder),
    Rds(lionel_rds::Decoder),
    Sitor(astra918_firmware::lionel_sitor::Decoder),
}

impl<'a> DecoderSession<'a> {
    fn new(
        workspace: &'a mut [MaybeUninit<u64>],
        kind: DecoderKind,
        external_state: Option<&'a mut [MaybeUninit<u64>]>,
        external_history: Option<&'a mut [MaybeUninit<u64>]>,
    ) -> Self {
        match kind {
            DecoderKind::Dcf77 => Self::TimePulse(Default::default(), None),
            DecoderKind::Als162 => Self::TimePulse(Default::default(), Some(Default::default())),
            _ if kind.is_efr() => Self::Efr(Default::default()),
            DecoderKind::Ddh47 | DecoderKind::Ddk2 | DecoderKind::Ddh7
            | DecoderKind::Ddk9 | DecoderKind::Ddh9 | DecoderKind::Ddh8 => {
                Self::Rtty(astra918_firmware::lionel_rtty::Decoder::new(kind.rtty_shift().unwrap()))
            }
            DecoderKind::Rds => Self::Rds(lionel_rds::Decoder::at_rate(240_000)),
            _ if kind.is_dsc() => Self::Dsc(Default::default()),
            DecoderKind::Sitor => Self::Sitor(Default::default()),
            _ if kind.slot_period_us().is_some() => {
                TimedSession::new(workspace, kind, external_state, external_history).map_or(Self::Idle, Self::Timed)
            }
            _ => Self::Idle,
        }
    }
}

enum TimedDecoder<'a> {
    Ft(lionel_ft8::Decoder<'a>),
    Wspr(lionel_wspr::Decoder<'a>),
    Fst4w(lionel_fst4w::Decoder<'a>),
    Js8(astra918_firmware::lionel_js8::Decoder<'a>),
}

impl TimedDecoder<'_> {
    fn reset(&mut self) {
        match self {
            Self::Ft(decoder) => decoder.reset(),
            Self::Wspr(decoder) => decoder.reset(),
            Self::Fst4w(decoder) => decoder.reset(),
            Self::Js8(decoder) => decoder.reset(),
        }
    }

    fn push(&mut self, sample: i16) -> bool {
        match self {
            Self::Ft(decoder) => decoder.push(sample),
            Self::Wspr(decoder) => decoder.push(sample),
            Self::Fst4w(decoder) => decoder.push(sample),
            Self::Js8(decoder) => decoder.push(sample),
        }
    }

    fn start_after_silence(&mut self, samples: u32) -> bool {
        match self {
            Self::Ft(decoder) => decoder.start_after_silence(samples),
            Self::Wspr(decoder) => decoder.start_after_silence(samples),
            _ => false,
        }
    }

    fn collect_messages(
        &mut self,
        slot: u64,
        active: impl FnMut() -> bool,
        messages: &mut heapless::Vec<lionel_ft8::Message, MAX_SLOT_MESSAGES>,
    ) {
        messages.clear();
        match self {
            Self::Ft(_) => unreachable!("FT decoders publish incrementally"),
            Self::Wspr(decoder) => messages.extend(decoder.decode(active)),
            Self::Fst4w(_) => unreachable!("FST4W search runs incrementally"),
            Self::Js8(decoder) => messages.extend(decoder.messages(slot, active)),
        }
    }
}

// Anchor each UTC second to the first RTC poll that observes its edge.
#[derive(Clone, Copy)]
struct UtcAnchor {
    second_of_day: u32,
    observed_us: u64,
    weekday: Option<u8>,
}

static DECODER_UTC: Shared<Option<UtcAnchor>> = Mutex::new(RefCell::new(None));

fn observe_decoder_utc(clock: Option<astra918_firmware::lionel_rtc::Reading>, reset: bool) {
    observe_decoder_utc_at(clock, reset, Instant::now().as_micros());
}

fn observe_decoder_utc_at(clock: Option<astra918_firmware::lionel_rtc::Reading>, reset: bool, now: u64) {
    let clock = clock.filter(|reading| reading.time.valid);
    DECODER_UTC.lock(|value| {
        let mut phase = value.borrow_mut();
        if let Some(reading) = clock {
            let time = reading.time;
            let second_of_day = u32::from(time.hour) * 3600 + u32::from(time.minute) * 60 + u32::from(time.second);
            let observed_us = phase.and_then(|old| {
                let elapsed = now.checked_sub(old.observed_us)? / 1_000_000;
                let predicted = (u64::from(old.second_of_day) + elapsed) % 86_400;
                (!reset && predicted == u64::from(second_of_day))
                    .then_some(old.observed_us + elapsed * 1_000_000)
            }).unwrap_or(now);
            *phase = Some(UtcAnchor { second_of_day, observed_us, weekday: reading.weekday });
        } else {
            *phase = None;
        }
    });
}

#[cfg(not(feature = "basic-receiver"))]
fn decoder_core() -> ! {
    lionel_flash::park::enable();
    DECODER_CORE_READY.store(true, Ordering::Release);
    loop {
        let command = DECODER_COMMAND.load(Ordering::Acquire);
        if let Some(kind) = DecoderKind::from_code(command & DECODER_MASK) {
            // Run the 2048-point FFT directly on the worker stack without
            // also reserving the ordinary decoder session's stack frame.
            if kind == DecoderKind::AudioSpectrum {
                lionel_spectrum_runtime::receive_audio(command);
                continue;
            }
            if kind == DecoderKind::Dpmr {
                receive_dpmr(command);
                continue;
            }
            if matches!(kind, DecoderKind::Cw | DecoderKind::CwDemo) {
                receive_cw(command);
                continue;
            }
            let needs_workspace = matches!(kind, DecoderKind::Mt63 | DecoderKind::Dmr) || kind.slot_period_us().is_some()
                || kind.is_freedv() || kind.uses_drm_iq();
            if !needs_workspace {
                decode_selection(&mut [], command, kind);
                continue;
            }
            if let Some(mut workspace) = Workspace::acquire(Some(kind)) {
                #[cfg(feature = "drm-hf")]
                if kind.uses_drm_iq() {
                    let started = lionel_drm_runtime::with_capture(command, workspace.decoder(), |memory| {
                        if kind.is_drm_hf() {
                            lionel_drm_runtime::receive(command, &DECODER_COMMAND, memory);
                        } else {
                            lionel_drm_runtime::receive_mode_e(command, &DECODER_COMMAND, &DECODER_DROPPED, memory);
                        }
                    });
                    if !started {
                        let mut result = DecoderResult::placeholder(command, kind);
                        result.text = String::try_from("DECODER MEMORY UNAVAILABLE").unwrap();
                        let _ = DECODER_RESULTS.try_send(result);
                        while command == DECODER_COMMAND.load(Ordering::Acquire) { cortex_m::asm::wfe(); }
                    }
                    continue;
                }
                #[cfg(feature = "freedv")]
                if kind.is_freedv() {
                    lionel_freedv_runtime::receive(workspace.decoder(), command, kind);
                    continue;
                }
                if kind == DecoderKind::Dmr {
                    lionel_dmr_runtime::receive(workspace.decoder(), command);
                } else if kind == DecoderKind::Mt63 {
                    receive_mt63(workspace.decoder(), command);
                } else {
                    decode_selection(workspace.decoder(), command, kind);
                }
                continue;
            }
        }
        // SIO interrupts still support the flash driver's pause/resume handshake.
        cortex_m::asm::wfe();
    }
}

#[cfg(not(feature = "basic-receiver"))]
#[inline(never)]
fn receive_cw(command: u32) {
    let mut storage = MaybeUninit::uninit();
    let tracker = astra918_firmware::lionel_cw::Tracker::initialize(&mut storage);
    while DECODER_COMMAND.load(Ordering::Acquire) == command {
        if let Some(band) = with_cw_exchange(command, |exchange| exchange.bands.pop_front()).flatten() {
            if tracker.push(&band) {
                let view = tracker.view();
                with_cw_exchange(command, |exchange| exchange.report = Some(view));
            }
        } else {
            cortex_m::asm::wfe();
        }
    }
}

#[cfg(not(feature = "basic-receiver"))]
#[inline(never)]
fn receive_dpmr(command: u32) {
    use astra918_firmware::lionel_dpmr::Decoder;
    let mut decoder = Decoder::default();
    let mut stream = StreamTracker::default();
    let mut previous = String::<96>::new();
    let mut next_report = Instant::now();
    while DECODER_COMMAND.load(Ordering::Acquire) == command {
        if let Ok(block) = DECODER_AUDIO.try_receive() {
            if block.generation != command { continue; }
            if !stream.accept(&block) { decoder = Decoder::default(); }
            if block.sample_rate == astra918_firmware::lionel_dmr::SAMPLE_RATE && block.mode == Mode::Nfm {
                for &sample in &block.samples[..usize::from(block.len)] { decoder.push(sample); }
            }
        } else {
            cortex_m::asm::wfe();
        }
        if Instant::now() >= next_report {
            let text = decoder.report();
            if text != previous && DECODER_RESULTS.try_send(DecoderResult {
                generation: command, kind: DecoderKind::Dpmr, page: 0, page_count: 1, text: text.clone()
            }).is_ok() { previous = text; }
            next_report = Instant::now() + Duration::from_millis(250);
        }
    }
}

#[cfg(not(feature = "basic-receiver"))]
#[inline(never)]
fn receive_mt63(memory: &mut [MaybeUninit<u64>], command: u32) {
    use core::fmt::Write;
    use astra918_firmware::lionel_mt63::Decoder;
    let settings = UI_SETTINGS.lock(|s| s.borrow().map(|s| s.0)).unwrap_or_default();
    let mut decoder = Decoder::new(memory, settings.mt63_width, settings.mt63_short);
    let mut text = heapless::Deque::<u8, 63>::new();
    let mut stream = StreamTracker::default();
    let mut changed = true;
    let mut next_report = Instant::now();
    let mut audio_mode = settings.mode;
    loop {
        if DECODER_COMMAND.load(Ordering::Acquire) != command { return; }
        if changed && Instant::now() >= next_report {
            let mut display = String::new();
            if decoder.is_none() {
                let _ = display.push_str("DECODER MEMORY UNAVAILABLE");
            } else if !matches!(audio_mode, Mode::Usb | Mode::Lsb | Mode::Nfm) {
                let _ = display.push_str("SELECT USB/LSB/NFM\nOR SETTINGS > BANDS");
            } else {
                let state = if decoder.as_ref().is_some_and(|d| d.locked) { "LOCK" } else { "SEARCH" };
                let interleave = if settings.mt63_short { 'S' } else { 'L' };
                let _ = writeln!(display, "{}{} {}", settings.mt63_width, interleave, state);
                for &ch in &text { let _ = display.push(char::from(ch)); }
            }
            if DECODER_RESULTS.try_send(DecoderResult {
                generation: command, kind: DecoderKind::Mt63, page: 0, page_count: 1, text: display,
            }).is_ok() { changed = false; }
            next_report = Instant::now() + Duration::from_millis(180);
        }
        let Ok(block) = DECODER_AUDIO.try_receive() else { cortex_m::asm::wfe(); continue; };
        if block.generation != command { continue; }
        changed |= audio_mode != block.mode;
        audio_mode = block.mode;
        if block.sample_rate != 12_000
            || !matches!(block.mode, Mode::Usb | Mode::Lsb | Mode::Nfm) { continue; }
        let Some(decoder) = &mut decoder else { continue; };
        let was_locked = decoder.locked;
        if !stream.accept(&block) { decoder.reset(); }
        for &sample in &block.samples[..usize::from(block.len)] {
            if let Some(ch) = decoder.push(sample) {
                let ch = match ch {
                    32..=126 => ch,
                    b'\r' | b'\n' if text.back() != Some(&b' ') => b' ',
                    _ => continue,
                };
                if text.is_full() { text.pop_front(); }
                let _ = text.push_back(ch);
                changed = true;
            }
        }
        changed |= was_locked != decoder.locked;
    }
}

#[cfg(not(feature = "basic-receiver"))]
#[inline(never)]
fn decode_selection(workspace: &mut [MaybeUninit<u64>], command: u32, kind: DecoderKind) {
    if kind == DecoderKind::Spectrum {
        lionel_spectrum_runtime::receive(command);
        return;
    }
    let mut announcement_pending = true;
    let mut stream = StreamTracker::default();
    let mut previous_minute: Option<u32> = None;
    let mut dcf_packets = 0u32;
    let mut last_dcf_time: Option<lionel_dcf77::DateTime> = None;
    let mut previous_efr: Option<(u32, u64)> = None;
    let mut efr_packets = 0u32;
    let mut last_efr_time: Option<lionel_dcf77::DateTime> = None;
    let mut rtty_changed = false;
    let mut last_page = u32::MAX;
    // Reserve FT4 history first. Counting an external ring against SRAM as
    // well can push the frequently scanned waterfall into slower PSRAM.
    #[cfg(feature = "drm-hf")]
    let ft4_history = if kind == DecoderKind::Ft4 {
        lionel_drm_runtime::allocate_timed_workspace(
            astra918_firmware::lionel_decoder::FT4_EXTENDED_HISTORY * size_of::<i16>() / size_of::<u64>())
    } else {
        None
    };
    #[cfg(feature = "drm-hf")]
    let local_history_words = if ft4_history.is_some() { 0 } else { kind.timed_history_words() };
    #[cfg(feature = "drm-hf")]
    let mut external = kind.timed_state_words()
        .filter(|&words| words + local_history_words > workspace.len())
        .and_then(|words| {
            let allocate = lionel_drm_runtime::allocate_timed_workspace;
            if let Some(mode) = kind.ft_mode()
                && workspace.len() >= local_history_words + lionel_ft8::Decoder::hot_words(mode) {
                let grid_words = lionel_ft8::Decoder::grid_words(mode);
                allocate(grid_words).or_else(|| {
                    // A fragmented PSRAM heap may still fit the spectrogram alone.
                    if kind == DecoderKind::Ft8 { allocate(grid_words / 2) } else { None }
                })
            } else { allocate(words) }
        });
    #[cfg(feature = "drm-hf")]
    let external_state = external.as_deref_mut();
    #[cfg(not(feature = "drm-hf"))]
    let external_state: Option<&mut [MaybeUninit<u64>]> = None;
    let external_bytes = external_state.as_ref().map_or(0, |state| size_of_val(*state));
    let workspace_bytes = size_of_val(workspace);
    // Only the active mode owns a history ring. FT4 uses linear i16
    // samples and falls back to one second in the shared SRAM arena.
    #[cfg(feature = "drm-hf")]
    let mut extended_history = match kind {
        DecoderKind::Ft8 => lionel_drm_runtime::allocate_timed_workspace(FT8_EXTRA_HISTORY / size_of::<u64>())
            .or_else(|| lionel_drm_runtime::allocate_timed_workspace(FT8_EXTENDED_HISTORY / size_of::<u64>())),
        DecoderKind::Ft4 => ft4_history,
        _ => None,
    };
    #[cfg(feature = "drm-hf")]
    let history = extended_history.as_deref_mut();
    #[cfg(not(feature = "drm-hf"))]
    let history = None;
    let mut session = DecoderSession::new(workspace, kind, external_state, history);
    if kind.slot_period_us().is_some() {
        defmt::info!(
            "timed decoder {} ready={} workspace={} PSRAM={}",
            kind.name(), matches!(session, DecoderSession::Timed(_)), workspace_bytes, external_bytes
        );
    }
    let mut timed_head = 0usize;
    let mut timed_len = 0usize;
    let mut replay_pending = 0usize;
    let mut timed_slot: Option<u64> = None;
    let mut timed_collecting = false;
    let mut timed_result_ready = false;
    let mut capture_nominal_ms = 0;
    let mut search_nominal_ms = 0;
    let mut ft_pending = false;
    #[cfg(feature = "drm-hf")]
    let mut extra: Option<lionel_ft8_extra::Search> = None;
    let mut primary_done = false;
    let mut fst_search_slot = None;
    let mut ft_search_started = Instant::now();
    let mut ft_deep_until_us = 0;
    let mut ft_extra_slot = false;
    let mut completed_slot = None;
    let mut history_slot = 0;
    let mut timed_wrong_mode = false;
    let scrolling_history = kind.uses_message_history();
    let join_current_slot = kind.uses_message_history();
    let mut ft8_tuning = 0u32;
    let live_count = kind.ft_mode().is_some();
    let publish_stats = |stats| {
        TIMED_LAST_COUNT.lock(|state| {
            if DECODER_COMMAND.load(Ordering::Acquire) == command {
                state.borrow_mut().update(kind, stats);
            }
        });
    };
    let mut next_history_message = 0;
    let mut last_report = 0u32;
    let mut rds_rate_window = None;
    let mut rds_rate = 0;
    let mut rds_clock = None;
    while command == DECODER_COMMAND.load(Ordering::Acquire) {
        let was_searching = ft_pending;
        if announcement_pending {
            announcement_pending = DECODER_RESULTS
                .try_send(DecoderResult::placeholder(command, kind))
                .is_err();
        }
        if let DecoderSession::Timed(timed) = &mut session {
            let previous_messages = timed.messages.len();
            if let Some(slot) = fst_search_slot
                && let TimedDecoder::Fst4w(decoder) = &mut timed.decoder
                && decoder.poll(&mut timed.messages)
            {
                completed_slot = Some(slot);
                fst_search_slot = None;
            }
            if ft_pending && let TimedDecoder::Ft(decoder) = &mut timed.decoder {
                let step_started = Instant::now();
                #[cfg(feature = "drm-hf")]
                if let Some(search) = &mut extra {
                    search.service(decoder, primary_done);
                    search.drain_into(&mut timed.messages);
                }
                let expired = kind == DecoderKind::Ft4 && step_started.as_micros() >= ft_deep_until_us;
                let result = if primary_done || expired { core::task::Poll::Ready(None) }
                    else { decoder.poll_message_with_depth(step_started.as_micros() < ft_deep_until_us) };
                if kind == DecoderKind::Ft8 {
                    FT8_MAX_STEP_US.fetch_max(step_started.elapsed().as_micros() as u32, Ordering::Relaxed);
                }
                match result {
                    core::task::Poll::Ready(Some(message)) => {
                        #[cfg(feature = "drm-hf")]
                        if let Some(search) = &mut extra { search.seed(decoder); }
                        if !timed.messages.iter().any(|m| m.text == message.text) {
                            let _ = timed.messages.push(message);
                        }
                    }
                    core::task::Poll::Ready(None) => {
                        primary_done = true;
                        #[cfg(feature = "drm-hf")]
                        let waiting = extra.as_ref().is_some_and(|search| !search.done() && step_started.as_micros() < ft_deep_until_us);
                        #[cfg(not(feature = "drm-hf"))]
                        let waiting = false;
                        if !waiting {
                            #[cfg(feature = "drm-hf")]
                            if let Some(search) = extra.take() {
                                search.drain_into(&mut timed.messages);
                            }
                            if kind == DecoderKind::Ft8 {
                                FT8_ASSISTED_TOTAL.fetch_add(decoder.assisted_messages(), Ordering::Relaxed);
                                FT8_DEEP_TOTAL.fetch_add(decoder.deep_messages(), Ordering::Relaxed);
                                FT8_SEARCH_US.store(ft_search_started.elapsed().as_micros() as u32, Ordering::Relaxed);
                            } else if kind == DecoderKind::Ft4 {
                                FT4_SEARCH_US.store(ft_search_started.elapsed().as_micros() as u32, Ordering::Relaxed);
                            } else if kind == DecoderKind::Ft2 {
                                FT2_SEARCH_US.store(ft_search_started.elapsed().as_micros() as u32, Ordering::Relaxed);
                            }
                            ft_pending = false;
                            completed_slot = timed_slot;
                        }
                    }
                    core::task::Poll::Pending => {}
                }
            }
            if completed_slot.is_some() || (live_count && timed.messages.len() != previous_messages) {
                publish_stats(slot_stats(timed.messages.iter().filter_map(|m| m.start_ms), search_nominal_ms));
            }
            if let Some(slot) = completed_slot.take() {
                history_slot = slot;
                defmt::debug!("timed {} slot={} decoded={}", kind.name(), slot, timed.messages.len());
                timed_result_ready = true;
                if !live_count { next_history_message = 0; }
                last_page = u32::MAX;
            }
        }
        if scrolling_history && (timed_result_ready || (live_count && ft_pending))
            && let DecoderSession::Timed(TimedSession { messages, .. }) = &session
        {
            // Retry when the small result channel fills. Each line is appended once.
            // FT searches append verified results during the search. Publish an empty
            // result only after the search closes, and retry a full channel.
            let available = messages.len().max(usize::from(timed_result_ready));
            while next_history_message < available {
                let result = if messages.is_empty() {
                    DecoderResult {
                        generation: command, kind, page: 0, page_count: 1,
                        text: lionel_ft8::format_page(messages, 0),
                    }
                } else {
                    DecoderResult::received_message(command, kind, history_slot, &messages[next_history_message])
                };
                if DECODER_RESULTS.try_send(result).is_err() {
                    break;
                }
                next_history_message += 1;
            }
        }
        // A missing block is a stream discontinuity: reset the selected decoder.
        while let Ok(block) = DECODER_AUDIO.try_receive() {
            if command != DECODER_COMMAND.load(Ordering::Acquire) {
                break;
            }
            if block.generation != command {
                continue;
            }
            let continuous = stream.accept(&block);
            if let DecoderSession::TimePulse(dcf, phase) = &mut session
                && block.mode == if phase.is_some() { Mode::Nfm } else { Mode::Am }
                && block.sample_rate == 12_000
            {
                if !continuous {
                    *dcf = lionel_dcf77::Decoder::default();
                    if let Some(phase) = phase {
                        *phase = Default::default();
                    }
                    previous_minute = None;
                }
                for sample in &block.samples[..usize::from(block.len)] {
                    let envelope = phase.as_mut().map_or(*sample, |phase| phase.envelope(*sample));
                    if let Some(utc) = dcf.push(envelope) {
                        dcf_packets = dcf_packets.saturating_add(1);
                        last_dcf_time = Some(utc);
                        let current_minute = utc.minute_number();
                        if current_minute.is_some()
                            && previous_minute.and_then(|m| m.checked_add(1)) == current_minute
                        {
                            let _ = DECODER_CLOCK.try_send((command, BroadcastClock::Pulse(utc, block.capture_read_us)));
                        }
                        previous_minute = current_minute;
                    }
                }
                if block.sample_index.wrapping_sub(last_report) >= 12_000 {
                    use core::fmt::Write;
                    last_report = block.sample_index;
                    let mut text = String::new();
                    let _ = write!(
                        text,
                        "{}\nPACKETS {}\nBITS {}/59 ERR {}",
                        match DECODER_CLOCK_STATE.load(Ordering::Acquire) {
                            1 => "CLOCK SET",
                            2 => "CLOCK ERROR",
                            _ if dcf.synchronized() => "RECEIVING",
                            _ => "SEARCHING",
                        },
                        dcf_packets,
                        dcf.bit_count(),
                        dcf.errors
                    );
                    if let Some(utc) = last_dcf_time {
                        let _ = write!(text, "\n{:02}:{:02} UTC", utc.hour, utc.minute);
                    }
                    let _ = DECODER_RESULTS.try_send(DecoderResult {
                        generation: command,
                        kind,
                        page: 0,
                        page_count: 1,
                        text,
                    });
                }
            } else if let DecoderSession::Efr(efr) = &mut session
                && block.mode == Mode::Usb
                && block.sample_rate == 12_000
            {
                if !continuous {
                    *efr = lionel_dcf39::Decoder::default();
                    previous_efr = None;
                }
                let mut new_time = None;
                for sample in &block.samples[..usize::from(block.len)] {
                    if let Some(frame) = efr.push(*sample) {
                        efr_packets = efr_packets.saturating_add(1);
                        new_time = frame.utc().or(new_time);
                    }
                }
                if let Some(utc) = new_time {
                    last_efr_time = Some(utc);
                    let stamp = utc.minute_number().map(|m| m * 60 + u32::from(utc.second));
                    if let (Some(now), Some((previous, previous_at))) = (stamp, previous_efr) {
                        let elapsed = block.capture_read_us.saturating_sub(previous_at) / 1_000_000;
                        let seconds = now.saturating_sub(previous);
                        if (1..=120).contains(&seconds) && u64::from(seconds).abs_diff(elapsed) <= 2
                        {
                            let _ = DECODER_CLOCK.try_send((command, BroadcastClock::Pulse(utc, block.capture_read_us)));
                        }
                    }
                    if let Some(stamp) = stamp {
                        previous_efr = Some((stamp, block.capture_read_us));
                    }
                }
                if new_time.is_some() || block.sample_index.wrapping_sub(last_report) >= 12_000 {
                    use core::fmt::Write;
                    last_report = block.sample_index;
                    let mut text = String::new();
                    let _ = write!(
                        text,
                        "{}\nPACKETS {}\nUART {} FRAME {}",
                        match DECODER_CLOCK_STATE.load(Ordering::Acquire) {
                            1 => "CLOCK SET",
                            2 => "CLOCK ERROR",
                            _ if efr_packets > 0 => "RECEIVING",
                            _ => "SEARCHING",
                        },
                        efr_packets,
                        efr.framing_errors,
                        efr.frame_errors
                    );
                    if let Some(utc) = last_efr_time {
                        let _ = write!(
                            text,
                            "\n{:02}:{:02}:{:02} UTC",
                            utc.hour, utc.minute, utc.second
                        );
                    }
                    let _ = DECODER_RESULTS.try_send(DecoderResult {
                        generation: command,
                        kind,
                        page: 0,
                        page_count: 1,
                        text,
                    });
                }
            } else if let DecoderSession::Rtty(rtty) = &mut session
                && block.mode == Mode::Usb && block.sample_rate == 12_000
            {
                if !continuous {
                    *rtty = astra918_firmware::lionel_rtty::Decoder::new(kind.rtty_shift().unwrap());
                    rtty_changed = false;
                }
                for &sample in &block.samples[..usize::from(block.len)] {
                    rtty_changed |= rtty.push(sample);
                }
                if rtty_changed && block.sample_index.wrapping_sub(last_report) >= 2400
                    && DECODER_RESULTS.try_send(DecoderResult {
                        generation: command, kind, page: 0, page_count: 1, text: rtty.text(),
                    }).is_ok()
                {
                    last_report = block.sample_index;
                    rtty_changed = false;
                }
            } else if let DecoderSession::Dsc(dsc) = &mut session
                && block.mode == Mode::Usb
                && block.sample_rate == astra918_firmware::lionel_dsc::SAMPLE_RATE
            {
                if !continuous {
                    *dsc = Default::default();
                }
                for &sample in &block.samples[..usize::from(block.len)] {
                    if let Some(call) = dsc.push(sample) {
                        let _ = DECODER_RESULTS.try_send(DecoderResult {
                            generation: command, kind, page: 0, page_count: 1, text: call.text(),
                        });
                    }
                }
            } else if let Some(period_us) = kind.slot_period_us() {
                let DecoderSession::Timed(TimedSession {
                    decoder,
                    history: timed_history,
                    messages: timed_messages,
                }) = &mut session
                else {
                    if !timed_wrong_mode {
                        let mut text = String::new();
                        let _ = text.push_str("DECODER MEMORY UNAVAILABLE");
                        timed_wrong_mode = DECODER_RESULTS
                            .try_send(DecoderResult {
                                generation: command,
                                kind,
                                page: 0,
                                page_count: 1,
                                text,
                            })
                            .is_ok();
                    }
                    continue;
                };
                if matches!(kind, DecoderKind::Ft8 | DecoderKind::Ft4) && let TimedDecoder::Ft(ft) = decoder {
                    let tuning = block.frequency_hz | (u32::from(block.mode == Mode::Lsb) << 31);
                    if ft8_tuning != tuning {
                        #[cfg(feature = "drm-hf")] { extra = None; }
                        ft.set_slot_context(0, 0);
                        ft8_tuning = tuning;
                        timed_slot = None;
                        timed_head = 0;
                        timed_len = 0;
                        replay_pending = 0;
                        ft_pending = false;
                    }
                }
                if !continuous {
                    timed_head = 0;
                    timed_len = 0;
                    replay_pending = 0;
                    if !join_current_slot {
                        timed_slot = None;
                    }
                    timed_collecting = false;
                }
                let usb_only = !kind.timed_audio_allows_lsb();
                if !matches!(block.mode, Mode::Usb | Mode::Lsb)
                    || block.sample_rate != 12_000
                    || (usb_only && block.mode != Mode::Usb)
                {
                    if !timed_wrong_mode {
                        timed_wrong_mode = true;
                        let mut text = String::new();
                        let _ = text.push_str(if usb_only {
                            "SELECT USB MODE"
                        } else {
                            "SELECT USB OR LSB"
                        });
                        let _ = DECODER_RESULTS.try_send(DecoderResult {
                            generation: command,
                            kind,
                            page: 0,
                            page_count: 1,
                            text,
                        });
                    }
                    continue;
                }
                let wanted = DECODER_PAGE.load(Ordering::Acquire);
                if !scrolling_history && wanted != last_page && timed_result_ready {
                    let pages = lionel_ft8::page_count(&timed_messages);
                    let page = if wanted < u32::from(pages) {
                        wanted as u8
                    } else {
                        0
                    };
                    let text = lionel_ft8::format_page(&timed_messages, page);
                    if DECODER_RESULTS
                        .try_send(DecoderResult {
                            generation: command,
                            kind,
                            page,
                            page_count: pages,
                            text,
                        })
                        .is_ok()
                    {
                        last_page = wanted;
                    }
                }
                let phase = DECODER_UTC.lock(|v| *v.borrow());
                let slot = phase.and_then(|anchor| {
                    kind.utc_slot_position(anchor.second_of_day, anchor.observed_us, block.capture_read_us)
                });
                if slot.is_none() {
                    if !timed_wrong_mode {
                        timed_wrong_mode = true;
                        let mut text = String::new();
                        let _ = text.push_str("SET UTC CLOCK FIRST");
                        let _ = DECODER_RESULTS.try_send(DecoderResult {
                            generation: command,
                            kind,
                            page: 0,
                            page_count: 1,
                            text,
                        });
                    }
                } else {
                    timed_wrong_mode = false;
                }
                if slot.is_none() {
                    timed_slot = None;
                    timed_collecting = false;
                    replay_pending = 0;
                }
                if let Some((slot, phase_us)) = slot {
                    let slots_per_day = 86_400_000_000 / period_us;
                    let next_slot = |old| (old + 1) % slots_per_day;
                    // An RTC phase update may briefly put a queued sample back
                    // in the preceding slot near an edge. Keep the active slot.
                    // Let FEC finish across a slot boundary while the ring
                    // retains the new slot's companded audio.
                    // Preserve one second of pre-roll when the larger ring is
                    // available. The two-second SRAM layout retains its original
                    // deadline and can pad the earliest part of the pre-roll.
                    let grace_us = match kind {
                        DecoderKind::Ft8 => Ft8SearchWindow::new(timed_history.len(), ft_extra_slot).handover_phase_us,
                        DecoderKind::Ft4 => ft4_handover_us(timed_history.len()),
                        DecoderKind::Ft2 => 1_000_000,
                        _ => 0,
                    };
                    let finishing_previous = ft_pending && timed_slot.map(next_slot) == Some(slot)
                        && phase_us < grace_us;
                    if timed_slot != Some(slot) && timed_slot != Some(next_slot(slot)) && !finishing_previous {
                        // Give the new slot priority if a very late UTC correction
                        // shortens the time left for processing the previous one.
                        if ft_pending {
                            if kind == DecoderKind::Ft8 {
                                FT8_LATE_SLOTS.fetch_add(1, Ordering::Relaxed);
                            } else if kind == DecoderKind::Ft4 {
                                FT4_LATE_SLOTS.fetch_add(1, Ordering::Relaxed);
                            } else if kind == DecoderKind::Ft2 {
                                FT2_LATE_SLOTS.fetch_add(1, Ordering::Relaxed);
                            }
                            completed_slot = timed_slot;
                            #[cfg(feature = "drm-hf")] { extra = None; }
                            ft_pending = false;
                        }
                        fst_search_slot = None;
                        let was_tracking = timed_slot.is_some();
                        timed_slot = Some(slot);
                        if kind == DecoderKind::Ft4 && let TimedDecoder::Ft(ft) = decoder {
                            ft.set_slot_context(slot as u32, ft8_tuning);
                        }
                        if kind == DecoderKind::Ft8 && let TimedDecoder::Ft(ft) = decoder {
                            ft.set_slot_context(slot as u32, ft8_tuning);
                            ft.set_capture_depth(UI_SETTINGS.lock(|s| s.borrow().is_some_and(|s| s.0.ft8_depth.uses_deep())));
                        }
                        replay_pending = 0;
                        let (missing, replay) = timed_replay_samples(phase_us, timed_len);
                        let reset_with_history = was_tracking && !matches!(kind, DecoderKind::Ft8 | DecoderKind::Ft4 | DecoderKind::Ft2)
                            && timed_len == TIMED_HISTORY_SAMPLES;
                        capture_nominal_ms = nominal_start_in_capture_ms(kind, phase_us,
                            if reset_with_history { replay } else { missing + replay });
                        timed_collecting = if reset_with_history {
                            decoder.reset();
                            true
                        } else if join_current_slot {
                            let started = decoder.start_after_silence(missing as u32);
                            defmt::info!("timed {} slot={} padding_samples={} receiving={}",
                                kind.name(), slot, missing, started);
                            started
                        } else {
                            false
                        };
                        if timed_collecting {
                            // RTC reads are not aligned to the second. The prior
                            // second covers the possible observation delay.
                            if matches!(kind, DecoderKind::Ft8 | DecoderKind::Ft4 | DecoderKind::Ft2) {
                                replay_pending = replay;
                            } else {
                                let oldest = (timed_head + timed_history.len() - replay) % timed_history.len();
                                for k in 0..replay {
                                    decoder.push(timed_history.read((oldest + k) % timed_history.len()));
                                }
                            }
                        }
                        if !timed_result_ready && (timed_collecting || join_current_slot) {
                            let mut text = String::new();
                            let _ = text.push_str(if timed_collecting { "RECEIVING" } else { "NEXT CYCLE" });
                            let _ = DECODER_RESULTS.try_send(DecoderResult {
                                generation: command,
                                kind,
                                page: 0,
                                page_count: 1,
                                text,
                            });
                        }
                    }
                }
                // Catch up in short slices. Incoming PCM stays in the same ring
                // until the historical samples ahead of it have been consumed.
                let mut filled_in_replay = false;
                #[cfg(feature = "drm-hf")]
                let mut buffered_tail = 0;
                if timed_collecting && replay_pending != 0 {
                    let started = Instant::now();
                    let mut pos = (timed_head + timed_history.len() - replay_pending) % timed_history.len();
                    // Finish the backlog promptly after the longer Extra search.
                    let batch = if ft_extra_slot && timed_history.len() >= FT8_EXTRA_HISTORY {
                        768
                    } else {
                        512
                    };
                    for _ in 0..replay_pending.min(batch) {
                        replay_pending -= 1;
                        if decoder.push(timed_history.read(pos)) {
                            filled_in_replay = true;
                            #[cfg(feature = "drm-hf")]
                            { buffered_tail = replay_pending; }
                            replay_pending = 0;
                            break;
                        }
                        pos += 1;
                        if pos == timed_history.len() { pos = 0; }
                    }
                    if kind == DecoderKind::Ft8 {
                        FT8_MAX_REPLAY_US.fetch_max(started.elapsed().as_micros() as u32, Ordering::Relaxed);
                    }
                }
                let mut search_after_block = false;
                for sample in &block.samples[..usize::from(block.len)] {
                    #[cfg(feature = "drm-hf")]
                    if let Some(search) = &mut extra
                        && let TimedDecoder::Ft(ft) = decoder
                    {
                        search.push_tail(ft, *sample);
                    }
                    timed_history.append(&mut timed_head, &mut timed_len, *sample);
                    if timed_collecting && replay_pending != 0 {
                        replay_pending += 1;
                        continue;
                    }
                    if timed_collecting && (filled_in_replay || decoder.push(*sample)) {
                        search_nominal_ms = capture_nominal_ms;
                        timed_collecting = false;
                        if matches!(decoder, TimedDecoder::Ft(_)) {
                            timed_messages.clear();
                            publish_stats(Default::default());
                            next_history_message = 0;
                            history_slot = timed_slot.unwrap_or(0);
                            timed_result_ready = false;
                            // Bound optional work by the available audio history.
                            ft_deep_until_us = 0;
                            ft_extra_slot = false;
                            if kind == DecoderKind::Ft4 && let Some((capture_slot, phase_us)) = slot {
                                ft_deep_until_us = ft4_deadline_us(timed_history.len(), block.capture_read_us,
                                    phase_us, timed_slot == Some(capture_slot));
                            }
                            if kind == DecoderKind::Ft8 && UI_SETTINGS.lock(|s| s.borrow().is_some_and(|s| s.0.ft8_depth.uses_deep()))
                                && let Some((capture_slot, phase_us)) = slot {
                                ft_extra_slot = UI_SETTINGS.lock(|s| s.borrow().is_some_and(|s| s.0.ft8_depth == astra918_firmware::lionel::Ft8Depth::Extra));
                                let window = Ft8SearchWindow::new(timed_history.len(), ft_extra_slot);
                                ft_deep_until_us = window.deadline(Instant::now().as_micros(),
                                    block.capture_read_us, phase_us, timed_slot == Some(capture_slot));
                            }
                            #[cfg(feature = "drm-hf")]
                            {
                                extra = None;
                                if kind == DecoderKind::Ft8 && ft_deep_until_us > Instant::now().as_micros()
                                    && ft_extra_slot
                                    && let (TimedDecoder::Ft(ft), Some(slot)) = (&*decoder, timed_slot) {
                                    extra = lionel_ft8_extra::Search::start(
                                        ft, command, slot as u32, ft8_tuning, ft_deep_until_us,
                                    );
                                    if filled_in_replay && let Some(search) = &mut extra
                                        && let TimedDecoder::Ft(ft) = decoder
                                    {
                                        // Catch-up completed before the current sample.
                                        // Include the remaining historical audio and
                                        // the current sample in chronological order.
                                        let len = timed_history.len();
                                        let start = (timed_head + len - buffered_tail - 1) % len;
                                        for offset in 0..=buffered_tail {
                                            if !search.needs_tail() { break; }
                                            let extension = timed_history.read((start + offset) % len);
                                            search.push_tail(ft, extension);
                                        }
                                    }
                                }
                            }
                            primary_done = false;
                            ft_search_started = Instant::now();
                            ft_pending = true;
                        } else if matches!(decoder, TimedDecoder::Fst4w(_)) {
                            timed_messages.clear();
                            timed_result_ready = false;
                            fst_search_slot = timed_slot;
                        } else {
                            search_after_block = true;
                        }
                    }
                }
                if search_after_block {
                    // Finish the current block first so the pre-roll stays in
                    // sample order. WSPR and JS8 search synchronously and can
                    // outlast the 256 ms input queue. Drain it between candidates
                    // while the completed spectrogram is still in use.
                    decoder.collect_messages(
                        timed_slot.unwrap_or(0),
                        || {
                            while DECODER_COMMAND.load(Ordering::Acquire) == command {
                                let Ok(next) = DECODER_AUDIO.try_receive() else { return true };
                                if next.generation != command { return false; }
                                if !stream.accept(&next) {
                                    timed_head = 0;
                                    timed_len = 0;
                                }
                                for &sample in &next.samples[..usize::from(next.len)] {
                                    timed_history.append(&mut timed_head, &mut timed_len, sample);
                                }
                            }
                            false
                        },
                        timed_messages,
                    );
                    completed_slot = timed_slot;
                }
            } else if let DecoderSession::Sitor(sitor) = &mut session {
                if !continuous {
                    *sitor = astra918_firmware::lionel_sitor::Decoder::default();
                    last_page = u32::MAX;
                }
                if block.mode == Mode::Usb && block.sample_rate == 12_000 {
                    let page = DECODER_PAGE.load(Ordering::Acquire);
                    let mut updated = false;
                    for &sample in &block.samples[..usize::from(block.len)] {
                        updated |= sitor.push(sample);
                    }
                    if (page != last_page || updated)
                        && DECODER_RESULTS
                            .try_send(DecoderResult {
                                generation: command,
                                kind,
                                page: (page as u8).min(sitor.page_count() - 1),
                                page_count: sitor.page_count(),
                                text: sitor.page(page as u8),
                            })
                            .is_ok()
                    {
                        last_page = page;
                    }
                } else if last_report == 0 {
                    let _ = DECODER_RESULTS.try_send(DecoderResult {
                        generation: command,
                        kind,
                        page: 0,
                        page_count: 1,
                        text: String::try_from("SELECT A PRESET OR USB MODE").unwrap(),
                    });
                    last_report = 1;
                }
            } else if let DecoderSession::Rds(rds) = &mut session {
                if block.mode == Mode::Wfm && block.sample_rate == 240_000 {
                    if !continuous {
                        rds.reset_stream();
                    }
                    let mut station = rds.data.pi;
                    let samples = &block.samples[..usize::from(block.len)];
                    for (offset, &sample) in samples.iter().enumerate() {
                        if rds.push(sample) {
                            if station != rds.data.pi {
                                station = rds.data.pi;
                                rds_clock = None;
                            }
                            if let Some(clock) = lionel_rds::ClockSample::from_group(
                                rds.data.last_words, lionel_rds::minute_edge_us(block.capture_read_us, samples.len() - 1 - offset),
                            ) && rds_clock.is_none_or(|previous| !clock.same_minute(previous))
                            {
                                if rds_clock.is_some_and(|previous| clock.follows(previous)) {
                                    let _ = DECODER_CLOCK.try_send((command, BroadcastClock::Rds(clock)));
                                }
                                rds_clock = Some(clock);
                            }
                        }
                    }
                    let count = rds.data.groups;
                    let (since, previous) = *rds_rate_window.get_or_insert((block.sample_index, 0u32));
                    let elapsed = block.sample_index.wrapping_sub(since);
                    if elapsed >= 240_000 {
                        rds_rate = (u64::from(count.saturating_sub(previous)) * 2_400_000 / u64::from(elapsed)) as u16;
                        rds_rate_window = Some((block.sample_index, count));
                        defmt::info!("RDS snapshot: groups={} pi={:x} ps={=[u8]} pty={} af={} rt={=[u8]} rt_groups={} rate10={} age_ms={}",
                            count, rds.data.pi, &rds.data.ps[..], rds.data.pty,
                            rds.data.af_len, rds.data.radio_text(),
                            rds.data.group_counts[4] + rds.data.group_counts[5], rds_rate, rds.age_ms());
                    }
                    if last_report == 0 || block.sample_index.wrapping_sub(last_report) >= 60_000
                    {
                        last_report = block.sample_index.max(1);
                        let quality = lionel_rds::Quality {
                            age_ms: rds.age_ms(), groups_per_second_tenths: rds_rate,
                            stereo: rds.stereo(), programme_present: rds.programme_present(),
                        };
                        RDS_REPORT.signal((command, block.frequency_hz, rds.data, quality));
                    }
                }
            }
        }
        if was_searching != ft_pending {
            FT_SEARCH_COMMAND.store(if ft_pending { command } else { 0 }, Ordering::Release);
        }
        if (!ft_pending || primary_done) && fst_search_slot.is_none() && completed_slot.is_none() {
            cortex_m::asm::wfe();
        }
    }
    FT_SEARCH_COMMAND.store(0, Ordering::Release);
}

fn audio_active(active: bool) {
    USB_AUDIO_PACKET_MS.store(0, Ordering::Release);
    ACTIVE.store(active, Ordering::Release);
    AUDIO.lock(|q| q.borrow_mut().clear());
    AUDIO_CHANGED.signal(());
}

fn usb_audio_receiving() -> bool {
    let last = USB_AUDIO_PACKET_MS.load(Ordering::Acquire);
    let now = Instant::now().as_millis() as u32;
    ACTIVE.load(Ordering::Acquire) && last != 0 && now.wrapping_sub(last) < 100
}

fn request_usb_boot() {
    USB_BOOT_PENDING.store(true, Ordering::Release);
    USB_BOOT.signal(());
}

#[embassy_executor::task]
async fn usb_boot_task() {
    USB_BOOT.wait().await;
    // Allow the CDC status stage to finish and the speaker task to shut down PA/DMA.
    Timer::after_millis(150).await;
    embassy_rp::rom_data::reset_to_usb_boot(0, 0);
}

fn cat_line_changed() {
    CAT_EPOCH.fetch_add(1, Ordering::AcqRel);
    CAT_LINE_CHANGED.signal(());
}

#[embassy_executor::task]
async fn usb_task(mut peripheral: embassy_rp::Peri<'static, USB>, serial: Option<&'static str>) {
    #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
    {
        let mut storage_mode = lionel_usb_drive::USB_MODE.receiver().unwrap();
        loop {
            if storage_mode.get().await {
                lionel_usb_drive::serve(peripheral.reborrow(), serial, storage_mode.get_and(|active| !*active)).await;
            } else {
                composite_usb(peripheral.reborrow(), serial, storage_mode.get_and(|active| *active)).await;
            }
            // Give hosts time to remove the old interfaces before connecting.
            Timer::after_millis(250).await;
        }
    }
    #[cfg(not(all(feature = "usb-drive", not(feature = "basic-receiver"))))]
    composite_usb(peripheral.reborrow(), serial, core::future::pending()).await;
}

async fn composite_usb(peripheral: embassy_rp::Peri<'_, USB>, serial: Option<&str>,
    stop: impl core::future::Future<Output = bool>,
) {
    use embassy_futures::join::join3;
    let driver = usb::Driver::new(peripheral, Irqs);
    let mut config = Config::new(lionel_usb_identity::VID, lionel_usb_identity::PID);
    config.device_class = 0xef;
    config.device_sub_class = 2;
    config.device_protocol = 1;
    config.manufacturer = Some("Lionel receiver");
    config.product = Some("Lionel Audio CAT");
    config.serial_number = serial;
    config.max_power = 100;
    let (mut config_buf, mut bos, mut msos, mut control) = ([0; 512], [0; 256], [0; 256], [0; 64]);
    let mut audio_control = usb_audio::Control::new();
    let mut cat_line;
    let mut cdc_state = State::new();
    let mut builder = Builder::new(
        driver, config, &mut config_buf, &mut bos, &mut msos, &mut control,
    );
    let (audio, streaming_interface) =
        usb_audio::microphone(&mut builder, &mut audio_control);
    // CDC is allocated immediately after the audio streaming interface.
    cat_line = lionel_cat_usb::CatLineObserver::new(
        streaming_interface.checked_add(1).unwrap(),
    );
    builder.handler(&mut cat_line);
    let cdc = CdcAcmClass::new(&mut builder, &mut cdc_state, 64);
    let mut device = builder.build();
    CAT_REPLIES.clear();
    select(stop, join3(run_composite_usb(&mut device), audio_task(audio), cat_task(cdc))).await;
    detach_usb(&mut device).await;
    audio_active(false);
    cat_line_changed();
}

async fn detach_usb<'d>(device: &mut embassy_usb::UsbDevice<'d, UsbDriver<'d>>) {
    use embassy_rp::{interrupt::InterruptExt, pac};
    embassy_rp::interrupt::USBCTRL_IRQ.disable();
    // RP USB's driver-level disable leaves the pull-up connected.
    pac::USB.sie_ctrl().modify(|w| w.set_pullup_en(false));
    device.disable().await;
    USB_EPOCH.fetch_add(1, Ordering::AcqRel);
}

async fn run_composite_usb<'d>(device: &mut embassy_usb::UsbDevice<'d, UsbDriver<'d>>) {
    #[cfg(not(feature = "drm-hf-audio"))]
    device.run().await;
    #[cfg(feature = "drm-hf-audio")]
    {
        use embassy_rp::{interrupt::InterruptExt, pac};
        let mut offline = USB_OFFLINE.receiver().unwrap();
        let irq = embassy_rp::interrupt::USBCTRL_IRQ;
        loop {
            select(offline.get_and(|paused| *paused), device.run()).await;
            detach_usb(device).await;
            defmt::info!("USB disconnected for DRM playback");
            offline.get_and(|paused| !*paused).await;
            pac::USB.sie_ctrl().modify(|w| w.set_pullup_en(true));
            irq.unpend();
            // SAFETY: The USB task owns the driver, whose handler was
            // installed by Driver::new before the initial connection.
            unsafe { irq.enable() };
            defmt::info!("USB reconnected after DRM playback");
        }
    }
}

/// Cumulative, nonblocking RTT diagnostics for board qualification.
#[embassy_executor::task]
async fn diagnostics_task() {
    let mut previous_dsp_us = DSP_BLOCK_US_TOTAL.load(Ordering::Relaxed);
    let mut previous_time = Instant::now();
    loop {
        Timer::after_secs(10).await;
        let now = Instant::now();
        let total_dsp_us = DSP_BLOCK_US_TOTAL.load(Ordering::Relaxed);
        let slice_permille = astra918_firmware::lionel_diagnostics::slice_fraction_permille(
            previous_dsp_us,
            total_dsp_us,
            (now - previous_time).as_micros(),
        )
        .unwrap_or(0);
        previous_dsp_us = total_dsp_us;
        previous_time = now;
        let axes = IMU_AXES.each_ref().map(|axis| axis.load(Ordering::Relaxed));
        let raw = TOUCH_REPORT
            .each_ref()
            .map(|word| word.load(Ordering::Relaxed));
        defmt::info!(
            "UI stats: imu_addr={} imu_axes={} imu_samples={} imu_errors={} auto_view={} screen={} stage={} touch_polls={} releases={} errors={} touch_raw={:x} touch_dropped={}",
            IMU_ADDRESS.load(Ordering::Relaxed),
            axes,
            IMU_SAMPLES.load(Ordering::Relaxed),
            IMU_ERRORS.load(Ordering::Relaxed),
            AUTO_ORIENTATION.load(Ordering::Relaxed),
            PANEL_SCREEN.load(Ordering::Relaxed),
            PANEL_STAGE.load(Ordering::Relaxed),
            TOUCH_POLLS.load(Ordering::Relaxed),
            TOUCH_RELEASES.load(Ordering::Relaxed),
            TOUCH_ERRORS.load(Ordering::Relaxed),
            raw,
            TOUCH_DROPPED.load(Ordering::Relaxed),
        );
        let (speaker_fill, speaker_under, speaker_over) = SPEAKER.lock(|q| {
            let q = q.borrow();
            (q.len(), q.underruns, q.overruns)
        });
        let (usb_under, usb_over) = AUDIO.lock(|q| {
            let q = q.borrow();
            (q.underruns, q.overruns)
        });
        defmt::info!(
            "rx stats: iq_blocks={} iq_faults={} max_iq_backlog={} max_dsp_block_us={} dsp_slice_wall_permille={} max_lcd_strip_us={} max_lcd_frame_us={} lcd_faults={} ft8_search_us={} ft8_late_slots={} ft8_deep_total={}",
            IQ_BLOCKS.load(Ordering::Relaxed),
            IQ_FAULTS.load(Ordering::Relaxed),
            IQ_BACKLOG_MAX.load(Ordering::Relaxed),
            DSP_BLOCK_US_MAX.load(Ordering::Relaxed),
            slice_permille,
            LCD_STRIP_US_MAX.load(Ordering::Relaxed),
            LCD_FRAME_US_MAX.load(Ordering::Relaxed),
            LCD_FAULTS.load(Ordering::Relaxed),
            FT8_SEARCH_US.load(Ordering::Relaxed),
            FT8_LATE_SLOTS.load(Ordering::Relaxed),
            FT8_DEEP_TOTAL.load(Ordering::Relaxed),
        );
        let active = DecoderKind::from_code(DECODER_COMMAND.load(Ordering::Relaxed) & DECODER_MASK);
        if matches!(active, Some(DecoderKind::Ft4 | DecoderKind::Ft2)) {
            defmt::info!(
                "four-tone timing: ft4_search_us={} ft4_late_slots={} ft2_search_us={} ft2_late_slots={}",
                FT4_SEARCH_US.load(Ordering::Relaxed), FT4_LATE_SLOTS.load(Ordering::Relaxed),
                FT2_SEARCH_US.load(Ordering::Relaxed), FT2_LATE_SLOTS.load(Ordering::Relaxed),
            );
        }
        defmt::info!(
            "audio stats: speaker_fill={} speaker_under={} speaker_over={} correction_ppm={} dma_stalls={} pio_stalls={} usb_under={} usb_over={} speaker_full_scale={} usb_full_scale={}",
            speaker_fill,
            speaker_under,
            speaker_over,
            SPEAKER_CORRECTION_PPM.load(Ordering::Relaxed),
            SPEAKER_DMA_STALLS.load(Ordering::Relaxed),
            SPEAKER_PIO_STALLS.load(Ordering::Relaxed),
            usb_under,
            usb_over,
            SPEAKER_FULL_SCALE.load(Ordering::Relaxed),
            USB_FULL_SCALE.load(Ordering::Relaxed)
        );
    }
}

#[embassy_executor::task]
async fn power_task(mut hold: Output<'static>, button: Input<'static>) {
    use astra918_firmware::lionel_power::{Action, Button};
    let mut key = Button::default();
    let mut release_latch = false;
    loop {
        Timer::after_millis(10).await;
        if let Some(action) = key.update(Instant::now().as_micros(), button.is_low(),
            STANDBY.load(Ordering::Acquire))
        {
            match action {
                Action::Standby => {
                    POWER_STANDBY_REQUEST.store(true, Ordering::Release);
                    release_latch = true;
                }
                Action::Wake => {
                    // Re-latch the battery before asking control to resume.
                    hold.set_high(); release_latch = false;
                    POWER_STANDBY_REQUEST.store(false, Ordering::Release);
                }
            }
        }
        if release_latch && STANDBY.load(Ordering::Acquire) {
            // Battery-only hardware powers off after the key is released.
            // USB keeps VSYS alive for the logo; removing USB then powers
            // down immediately, without software cable detection.
            hold.set_low(); release_latch = false;
        }
    }
}

#[embassy_executor::task]
async fn battery_task(
    mut adc: adc::Adc<'static, adc::Blocking>,
    mut channel: adc::Channel<'static>,
    charge: Input<'static>,
) {
    let mut gauge=astra918_firmware::lionel_battery::Gauge::default();
    loop {
        let charging=charge.is_low();
        let mut sum=0_u32;let mut count=0;
        for _ in 0..8 {
            if let Ok(raw)=adc.blocking_read(&mut channel) {sum+=u32::from(raw);count+=1;}
        }
        if count>0 {
            let mv=(sum*9900/(4095*count)) as u16;
            if let Some(bars)=gauge.observe(Instant::now().as_millis(),mv,charging) {
                BATTERY_MV.store(u32::from(mv),Ordering::Relaxed);
                BATTERY_BARS.store(u32::from(bars),Ordering::Relaxed);
            }
        }
        // STAT is not a general USB-presence input; full and unplugged are inactive.
        CHARGE_STATUS.store(u32::from(charging),Ordering::Relaxed);
        Timer::after_secs(2).await;
    }
}

async fn audio_task(mut output: AudioIn<'_>) {
    let mut queued = false;
    #[cfg(feature = "drm-hf-audio")]
    let mut offline = USB_OFFLINE.receiver().unwrap();
    loop {
        #[cfg(feature = "drm-hf-audio")]
        offline.get_and(|paused| !*paused).await;
        output.wait_enabled().await;
        if !ACTIVE.load(Ordering::Acquire) {
            queued = false;
            Timer::after_millis(1).await;
            continue;
        }
        let mut packet = [0; MAX_PACKET_BYTES];
        let count = if READY.load(Ordering::Acquire) {
            // Establish the narrowband reserve before the user opens a decoder.
            // Increasing it on FT8 entry is too late for the first display redraw.
            let narrow = SPEAKER_RATE.load(Ordering::Acquire) == 12_000;
            AUDIO.lock(|q| q.borrow_mut().packet_for_capture(&mut packet, narrow))
        } else {
            24
        };
        // The endpoint waits until the previous packet has been taken. Keep
        // this packet until then. Suspend, reset and interface changes signal
        // AUDIO_CHANGED and invalidate any old packet.
        match select(AUDIO_CHANGED.wait(), output.write(&packet[..count])).await {
            Either::First(()) => queued = false,
            Either::Second(Ok(())) => {
                // The RP USB driver waits for the previous buffer to be
                // returned by the controller before another write succeeds.
                if queued {
                    USB_AUDIO_PACKET_MS.store(Instant::now().as_millis() as u32, Ordering::Release);
                }
                queued = true;
            }
            Either::Second(Err(_)) => queued = false,
        }
    }
}

async fn cat_task<'d>(mut cdc: CdcAcmClass<'d, UsbDriver<'d>>) {
    #[cfg(feature = "drm-hf-audio")]
    let mut offline = USB_OFFLINE.receiver().unwrap();
    loop {
        #[cfg(feature = "drm-hf-audio")]
        offline.get_and(|paused| !*paused).await;
        cdc.wait_connection().await;
        let mut parser = Parser::default();
        let epoch = USB_EPOCH.load(Ordering::Acquire);
        let mut cat_epoch = CAT_EPOCH.load(Ordering::Acquire);
        loop {
            if epoch != USB_EPOCH.load(Ordering::Acquire) {
                break;
            }
            let mut packet = [0; 64];
            let count =
                match with_timeout(Duration::from_secs(1), cdc.read_packet(&mut packet)).await {
                    Ok(Ok(n)) => n,
                    Ok(Err(_)) => break,
                    Err(_) => {
                        parser.expire();
                        continue;
                    }
                };
            if epoch != USB_EPOCH.load(Ordering::Acquire) {
                break;
            }
            let current_cat_epoch = CAT_EPOCH.load(Ordering::Acquire);
            if current_cat_epoch != cat_epoch {
                parser.reset();
                cat_epoch = current_cat_epoch;
            }
            for byte in &packet[..count] {
                if let Some(command) = parser.push(*byte) {
                    let response = match command {
                        Ok(Command::Screenshot) => {
                            if !lionel_screenshot::stream(&mut cdc).await { break; }
                            continue;
                        }
                        Ok(Command::TouchStatus) => {
                            use core::fmt::Write;
                            let mut result = String::<64>::new();
                            let _ = write!(result, "ZZTP{:08X}{:08X}{:08X}{:08X}{:08X}{:08X}{:08X};",
                                TOUCH_EDGES.load(Ordering::Relaxed), TOUCH_POLLS.load(Ordering::Relaxed),
                                TOUCH_PRESSES.load(Ordering::Relaxed), TOUCH_POLLED_PRESSES.load(Ordering::Relaxed),
                                TOUCH_RELEASES.load(Ordering::Relaxed), TOUCH_ERRORS.load(Ordering::Relaxed),
                                TOUCH_DROPPED.load(Ordering::Relaxed));
                            result
                        }
                        Ok(command) => {
                            CAT_REQUESTS.send(command).await;
                            CAT_REPLIES.receive().await
                        }
                        Err(_) => String::try_from("?;").unwrap(),
                    };
                    if epoch != USB_EPOCH.load(Ordering::Acquire)
                        || cat_epoch != CAT_EPOCH.load(Ordering::Acquire)
                    {
                        break;
                    }
                    if !response.is_empty() {
                        CAT_LINE_CHANGED.reset();
                        if cat_epoch != CAT_EPOCH.load(Ordering::Acquire)
                            || !matches!(
                                select(
                                    CAT_LINE_CHANGED.wait(),
                                    with_timeout(
                                        Duration::from_millis(100),
                                        cdc.write_packet(response.as_bytes())
                                    )
                                )
                                .await,
                                Either::Second(Ok(Ok(())))
                            )
                        {
                            break;
                        }
                    }
                }
            }
        }
    }
}

/// Keep Waveshare's rising-edge report interrupt armed during I2C reads.
#[embassy_executor::task]
async fn touch_irq_task(mut ready: Input<'static>) {
    loop {
        ready.wait_for_rising_edge().await;
        if TOUCH_READY.load(Ordering::Acquire) {
            let now = Instant::now();
            TOUCH_EDGES.fetch_add(1, Ordering::Relaxed);
            TOUCH_LAST_EDGE_MS.store(now.as_millis() as u32, Ordering::Relaxed);
            TOUCH_IRQ.signal(now.as_micros());
        }
    }
}

/// Read complete reports independently of the display task.
#[embassy_executor::task]
async fn touch_task(mut bus: touch_bus::Bus) {
    use astra918_firmware::lionel_touch::{self, Contact};
    let mut previous = Contact::Released;
    let mut touch = lionel_touch::SingleTouch::default();
    let mut consume_until_release = false;
    let mut next_panel_reset = 0;
    loop {
        if !TOUCH_READY.load(Ordering::Acquire) {
            touch = lionel_touch::SingleTouch::default();
            previous = Contact::Released;
            consume_until_release = false;
            TOUCH_LAST_ACTIVE.store(0, Ordering::Relaxed);
            TOUCH_IRQ.reset();
            Timer::after_millis(5).await;
            continue;
        }
        // Prefer the report edge, but check for a new report even when idle.
        // Otherwise one lost interrupt can hide the entire beginning of a tap.
        let wake = select(TOUCH_IRQ.wait(), Timer::after_millis(16)).await;
        let mut edge_at = match wake {
            Either::First(stamp) => Some(stamp),
            Either::Second(()) => None,
        };
        if !TOUCH_READY.load(Ordering::Acquire) {
            continue;
        }
        let report = {
            #[cfg(feature = "basic-receiver")]
            let _bus = LCD_TOUCH_BUS.lock().await;
            if !TOUCH_READY.load(Ordering::Acquire) {
                continue;
            }
            edge_at = TOUCH_IRQ.try_take().or(edge_at);
            let mut report = with_timeout(Duration::from_millis(20), lionel_touch::read_report(&mut bus)).await;
            if edge_at.is_some() && !matches!(&report, Ok(Ok(data)) if lionel_touch::decode(data) != Contact::Invalid) {
                Timer::after_millis(2).await;
                edge_at = TOUCH_IRQ.try_take().or(edge_at);
                report = with_timeout(Duration::from_millis(20), lionel_touch::read_report(&mut bus)).await;
            }
            report
        };
        let now = Instant::now().as_micros();
        use astra918_firmware::lionel_ui::Screen;
        let showing = PANEL_SCREEN.load(Ordering::Relaxed);
        let button_menu = [Screen::Mode, Screen::More, Screen::MoreNext, Screen::Settings,
            Screen::SettingsMore].iter().any(|&s| s as u32 == showing);
        let contacts = match report {
            Ok(Ok(report)) => {
                #[cfg(feature = "touch-trace")]
                {
                    let points = lionel_touch::reported_points(&report);
                    if points[0].is_some() {
                        TOUCH_DOTS.lock(|p| *p.borrow_mut() = (now, points));
                    }
                }
                let was_active = touch.active();
                let contacts = touch.contacts_for_menu(Some(&report), edge_at, now, button_menu);
                if now >= next_panel_reset && touch.needs_panel_reset(now) {
                    // The LCD and capacitive sensor share a controller. Leave its
                    // reset pin and the subsequent repaint to the display owner.
                    next_panel_reset = now + 60_000_000;
                    #[cfg(feature = "touch-trace")]
                    defmt::info!("touch recovery: repeated contacts us={=u64}", now);
                    TOUCH_READY.store(false, Ordering::Release);
                    TOUCH_PANEL_RESET.store(true, Ordering::Release);
                    continue;
                }
                if edge_at.is_some() || was_active || !contacts.is_empty() {
                    defmt::info!(
                    "touch I2C: read_us={=u64} irq_us={=u64} raw={=[u8]:x}",
                    now, edge_at.unwrap_or(0), &report[..14],
                    );
                }
                for (word, bytes) in TOUCH_REPORT.iter().zip(report.chunks(4)) {
                    let mut padded = [0; 4];
                    padded[..bytes.len()].copy_from_slice(bytes);
                    word.store(u32::from_le_bytes(padded), Ordering::Relaxed);
                }
                TOUCH_POLLS.fetch_add(1, Ordering::Relaxed);
                if lionel_touch::no_new_report(&report) {
                    TOUCH_BUSY.fetch_add(1, Ordering::Relaxed);
                }
                contacts
            }
            _ => {
                TOUCH_ERRORS.fetch_add(1, Ordering::Relaxed);
                defmt::info!("touch I2C error: read_us={=u64} irq_us={=u64}", now, edge_at.unwrap_or(0));
                touch.contacts_for_menu(None, edge_at, now, button_menu)
            }
        };
        for (stamp, contact) in contacts {
            if matches!(contact, Contact::Pressed(_)) {
                TOUCH_PRESSES.fetch_add(1, Ordering::Relaxed);
                if edge_at.is_none() {
                    TOUCH_POLLED_PRESSES.fetch_add(1, Ordering::Relaxed);
                }
            } else if matches!(contact, Contact::Released | Contact::Lifted(_)) {
                TOUCH_RELEASES.fetch_add(1, Ordering::Relaxed);
            }
            let active_at = if matches!(contact, Contact::Pressed(_) | Contact::Single(_)) {
                now as u32
            } else {
                0
            };
            TOUCH_LAST_ACTIVE.store(active_at, Ordering::Relaxed);
            if matches!(contact, Contact::Pressed(_)) && stop_seek_from_touch() {
                #[cfg(feature = "touch-trace")]
                defmt::info!("touch consumed: cancel seek us={=u64}", stamp);
                // Consume the stop tap before the LCD task sees it. A final
                // retune already sent to the CMX918 may finish, but none starts
                // once the control task observes the cancellation.
                consume_until_release = true;
                continue;
            }
            if consume_until_release {
                if contact.is_release() || contact == Contact::Invalid {
                    consume_until_release = false;
                }
                continue;
            }
            // Repeated stationary reports need not fill the gesture queue while
            // the foreground draws. Preserve every move and every state change.
            if contact == previous && !matches!(contact,Contact::Pressed(_)) {
                continue;
            }
            // Keep room for transitions if a long redraw has queued many moves.
            if matches!(contact, Contact::Single(_)) && TOUCH_EVENTS.len() >= 124 {
                continue;
            }
            if core::mem::discriminant(&contact) != core::mem::discriminant(&previous) {
                defmt::info!("touch transition: {}", defmt::Debug2Format(&contact));
            }
            previous = contact;
            if TOUCH_EVENTS.try_send((stamp as u32, contact)).is_err() {
                // Discard the incomplete gesture, retaining a cancellation before
                // the latest report so an overflow cannot activate a stale key.
                TOUCH_DROPPED.fetch_add(1, Ordering::Relaxed);
                defmt::info!("touch queue overflow: event_us={=u64}", stamp);
                TOUCH_EVENTS.clear();
                let _ = TOUCH_EVENTS.try_send((stamp as u32, Contact::Invalid));
                let _ = TOUCH_EVENTS.try_send((stamp as u32, contact));
            }
        }
    }
}

#[embassy_executor::task]
async fn panel_task(mut display: lcd::Display, device_info: DeviceInfo) {
    use astra918_firmware::{
        lionel_touch::{Contact, Tracker},
        lionel_ui::{Panel, ReceiverStatus, Screen, receiver_status},
    };
    let mut panel = Panel::default();
    panel.device_info = device_info;
    #[cfg(feature = "drm-hf")]
    {
        panel.drm_available = device_info
            .psram_bytes
            .is_some_and(|bytes| bytes >= lionel_drm_runtime::MIN_PSRAM_BYTES);
    }
    let mut tracker = Tracker::default();
    let mut hold = astra918_firmware::lionel_tuning::Hold::default();
    let mut tuning_action_fired = false;
    let mut audio_hold = astra918_firmware::lionel_tuning::AudioHold::default();
    let mut live_level_painted=(u8::MAX,Instant::now());
    let mut displayed = None;
    let mut presented = astra918_firmware::lionel_touch::PresentedView::default();
    let mut observed: Option<Settings> = None;
    let mut save_at = Instant::now() + Duration::from_secs(5);
    let mut touch_quiet_at = Instant::now();
    let mut was_down = false;
    let mut dirty = true;
    let mut press_rows: Option<core::ops::Range<usize>> = None;
    #[cfg(feature = "touch-trace")]
    let mut next_dot_frame = Instant::now();
    let mut tuning_feedback = false;
    let mut shown_status = None;
    let mut shown_clock = None;
    let mut shown_schedule_time = None;
    let mut status_at = Instant::now();
    let mut selected_decoder = None;
    let mut counted_decoder = None;
    let mut ft8_history_changed = false;
    let mut ft8_history_painted = Instant::now();
    let mut ready_decoder = None;
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    let mut scan: Option<lionel_drm_scan::Scan> = None;
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    let mut start_scan = false;
    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
    let mut schedule_open = false;
    let mut pending_ui = PendingUi::new();
    let mut deferred_touch = None;
    #[cfg(not(feature = "basic-receiver"))]
    let mut shown_cycle = (0, false);
    let mut display_ready = false;
    for attempt in 1..=2 {
        if !display.initialize_checked().await {
            continue;
        }
        let startup = loop {
            if let Some((settings, _)) = UI_SETTINGS.lock(|v| *v.borrow()) {
                break settings;
            }
            Timer::after_millis(10).await;
        };
        panel.screen = Screen::Splash;
        display_ready = display
            .redraw(&panel, &startup, 0, false, ReceiverStatus::Starting, None)
            .await;
        if display_ready {
            // Refresh while dark so the controller has settled before the
            // first image becomes visible.
            Timer::after_millis(35).await;
            display_ready = display
                .redraw(&panel, &startup, 0, false, ReceiverStatus::Starting, None)
                .await;
            if !display_ready {
                continue;
            }
            display.set_brightness(startup.brightness.max(35));
            PANEL_SCREEN.store(Screen::Splash as u32, Ordering::Relaxed);
            defmt::info!("Lionel startup logo ready before backlight on, attempt {}", attempt);
            Timer::after_millis(1500).await;
            break;
        }
    }
    panel.screen = Screen::Home;
    TOUCH_READY.store(display_ready, Ordering::Release);
    let mut display_retry_at = Instant::now() + Duration::from_secs(2);
    #[cfg(not(feature = "basic-receiver"))]
    let mut rds_generation = 0;
    #[cfg(not(feature = "basic-receiver"))]
    let mut rds_report_at = Instant::now();
    #[cfg(not(feature = "basic-receiver"))]
    let mut displayed_radio_text = None;
    #[cfg(feature = "drm-hf")]
    let mut drm_status_at = Instant::now();
    'panel: loop {
        dirty |= lionel_screenshot::pending();
        if TOUCH_PANEL_RESET.swap(false, Ordering::AcqRel) {
            TOUCH_PANEL_RESETS.fetch_add(1, Ordering::Relaxed);
            defmt::warn!("touch controller persistent two-point chatter; reinitializing panel");
            tracker.cancel(&mut panel);
            hold.observe(Instant::now().as_micros(), None);
            audio_hold.observe(Instant::now().as_micros(), false);
            was_down = false;
            tuning_action_fired = false;
            press_rows = None;
            TOUCH_EVENTS.clear();
            presented.clear();
            display_ready = false;
            display_retry_at = Instant::now();
        }
        if !display_ready && Instant::now() >= display_retry_at {
            presented.clear();
            TOUCH_READY.store(false, Ordering::Release);
            display_ready = display.initialize_checked().await;
            TOUCH_READY.store(display_ready, Ordering::Release);
            display_retry_at = Instant::now() + Duration::from_secs(2);
            dirty = true;
        }
        if STANDBY.load(Ordering::Acquire) {
            presented.clear();
            TOUCH_READY.store(false, Ordering::Release);
            tracker.cancel(&mut panel);
            hold.observe(Instant::now().as_micros(), None);
            was_down = false;
            TOUCH_EVENTS.clear();
            deferred_touch = None;
            panel.screen = astra918_firmware::lionel_ui::Screen::Splash;
            PANEL_SCREEN.store(panel.screen as u32, Ordering::Relaxed);
            PANEL_STAGE.store(5, Ordering::Relaxed);
            if dirty || displayed.is_some() {
                if let Some((settings, _)) = UI_SETTINGS.lock(|s| *s.borrow()) {
                    display_ready = display.redraw(&panel, &settings, 0, false,
                        ReceiverStatus::Starting, None).await;
                    if display_ready { display.set_brightness(settings.brightness.max(35)); }
                }
                dirty = false; displayed = None;
            }
            Timer::after_millis(50).await;
            continue;
        }
        if panel.screen == astra918_firmware::lionel_ui::Screen::Splash {
            panel.screen = Screen::Home;
            panel.decoder = None; selected_decoder = None;
            tracker = Tracker::default();
            dirty = true;
            TOUCH_EVENTS.clear();
            TOUCH_READY.store(display_ready, Ordering::Release);
        }
        PANEL_STAGE.store(1, Ordering::Relaxed);
        while let Ok(accepted) = UI_REPLIES.try_receive() {
            let Some(completion) = pending_ui.pop_front() else { break };
            match completion {
                UiCompletion::None => {}
                UiCompletion::Redraw => dirty = true,
                UiCompletion::Save if !accepted => {
                    panel.save_completed(false);
                    dirty |= matches!(panel.screen, Screen::Settings | Screen::SettingsMore);
                }
                UiCompletion::Save => {}
                UiCompletion::Preset if panel.screen == Screen::DecoderPresets => {
                    panel.preset_completed(accepted);
                    dirty = true;
                }
                UiCompletion::Preset => {}
                UiCompletion::RdsAf => {
                    panel.rds_af_completed(accepted);
                    dirty |= panel.screen == Screen::RdsDetails;
                }
                UiCompletion::DrmStation => {
                    let shown = matches!(panel.screen, Screen::DrmStations | Screen::DrmScan);
                    panel.drm_station_completed(accepted);
                    dirty |= shown;
                }
                #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
                UiCompletion::DrmScan => {
                    if let Some(scan) = &mut scan { scan.completed(accepted); }
                }
                UiCompletion::Decoder(requested) => {
                    let desired = panel.active_decoder();
                    if accepted {
                        selected_decoder = requested;
                        ready_decoder = requested.filter(|kind| *kind != DecoderKind::Eczas225);
                    } else if requested.is_none() && desired.is_none() && selected_decoder.is_some() {
                        // Keep autosave suspended until restoration can be retried.
                        panel.screen = if selected_decoder == Some(DecoderKind::CwDemo) {
                            Screen::CwDemo
                        } else if selected_decoder == Some(DecoderKind::Spectrum) {
                            Screen::Spectrum
                        } else if selected_decoder == Some(DecoderKind::AudioSpectrum) {
                            Screen::AudioSpectrum
                        } else if selected_decoder.is_some_and(DecoderKind::uses_drm_iq) {
                            Screen::Drm
                        } else if selected_decoder.and_then(DecoderKind::station_frequency).is_some() {
                            Screen::StationDecoder
                        } else {
                            Screen::Decoder
                        };
                        panel.decoder = selected_decoder;
                        if selected_decoder.is_some_and(DecoderKind::uses_drm_iq) {
                            panel.drm.lock = astra918_firmware::lionel_drm::Lock::Fault;
                        }
                        panel.decoder_text.clear();
                        let _ = panel.decoder_text.push_str("RESTORE FAILED - BACK TO RETRY");
                        dirty = true;
                    } else if requested.is_some() {
                        selected_decoder = requested;
                        if desired == requested {
                            if requested.is_some_and(DecoderKind::uses_drm_iq) {
                                panel.drm.lock = astra918_firmware::lionel_drm::Lock::Fault;
                            }
                            let message = if requested == Some(DecoderKind::CwDemo) {
                                panel.cw_demo_seconds = 0;
                                "DEMO AUDIO FAILED"
                            } else if requested == Some(DecoderKind::DrmVhf)
                                && UI_SETTINGS.lock(|settings| {
                                    settings.borrow().is_some_and(|(active, _)| active.frequency < 40_000_000)
                                })
                            {
                                "TUNE TO VHF FIRST"
                            } else {
                                "RECEIVER TUNE FAILED"
                            };
                            panel.decoder_text.clear();
                            let _ = panel.decoder_text.push_str(message);
                            dirty = true;
                        }
                    }
                }
            }
        }
        if let Some((request, completion)) = deferred_touch
            && post_ui_request(&mut pending_ui, request, completion)
        {
            deferred_touch = None;
        }
        let foreground_decoder = panel.active_decoder();
        let wfm_frequency = UI_SETTINGS.lock(|value| value.borrow()
            .and_then(|(settings, _)| (settings.mode == Mode::Wfm).then_some(settings.frequency)));
        let background_rds = !cfg!(feature = "basic-receiver") && panel.screen.keeps_home_rds() && wfm_frequency.is_some();
        let desired_decoder = foreground_decoder.or(background_rds.then_some(DecoderKind::Rds));
        #[cfg(not(feature = "basic-receiver"))]
        if panel.screen == Screen::CwDemo && panel.decoder_text.is_empty()
            && DECODER_COMMAND.load(Ordering::Acquire) & DECODER_MASK == DecoderKind::CwDemo as u32
        {
            let seconds = CW_DEMO_SECONDS.load(Ordering::Acquire) as u8;
            if panel.cw_demo_seconds != seconds {
                panel.cw_demo_seconds = seconds;
                dirty = true;
            }
        }
        let search = FT_SEARCH_COMMAND.load(Ordering::Acquire);
        panel.ft_searching = search != 0 && search == DECODER_COMMAND.load(Ordering::Acquire)
            && DecoderKind::from_code(search & DECODER_MASK) == desired_decoder;
        let counting = desired_decoder.filter(|k| k.slot_period_us().is_some());
        if counting.is_some() || counting != counted_decoder {
            let count = TIMED_LAST_COUNT.lock(|state| state.borrow_mut().select(counting));
            counted_decoder = counting;
            if panel.last_slot != count {
                panel.last_slot = count;
                if desired_decoder == Some(DecoderKind::Ft8) && panel.screen == Screen::DecoderHistory {
                    ft8_history_changed = true;
                } else {
                    dirty |= panel.shows_decoder_cycle();
                }
            }
        }
        DRM_VIEW_ACTIVE.store(desired_decoder.is_some_and(DecoderKind::uses_drm_iq), Ordering::Release);
        #[cfg(not(feature = "basic-receiver"))]
        if panel.is_visual_cw() {
            let generation = DECODER_COMMAND.load(Ordering::Acquire);
            let report = with_cw_exchange(generation, |exchange| exchange.report.take()).flatten();
            dirty |= panel.cw_view.update(generation, report, Instant::now().as_millis() as u32);
        }
        #[cfg(not(feature = "basic-receiver"))]
        if panel.screen == Screen::RdsDetails || background_rds {
            let generation = DECODER_COMMAND.load(Ordering::Acquire);
            if rds_generation != generation {
                rds_generation = generation;
                dirty |= panel.rds_data.is_some();
                panel.clear_rds_reception();
            }
            if let Some((generation, frequency, reading, quality)) = RDS_REPORT.try_take()
                && generation == rds_generation && Some(frequency) == wfm_frequency
            {
                rds_report_at = Instant::now();
                let previous_home = panel.home_rds(frequency);
                if panel.screen == Screen::RdsDetails {
                    dirty |= panel.rds_data.as_ref().is_none_or(|previous| {
                        if panel.decoder_page == lionel_rds::AF_PAGE {
                            reading.alternate_frequencies() != previous.alternate_frequencies()
                        } else {
                            lionel_rds::format_page(&reading, panel.decoder_page)
                                != lionel_rds::format_page(previous, panel.decoder_page)
                        }
                    });
                    dirty |= panel.decoder_page == lionel_rds::STATS_PAGE
                        && panel.rds_quality.is_none_or(|old|
                            old.age_ms / 1000 != quality.age_ms / 1000
                                || old.groups_per_second_tenths != quality.groups_per_second_tenths);
                }
                panel.receive_rds(frequency, reading, quality);
                dirty |= panel.screen == Screen::Home && panel.home_rds(frequency) != previous_home;
            } else if background_rds && panel.rds_quality.is_some()
                && rds_report_at.elapsed() >= Duration::from_secs(2)
            {
                let frequency = wfm_frequency.unwrap_or_default();
                let old = panel.home_rds(frequency);
                panel.rds_quality = None;
                dirty |= panel.screen == Screen::Home && panel.home_rds(frequency) != old;
            }
        } else if rds_generation != 0 {
            // Invalidate queued snapshots even if a quick Back arrives before the
            // asynchronous decoder stop request completes.
            if rds_generation == DECODER_COMMAND.load(Ordering::Acquire)
                && DecoderKind::from_code(rds_generation & DECODER_MASK) == Some(DecoderKind::Rds)
            {
                decoder_stream_boundary();
            }
            rds_generation = 0;
            panel.clear_rds_reception();
        }
        #[cfg(feature = "drm-hf")]
        if desired_decoder.is_some_and(DecoderKind::uses_drm_iq) {
            lionel_drm_runtime::SELECT.store(
                panel.drm_service.map_or(u32::MAX, u32::from),
                Ordering::Relaxed,
            );
            lionel_drm_runtime::CHANNEL.store(panel.drm_channel as u32, Ordering::Relaxed);
            lionel_drm_runtime::PAGE.store(
                u32::from(panel.drm_page) | (u32::from(panel.drm_offset) << 16),
                Ordering::Relaxed,
            );
            // Coalesce progress reports. Reacquisition can report several
            // milestones in quick succession, competing with audio and I/Q
            // on the PSRAM bus. Touch navigation still paints immediately.
            #[cfg(feature = "drm-hf-audio")]
            let redraw_ready = !lionel_drm_runtime::playback_active()
                || lionel_drm_runtime::background_redraw_ready();
            #[cfg(not(feature = "drm-hf-audio"))]
            let redraw_ready = true;
            #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
            {
                let saved = lionel_sd::asset_saved(DECODER_COMMAND.load(Ordering::Acquire));
                if saved != panel.drm_sd_saved && (!saved || redraw_ready) {
                    panel.drm_sd_saved = saved;
                    dirty |= panel.screen == Screen::Drm;
                }
            }
            if redraw_ready && Instant::now() >= drm_status_at
                && let Some((generation, status)) = lionel_drm_runtime::REPORT.try_take()
                && generation == DECODER_COMMAND.load(Ordering::Acquire)
            {
                panel.drm = status;
                dirty = true;
                // Mode A may identify just one programme in the first SDC.
                // Keep the service picker current during acquisition.
                let acquiring_wide = selected_decoder == Some(DecoderKind::DrmA) && !panel.drm.audio;
                let interval = if cfg!(feature = "drm-hf-audio") && !panel.drm.services.is_empty()
                    && !acquiring_wide
                {
                    Duration::from_secs(15)
                } else {
                    Duration::from_secs(1)
                };
                drm_status_at = Instant::now() + interval;
            }
        }
        if desired_decoder != selected_decoder
            && !pending_ui.is_full() && !UI_REQUESTS.is_full()
            && !pending_ui.iter().any(|p| matches!(p, UiCompletion::Decoder(_)))
        {
            #[cfg(feature = "drm-hf")]
            { drm_status_at = Instant::now(); }
            // Stop before retuning, so stale data cannot reach a new decoder.
            ready_decoder = None;
            decoder_command(None);
            post_ui_request(&mut pending_ui, UiRequest::Decoder(desired_decoder), UiCompletion::Decoder(desired_decoder));
        } else if let Some(kind) = ready_decoder.filter(|&kind| desired_decoder == Some(kind)) {
            ready_decoder = None;
            decoder_command(Some(kind));
        }
        #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
        {
            let open = matches!(panel.screen, Screen::DrmStations | Screen::DrmScan);
            if open && !schedule_open && !panel.drm_schedule_loaded() && !panel.drm_schedule_loading {
                panel.drm_schedule_loading = lionel_sd::request_schedule();
                dirty |= panel.drm_schedule_loading;
            }
            schedule_open = open;
            if let Some(data) = lionel_sd::SCHEDULE_RESULT.try_take() {
                panel.set_drm_schedule(data);
                dirty |= open;
            }
        }
        #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
        {
            let requested = panel.take_drm_scan_request();
            start_scan = panel.screen == Screen::DrmScan && (start_scan || requested);
            let can_tune = selected_decoder.is_none() && pending_ui.is_empty();
            if start_scan && !panel.drm_schedule_loading && can_tune
                && scan.as_ref().is_none_or(lionel_drm_scan::Scan::finished)
            {
                start_scan = false;
                drop(scan.take());
                scan = lionel_drm_scan::Scan::start(&panel);
                if scan.is_none() {
                    panel.drm_scan_state = astra918_firmware::lionel_drm_schedule::ScanState::Failed;
                    dirty = true;
                }
            }
            if let Some(scan) = &mut scan {
                let visible = panel.screen == Screen::DrmScan && !start_scan;
                dirty |= scan.update(&mut panel, &mut pending_ui, can_tune, visible);
            }
            // End temporary capture before applying the selected frequency.
            if panel.drm_scan_pick_pending() && pending_ui.is_empty()
                && scan.as_ref().is_none_or(lionel_drm_scan::Scan::finished)
                && let Some(frequency) = panel.take_drm_station()
            {
                post_touch_request(&mut pending_ui, &mut deferred_touch,
                    UiRequest::DrmStation(frequency), UiCompletion::DrmStation);
                dirty = true;
            }
            if matches!(panel.screen, Screen::MoreNext | Screen::More | Screen::Home)
                && scan.as_ref().is_some_and(lionel_drm_scan::Scan::finished)
            {
                scan = None;
            }
        }
        let page = u32::from(panel.decoder_page);
        if DECODER_PAGE.swap(page, Ordering::AcqRel) != page {
            cortex_m::asm::sev();
        }
        while let Ok(result) = DECODER_RESULTS.try_receive() {
            if result.generation == DECODER_COMMAND.load(Ordering::Acquire)
                && Some(result.kind) == desired_decoder
                && result.kind != DecoderKind::Rds
            {
                if let Some(text) = result.history_text() {
                    panel.add_received_messages(text);
                    if panel.screen == Screen::DecoderHistory {
                        if result.kind == DecoderKind::Ft8 { ft8_history_changed = true; }
                        else { dirty = true; }
                    }
                } else {
                    panel.decoder_page_count = result.page_count.max(1);
                    if panel.decoder_page >= panel.decoder_page_count {
                        panel.decoder_page = 0;
                    }
                    if result.page == panel.decoder_page {
                        panel.decoder_text = result.text;
                        dirty |= !matches!(panel.screen, Screen::DecoderStations | Screen::DecoderPresets);
                    }
                }
            }
            cortex_m::asm::sev();
        }
        // A busy FT8 slot can deliver several verified messages in one burst.
        // Batch just the automatic list paints. Touch and navigation keep
        // their ordinary redraw path, and every message is added immediately.
        if ft8_history_changed && ft8_history_painted.elapsed() >= Duration::from_millis(650) {
            dirty |= panel.screen == Screen::DecoderHistory && desired_decoder == Some(DecoderKind::Ft8);
            ft8_history_changed = false;
            ft8_history_painted = Instant::now();
        }
        while !pending_ui.is_full() && !UI_REQUESTS.is_full()
            && let Ok((generation, clock)) = DECODER_CLOCK.try_receive()
        {
            if generation == DECODER_COMMAND.load(Ordering::Acquire)
                && desired_decoder == DecoderKind::from_code(generation & DECODER_MASK)
            {
                post_ui_request(&mut pending_ui, UiRequest::DecoderTime(generation, clock), UiCompletion::None);
            }
        }
        let settings = UI_SETTINGS.lock(|value| *value.borrow());
        if let Some((settings, saved_settings)) = settings {
            if observed.is_none() {
                panel.drm_favorite_entries = DRM_FAVORITES.lock(|data| data.borrow().0);
            }
            let orientation = if settings.rotation == 4 {
                AUTO_ORIENTATION.load(Ordering::Relaxed) as u8
            } else {
                settings.rotation
            };
            let touch_idle = !was_down && TOUCH_EVENTS.is_empty()
                && TOUCH_LAST_ACTIVE.load(Ordering::Relaxed) == 0;
            if panel.orientation != orientation && (settings.rotation != 4 || touch_idle) {
                let shown = panel.display_orientation();
                panel.orientation = orientation;
                if shown != panel.display_orientation() {
                    hold.observe(Instant::now().as_micros(), None);
                    if was_down {
                        tracker.cancel(&mut panel);
                    } else {
                        panel.cancel();
                        tracker = Tracker::default();
                    }
                    dirty = true;
                    press_rows = None;
                }
            }
            let seeking = SEEK_ACTIVE.load(Ordering::Acquire);
            dirty |= panel.seeking != seeking;
            panel.seeking = seeking;
            panel.meter = SIGNAL_LEVEL.load(Ordering::Relaxed) as u8;
            panel.squelched = SQUELCH_CLOSED.load(Ordering::Relaxed);
            let rssi=RSSI_Q4.load(Ordering::Relaxed);
            panel.rssi_q4 = (rssi != i32::MIN).then_some(rssi as i16);
            let quick_muted=QUICK_MUTED.load(Ordering::Acquire);
            dirty |= panel.quick_muted!=quick_muted; panel.quick_muted=quick_muted;
            if matches!(panel.screen,astra918_firmware::lionel_ui::Screen::Audio|astra918_firmware::lionel_ui::Screen::Squelch)
                && panel.meter!=live_level_painted.0 && live_level_painted.1.elapsed()>=Duration::from_millis(200) {
                dirty=true; live_level_painted=(panel.meter,Instant::now());
            }
            panel.recording = usb_audio_receiving();
            let rx_status = receiver_status(
                READY.load(Ordering::Acquire),
                SPEAKER_PRIMED.load(Ordering::Acquire),
                RX_FAULT.load(Ordering::Acquire),
            );
            let ready = rx_status == ReceiverStatus::Ready;
            dirty |= panel.ready!=ready && panel.orientation%2==1;
            panel.ready=ready;
            let utc = DECODER_UTC.lock(|value| *value.borrow());
            #[cfg(not(feature = "basic-receiver"))]
            if panel.shows_decoder_cycle() {
                panel.decoder_cycle_percent = selected_decoder.filter(|kind: &DecoderKind| {
                    ready && (settings.mode == Mode::Usb
                        || settings.mode == Mode::Lsb && kind.timed_audio_allows_lsb())
                }).and_then(|kind| {
                    utc.and_then(|anchor| kind.cycle_percent(anchor.second_of_day, anchor.observed_us, Instant::now().as_micros()))
                }).unwrap_or(0);
            }
            let (clock, weekday) = utc.map_or((None, None), |anchor| {
                let elapsed = Instant::now().as_micros().saturating_sub(anchor.observed_us);
                let time = astra918_firmware::lionel_rtc::Time::from_utc_anchor(anchor.second_of_day, elapsed);
                let whole_days = ((u64::from(anchor.second_of_day) + elapsed / 1_000_000) / 86_400 % 7) as u8;
                let weekday = anchor.weekday.map(|day| (day - 1 + whole_days) % 7 + 1);
                (Some(time), weekday)
            });
            let clock_changed = matches!(panel.screen, Screen::Home | Screen::Time)
                && shown_clock != clock;
            panel.clock = clock;
            panel.clock_weekday = weekday;
            let schedule_time = panel.drm_schedule_time();
            dirty |= panel.screen == Screen::DrmStations && shown_schedule_time != schedule_time;
            let battery = BATTERY_MV.load(Ordering::Relaxed);
            let battery = (2000..=5000).contains(&battery).then_some(battery as u16);
            let bars=BATTERY_BARS.load(Ordering::Relaxed);
            let bars=(bars<=4).then_some(bars as u8);
            let battery_changed=panel.battery_bars!=bars;
            panel.battery_mv=battery;
            panel.battery_bars=bars;
            let charging = match CHARGE_STATUS.load(Ordering::Relaxed) {
                0 => Some(false),
                1 => Some(true),
                _ => None,
            };
            let battery_changed = battery_changed || panel.charging != charging;
            panel.charging = charging;
            if observed != Some(settings) {
                if observed.is_some_and(|old| old.rotation != settings.rotation) {
                    tracker.cancel(&mut panel);
                }
                if let Some(old) = observed.filter(|old| old.frequency != settings.frequency) {
                    panel.clear_received_messages();
                    if panel.screen == Screen::Spectrum
                        && panel.spectrum_window(old.frequency) != panel.spectrum_window(settings.frequency)
                    {
                        panel.spectrum = None;
                        panel.spectrum_scale = None;
                        panel.spectrum_cursor = None;
                        panel.spectrum_epoch = panel.spectrum_epoch.wrapping_add(1);
                        dirty = true;
                    }
                }
                if panel.screen == Screen::AudioSpectrum
                    && observed.is_some_and(|old| (old.mode, old.frequency) != (settings.mode, settings.frequency))
                {
                    panel.spectrum_epoch = panel.spectrum_epoch.wrapping_add(1);
                    panel.spectrum = None;
                    panel.spectrum_scale = None;
                    panel.spectrum_cursor = None;
                    dirty = true;
                }
                observed = Some(settings);
                save_at = Instant::now() + Duration::from_secs(5);
            }
            #[cfg(not(feature = "basic-receiver"))]
            if panel.screen.is_spectrum() {
                let audio = panel.screen == Screen::AudioSpectrum;
                let plan = if audio {
                    settings.mode.index() as u32
                } else {
                    let plan = (panel.spectrum_epoch << 8) | u32::from(panel.spectrum_zoom);
                    lionel_spectrum_runtime::publish(plan, panel.spectrum_window(settings.frequency));
                    plan
                };
                if let Some((generation, received_plan, spectrum)) = lionel_spectrum_runtime::ROW.try_take()
                    && generation == DECODER_COMMAND.load(Ordering::Acquire) && received_plan == plan
                    && DecoderKind::from_code(generation & DECODER_MASK) == panel.active_decoder()
                {
                    use astra918_firmware::lionel_spectrum::DisplayScale;
                    panel.spectrum_scale = DisplayScale::update(panel.spectrum_scale, &spectrum);
                    panel.spectrum = Some(spectrum);
                    panel.spectrum_row = panel.spectrum_row.wrapping_add(1);
                    dirty = true;
                }
            }
            if displayed != Some(settings) {
                panel.settings_changed();
            }
            #[cfg(feature = "touch-trace")]
            if Instant::now() >= next_dot_frame {
                let (seen, dots) = TOUCH_DOTS.lock(|p| *p.borrow());
                let visible = if Instant::now().as_micros().saturating_sub(seen) < 160_000 {
                    dots
                } else { [None; 2] };
                if panel.touch_dots != visible {
                    panel.touch_dots = visible;
                    dirty = true;
                    next_dot_frame = Instant::now() + Duration::from_millis(65);
                }
            }
            use astra918_firmware::lionel_ui::Screen;
            let shows_save_status = matches!(panel.screen, Screen::Settings | Screen::SettingsMore);
            #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
            if panel.screen == Screen::UsbDrive {
                let status = lionel_usb_drive::status();
                dirty |= panel.usb_drive_status != status;
                panel.usb_drive_status = status;
            }
            let saved_changed = panel.set_saved_settings(saved_settings);
            let saving_changed = panel.set_saving(STORAGE_BUSY.load(Ordering::Acquire));
            dirty |= shows_save_status && (saved_changed || saving_changed);
            if STORAGE_FAILED.swap(false, Ordering::AcqRel) {
                panel.save_completed(false);
                dirty |= shows_save_status;
            }
            let status = (u32::from(panel.meter), panel.recording,
                if seeking { ReceiverStatus::Searching } else { rx_status });
            let amateur_meter = matches!(settings.mode, Mode::Lsb | Mode::Usb | Mode::Cw);
            let s_level = panel.rssi_q4.filter(|_| amateur_meter)
                .map(|raw| astra918_firmware::lionel_meter::s_reading(raw, settings.frequency));
            // Amateur modes display S units. A relative-level update alone
            // doesn't change that meter and needs no panel transfer.
            let status_key = (if amateur_meter { 0 } else { status.0 }, status.1,
                status.2, panel.squelched, s_level);
            let immediate_status = shown_status.is_some_and(
                |(_, recording, _, squelched, _)| recording != status.1 || squelched != panel.squelched,
            );
            let paint_status = panel.screen == Screen::Home && shown_status != Some(status_key)
                && (immediate_status || Instant::now() >= status_at);
            #[cfg(any(feature = "basic-receiver", not(feature = "drm-hf")))]
            let paint_tuning = display_ready && !dirty && panel.screen == Screen::Home
                && !clock_changed && !battery_changed && press_rows.is_none()
                && displayed.is_some_and(|old: Settings| {
                    (tuning_feedback || old.frequency != settings.frequency)
                        && Settings { frequency: settings.frequency, ..old } == settings
                        && old.antenna_label() == settings.antenna_label()
                });
            #[cfg(all(not(feature = "basic-receiver"), feature = "drm-hf"))]
            let paint_tuning = false;
            dirty |= tuning_feedback && !paint_tuning;
            // On a view already shown, consume pending touch before painting.
            // In particular, a queued lift must not wait for a second redraw.
            let handle_touch_first = display_ready
                && presented.is_current(panel.screen, panel.display_orientation())
                && !TOUCH_EVENTS.is_empty();
            if handle_touch_first {
                dirty |= clock_changed || battery_changed;
            } else if paint_tuning {
                #[cfg(any(feature = "basic-receiver", not(feature = "drm-hf")))]
                {
                    let digits_changed = displayed.is_some_and(|old| old.frequency != settings.frequency);
                    display_ready = display.redraw_tuning(
                        &panel, &settings, digits_changed, paint_status.then_some(status),
                    ).await;
                    if paint_status {
                        shown_status = Some(status_key);
                        status_at = Instant::now() + Duration::from_millis(250);
                    }
                    displayed = Some(settings);
                }
            } else if display_ready && (displayed != Some(settings) || dirty) {
                let frame_started = Instant::now();
                let view_changed = !presented.is_current(panel.screen, panel.display_orientation());
                let volume_rows = (!dirty && !view_changed && panel.screen.is_drm_playback()
                    && panel.display_orientation() % 2 == 0
                    && press_rows.as_ref().is_none_or(|rows| rows.end <= 128)
                    && displayed.is_some_and(|old| {
                        Settings { volume: settings.volume, muted: settings.muted, ..old } == settings
                    }))
                    .then_some(0..128);
                display_ready = display
                    .redraw(&panel, &settings, status.0 as u8, status.1, status.2, volume_rows)
                    .await;
                if display_ready {
                    display.set_brightness(settings.brightness.max(35));
                    let frame_finished = Instant::now();
                    #[cfg(not(feature = "basic-receiver"))]
                    {
                        let visible = (panel.screen == Screen::RdsDetails && panel.decoder_page == 1)
                            .then(|| panel.rds_data.as_ref().map_or((0, false), |data| {
                                let count = data.radio_text().iter().filter(|&&byte| byte > b' ').count();
                                (count, data.group_counts[4] != 0 || data.group_counts[5] != 0)
                            }));
                        if visible != displayed_radio_text && let Some((count, received)) = visible {
                            defmt::info!("RDS RadioText displayed: {} non-space characters, text groups received={}",
                                count, received);
                        }
                        displayed_radio_text = visible;
                    }
                    shown_clock = panel.clock;
                    if panel.screen == Screen::DrmStations {
                        shown_schedule_time = schedule_time;
                    }
                    #[cfg(not(feature = "basic-receiver"))]
                    { shown_cycle = (panel.decoder_cycle_percent, panel.ft_searching); }
                    presented.show(panel.screen, panel.display_orientation(), frame_finished.as_micros());
                    PANEL_SCREEN.store(panel.screen as u32, Ordering::Relaxed);
                    if view_changed {
                        defmt::info!("panel shown: screen={} view={} shown_us={=u64} frame_us={=u64}",
                            panel.screen as u8, panel.display_orientation(), frame_finished.as_micros(),
                            (frame_finished - frame_started).as_micros());
                    }
                }
                if panel.screen == Screen::Home {
                    shown_status = Some(status_key);
                }
                displayed = Some(settings);
                dirty = false;
                press_rows = None;
            } else if display_ready && let Some(rows) = press_rows.take() {
                display_ready = display
                    .redraw(
                        &panel,
                        &settings,
                        status.0 as u8,
                        status.1,
                        status.2,
                        Some(rows),
                    )
                    .await;
                #[cfg(not(feature = "basic-receiver"))]
                if panel.screen == Screen::DecoderHistory {
                    // Press feedback may have repainted part of the bar.
                    shown_cycle.0 = u8::MAX;
                }
            } else if display_ready
                && battery_changed
                && panel.screen == astra918_firmware::lionel_ui::Screen::Home
            {
                display_ready = display
                    .redraw(
                        &panel,
                        &settings,
                        SIGNAL_LEVEL.load(Ordering::Relaxed) as u8,
                        panel.recording,
                        receiver_status(
                            READY.load(Ordering::Acquire),
                            SPEAKER_PRIMED.load(Ordering::Acquire),
                            RX_FAULT.load(Ordering::Acquire),
                        ),
                        Some(0..224),
                    )
                    .await;
            } else if display_ready
                && clock_changed
                && matches!(
                    panel.screen,
                    astra918_firmware::lionel_ui::Screen::Home
                        | astra918_firmware::lionel_ui::Screen::Time
                )
            {
                let rows = if panel.screen == astra918_firmware::lionel_ui::Screen::Home {
                    0..160
                } else {
                    0..170 // The landscape clock readout occupies the right column.
                };
                display_ready = display
                    .redraw(
                        &panel,
                        &settings,
                        SIGNAL_LEVEL.load(Ordering::Relaxed) as u8,
                        panel.recording,
                        receiver_status(
                            READY.load(Ordering::Acquire),
                            SPEAKER_PRIMED.load(Ordering::Acquire),
                            RX_FAULT.load(Ordering::Acquire),
                        ),
                        Some(rows),
                    )
                    .await;
                if display_ready {
                    shown_clock = panel.clock;
                    if let Some(clock) = shown_clock {
                        defmt::trace!("panel clock h={} m={} s={} at {=u64} us",
                            clock.hour, clock.minute, clock.second, Instant::now().as_micros());
                    }
                }
            } else if display_ready && paint_status && TOUCH_EVENTS.is_empty() {
                display_ready = display
                    .redraw(&panel, &settings, status.0 as u8, status.1, status.2, Some(224..640))
                    .await;
                shown_status = Some(status_key);
                status_at = Instant::now() + Duration::from_millis(250);
            }
            #[cfg(not(feature = "basic-receiver"))]
            if display_ready && !handle_touch_first && !was_down
                && TOUCH_EVENTS.is_empty() && panel.shows_decoder_cycle()
                && shown_cycle != (panel.decoder_cycle_percent, panel.ft_searching)
            {
                let rows = astra918_firmware::lionel_ui::decoder_cycle_damage(&panel, shown_cycle.1 != panel.ft_searching);
                let started = Instant::now();
                display_ready = display
                    .redraw(&panel, &settings, status.0 as u8, status.1, status.2, Some(rows))
                    .await;
                if display_ready {
                    defmt::trace!("decoder cycle={} percent frame_us={=u64}",
                        panel.decoder_cycle_percent, started.elapsed().as_micros());
                }
                shown_cycle = (panel.decoder_cycle_percent, panel.ft_searching);
            }
            tuning_feedback &= handle_touch_first;
            if !display_ready {
                presented.clear();
            }
            let bench=LIONEL_BENCH_TOUCH.swap(0,Ordering::AcqRel);
            if bench & 0x8000_0000 != 0 {
                let point=astra918_firmware::lionel_touch::Point{x:((bench>>16)&0x3ff) as u16,y:(bench&0xff) as u16};
                let now=Instant::now().as_micros();
                if bench & 0x2000_0000 == 0 {
                    let event = if bench & 0x1000_0000 == 0 { Contact::Pressed(point) } else { Contact::Single(point) };
                    let _=TOUCH_EVENTS.try_send((now as u32,event));
                }
                if bench & 0x4000_0000 == 0 {
                    let event = if bench & 0x0800_0000 == 0 { Contact::Released } else { Contact::Lifted(point) };
                    let _=TOUCH_EVENTS.try_send((now as u32,event));
                }
            }
            PANEL_STAGE.store(2, Ordering::Relaxed);
            let mut slider_edit: Option<Edit> = None;
            let mut paint_press = false;
            for _ in 0..128 {
                if deferred_touch.is_some() {
                    break;
                }
                let Ok((stamp_low, contact)) = TOUCH_EVENTS.try_receive() else {
                    break;
                };
                touch_quiet_at = Instant::now() + Duration::from_millis(350);
                // Preserve complete gestures queued during a redraw.
                let handled = Instant::now().as_micros();
                // A 32-bit timestamp suffices for queued input. Reconstruct it
                // relative to the current time, including at counter wrap.
                let queue_us = u64::from((handled as u32).wrapping_sub(stamp_low));
                let stamp = handled.saturating_sub(queue_us);
                if queue_us > 5_000_000 {
                    defmt::info!("touch ignored: stale event_us={=u64} queue_us={=u64}", stamp, queue_us);
                    tracker.cancel(&mut panel);
                    dirty |= was_down;
                    was_down = false;
                    continue;
                }
                PANEL_STAGE.store(3, Ordering::Relaxed);
                if let Contact::Pressed(_) = contact {
                    if let Some(edit) = slider_edit
                        && post_ui_request(&mut pending_ui, UiRequest::Edit(edit), UiCompletion::Redraw)
                    {
                        slider_edit = None;
                    }
                    was_down = false;
                    tuning_action_fired = false;
                    hold.observe(stamp, None);
                    audio_hold.observe(stamp, false);
                    if !presented.accepts(panel.screen, panel.display_orientation(), stamp) {
                        defmt::info!("touch ignored: view not presented event_us={=u64} screen={} view={}",
                            stamp, panel.screen as u8, panel.display_orientation());
                        tracker.cancel(&mut panel);
                        continue;
                    }
                }
                let Some(contact) = presented.filter_navigation(panel.screen, contact, stamp) else {
                    #[cfg(feature = "touch-trace")]
                    defmt::info!("touch filtered: navigation us={=u64} screen={} event={}",
                        stamp, panel.screen as u8, defmt::Debug2Format(&contact));
                    continue;
                };
                let started = matches!(contact, Contact::Pressed(_));
                if started && stop_seek_from_touch() {
                    tracker.cancel(&mut panel);
                    was_down = true;
                    dirty = true;
                    continue;
                }
                if started && QUICK_MUTED.load(Ordering::Acquire) {
                    #[cfg(feature = "touch-trace")]
                    defmt::info!("touch consumed: unmute us={=u64}", stamp);
                    post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::QuickMute(false), UiCompletion::Redraw);
                    tracker.cancel(&mut panel); audio_hold.observe(stamp, false);
                    was_down=true; dirty=true;
                    continue; // This touch restores sound; it does not activate another control.
                }
                let released = contact.is_release() && was_down;
                was_down = started || (was_down && matches!(contact, Contact::Single(_)));
                let is_home = panel.screen == astra918_firmware::lionel_ui::Screen::Home;
                #[cfg(feature = "drm-hf")]
                let volume_pressed = panel.drm_volume_pressed();
                let old_press = panel.pressed_bounds();
                #[cfg(feature = "touch-trace")]
                let old_key = panel.captured_key();
                let old_tuning = panel.tuning_direction();
                let old_screen=panel.screen;
                let old_spectrum_cursor = panel.spectrum_cursor;
                let old_spectrum_epoch = panel.spectrum_epoch;
                let old_station_view = (old_screen == Screen::DrmStations).then(|| panel.drm_station_view());
                let old_preset_page = (old_screen == Screen::DecoderPresets).then(|| panel.decoder_preset_page());
                let active = UI_SETTINGS.lock(|s| s.borrow().map(|v| v.0)).unwrap_or(settings);
                if released && tuning_action_fired {
                    tracker.cancel(&mut panel); // long action replaces the release tap
                }
                let audio_screen = matches!(old_screen, Screen::Audio | Screen::Squelch);
                let preview = slider_edit.map_or(active, |edit| edit.rebase(active));
                if let Some(next) = tracker.update(&mut panel, contact, preview) {
                    let edit = Edit { base: active, next, relative_frequency: is_home };
                    if audio_screen && (next.volume != preview.volume
                        || next.muted != preview.muted || next.squelch != preview.squelch)
                    {
                        // Apply the most recent point in this batch of one
                        // drag. Button handling needn't wait on every sample.
                        slider_edit = (next != active).then_some(edit);
                    } else {
                        PANEL_STAGE.store(4, Ordering::Relaxed);
                        post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::Edit(edit), UiCompletion::None);
                        defmt::info!("touch edit: event_us={=u64} mode={} frequency={} deferred={}",
                            stamp, next.mode.index() as u8, next.frequency, deferred_touch.is_some());
                    }
                }
                if let Some(preset) = panel.take_preset() {
                    post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::DecoderPreset(preset), UiCompletion::Preset);
                    dirty = true;
                }
                dirty |= panel.spectrum_cursor != old_spectrum_cursor;
                if let Some(frequency) = panel.take_rds_af() {
                    post_touch_request(&mut pending_ui, &mut deferred_touch,
                        UiRequest::RdsAf(frequency), UiCompletion::RdsAf);
                    dirty = true;
                }
                if old_screen != Screen::DrmScan && let Some(frequency) = panel.take_drm_station() {
                    post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::DrmStation(frequency), UiCompletion::DrmStation);
                    dirty = true;
                }
                if let Some(previous) = old_station_view {
                    let current = panel.drm_station_view();
                    if current != previous {
                        // The page changes the station rows as well as the button.
                        dirty = true;
                        defmt::info!("DRM station picker: page={}", current.1 + 1);
                    }
                }
                let view_contents_changed = old_preset_page.is_some_and(|page| page != panel.decoder_preset_page())
                    || (old_screen == Screen::Spectrum && old_spectrum_epoch != panel.spectrum_epoch);
                if view_contents_changed {
                    // Accept touches once the new band list or axes are visible.
                    presented.clear();
                    dirty = true;
                }
                if let Some(action) = panel.take_time_action() {
                    post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::Time(action), UiCompletion::Redraw);
                }
                if panel.take_drm_favorites_changed() {
                    DRM_FAVORITES.lock(|data| {
                        let mut list = data.borrow_mut();
                        list.0 = panel.drm_favorite_entries;
                        list.1 = list.1.wrapping_add(1);
                    });
                    save_at = Instant::now() + Duration::from_secs(5);
                    dirty = true;
                }
                audio_hold.observe(stamp, panel.audio_held());
                hold.observe(stamp, panel.tuning_direction());
                let screen_changed = panel.screen != old_screen;
                #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
                if screen_changed && (panel.screen == Screen::UsbDrive || old_screen == Screen::UsbDrive) {
                    lionel_usb_drive::REQUESTED.store(panel.screen == Screen::UsbDrive, Ordering::Release);
                    SEEK_CANCEL.signal(());
                }
                if screen_changed {
                    presented.navigated(old_screen, panel.screen, panel.display_orientation(), contact, stamp);
                    dirty = true;
                    press_rows = None;
                }
                let new_press = panel.pressed_bounds();
                #[cfg(feature = "touch-trace")]
                if started || contact.is_release() || old_key != panel.captured_key() || screen_changed {
                    defmt::info!("touch action: us={=u64} screen={}->{} key={}->{} view={} event={}",
                        stamp, defmt::Debug2Format(&old_screen), defmt::Debug2Format(&panel.screen),
                        old_key, panel.captured_key(), panel.display_orientation(), defmt::Debug2Format(&contact));
                }
                if started || released || old_press.is_some() && matches!(contact, Contact::Invalid | Contact::Multiple) {
                    defmt::info!("panel touch: {} view={} screen={}->{} captured={} saving={} event_us={=u64} queue_us={=u64} handler_us={=u64}",
                        defmt::Debug2Format(&contact), panel.display_orientation(),
                        old_screen as u8, panel.screen as u8, new_press.is_some(),
                        STORAGE_BUSY.load(Ordering::Acquire), stamp, queue_us,
                        Instant::now().as_micros().saturating_sub(handled));
                }
                let tuning_outline_changed = is_home && panel.screen == Screen::Home
                    && old_tuning != panel.tuning_direction()
                    && (old_press.is_none() || old_tuning.is_some())
                    && (new_press.is_none() || panel.tuning_direction().is_some());
                tuning_feedback |= tuning_outline_changed;
                if old_press != new_press && !screen_changed && !tuning_outline_changed {
                    if panel.display_orientation() % 2 == 1 || panel.is_choice_screen() {
                        dirty = true;
                    } else {
                        press_rows = astra918_firmware::lionel_display::press_damage(
                            press_rows.take(), old_press, new_press,
                        );
                    }
                }
                // A button can change visible data outside its outline (for
                // example the frequency entry). Motion or a cancelled gesture
                // changes only its outline.
                #[cfg(feature = "drm-hf")]
                if released && old_press.is_some() && !volume_pressed {
                    drm_status_at = Instant::now();
                }
                dirty |= released && old_press.is_some() && !tuning_outline_changed
                    && matches!(panel.screen, Screen::Frequency | Screen::Spectrum | Screen::AudioSpectrum | Screen::DecoderHistory
                        | Screen::RdsDetails);
                if screen_changed || view_contents_changed || released && slider_edit.is_some()
                    || (started && new_press.is_some() && display_ready
                    && TOUCH_EVENTS.is_empty())
                {
                    // Paint the captured outline before processing a lift that
                    // may already be waiting in the queue.
                    paint_press = true;
                    break;
                }
            }
            if let Some(edit) = slider_edit {
                PANEL_STAGE.store(4, Ordering::Relaxed);
                if deferred_touch.is_none() {
                    post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::Edit(edit), UiCompletion::Redraw);
                }
            }
            if deferred_touch.is_some() {
                Timer::after_millis(2).await;
                continue 'panel;
            }
            if paint_press {
                continue 'panel;
            }
            if !TOUCH_EVENTS.is_empty() {
                // Consume queued motion/lift before evaluating hold deadlines.
                continue;
            }
            if panel.audio_held() && audio_hold.tick(
                Instant::now().as_micros(), TOUCH_LAST_ACTIVE.load(Ordering::Relaxed),
            ) {
                post_touch_request(&mut pending_ui, &mut deferred_touch, UiRequest::QuickMute(true), UiCompletion::Redraw);
                tracker.cancel(&mut panel); dirty=true;
            }
            let active = UI_SETTINGS.lock(|s| s.borrow().map(|v| v.0)).unwrap_or(settings);
            if let Some(action) = hold.tick(Instant::now().as_micros(), active.mode) {
                use astra918_firmware::lionel_tuning::HoldAction;
                let request = match action {
                    HoldAction::Seek(up) => UiRequest::Seek(up),
                    HoldAction::Step(up) => {
                        let mut next = active; next.tune(up);
                        UiRequest::Edit(Edit { base: active, next, relative_frequency: true })
                    }
                };
                tuning_action_fired |= post_ui_request(&mut pending_ui, request, UiCompletion::None);
            }
            // A station preference can be saved while receiving DCF or DSC. The
            // radio task will put the ordinary dial in the journal record.
            let dcf_selection_changed = selected_decoder.is_some_and(DecoderKind::is_dcf_station)
                && saved_settings.is_none_or(|saved| saved.dcf_station != settings.dcf_station);
            let dsc_selection_changed = selected_decoder.is_some_and(DecoderKind::is_dsc)
                && saved_settings.is_none_or(|saved| saved.dsc_channel != settings.dsc_channel);
            if !was_down && !panel.seeking
                && (matches!(selected_decoder, None | Some(DecoderKind::Spectrum | DecoderKind::AudioSpectrum))
                    || (background_rds && selected_decoder == Some(DecoderKind::Rds))
                    || dcf_selection_changed || dsc_selection_changed)
                && !DRM_SCANNING.load(Ordering::Acquire)
                && pending_ui.is_empty()
                && (saved_settings != Some(settings) || drm_favorites_dirty())
                && !STORAGE_BUSY.load(Ordering::Acquire)
                && panel.screen != Screen::UsbDrive
                && Instant::now() >= save_at
                && Instant::now() >= touch_quiet_at
                && TOUCH_LAST_ACTIVE.load(Ordering::Relaxed) == 0
                && (Instant::now().as_millis() as u32)
                    .wrapping_sub(TOUCH_LAST_EDGE_MS.load(Ordering::Relaxed)) >= 350
                && post_ui_request(&mut pending_ui, UiRequest::Save, UiCompletion::Save)
            {
                panel.save_started();
                save_at = Instant::now() + Duration::from_secs(30);
                dirty |= shows_save_status;
            }
        }
        let _ = select(TOUCH_EVENTS.ready_to_receive(), Timer::after_millis(20)).await;
    }
}

#[derive(Clone, Copy)]
enum Engine {
    Stop,
    #[cfg(not(feature = "basic-receiver"))]
    StartCwDemo,
    Retune(Settings),
    AudioControls(Settings),
    Start {
        settings: Settings,
        iq_rate: u32,
        #[cfg(feature = "drm-hf")]
        capture_mode: Option<DecoderKind>,
    },
}

#[cfg(not(feature = "basic-receiver"))]
struct CwDemoStream {
    replay: astra918_firmware::lionel_cw_demo::Replay,
    next: Instant,
    prime_batches: u8,
    flush_batches: u8,
}

#[cfg(not(feature = "basic-receiver"))]
impl CwDemoStream {
    fn new() -> Self {
        Self { replay: Default::default(), next: Instant::now(), prime_batches: 40, flush_batches: 25 }
    }

    fn play_batch(&mut self, generation: u32, capture: &mut Option<CwCapture>) {
        const BATCH: usize = astra918_firmware::lionel_cw_demo::RATE / 100;
        const PERIOD: Duration = Duration::from_millis(10);
        let now = Instant::now();
        if now < self.next {
            return;
        }
        // Avoid pushing a burst into the audio queues after an executor stall.
        self.next = (self.next + PERIOD).max(now + Duration::from_millis(5));
        let mut audio = [0i16; BATCH];
        if self.prime_batches != 0 && !SPEAKER_PRIMED.load(Ordering::Acquire) {
            // Fill the speaker queue with silence while the amplifier wakes.
            // Give the decoder and USB a bounded start even if I²S is unavailable.
            self.prime_batches -= 1;
        } else {
            self.prime_batches = 0;
            if self.flush_batches != 0 && capture.is_none() {
                *capture = CwCapture::new(generation);
                if capture.is_none() {
                    return;
                }
            }
            for sample in &mut audio {
                *sample = self.replay.next().unwrap_or(0);
                if let Some(cw) = capture.as_mut() {
                    cw.forward(*sample, 0, 0);
                }
            }
            let seconds = self.replay.seconds_left();
            CW_DEMO_SECONDS.store(u32::from(seconds), Ordering::Release);
            if seconds == 0 && self.flush_batches != 0 {
                self.flush_batches -= 1;
                if self.flush_batches == 0 {
                    *capture = None;
                }
            }
        }
        if ACTIVE.load(Ordering::Acquire) {
            AUDIO.lock(|q| q.borrow_mut().push(&audio));
        }
        for sample in &mut audio {
            *sample /= 2;
        }
        SPEAKER.lock(|q| q.borrow_mut().push(&audio));
    }
}

async fn engine(command: Engine) -> Result<(), Error> {
    let ticket = ENGINE_TICKET.fetch_add(1, Ordering::Relaxed);
    with_timeout(Duration::from_millis(1000), async {
        while ENGINE_ACK.try_receive().is_ok() {}
        ENGINE.send((ticket, command)).await;
        loop {
            let (sequence, result) = ENGINE_ACK.receive().await;
            if sequence == ticket {
                return result;
            }
        }
    })
    .await
    .map_err(|_| Error::Timeout)?
}

#[embassy_executor::task]
async fn engine_task(mut capture: capture::Capture) {
    static DSP: ConstStaticCell<ReceiveDsp> = ConstStaticCell::new(ReceiveDsp::idle());
    let decoder = DSP.take();
    let mut stream_settings: Option<Settings> = None;
    // Amortize capture/queue/executor overhead at 480 ksps. USB runs at a
    // higher priority, so a batch cannot delay its one-millisecond frames.
    #[cfg(not(feature = "drm-hf"))]
    const BATCH: usize = 256;
    #[cfg(feature = "drm-hf")]
    const BATCH: usize = 64;
    let mut block = [(0i16, 0i16); BATCH];
    let mut narrow_speaker_gain = NarrowSpeakerGain::default();
    let mut signal_meter = SignalMeter::default();
    let mut meter_time = Instant::now();
    #[cfg(not(feature = "basic-receiver"))]
    let mut audio_generation = u32::MAX;
    #[cfg(not(feature = "basic-receiver"))]
    let mut audio_index = 0u32;
    #[cfg(not(feature = "basic-receiver"))]
    let mut decoder_samples = [0i16; BLOCK_SAMPLES];
    #[cfg(not(feature = "basic-receiver"))]
    let mut decoder_len = 0usize;
    #[cfg(not(feature = "basic-receiver"))]
    let mut dmr_previous = None;
    #[cfg(not(feature = "basic-receiver"))]
    let mut cw_capture: Option<CwCapture> = None;
    #[cfg(not(feature = "basic-receiver"))]
    let mut cw_demo: Option<CwDemoStream> = None;
    let mut input_pending = false;
    #[cfg(not(feature = "basic-receiver"))]
    let mut spectrum_input = lionel_spectrum_runtime::Input::default();
    let mut seek_enabled = false;
    #[cfg(feature = "drm-hf")]
    let mut parked_scan = false;
    #[cfg(feature = "drm-hf")]
    let mut input_rate_limit = 0;
    #[cfg(feature = "drm-hf")]
    let mut stream_drm = None;
    #[cfg(feature = "drm-hf")]
    let mut wide_hf_frontend = lionel_drm_runtime::HfInput::new();
    loop {
        #[cfg(not(feature = "basic-receiver"))]
        let demo_deadline = cw_demo.as_ref().and_then(|demo| {
            let generation = DECODER_COMMAND.load(Ordering::Acquire);
            (generation & DECODER_MASK == DecoderKind::CwDemo as u32).then_some(demo.next)
        });
        #[cfg(feature = "basic-receiver")]
        let demo_deadline: Option<Instant> = None;
        // Wait only after reaching the DMA write cursor. A mandatory sleep
        // while backlogged wastes the narrow timing margin at 480 ksps.
        let request = if let Some(deadline) = demo_deadline {
            select(ENGINE.receive(), Timer::at(deadline)).await
        } else if input_pending {
            match ENGINE.try_receive() {
                Ok(command) => Either::First(command),
                Err(_) => Either::Second(()),
            }
        } else {
            // Poll DRM at a fraction of a block period. The capture DMA
            // continues independently, so polling every 100 µs wastes IRQs.
            #[cfg(feature = "drm-hf")]
            let poll_us = match stream_drm {
                // At 120 ksps this drains about three 64-sample blocks per wake.
                Some(DecoderKind::DrmVhf) => 1_500,
                Some(DecoderKind::DrmHf) => 1_000,
                Some(DecoderKind::DrmA) => 1_000,
                // FT8 takes 2.67 ms to fill one 64-sample I/Q block at 24 ksps.
                // DMA continues collecting while the worker runs between polls.
                #[cfg(not(feature = "basic-receiver"))]
                None if audio_generation & DECODER_MASK == DecoderKind::Ft8 as u32
                    && stream_settings.is_some_and(|s| matches!(s.mode, Mode::Usb | Mode::Lsb)) => 800,
                _ => 100,
            };
            #[cfg(not(feature = "drm-hf"))]
            let poll_us = 100;
            select(ENGINE.receive(), Timer::after_micros(poll_us)).await
        };
        match request {
            Either::First((ticket, command)) => {
                if !matches!(command, Engine::AudioControls(_)) {
                    decoder_stream_boundary();
                }
                let result = match command {
                    Engine::Stop => {
                        #[cfg(not(feature = "basic-receiver"))]
                        {
                            cw_demo = None;
                            cw_capture = None;
                        }
                        #[cfg(feature = "drm-hf")]
                        { parked_scan = false; }
                        stream_settings = None;
                        READY.store(false, Ordering::Release);
                        SPEAKER_PRIMED.store(false, Ordering::Release);
                        CAPTURE_RUNNING.store(false, Ordering::Release);
                        SQUELCH_CLOSED.store(false,Ordering::Relaxed);
                        SIGNAL_LEVEL.store(0, Ordering::Relaxed);
                        signal_meter.reset();
                        meter_time = Instant::now();
                        AUDIO.lock(|q| q.borrow_mut().clear());
                        SPEAKER.lock(|q| q.borrow_mut().clear());
                        capture.stop()
                    }
                    #[cfg(not(feature = "basic-receiver"))]
                    Engine::StartCwDemo => {
                        cw_demo = Some(CwDemoStream::new());
                        CW_DEMO_SECONDS.store(u32::from(astra918_firmware::lionel_cw_demo::SECONDS), Ordering::Release);
                        Ok(())
                    }
                    Engine::AudioControls(settings) => {
                        if let Some(previous) = stream_settings {
                            if previous.squelch != settings.squelch
                                || previous.squelch_enabled != settings.squelch_enabled
                            {
                                // RDS uses the multiplex upstream of audio squelch.
                                if DECODER_COMMAND.load(Ordering::Acquire) & DECODER_MASK != DecoderKind::Rds as u32 {
                                    decoder_stream_boundary();
                                }
                                decoder.set_squelch(settings.effective_squelch());
                            }
                            if previous.audio_agc_mode().enabled() != settings.audio_agc_mode().enabled() {
                                narrow_speaker_gain = NarrowSpeakerGain::default();
                            }
                            stream_settings = Some(settings);
                            Ok(())
                        } else {
                            Err(Error::Capture)
                        }
                    }
                    Engine::Retune(settings) => {
                        if stream_settings.is_some() {
                            stream_settings = Some(settings);
                            decoder.reset_fm_seek_measurement();
                            signal_meter.reset();
                            Ok(())
                        } else { Err(Error::Capture) }
                    }
                    Engine::Start {
                        settings,
                        iq_rate,
                        #[cfg(feature = "drm-hf")]
                        capture_mode,
                    } => {
                        narrow_speaker_gain = NarrowSpeakerGain::default();
                        let rate_limit = iq_rate + iq_rate / 4;
                        #[cfg(feature = "drm-hf")]
                        {
                            parked_scan = false;
                            input_rate_limit = rate_limit;
                            stream_drm = capture_mode;
                            wide_hf_frontend = lionel_drm_runtime::HfInput::new();
                        }
                        if decoder.configure(&settings) {
                            // The DMA write cursor can only wrap as fast as the
                            // configured stream, including generous clock margin.
                            capture
                                .start_with_limit(rate_limit)
                                .map(|()| stream_settings = Some(settings))
                        } else {
                            Err(Error::Profile)
                        }
                    }
                };
                if result.is_err() {
                    stream_settings = None;
                }
                CAPTURE_RUNNING.store(stream_settings.is_some(), Ordering::Release);
                ENGINE_ACK.send((ticket, result)).await;
            }
            Either::Second(()) => {}
        }
        #[cfg(not(feature = "basic-receiver"))]
        if cw_capture.as_ref().is_some_and(|cw| {
            cw.generation != DECODER_COMMAND.load(Ordering::Acquire)
                || stream_settings.is_none() && cw_demo.is_none()
        }) {
            cw_capture = None;
        }
        #[cfg(not(feature = "basic-receiver"))]
        if let Some(demo) = cw_demo.as_mut() {
            let generation = DECODER_COMMAND.load(Ordering::Acquire);
            if generation & DECODER_MASK == DecoderKind::CwDemo as u32 {
                demo.play_batch(generation, &mut cw_capture);
            }
            input_pending = false;
            continue;
        }
        let search = SEEK_ACTIVE.load(Ordering::Acquire);
        if search != seek_enabled {
            decoder.set_fm_seek_enabled(search);
            seek_enabled = search;
        }
        let mut capture_failed = false;
        input_pending = false;
        #[cfg(feature = "drm-hf")]
        if stream_settings.is_some() && stream_drm != drm_capture() {
            // A mode change has been requested. Stop/Start will arm its
            // capture rate before any samples reach the new decoder.
            continue;
        }
        #[cfg(feature = "drm-hf")]
        if stream_settings.is_some() && let Some(capture_mode) = stream_drm {
            let generation = DECODER_COMMAND.load(Ordering::Acquire);
            if !lionel_drm_runtime::accepting_iq(generation) {
                // The decoder is starting or has completed a scan. Let DMA
                // overwrite its scratch ring without advancing a stale cursor.
                parked_scan = true;
                continue;
            }
            if parked_scan {
                if DecoderKind::from_code(generation & DECODER_MASK) != Some(capture_mode) {
                    // The panel is changing modes. Engine::Stop/Start owns
                    // this transition and will arm the new stream.
                    continue;
                }
                parked_scan = false;
                capture_failed = capture.start_with_limit(input_rate_limit).is_err();
            }
        }
        if !capture_failed && let Some(settings) = stream_settings {
            input_pending = true;
            for _ in 0..8 {
                #[cfg(feature = "drm-hf")]
                if stream_drm != drm_capture() {
                    input_pending = false;
                    break;
                }
                #[cfg(not(feature = "basic-receiver"))]
                if drm_capture() == Some(DecoderKind::Spectrum) {
                    match capture.read_samples(&mut block) {
                        Ok(Some(index)) => {
                            IQ_BLOCKS.fetch_add(1, Ordering::Relaxed);
                            spectrum_input.forward(index as u32, &block);
                            continue;
                        }
                        Ok(None) => input_pending = false,
                        Err(_) => {
                            input_pending = false;
                            capture_failed = true;
                        }
                    }
                    break;
                }
                #[cfg(feature = "drm-hf")]
                if let Some(capture_mode) = stream_drm {
                    let generation = DECODER_COMMAND.load(Ordering::Acquire);
                    if DecoderKind::from_code(generation & DECODER_MASK) != Some(capture_mode)
                        || !lionel_drm_runtime::accepting_iq(generation)
                    {
                        parked_scan = true;
                        input_pending = false;
                        break;
                    }
                    let read = if capture_mode == DecoderKind::DrmVhf {
                        lionel_drm_runtime::capture_mode_e(&mut capture, generation)
                    } else {
                        lionel_drm_runtime::capture_iq::<1>(&mut capture, generation, true,
                            (capture_mode == DecoderKind::DrmA).then_some(&mut wide_hf_frontend))
                    };
                    match read {
                        Ok(Some(accepted)) => {
                            IQ_BLOCKS.fetch_add(1, Ordering::Relaxed);
                            if accepted {
                                // Mode E wakes the worker when a whole OFDM symbol is ready.
                                if capture_mode != DecoderKind::DrmVhf {
                                    cortex_m::asm::sev();
                                }
                            } else {
                                DECODER_DROPPED.fetch_add(1, Ordering::Relaxed);
                            }
                            continue;
                        }
                        Ok(None) => input_pending = false,
                        Err(_) => {
                            input_pending = false;
                            if lionel_drm_runtime::accepting_iq(DECODER_COMMAND.load(Ordering::Acquire)) {
                                capture_failed = true;
                            } else {
                                parked_scan = true;
                            }
                        }
                    }
                    break;
                }
                match capture.read_samples(&mut block) {
                    Ok(Some(_index)) => {
                        IQ_BLOCKS.fetch_add(1, Ordering::Relaxed);
                        let started = Instant::now();
                        let mut speaker = [0i16; BATCH];
                        let mut usb = [0i16; BATCH];
                        #[cfg(feature = "basic-receiver")]
                        let (
                            speaker_count,
                            usb_count,
                            speaker_full_scale,
                            usb_full_scale,
                            block_power,
                        ) = {
                            let audio = decoder.process_audio_block(&block, &mut speaker, &mut usb);
                            (
                                audio.speaker,
                                audio.usb,
                                audio.speaker_full_scale,
                                audio.usb_full_scale,
                                audio.power,
                            )
                        };
                        #[cfg(not(feature = "basic-receiver"))]
                        let (
                            speaker_count,
                            usb_count,
                            speaker_full_scale,
                            usb_full_scale,
                            block_power,
                        ) = {
                            let generation = DECODER_COMMAND.load(Ordering::Acquire);
                            let kind = DecoderKind::from_code(generation & DECODER_MASK);
                            if audio_generation != generation {
                                if kind == Some(DecoderKind::Cw) && settings.mode == Mode::Cw {
                                    decoder.reset_cw_monitor();
                                }
                                audio_generation = generation;
                                audio_index = 0;
                                decoder_len = 0;
                                dmr_previous = None;
                            }
                            let ft_sideband = matches!(kind, Some(DecoderKind::Ft8 | DecoderKind::Ft4 | DecoderKind::Ft2))
                                && matches!(settings.mode, Mode::Usb | Mode::Lsb);
                            let audio_scope = kind == Some(DecoderKind::AudioSpectrum);
                            let cw_iq = kind == Some(DecoderKind::Cw) && settings.mode == Mode::Cw;
                            if cw_iq {
                                if cw_capture.as_ref().is_some_and(|cw| cw.generation != generation) {
                                    cw_capture = None;
                                }
                                if cw_capture.is_none() {
                                    cw_capture = CwCapture::new(generation);
                                }
                            }
                            let digital_fm = matches!(kind, Some(DecoderKind::Dmr | DecoderKind::Dpmr)) && settings.mode == Mode::Nfm;
                            let selected = kind.is_some() && (kind != Some(DecoderKind::Mt63)
                                || matches!(settings.mode, Mode::Usb | Mode::Lsb | Mode::Nfm));

                            if audio_scope && lionel_spectrum_runtime::audio_capture_due(started) {
                                let audio = if settings.mode == Mode::Wfm {
                                    let mut phases = [0i16; BATCH.div_ceil(2)];
                                    let (audio, count) = decoder.process_wfm_phase_block(&block, &mut speaker, &mut usb, &mut phases).unwrap();
                                    lionel_spectrum_runtime::forward_phase(generation, _index, settings, &phases[..count]);
                                    audio
                                } else {
                                    let audio = decoder.process_audio_block(&block, &mut speaker, &mut usb);
                                    lionel_spectrum_runtime::forward_iq(generation, _index, settings, &block);
                                    audio
                                };
                                (audio.speaker, audio.usb, audio.speaker_full_scale, audio.usb_full_scale, audio.power)
                            } else if !selected || audio_scope {
                                let audio = decoder.process_audio_block(&block, &mut speaker, &mut usb);
                                (
                                    audio.speaker,
                                    audio.usb,
                                    audio.speaker_full_scale,
                                    audio.usb_full_scale,
                                    audio.power,
                                )
                            } else {
                                let (mut speaker_count, mut usb_count) = (0, 0);
                                let (mut speaker_full_scale, mut usb_full_scale) = (0, 0);
                                let mut block_power = 0_u32;
                                let voice = cfg!(feature = "freedv")
                                    && matches!(settings.mode, Mode::Usb | Mode::Lsb)
                                    && kind.is_some_and(DecoderKind::is_freedv);
                                // RDS needs the over-air group edge even if core 0 reads
                                // late or core 1 falls behind. Anchor at the DMA write
                                // cursor and subtract all later I/Q and MPX samples.
                                let rds_timing = (kind == Some(DecoderKind::Rds) && settings.mode == Mode::Wfm)
                                    .then(|| capture.read_timing());
                                let mut batch_sample = 0usize;
                                let mut enqueue = |sample| {
                                    batch_sample += 1;
                                    decoder_samples[decoder_len] = sample;
                                    decoder_len += 1;
                                    if decoder_len == BLOCK_SAMPLES {
                                        let message = AudioBlock {
                                            generation,
                                            sample_index: audio_index,
                                            sample_rate: if digital_fm {
                                                astra918_firmware::lionel_dmr::SAMPLE_RATE
                                            } else if settings.mode == Mode::Wfm {
                                                240_000
                                            } else {
                                                12_000
                                            },
                                            frequency_hz: settings.frequency,
                                            mode: settings.mode,
                                            capture_read_us: rds_timing.map_or(started.as_micros(), |(at, queued)| {
                                                let later = u64::from(queued) + (BATCH - batch_sample * 2) as u64;
                                                at.saturating_sub(later * 1_000_000 / 480_000)
                                            }),
                                            len: BLOCK_SAMPLES as u8,
                                            samples: decoder_samples,
                                        };
                                        audio_index =
                                            audio_index.wrapping_add(BLOCK_SAMPLES as u32);
                                        decoder_len = 0;
                                        if DECODER_AUDIO.try_send(message).is_err() {
                                            DECODER_DROPPED.fetch_add(1, Ordering::Relaxed);
                                        } else {
                                            cortex_m::asm::sev();
                                        }
                                    }
                                };
                                let mut phases = [0i16; BATCH.div_ceil(2)];
                                if digital_fm {
                                    for (i, q) in block {
                                        let i_scaled = i32::from(i) >> 8;
                                        let q_scaled = i32::from(q) >> 8;
                                        block_power += (i_scaled * i_scaled + q_scaled * q_scaled) as u32;
                                        let now = (i, q);
                                        let deviation = dmr_previous.replace(now).map_or(0, |previous| {
                                            astra918_firmware::lionel_dsp::dmr_discriminator(previous, now)
                                        });
                                        enqueue(deviation);
                                    }
                                    (0, 0, 0, 0, block_power)
                                } else if let Some((audio, count)) = decoder.process_wfm_phase_block(
                                    &block, &mut speaker, &mut usb, &mut phases,
                                ) {
                                    for &sample in &phases[..count] {
                                        enqueue(sample);
                                    }
                                    (
                                        audio.speaker,
                                        audio.usb,
                                        audio.speaker_full_scale,
                                        audio.usb_full_scale,
                                        audio.power,
                                    )
                                } else {
                                    for (i, q) in block {
                                        let i_scaled = i32::from(i) >> 8;
                                        let q_scaled = i32::from(q) >> 8;
                                        block_power += (i_scaled * i_scaled + q_scaled * q_scaled) as u32;
                                        let audio = if cw_iq {
                                            decoder.process_cw_visual(i, q)
                                        } else if ft_sideband {
                                            decoder.process_ft_sideband(i, q, settings.mode == Mode::Lsb)
                                        } else if kind == Some(DecoderKind::Als162) {
                                            decoder.process_nfm_discriminator(i, q)
                                        } else {
                                            decoder.process_for_decoder(i, q, selected)
                                        };
                                        if let Some(cw) = cw_capture.as_mut().filter(|_| cw_iq) {
                                            cw.forward(i, q, settings.cw_pitch);
                                        } else if let Some(sample) = audio.decoder {
                                            enqueue(sample);
                                        }
                                        if !voice && let Some(sample) = audio.speaker {
                                            speaker_full_scale +=
                                                u32::from(sample == i16::MIN || sample == i16::MAX);
                                            speaker[speaker_count] = sample;
                                            speaker_count += 1;
                                        }
                                        if !voice && let Some(sample) = audio.usb {
                                            usb_full_scale +=
                                                u32::from(sample == i16::MIN || sample == i16::MAX);
                                            usb[usb_count] = sample;
                                            usb_count += 1;
                                        }
                                    }
                                    (
                                        speaker_count,
                                        usb_count,
                                        speaker_full_scale,
                                        usb_full_scale,
                                        block_power,
                                    )
                                }
                            }
                        };
                        if seek_enabled && let Some((noise, dc)) = decoder.fm_seek_measurement() {
                            FM_SEEK_NOISE.store(noise, Ordering::Relaxed);
                            FM_SEEK_DC.store(dc, Ordering::Relaxed);
                        }
                        SQUELCH_CLOSED.store(decoder.squelch_closed(),Ordering::Relaxed);
                        signal_meter.add_block(block_power, block.len() as u32);
                        let playback = &mut speaker[..speaker_count];
                        let agc = settings.audio_agc_mode();
                        let speaker_gain = match settings.mode {
                            Mode::Lsb | Mode::Usb | Mode::Cw => {
                                if agc.enabled() { 100.0 } else { 10.0 }
                            }
                            Mode::Am if agc.enabled() => 10.0,
                            _ => 1.0,
                        };
                        if speaker_gain > 1.0 {
                            narrow_speaker_gain.apply(playback, speaker_gain, agc);
                        } else {
                            SPEAKER_FULL_SCALE.fetch_add(speaker_full_scale, Ordering::Relaxed);
                        }
                        USB_FULL_SCALE.fetch_add(usb_full_scale, Ordering::Relaxed);
                        SPEAKER.lock(|q| q.borrow_mut().push(playback));
                        if ACTIVE.load(Ordering::Acquire) {
                            AUDIO.lock(|q| q.borrow_mut().push(&usb[..usb_count]));
                        }
                        if meter_time.elapsed() >= Duration::from_millis(100) {
                            SIGNAL_LEVEL.store(u32::from(signal_meter.update()), Ordering::Relaxed);
                            meter_time = Instant::now();
                        }
                        let slice_us =
                            started.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
                        DSP_BLOCK_US_MAX.fetch_max(slice_us, Ordering::Relaxed);
                        DSP_BLOCK_US_TOTAL.fetch_add(slice_us, Ordering::Relaxed);
                        embassy_futures::yield_now().await;
                    }
                    Ok(None) => {
                        input_pending = false;
                        break;
                    }
                    Err(_) => {
                        input_pending = false;
                        #[cfg(feature = "drm-hf")]
                        if drm_capture().is_some()
                            && !lionel_drm_runtime::accepting_iq(DECODER_COMMAND.load(Ordering::Acquire))
                        {
                            parked_scan = true;
                            break;
                        }
                        capture_failed = true;
                        break;
                    }
                }
            }
        }
        if capture_failed {
            input_pending = false;
            IQ_FAULTS.fetch_add(1, Ordering::Relaxed);
            READY.store(false, Ordering::Release);
            SPEAKER_PRIMED.store(false, Ordering::Release);
            RX_FAULT.store(true, Ordering::Release);
            CAPTURE_RUNNING.store(false, Ordering::Release);
            let _ = capture.stop();
            decoder_stream_boundary();
            stream_settings = None;
            // An interrupted input is a stream boundary: stop and flush the
            // speaker PIO as well as the software queues before retrying.
            SPEAKER_RATE.store(0, Ordering::Release);
            SIGNAL_LEVEL.store(0, Ordering::Relaxed);
            signal_meter.reset();
            meter_time = Instant::now();
            AUDIO.lock(|q| q.borrow_mut().clear());
            SPEAKER.lock(|q| q.borrow_mut().clear());
        }
    }
}

#[embassy_executor::task]
async fn speaker_task(mut speaker: speaker::Speaker, mut amplifier: Output<'static>) {
    // NS4150B typically takes 120 ms to wake up. Play silence through
    // the full interval, with margin, before fading in the receiver.
    const AMPLIFIER_WAKE_BANKS: u8 = 160_u32.div_ceil(speaker::BANK_MS) as u8;
    let system_hz = embassy_rp::clocks::clk_sys_freq();
    let mut clock: Option<ClockSteering> = None;
    let mut current_rate = 0;
    let mut running = false;
    let mut banks = DmaBankCycle::default();
    let mut output_stall = TxStallMonitor::default();
    let mut silent_banks = None;
    let mut fade = SpeakerFadeIn::new(12_000);
    #[cfg(feature = "drm-hf-audio")]
    let mut drm_last = None;
    loop {
        // A rejected capture request can leave the analog receiver running.
        // Keep it out of the speaker for the lifetime of the DRM view.
        let rate = if USB_BOOT_PENDING.load(Ordering::Acquire)
            || DRM_VIEW_ACTIVE.load(Ordering::Acquire) && drm_capture().is_none()
        {
            0
        } else {
            SPEAKER_RATE.load(Ordering::Acquire)
        };
        if rate == 0 {
            SPEAKER_PRIMED.store(false, Ordering::Release);
            amplifier.set_low();
            if current_rate != 0 || running {
                if speaker.stop_dma().is_err() {
                    SPEAKER_IDLE.store(false, Ordering::Release);
                    READY.store(false, Ordering::Release);
                    RX_FAULT.store(true, Ordering::Release);
                    Timer::after_millis(1).await;
                    continue;
                }
                speaker.reset_data();
            }
            SPEAKER_IDLE.store(true, Ordering::Release);
            current_rate = 0;
            SPEAKER_CORRECTION_PPM.store(0, Ordering::Relaxed);
            running = false;
            output_stall.reset();
            Timer::after_millis(1).await;
            continue;
        }
        // The narrow modes share the same uninterrupted 12 kHz stream across
        // decoder menu changes. Prime enough PCM for an Extra waveform transfer.
        let reserve_ms = if rate == 12_000 { 80 } else { astra918_firmware::lionel_clock::SPEAKER_RESERVE_MS };
        let target = (rate * reserve_ms / 1000) as usize;
        if current_rate != rate {
            SPEAKER_PRIMED.store(false, Ordering::Release);
            amplifier.set_low();
            current_rate = rate;
            clock = ClockSteering::with_system_clock(
                rate,
                target,
                system_hz,
            );
            running = false;
        }
        let count = (rate * speaker::BANK_MS / 1000) as usize;
        #[cfg(feature = "drm-hf-audio")]
        let drm = lionel_drm_runtime::playback_active();
        if !running {
            // Prime both DMA banks and keep a reserve in the source queue.
            #[cfg(feature = "drm-hf-audio")]
            let ready = if drm {
                lionel_drm_runtime::speaker_ready()
            } else {
                SPEAKER.lock(|q| q.borrow().len()) >= target + 2 * count
            };
            #[cfg(not(feature = "drm-hf-audio"))]
            let ready = SPEAKER.lock(|q| q.borrow().len()) >= target + 2 * count;
            if !ready {
                Timer::after_millis(1).await;
                continue;
            }
            #[cfg(feature = "drm-hf-audio")]
            if drm {
                drm_last = None;
                speaker.set_clock_divider(astra918_firmware::lionel_clock::initial_divider(system_hz));
                SPEAKER_CORRECTION_PPM.store(0, Ordering::Relaxed);
            }
            SPEAKER_IDLE.store(false, Ordering::Release);
            let mut prepared = speaker.stop_dma().is_ok();
            silent_banks = Some(AMPLIFIER_WAKE_BANKS);
            fade = SpeakerFadeIn::over_millis(rate, 40);
            for index in 0..2 {
                let filled = speaker.bank(index, count).is_some_and(|bank| {
                    #[cfg(feature = "drm-hf-audio")]
                    if drm {
                        // Prime the amplifier with silence while preserving the decoded samples.
                        bank.fill(0);
                        return true;
                    }
                    let filled = SPEAKER.lock(|q| q.borrow_mut().take(bank));
                    bank.fill(0);
                    filled
                });
                prepared &= filled;
            }
            if !prepared || speaker.start_dma(count).is_err() {
                SPEAKER_DMA_STALLS.fetch_add(1, Ordering::Relaxed);
                SPEAKER_RATE.store(0, Ordering::Release);
                READY.store(false, Ordering::Release);
                RX_FAULT.store(true, Ordering::Release);
                continue;
            }
            banks.reset();
            output_stall.reset();
            running = true;
        }
        let completion = with_timeout(Duration::from_millis(50), speaker.completion()).await;
        let completed = match completion.ok().and_then(|bits| banks.completed(bits)) {
            Some(index) => index,
            None => {
                SPEAKER_PRIMED.store(false, Ordering::Release);
                amplifier.set_low();
                if speaker.stop_dma().is_ok() {
                    speaker.reset_data();
                } else {
                    SPEAKER_RATE.store(0, Ordering::Release);
                    READY.store(false, Ordering::Release);
                    RX_FAULT.store(true, Ordering::Release);
                }
                // A late speaker bank can be re-primed locally. Restarting the
                // RF stream here also discards a good FT8 slot and USB audio.
                SPEAKER.lock(|q| q.borrow_mut().clear());
                SPEAKER_DMA_STALLS.fetch_add(1, Ordering::Relaxed);
                running = false;
                output_stall.reset();
                defmt::warn!("speaker DMA missed a bank or stalled; re-priming playback");
                continue;
            }
        };
        if output_stall.observe(speaker.take_tx_stall()) {
            SPEAKER_PIO_STALLS.fetch_add(1, Ordering::Relaxed);
        }
        // DMA3 may still be handing the next address to DMA2 when the
        // completion IRQ fires. Wait briefly until the other bank is active
        // before borrowing the completed one for refill.
        let ready_deadline = Instant::now() + Duration::from_micros(500);
        while !speaker.bank_ready(completed, count) && Instant::now() < ready_deadline {
            embassy_futures::yield_now().await;
        }
        let settling = silent_banks.is_some_and(|banks| banks != 0);
        let fill = speaker.bank(completed, count).and_then(|bank| {
            #[cfg(feature = "drm-hf-audio")]
            if drm {
                if settling {
                    bank.fill(0);
                    return Some(0);
                }
                let decoded = lionel_drm_runtime::fill_speaker(bank);
                if decoded != 0 {
                    fade.apply(&mut bank[..decoded]);
                    drm_last = bank.last().map(|&word| word as i16);
                } else {
                    bank.fill(0);
                    if let Some(last) = drm_last.take() {
                        // Ramp out the last sample while the I²S clock
                        // continues. Fade in when the source has refilled.
                        let steps = (rate / 200).min(bank.len() as u32) as i32;
                        for (i, word) in bank.iter_mut().take(steps as usize).enumerate() {
                            let sample = (i32::from(last) * (steps - i as i32) / steps) as i16;
                            let bits = u32::from(sample as u16);
                            *word = bits | bits << 16;
                        }
                        fade = SpeakerFadeIn::new(rate);
                    }
                }
                return Some(0);
            }
            SPEAKER.lock(|q| {
                let mut queue = q.borrow_mut();
                if !queue.take(bank) {
                    return None;
                }
                if settling {
                    bank.fill(0);
                } else {
                    fade.apply(bank);
                }
                Some(queue.len())
            })
        });
        if let Some(fill) = fill {
            #[cfg(feature = "drm-hf-audio")]
            let steer_clock = !drm;
            #[cfg(not(feature = "drm-hf-audio"))]
            let steer_clock = true;
            if steer_clock {
                let (divider, ppm) = clock.as_mut().unwrap().update(fill);
                SPEAKER_CORRECTION_PPM.store(ppm as i32, Ordering::Relaxed);
                speaker.set_clock_divider(divider);
            }
            if speaker.rearm(completed, count).is_ok() {
                let advanced = banks.rearmed(completed);
                debug_assert!(advanced);
                if let Some(remaining) = silent_banks {
                    if remaining == AMPLIFIER_WAKE_BANKS {
                        // A full silent bank has already passed through I²S.
                        amplifier.set_high();
                        defmt::info!("speaker amplifier enabled with silent PCM at {=u64} us",
                            Instant::now().as_micros());
                    }
                    silent_banks = remaining.checked_sub(1);
                    if silent_banks.is_none() {
                        SPEAKER_PRIMED.store(true, Ordering::Release);
                        defmt::info!("speaker audio ready after amplifier settling at {=u64} us",
                            Instant::now().as_micros());
                    }
                }
                continue;
            }
            SPEAKER_DMA_STALLS.fetch_add(1, Ordering::Relaxed);
        }
        // A missed deadline or empty source queue is a discontinuity. Stop the
        // hardware chain, mute and re-prime before accepting any new bank.
        SPEAKER_PRIMED.store(false, Ordering::Release);
        amplifier.set_low();
        if speaker.stop_dma().is_ok() {
            speaker.reset_data();
        } else {
            SPEAKER_RATE.store(0, Ordering::Release);
            READY.store(false, Ordering::Release);
            RX_FAULT.store(true, Ordering::Release);
        }
        SPEAKER.lock(|q| q.borrow_mut().clear());
        running = false;
        output_stall.reset();
        clock.as_mut().unwrap().reset();
    }
}

async fn apply(
    chip: &mut Chip<i2c_bus::Bus, embassy_time::Delay>,
    current: Settings,
    next: Settings,
    initialized: bool,
) -> Result<(), Error> {
    let audio_controls = Settings {
        squelch: next.squelch,
        squelch_enabled: next.squelch_enabled,
        audio_agc: next.audio_agc,
        ..current
    };
    let squelch_changed = current.squelch != next.squelch || current.squelch_enabled != next.squelch_enabled;
    let live_audio = initialized && drm_capture().is_none();
    if live_audio && audio_controls == next && current != next {
        if squelch_changed || CAPTURE_RUNNING.load(Ordering::Acquire) {
            engine(Engine::AudioControls(next)).await?;
        }
        return Ok(());
    }
    if initialized && drm_capture().is_none()
        && astra918_firmware::lionel::can_live_retune(current, next)
    {
        let started = Instant::now();
        let config = next.radio_config()?;
        let timeout_ms = if next.frequency > 130_000_000 { 400 } else { 200 };
        with_timeout(Duration::from_millis(timeout_ms), chip.retune_receive(
            current.radio_config()?, config, next.controls(),
            next.frequency >= 2_000_000, next.if_frequency(),
        )).await.map_err(|_| Error::Timeout)??;
        engine(Engine::Retune(next)).await?;
        defmt::info!("live tune hz={} elapsed_us={}", next.frequency, started.elapsed().as_micros());
        return Ok(());
    }
    if live_audio && CAPTURE_RUNNING.load(Ordering::Acquire)
        && next.rf_input != current.rf_input && (Settings { rf_input: next.rf_input, ..current }) == next
    {
        return with_timeout(Duration::from_millis(100), chip.switch_receive_input(
            next.radio_config()?, next.controls(), next.frequency >= 2_000_000, next.if_frequency(),
        )).await.map_err(|_| Error::Timeout)?;
    }
    if initialized && drm_capture().is_none() && astra918_firmware::lionel::can_live_controls(current,next) {
        with_timeout(Duration::from_millis(100),chip.set_receive_controls_live(next.radio_config()?,current.controls(),next.controls()))
            .await.map_err(|_|Error::Timeout)??;
        return Ok(());
    }
    let rf_change = astra918_firmware::lionel::requires_rf_restart(current, next, initialized);
    if rf_change {
        RX_FAULT.store(false, Ordering::Release);
        engine(Engine::Stop).await?;
        SPEAKER_RATE.store(0, Ordering::Release);
        with_timeout(Duration::from_millis(100), async {
            while !SPEAKER_IDLE.load(Ordering::Acquire) {
                Timer::after_millis(1).await;
            }
        })
        .await
        .map_err(|_| Error::Timeout)?;
        let drm_capture = drm_capture();
        let drm = drm_capture.and_then(DecoderKind::drm_capture_mode);
        let codec_rate = if next.mode == Mode::Wfm && drm.is_none() {
            Rate::Hz48000
        } else {
            Rate::Hz12000
        };
        lionel_codec::mute(chip.bus_mut(), true)
            .await
            .map_err(|_| Error::I2c)?;
        lionel_codec::set_rate(chip.bus_mut(), codec_rate)
            .await
            .map_err(|_| Error::I2c)?;
        if !lionel_codec::verify_playback(chip.bus_mut(), codec_rate)
            .await
            .map_err(|_| Error::I2c)?
        {
            return Err(Error::Readback);
        }
        let capture_settings = match drm.or(drm_capture) {
            Some(DecoderKind::DrmVhf | DecoderKind::Spectrum) => Settings {
                mode: Mode::Wfm,
                ..next
            },
            Some(DecoderKind::DrmHf) => Settings {
                mode: Mode::Nfm,
                ..next
            },
            Some(DecoderKind::DrmA) => astra918_firmware::lionel_drm::wide_hf_settings(next)?,
            _ => next,
        };
        let mut config = capture_settings.radio_config()?;
        if drm == Some(DecoderKind::DrmVhf) {
            config.bandwidth = 100_000;
            config.rate = astra918_firmware::USB_DECIMATED_RATE;
            config.flags |= astra918_firmware::WIDE_FIR;
            config = config.validate()?;
        } else if drm.is_some_and(DecoderKind::is_drm_hf) {
            #[cfg(feature = "drm-hf")]
            {
                let wide = drm == Some(DecoderKind::DrmA);
                config.bandwidth = if wide { lionel_drm_runtime::HF_WIDE_BANDWIDTH } else { lionel_drm_runtime::HF_BANDWIDTH };
                config.rate = if wide { lionel_drm_runtime::HF_WIDE_CAPTURE_RATE } else { lionel_drm_runtime::HF_CAPTURE_RATE };
                config = config.validate()?;
            }
        }
        let if_frequency = capture_settings.if_frequency();
        if let Some(kind) = drm_capture {
            defmt::info!("I/Q capture: mode={} frequency={} input={} iq_rate={}",
                kind.name(), next.frequency, capture_settings.antenna_label(), config.chip_rate());
        }
        with_timeout(
            Duration::from_secs(3),
            chip.configure_recovering_clock_with_if(
                config,
                capture_settings.controls(),
                ReferenceClock::External,
                next.frequency >= 2_000_000,
                if_frequency,
            ),
        )
        .await
        .map_err(|_| Error::Timeout)??;
        with_timeout(Duration::from_millis(100), chip.mute(false))
            .await
            .map_err(|_| Error::Timeout)??;
        engine(Engine::Start {
            settings: next,
            iq_rate: config.chip_rate(),
            #[cfg(feature = "drm-hf")]
            capture_mode: drm_capture,
        })
        .await?;
    }
    if rf_change || current.volume != next.volume {
        lionel_codec::set_volume(chip.bus_mut(), next.volume)
            .await
            .map_err(|_| Error::I2c)?;
    }
    if rf_change || current.muted != next.muted {
        lionel_codec::mute(chip.bus_mut(), next.muted || QUICK_MUTED.load(Ordering::Acquire))
            .await
            .map_err(|_| Error::I2c)?;
    }
    if !rf_change && live_audio && current.audio_agc != next.audio_agc
        && CAPTURE_RUNNING.load(Ordering::Acquire)
    {
        engine(Engine::AudioControls(next)).await?;
    }
    Ok(())
}

/// Publish a successfully applied stream after its settings are visible.
/// No await occurs between the capture check and these stores on core 0.
fn activate_stream(settings: Settings) -> bool {
    if !CAPTURE_RUNNING.load(Ordering::Acquire) {
        return false;
    }
    let rate = if drm_capture() == Some(DecoderKind::Spectrum) || DRM_SCANNING.load(Ordering::Acquire) {
        0
    } else if drm_capture().is_some() {
        12_000
    } else {
        settings.mode.profile().audio_rate
    };
    SPEAKER_RATE.store(rate, Ordering::Release);
    READY.store(true, Ordering::Release);
    true
}

async fn restart_reception(
    chip: &mut Chip<i2c_bus::Bus, embassy_time::Delay>,
    settings: Settings,
) -> Result<(), Error> {
    apply(chip, settings, settings, false).await?;
    if !activate_stream(settings) {
        return Err(Error::Capture);
    }
    Ok(())
}

#[cfg(not(feature = "basic-receiver"))]
async fn start_cw_demo(
    chip: &mut Chip<i2c_bus::Bus, embassy_time::Delay>,
    settings: Settings,
) -> Result<(), Error> {
    engine(Engine::Stop).await?;
    SPEAKER_RATE.store(0, Ordering::Release);
    with_timeout(Duration::from_millis(150), async {
        while !SPEAKER_IDLE.load(Ordering::Acquire) {
            Timer::after_millis(1).await;
        }
    })
    .await
    .map_err(|_| Error::Timeout)?;
    lionel_codec::mute(chip.bus_mut(), true).await.map_err(|_| Error::I2c)?;
    lionel_codec::set_rate(chip.bus_mut(), Rate::Hz12000).await.map_err(|_| Error::I2c)?;
    if !lionel_codec::verify_playback(chip.bus_mut(), Rate::Hz12000).await.map_err(|_| Error::I2c)? {
        return Err(Error::Readback);
    }
    lionel_codec::mute(chip.bus_mut(), settings.muted || QUICK_MUTED.load(Ordering::Acquire))
        .await.map_err(|_| Error::I2c)?;
    engine(Engine::StartCwDemo).await?;
    SPEAKER_RATE.store(astra918_firmware::lionel_cw_demo::RATE as u32, Ordering::Release);
    READY.store(true, Ordering::Release);
    Ok(())
}

async fn park_unlocked_reception() {
    let _ = engine(Engine::Stop).await;
    SPEAKER_RATE.store(0, Ordering::Release);
    RX_FAULT.store(true, Ordering::Release);
}

fn load_settings(flash: &mut Storage) -> Option<(Settings, u32, u32, bool)> {
    let mut newest = None;
    for slot in 0..lionel_persistence::JOURNAL_RECORDS {
        let mut page = [0; nv::PAGE];
        let mut commit = [0; nv::PAGE];
        let offset = nv::BASE + slot * lionel_persistence::RECORD_BYTES;
        if flash.blocking_read(offset, &mut page).is_err()
            || flash
                .blocking_read(offset + nv::PAGE as u32, &mut commit)
                .is_err()
        {
            continue;
        }
        newest = lionel_persistence::consider_slot(newest, &page, &commit, slot);
        if newest.is_some_and(|(_, _, index, _)| index == slot) {
            DRM_FAVORITES.lock(|data| data.borrow_mut().0 = lionel_persistence::decode_favorites(&page));
        }
    }
    newest
}

/// Only all-FF record pairs are reusable; a torn program consumes its pair.
fn blank_settings_records(flash: &mut Storage) -> u16 {
    let mut blank = 0u16;
    for index in 0..lionel_persistence::JOURNAL_RECORDS {
        let mut pair = [0u8; nv::PAGE * 2];
        if flash.blocking_read(nv::BASE + index * lionel_persistence::RECORD_BYTES, &mut pair).is_ok()
            && pair.iter().all(|&byte| byte == 0xff) { blank |= 1 << index; }
    }
    blank
}

async fn write_settings(
    flash: &mut Storage,
    support: lionel_flash::FlashSupport,
    settings: Settings,
    sequence: u32,
    newest: Option<u32>,
) -> Result<(u32, u32), Error> {
    let plan = lionel_persistence::write_plan(newest, blank_settings_records(flash));
    let offset = nv::BASE + plan.index * lionel_persistence::RECORD_BYTES;
    let live = CAPTURE_RUNNING.load(Ordering::Acquire) || SPEAKER_RATE.load(Ordering::Acquire) != 0
        || ACTIVE.load(Ordering::Acquire);
    // Unsupported replacement flash never falls back to a blocking live erase.
    if live && !support.supported() { return Err(Error::Readback); }
    if let Some(sector) = plan.erase_sector {
        let start = nv::BASE + sector * nv::SECTOR as u32;
        if support.supported() {
            if !support.erase(start).await { return Err(Error::Readback); }
        } else {
            flash.blocking_erase(start, start + nv::SECTOR as u32).map_err(|_| Error::Readback)?;
        }
        for page in 0..nv::SECTOR / nv::PAGE {
            let mut check = [0u8; nv::PAGE];
            flash.blocking_read(start + (page * nv::PAGE) as u32, &mut check).map_err(|_| Error::Readback)?;
            if check.iter().any(|&byte| byte != 0xff) { return Err(Error::Readback); }
        }
    }
    let (page, favorites_revision) = DRM_FAVORITES.lock(|data| {
        let data = data.borrow();
        (lionel_persistence::record_with_favorites(settings, sequence, &data.0), data.1)
    });
    let commit = nv::commit_page(&page);
    // Finish each page before starting the next. The last-written commit
    // protects the previous durable settings across power loss at any slice.
    for (address, bytes) in [(offset, &page), (offset + nv::PAGE as u32, &commit)] {
        if support.supported() {
            if !support.program(address, bytes).await { return Err(Error::Readback); }
        } else { flash.blocking_write(address, bytes).map_err(|_| Error::Readback)?; }
    }
    let mut read_page = [0; nv::PAGE];
    let mut read_commit = [0; nv::PAGE];
    flash.blocking_read(offset, &mut read_page).map_err(|_| Error::Readback)?;
    flash.blocking_read(offset + nv::PAGE as u32, &mut read_commit).map_err(|_| Error::Readback)?;
    if read_page != page || read_commit != commit {
        return Err(Error::Readback);
    }
    Ok((plan.index, favorites_revision))
}

/// The flash owner runs on the background executor, never inside a panel or
/// radio request. Newer settings queue behind an in-flight transaction.
#[embassy_executor::task]
async fn storage_task(mut flash:Storage,support:lionel_flash::FlashSupport,mut sequence:u32,mut slot:Option<u32>,mut durable:Option<Settings>) {
    loop {
        let pending=SAVE_PENDING.lock(|pending| pending.borrow_mut().take());
        let Some(settings)=pending else {
            STORAGE_BUSY.store(false,Ordering::Release);SAVE_WAKE.wait().await;continue;
        };
        STORAGE_BUSY.store(true,Ordering::Release);
        if durable==Some(settings) && !drm_favorites_dirty() {continue;}
        let next_sequence=sequence.wrapping_add(1);
        match write_settings(&mut flash,support,settings,next_sequence,slot).await {
            Ok((index, favorites_revision))=>{
                sequence=next_sequence;slot=Some(index);durable=Some(settings);
                SAVED_FAVORITES_REVISION.store(favorites_revision, Ordering::Release);
                DURABLE_SETTINGS.lock(|value| *value.borrow_mut()=durable);
                UI_SETTINGS.lock(|value| {if let Some(current)=value.borrow_mut().as_mut() {current.1=durable;}});
                SAVED_SEQUENCE.store(sequence,Ordering::Relaxed);SAVED_ROTATION.store(u32::from(settings.rotation),Ordering::Relaxed);
                defmt::info!("settings saved: sequence={} record={} rotation={} slice_us_max={}",sequence,index,settings.rotation,lionel_flash::SLICE_US_MAX.load(Ordering::Relaxed));
            }
            Err(_)=>{STORAGE_FAILED.store(true,Ordering::Release);defmt::warn!("settings save failed");}
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // The linker places the core-0 stack above the decoder workspace.
    embassy_rp::install_core0_stack_guard().expect("core-0 stack guard");
    let mut config = embassy_rp::config::Config::default();
    const CLOCK_HZ: u32 = match option_env!("LIONEL_CLOCK_MHZ") {
        None => 288_000_000,
        Some(mhz) => match mhz.as_bytes() {
            b"180" => 180_000_000,
            b"240" => 240_000_000,
            b"252" => 252_000_000,
            b"288" => 288_000_000,
            _ => panic!("Unsupported LIONEL_CLOCK_MHZ"),
        },
    };
    config.clocks = embassy_rp::clocks::ClockConfig::system_freq(CLOCK_HZ)
        .expect("Lionel system PLL");
    let p = embassy_rp::init(config);
    let amplifier = Output::new(p.PIN_0, Level::Low);
    // AP3032 CTRL is pulled high on the PCB. Disable it immediately, before
    // display reset/initialization, so uninitialized GRAM stays invisible.
    let backlight_enable = Output::new(p.PIN_37, Level::Low);
    defmt::info!("System clock {} Hz", embassy_rp::clocks::clk_sys_freq());
    use embassy_rp::interrupt::InterruptExt;
    embassy_rp::interrupt::SWI_IRQ_0.set_priority(embassy_rp::interrupt::Priority::P3);
    let realtime = REALTIME.start(embassy_rp::interrupt::SWI_IRQ_0);
    embassy_rp::interrupt::SWI_IRQ_1.set_priority(embassy_rp::interrupt::Priority::P2);
    let usb_audio_spawner = USB_AUDIO_EXECUTOR.start(embassy_rp::interrupt::SWI_IRQ_1);
    let (flash_bytes, psram_bytes) = lionel_device_info::memory_sizes();
    let flash_support = lionel_flash::FlashSupport::probe();
    defmt::info!("settings flash: jedec={:x} cooperative={}", lionel_flash::JEDEC_ID.load(Ordering::Relaxed), flash_support.supported());
    #[cfg(feature = "drm-hf")]
    let psram_window = psram_bytes.map(|bytes| {
        // Reserve one frame at the end of PSRAM. Any decoder heap occupies
        // the preceding bytes and can never hand the display memory out.
        let frame_bytes = if cfg!(feature = "basic-receiver") {
            0
        } else {
            size_of::<astra918_firmware::lionel_display::Frame>().next_multiple_of(8) as u32
        };
        (
            lionel_device_info::psram_mapped_base(bytes, flash_support.supported()),
            bytes - frame_bytes,
        )
    });
    #[cfg(feature = "drm-hf")]
    if psram_bytes.is_some_and(|v| v >= lionel_drm_runtime::MIN_PSRAM_BYTES)
        && let Some((base, decoder_bytes)) = psram_window
    {
        lionel_drm_runtime::init(base, decoder_bytes);
        if let Some(queue) = AudioQueue::with_audio_reserve() {
            AUDIO.lock(|q| *q.borrow_mut() = queue);
        }
    }
    #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
    {
        // Waveshare microSD. The card has a dedicated SPI bus and DMA channels.
        let mut config = embassy_rp::spi::Config::default();
        config.frequency = 300_000;
        let cs = Output::new(p.PIN_31, Level::High);
        let spi = embassy_rp::spi::Spi::new(
            p.SPI1, p.PIN_26, p.PIN_27, p.PIN_28, p.DMA_CH4, p.DMA_CH5, Irqs, config,
        );
        #[cfg(feature = "drm-sd")]
        let archive = psram_bytes.is_some_and(|bytes| bytes >= lionel_drm_runtime::MIN_PSRAM_BYTES);
        lionel_sd::start(
            spawner, spi, cs,
            #[cfg(feature = "drm-sd")]
            archive,
        );
    }
    #[cfg(not(feature = "basic-receiver"))]
    embassy_rp::multicore::spawn_core1(p.CORE1, CORE1_STACK.take(), decoder_core);
    let power_hold = Output::new(p.PIN_39, Level::High);
    let battery_adc = adc::Adc::new_blocking(p.ADC, adc::Config::default());
    let battery_channel = adc::Channel::new_pin(p.PIN_40, Pull::None);
    let charge = Input::new(p.PIN_47, Pull::None);
    spawner.spawn(battery_task(battery_adc, battery_channel, charge).unwrap());
    let power_button = Input::new(p.PIN_38, Pull::Up);
    spawner.spawn(power_task(power_hold, power_button).unwrap());
    spawner.spawn(diagnostics_task().unwrap());
    let mut reset = Output::new(p.PIN_43, Level::Low);
    Timer::after_millis(20).await;
    reset.set_high();
    Timer::after_millis(10).await;

    // SYS_INFO_CHIP_INFO returns the factory-unique 64-bit RP2350 chip ID.
    let mut chip_info = [0u32; 4];
    // SAFETY: the ROM is given a writable four-word buffer and the chip-info flag.
    let chip_info_words =
        unsafe { embassy_rp::rom_data::get_sys_info(chip_info.as_mut_ptr(), chip_info.len(), 1) };
    static SERIAL: StaticCell<[u8; 16]> = StaticCell::new();
    let serial = (chip_info_words == 4 && chip_info[0] & 1 != 0).then(|| {
        SERIAL.init(astra918_firmware::lionel_usb::serial_from_chip_id(
            chip_info[2],
            chip_info[3],
        ))
    });
    let cpu_serial = serial.map(|s| core::str::from_utf8(&s[..]).unwrap());
    spawner.spawn(usb_boot_task().unwrap());
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    if psram_bytes.is_some() { spawner.spawn(lionel_ft8_extra::worker().unwrap()); }
    usb_audio_spawner.spawn(usb_task(p.USB, cpu_serial).unwrap());
    #[cfg(feature = "drm-hf-audio")]
    if psram_bytes.is_some_and(|n| n >= lionel_drm_runtime::MIN_PSRAM_BYTES) {
        spawner.spawn(lionel_drm_runtime::audio_task().unwrap());
    }
    let capture = capture::Capture::new(p.PIO0, p.DMA_CH0, p.PIN_44, p.PIN_45, p.PIN_46, Irqs);
    realtime.spawn(engine_task(capture).unwrap());
    let speaker = speaker::Speaker::new(
        p.PIO2, p.DMA_CH2, p.DMA_CH3, p.PIN_1, p.PIN_3, p.PIN_4, p.PIN_5, Irqs,
    );
    // A long demodulation slice must not delay refilling the other 16 ms
    // speaker bank. The shared DMA handler only acknowledges events and wakes tasks.
    embassy_rp::interrupt::DMA_IRQ_0.set_priority(embassy_rp::interrupt::Priority::P2);
    usb_audio_spawner.spawn(speaker_task(speaker, amplifier).unwrap());
    #[cfg(feature = "freedv")]
    spawner.spawn(lionel_freedv_runtime::audio_task().unwrap());
    #[cfg(not(feature = "basic-receiver"))]
    spawner.spawn(lionel_dmr_runtime::audio_task().unwrap());
    let display = lcd::Display::new(
        p.PIO1,
        p.DMA_CH1,
        p.PIN_20,
        p.PIN_21,
        p.PIN_22,
        p.PIN_23,
        p.PIN_24,
        p.PIN_25,
        p.PIN_34,
        #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
        p.PIN_35,
        p.PIN_36,
        backlight_enable,
        p.PWM_SLICE10,
        Irqs,
    );
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    let display = {
        let mut display = display;
        if let Some((base, decoder_bytes)) = psram_window {
            // SAFETY: The boot probe verified this window. The allocator
            // excludes the aligned frame reservation above decoder_bytes.
            unsafe { display.enable_external_frame(base + decoder_bytes as usize) };
        }
        display
    };
    let touch = touch_bus::Bus::new(p.I2C0, p.PIN_33, p.PIN_32);
    let touch_ready = Input::new(p.PIN_11, Pull::Up);
    realtime.spawn(touch_irq_task(touch_ready).unwrap());
    realtime.spawn(touch_task(touch).unwrap());
    let panel = panel_task(display, DeviceInfo { cpu_serial, flash_bytes: Some(flash_bytes), psram_bytes }).unwrap();
    embassy_rp::interrupt::SWI_IRQ_2.set_priority(embassy_rp::interrupt::Priority::P3);
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    if psram_bytes.is_some() {
        use embassy_rp::interrupt::SWI_IRQ_3;
        // RP2350 implements four priority bits. Embassy's portable P3 is
        // 0xc0, shared by DMA, GPIO and the existing receiver executors.
        // Set only the display IRQ below them, above the thread-mode worker.
        unsafe {
            cortex_m::Peripherals::steal().NVIC.set_priority(embassy_rp::pac::Interrupt::SWI_IRQ_3, 0xf0);
        }
        PANEL_EXECUTOR.start(SWI_IRQ_3).spawn(panel);
    } else {
        spawner.spawn(panel);
    }
    #[cfg(not(all(feature = "drm-hf", not(feature = "basic-receiver"))))]
    spawner.spawn(panel);
    CONTROL_EXECUTOR
        .start(embassy_rp::interrupt::SWI_IRQ_2)
        .spawn(control_task(p.I2C1, p.PIN_7, p.PIN_6, p.FLASH, flash_support, psram_bytes, reset, spawner.make_send()).unwrap());
}

#[embassy_executor::task]
async fn control_task(
    i2c: embassy_rp::Peri<'static, I2C1>,
    scl: embassy_rp::Peri<'static, PIN_7>,
    sda: embassy_rp::Peri<'static, PIN_6>,
    flash: embassy_rp::Peri<'static, FLASH>,
    flash_support: lionel_flash::FlashSupport,
    psram_bytes: Option<u32>,
    // Keep RESETN driven high for the receiver lifetime; dropping this GPIO
    // at the end of main would return it to an input and reset the CMX918.
    _reset: Output<'static>,
    background: embassy_executor::SendSpawner,
) {
    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
    use astra918_firmware::lionel_ui::Screen;
    let control_bus = i2c_bus::Bus::new(i2c, scl, sda);
    let mut chip = Chip::new(control_bus, embassy_time::Delay);
    let codec_ok =
        lionel_codec::initialize(chip.bus_mut(), &mut embassy_time::Delay, Rate::Hz12000)
            .await
            .is_ok();
    let mut flash = Storage::new_blocking(flash);
    let stored = load_settings(&mut flash);
    let saved_sequence = stored.map_or(0, |(_, sequence, _, _)| sequence);
    let saved_slot = stored.map(|(_, _, slot, _)| slot);
    let mut saved_settings = stored.and_then(|(settings, _, _, lionel)| lionel.then_some(settings));
    DURABLE_SETTINGS.lock(|durable| *durable.borrow_mut()=saved_settings);
    background.spawn(storage_task(flash,flash_support,saved_sequence,saved_slot,saved_settings).unwrap());
    SAVED_SEQUENCE.store(saved_sequence,Ordering::Relaxed);
    SAVED_ROTATION.store(saved_settings.map_or(u32::MAX,|s|u32::from(s.rotation)),Ordering::Relaxed);
    let mut receiver = Receiver::default();
    if let Some((settings, _, _, _)) = stored
        && receiver.prepare(settings)
    {
        receiver.finish(true);
    }
    let initial = receiver.applied();
    UI_SETTINGS.lock(|settings| *settings.borrow_mut() = Some((initial, saved_settings)));
    let startup = if codec_ok {
        restart_reception(&mut chip, initial).await
    } else {
        Err(Error::I2c)
    };
    let mut initialized = startup.is_ok();
    let mut pll_unlocked = startup == Err(Error::PllUnlocked);
    RX_FAULT.store(!initialized, Ordering::Release);
    let mut last_fm = if matches!(initial.mode, Mode::Nfm | Mode::Wfm) {
        initial.mode
    } else {
        Mode::Nfm
    };
    let mut retry_at = Instant::now() + Duration::from_secs(2);
    let mut rtc_at = Instant::now();
    let mut rssi_at=Instant::now();
    let mut rtc_initialized = false;
    let mut pending_rds_clock: Option<(u32, lionel_rds::ClockSample, Instant)> = None;
    let mut imu_at = Instant::now();
    let mut imu_address = None;
    let mut imu_zero_samples = 0u8;
    let mut orientation_detector = astra918_firmware::lionel_orientation::Detector::default();
    let mut fairness = RequestFairness::default();
    let mut decoder_original: Option<Settings> = None;
    #[cfg(not(feature = "basic-receiver"))]
    let mut demo_playing = false;
    #[cfg(feature = "basic-receiver")]
    let demo_playing = false;
    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
    let mut drm_monitor: Option<lionel_drm_monitor::Lease> = None;
    let mut seek: Option<astra918_firmware::lionel_tuning::Seek> = None;
    let mut seek_at = Instant::now();
    #[cfg(not(feature = "basic-receiver"))]
    let mut spectrum_previous = None;
    #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
    let mut drive_paused = false;
    loop {
        saved_settings=DURABLE_SETTINGS.lock(|durable| *durable.borrow());
        #[cfg(all(feature = "usb-drive", not(feature = "basic-receiver")))]
        {
            let requested = lionel_usb_drive::REQUESTED.load(Ordering::Acquire);
            if requested && !drive_paused {
                #[cfg(feature = "drm-sd")]
                {
                    drm_monitor = None;
                    lionel_drm_monitor::clear();
                }
                seek = None;
                SEEK_ACTIVE.store(false, Ordering::Release);
                decoder_command(None);
                DRM_CAPTURE.store(0, Ordering::Release);
                DRM_SCANNING.store(false, Ordering::Release);
                let _ = engine(Engine::Stop).await;
                SPEAKER_RATE.store(0, Ordering::Release);
                let _ = with_timeout(Duration::from_millis(150), async {
                    while !SPEAKER_IDLE.load(Ordering::Acquire) { Timer::after_millis(1).await; }
                }).await;
                let _ = lionel_codec::mute(chip.bus_mut(), true).await;
                let _ = chip.mute(true).await;
                let _ = chip.write(0x03, 1).await;
                READY.store(false, Ordering::Release);
                RX_FAULT.store(false, Ordering::Release);
                lionel_usb_drive::start();
                drive_paused = true;
                defmt::info!("USB drive: radio and audio paused");
            }
            if requested {
                CAT_REQUESTS.clear();
                CAT_REPLIES.clear();
                while UI_REQUESTS.try_receive().is_ok() { reply_to_ui(false); }
                Timer::after_millis(10).await;
                continue;
            }
            if drive_paused {
                lionel_usb_drive::stop().await;
                #[cfg(feature = "drm-hf-audio")]
                USB_OFFLINE.sender().send(false);
                let restored = restart_reception(&mut chip, receiver.applied()).await;
                initialized = restored.is_ok();
                pll_unlocked = restored == Err(Error::PllUnlocked);
                RX_FAULT.store(!initialized, Ordering::Release);
                drive_paused = false;
                defmt::info!("USB drive: radio resumed={}", initialized);
            }
        }
        let sleep = POWER_STANDBY_REQUEST.load(Ordering::Acquire);
        if sleep != STANDBY.load(Ordering::Acquire) {
            if sleep {
                #[cfg(not(feature = "basic-receiver"))]
                { demo_playing = false; }
                #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
                {
                    drm_monitor = None;
                    lionel_drm_monitor::clear();
                }
                QUICK_MUTED.store(false,Ordering::Release);
                seek = None; SEEK_ACTIVE.store(false, Ordering::Release);
                decoder_command(None);
                let _ = engine(Engine::Stop).await;
                DRM_CAPTURE.store(0, Ordering::Release);
                DRM_SCANNING.store(false, Ordering::Release);
                #[cfg(feature = "drm-hf-audio")]
                USB_OFFLINE.sender().send(false);
                SPEAKER_RATE.store(0, Ordering::Release);
                let _ = with_timeout(Duration::from_millis(150), async {
                    while !SPEAKER_IDLE.load(Ordering::Acquire) { Timer::after_millis(1).await; }
                }).await;
                let _ = lionel_codec::mute(chip.bus_mut(), true).await;
                let _ = chip.mute(true).await;
                let _ = chip.write(0x03, 1).await;
                READY.store(false, Ordering::Release);
                RX_FAULT.store(false, Ordering::Release);
                AUDIO.lock(|q| q.borrow_mut().clear());
                if let Some(original) = decoder_original.take() {
                    let restored = astra918_firmware::lionel_decoder::restore_station_settings(receiver.applied(), original);
                    if receiver.prepare(restored) { receiver.finish(true); }
                }
                let current = receiver.applied();
                if saved_settings != Some(current) || drm_favorites_dirty() || STORAGE_BUSY.load(Ordering::Acquire) {
                    request_save(current);
                    let _=with_timeout(Duration::from_secs(15),async {
                        while STORAGE_BUSY.load(Ordering::Acquire) {Timer::after_millis(10).await;}
                    }).await;
                    saved_settings=DURABLE_SETTINGS.lock(|durable| *durable.borrow());
                }
                UI_SETTINGS.lock(|s| *s.borrow_mut() = Some((current, saved_settings)));
                initialized = false;
                STANDBY.store(true, Ordering::Release);
                defmt::info!("power: standby ready; USB may keep the logo powered");
            } else {
                let current = receiver.applied();
                let result = match lionel_codec::initialize(
                    chip.bus_mut(), &mut embassy_time::Delay, Rate::Hz12000
                ).await {
                    Ok(()) => restart_reception(&mut chip, current).await,
                    Err(_) => Err(Error::I2c),
                };
                initialized = result.is_ok();
                pll_unlocked = result == Err(Error::PllUnlocked);
                RX_FAULT.store(!initialized, Ordering::Release);
                STANDBY.store(false, Ordering::Release);
                defmt::info!("power: wake ready={}", initialized);
            }
        }
        if STANDBY.load(Ordering::Acquire) {
            while UI_REQUESTS.try_receive().is_ok() { reply_to_ui(false); }
            if let Ok(command) = CAT_REQUESTS.try_receive() {
                let reply = if command == Command::Power {
                    String::try_from("PS0;").unwrap()
                } else if lionel_cat::candidate(receiver.applied(), command, last_fm).is_some() {
                    String::try_from("?;").unwrap()
                } else { lionel_cat::reply(receiver.applied(), command) };
                CAT_REPLIES.send(reply).await;
            }
            Timer::after_millis(25).await;
            continue;
        }
        #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
        if drm_monitor.as_ref().is_some_and(|lease| !lease.active()
            || PANEL_SCREEN.load(Ordering::Acquire) != Screen::Home as u32)
        {
            drm_monitor = None;
            let result = lionel_drm_monitor::tune(&mut chip, receiver.applied(), 0).await;
            initialized = result.is_ok();
            pll_unlocked = result == Err(Error::PllUnlocked);
            RX_FAULT.store(!initialized, Ordering::Release);
        }
        if Instant::now() >= imu_at {
            if imu_address.is_none() {
                imu_address = match with_timeout(
                    Duration::from_millis(50),
                    astra918_firmware::lionel_orientation::initialize(chip.bus_mut()),
                )
                .await
                {
                    Ok(Ok(value)) => value,
                    _ => None,
                };
                IMU_ADDRESS.store(imu_address.map_or(0, u32::from), Ordering::Relaxed);
            }
            if let Some(address) = imu_address {
                match with_timeout(
                    Duration::from_millis(30),
                    astra918_firmware::lionel_orientation::sample(chip.bus_mut(), address),
                )
                .await
                {
                    Ok(Ok([0, 0, 0])) => {
                        // A working accelerometer at rest still sees gravity.
                        // Allow startup settling, then reinitialize a stalled IMU.
                        imu_zero_samples += 1;
                        if imu_zero_samples >= 5 {
                            imu_zero_samples = 0;
                            IMU_ERRORS.fetch_add(1, Ordering::Relaxed);
                            imu_address = None;
                            IMU_ADDRESS.store(0, Ordering::Relaxed);
                        }
                    }
                    Ok(Ok(axes)) => {
                        imu_zero_samples = 0;
                        for (axis, value) in IMU_AXES.iter().zip(axes) {
                            axis.store(i32::from(value), Ordering::Relaxed);
                        }
                        IMU_SAMPLES.fetch_add(1, Ordering::Relaxed);
                        AUTO_ORIENTATION.store(
                            u32::from(orientation_detector.update(axes)),
                            Ordering::Relaxed,
                        );
                    }
                    _ => {
                        imu_zero_samples = 0;
                        IMU_ERRORS.fetch_add(1, Ordering::Relaxed);
                        imu_address = None;
                        IMU_ADDRESS.store(0, Ordering::Relaxed);
                    }
                }
            }
            imu_at = Instant::now() + Duration::from_millis(100);
        }
        if let Some((generation, clock, when)) = pending_rds_clock {
            let now = Instant::now();
            if !receiver.applied().clock_autoset || !clock.is_fresh(now.as_micros())
                || seek.is_some() || generation != DECODER_COMMAND.load(Ordering::Acquire)
            {
                pending_rds_clock = None;
            } else if now >= when {
                pending_rds_clock = None;
                if now.duration_since(when).as_millis() >= 10 {
                    // A long control transaction missed this edge. Continue
                    // serving touch and radio while waiting for the next one.
                    if let Some(at) = clock.restart_at(now.as_micros()) {
                        pending_rds_clock = Some((generation, clock, Instant::from_micros(at)));
                    }
                } else if let Some(utc) = clock.utc_at(now.as_micros()) {
                    let ok = matches!(with_timeout(Duration::from_millis(20),
                        astra918_firmware::lionel_rtc::set_phase_aligned_utc(chip.bus_mut(), utc)
                    ).await, Ok(Ok(true)));
                    rtc_initialized = ok;
                    if ok {
                        let time = astra918_firmware::lionel_rtc::Time {
                            hour: utc.hour, minute: utc.minute, second: utc.second, valid: true,
                        };
                        let edge = clock.second_edge(now.as_micros());
                        observe_decoder_utc_at(Some(astra918_firmware::lionel_rtc::Reading {
                            time, weekday: Some(utc.weekday), utc: Some(utc),
                        }), true, edge);
                        rtc_at = Instant::from_micros(edge + 1_005_000);
                    } else {
                        // Initialization clears STOP even if the transfer
                        // timed out after resetting the prescaler.
                        rtc_at = Instant::now();
                    }
                    DECODER_CLOCK_STATE.store(if ok { 1 } else { 2 }, Ordering::Release);
                }
            }
        }
        if Instant::now() >= rtc_at {
            if !rtc_initialized {
                rtc_initialized = matches!(
                    with_timeout(
                        Duration::from_millis(30),
                        astra918_firmware::lionel_rtc::initialize(chip.bus_mut())
                    )
                    .await,
                    Ok(Ok(()))
                );
            }
            let clock = if rtc_initialized {
                match with_timeout(
                    Duration::from_millis(30),
                    astra918_firmware::lionel_rtc::read(chip.bus_mut()),
                )
                .await
                {
                    Ok(Ok(value)) => value,
                    _ => {
                        rtc_initialized = false;
                        None
                    }
                }
            } else {
                None
            };
            observe_decoder_utc(clock, false);
            let kind =
                DecoderKind::from_code(DECODER_COMMAND.load(Ordering::Acquire) & DECODER_MASK);
            let poll_ms = if kind.and_then(DecoderKind::slot_period_us).is_some() {
                125
            } else {
                1000
            };
            rtc_at = Instant::now() + Duration::from_millis(poll_ms);
        }
        if Instant::now()>=rssi_at {
            let value=if READY.load(Ordering::Acquire) {
                match with_timeout(Duration::from_millis(10),chip.status()).await {
                    Ok(Ok((_,rssi)))=>i32::from(rssi), _=>i32::MIN,
                }
            } else { i32::MIN };
            RSSI_Q4.store(value,Ordering::Relaxed);
            rssi_at=Instant::now()+Duration::from_millis(50);
        }
        if !SEEK_ACTIVE.load(Ordering::Acquire) {
            if seek.take().is_some() { defmt::info!("seek cancelled"); }
        }
        if seek.is_some() && Instant::now() >= seek_at {
            let current = receiver.applied();
            let search = seek.as_mut().unwrap();
            let locked = matches!(with_timeout(Duration::from_millis(20), chip.status()).await,
                Ok(Ok((status, _))) if status & 8 != 0);
            if !SEEK_ACTIVE.load(Ordering::Acquire) {
                continue;
            }
            let level = SIGNAL_LEVEL.load(Ordering::Relaxed) as u8;
            let noise = FM_SEEK_NOISE.load(Ordering::Relaxed);
            let dc = FM_SEEK_DC.load(Ordering::Relaxed);
            let found = search.observe(locked, level, noise, dc);
            defmt::info!("seek hz={} level={} noise={} dc={} locked={} found={}",
                current.frequency, level, noise, dc, locked, found);
            if found {
                seek = None;
                SEEK_ACTIVE.store(false, Ordering::Release);
            } else if !search.confirming() {
                if let Some(frequency) = search.next_frequency(current.frequency) {
                    let next = Settings { frequency, ..current };
                    let accepted = receiver.prepare(next)
                        && apply(&mut chip, current, next, initialized).await.is_ok();
                    receiver.finish(accepted);
                    if accepted {
                        UI_SETTINGS.lock(|s| *s.borrow_mut() = Some((next, DURABLE_SETTINGS.lock(|value| *value.borrow()))));
                    } else {
                        seek = None;
                        SEEK_ACTIVE.store(false, Ordering::Release);
                        RX_FAULT.store(true, Ordering::Release);
                        initialized = false;
                        let _ = engine(Engine::Stop).await;
                        SPEAKER_RATE.store(0, Ordering::Release);
                    }
                } else {
                    seek = None;
                    SEEK_ACTIVE.store(false, Ordering::Release);
                }
            }
            seek_at = Instant::now() + Duration::from_millis(150);
        }
        // Check the deadline before polling request queues so continuous CAT
        // traffic cannot indefinitely postpone receiver recovery.
        if Instant::now() >= retry_at {
            if !demo_playing && !pll_unlocked && !READY.load(Ordering::Acquire) && !DRM_SCANNING.load(Ordering::Acquire) {
                RX_FAULT.store(false, Ordering::Release);
                let current = receiver.applied();
                let result = match lionel_codec::initialize(
                    chip.bus_mut(),
                    &mut embassy_time::Delay,
                    Rate::Hz12000,
                )
                .await
                {
                    Ok(()) => restart_reception(&mut chip, current).await,
                    Err(_) => Err(Error::I2c),
                };
                initialized = result.is_ok();
                pll_unlocked = result == Err(Error::PllUnlocked);
                RX_FAULT.store(!initialized, Ordering::Release);
                #[cfg(not(feature = "basic-receiver"))]
                if drm_capture() == Some(DecoderKind::Spectrum) {
                    spectrum_previous = initialized.then_some(current.frequency);
                    lionel_spectrum_runtime::TUNED.store(
                        spectrum_previous.unwrap_or(0), Ordering::Release,
                    );
                }
            }
            // Measure the delay from completion, so a slow failed attempt
            // cannot immediately start another and starve control requests.
            retry_at = Instant::now() + Duration::from_secs(2);
            continue;
        }
        // Core 1 publishes hops without registering the radio's interrupt
        // executor waker. A remote wake would pend its IRQ on the wrong core.
        #[cfg(not(feature = "basic-receiver"))]
        let sweeping = drm_capture() == Some(DecoderKind::Spectrum);
        #[cfg(feature = "basic-receiver")]
        let sweeping = false;
        #[cfg(not(feature = "basic-receiver"))]
        if sweeping && UI_REQUESTS.is_empty() && CAT_REQUESTS.is_empty()
            && let Some((command, plan, hz)) = lionel_spectrum_runtime::HOP.try_take()
            && command == DECODER_COMMAND.load(Ordering::Acquire)
            && plan == lionel_spectrum_runtime::PLAN.load(Ordering::Acquire)
        {
            lionel_spectrum_runtime::TUNED.store(0, Ordering::Release);
            let locked = lionel_spectrum_runtime::hop(
                &mut chip, receiver.applied(), &mut spectrum_previous, hz,
            ).await;
            if locked {
                lionel_spectrum_runtime::TUNED.store(hz, Ordering::Release);
            }
            lionel_spectrum_runtime::HOP_RESULT.signal((command, plan, hz, locked));
            cortex_m::asm::sev();
            continue;
        }
        let mut next_poll = retry_at.min(rtc_at).min(imu_at).min(rssi_at);
        if let Some((_, _, when)) = pending_rds_clock { next_poll = next_poll.min(when); }
        if seek.is_some() {
            next_poll = next_poll.min(seek_at);
        }
        if sweeping {
            next_poll = next_poll.min(Instant::now() + Duration::from_millis(1));
        }
        let prefer_ui = fairness.prefer_ui();
        let request = match select(
            astra918_firmware::lionel::select_fair(
                CAT_REQUESTS.receive(),
                UI_REQUESTS.receive(),
                prefer_ui,
            ),
            select(Timer::at(next_poll), SEEK_CANCEL.wait()),
        ).await {
            Either::First(request) => {
                fairness.served(matches!(request, Either::Second(_)));
                request
            }
            Either::Second(_) => continue,
        };
        let current = receiver.applied();
        #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
        if let Either::First(Command::DrmMonitor(requested)) = request {
            let supported = psram_bytes.is_some_and(|bytes| bytes >= lionel_drm_runtime::MIN_PSRAM_BYTES);
            let idle = drm_monitor.is_some() || (PANEL_SCREEN.load(Ordering::Acquire) == Screen::Home as u32
                && DECODER_COMMAND.load(Ordering::Acquire) & DECODER_MASK == 0
                && !SEEK_ACTIVE.load(Ordering::Acquire) && drm_capture().is_none());
            if !supported || requested.is_some_and(|hz| hz != 0 && !idle) {
                CAT_REPLIES.send(String::try_from("?;").unwrap()).await;
                continue;
            }
            if let Some(hz) = requested.filter(|&hz| hz != 0 || drm_monitor.is_some()) {
                if hz != 0 && drm_monitor.is_none() {
                    drm_monitor = Some(lionel_drm_monitor::Lease::new());
                }
                let result = lionel_drm_monitor::tune(&mut chip, current, hz).await;
                let tune_failed = hz != 0 && result.is_err();
                let result = if tune_failed {
                    lionel_drm_monitor::tune(&mut chip, current, 0).await
                } else { result };
                if hz == 0 || tune_failed {
                    drm_monitor = None;
                }
                initialized = result.is_ok();
                pll_unlocked = result == Err(Error::PllUnlocked);
                RX_FAULT.store(!initialized, Ordering::Release);
                if tune_failed {
                    CAT_REPLIES.send(String::try_from("ZZDRERR;").unwrap()).await;
                    continue;
                }
            }
            if let Some(lease) = &mut drm_monitor {
                lease.renew();
            }
            CAT_REPLIES.send(lionel_drm_monitor::reply()).await;
            continue;
        }
        if let Either::Second(UiRequest::QuickMute(muted))=request {
            let ok=matches!(with_timeout(Duration::from_millis(20),lionel_codec::mute(chip.bus_mut(),muted || current.muted)).await,Ok(Ok(())));
            if ok { QUICK_MUTED.store(muted,Ordering::Release); }
            defmt::info!("quick audio mute={} ok={}",muted,ok);
            reply_to_ui(ok); continue;
        }
        if let Either::Second(UiRequest::Seek(up)) = request {
            let accepted = current.mode == Mode::Wfm && READY.load(Ordering::Acquire)
                && decoder_original.is_none();
            if accepted {
                SEEK_ACTIVE.store(true, Ordering::Release);
                let mut search = astra918_firmware::lionel_tuning::Seek::new(current.frequency, up, current.tuning_step());
                if let Some(frequency) = search.next_frequency(current.frequency) {
                    let next = Settings { frequency, ..current };
                    let ok = receiver.prepare(next) && apply(&mut chip, current, next, initialized).await.is_ok();
                    receiver.finish(ok);
                    if ok {
                        UI_SETTINGS.lock(|s| *s.borrow_mut() = Some((next, DURABLE_SETTINGS.lock(|value| *value.borrow()))));
                        seek = Some(search);
                        seek_at = Instant::now() + Duration::from_millis(150);
                    } else {
                        SEEK_ACTIVE.store(false, Ordering::Release);
                        let _ = engine(Engine::Stop).await;
                        SPEAKER_RATE.store(0, Ordering::Release);
                        initialized = apply(&mut chip, next, current, false).await.is_ok()
                            && activate_stream(current);
                        RX_FAULT.store(!initialized, Ordering::Release);
                    }
                    reply_to_ui(ok);
                } else {
                    SEEK_ACTIVE.store(false, Ordering::Release);
                    reply_to_ui(false);
                }
            } else { reply_to_ui(false); }
            continue;
        }
        // A manual radio/decoder/time action cancels an ongoing search;
        // read-only CAT queries leave it running.
        if matches!(request, Either::Second(ui) if !matches!(ui, UiRequest::DecoderTime(_, _)))
            || matches!(request, Either::First(Command::Frequency(Some(_)) | Command::Mode(Some(_)) | Command::Width(Some(_))))
        {
            seek = None;
            SEEK_ACTIVE.store(false, Ordering::Release);
        }
        if let Either::First(Command::Utc(requested)) = request {
            let result = with_timeout(Duration::from_millis(100), async {
                use astra918_firmware::lionel_rtc as rtc;
                if let Some(utc) = requested {
                    pending_rds_clock = None;
                    rtc::initialize(chip.bus_mut()).await.ok()?;
                    if !rtc::set_utc(chip.bus_mut(), utc).await.ok()? { return None; }
                }
                rtc::read(chip.bus_mut()).await.ok().flatten()
            }).await.ok().flatten();
            if result.is_some() && requested.is_some() {
                observe_decoder_utc(result, true);
                decoder_stream_boundary();
                rtc_initialized = true;
                rtc_at = Instant::now() + Duration::from_secs(1);
            }
            CAT_REPLIES.send(lionel_cat::utc_reply(result.and_then(|reading| reading.utc))).await;
            continue;
        }
        if let Either::Second(UiRequest::DecoderTime(generation, source)) = request {
            if !current.clock_autoset || seek.is_some()
                || generation != DECODER_COMMAND.load(Ordering::Acquire)
            {
                reply_to_ui(false);
                continue;
            }
            let now = Instant::now().as_micros();
            let utc = match source {
                BroadcastClock::Pulse(utc, at) => (now.saturating_sub(at) < 500_000).then_some(utc),
                BroadcastClock::Minute(clock) => clock.utc_at(now),
                BroadcastClock::Rds(clock) => {
                    pending_rds_clock = clock.restart_at(now).map(|at| (generation, clock, Instant::from_micros(at)));
                    reply_to_ui(pending_rds_clock.is_some());
                    continue;
                }
            };
            let mut ok = false;
            if let Some(utc) = utc {
                ok = matches!(
                    with_timeout(
                        Duration::from_millis(50),
                        astra918_firmware::lionel_rtc::set_utc(chip.bus_mut(), utc)
                    )
                    .await,
                    Ok(Ok(true))
                );
                if ok {
                    let clock = Some(astra918_firmware::lionel_rtc::Reading {
                        time: astra918_firmware::lionel_rtc::Time {
                            hour: utc.hour,
                            minute: utc.minute,
                            second: utc.second,
                            valid: true,
                        },
                        weekday: Some(utc.weekday),
                        utc: Some(utc),
                    });
                    observe_decoder_utc(clock, true);
                    rtc_at = Instant::now() + Duration::from_secs(1);
                }
            }
            DECODER_CLOCK_STATE.store(if ok { 1 } else { 2 }, Ordering::Release);
            reply_to_ui(ok);
            continue;
        }
        #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
        if let Either::Second(UiRequest::DrmScan(spot)) = request {
            let was_scanning = DRM_SCANNING.load(Ordering::Acquire);
            if let Some(hz) = spot {
                if !psram_bytes.is_some_and(|bytes| bytes >= lionel_drm_runtime::MIN_PSRAM_BYTES)
                    || !was_scanning && drm_capture().is_some()
                {
                    reply_to_ui(false);
                    continue;
                }
                decoder_command(None);
                DRM_SCANNING.store(true, Ordering::Release);
                DRM_CAPTURE.store(DecoderKind::DrmHf as u32, Ordering::Release);
                let result = restart_reception(&mut chip, Settings { frequency: hz, ..current }).await;
                initialized = result.is_ok();
                pll_unlocked = result == Err(Error::PllUnlocked);
                RX_FAULT.store(!initialized, Ordering::Release);
                if initialized { decoder_command(Some(DecoderKind::DrmHf)); }
                defmt::info!("DRM scan tune hz={} ready={}", hz, initialized);
                reply_to_ui(initialized);
            } else if was_scanning {
                decoder_command(None);
                DRM_CAPTURE.store(0, Ordering::Release);
                DRM_SCANNING.store(false, Ordering::Release);
                let restored = restart_reception(&mut chip, current).await;
                initialized = restored.is_ok();
                pll_unlocked = restored == Err(Error::PllUnlocked);
                RX_FAULT.store(!initialized, Ordering::Release);
                reply_to_ui(initialized || pll_unlocked);
            } else {
                reply_to_ui(true);
            }
            continue;
        }
        if let Either::Second(UiRequest::Decoder(kind)) = request {
            #[cfg(not(feature = "basic-receiver"))]
            if kind == Some(DecoderKind::CwDemo) || demo_playing {
                let entering = kind == Some(DecoderKind::CwDemo);
                if entering && start_cw_demo(&mut chip, current).await.is_ok() {
                    demo_playing = true;
                    reply_to_ui(true);
                } else {
                    demo_playing = false;
                    let result = restart_reception(&mut chip, current).await;
                    initialized = result.is_ok();
                    pll_unlocked = result == Err(Error::PllUnlocked);
                    RX_FAULT.store(!initialized, Ordering::Release);
                    reply_to_ui(!entering);
                }
                continue;
            }
            let requested = kind.filter(|kind| kind.uses_drm_iq() || *kind == DecoderKind::Spectrum);
            if drm_capture().is_some() || requested.is_some() {
                let supported = requested == Some(DecoderKind::Spectrum) || cfg!(feature = "drm-hf")
                    && psram_bytes.is_some_and(|n| n >= 8 * 1024 * 1024)
                    && (requested.and_then(DecoderKind::drm_capture_mode) != Some(DecoderKind::DrmVhf)
                        || current.frequency >= 40_000_000);
                if requested.is_some() && !supported {
                    reply_to_ui(false);
                    continue;
                }
                #[cfg(not(feature = "basic-receiver"))]
                lionel_spectrum_runtime::TUNED.store(0, Ordering::Release);
                let previous =
                    DRM_CAPTURE.swap(requested.map_or(0, |kind| kind as u32), Ordering::AcqRel);
                let result = restart_reception(&mut chip, current).await;
                if let Err(error) = result {
                    defmt::warn!("I/Q capture transition failed: {} Hz error={}",
                        current.frequency, defmt::Debug2Format(&error));
                    DRM_CAPTURE.store(previous, Ordering::Release);
                    let restored = restart_reception(&mut chip, current).await;
                    initialized = restored.is_ok();
                    pll_unlocked = restored == Err(Error::PllUnlocked);
                } else {
                    initialized = true;
                    pll_unlocked = false;
                    #[cfg(not(feature = "basic-receiver"))]
                    {
                        spectrum_previous = Some(current.frequency);
                        if requested == Some(DecoderKind::Spectrum) {
                            lionel_spectrum_runtime::TUNED.store(current.frequency, Ordering::Release);
                        }
                    }
                    #[cfg(feature = "drm-hf-audio")]
                    USB_OFFLINE.sender().send(requested.is_some_and(|kind| {
                        kind.uses_drm_iq()
                    }));
                }
                RX_FAULT.store(!initialized, Ordering::Release);
                reply_to_ui(result.is_ok());
                continue;
            }
            let desired = match kind {
                Some(kind) => {
                    astra918_firmware::lionel_decoder::station_receiver_settings(current, kind)
                }
                None => decoder_original.map(|original| {
                    astra918_firmware::lionel_decoder::restore_station_settings(current, original)
                }),
            };
            let mut ok = true;
            if let Some(next) = desired {
                if receiver.prepare(next) {
                    let result = apply(&mut chip, current, next, initialized).await;
                    let unlocked = kind.is_none() && result == Err(Error::PllUnlocked);
                    let applied = result.is_ok()
                        && CAPTURE_RUNNING.load(Ordering::Acquire);
                    receiver.finish(applied || unlocked);
                    if applied || unlocked {
                        if kind.is_some() && decoder_original.is_none() {
                            decoder_original = Some(current);
                        }
                        if kind.is_none() {
                            decoder_original = None;
                        }
                        if unlocked {
                            park_unlocked_reception().await;
                            initialized = false;
                        } else {
                            initialized = activate_stream(next);
                        }
                        pll_unlocked = unlocked;
                        UI_SETTINGS
                            .lock(|settings| *settings.borrow_mut() = Some((next, DURABLE_SETTINGS.lock(|value| *value.borrow()))));
                    } else {
                        let _ = engine(Engine::Stop).await;
                        SPEAKER_RATE.store(0, Ordering::Release);
                        let restored = restart_reception(&mut chip, current).await;
                        initialized = restored.is_ok();
                        pll_unlocked = restored == Err(Error::PllUnlocked);
                        RX_FAULT.store(!initialized, Ordering::Release);
                        ok = false;
                    }
                } else if next != current {
                    ok = false;
                }
            } else if kind.is_none() {
                decoder_original = None;
            }
            reply_to_ui(ok);
            continue;
        }
        if let Either::Second(UiRequest::Time(action)) = request {
            pending_rds_clock = None;
            let ok = matches!(
                with_timeout(
                    Duration::from_millis(50),
                    astra918_firmware::lionel_rtc::adjust(chip.bus_mut(), action)
                )
                .await,
                Ok(Ok(true))
            );
            if ok {
                let clock = match with_timeout(
                    Duration::from_millis(30),
                    astra918_firmware::lionel_rtc::read(chip.bus_mut()),
                )
                .await
                {
                    Ok(Ok(value)) => value,
                    _ => None,
                };
                observe_decoder_utc(clock, true);
                decoder_stream_boundary();
            }
            reply_to_ui(ok);
            continue;
        }
        if let Either::Second(UiRequest::Save) = request {
            let current = receiver.applied();
            let durable = decoder_original.map_or(current, |original| {
                astra918_firmware::lionel_decoder::restore_station_settings(current, original)
            });
            let result = if saved_settings==Some(durable) && !drm_favorites_dirty() {true}
                else if flash_support.supported() {request_save(durable);true}
                else {false};
            reply_to_ui(result);
            continue;
        }
        let (command, candidate) = match request {
            Either::First(command) => (
                Some(command),
                if drm_capture().is_some() || demo_playing {
                    None
                } else {
                    lionel_cat::candidate(current, command, last_fm)
                },
            ),
            Either::Second(UiRequest::Edit(edit)) => (None, Some(edit.rebase(current))),
            Either::Second(UiRequest::DecoderPreset(preset)) => (None, Some(preset.tune(current))),
            Either::Second(UiRequest::RdsAf(frequency)) => {
                let mut next = current;
                if current.mode != Mode::Wfm || !next.set_frequency(frequency) {
                    reply_to_ui(false);
                    continue;
                }
                (None, Some(next))
            }
            Either::Second(UiRequest::DrmStation(frequency)) => {
                let mut next = current;
                if next.mode == Mode::Wfm && frequency < 40_000_000 {
                    next.set_mode(Mode::Am);
                }
                (None, next.set_frequency(frequency).then_some(next))
            }
            Either::Second(UiRequest::Seek(_) | UiRequest::QuickMute(_)) => unreachable!(),
            Either::Second(UiRequest::Save) => unreachable!(),
            Either::Second(UiRequest::Time(_)) => unreachable!(),
            Either::Second(UiRequest::Decoder(_)) => unreachable!(),
            Either::Second(UiRequest::DecoderTime(_, _)) => unreachable!(),
            #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
            Either::Second(UiRequest::DrmScan(_)) => unreachable!(),
        };
        let mut response = command
            .map(|command| lionel_cat::reply(current, command))
            .unwrap_or_default();
        let mut accepted = true;
        if let Some(next) = candidate {
            if receiver.prepare(next) {
                // A failed receiver must still accept edits owned by the UI
                // or codec. The periodic retry owns recovery of an unchanged
                // RF path; only an RF edit needs to retry it immediately.
                let rf_edit = astra918_firmware::lionel::requires_rf_restart(current, next, true);
                let reconfigure = apply(&mut chip, current, next, initialized || !rf_edit).await;
                if let Err(error) = reconfigure {
                    defmt::info!("receiver edit failed: mode={} frequency={} error={}",
                        next.mode.index() as u8, next.frequency, defmt::Debug2Format(&error));
                }
                let applied = reconfigure.is_ok() && astra918_firmware::lionel::capture_ready_for_edit(
                        rf_edit,
                        CAPTURE_RUNNING.load(Ordering::Acquire),
                    );
                // The experimental dial includes VCO gaps. Keep the requested
                // frequency visible and saveable when the chip reports no lock.
                let unlocked = reconfigure == Err(Error::PllUnlocked);
                receiver.finish(applied || unlocked);
                if applied || unlocked {
                    if unlocked {
                        park_unlocked_reception().await;
                        initialized = false;
                        pll_unlocked = true;
                    }
                    if matches!(request, Either::Second(UiRequest::RdsAf(_)))
                        && let Some(original) = decoder_original.as_mut()
                    {
                        original.frequency = next.frequency;
                    }
                    if matches!(next.mode, Mode::Nfm | Mode::Wfm) {
                        last_fm = next.mode;
                    }
                    UI_SETTINGS
                        .lock(|settings| *settings.borrow_mut() = Some((next, DURABLE_SETTINGS.lock(|value| *value.borrow()))));
                    if (current.mt63_width, current.mt63_short) != (next.mt63_width, next.mt63_short)
                        && DECODER_COMMAND.load(Ordering::Acquire) & DECODER_MASK == DecoderKind::Mt63 as u32 {
                        decoder_stream_boundary();
                    }
                    if applied && rf_edit {
                        // Capture was checked above; no task can run between
                        // that check and publication on this core.
                        let activated = activate_stream(next);
                        debug_assert!(activated);
                        initialized = true;
                        pll_unlocked = false;
                    }
                    response = command
                        .map(|command| lionel_cat::reply(next, command))
                        .unwrap_or_default();
                } else {
                    let _ = engine(Engine::Stop).await;
                    SPEAKER_RATE.store(0, Ordering::Release);
                    let restored = restart_reception(&mut chip, current).await;
                    initialized = restored.is_ok();
                    pll_unlocked = restored == Err(Error::PllUnlocked);
                    RX_FAULT.store(!initialized, Ordering::Release);
                    response = String::try_from("?;").unwrap();
                    accepted = false;
                }
            } else {
                response = String::try_from("?;").unwrap();
                accepted = false;
            }
        }
        if command.is_some() {
            CAT_REPLIES.send(response).await;
        } else {
            reply_to_ui(accepted);
        }
    }
}
