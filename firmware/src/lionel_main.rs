#![no_std]
#![no_main]
//! Receiver and UI run on core 0; decoder framework runs on core 1.

mod capture;
mod i2c_bus;
mod lcd;
mod lcd_init;
mod lionel_cat_usb;
mod lionel_device_info;
mod lionel_flash;
#[cfg(feature = "drm-hf")]
mod lionel_drm_runtime;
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
    lionel_decoder::{AudioBlock, BLOCK_SAMPLES, DecoderKind, DecoderResult, StreamTracker},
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
    SWI_IRQ_0 => RealtimeInterrupt;
    SWI_IRQ_1 => UsbAudioInterrupt;
    SWI_IRQ_2 => ControlInterrupt;
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
    PIO0_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO0>;
    PIO2_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO2>;
    PIO1_IRQ_0 => embassy_rp::pio::InterruptHandler<PIO1>;
    DMA_IRQ_0 => lcd::DmaInterrupt, speaker::DmaInterrupt;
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

type UsbDriver = usb::Driver<'static, USB>;
type AudioIn = usb::Endpoint<'static, USB, usb::In>;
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
static FM_ANALYSIS_UPDATES: AtomicU32 = AtomicU32::new(0);
static FM_WORK_BLOCKS: AtomicU32 = AtomicU32::new(0);
static FM_WORK_GAPS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "drm-hf")]
static DRM_SPECTRUM_UPDATES: AtomicU32 = AtomicU32::new(0);
static SPEAKER_DMA_STALLS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_PIO_STALLS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_CORRECTION_PPM: AtomicI32 = AtomicI32::new(0);

static USB_EPOCH: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "drm-hf-audio")]
static USB_OFFLINE: embassy_sync::watch::Watch<CriticalSectionRawMutex, bool, 3> =
    embassy_sync::watch::Watch::new_with(false);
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
static RTC_TIME: Shared<Option<astra918_firmware::lionel_rtc::Time>> =
    Mutex::new(RefCell::new(None));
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
static TOUCH_READY: AtomicBool = AtomicBool::new(false);
static TOUCH_IRQ: Signal<CriticalSectionRawMutex, u64> = Signal::new();
#[cfg(feature = "basic-receiver")]
static LCD_TOUCH_BUS: embassy_sync::mutex::Mutex<CriticalSectionRawMutex, ()> =
    embassy_sync::mutex::Mutex::new(());
static TOUCH_DROPPED: AtomicU32 = AtomicU32::new(0);
static TOUCH_EVENTS: Channel<
    CriticalSectionRawMutex,
    (u64, astra918_firmware::lionel_touch::Contact),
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
    DecoderTime(lionel_dcf77::DateTime, u64),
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
static SAVE_PENDING: Shared<Option<Settings>> = Mutex::new(RefCell::new(None));
static SAVE_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static STORAGE_BUSY: AtomicBool = AtomicBool::new(false);
static STORAGE_FAILED: AtomicBool = AtomicBool::new(false);
fn request_save(settings:Settings) {
    SAVE_PENDING.lock(|pending| *pending.borrow_mut()=Some(settings));
    STORAGE_FAILED.store(false,Ordering::Release);STORAGE_BUSY.store(true,Ordering::Release);SAVE_WAKE.signal(());
}
static UI_REQUESTS: Channel<CriticalSectionRawMutex, UiRequest, 1> = Channel::new();
static UI_REPLY: Signal<CriticalSectionRawMutex, bool> = Signal::new();

// Low 4 bits select the decoder; upper bits identify the stream generation.
// Queue sends are nonblocking: a slow decoder can never stall the receiver.
const DECODER_MASK: u32 = 31;
static DRM_CAPTURE: AtomicU32 = AtomicU32::new(0);

fn drm_capture() -> Option<DecoderKind> {
    DecoderKind::from_code(DRM_CAPTURE.load(Ordering::Acquire))
}
static DECODER_COMMAND: AtomicU32 = AtomicU32::new(0);
// Retain only the channel type's minimum capacity in the basic build.
// No decoder runs or claims a workspace in that configuration.
const DECODER_AUDIO_CAPACITY: usize = if cfg!(feature = "basic-receiver") {
    1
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
static FM_REPORT: Signal<CriticalSectionRawMutex, (u32, astra918_firmware::lionel_analyzer::FmReport)> =
    Signal::new();
static DECODER_CLOCK: Channel<
    CriticalSectionRawMutex,
    (u32, lionel_dcf77::DateTime, u64),
    DECODER_CLOCK_CAPACITY,
> = Channel::new();
static DECODER_DROPPED: AtomicU32 = AtomicU32::new(0);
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

struct Workspace;

impl Workspace {
    fn try_acquire() -> Option<Self> {
        WORKSPACE_IN_USE.compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok().map(|_| Self)
    }

    fn words(&mut self) -> &mut [MaybeUninit<u64>] {
        let start = &raw mut __decoder_workspace_start;
        let end = (&raw const __decoder_workspace_end).addr();
        let words = (end - start.addr()) / size_of::<MaybeUninit<u64>>();
        // SAFETY: The linker reserves aligned storage below the protected
        // core-0 stack. The guard gives this borrow exclusive access.
        unsafe { core::slice::from_raw_parts_mut(start, words) }
    }

    fn decoder(&mut self) -> &mut [MaybeUninit<u64>] {
        #[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
        WORKSPACE_FRAME_VALID.store(false, Ordering::Relaxed);
        self.words()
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

struct TimedSession<'a> {
    decoder: TimedDecoder<'a>,
    history: &'a mut [i16],
    messages: heapless::Vec<lionel_ft8::Message, 16>,
}

impl<'a> TimedSession<'a> {
    fn new(memory: &'a mut [MaybeUninit<u64>], kind: DecoderKind) -> Option<Self> {
        const HISTORY_SAMPLES: usize = 12_000;
        const HISTORY_WORDS: usize = HISTORY_SAMPLES * size_of::<i16>() / size_of::<u64>();
        let (history, state) = memory.split_at_mut_checked(HISTORY_WORDS)?;
        let decoder = match kind {
            DecoderKind::Wspr => TimedDecoder::Wspr(lionel_wspr::Decoder::new(state)?),
            DecoderKind::Fst4w => TimedDecoder::Fst4w(lionel_fst4w::Decoder::new(state)?),
            DecoderKind::Js8 => {
                TimedDecoder::Js8(astra918_firmware::lionel_js8::Decoder::new(state)?)
            }
            _ => TimedDecoder::Ft(lionel_ft8::Decoder::new(state, kind == DecoderKind::Ft4)?),
        };
        history.fill(MaybeUninit::new(0));
        // SAFETY: The words above were initialized. Every i16 bit pattern is valid
        // and the word alignment also satisfies i16.
        let history = unsafe {
            core::slice::from_raw_parts_mut(history.as_mut_ptr().cast(), HISTORY_SAMPLES)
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
    Rds(lionel_rds::Decoder, astra918_firmware::lionel_dsp::FmMultiplex),
    Fm(astra918_firmware::lionel_analyzer::FmAnalyzer, astra918_firmware::lionel_dsp::FmMultiplex),
    Cw(astra918_firmware::lionel_cw::Decoder),
    Sitor(astra918_firmware::lionel_sitor::Decoder),
}

impl<'a> DecoderSession<'a> {
    fn new(workspace: &'a mut [MaybeUninit<u64>], kind: DecoderKind) -> Self {
        match kind {
            DecoderKind::Dcf77 => Self::TimePulse(Default::default(), None),
            DecoderKind::Als162 => Self::TimePulse(Default::default(), Some(Default::default())),
            _ if kind.is_efr() => Self::Efr(Default::default()),
            DecoderKind::Ddh47 | DecoderKind::Ddk2 | DecoderKind::Ddh7
            | DecoderKind::Ddk9 | DecoderKind::Ddh9 | DecoderKind::Ddh8 => {
                Self::Rtty(astra918_firmware::lionel_rtty::Decoder::new(kind.rtty_shift().unwrap()))
            }
            DecoderKind::Rds => Self::Rds(Default::default(), Default::default()),
            DecoderKind::FmAnalysis => Self::Fm(Default::default(), Default::default()),
            DecoderKind::Cw => Self::Cw(Default::default()),
            DecoderKind::Sitor => Self::Sitor(Default::default()),
            _ if kind.slot_period_us().is_some() => {
                TimedSession::new(workspace, kind).map_or(Self::Idle, Self::Timed)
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

    fn messages(
        &mut self,
        slot: u64,
        active: impl Fn() -> bool,
    ) -> heapless::Vec<lionel_ft8::Message, 16> {
        match self {
            Self::Ft(decoder) => {
                decoder.prepare();
                let mut messages = heapless::Vec::new();
                while active() {
                    let Some(message) = decoder.next_message() else {
                        break;
                    };
                    if messages.push(message).is_err() {
                        break;
                    }
                }
                messages
            }
            Self::Wspr(decoder) => decoder.decode(active),
            Self::Fst4w(decoder) => decoder.decode(active),
            Self::Js8(decoder) => decoder.messages(slot, active),
        }
    }
}

// Anchor each UTC second to the first RTC poll that observes its edge.
static DECODER_UTC: Shared<Option<(u32, u64)>> = Mutex::new(RefCell::new(None));

fn observe_decoder_utc(clock: Option<astra918_firmware::lionel_rtc::Time>, reset: bool) {
    let seconds = clock
        .filter(|t| t.valid)
        .map(|t| u32::from(t.hour) * 3600 + u32::from(t.minute) * 60 + u32::from(t.second));
    let now = Instant::now().as_micros();
    DECODER_UTC.lock(|value| {
        let mut phase = value.borrow_mut();
        match seconds {
            Some(seconds) if reset || phase.is_none_or(|(old, _)| old != seconds) => {
                *phase = Some((seconds, now));
            }
            None => *phase = None,
            _ => {}
        }
    });
}

fn decoder_core() -> ! {
    DECODER_CORE_READY.store(true, Ordering::Release);
    loop {
        let command = DECODER_COMMAND.load(Ordering::Acquire);
        if let Some(kind) = DecoderKind::from_code(command & DECODER_MASK) {
            let needs_workspace = kind.slot_period_us().is_some()
                || kind.is_freedv() || matches!(kind, DecoderKind::DrmHf | DecoderKind::DrmVhf);
            if !needs_workspace {
                decode_selection(&mut [], command, kind);
                continue;
            }
            if let Some(mut workspace) = Workspace::try_acquire() {
                decode_selection(workspace.decoder(), command, kind);
                continue;
            }
        }
        // SIO interrupts still support the flash driver's pause/resume handshake.
        cortex_m::asm::wfe();
    }
}

fn decode_selection(workspace: &mut [MaybeUninit<u64>], command: u32, kind: DecoderKind) {
    #[cfg(feature = "drm-hf")]
    if kind.uses_drm_iq() {
        match kind {
            DecoderKind::DrmHf => lionel_drm_runtime::receive(command, &DECODER_COMMAND, workspace),
            DecoderKind::DrmVhf => lionel_drm_runtime::receive_mode_e(
                command, &DECODER_COMMAND, &DECODER_DROPPED, workspace,
            ),
            DecoderKind::DrmSpectrumB | DecoderKind::DrmSpectrumE => {
                let profile = kind.drm_spectrum_profile().unwrap();
                lionel_drm_runtime::analyze_spectrum(command, &DECODER_COMMAND, profile)
            }
            DecoderKind::DrmInfoB => {
                lionel_drm_runtime::scan_hf_live(command, &DECODER_COMMAND)
            }
            DecoderKind::DrmInfoE => {
                lionel_drm_runtime::scan_mode_e_live(command, &DECODER_COMMAND)
            }
            _ => unreachable!(),
        }
        return;
    }
    #[cfg(feature = "freedv")]
    if kind.is_freedv() {
        lionel_freedv_runtime::receive(workspace, command, kind);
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
    let mut session = DecoderSession::new(workspace, kind);
    let mut timed_head = 0usize;
    let mut timed_len = 0usize;
    let mut timed_slot: Option<u64> = None;
    let mut timed_collecting = false;
    let mut timed_result_ready = false;
    let mut timed_wrong_mode = false;
    let mut last_report = 0u32;
    while command == DECODER_COMMAND.load(Ordering::Acquire) {
        if announcement_pending {
            announcement_pending = DECODER_RESULTS
                .try_send(DecoderResult::placeholder(command, kind))
                .is_err();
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
                            let _ = DECODER_CLOCK.try_send((command, utc, block.capture_read_us));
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
                            let _ = DECODER_CLOCK.try_send((command, utc, block.capture_read_us));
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
                        efr.framer.errors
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
                if !continuous {
                    timed_head = 0;
                    timed_len = 0;
                    timed_slot = None;
                    timed_collecting = false;
                }
                let usb_only = matches!(
                    kind,
                    DecoderKind::Wspr | DecoderKind::Fst4w | DecoderKind::Js8
                );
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
                if wanted != last_page && timed_result_ready {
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
                let slot = phase.and_then(|(seconds, observed_us)| {
                    kind.utc_slot(seconds, observed_us, block.capture_read_us)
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
                }
                if let Some(slot) = slot {
                    let slots_per_day = 86_400_000_000 / period_us;
                    let next_slot = |old| (old + 1) % slots_per_day;
                    // An RTC phase update may briefly put a queued sample back
                    // in the preceding slot near an edge. Keep the active slot.
                    if timed_slot != Some(slot) && timed_slot != Some(next_slot(slot)) {
                        let was_tracking = timed_slot.is_some();
                        timed_slot = Some(slot);
                        timed_collecting = false;
                        if was_tracking && timed_len == timed_history.len() {
                            decoder.reset();
                            timed_collecting = true;
                            // RTC reads are not aligned to the second. The prior
                            // second covers the possible observation delay.
                            for k in 0..timed_len {
                                let sample = timed_history[(timed_head + k) % timed_history.len()];
                                decoder.push(sample);
                            }
                            if !timed_result_ready {
                                let mut text = String::new();
                                let _ = text.push_str("RECEIVING");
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
                }
                for sample in &block.samples[..usize::from(block.len)] {
                    timed_history[timed_head] = *sample;
                    timed_head = (timed_head + 1) % timed_history.len();
                    timed_len = (timed_len + 1).min(timed_history.len());
                    if timed_collecting && decoder.push(*sample) {
                        timed_collecting = false;
                        *timed_messages = decoder.messages(timed_slot.unwrap_or(0), || {
                            DECODER_COMMAND.load(Ordering::Acquire) == command
                        });
                        timed_result_ready = true;
                        last_page = u32::MAX;
                    }
                }
            } else if let DecoderSession::Cw(cw) = &mut session {
                if !continuous {
                    *cw = astra918_firmware::lionel_cw::Decoder::default();
                }
                if block.mode == Mode::Cw && block.sample_rate == 12_000 {
                    let mut updated = false;
                    for sample in &block.samples[..usize::from(block.len)] {
                        updated |= cw.push(*sample);
                    }
                    if updated {
                        let mut text = String::new();
                        let _ = text.push_str(cw.text());
                        let _ = DECODER_RESULTS.try_send(DecoderResult {
                            generation: command,
                            kind: DecoderKind::Cw,
                            page: 0,
                            page_count: 1,
                            text,
                        });
                    }
                } else if last_report == 0 {
                    let mut text = String::new();
                    let _ = text.push_str("SELECT CW MODE");
                    if DECODER_RESULTS
                        .try_send(DecoderResult {
                            generation: command,
                            kind: DecoderKind::Cw,
                            page: 0,
                            page_count: 1,
                            text,
                        })
                        .is_ok()
                    {
                        last_report = 1;
                    }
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
            } else if let DecoderSession::Fm(fm_analyzer, multiplex) = &mut session {
                if block.mode == Mode::Wfm && block.sample_rate == 240_000 {
                    if !continuous {
                        fm_analyzer.reset();
                        multiplex.reset();
                        FM_WORK_GAPS.fetch_add(1, Ordering::Relaxed);
                    }
                    FM_WORK_BLOCKS.fetch_add(1, Ordering::Relaxed);
                    for &sample in &block.samples[..usize::from(block.len)] {
                        if let Some(mpx) = multiplex.push_pair(sample, true)
                            && let Some(report) = fm_analyzer.push(mpx)
                        {
                            if last_report == 0 || block.sample_index.wrapping_sub(last_report) >= 240_000 {
                                last_report = block.sample_index;
                                defmt::info!("FM measurements: {}", defmt::Debug2Format(&report));
                            }
                            FM_REPORT.signal((command, report));
                        }
                    }
                }
            } else if let DecoderSession::Rds(rds, multiplex) = &mut session {
                let page = DECODER_PAGE.load(Ordering::Acquire);
                if block.mode == Mode::Wfm && block.sample_rate == 240_000 {
                    if !continuous {
                        *rds = lionel_rds::Decoder::default();
                        multiplex.reset();
                    }
                    let mut updated = false;
                    for &sample in &block.samples[..usize::from(block.len)] {
                        if let Some(mpx) = multiplex.push_pair(sample, false) {
                            updated |= rds.push(mpx);
                        }
                    }
                    if page != last_page
                        || updated
                        || block.sample_index.wrapping_sub(last_report) >= 240_000
                    {
                        if rds.data.groups > 0 && block.sample_index.wrapping_sub(last_report) >= 240_000 {
                            defmt::info!("RDS snapshot: groups={} pi={:x} ps={=[u8]}",
                                rds.data.groups, rds.data.pi, &rds.data.ps[..]);
                        }
                        last_report = block.sample_index;
                        last_page = page;
                        let text = lionel_rds::format_page(&rds.data, page as u8);
                        let _ = DECODER_RESULTS.try_send(DecoderResult {
                            generation: command,
                            kind: DecoderKind::Rds,
                            page: page as u8,
                            page_count: lionel_rds::PAGE_COUNT,
                            text,
                        });
                    }
                } else if page != last_page {
                    last_page = page;
                    let mut text = String::new();
                    let _ = text.push_str("SELECT WFM MODE");
                    let _ = DECODER_RESULTS.try_send(DecoderResult {
                        generation: command,
                        kind: DecoderKind::Rds,
                        page: page as u8,
                        page_count: lionel_rds::PAGE_COUNT,
                        text,
                    });
                }
            }
        }
        cortex_m::asm::wfe();
    }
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

fn cat_line_changed() {
    CAT_EPOCH.fetch_add(1, Ordering::AcqRel);
    CAT_LINE_CHANGED.signal(());
}

#[embassy_executor::task]
async fn usb_task(peripheral: embassy_rp::Peri<'static, USB>, serial: Option<&'static str>) {
    // Construct non-Send USB handlers on their owning interrupt executor.
    // Endpoint-zero requests and CAT must remain responsive during drawing.
    // SAFETY: called from this task, in its current executor context.
    let spawner = unsafe { Spawner::for_current_executor().await };
    let driver = usb::Driver::new(peripheral, Irqs);
    let mut config = Config::new(lionel_usb_identity::VID, lionel_usb_identity::PID);
    config.device_class = 0xef;
    config.device_sub_class = 2;
    config.device_protocol = 1;
    config.manufacturer = Some("Lionel receiver");
    config.product = Some("Lionel Audio CAT");
    config.serial_number = serial;
    config.max_power = 100;
    static CONFIG: StaticCell<[u8; 512]> = StaticCell::new();
    static BOS: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
    static AUDIO_CONTROL: StaticCell<usb_audio::Control> = StaticCell::new();
    static CAT_LINE: StaticCell<lionel_cat_usb::CatLineObserver> = StaticCell::new();
    static CDC: StaticCell<State> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG.init([0; 512]),
        BOS.init([0; 256]),
        MSOS.init([0; 256]),
        CONTROL.init([0; 64]),
    );
    let (audio, streaming_interface) =
        usb_audio::microphone(&mut builder, AUDIO_CONTROL.init(usb_audio::Control::new()));
    // CDC is allocated immediately after the audio streaming interface.
    builder.handler(CAT_LINE.init(lionel_cat_usb::CatLineObserver::new(
        streaming_interface.checked_add(1).unwrap(),
    )));
    let cdc = CdcAcmClass::new(&mut builder, CDC.init(State::new()), 64);
    spawner.spawn(audio_task(audio).unwrap());
    spawner.spawn(cat_task(cdc).unwrap());
    let mut device = builder.build();
    #[cfg(not(feature = "drm-hf-audio"))]
    device.run().await;
    #[cfg(feature = "drm-hf-audio")]
    {
        use embassy_rp::{interrupt::InterruptExt, pac};
        let mut offline = USB_OFFLINE.receiver().unwrap();
        let irq = embassy_rp::interrupt::USBCTRL_IRQ;
        loop {
            select(offline.get_and(|paused| *paused), device.run()).await;
            irq.disable();
            // RP USB's driver-level disable is a no-op. Drop the physical
            // pull-up so that the host sees a disconnect and does a fresh
            // bus reset when the receiver restores USB.
            pac::USB.sie_ctrl().modify(|w| w.set_pullup_en(false));
            device.disable().await;
            USB_EPOCH.fetch_add(1, Ordering::AcqRel);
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
            "rx stats: iq_blocks={} iq_faults={} max_iq_backlog={} max_dsp_block_us={} dsp_slice_wall_permille={} max_lcd_strip_us={} max_lcd_frame_us={} lcd_faults={}",
            IQ_BLOCKS.load(Ordering::Relaxed),
            IQ_FAULTS.load(Ordering::Relaxed),
            IQ_BACKLOG_MAX.load(Ordering::Relaxed),
            DSP_BLOCK_US_MAX.load(Ordering::Relaxed),
            slice_permille,
            LCD_STRIP_US_MAX.load(Ordering::Relaxed),
            LCD_FRAME_US_MAX.load(Ordering::Relaxed),
            LCD_FAULTS.load(Ordering::Relaxed)
        );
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

#[embassy_executor::task]
async fn audio_task(mut output: AudioIn) {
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
            AUDIO.lock(|q| q.borrow_mut().packet(&mut packet))
        } else {
            24
        };
        let result = select(
            AUDIO_CHANGED.wait(),
            with_timeout(Duration::from_millis(4), output.write(&packet[..count])),
        )
        .await;
        match result {
            Either::First(()) => queued = false,
            Either::Second(Ok(Ok(()))) => {
                // The RP USB driver waits for the previous buffer to be
                // returned by the controller before another write succeeds.
                if queued {
                    USB_AUDIO_PACKET_MS.store(Instant::now().as_millis() as u32, Ordering::Release);
                }
                queued = true;
            }
            Either::Second(_) => {}
        }
    }
}

#[embassy_executor::task]
async fn cat_task(mut cdc: CdcAcmClass<'static, UsbDriver>) {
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
        // One read on the vendor's report edge. During a captured touch,
        // polling can recover an explicit lift if its edge was missed.
        let wake = select(TOUCH_IRQ.wait(), Timer::after_millis(24)).await;
        let mut edge_at = match wake {
            Either::First(stamp) => Some(stamp),
            Either::Second(()) => None,
        };
        if !TOUCH_READY.load(Ordering::Acquire) || (edge_at.is_none() && !touch.active()) {
            continue;
        }
        let report = {
            #[cfg(feature = "basic-receiver")]
            let _bus = LCD_TOUCH_BUS.lock().await;
            if !TOUCH_READY.load(Ordering::Acquire) {
                continue;
            }
            edge_at = TOUCH_IRQ.try_take().or(edge_at);
            with_timeout(Duration::from_millis(20), lionel_touch::read_report(&mut bus)).await
        };
        let now = Instant::now().as_micros();
        let contact = match report {
            Ok(Ok(report)) => {
                defmt::info!(
                    "touch I2C: read_us={=u64} irq_us={=u64} raw={=[u8]:x}",
                    now, edge_at.unwrap_or(0), &report[..],
                );
                for (word, bytes) in TOUCH_REPORT.iter().zip(report.chunks(4)) {
                    let mut padded = [0; 4];
                    padded[..bytes.len()].copy_from_slice(bytes);
                    word.store(u32::from_le_bytes(padded), Ordering::Relaxed);
                }
                TOUCH_POLLS.fetch_add(1, Ordering::Relaxed);
                if lionel_touch::no_new_report(&report) {
                    TOUCH_BUSY.fetch_add(1, Ordering::Relaxed);
                    None
                } else {
                    let contact = touch.read(&report, edge_at.is_some(), now);
                    if contact.is_some_and(Contact::is_release) {
                        TOUCH_RELEASES.fetch_add(1, Ordering::Relaxed);
                    }
                    contact
                }
            }
            _ => {
                TOUCH_ERRORS.fetch_add(1, Ordering::Relaxed);
                defmt::info!("touch I2C error: read_us={=u64} irq_us={=u64}", now, edge_at.unwrap_or(0));
                None
            }
        };
        let Some(contact) = contact.or_else(|| touch.expire(now)) else {
            continue;
        };
        let active_at = if matches!(contact, Contact::Pressed(_) | Contact::Single(_)) {
            now as u32
        } else {
            0
        };
        TOUCH_LAST_ACTIVE.store(active_at, Ordering::Relaxed);
        if matches!(contact, Contact::Pressed(_)) && stop_seek_from_touch() {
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
        if core::mem::discriminant(&contact) != core::mem::discriminant(&previous) {
            defmt::info!("touch transition: {}", defmt::Debug2Format(&contact));
        }
        previous = contact;
        let stamp = edge_at.unwrap_or(now);
        if TOUCH_EVENTS.try_send((stamp, contact)).is_err() {
            // Discard the incomplete gesture, retaining a cancellation before
            // the latest report so an overflow cannot activate a stale key.
            TOUCH_DROPPED.fetch_add(1, Ordering::Relaxed);
            defmt::info!("touch queue overflow: event_us={=u64}", stamp);
            TOUCH_EVENTS.clear();
            let _ = TOUCH_EVENTS.try_send((stamp, Contact::Invalid));
            let _ = TOUCH_EVENTS.try_send((stamp, contact));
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
    let mut tuning_feedback = false;
    let mut shown_status = None;
    let mut status_at = Instant::now();
    let mut selected_decoder = None;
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
    let mut fm_refresh_at = Instant::now();
    #[cfg(feature = "drm-hf")]
    let mut station_rescan = None;
    #[cfg(feature = "drm-hf")]
    let mut drm_status_at = Instant::now();
    'panel: loop {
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
        let desired_decoder = panel.active_decoder();
        #[cfg(not(feature = "basic-receiver"))]
        if panel.screen == Screen::FmAnalysis
            && let Some((generation, reading)) = FM_REPORT.try_take()
            && generation == DECODER_COMMAND.load(Ordering::Acquire)
        {
            panel.fm_report = Some(reading);
            FM_ANALYSIS_UPDATES.fetch_add(1, Ordering::Relaxed);
            dirty |= Instant::now() >= fm_refresh_at;
        }
        #[cfg(feature = "drm-hf")]
        if panel.screen == Screen::DrmSpectrum
            && let Some((generation, spectrum)) = lionel_drm_runtime::SPECTRUM.try_take()
            && generation == DECODER_COMMAND.load(Ordering::Acquire)
        {
            panel.spectrum = Some(spectrum);
            DRM_SPECTRUM_UPDATES.fetch_add(1, Ordering::Relaxed);
            dirty = true;
        }
        #[cfg(feature = "drm-hf")]
        {
            use astra918_firmware::lionel_drm::ScanStage;
            if panel.screen == Screen::DrmTestInfo {
                let active_scan = DECODER_COMMAND.load(Ordering::Acquire);
                if let Some((generation, stage, status)) = lionel_drm_runtime::SCAN.try_take()
                    && generation == active_scan
                {
                    if matches!(stage, ScanStage::Complete | ScanStage::Partial | ScanStage::CaptureInterrupted) {
                        station_rescan = Some((generation, Instant::now() + Duration::from_secs(2)));
                    }
                    dirty |= panel.update_station_scan(stage, status);
                }
                if let Some((generation, deadline)) = station_rescan
                    && Instant::now() >= deadline
                    && panel.pressed_bounds().is_none()
                    && TOUCH_EVENTS.is_empty()
                {
                    station_rescan = None;
                    if generation == active_scan && selected_decoder == desired_decoder {
                        decoder_stream_boundary();
                    }
                }
            } else {
                station_rescan = None;
            }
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
            if redraw_ready && Instant::now() >= drm_status_at
                && let Some((generation, status)) = lionel_drm_runtime::REPORT.try_take()
                && generation == DECODER_COMMAND.load(Ordering::Acquire)
            {
                panel.drm = status;
                dirty = true;
                let interval = if cfg!(feature = "drm-hf-audio") && !panel.drm.services.is_empty() {
                    Duration::from_secs(15)
                } else {
                    Duration::from_secs(1)
                };
                drm_status_at = Instant::now() + interval;
            }
        }
        if desired_decoder != selected_decoder {
            #[cfg(feature = "drm-hf")]
            { drm_status_at = Instant::now(); }
            // Stop immediately before retuning, so stale data cannot reach a new decoder.
            decoder_command(None);
            UI_REQUESTS.send(UiRequest::Decoder(desired_decoder)).await;
            let accepted = UI_REPLY.wait().await;
            if accepted {
                selected_decoder = desired_decoder;
                decoder_command(desired_decoder.filter(|kind| *kind != DecoderKind::Eczas225));
            } else if desired_decoder.is_none() && selected_decoder.is_some() {
                // Keep autosave suspended until restoration can be retried.
                panel.screen = if selected_decoder.is_some_and(DecoderKind::uses_drm_iq) {
                    astra918_firmware::lionel_ui::Screen::Drm
                } else if selected_decoder.and_then(DecoderKind::station_frequency).is_some() {
                    astra918_firmware::lionel_ui::Screen::StationDecoder
                } else {
                    astra918_firmware::lionel_ui::Screen::Decoder
                };
                panel.decoder = selected_decoder;
                if selected_decoder.is_some_and(DecoderKind::uses_drm_iq) {
                    panel.drm.lock = astra918_firmware::lionel_drm::Lock::Fault;
                }
                panel.decoder_text.clear();
                let _ = panel
                    .decoder_text
                    .push_str("RESTORE FAILED - BACK TO RETRY");
                dirty = true;
            } else {
                selected_decoder = desired_decoder;
                if desired_decoder.is_some_and(DecoderKind::uses_drm_iq) {
                    panel.drm.lock = astra918_firmware::lionel_drm::Lock::Fault;
                }
                panel.decoder_text.clear();
                let _ = panel.decoder_text.push_str(
                    if desired_decoder == Some(DecoderKind::DrmVhf)
                        && UI_SETTINGS.lock(|settings| {
                            settings
                                .borrow()
                                .is_some_and(|(active, _)| active.frequency < 40_000_000)
                        })
                    {
                        "TUNE TO VHF FIRST"
                    } else {
                        "RECEIVER TUNE FAILED"
                    },
                );
                dirty = true;
            }
        }
        let page = u32::from(panel.decoder_page);
        if DECODER_PAGE.swap(page, Ordering::AcqRel) != page {
            cortex_m::asm::sev();
        }
        while let Ok(result) = DECODER_RESULTS.try_receive() {
            if result.generation == DECODER_COMMAND.load(Ordering::Acquire)
                && Some(result.kind) == desired_decoder
            {
                panel.decoder_page_count = result.page_count.max(1);
                if panel.decoder_page >= panel.decoder_page_count {
                    panel.decoder_page = 0;
                }
                if result.page == panel.decoder_page {
                    panel.decoder_text = result.text;
                    dirty |= panel.screen != Screen::DecoderStations;
                }
            }
            cortex_m::asm::sev();
        }
        while let Ok((generation, utc, timestamp)) = DECODER_CLOCK.try_receive() {
            if generation == DECODER_COMMAND.load(Ordering::Acquire)
                && desired_decoder.is_some_and(DecoderKind::can_set_clock)
            {
                UI_REQUESTS
                    .send(UiRequest::DecoderTime(utc, timestamp))
                    .await;
                let _ = UI_REPLY.wait().await;
            }
        }
        let settings = UI_SETTINGS.lock(|value| *value.borrow());
        if let Some((settings, saved_settings)) = settings {
            let orientation = if settings.rotation == 4 {
                AUTO_ORIENTATION.load(Ordering::Relaxed) as u8
            } else {
                settings.rotation
            };
            let touch_idle = !was_down && TOUCH_EVENTS.is_empty()
                && TOUCH_LAST_ACTIVE.load(Ordering::Relaxed) == 0;
            if panel.orientation != orientation && (settings.rotation != 4 || touch_idle) {
                panel.orientation = orientation;
                hold.observe(Instant::now().as_micros(), None);
                if was_down {
                    tracker.cancel(&mut panel);
                } else {
                    // An idle rotation must not consume the next genuine tap.
                    panel.cancel();
                    tracker = Tracker::default();
                }
                dirty = true;
                press_rows = None;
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
            let clock = RTC_TIME.lock(|value| *value.borrow());
            let clock_changed =
                panel.clock.filter(|time| time.valid) != clock.filter(|time| time.valid);
            panel.clock = clock;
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
                observed = Some(settings);
                save_at = Instant::now() + Duration::from_secs(5);
            }
            if displayed != Some(settings) {
                panel.settings_changed();
            }
            use astra918_firmware::lionel_ui::Screen;
            let shows_save_status = matches!(panel.screen, Screen::Settings | Screen::SettingsMore);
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
                    if panel.screen == Screen::FmAnalysis {
                        fm_refresh_at = frame_finished + Duration::from_millis(500);
                    }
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
                    72..168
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
            } else if display_ready && paint_status && TOUCH_EVENTS.is_empty() {
                display_ready = display
                    .redraw(&panel, &settings, status.0 as u8, status.1, status.2, Some(224..640))
                    .await;
                shown_status = Some(status_key);
                status_at = Instant::now() + Duration::from_millis(250);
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
                    let _=TOUCH_EVENTS.try_send((now,event));
                }
                if bench & 0x4000_0000 == 0 {
                    let event = if bench & 0x0800_0000 == 0 { Contact::Released } else { Contact::Lifted(point) };
                    let _=TOUCH_EVENTS.try_send((now,event));
                }
            }
            PANEL_STAGE.store(2, Ordering::Relaxed);
            let mut slider_edit: Option<Edit> = None;
            let mut paint_press = false;
            for _ in 0..128 {
                let Ok((stamp, contact)) = TOUCH_EVENTS.try_receive() else {
                    break;
                };
                touch_quiet_at = Instant::now() + Duration::from_millis(350);
                // Preserve complete gestures queued during a redraw.
                let handled = Instant::now().as_micros();
                let queue_us = handled.saturating_sub(stamp);
                if queue_us > 5_000_000 {
                    defmt::info!("touch ignored: stale event_us={=u64} queue_us={=u64}", stamp, queue_us);
                    tracker.cancel(&mut panel);
                    dirty |= was_down;
                    was_down = false;
                    continue;
                }
                PANEL_STAGE.store(3, Ordering::Relaxed);
                if let Contact::Pressed(point) = contact {
                    if let Some(edit) = slider_edit.take() {
                        UI_REQUESTS.send(UiRequest::Edit(edit)).await;
                        let _ = UI_REPLY.wait().await;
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
                    if presented.is_navigation_rebound(panel.screen, point, stamp) {
                        defmt::info!("touch ignored: navigation rebound event_us={=u64}", stamp);
                        tracker.cancel(&mut panel);
                        continue;
                    }
                }
                let started = matches!(contact, Contact::Pressed(_));
                if started && stop_seek_from_touch() {
                    tracker.cancel(&mut panel);
                    was_down = true;
                    dirty = true;
                    continue;
                }
                if started && QUICK_MUTED.load(Ordering::Acquire) {
                    UI_REQUESTS.send(UiRequest::QuickMute(false)).await;
                    let _=UI_REPLY.wait().await;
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
                let old_tuning = panel.tuning_direction();
                let old_screen=panel.screen;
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
                        UI_REQUESTS.send(UiRequest::Edit(edit)).await;
                        let accepted = UI_REPLY.wait().await;
                        defmt::info!("touch edit: event_us={=u64} mode={} frequency={} accepted={}",
                            stamp, next.mode.index() as u8, next.frequency, accepted);
                    }
                }
                if let Some(preset) = panel.take_preset() {
                    UI_REQUESTS.send(UiRequest::DecoderPreset(preset)).await;
                    panel.preset_completed(UI_REPLY.wait().await);
                    dirty = true;
                }
                if let Some(action) = panel.take_time_action() {
                    UI_REQUESTS.send(UiRequest::Time(action)).await;
                    let _ = UI_REPLY.wait().await;
                    dirty = true;
                }
                audio_hold.observe(stamp, panel.audio_held());
                hold.observe(stamp, panel.tuning_direction());
                let screen_changed = panel.screen != old_screen;
                if screen_changed {
                    if let Contact::Lifted(point) = contact {
                        presented.left_view_at(old_screen, point, stamp);
                    }
                    dirty = true;
                    press_rows = None;
                }
                let new_press = panel.pressed_bounds();
                if started || released {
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
                    if panel.orientation % 2 == 1 || panel.is_choice_screen() {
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
                    && matches!(panel.screen, Screen::Frequency | Screen::DrmTestInfo);
                if screen_changed || (started && new_press.is_some() && display_ready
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
                UI_REQUESTS.send(UiRequest::Edit(edit)).await;
                paint_press |= UI_REPLY.wait().await;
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
                UI_REQUESTS.send(UiRequest::QuickMute(true)).await;
                let _=UI_REPLY.wait().await;
                tracker.cancel(&mut panel); dirty=true;
            }
            let active = UI_SETTINGS.lock(|s| s.borrow().map(|v| v.0)).unwrap_or(settings);
            if let Some(action) = hold.tick(Instant::now().as_micros(), active.mode) {
                tuning_action_fired = true;
                use astra918_firmware::lionel_tuning::HoldAction;
                let request = match action {
                    HoldAction::Seek(up) => UiRequest::Seek(up),
                    HoldAction::Step(up) => {
                        let mut next = active; next.tune(up);
                        UiRequest::Edit(Edit { base: active, next, relative_frequency: true })
                    }
                };
                UI_REQUESTS.send(request).await;
                let _ = UI_REPLY.wait().await;
            }
            if !was_down && !panel.seeking
                && selected_decoder.is_none()
                && saved_settings != Some(settings)
                && !STORAGE_BUSY.load(Ordering::Acquire)
                && Instant::now() >= save_at
                && Instant::now() >= touch_quiet_at
                && TOUCH_LAST_ACTIVE.load(Ordering::Relaxed) == 0
                && (Instant::now().as_millis() as u32)
                    .wrapping_sub(TOUCH_LAST_EDGE_MS.load(Ordering::Relaxed)) >= 350
            {
                panel.save_started();
                // Do not draw between the last touch check and the save request.
                // The next pass can paint the status from the background task.
                UI_REQUESTS.send(UiRequest::Save).await;
                if !UI_REPLY.wait().await {panel.save_completed(false);}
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
    Retune(Settings),
    AudioControls(Settings),
    Start {
        settings: Settings,
        iq_rate: u32,
        #[cfg(feature = "drm-hf")]
        capture_mode: Option<DecoderKind>,
    },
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
    let mut input_pending = false;
    let mut seek_enabled = false;
    #[cfg(feature = "drm-hf")]
    let mut parked_scan = false;
    #[cfg(feature = "drm-hf")]
    let mut input_rate_limit = 0;
    #[cfg(feature = "drm-hf")]
    let mut stream_drm = None;
    loop {
        // Wait only after reaching the DMA write cursor. A mandatory sleep
        // while backlogged wastes the narrow timing margin at 480 ksps.
        let request = if input_pending {
            match ENGINE.try_receive() {
                Ok(command) => Either::First(command),
                Err(_) => Either::Second(()),
            }
        } else {
            // Poll DRM at a fraction of a block period. The capture DMA
            // continues independently, so polling every 100 µs wastes IRQs.
            #[cfg(feature = "drm-hf")]
            let poll_us = match stream_drm {
                Some(DecoderKind::DrmVhf) => 250,
                Some(DecoderKind::DrmHf | DecoderKind::DrmInfoB | DecoderKind::DrmSpectrumB) => 1_000,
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
                    Engine::AudioControls(settings) => {
                        if let Some(previous) = stream_settings {
                            if previous.squelch != settings.squelch
                                || previous.squelch_enabled != settings.squelch_enabled
                            {
                                decoder_stream_boundary();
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
                        let spill = capture_mode.drm_spectrum_profile().is_none();
                        lionel_drm_runtime::capture_iq::<1>(&mut capture, generation, spill)
                    };
                    match read {
                        Ok(Some(accepted)) => {
                            IQ_BLOCKS.fetch_add(1, Ordering::Relaxed);
                            if accepted {
                                cortex_m::asm::sev();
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
                            if audio_generation != generation {
                                audio_generation = generation;
                                audio_index = 0;
                                decoder_len = 0;
                            }
                            let kind = DecoderKind::from_code(generation & DECODER_MASK);
                            let fm_analysis = kind == Some(DecoderKind::FmAnalysis);
                            let selected = kind.is_some() && (!fm_analysis || settings.mode == Mode::Wfm);

                            if !selected {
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
                                let mut enqueue = |sample| {
                                    decoder_samples[decoder_len] = sample;
                                    decoder_len += 1;
                                    if decoder_len == BLOCK_SAMPLES {
                                        let message = AudioBlock {
                                            generation,
                                            sample_index: audio_index,
                                            sample_rate: if settings.mode == Mode::Wfm {
                                                240_000
                                            } else {
                                                12_000
                                            },
                                            frequency_hz: settings.frequency,
                                            mode: settings.mode,
                                            capture_read_us: started.as_micros(),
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
                                if let Some((audio, count)) = decoder.process_wfm_phase_block(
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
                                        let audio = if kind == Some(DecoderKind::Als162) {
                                            decoder.process_nfm_discriminator(i, q)
                                        } else {
                                            decoder.process_for_decoder(i, q, selected)
                                        };
                                        if let Some(sample) = audio.decoder {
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
async fn speaker_task(mut speaker: speaker::Speaker, mut amplifier: Option<Output<'static>>) {
    let system_hz = embassy_rp::clocks::clk_sys_freq();
    let mut clock: Option<ClockSteering> = None;
    let mut current_rate = 0;
    let mut running = false;
    let mut banks = DmaBankCycle::default();
    let mut output_stall = TxStallMonitor::default();
    #[cfg(feature = "drm-hf-audio")]
    let mut drm_fade = SpeakerFadeIn::new(12_000);
    #[cfg(feature = "drm-hf-audio")]
    let mut drm_last = None;
    loop {
        let rate = SPEAKER_RATE.load(Ordering::Acquire);
        if rate == 0 {
            SPEAKER_PRIMED.store(false, Ordering::Release);
            if let Some(pin) = amplifier.as_mut() {
                pin.set_low();
            }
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
        if current_rate != rate {
            SPEAKER_PRIMED.store(false, Ordering::Release);
            current_rate = rate;
            clock = ClockSteering::with_system_clock(
                rate,
                (rate * astra918_firmware::lionel_clock::SPEAKER_RESERVE_MS / 1000) as usize,
                system_hz,
            );
            running = false;
        }
        let count = (rate * speaker::BANK_MS / 1000) as usize;
        let target = (rate * astra918_firmware::lionel_clock::SPEAKER_RESERVE_MS / 1000) as usize;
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
            if let Some(pin) = amplifier.as_mut() {
                pin.set_low();
            }
            #[cfg(feature = "drm-hf-audio")]
            if drm {
                drm_fade = SpeakerFadeIn::new(rate);
                drm_last = None;
                speaker.set_clock_divider(astra918_firmware::lionel_clock::initial_divider(system_hz));
                SPEAKER_CORRECTION_PPM.store(0, Ordering::Relaxed);
            }
            SPEAKER_IDLE.store(false, Ordering::Release);
            let mut prepared = speaker.stop_dma().is_ok();
            let mut fade = SpeakerFadeIn::new(rate);
            for index in 0..2 {
                let filled = speaker.bank(index, count).is_some_and(|bank| {
                    #[cfg(feature = "drm-hf-audio")]
                    if drm {
                        if lionel_drm_runtime::fill_speaker(bank) {
                            drm_fade.apply(bank);
                            drm_last = bank.last().map(|&word| word as i16);
                        } else {
                            bank.fill(0);
                            drm_fade = SpeakerFadeIn::new(rate);
                            drm_last = None;
                        }
                        return true;
                    }
                    let filled = SPEAKER.lock(|q| q.borrow_mut().take(bank));
                    if filled {
                        fade.apply(bank);
                    }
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
            if let Some(pin) = amplifier.as_mut() {
                pin.set_high();
            }
            SPEAKER_PRIMED.store(true, Ordering::Release);
        }
        let completion = with_timeout(Duration::from_millis(50), speaker.completion()).await;
        let completed = match completion.ok().and_then(|bits| banks.completed(bits)) {
            Some(index) => index,
            None => {
                SPEAKER_PRIMED.store(false, Ordering::Release);
                if let Some(pin) = amplifier.as_mut() {
                    pin.set_low();
                }
                if speaker.stop_dma().is_ok() {
                    speaker.reset_data();
                }
                SPEAKER.lock(|q| q.borrow_mut().clear());
                SPEAKER_RATE.store(0, Ordering::Release);
                READY.store(false, Ordering::Release);
                RX_FAULT.store(true, Ordering::Release);
                SPEAKER_DMA_STALLS.fetch_add(1, Ordering::Relaxed);
                running = false;
                output_stall.reset();
                defmt::warn!("speaker DMA missed a bank or stalled; receiver will retry");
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
        let fill = speaker.bank(completed, count).and_then(|bank| {
            #[cfg(feature = "drm-hf-audio")]
            if drm {
                if lionel_drm_runtime::fill_speaker(bank) {
                    drm_fade.apply(bank);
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
                        drm_fade = SpeakerFadeIn::new(rate);
                    }
                }
                return Some(0);
            }
            SPEAKER.lock(|q| {
                let mut queue = q.borrow_mut();
                queue.take(bank).then_some(queue.len())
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
                continue;
            }
            SPEAKER_DMA_STALLS.fetch_add(1, Ordering::Relaxed);
        }
        // A missed deadline or empty source queue is a discontinuity. Stop the
        // hardware chain, mute and re-prime before accepting any new bank.
        SPEAKER_PRIMED.store(false, Ordering::Release);
        if let Some(pin) = amplifier.as_mut() {
            pin.set_low();
        }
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
        with_timeout(Duration::from_millis(200), chip.retune_receive(
            current.radio_config()?, next.radio_config()?, next.controls(),
            next.frequency >= 2_000_000, next.if_frequency(),
        )).await.map_err(|_| Error::Timeout)??;
        engine(Engine::Retune(next)).await?;
        defmt::info!("live tune hz={} elapsed_us={}", next.frequency, started.elapsed().as_micros());
        return Ok(());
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
        let capture_settings = match drm {
            Some(DecoderKind::DrmVhf) => Settings {
                mode: Mode::Wfm,
                ..next
            },
            Some(DecoderKind::DrmHf) => Settings {
                mode: Mode::Nfm,
                ..next
            },
            _ => next,
        };
        let mut config = capture_settings.radio_config()?;
        if let Some(profile) = drm_capture.and_then(DecoderKind::drm_spectrum_profile) {
            config.bandwidth = profile.bandwidth_hz;
            config.rate = profile.rate;
            config = config.validate()?;
        } else if drm == Some(DecoderKind::DrmVhf) {
            config.bandwidth = 100_000;
            if drm_capture == Some(DecoderKind::DrmVhf) {
                config.rate = astra918_firmware::USB_DECIMATED_RATE;
                config.flags |= astra918_firmware::WIDE_FIR;
            } else {
                config.rate = 240_000;
            }
            config = config.validate()?;
        } else if drm == Some(DecoderKind::DrmHf) {
            #[cfg(feature = "drm-hf")]
            {
                config.bandwidth = lionel_drm_runtime::HF_BANDWIDTH;
                config.rate = lionel_drm_runtime::HF_CAPTURE_RATE;
                config = config.validate()?;
            }
        }
        let if_frequency = capture_settings.if_frequency();
        if let Some(kind) = drm_capture {
            defmt::info!("DRM capture: mode={} frequency={} input={} iq_rate={}",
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
    let rate = if drm_capture().is_some() {
        12_000
    } else {
        settings.mode.profile().audio_rate
    };
    SPEAKER_RATE.store(rate, Ordering::Release);
    READY.store(true, Ordering::Release);
    true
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
) -> Result<u32, Error> {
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
    let page = lionel_persistence::record(settings, sequence);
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
    if lionel_persistence::decode(&read_page, &read_commit) != Some((settings, sequence)) {
        return Err(Error::Readback);
    }
    Ok(plan.index)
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
        if durable==Some(settings) {continue;}
        let next_sequence=sequence.wrapping_add(1);
        match write_settings(&mut flash,support,settings,next_sequence,slot).await {
            Ok(index)=>{
                sequence=next_sequence;slot=Some(index);durable=Some(settings);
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
    let clock_hz = match option_env!("LIONEL_CLOCK_MHZ") {
        Some("180") => 180_000_000,
        Some("240") => 240_000_000,
        Some("252") => 252_000_000,
        Some("288") => 288_000_000,
        _ => 150_000_000,
    };
    if clock_hz != 150_000_000 {
        config.clocks = embassy_rp::clocks::ClockConfig::system_freq(clock_hz)
            .expect("Lionel system PLL");
    }
    let p = embassy_rp::init(config);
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
    let amplifier = Some(Output::new(p.PIN_0, Level::Low));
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
    realtime.spawn(speaker_task(speaker, amplifier).unwrap());
    #[cfg(feature = "freedv")]
    spawner.spawn(lionel_freedv_runtime::audio_task().unwrap());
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
    spawner.spawn(
        panel_task(
            display,
            DeviceInfo {
                cpu_serial,
                flash_bytes: Some(flash_bytes),
                psram_bytes,
            },
        )
        .unwrap(),
    );
    embassy_rp::interrupt::SWI_IRQ_2.set_priority(embassy_rp::interrupt::Priority::P3);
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
    let mut initialized = codec_ok
        && apply(&mut chip, initial, initial, false).await.is_ok()
        && activate_stream(initial);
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
    let mut imu_at = Instant::now();
    let mut imu_address = None;
    let mut imu_zero_samples = 0u8;
    let mut orientation_detector = astra918_firmware::lionel_orientation::Detector::default();
    let mut fairness = RequestFairness::default();
    let mut decoder_original: Option<Settings> = None;
    let mut seek: Option<astra918_firmware::lionel_tuning::Seek> = None;
    let mut seek_at = Instant::now();
    loop {
        saved_settings=DURABLE_SETTINGS.lock(|durable| *durable.borrow());
        let sleep = POWER_STANDBY_REQUEST.load(Ordering::Acquire);
        if sleep != STANDBY.load(Ordering::Acquire) {
            if sleep {
                QUICK_MUTED.store(false,Ordering::Release);
                seek = None; SEEK_ACTIVE.store(false, Ordering::Release);
                decoder_command(None);
                let _ = engine(Engine::Stop).await;
                DRM_CAPTURE.store(0, Ordering::Release);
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
                if saved_settings != Some(current) || STORAGE_BUSY.load(Ordering::Acquire) {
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
                initialized = lionel_codec::initialize(chip.bus_mut(), &mut embassy_time::Delay, Rate::Hz12000)
                    .await.is_ok() && apply(&mut chip, current, current, false).await.is_ok()
                    && activate_stream(current);
                RX_FAULT.store(!initialized, Ordering::Release);
                STANDBY.store(false, Ordering::Release);
                defmt::info!("power: wake ready={}", initialized);
            }
        }
        if STANDBY.load(Ordering::Acquire) {
            while UI_REQUESTS.try_receive().is_ok() { UI_REPLY.signal(false); }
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
            RTC_TIME.lock(|v| *v.borrow_mut() = clock);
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
            if !READY.load(Ordering::Acquire) {
                RX_FAULT.store(false, Ordering::Release);
                let current = receiver.applied();
                let codec_ok = lionel_codec::initialize(
                    chip.bus_mut(),
                    &mut embassy_time::Delay,
                    Rate::Hz12000,
                )
                .await
                .is_ok();
                initialized = codec_ok
                    && apply(&mut chip, current, current, false).await.is_ok()
                    && activate_stream(current);
                RX_FAULT.store(!initialized, Ordering::Release);
            }
            // Measure the delay from completion, so a slow failed attempt
            // cannot immediately start another and starve control requests.
            retry_at = Instant::now() + Duration::from_secs(2);
            continue;
        }
        let prefer_ui = fairness.prefer_ui();
        let request = match select(
            astra918_firmware::lionel::select_fair(
                CAT_REQUESTS.receive(),
                UI_REQUESTS.receive(),
                prefer_ui,
            ),
            select(Timer::at(core::cmp::min(core::cmp::min(core::cmp::min(retry_at, rtc_at), imu_at),
                if seek.is_some() { seek_at } else { retry_at }).min(rssi_at)), SEEK_CANCEL.wait()),
        )
        .await
        {
            Either::First(request) => {
                fairness.served(matches!(request, Either::Second(_)));
                request
            }
            Either::Second(_) => continue,
        };
        let current = receiver.applied();
        if let Either::Second(UiRequest::QuickMute(muted))=request {
            let ok=matches!(with_timeout(Duration::from_millis(20),lionel_codec::mute(chip.bus_mut(),muted || current.muted)).await,Ok(Ok(())));
            if ok { QUICK_MUTED.store(muted,Ordering::Release); }
            defmt::info!("quick audio mute={} ok={}",muted,ok);
            UI_REPLY.signal(ok); continue;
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
                    UI_REPLY.signal(ok);
                } else {
                    SEEK_ACTIVE.store(false, Ordering::Release);
                    UI_REPLY.signal(false);
                }
            } else { UI_REPLY.signal(false); }
            continue;
        }
        // A manual radio/decoder/time action cancels an ongoing search;
        // read-only CAT queries leave it running.
        if matches!(request, Either::Second(_))
            || matches!(request, Either::First(Command::Frequency(Some(_)) | Command::Mode(Some(_)) | Command::Width(Some(_))))
        {
            seek = None;
            SEEK_ACTIVE.store(false, Ordering::Release);
        }
        if let Either::Second(UiRequest::DecoderTime(utc, captured_us)) = request {
            // Discard delayed/stale timing rather than stepping the clock to
            // a known-wrong second. Real-world latency must be qualified.
            let age = Instant::now().as_micros().saturating_sub(captured_us);
            let ok = age < 500_000
                && matches!(
                    with_timeout(
                        Duration::from_millis(50),
                        astra918_firmware::lionel_rtc::set_utc(chip.bus_mut(), utc)
                    )
                    .await,
                    Ok(Ok(true))
                );
            if ok {
                let clock = Some(astra918_firmware::lionel_rtc::Time {
                    hour: utc.hour,
                    minute: utc.minute,
                    second: utc.second,
                    valid: true,
                });
                RTC_TIME.lock(|v| *v.borrow_mut() = clock);
                observe_decoder_utc(clock, true);
                rtc_at = Instant::now() + Duration::from_secs(1);
            }
            DECODER_CLOCK_STATE.store(if ok { 1 } else { 2 }, Ordering::Release);
            UI_REPLY.signal(ok);
            continue;
        }
        if let Either::Second(UiRequest::Decoder(kind)) = request {
            let requested = kind.filter(|kind| kind.uses_drm_iq());
            if drm_capture().is_some() || requested.is_some() {
                let supported = cfg!(feature = "drm-hf")
                    && psram_bytes.is_some_and(|n| n >= 8 * 1024 * 1024)
                    && (requested.and_then(DecoderKind::drm_capture_mode) != Some(DecoderKind::DrmVhf)
                        || current.frequency >= 40_000_000);
                if requested.is_some() && !supported {
                    UI_REPLY.signal(false);
                    continue;
                }
                let previous =
                    DRM_CAPTURE.swap(requested.map_or(0, |kind| kind as u32), Ordering::AcqRel);
                let applied = apply(&mut chip, current, current, false).await.is_ok()
                    && activate_stream(current);
                if !applied {
                    DRM_CAPTURE.store(previous, Ordering::Release);
                    initialized = apply(&mut chip, current, current, false).await.is_ok()
                        && activate_stream(current);
                } else {
                    initialized = true;
                    #[cfg(feature = "drm-hf-audio")]
                    USB_OFFLINE.sender().send(requested.is_some_and(|kind| {
                        matches!(kind, DecoderKind::DrmHf | DecoderKind::DrmVhf)
                    }));
                }
                RX_FAULT.store(!initialized, Ordering::Release);
                UI_REPLY.signal(applied);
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
                    let applied = apply(&mut chip, current, next, initialized).await.is_ok()
                        && CAPTURE_RUNNING.load(Ordering::Acquire);
                    receiver.finish(applied);
                    if applied {
                        if kind.is_some() && decoder_original.is_none() {
                            decoder_original = Some(current);
                        }
                        if kind.is_none() {
                            decoder_original = None;
                        }
                        initialized = activate_stream(next);
                        UI_SETTINGS
                            .lock(|settings| *settings.borrow_mut() = Some((next, DURABLE_SETTINGS.lock(|value| *value.borrow()))));
                    } else {
                        let _ = engine(Engine::Stop).await;
                        SPEAKER_RATE.store(0, Ordering::Release);
                        initialized = apply(&mut chip, next, current, false).await.is_ok()
                            && activate_stream(current);
                        RX_FAULT.store(!initialized, Ordering::Release);
                        ok = false;
                    }
                } else if next != current {
                    ok = false;
                }
            } else if kind.is_none() {
                decoder_original = None;
            }
            UI_REPLY.signal(ok);
            continue;
        }
        if let Either::Second(UiRequest::Time(action)) = request {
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
                RTC_TIME.lock(|v| *v.borrow_mut() = clock);
                observe_decoder_utc(clock, true);
                decoder_stream_boundary();
            }
            UI_REPLY.signal(ok);
            continue;
        }
        if let Either::Second(UiRequest::Save) = request {
            let current = receiver.applied();
            let result = if saved_settings==Some(current) {true}
                else if flash_support.supported() {request_save(current);true}
                else {false};
            UI_REPLY.signal(result);
            continue;
        }
        let (command, candidate) = match request {
            Either::First(command) => (
                Some(command),
                if drm_capture().is_some() {
                    None
                } else {
                    lionel_cat::candidate(current, command, last_fm)
                },
            ),
            Either::Second(UiRequest::Edit(edit)) => (None, Some(edit.rebase(current))),
            Either::Second(UiRequest::DecoderPreset(preset)) => (None, Some(preset.tune(current))),
            Either::Second(UiRequest::Seek(_) | UiRequest::QuickMute(_)) => unreachable!(),
            Either::Second(UiRequest::Save) => unreachable!(),
            Either::Second(UiRequest::Time(_)) => unreachable!(),
            Either::Second(UiRequest::Decoder(_)) => unreachable!(),
            Either::Second(UiRequest::DecoderTime(_, _)) => unreachable!(),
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
                receiver.finish(applied);
                if applied {
                    initialized |= rf_edit;
                    if matches!(next.mode, Mode::Nfm | Mode::Wfm) {
                        last_fm = next.mode;
                    }
                    UI_SETTINGS
                        .lock(|settings| *settings.borrow_mut() = Some((next, DURABLE_SETTINGS.lock(|value| *value.borrow()))));
                    if rf_edit {
                        // Capture was checked above; no task can run between
                        // that check and publication on this core.
                        let activated = activate_stream(next);
                        debug_assert!(activated);
                    }
                    response = command
                        .map(|command| lionel_cat::reply(next, command))
                        .unwrap_or_default();
                } else {
                    let _ = engine(Engine::Stop).await;
                    SPEAKER_RATE.store(0, Ordering::Release);
                    initialized = apply(&mut chip, next, current, false).await.is_ok()
                        && activate_stream(current);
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
            UI_REPLY.signal(accepted);
        }
    }
}
