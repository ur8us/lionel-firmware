#![no_std]
#![no_main]
//! Receiver and UI run on core 0; decoder framework runs on core 1.

mod capture;
mod i2c_bus;
mod lcd;
mod lcd_init;
mod lionel_cat_usb;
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
    lionel_dsp::ReceiveDsp,
    lionel_ft8,
    lionel_meter::SignalMeter,
    lionel_persistence, lionel_rds, lionel_wspr, persistence as nv,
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
    peripherals::{DMA_CH1, FLASH, PIO0, PIO1, PIO2, USB},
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
use static_cell::StaticCell;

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

bind_interrupts!(pub struct Irqs {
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
static READY: AtomicBool = AtomicBool::new(false);
static CAPTURE_RUNNING: AtomicBool = AtomicBool::new(false);
static SPEAKER_PRIMED: AtomicBool = AtomicBool::new(false);
static RX_FAULT: AtomicBool = AtomicBool::new(false);
static SIGNAL_LEVEL: AtomicU32 = AtomicU32::new(0);
static IQ_BLOCKS: AtomicU32 = AtomicU32::new(0);
static IQ_FAULTS: AtomicU32 = AtomicU32::new(0);
static IQ_BACKLOG_MAX: AtomicU32 = AtomicU32::new(0);
static DSP_BLOCK_US_MAX: AtomicU32 = AtomicU32::new(0);
static DSP_BLOCK_US_TOTAL: AtomicU32 = AtomicU32::new(0);
static SPEAKER_FULL_SCALE: AtomicU32 = AtomicU32::new(0);
static USB_FULL_SCALE: AtomicU32 = AtomicU32::new(0);
static LCD_STRIP_US_MAX: AtomicU32 = AtomicU32::new(0);
static LCD_FAULTS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_DMA_STALLS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_PIO_STALLS: AtomicU32 = AtomicU32::new(0);
static SPEAKER_CORRECTION_PPM: AtomicI32 = AtomicI32::new(0);

static USB_EPOCH: AtomicU32 = AtomicU32::new(0);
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
static CHARGE_STATUS: AtomicU32 = AtomicU32::new(2);
static AUTO_ORIENTATION: AtomicU32 = AtomicU32::new(0);
#[derive(Clone, Copy)]
enum UiRequest {
    Edit(Edit),
    Save,
    Time(astra918_firmware::lionel_rtc::Action),
    Decoder(Option<DecoderKind>),
    DecoderTime(lionel_dcf77::DateTime, u64),
}
static UI_REQUESTS: Channel<CriticalSectionRawMutex, UiRequest, 1> = Channel::new();
static UI_REPLY: Signal<CriticalSectionRawMutex, bool> = Signal::new();

// Low 3 bits select the decoder; upper bits identify the stream generation.
// Queue sends are nonblocking: a slow decoder can never stall the receiver.
static DECODER_COMMAND: AtomicU32 = AtomicU32::new(0);
static DECODER_AUDIO: Channel<CriticalSectionRawMutex, AudioBlock, 64> = Channel::new();
static DECODER_RESULTS: Channel<CriticalSectionRawMutex, DecoderResult, 8> = Channel::new();
static DECODER_CLOCK: Channel<CriticalSectionRawMutex, (u32, lionel_dcf77::DateTime, u64), 2> =
    Channel::new();
static DECODER_DROPPED: AtomicU32 = AtomicU32::new(0);
static DECODER_PAGE: AtomicU32 = AtomicU32::new(0);
// 0 = waiting, 1 = RTC updated, 2 = update rejected/failed.
static DECODER_CLOCK_STATE: AtomicU32 = AtomicU32::new(0);
static DECODER_CORE_READY: AtomicBool = AtomicBool::new(false);
static CORE1_STACK: StaticCell<embassy_rp::multicore::Stack<49152>> = StaticCell::new();

fn decoder_command(kind: Option<DecoderKind>) {
    DECODER_CLOCK_STATE.store(0, Ordering::Release);
    let code = kind.map_or(0, |v| v as u32);
    let old = DECODER_COMMAND.load(Ordering::Acquire);
    let next = (old.wrapping_add(8) & !7) | code;
    DECODER_COMMAND.store(next, Ordering::Release);
    cortex_m::asm::sev();
}

fn decoder_stream_boundary() {
    let old = DECODER_COMMAND.load(Ordering::Acquire);
    decoder_command(DecoderKind::from_code(old & 7));
}

unsafe extern "C" {
    static mut __decoder_workspace_start: MaybeUninit<u64>;
    static __decoder_workspace_end: u8;
}

struct TimedSession<'a> {
    decoder: TimedDecoder<'a>,
    history: &'a mut [i16],
}

impl<'a> TimedSession<'a> {
    fn new(memory: &'a mut [MaybeUninit<u64>], kind: DecoderKind) -> Option<Self> {
        const HISTORY_SAMPLES: usize = 12_000;
        const HISTORY_WORDS: usize = HISTORY_SAMPLES * size_of::<i16>() / size_of::<u64>();
        let (history, state) = memory.split_at_mut_checked(HISTORY_WORDS)?;
        let decoder = if kind == DecoderKind::Wspr {
            TimedDecoder::Wspr(lionel_wspr::Decoder::new(state)?)
        } else {
            TimedDecoder::Ft(lionel_ft8::Decoder::new(state, kind == DecoderKind::Ft4)?)
        };
        history.fill(MaybeUninit::new(0));
        // SAFETY: The words above were initialized. Every i16 bit pattern is valid
        // and the word alignment also satisfies i16.
        let history = unsafe {
            core::slice::from_raw_parts_mut(history.as_mut_ptr().cast(), HISTORY_SAMPLES)
        };
        Some(Self { decoder, history })
    }
}

enum TimedDecoder<'a> {
    Ft(lionel_ft8::Decoder<'a>),
    Wspr(lionel_wspr::Decoder<'a>),
}

impl TimedDecoder<'_> {
    fn reset(&mut self) {
        match self {
            Self::Ft(decoder) => decoder.reset(),
            Self::Wspr(decoder) => decoder.reset(),
        }
    }

    fn push(&mut self, sample: i16) -> bool {
        match self {
            Self::Ft(decoder) => decoder.push(sample),
            Self::Wspr(decoder) => decoder.push(sample),
        }
    }

    fn messages(&mut self, active: impl Fn() -> bool) -> heapless::Vec<lionel_ft8::Message, 16> {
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
    let start = &raw mut __decoder_workspace_start;
    let end = (&raw const __decoder_workspace_end).addr();
    let words = (end - start.addr()) / size_of::<MaybeUninit<u64>>();
    // SAFETY: The linker bounds this workspace between static data and the
    // protected core-0 stack. Only this core-1 entry point creates the slice.
    let workspace = unsafe { core::slice::from_raw_parts_mut(start, words) };
    DECODER_CORE_READY.store(true, Ordering::Release);
    let mut configured = 0;
    let mut announcement_pending = false;
    let mut stream = StreamTracker::default();
    let mut dcf = lionel_dcf77::Decoder::default();
    let mut previous_minute: Option<u32> = None;
    let mut dcf_packets = 0u32;
    let mut last_dcf_time: Option<lionel_dcf77::DateTime> = None;
    let mut efr = lionel_dcf39::Decoder::default();
    let mut previous_efr: Option<(u32, u64)> = None;
    let mut efr_packets = 0u32;
    let mut last_efr_time: Option<lionel_dcf77::DateTime> = None;
    let mut rds = lionel_rds::Decoder::default();
    let mut cw = astra918_firmware::lionel_cw::Decoder::default();
    let mut last_page = u32::MAX;
    let mut timed: Option<TimedSession> = None;
    let mut timed_head = 0usize;
    let mut timed_len = 0usize;
    let mut timed_slot: Option<u64> = None;
    let mut timed_collecting = false;
    let mut timed_result_ready = false;
    let mut timed_wrong_mode = false;
    let mut timed_messages: heapless::Vec<lionel_ft8::Message, 16> = heapless::Vec::new();
    let mut last_report = 0u32;
    loop {
        let command = DECODER_COMMAND.load(Ordering::Acquire);
        let Some(kind) = DecoderKind::from_code(command & 7) else {
            timed = None;
            // Sleep until a selection arrives; SIO interrupts still support
            // the flash driver's pause/resume handshake.
            cortex_m::asm::wfe();
            continue;
        };
        if configured != command {
            dcf = lionel_dcf77::Decoder::default();
            previous_minute = None;
            dcf_packets = 0;
            last_dcf_time = None;
            efr = lionel_dcf39::Decoder::default();
            previous_efr = None;
            efr_packets = 0;
            last_efr_time = None;
            rds = lionel_rds::Decoder::default();
            cw = astra918_firmware::lionel_cw::Decoder::default();
            last_page = u32::MAX;
            last_report = 0;
            timed_head = 0;
            timed_len = 0;
            timed_slot = None;
            timed_collecting = false;
            timed_wrong_mode = false;
            timed_messages.clear();
            timed_result_ready = false;
            timed = None;
            if kind.slot_period_us().is_some() {
                timed = TimedSession::new(workspace, kind);
            }
            configured = command;
            announcement_pending = true;
        }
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
            if command & 7 == DecoderKind::Dcf77 as u32
                && block.mode == Mode::Am
                && block.sample_rate == 12_000
            {
                if !continuous {
                    dcf = lionel_dcf77::Decoder::default();
                    previous_minute = None;
                }
                for sample in &block.samples[..usize::from(block.len)] {
                    if let Some(utc) = dcf.push(*sample) {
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
                        "{}  PACKETS {}\nBITS {}/59  ERR {}",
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
                        kind: DecoderKind::Dcf77,
                        page: 0,
                        page_count: 1,
                        text,
                    });
                }
            } else if command & 7 == DecoderKind::Dcf138 as u32
                && block.mode == Mode::Usb
                && block.sample_rate == 12_000
            {
                if !continuous {
                    efr = lionel_dcf39::Decoder::default();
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
                        "{} PACKETS {}\nUART ERR {} FRAME ERR {}",
                        match DECODER_CLOCK_STATE.load(Ordering::Acquire) {
                            1 => "CLOCK SET",
                            2 => "CLOCK ERROR",
                            _ => "DCF39",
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
                        kind: DecoderKind::Dcf138,
                        page: 0,
                        page_count: 1,
                        text,
                    });
                }
            } else if let Some(period_us) = kind.slot_period_us() {
                let Some(TimedSession {
                    decoder,
                    history: timed_history,
                }) = timed.as_mut()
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
                if !matches!(block.mode, Mode::Usb | Mode::Lsb)
                    || block.sample_rate != 12_000
                    || (kind == DecoderKind::Wspr && block.mode != Mode::Usb)
                {
                    if !timed_wrong_mode {
                        timed_wrong_mode = true;
                        let mut text = String::new();
                        let _ = text.push_str(if kind == DecoderKind::Wspr {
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
                        timed_messages =
                            decoder.messages(|| DECODER_COMMAND.load(Ordering::Acquire) == command);
                        timed_result_ready = true;
                        last_page = u32::MAX;
                    }
                }
            } else if command & 7 == DecoderKind::Cw as u32 {
                if !continuous {
                    cw = astra918_firmware::lionel_cw::Decoder::default();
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
            } else if command & 7 == DecoderKind::Rds as u32 {
                let page = DECODER_PAGE.load(Ordering::Acquire);
                if block.mode == Mode::Wfm && block.sample_rate == 160_000 {
                    if !continuous {
                        rds = lionel_rds::Decoder::default();
                    }
                    let mut updated = false;
                    for sample in &block.samples[..usize::from(block.len)] {
                        updated |= rds.push(*sample);
                    }
                    if page != last_page
                        || updated
                        || block.sample_index.wrapping_sub(last_report) >= 160_000
                    {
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
    ACTIVE.store(active, Ordering::Release);
    AUDIO.lock(|q| q.borrow_mut().clear());
    AUDIO_CHANGED.signal(());
}

fn cat_line_changed() {
    CAT_EPOCH.fetch_add(1, Ordering::AcqRel);
    CAT_LINE_CHANGED.signal(());
}

#[embassy_executor::task]
async fn usb_task(mut device: embassy_usb::UsbDevice<'static, UsbDriver>) {
    device.run().await;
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
        let (speaker_fill, speaker_under, speaker_over) = SPEAKER.lock(|q| {
            let q = q.borrow();
            (q.len(), q.underruns, q.overruns)
        });
        let (usb_under, usb_over) = AUDIO.lock(|q| {
            let q = q.borrow();
            (q.underruns, q.overruns)
        });
        defmt::info!(
            "rx stats: iq_blocks={} iq_faults={} max_iq_backlog={} max_dsp_block_us={} dsp_slice_wall_permille={} max_lcd_strip_us={} lcd_faults={}",
            IQ_BLOCKS.load(Ordering::Relaxed),
            IQ_FAULTS.load(Ordering::Relaxed),
            IQ_BACKLOG_MAX.load(Ordering::Relaxed),
            DSP_BLOCK_US_MAX.load(Ordering::Relaxed),
            slice_permille,
            LCD_STRIP_US_MAX.load(Ordering::Relaxed),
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
    let mut held = 0u16;
    loop {
        Timer::after_millis(10).await;
        if button.is_low() {
            held = held.saturating_add(1);
            if held >= 150 {
                hold.set_low();
                held = 0;
            }
        } else {
            held = 0;
        }
    }
}

#[embassy_executor::task]
async fn battery_task(
    mut adc: adc::Adc<'static, adc::Blocking>,
    mut channel: adc::Channel<'static>,
    charge: Input<'static>,
) {
    loop {
        let mv = adc
            .blocking_read(&mut channel)
            .map(|raw| u32::from(raw) * 9_900 / 4095)
            .unwrap_or(0);
        BATTERY_MV.store(mv, Ordering::Relaxed);
        // Charger STAT drives the gate of Q4; GP47 is pulled low while Q4 conducts.
        CHARGE_STATUS.store(u32::from(charge.is_low()), Ordering::Relaxed);
        Timer::after_secs(2).await;
    }
}

#[embassy_executor::task]
async fn audio_task(mut output: AudioIn) {
    loop {
        output.wait_enabled().await;
        if !ACTIVE.load(Ordering::Acquire) {
            Timer::after_millis(1).await;
            continue;
        }
        let mut packet = [0; MAX_PACKET_BYTES];
        let count = if READY.load(Ordering::Acquire) {
            AUDIO.lock(|q| q.borrow_mut().packet(&mut packet))
        } else {
            24
        };
        let _ = select(
            AUDIO_CHANGED.wait(),
            with_timeout(Duration::from_millis(4), output.write(&packet[..count])),
        )
        .await;
    }
}

#[embassy_executor::task]
async fn cat_task(mut cdc: CdcAcmClass<'static, UsbDriver>) {
    loop {
        cdc.wait_connection().await;
        let mut parser = Parser::default();
        let epoch = USB_EPOCH.load(Ordering::Acquire);
        let mut cat_epoch = CAT_EPOCH.load(Ordering::Acquire);
        loop {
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

#[embassy_executor::task]
async fn panel_task(mut display: lcd::Display, mut touch: touch_bus::Bus) {
    use astra918_firmware::{
        lionel_touch::{self, Contact, Tracker},
        lionel_ui::{Panel, ReceiverStatus, receiver_status},
    };
    let mut panel = Panel::default();
    let mut tracker = Tracker::default();
    let mut displayed = None;
    let mut observed: Option<Settings> = None;
    let mut save_at = Instant::now() + Duration::from_secs(5);
    let mut was_down = false;
    let mut dirty = true;
    let mut press_rows = None;
    let mut shown_status = (u32::MAX, false, ReceiverStatus::Starting);
    let mut selected_decoder = None;
    let mut display_ready = display.initialize_checked().await;
    if display_ready {
        let startup = loop {
            if let Some((settings, _)) = UI_SETTINGS.lock(|v| *v.borrow()) {
                break settings;
            }
            Timer::after_millis(10).await;
        };
        panel.screen = astra918_firmware::lionel_ui::Screen::Splash;
        panel.orientation = if startup.rotation == 4 {
            0
        } else {
            startup.rotation
        };
        display_ready = display
            .redraw(&panel, &startup, 0, false, ReceiverStatus::Starting, None)
            .await;
        if display_ready {
            Timer::after_millis(1500).await;
        }
        panel.screen = astra918_firmware::lionel_ui::Screen::Home;
    }
    let mut display_retry_at = Instant::now() + Duration::from_secs(2);
    loop {
        if !display_ready && Instant::now() >= display_retry_at {
            display_ready = display.initialize_checked().await;
            display_retry_at = Instant::now() + Duration::from_secs(2);
            dirty = true;
        }
        let desired_decoder = if panel.screen == astra918_firmware::lionel_ui::Screen::Decoder {
            panel.decoder
        } else {
            None
        };
        if desired_decoder != selected_decoder {
            // Stop immediately before retuning, so stale data cannot reach a new decoder.
            decoder_command(None);
            UI_REQUESTS.send(UiRequest::Decoder(desired_decoder)).await;
            let accepted = UI_REPLY.wait().await;
            if accepted {
                selected_decoder = desired_decoder;
                decoder_command(desired_decoder);
            } else if desired_decoder.is_none() && selected_decoder.is_some() {
                // Keep autosave suspended until restoration can be retried.
                panel.screen = astra918_firmware::lionel_ui::Screen::Decoder;
                panel.decoder = selected_decoder;
                panel.decoder_text.clear();
                let _ = panel
                    .decoder_text
                    .push_str("RESTORE FAILED - BACK TO RETRY");
                dirty = true;
            } else {
                selected_decoder = desired_decoder;
                panel.decoder_text.clear();
                let _ = panel.decoder_text.push_str("RECEIVER TUNE FAILED");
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
                    dirty = true;
                }
            }
            cortex_m::asm::sev();
        }
        while let Ok((generation, utc, timestamp)) = DECODER_CLOCK.try_receive() {
            if generation == DECODER_COMMAND.load(Ordering::Acquire)
                && matches!(
                    desired_decoder,
                    Some(DecoderKind::Dcf77 | DecoderKind::Dcf138)
                )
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
            if panel.orientation != orientation {
                panel.orientation = orientation;
                tracker.cancel(&mut panel);
                dirty = true;
                press_rows = None;
            }
            panel.meter = SIGNAL_LEVEL.load(Ordering::Relaxed) as u8;
            panel.recording = ACTIVE.load(Ordering::Acquire);
            panel.ready = receiver_status(
                READY.load(Ordering::Acquire),
                SPEAKER_PRIMED.load(Ordering::Acquire),
                RX_FAULT.load(Ordering::Acquire),
            ) == ReceiverStatus::Ready;
            let clock = RTC_TIME.lock(|value| *value.borrow());
            let clock_changed = panel.clock != clock;
            panel.clock = clock;
            let battery = BATTERY_MV.load(Ordering::Relaxed);
            let battery = (2000..=5000).contains(&battery).then_some(battery as u16);
            let battery_changed = panel.battery_mv != battery;
            panel.battery_mv = battery;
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
            dirty |= panel.set_saved_settings(saved_settings);
            if display_ready && (displayed != Some(settings) || dirty) {
                display.set_brightness(settings.brightness);
                let status = (
                    SIGNAL_LEVEL.load(Ordering::Relaxed),
                    ACTIVE.load(Ordering::Acquire),
                    receiver_status(
                        READY.load(Ordering::Acquire),
                        SPEAKER_PRIMED.load(Ordering::Acquire),
                        RX_FAULT.load(Ordering::Acquire),
                    ),
                );
                display_ready = display
                    .redraw(&panel, &settings, status.0 as u8, status.1, status.2, None)
                    .await;
                shown_status = status;
                displayed = Some(settings);
                dirty = false;
                press_rows = None;
            } else if display_ready && let Some(rows) = press_rows.take() {
                let status = (
                    SIGNAL_LEVEL.load(Ordering::Relaxed),
                    ACTIVE.load(Ordering::Acquire),
                    receiver_status(
                        READY.load(Ordering::Acquire),
                        SPEAKER_PRIMED.load(Ordering::Acquire),
                        RX_FAULT.load(Ordering::Acquire),
                    ),
                );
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
                        ACTIVE.load(Ordering::Acquire),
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
                    512..640
                } else {
                    72..168
                };
                display_ready = display
                    .redraw(
                        &panel,
                        &settings,
                        SIGNAL_LEVEL.load(Ordering::Relaxed) as u8,
                        ACTIVE.load(Ordering::Acquire),
                        receiver_status(
                            READY.load(Ordering::Acquire),
                            SPEAKER_PRIMED.load(Ordering::Acquire),
                            RX_FAULT.load(Ordering::Acquire),
                        ),
                        Some(rows),
                    )
                    .await;
            } else if display_ready && panel.screen == astra918_firmware::lionel_ui::Screen::Home {
                let status = (
                    SIGNAL_LEVEL.load(Ordering::Relaxed),
                    ACTIVE.load(Ordering::Acquire),
                    receiver_status(
                        READY.load(Ordering::Acquire),
                        SPEAKER_PRIMED.load(Ordering::Acquire),
                        RX_FAULT.load(Ordering::Acquire),
                    ),
                );
                if shown_status != status {
                    display_ready = display
                        .redraw(
                            &panel,
                            &settings,
                            status.0 as u8,
                            status.1,
                            status.2,
                            Some(224..560),
                        )
                        .await;
                    shown_status = status;
                }
            }
            let contact =
                with_timeout(Duration::from_millis(20), lionel_touch::read(&mut touch)).await;
            match contact {
                Ok(Ok(contact)) => {
                    let released = matches!(contact, Contact::Released) && was_down;
                    let cancelled =
                        matches!(contact, Contact::Multiple | Contact::Invalid) && was_down;
                    was_down = !matches!(contact, Contact::Released);
                    let is_home = panel.screen == astra918_firmware::lionel_ui::Screen::Home;
                    let old_press = panel.pressed_bounds();
                    if let Some(next) = tracker.update(&mut panel, contact, settings) {
                        UI_REQUESTS
                            .send(UiRequest::Edit(Edit {
                                base: settings,
                                next,
                                relative_frequency: is_home,
                            }))
                            .await;
                        let _ = UI_REPLY.wait().await;
                    }
                    if let Some(action) = panel.take_time_action() {
                        UI_REQUESTS.send(UiRequest::Time(action)).await;
                        let _ = UI_REPLY.wait().await;
                        dirty = true;
                    }
                    let new_press = panel.pressed_bounds();
                    if old_press != new_press && !released && !cancelled {
                        if panel.orientation % 2 == 1 {
                            dirty = true;
                        } else {
                            press_rows = old_press.or(new_press).map(|bounds| {
                                astra918_firmware::lionel_display::rows_for_landscape_bounds(
                                    &bounds,
                                )
                            });
                        }
                    }
                    dirty |= released || cancelled;
                }
                _ => {
                    tracker.cancel(&mut panel);
                    dirty |= was_down;
                    was_down = false;
                }
            }
            if !was_down
                && selected_decoder.is_none()
                && saved_settings != Some(settings)
                && Instant::now() >= save_at
            {
                panel.save_started();
                // Paint the progress message before starting the
                // flash operation, which may stall XIP and USB.
                if display_ready {
                    let status = receiver_status(
                        READY.load(Ordering::Acquire),
                        SPEAKER_PRIMED.load(Ordering::Acquire),
                        RX_FAULT.load(Ordering::Acquire),
                    );
                    display_ready = display
                        .redraw(
                            &panel,
                            &settings,
                            SIGNAL_LEVEL.load(Ordering::Relaxed) as u8,
                            ACTIVE.load(Ordering::Acquire),
                            status,
                            None,
                        )
                        .await;
                }
                UI_REQUESTS.send(UiRequest::Save).await;
                panel.save_completed(UI_REPLY.wait().await);
                save_at = Instant::now() + Duration::from_secs(30);
                dirty = true;
            }
        }
        Timer::after_millis(20).await;
    }
}

#[derive(Clone, Copy)]
enum Engine {
    Stop,
    Start(Settings),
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
    let mut decoder: Option<ReceiveDsp> = None;
    let mut stream_settings: Option<Settings> = None;
    let mut block = [(0i16, 0i16); 64];
    let mut signal_meter = SignalMeter::default();
    let mut meter_time = Instant::now();
    let mut audio_generation = u32::MAX;
    let mut audio_index = 0u32;
    let mut decoder_samples = [0i16; BLOCK_SAMPLES];
    let mut decoder_len = 0usize;
    loop {
        match select(ENGINE.receive(), Timer::after_micros(100)).await {
            Either::First((ticket, command)) => {
                decoder_stream_boundary();
                let result = match command {
                    Engine::Stop => {
                        stream_settings = None;
                        READY.store(false, Ordering::Release);
                        SPEAKER_PRIMED.store(false, Ordering::Release);
                        CAPTURE_RUNNING.store(false, Ordering::Release);
                        SIGNAL_LEVEL.store(0, Ordering::Relaxed);
                        signal_meter.reset();
                        meter_time = Instant::now();
                        decoder = None;
                        AUDIO.lock(|q| q.borrow_mut().clear());
                        SPEAKER.lock(|q| q.borrow_mut().clear());
                        capture.stop()
                    }
                    Engine::Start(settings) => {
                        stream_settings = Some(settings);
                        decoder = ReceiveDsp::new(&settings);
                        if decoder.is_some() {
                            capture.start()
                        } else {
                            Err(Error::Profile)
                        }
                    }
                };
                if result.is_err() {
                    decoder = None;
                }
                CAPTURE_RUNNING.store(decoder.is_some() && result.is_ok(), Ordering::Release);
                ENGINE_ACK.send((ticket, result)).await;
            }
            Either::Second(()) => {}
        }
        let mut capture_failed = false;
        if let Some(decoder) = decoder.as_mut() {
            for _ in 0..8 {
                match capture.read_samples(&mut block) {
                    Ok(Some(_)) => {
                        let started = Instant::now();
                        IQ_BLOCKS.fetch_add(1, Ordering::Relaxed);
                        let mut speaker = [0i16; 64];
                        let mut usb = [0i16; 64];
                        let (mut speaker_count, mut usb_count) = (0, 0);
                        let (mut speaker_full_scale, mut usb_full_scale) = (0, 0);
                        let mut block_power = 0_u32;
                        let generation = DECODER_COMMAND.load(Ordering::Acquire);
                        if audio_generation != generation {
                            audio_generation = generation;
                            audio_index = 0;
                            decoder_len = 0;
                        }
                        let selected = generation & 7 != 0;
                        let settings = stream_settings.expect("active DSP has stream settings");
                        for (i, q) in block {
                            let i_scaled = i32::from(i) >> 8;
                            let q_scaled = i32::from(q) >> 8;
                            block_power += (i_scaled * i_scaled + q_scaled * q_scaled) as u32;
                            let audio = decoder.process_for_decoder(i, q, selected);
                            if let Some(sample) = audio.decoder {
                                decoder_samples[decoder_len] = sample;
                                decoder_len += 1;
                                if decoder_len == BLOCK_SAMPLES {
                                    let message = AudioBlock {
                                        generation,
                                        sample_index: audio_index,
                                        sample_rate: if settings.mode == Mode::Wfm {
                                            160_000
                                        } else {
                                            12_000
                                        },
                                        frequency_hz: settings.frequency,
                                        mode: settings.mode,
                                        capture_read_us: started.as_micros(),
                                        len: BLOCK_SAMPLES as u8,
                                        samples: decoder_samples,
                                    };
                                    audio_index = audio_index.wrapping_add(BLOCK_SAMPLES as u32);
                                    decoder_len = 0;
                                    if DECODER_AUDIO.try_send(message).is_err() {
                                        DECODER_DROPPED.fetch_add(1, Ordering::Relaxed);
                                    } else {
                                        cortex_m::asm::sev();
                                    }
                                }
                            }
                            if let Some(sample) = audio.speaker {
                                speaker_full_scale +=
                                    u32::from(sample == i16::MIN || sample == i16::MAX);
                                speaker[speaker_count] = sample;
                                speaker_count += 1;
                            }
                            if let Some(sample) = audio.usb {
                                usb_full_scale +=
                                    u32::from(sample == i16::MIN || sample == i16::MAX);
                                usb[usb_count] = sample;
                                usb_count += 1;
                            }
                        }
                        signal_meter.add_block(block_power, block.len() as u32);
                        SPEAKER_FULL_SCALE.fetch_add(speaker_full_scale, Ordering::Relaxed);
                        USB_FULL_SCALE.fetch_add(usb_full_scale, Ordering::Relaxed);
                        SPEAKER.lock(|q| q.borrow_mut().push(&speaker[..speaker_count]));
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
                    Ok(None) => break,
                    Err(_) => {
                        IQ_FAULTS.fetch_add(1, Ordering::Relaxed);
                        READY.store(false, Ordering::Release);
                        SPEAKER_PRIMED.store(false, Ordering::Release);
                        RX_FAULT.store(true, Ordering::Release);
                        CAPTURE_RUNNING.store(false, Ordering::Release);
                        let _ = capture.stop();
                        capture_failed = true;
                        break;
                    }
                }
            }
        }
        if capture_failed {
            decoder_stream_boundary();
            decoder = None;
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
    let mut clock: Option<ClockSteering> = None;
    let mut current_rate = 0;
    let mut running = false;
    let mut banks = DmaBankCycle::default();
    let mut output_stall = TxStallMonitor::default();
    loop {
        let rate = SPEAKER_RATE.load(Ordering::Acquire);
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
        if current_rate != rate {
            SPEAKER_PRIMED.store(false, Ordering::Release);
            current_rate = rate;
            clock = ClockSteering::new(rate, (rate / 250 * 4) as usize);
            running = false;
        }
        let count = (rate / 250) as usize;
        let target = count * 4;
        if !running {
            // Prime two 4 ms DMA banks plus the 16 ms queue target.
            if SPEAKER.lock(|q| q.borrow().len()) < target + 2 * count {
                Timer::after_millis(1).await;
                continue;
            }
            amplifier.set_low();
            SPEAKER_IDLE.store(false, Ordering::Release);
            let mut prepared = speaker.stop_dma().is_ok();
            let mut fade = SpeakerFadeIn::new(rate);
            for index in 0..2 {
                let filled = speaker.bank(index, count).is_some_and(|bank| {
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
            amplifier.set_high();
            SPEAKER_PRIMED.store(true, Ordering::Release);
        }
        let completion = with_timeout(Duration::from_millis(20), speaker.completion()).await;
        let completed = match completion.ok().and_then(|bits| banks.completed(bits)) {
            Some(index) => index,
            None => {
                SPEAKER_PRIMED.store(false, Ordering::Release);
                amplifier.set_low();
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
            SPEAKER.lock(|q| {
                let mut queue = q.borrow_mut();
                queue.take(bank).then_some(queue.len())
            })
        });
        if let Some(fill) = fill {
            let (divider, ppm) = clock.as_mut().unwrap().update(fill);
            SPEAKER_CORRECTION_PPM.store(ppm as i32, Ordering::Relaxed);
            speaker.set_clock_divider(divider);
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
        let codec_rate = if next.mode == Mode::Wfm {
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
        let config = next.radio_config()?;
        with_timeout(
            Duration::from_secs(3),
            chip.configure_recovering_clock_with_if(
                config,
                next.controls(),
                ReferenceClock::External,
                next.frequency >= 2_000_000,
                next.if_frequency(),
            ),
        )
        .await
        .map_err(|_| Error::Timeout)??;
        with_timeout(Duration::from_millis(100), chip.mute(false))
            .await
            .map_err(|_| Error::Timeout)??;
        engine(Engine::Start(next)).await?;
    }
    if rf_change || current.volume != next.volume {
        lionel_codec::set_volume(chip.bus_mut(), next.volume)
            .await
            .map_err(|_| Error::I2c)?;
    }
    if rf_change || current.muted != next.muted {
        lionel_codec::mute(chip.bus_mut(), next.muted)
            .await
            .map_err(|_| Error::I2c)?;
    }
    Ok(())
}

/// Publish a successfully applied stream after its settings are visible.
/// No await occurs between the capture check and these stores on core 0.
fn activate_stream(settings: Settings) -> bool {
    if !CAPTURE_RUNNING.load(Ordering::Acquire) {
        return false;
    }
    SPEAKER_RATE.store(settings.mode.profile().audio_rate, Ordering::Release);
    READY.store(true, Ordering::Release);
    true
}

fn load_settings(flash: &mut Storage) -> Option<(Settings, u32, u32, bool)> {
    let mut newest = None;
    for slot in 0..2 {
        let mut page = [0; nv::PAGE];
        let mut commit = [0; nv::PAGE];
        let offset = nv::BASE + slot * nv::SECTOR as u32;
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

fn write_settings(
    flash: &mut Storage,
    settings: Settings,
    sequence: u32,
    slot: u32,
) -> Result<(), Error> {
    let offset = nv::BASE + slot * nv::SECTOR as u32;
    let page = lionel_persistence::record(settings, sequence);
    let commit = nv::commit_page(&page);
    flash
        .blocking_erase(offset, offset + nv::SECTOR as u32)
        .map_err(|_| Error::Readback)?;
    flash
        .blocking_write(offset, &page)
        .map_err(|_| Error::Readback)?;
    flash
        .blocking_write(offset + nv::PAGE as u32, &commit)
        .map_err(|_| Error::Readback)?;
    let mut read_page = [0; nv::PAGE];
    let mut read_commit = [0; nv::PAGE];
    flash
        .blocking_read(offset, &mut read_page)
        .map_err(|_| Error::Readback)?;
    flash
        .blocking_read(offset + nv::PAGE as u32, &mut read_commit)
        .map_err(|_| Error::Readback)?;
    if lionel_persistence::decode(&read_page, &read_commit) != Some((settings, sequence)) {
        return Err(Error::Readback);
    }
    Ok(())
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // The linker places the core-0 stack above the decoder workspace.
    embassy_rp::install_core0_stack_guard().expect("core-0 stack guard");
    let p = embassy_rp::init(Default::default());
    embassy_rp::multicore::spawn_core1(
        p.CORE1,
        CORE1_STACK.init(embassy_rp::multicore::Stack::new()),
        decoder_core,
    );
    let power_hold = Output::new(p.PIN_39, Level::High);
    let battery_adc = adc::Adc::new_blocking(p.ADC, adc::Config::default());
    let battery_channel = adc::Channel::new_pin(p.PIN_40, Pull::None);
    let charge = Input::new(p.PIN_47, Pull::None);
    spawner.spawn(battery_task(battery_adc, battery_channel, charge).unwrap());
    let power_button = Input::new(p.PIN_38, Pull::Up);
    spawner.spawn(power_task(power_hold, power_button).unwrap());
    spawner.spawn(diagnostics_task().unwrap());
    let amplifier = Output::new(p.PIN_0, Level::Low);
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
    let driver = usb::Driver::new(p.USB, Irqs);
    let mut config = Config::new(lionel_usb_identity::VID, lionel_usb_identity::PID);
    config.device_class = 0xef;
    config.device_sub_class = 2;
    config.device_protocol = 1;
    config.manufacturer = Some("Lionel receiver");
    config.product = Some("Lionel Audio CAT");
    config.serial_number = serial.map(|s| core::str::from_utf8(&s[..]).unwrap());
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
    spawner.spawn(usb_task(builder.build()).unwrap());
    spawner.spawn(audio_task(audio).unwrap());
    spawner.spawn(cat_task(cdc).unwrap());
    let capture = capture::Capture::new(p.PIO0, p.DMA_CH0, p.PIN_44, p.PIN_45, p.PIN_46, Irqs);
    spawner.spawn(engine_task(capture).unwrap());
    let speaker = speaker::Speaker::new(
        p.PIO2, p.DMA_CH2, p.DMA_CH3, p.PIN_1, p.PIN_3, p.PIN_4, p.PIN_5, Irqs,
    );
    spawner.spawn(speaker_task(speaker, amplifier).unwrap());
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
        p.PIN_36,
        p.PIN_37,
        p.PWM_SLICE10,
        Irqs,
    );
    let touch = touch_bus::Bus::new(p.I2C0, p.PIN_33, p.PIN_32);
    spawner.spawn(panel_task(display, touch).unwrap());
    let control_bus = i2c_bus::Bus::new(p.I2C1, p.PIN_7, p.PIN_6);
    let mut chip = Chip::new(control_bus, embassy_time::Delay);
    let codec_ok =
        lionel_codec::initialize(chip.bus_mut(), &mut embassy_time::Delay, Rate::Hz12000)
            .await
            .is_ok();
    let mut flash = Storage::new_blocking(p.FLASH);
    let stored = load_settings(&mut flash);
    let mut saved_sequence = stored.map_or(0, |(_, sequence, _, _)| sequence);
    let mut saved_slot = stored.map(|(_, _, slot, _)| slot);
    let mut saved_settings = stored.and_then(|(settings, _, _, lionel)| lionel.then_some(settings));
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
    let mut rtc_initialized = false;
    let mut imu_at = Instant::now();
    let mut imu_address = None;
    let mut orientation_detector = astra918_firmware::lionel_orientation::Detector::default();
    let mut fairness = RequestFairness::default();
    let mut decoder_original: Option<Settings> = None;
    loop {
        if Instant::now() >= imu_at {
            if receiver.applied().rotation == 4 {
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
                }
                if let Some(address) = imu_address {
                    match with_timeout(
                        Duration::from_millis(30),
                        astra918_firmware::lionel_orientation::sample(chip.bus_mut(), address),
                    )
                    .await
                    {
                        Ok(Ok(axes)) => AUTO_ORIENTATION.store(
                            u32::from(orientation_detector.update(axes)),
                            Ordering::Relaxed,
                        ),
                        _ => imu_address = None,
                    }
                }
            }
            imu_at = Instant::now() + Duration::from_millis(200);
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
            let kind = DecoderKind::from_code(DECODER_COMMAND.load(Ordering::Acquire) & 7);
            let poll_ms = if kind.and_then(DecoderKind::slot_period_us).is_some() {
                125
            } else {
                1000
            };
            rtc_at = Instant::now() + Duration::from_millis(poll_ms);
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
            Timer::at(core::cmp::min(core::cmp::min(retry_at, rtc_at), imu_at)),
        )
        .await
        {
            Either::First(request) => {
                fairness.served(matches!(request, Either::Second(_)));
                request
            }
            Either::Second(()) => continue,
        };
        let current = receiver.applied();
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
            let desired = match kind {
                Some(kind) => {
                    astra918_firmware::lionel_decoder::time_receiver_settings(current, kind)
                }
                None => decoder_original.map(|original| {
                    astra918_firmware::lionel_decoder::restore_time_settings(current, original)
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
                            .lock(|settings| *settings.borrow_mut() = Some((next, saved_settings)));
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
            let result = if saved_settings == Some(current) {
                true
            } else {
                let paused = engine(Engine::Stop).await.is_ok();
                SPEAKER_RATE.store(0, Ordering::Release);
                let idle = with_timeout(Duration::from_millis(100), async {
                    while !SPEAKER_IDLE.load(Ordering::Acquire) {
                        Timer::after_millis(1).await;
                    }
                })
                .await
                .is_ok();
                let slot = saved_slot.map_or(0, |slot| 1 - slot);
                let sequence = saved_sequence.wrapping_add(1);
                let written =
                    paused && idle && write_settings(&mut flash, current, sequence, slot).is_ok();
                if written {
                    saved_slot = Some(slot);
                    saved_sequence = sequence;
                    saved_settings = Some(current);
                    UI_SETTINGS.lock(|settings| {
                        *settings.borrow_mut() = Some((current, saved_settings));
                    });
                }
                initialized = apply(&mut chip, current, current, false).await.is_ok()
                    && activate_stream(current);
                RX_FAULT.store(!initialized, Ordering::Release);
                written
            };
            UI_REPLY.signal(result);
            continue;
        }
        let (command, candidate) = match request {
            Either::First(command) => (
                Some(command),
                lionel_cat::candidate(current, command, last_fm),
            ),
            Either::Second(UiRequest::Edit(edit)) => (None, Some(edit.rebase(current))),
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
                let applied = apply(&mut chip, current, next, initialized || !rf_edit)
                    .await
                    .is_ok()
                    && astra918_firmware::lionel::capture_ready_for_edit(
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
                        .lock(|settings| *settings.borrow_mut() = Some((next, saved_settings)));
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
