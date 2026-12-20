//! RF handoff and analyzer loop. The radio task is the only I2C owner.
use crate::{DECODER_AUDIO, DECODER_COMMAND, DECODER_DROPPED, DECODER_MASK, DecoderKind};
use astra918_firmware::{
    Error,
    chip::Chip,
    lionel::{Mode, Settings, can_live_retune},
    lionel_decoder::{AudioBlock, BLOCK_SAMPLES},
    lionel_spectrum::{Analyzer, IQ_RATE, Row, UNMEASURED, Window},
};
use core::{cell::Cell, sync::atomic::{AtomicU32, Ordering}};
use embassy_sync::{blocking_mutex::{Mutex, raw::CriticalSectionRawMutex}, signal::Signal};
use embassy_time::{Delay, Duration, Instant, with_timeout};

pub static PLAN: AtomicU32 = AtomicU32::new(0);
static WINDOW: Mutex<CriticalSectionRawMutex, Cell<Option<(u32, Window)>>> = Mutex::new(Cell::new(None));
pub static TUNED: AtomicU32 = AtomicU32::new(0);
// At 480 ksample/s the shared queue holds only 3.2 ms of I/Q. Wait for
// this session's FFT and first display window before filling it.
static RF_READY: AtomicU32 = AtomicU32::new(0);
pub static HOP: Signal<CriticalSectionRawMutex, (u32, u32, u32)> = Signal::new();
pub static HOP_RESULT: Signal<CriticalSectionRawMutex, (u32, u32, u32, bool)> = Signal::new();
pub static ROW: Signal<CriticalSectionRawMutex, (u32, u32, Row)> = Signal::new();
// Core 0 only forwards samples needed for the next visible row.
static AUDIO_RESUME_MS: AtomicU32 = AtomicU32::new(0);

pub fn audio_capture_due(now: Instant) -> bool {
    (now.as_millis() as u32).wrapping_sub(AUDIO_RESUME_MS.load(Ordering::Relaxed)) as i32 >= 0
}

static SPECTRUM_ROWS: AtomicU32 = AtomicU32::new(0);

pub fn publish(plan: u32, window: Window) {
    if PLAN.load(Ordering::Relaxed) != plan {
        WINDOW.lock(|slot| {
            slot.set(Some((plan, window)));
            PLAN.store(plan, Ordering::Release);
        });
        cortex_m::asm::sev();
    }
}

#[derive(Default)]
pub struct Input {
    last: (u32, u32),
    settling: usize,
}

impl Input {
    pub fn forward(&mut self, index: u32, iq: &[(i16, i16)]) {
        let generation = DECODER_COMMAND.load(Ordering::Acquire);
        let hz = TUNED.load(Ordering::Acquire);
        if self.last != (generation, hz) {
            self.last = (generation, hz);
            // Discard two milliseconds after lock for the IF filter and DMA.
            self.settling = IQ_RATE as usize / 500;
        }
        if hz == 0 || generation & DECODER_MASK != DecoderKind::Spectrum as u32 {
            return;
        }
        if self.settling != 0 {
            self.settling = self.settling.saturating_sub(iq.len());
            return;
        }
        if RF_READY.load(Ordering::Acquire) != generation {
            return;
        }
        const PAIRS: usize = BLOCK_SAMPLES / 2;
        for (offset, chunk) in iq.chunks_exact(PAIRS).enumerate() {
            let mut samples = [0i16; BLOCK_SAMPLES];
            for (pair, &(i, q)) in samples.as_chunks_mut::<2>().0.iter_mut().zip(chunk) {
                *pair = [i, q];
            }
            if DECODER_AUDIO
                .try_send(AudioBlock {
                    generation,
                    sample_index: index.wrapping_add((offset * PAIRS) as u32),
                    frequency_hz: hz,
                    sample_rate: IQ_RATE,
                    mode: Mode::Wfm,
                    capture_read_us: 0,
                    len: BLOCK_SAMPLES as u8,
                    samples,
                })
                .is_err()
            {
                DECODER_DROPPED.fetch_add(1, Ordering::Relaxed);
            } else {
                cortex_m::asm::sev();
            }
        }
    }
}

pub async fn hop(
    chip: &mut Chip<crate::i2c_bus::Bus, Delay>,
    dial: Settings,
    previous: &mut Option<u32>,
    hz: u32,
) -> bool {
    let next = Settings {
        mode: Mode::Wfm,
        frequency: hz,
        ..dial
    };
    let Ok(config) = next.radio_config() else {
        return false;
    };
    let old = previous.map(|frequency| Settings { frequency, ..next });
    let lo_below = hz >= 2_000_000;
    let result = if let Some(old) = old.filter(|&old| can_live_retune(old, next))
        && let Ok(prior) = old.radio_config()
    {
        with_timeout(
            Duration::from_millis(40),
            chip.retune_spectrum(
                prior,
                config,
                next.controls(),
                lo_below,
                next.if_frequency(),
            ),
        )
        .await
    } else {
        // The low/high-side IF and Auto antenna boundaries change hardware
        // routing. Reconfigure once on crossing them, keeping the I/Q rate.
        with_timeout(
            Duration::from_millis(330),
            chip.configure_recovering_clock_with_if(
                config,
                next.controls(),
                astra918_firmware::astra::ReferenceClock::External,
                lo_below,
                next.if_frequency(),
            ),
        )
        .await
    };
    *previous = match result {
        Ok(Ok(()) | Err(Error::PllUnlocked | Error::Timeout)) => Some(hz),
        _ => None,
    };
    matches!(result, Ok(Ok(())))
}

fn current(command: u32, plan: u32) -> bool {
    command == DECODER_COMMAND.load(Ordering::Acquire) && plan == PLAN.load(Ordering::Acquire)
}

// Use the existing decoder channel. A full queue drops visualization samples
// only. The worker detects gaps by the DMA index before accepting another FFT.
fn send_audio(command: u32, index: u32, settings: Settings, rate: u32, samples: &[i16]) {
    let mut block = AudioBlock {
        generation: command, sample_index: index, frequency_hz: settings.frequency,
        sample_rate: rate, mode: settings.mode, capture_read_us: 0,
        len: samples.len() as u8, samples: [0; BLOCK_SAMPLES],
    };
    block.samples[..samples.len()].copy_from_slice(samples);
    if DECODER_AUDIO.try_send(block).is_ok() { cortex_m::asm::sev(); }
    else { DECODER_DROPPED.fetch_add(1, Ordering::Relaxed); }
}

pub fn forward_phase(command: u32, index: u64, settings: Settings, phase: &[i16]) {
    for (n, chunk) in phase.chunks(BLOCK_SAMPLES).enumerate() {
        let start = (index / 2) as u32;
        send_audio(command, start.wrapping_add((n * BLOCK_SAMPLES) as u32), settings, 240_000, chunk);
    }
}

pub fn forward_iq(command: u32, index: u64, settings: Settings, iq: &[(i16, i16)]) {
    for (n, chunk) in iq.chunks(BLOCK_SAMPLES / 2).enumerate() {
        let mut packed = [0; BLOCK_SAMPLES];
        for (pair, &(i, q)) in packed.as_chunks_mut::<2>().0.iter_mut().zip(chunk) { *pair = [i, q]; }
        let start = (index as u32).wrapping_mul(2).wrapping_add((n * BLOCK_SAMPLES) as u32);
        send_audio(command, start, settings, settings.mode.profile().iq_rate, &packed[..2 * chunk.len()]);
    }
}

/// The FFT lives on the existing worker stack only while this instrument is open.
#[inline(never)]
pub fn receive_audio(command: u32) {
    use astra918_firmware::lionel_spectrum::{AudioProbe, FftAnalyzer, audio_rate, audio_window};
    use astra918_firmware::lionel_decoder::StreamTracker;
    let mut storage = core::mem::MaybeUninit::uninit();
    let fft = FftAnalyzer::<2048, 1024>::initialize(&mut storage);
    let mut stream = StreamTracker::default();
    let mut probe = None;
    let mut next_row = Instant::now();
    AUDIO_RESUME_MS.store(next_row.as_millis() as u32, Ordering::Relaxed);
    let mut tuning = None;
    while DECODER_COMMAND.load(Ordering::Acquire) == command {
        let Ok(block) = DECODER_AUDIO.try_receive() else { cortex_m::asm::wfe(); continue; };
        if block.generation != command || Instant::now() < next_row { continue; }
        if !stream.accept(&block) { fft.reset(1); }
        if tuning != Some((block.mode, block.frequency_hz)) {
            probe = None;
            tuning = Some((block.mode, block.frequency_hz));
            fft.reset(1);
        }
        let probe = match &mut probe {
            Some(probe) => probe,
            empty => {
                let Some(settings) = crate::UI_SETTINGS.lock(|s| s.borrow().map(|s| s.0))
                    .filter(|s| s.mode == block.mode && s.frequency == block.frequency_hz) else { continue; };
                empty.insert(AudioProbe::new(&settings))
            }
        };
        let mut push = |(i, q)| fft.push(i, q);
        let samples = &block.samples[..usize::from(block.len)];
        let full = if block.mode == Mode::Wfm {
            samples.iter().filter_map(|&p| probe.wfm(p)).any(&mut push)
        } else {
            samples.as_chunks::<2>().0.iter().map(|&[i,q]| probe.iq(i,q)).any(&mut push)
        };
        if full {
            next_row = Instant::now() + Duration::from_millis(100);
            AUDIO_RESUME_MS.store(next_row.as_millis() as u32, Ordering::Relaxed);
            let span = audio_window(block.mode).span;
            let row = fft.measure_band(audio_rate(block.mode), 0, span as i32, probe.is_real());
            ROW.signal((command, block.mode.index() as u32, row));
        }
    }
}

#[inline(never)]
pub fn receive(command: u32) {
    let mut fft = Analyzer::new();
    // Blocks left by the preceding decoder cannot belong to this session.
    while command == DECODER_COMMAND.load(Ordering::Acquire) && DECODER_AUDIO.try_receive().is_ok() {}
    while command == DECODER_COMMAND.load(Ordering::Acquire) {
        let Some((plan, view)) = WINDOW.lock(Cell::get) else {
            cortex_m::asm::wfe();
            continue;
        };
        RF_READY.store(command, Ordering::Release);
        let mut row = [UNMEASURED; astra918_firmware::lionel_spectrum::COLUMNS];
        for segment in 0..view.hops() {
            if !current(command, plan) {
                break;
            }

            let hz = view.tune(segment);
            let locked = if TUNED.load(Ordering::Acquire) == hz {
                true
            } else {
                HOP.signal((command, plan, hz));
                loop {
                    while DECODER_AUDIO.try_receive().is_ok() {}
                    if !current(command, plan) {
                        break false;
                    }
                    if let Some((cmd, requested_plan, at, locked)) = HOP_RESULT.try_take()
                        && (cmd, requested_plan, at) == (command, plan, hz)
                    {
                        break locked;
                    }
                    cortex_m::asm::wfe();
                }
            };
            if locked {
                fft.reset(view.decimation());
                let mut next = None;
                let deadline = Instant::now()
                    + Duration::from_millis(
                        350 + u64::from(view.decimation()) * 1024 * 1000 / u64::from(IQ_RATE),
                    );
                while current(command, plan) && Instant::now() < deadline {
                    let Ok(block) = DECODER_AUDIO.try_receive() else {
                        // Poll the deadline as well as the queue on a stopped stream.
                        cortex_m::asm::nop();
                        continue;
                    };
                    if block.generation != command || block.frequency_hz != hz {
                        continue;
                    }
                    if next.is_some_and(|index| index != block.sample_index) {
                        fft.reset(view.decimation());
                    }
                    next = Some(block.sample_index.wrapping_add((BLOCK_SAMPLES / 2) as u32));
                    if block
                        .samples
                        .as_chunks::<2>()
                        .0
                        .iter()
                        .any(|&[i, q]| fft.push(i, q))
                    {
                        // The CMX918's carrier control normalizes I/Q sense
                        // across injection boundaries.
                        fft.measure(view, segment, false, &mut row);
                        break;
                    }
                }
            }
        }
        if current(command, plan) {
            // Keep the previous trace visible while the next sweep fills.
            // Unmeasured columns in a completed sweep represent real gaps.
            ROW.signal((command, plan, row));
            SPECTRUM_ROWS.fetch_add(1, Ordering::Relaxed);
            let last_update = Instant::now();
            // Keep redraws under 5 Hz at the widest instantaneous spans.
            while current(command, plan) && last_update.elapsed() < Duration::from_millis(225) {
                while DECODER_AUDIO.try_receive().is_ok() {}
                cortex_m::asm::wfe();
            }
        }
    }
}
