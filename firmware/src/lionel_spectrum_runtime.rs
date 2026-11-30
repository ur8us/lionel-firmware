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
pub static HOP: Signal<CriticalSectionRawMutex, (u32, u32, u32)> = Signal::new();
pub static HOP_RESULT: Signal<CriticalSectionRawMutex, (u32, u32, u32, bool)> = Signal::new();
pub static ROW: Signal<CriticalSectionRawMutex, (u32, u32, Row)> = Signal::new();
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

#[inline(never)]
pub fn receive(command: u32) {
    let mut fft = Analyzer::new();
    while command == DECODER_COMMAND.load(Ordering::Acquire) {
        let Some((plan, view)) = WINDOW.lock(Cell::get) else {
            cortex_m::asm::wfe();
            continue;
        };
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
