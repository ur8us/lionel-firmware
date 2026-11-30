//! Core-1 FM instruments. Core 0 forwards one short raw I/Q snapshot on demand.
use crate::{DECODER_AUDIO, DECODER_COMMAND, FM_REPORT, Shared, UI_SETTINGS, Workspace};
use astra918_firmware::{
    lionel::Mode,
    lionel_analyzer::{FM_RF_HALF_SPAN_KHZ, FM_RF_RATE, FM_STEREO_RATE, FmAnalyzer, FmSpectrum, FmSpectrumTraces, FmSpectrumView},
    lionel_decoder::{AudioBlock, BLOCK_SAMPLES, StreamTracker},
    lionel_dsp::FmMultiplex,
    lionel_spectrum::FftAnalyzer,
};
use core::{cell::RefCell, sync::atomic::{AtomicU32, Ordering}};
use embassy_sync::{blocking_mutex::{Mutex, raw::CriticalSectionRawMutex}, signal::Signal};

const SIZE: usize = 2048;
type FmFft = FftAnalyzer<SIZE, { SIZE / 2 }>;
const PHASE_RATE: u32 = 240_000;
pub static VIEW: AtomicU32 = AtomicU32::new(0);
pub static SPECTRUM: Signal<CriticalSectionRawMutex, (u32, FmSpectrum)> = Signal::new();

struct RfCapture {
    ticket: u32,
    sent: usize,
}

static RF_REQUEST: AtomicU32 = AtomicU32::new(0);
static RF: Shared<RfCapture> = Mutex::new(RefCell::new(RfCapture { ticket: 0, sent: 0 }));

pub fn capture_rf(command: u32, iq: &[(i16, i16)]) {
    if RF_REQUEST.load(Ordering::Relaxed) != command {
        return;
    }
    RF.lock(|slot| {
        let mut slot = slot.borrow_mut();
        if RF_REQUEST.load(Ordering::Relaxed) != command {
            return;
        }
        let count = iq.len().min(SIZE - slot.sent);
        // On-demand RF frames use the existing decoder queue. The distinct
        // rate and ticket leave the live 240 ksps stream's indexing intact.
        for chunk in iq[..count].chunks(BLOCK_SAMPLES / 2) {
            let mut samples = [0; BLOCK_SAMPLES];
            for (pair, &(i, q)) in samples.as_chunks_mut::<2>().0.iter_mut().zip(chunk) {
                *pair = [i, q];
            }
            if DECODER_AUDIO.try_send(AudioBlock {
                generation: command,
                sample_index: slot.sent as u32,
                sample_rate: FM_RF_RATE,
                frequency_hz: 0,
                mode: Mode::Wfm,
                capture_read_us: u64::from(slot.ticket),
                len: (2 * chunk.len()) as u8,
                samples,
            }).is_err() {
                // Drop only this optional snapshot. The worker retries it.
                RF_REQUEST.store(0, Ordering::Release);
                break;
            }
            slot.sent += chunk.len();
        }
        if slot.sent == SIZE {
            RF_REQUEST.store(0, Ordering::Release);
        }
    });
    cortex_m::asm::sev();
}

fn request_rf(command: u32) -> u32 {
    RF.lock(|slot| {
        let mut slot = slot.borrow_mut();
        slot.ticket = slot.ticket.wrapping_add(1);
        slot.sent = 0;
        RF_REQUEST.store(command, Ordering::Release);
        slot.ticket
    })
}

#[inline(never)]
pub fn receive(command: u32) {
    let deemphasis = UI_SETTINGS.lock(|state| state.borrow().map_or(50, |value| value.0.wfm_deemphasis_us));
    let mut analyzer = FmAnalyzer::new(deemphasis);
    let mut mpx = FmMultiplex::default();

    let mut snapshot = [(0i16, 0i16); SIZE];
    let mut stream = StreamTracker::default();
    let mut view = None;
    let mut used = 0;
    let mut next_fft = 0u32;
    let mut rf_pending = None;
    let mut last_log = None;
    while command == DECODER_COMMAND.load(Ordering::Acquire) {
        while let Ok(block) = DECODER_AUDIO.try_receive() {
            if command != DECODER_COMMAND.load(Ordering::Acquire) { break; }
            if block.generation != command || block.mode != Mode::Wfm {
                continue;
            }
            if block.sample_rate == FM_RF_RATE {
                if rf_pending.is_some_and(|(ticket, _)| u64::from(ticket) == block.capture_read_us)
                    && block.sample_index as usize == used
                    && used + usize::from(block.len) / 2 <= SIZE
                {
                    for &[i, q] in block.samples[..usize::from(block.len)].as_chunks::<2>().0 {
                        snapshot[used] = (i, q);
                        used += 1;
                    }
                }
                continue;
            }
            if block.sample_rate != PHASE_RATE {
                continue;
            }
            let continuous = stream.accept(&block);
            let selected = FmSpectrumView::from_code(VIEW.load(Ordering::Relaxed));
            let previous_view = view;
            if !continuous || selected != view {
                RF_REQUEST.store(0, Ordering::Relaxed);
                rf_pending = None;
                used = 0;
                view = selected;
                next_fft = block.sample_index;
            }
            if !continuous || selected != previous_view {
                analyzer.reset();
                mpx.reset();
            }
            if !continuous {
                crate::FM_WORK_GAPS.fetch_add(1, Ordering::Relaxed);
            }
            crate::FM_WORK_BLOCKS.fetch_add(1, Ordering::Relaxed);
            let ready = view.is_some() && block.sample_index.wrapping_sub(next_fft) < 1 << 31;
            let phase_samples = if view == Some(FmSpectrumView::Rf) { 0 } else { usize::from(block.len) };
            for &sample in &block.samples[..phase_samples] {
                let Some(mpx_sample) = mpx.push_pair(sample, true) else { continue; };
                if view != Some(FmSpectrumView::Mpx) && let Some(report) = analyzer.push(mpx_sample) {
                    if last_log.is_none_or(|last| block.sample_index.wrapping_sub(last) >= PHASE_RATE) {
                        last_log = Some(block.sample_index);
                        defmt::info!("FM measurements: {}", defmt::Debug2Format(&report));
                    }
                    FM_REPORT.signal((command, report));
                }
                if ready && used < SIZE {
                    let pair = match view {
                        Some(FmSpectrumView::Mpx) => Some((mpx_sample.saturating_mul(2), 0)),
                        Some(FmSpectrumView::Audio) => analyzer.stereo_sample(),
                        _ => None,
                    };
                    if let Some(pair) = pair {
                        snapshot[used] = pair;
                        used += 1;
                    }
                }
            }
            let Some(view) = view.filter(|_| ready) else { continue; };
            if view == FmSpectrumView::Rf && used < SIZE {
                if rf_pending.is_none_or(|(_, started)| block.sample_index.wrapping_sub(started) > PHASE_RATE / 8) {
                    used = 0;
                    rf_pending = Some((request_rf(command), block.sample_index));
                }
                continue;
            }
            if used != SIZE { continue; }
            rf_pending = None;
            // Borrow the decoder arena only for the transform. The LCD may
            // hold it for the current transfer, so retry on the next block.
            let Some(mut workspace) = Workspace::try_acquire() else { continue; };
            let words = workspace.decoder();
            if size_of_val(words) < size_of::<FmFft>() {
                used = 0;
                next_fft = block.sample_index.wrapping_add(PHASE_RATE / 4);
                continue;
            }
            const _: () = assert!(align_of::<FmFft>() <= align_of::<u64>());
            // SAFETY: This lease owns the aligned arena and checked its size.
            let storage = unsafe { &mut *words.as_mut_ptr().cast::<core::mem::MaybeUninit<FmFft>>() };
            let fft = FmFft::initialize(storage);
            for &(i, q) in &snapshot {
                fft.push(i, if view == FmSpectrumView::Rf { q } else { 0 });
            }
            let traces = match view {
                FmSpectrumView::Rf => {
                    let half_span = FM_RF_HALF_SPAN_KHZ * 1_000;
                    FmSpectrumTraces::Wide(fft.measure_band(FM_RF_RATE, -half_span, half_span, false))
                }
                FmSpectrumView::Mpx => FmSpectrumTraces::Wide(fft.measure_band(160_000, 0, 80_000, true)),
                FmSpectrumView::Audio => {
                    let left = fft.measure_band(FM_STEREO_RATE, 0, 25_000, true);
                    for &(_, q) in &snapshot { fft.push(q, 0); }
                    let right = fft.measure_band(FM_STEREO_RATE, 0, 25_000, true);
                    FmSpectrumTraces::Stereo([left, right])
                }
            };
            drop(workspace);
            SPECTRUM.signal((command, FmSpectrum { view, traces }));
            used = 0;
            next_fft = block.sample_index.wrapping_add(PHASE_RATE / 4);
        }
        cortex_m::asm::wfe();
    }
    RF_REQUEST.store(0, Ordering::Release);
}
