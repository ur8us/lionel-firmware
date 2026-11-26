extern crate alloc;

#[cfg(feature = "drm-hf-audio")]
use alloc::vec::Vec;
use astra918_firmware::lionel_drm::{Status, receiver::Decoder};
use core::{
    alloc::{GlobalAlloc, Layout},
    cell::RefCell,
    mem::MaybeUninit,
    ptr::{NonNull, null_mut},
    sync::atomic::{AtomicU32, Ordering},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use linked_list_allocator::Heap;

struct Storage {
    fast: Heap,
    bulk: Heap,
}

// Keep room for the largest timed decoder and its one-second PCM pre-roll.
const FAST_HEAP_BYTES: usize = if cfg!(feature = "freedv") {
    80 * 1024
} else {
    90 * 1024
};
#[unsafe(link_section = ".uninit.drm_heap")]
static mut FAST_HEAP: MaybeUninit<[u64; FAST_HEAP_BYTES / 8]> = MaybeUninit::uninit();

struct PsramHeap(critical_section::Mutex<RefCell<Storage>>);
#[global_allocator]
static HEAP: PsramHeap = PsramHeap(critical_section::Mutex::new(RefCell::new(Storage {
    fast: Heap::empty(),
    bulk: Heap::empty(),
})));

// SAFETY: A cross-core critical section protects both exclusive heap regions.
unsafe impl GlobalAlloc for PsramHeap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        critical_section::with(|cs| {
            let mut heap = self.0.borrow_ref_mut(cs);
            // Small FFT and processing buffers benefit from on-chip SRAM.
            // Large interleavers and codec allocations go directly to PSRAM.
            if layout.size() <= 8192
                && let Ok(ptr) = heap.fast.allocate_first_fit(layout)
            {
                return ptr.as_ptr();
            }
            heap.bulk
                .allocate_first_fit(layout)
                .map_or(null_mut(), NonNull::as_ptr)
        })
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        if let Some(ptr) = NonNull::new(ptr) {
            critical_section::with(|cs| {
                let mut heap = self.0.borrow_ref_mut(cs);
                let psram = crate::lionel_device_info::PSRAM_BASE
                    ..crate::lionel_device_info::PSRAM_BASE + 16 * 1024 * 1024;
                let owner = if psram.contains(&ptr.as_ptr().addr()) {
                    &mut heap.bulk
                } else {
                    &mut heap.fast
                };
                // SAFETY: The global allocator receives allocations it returned for this layout.
                unsafe { owner.deallocate(ptr, layout) };
            });
        }
    }
}

pub fn init(bytes: u32) {
    // SAFETY: Startup verified this window. The reserved range is exclusive
    // to the allocator and this method runs once, before starting core 1.
    critical_section::with(|cs| unsafe {
        let fast = (&raw mut FAST_HEAP).cast::<u8>();
        let mut heap = HEAP.0.borrow_ref_mut(cs);
        // Keep the producer and consumer off the shared flash bus at the
        // continuous capture rate. The IQ ring shares the existing SRAM budget.
        heap.fast.init(fast.add(IQ_BYTES), FAST_HEAP_BYTES - IQ_BYTES);
        heap.bulk.init(crate::lionel_device_info::PSRAM_BASE as *mut u8, bytes as usize);
    });
}

pub const MIN_PSRAM_BYTES: u32 = 8 * 1024 * 1024;

#[repr(C)]
pub struct Iq {
    pub generation: u32,
    pub index: u64,
    pub samples: [(i16, i16); 64],
}

const IQ_BLOCKS: usize = 128;
const IQ_BYTES: usize = IQ_BLOCKS * core::mem::size_of::<Iq>();
const _: () = assert!(IQ_BYTES < FAST_HEAP_BYTES);
const _: () = assert!(core::mem::align_of::<Iq>() <= core::mem::align_of::<u64>());
static IQ_WRITE: AtomicU32 = AtomicU32::new(0);
static IQ_READ: AtomicU32 = AtomicU32::new(0);

fn slot(index: u32) -> *mut Iq {
    (&raw mut FAST_HEAP).cast::<Iq>().wrapping_add(index as usize & (IQ_BLOCKS - 1))
}

/// The capture task is the sole producer and owns a slot until publication.
pub fn enqueue_iq(block: Iq) -> bool {
    let write = IQ_WRITE.load(Ordering::Relaxed);
    if write.wrapping_sub(IQ_READ.load(Ordering::Acquire)) == IQ_BLOCKS as u32 {
        return false;
    }
    // SAFETY: The consumer has released this slot in the reserved SRAM ring.
    unsafe { slot(write).write(block) };
    IQ_WRITE.store(write.wrapping_add(1), Ordering::Release);
    true
}

fn dequeue_iq() -> Option<Iq> {
    let read = IQ_READ.load(Ordering::Relaxed);
    if read == IQ_WRITE.load(Ordering::Acquire) {
        return None;
    }
    // SAFETY: The sole producer published a complete block in this slot.
    let block = unsafe { slot(read).read() };
    IQ_READ.store(read.wrapping_add(1), Ordering::Release);
    Some(block)
}
pub static SELECT: AtomicU32 = AtomicU32::new(u32::MAX);
pub static CHANNEL: AtomicU32 = AtomicU32::new(0);
pub static PAGE: AtomicU32 = AtomicU32::new(0);
pub static REPORT: embassy_sync::signal::Signal<CriticalSectionRawMutex, (u32, Status)> =
    embassy_sync::signal::Signal::new();
pub static AUDIO_GENERATION: AtomicU32 = AtomicU32::new(0);
static AUDIO_EPOCH: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "drm-hf-audio")]
pub struct AccessUnit {
    pub generation: u32,
    pub epoch: u32,
    pub service: u8,
    pub config: Vec<u8>,
    pub bytes: Vec<u8>,
}
#[cfg(feature = "drm-hf-audio")]
pub static UNITS: Channel<CriticalSectionRawMutex, AccessUnit, 32> = Channel::new();

pub fn receive(command: u32, current: &AtomicU32) {
    let mut decoder = Decoder::default();
    let mut input = [0.0f32; 512];
    let mut filled = 0;
    let mut next = None;
    let mut last_report = 0u64;
    let mut previous = Status::default();
    let mut service = u32::MAX;
    while command == current.load(Ordering::Acquire) {
        if let Some(iq) = dequeue_iq() {
            if iq.generation != command {
                continue;
            }
            if next.is_some_and(|n| n != iq.index) {
                decoder = Decoder::default();
                filled = 0;
                service = u32::MAX;
                previous = Status::default();
                AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
                AUDIO_GENERATION.store(0, Ordering::Release);
                last_report = iq.index;
                REPORT.signal((command, Status::default()));
            }
            next = Some(iq.index + 64);
            for (pair, (i, q)) in input[filled..filled + 128]
                .chunks_exact_mut(2)
                .zip(iq.samples)
            {
                pair[0] = i as f32 / 32768.0;
                pair[1] = q as f32 / 32768.0;
            }
            filled += 128;
            if filled != input.len() {
                continue;
            }
            filled = 0;
            let request = SELECT.load(Ordering::Relaxed);
            if request != service {
                service = request;
                decoder.select(u8::try_from(request).ok());
                AUDIO_GENERATION.store(0, Ordering::Release);
            }
            let page = PAGE.load(Ordering::Relaxed);
            decoder.page = page as u16;
            decoder.offset = (page >> 16) as u16;
            decoder.push(&input, |_id, _params, _bytes, _crc| {
                #[cfg(feature = "drm-hf-audio")]
                {
                    if command != current.load(Ordering::Acquire) {
                        return;
                    }
                    let mut bytes = Vec::with_capacity(_bytes.len() + 1);
                    bytes.extend(_crc);
                    bytes.extend_from_slice(_bytes);
                    let _ = UNITS.try_send(AccessUnit {
                        generation: command,
                        epoch: AUDIO_EPOCH.load(Ordering::Acquire),
                        service: _id,
                        config: _params.type9_bytes.clone(),
                        bytes,
                    });
                }
            });
            if iq.index.saturating_sub(last_report) >= 24_000 {
                last_report = iq.index;
                let status = decoder.status(AUDIO_GENERATION.load(Ordering::Acquire) == command);
                if status != previous {
                    previous = status.clone();
                    REPORT.signal((command, status));
                }
            }
        } else {
            cortex_m::asm::wfe();
        }
    }
}

#[cfg(feature = "drm-hf-audio")]
mod c_heap {
    use super::{GlobalAlloc, HEAP, Layout};
    use core::ptr::{self, null_mut};

    const HEADER: usize = 16;

    // Any Newlib fallback allocation outside the four wrapped APIs must
    // fail instead of creating a second overlapping heap.
    #[unsafe(no_mangle)]
    extern "C" fn _sbrk(_increment: isize) -> *mut u8 {
        usize::MAX as *mut u8
    }

    fn layout(size: usize) -> Option<Layout> {
        Layout::from_size_align(size.max(1).checked_add(HEADER)?, HEADER).ok()
    }

    #[unsafe(no_mangle)]
    unsafe extern "C" fn __wrap_malloc(size: usize) -> *mut u8 {
        let Some(layout) = layout(size) else {
            return null_mut();
        };
        let raw = unsafe { HEAP.alloc(layout) };
        if raw.is_null() {
            return raw;
        }
        unsafe {
            raw.cast::<usize>().write(size);
            raw.add(HEADER)
        }
    }

    #[unsafe(no_mangle)]
    unsafe extern "C" fn __wrap_calloc(count: usize, size: usize) -> *mut u8 {
        let Some(size) = count.checked_mul(size) else {
            return null_mut();
        };
        let ptr = unsafe { __wrap_malloc(size) };
        if !ptr.is_null() {
            unsafe { ptr.write_bytes(0, size) };
        }
        ptr
    }

    #[unsafe(no_mangle)]
    unsafe extern "C" fn __wrap_free(ptr: *mut u8) {
        if !ptr.is_null() {
            let raw = unsafe { ptr.sub(HEADER) };
            let size = unsafe { raw.cast::<usize>().read() };
            if let Some(layout) = layout(size) {
                unsafe { HEAP.dealloc(raw, layout) };
            }
        }
    }

    #[unsafe(no_mangle)]
    unsafe extern "C" fn __wrap_realloc(old: *mut u8, size: usize) -> *mut u8 {
        if old.is_null() {
            return unsafe { __wrap_malloc(size) };
        }
        if size == 0 {
            unsafe { __wrap_free(old) };
            return null_mut();
        }
        let ptr = unsafe { __wrap_malloc(size) };
        if !ptr.is_null() {
            let previous = unsafe { old.sub(HEADER).cast::<usize>().read() };
            unsafe {
                ptr::copy_nonoverlapping(old, ptr, previous.min(size));
                __wrap_free(old);
            }
        }
        ptr
    }
}

#[cfg(feature = "drm-hf-audio")]
#[embassy_executor::task]
pub async fn audio_task() {
    use alloc::collections::VecDeque;
    use astra918_firmware::lionel_drm::Channel;
    use astra918_firmware::lionel_drm_audio::Audio;
    use embassy_time::{Duration, Instant, Timer};

    let mut codec = None;
    let mut key: Option<(u8, Vec<u8>)> = None;
    let mut pcm = VecDeque::new();
    let mut generation = 0;
    let mut audio_epoch = 0;
    let mut selection = u32::MAX;
    let mut output_channel = Channel::Mix;
    let mut primed = false;
    let mut next = Instant::now();
    loop {
        let command = crate::DECODER_COMMAND.load(Ordering::Acquire);
        let epoch = AUDIO_EPOCH.load(Ordering::Acquire);
        let requested = SELECT.load(Ordering::Relaxed);
        let channel = match CHANNEL.load(Ordering::Relaxed) {
            1 => Channel::Left,
            2 => Channel::Right,
            _ => Channel::Mix,
        };
        let active = crate::drm_capture()
            == Some(astra918_firmware::lionel_decoder::DecoderKind::DrmHf)
            && command & crate::DECODER_MASK
                == astra918_firmware::lionel_decoder::DecoderKind::DrmHf as u32;
        if !active || command != generation || epoch != audio_epoch || requested != selection {
            codec = None;
            key = None;
            pcm.clear();
            primed = false;
            generation = command;
            audio_epoch = epoch;
            selection = requested;
            AUDIO_GENERATION.store(0, Ordering::Release);
        }
        if channel != output_channel {
            output_channel = channel;
            pcm.clear();
            primed = false;
        }
        if !active {
            while UNITS.try_receive().is_ok() {}
            Timer::after_millis(2).await;
            next = Instant::now();
            continue;
        }
        let now = Instant::now();
        if now >= next {
            let steps = ((now - next).as_millis() as usize + 1).min(8);
            let mut samples = [0i16; 96];
            let count = steps * 12;
            next += Duration::from_millis(steps as u64);
            if pcm.len() >= 2400 {
                primed = true;
            }
            if primed && pcm.len() >= count {
                for sample in &mut samples[..count] {
                    *sample = pcm.pop_front().unwrap_or(0);
                }
                crate::SPEAKER.lock(|q| q.borrow_mut().push(&samples[..count]));
                if crate::ACTIVE.load(Ordering::Acquire) {
                    crate::AUDIO.lock(|q| q.borrow_mut().push(&samples[..count]));
                }
                AUDIO_GENERATION.store(command, Ordering::Release);
            } else {
                primed = false;
                AUDIO_GENERATION.store(0, Ordering::Release);
            }
        }
        if pcm.len() < 8400
            && let Ok(mut unit) = UNITS.try_receive()
        {
            if unit.generation == command
                && unit.epoch == epoch
                && (requested == u32::MAX || requested == u32::from(unit.service))
            {
                if !key
                    .as_ref()
                    .is_some_and(|(id, cfg)| *id == unit.service && *cfg == unit.config)
                {
                    codec = Audio::new(&unit.config);
                    key = Some((unit.service, unit.config));
                    pcm.clear();
                    primed = false;
                }
                if let Some(codec) = codec.as_mut() {
                    codec.decode(&mut unit.bytes, output_channel, |sample| {
                        pcm.push_back(sample)
                    });
                }
            }
            embassy_futures::yield_now().await;
        } else {
            Timer::at(next).await;
        }
    }
}

/// Exercise the actual CMX, DMA and external I/Q queue at the Mode E rate.
/// Count verified control blocks and recovered multiplex frames within the
/// same queue and CPU budget used for live reception.
#[inline(never)]
pub fn probe_mode_e(
    command: u32,
    current: &AtomicU32,
    results: &Channel<CriticalSectionRawMutex, astra918_firmware::lionel_decoder::DecoderResult, 8>,
    dropped: &AtomicU32,
) {
    use astra918_firmware::{
        lionel_decoder::{DecoderKind, DecoderResult},
        lionel_drm_mode_e::{FrameDecoder, Frontend},
    };
    use core::fmt::Write;
    use embassy_time::Instant;

    const SYMBOL_SAMPLES: u64 = 600;
    const REPORT_BLOCKS: usize = 240_000 / 64;

    let initial_drops = dropped.load(Ordering::Relaxed);
    let mut frontend = Frontend::default();
    let mut decoder = FrameDecoder::default();
    let (mut fac, mut sdc, mut msc) = (0u32, 0u32, 0u32);
    let mut next = None;
    let mut report_blocks = 0;
    let mut bucket = 0;
    let mut bucket_us = 0;
    let mut peak_us = 0;
    let mut edge_db = None;
    while command == current.load(Ordering::Acquire) {
        let Some(iq) = dequeue_iq() else {
            cortex_m::asm::wfe();
            continue;
        };
        if iq.generation != command {
            continue;
        }
        if next.is_some_and(|n| n != iq.index) {
            frontend.reset();
            decoder.reset();
            edge_db = None;
        }
        next = Some(iq.index + iq.samples.len() as u64);
        let started = Instant::now();
        for (i, q) in iq.samples {
            if frontend.push(i, q) {
                let bins = frontend.carriers();
                if decoder.push_symbol(bins).is_some() {
                    fac = fac.saturating_add(1);
                }
                if decoder.take_sdc().is_some() {
                    sdc = sdc.saturating_add(1);
                }
                if decoder.take_msc().is_some() {
                    msc = msc.saturating_add(1);
                }
                let outer = (99..=106).fold(0.0, |power, bin| {
                    power + bins[bin].norm_sqr() + bins[bins.len() - bin].norm_sqr()
                });
                let inner = (20..=27).fold(0.0, |power, bin| {
                    power + bins[bin].norm_sqr() + bins[bins.len() - bin].norm_sqr()
                });
                edge_db = Some((10.0 * libm::log10f((outer + 1e-10) / (inner + 1e-10))) as i32);
            }
        }

        // Charge entire 64-sample batches to the bucket in which they
        // arrive. A bucket may cover nine or ten batches.
        let current_bucket = iq.index / SYMBOL_SAMPLES;
        if current_bucket != bucket {
            peak_us = peak_us.max(bucket_us);
            bucket = current_bucket;
            bucket_us = 0;
        }
        bucket_us += started.elapsed().as_micros();
        report_blocks += 1;
        if report_blocks == REPORT_BLOCKS {
            let mut result = DecoderResult::placeholder(command, DecoderKind::DrmVhfTest);
            result.text.clear();
            if let Some(timing) = frontend.timing() {
                let _ = writeln!(
                    result.text,
                    "CP {:.0}% {:+.0} HZ",
                    timing.confidence * 100.0,
                    timing.offset_hz
                );
                if let Some(db) = edge_db {
                    let _ = writeln!(result.text, "EDGE {db:+} DB");
                }
            } else {
                let _ = writeln!(result.text, "SEARCHING CP");
            }
            let drops = dropped.load(Ordering::Relaxed).wrapping_sub(initial_drops);
            defmt::info!(
                "DRM Mode E: fac={} sdc={} msc={} peak_us={} iq_lost={}",
                fac, sdc, msc, peak_us, drops
            );
            let _ = writeln!(result.text, "FAC {fac} SDC {sdc} MSC {msc}");
            let _ = write!(result.text, "PEAK {peak_us} US\nIQ LOST {drops}");
            let _ = results.try_send(result);
            report_blocks = 0;
            peak_us = 0;
        }
    }
}
