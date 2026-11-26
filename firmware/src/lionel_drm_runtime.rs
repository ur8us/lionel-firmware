extern crate alloc;

use alloc::vec::Vec;
use astra918_firmware::lionel_drm::{
    ScanStage, Status,
    receiver::{Decoder, HfSampleRate, ModeEInfo, scan_hf_at_rate},
};
use core::{
    alloc::{GlobalAlloc, Layout},
    cell::RefCell,
    mem::MaybeUninit,
    ptr::{NonNull, null_mut},
    sync::atomic::{AtomicU32, AtomicUsize, Ordering},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use linked_list_allocator::Heap;

struct Storage {
    fast: Heap,
    bulk: Heap,
    bulk_base: usize,
}

// Small decoder allocations. Large Mode E metrics borrow the same linker
// workspace as the timed decoders.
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
    bulk_base: crate::lionel_device_info::PSRAM_BASE,
})));

// SAFETY: A cross-core critical section protects both exclusive heap regions.
unsafe impl GlobalAlloc for PsramHeap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        critical_section::with(|cs| {
            let mut heap = self.0.borrow_ref_mut(cs);
            // Keep the 3072-point HF acquisition FFT work arrays in SRAM
            // when space is available. Long interleavers still use PSRAM.
            let fast_limit = if matches!(
                crate::drm_capture(),
                Some(crate::DecoderKind::DrmHf | crate::DecoderKind::DrmInfoB)
            ) {
                3072 * size_of::<(f32, f32)>() + 16
            } else {
                8192
            };
            if layout.size() <= fast_limit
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
                let psram = heap.bulk_base..heap.bulk_base + heap.bulk.size();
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

pub fn init(base: usize, bytes: u32) {
    // SAFETY: Startup verified this window. The reserved range is exclusive
    // to the allocator and this method runs once, before starting core 1.
    critical_section::with(|cs| unsafe {
        let fast = (&raw mut FAST_HEAP).cast::<u8>();
        let mut heap = HEAP.0.borrow_ref_mut(cs);
        // All DRM modes share one PSRAM ring. It absorbs acquisition bursts
        // and leaves the internal heap available for FFT and tracking data.
        let heap_base = base + IQ_BYTES;
        heap.fast.init(fast, FAST_HEAP_BYTES);
        heap.bulk_base = heap_base;
        heap.bulk.init(heap_base as *mut u8, bytes as usize - IQ_BYTES);
        IQ_BASE.store(base, Ordering::Release);
    });
    defmt::info!("DRM PSRAM heap at {:x}", base);
}

pub const MIN_PSRAM_BYTES: u32 = 8 * 1024 * 1024;
pub const HF_RATE: HfSampleRate = HfSampleRate::Hz24000;
pub const HF_BANDWIDTH: u32 = 10_000;

#[repr(C)]
pub struct Iq {
    pub generation: u32,
    pub index: u64,
    pub samples: [(i16, i16); 64],
}

const IQ_BLOCKS: usize = 2048;
const IQ_BYTES: usize = IQ_BLOCKS * core::mem::size_of::<Iq>();
const _: () = assert!(IQ_BYTES < MIN_PSRAM_BYTES as usize);
const _: () = assert!(core::mem::align_of::<Iq>() <= core::mem::align_of::<u64>());
static IQ_BASE: AtomicUsize = AtomicUsize::new(0);
static IQ_WRITE: AtomicU32 = AtomicU32::new(0);
static IQ_READ: AtomicU32 = AtomicU32::new(0);
static SCAN_CAPTURED: AtomicU32 = AtomicU32::new(0);

pub fn accepting_iq(generation: u32) -> bool {
    SCAN_CAPTURED.load(Ordering::Acquire) != generation
}

fn slot(index: u32) -> *mut Iq {
    let start = IQ_BASE.load(Ordering::Acquire) as *mut Iq;
    start.wrapping_add(index as usize & (IQ_BLOCKS - 1))
}

/// The capture task is the sole producer and owns a slot until publication.
pub fn enqueue_iq(block: Iq) -> bool {
    let write = IQ_WRITE.load(Ordering::Relaxed);
    if write.wrapping_sub(IQ_READ.load(Ordering::Acquire)) == IQ_BLOCKS as u32 {
        return false;
    }
    // SAFETY: Startup reserved the ring and the consumer has released this slot.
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
pub static SPECTRUM: embassy_sync::signal::Signal<
    CriticalSectionRawMutex,
    (u32, astra918_firmware::lionel_analyzer::Spectrum),
> = embassy_sync::signal::Signal::new();
pub static SCAN: embassy_sync::signal::Signal<CriticalSectionRawMutex, (u32, ScanStage, Status)> =
    embassy_sync::signal::Signal::new();
static AUDIO_EPOCH: AtomicU32 = AtomicU32::new(0);

#[inline(never)]
pub fn analyze_spectrum(
    command: u32,
    current: &AtomicU32,
    profile: astra918_firmware::lionel_analyzer::SpectrumProfile,
) {
    let mut analyzer = astra918_firmware::lionel_analyzer::drm::Analyzer::new(profile);
    let mut next = None;
    while command == current.load(Ordering::Acquire) {
        let Some(iq) = dequeue_iq() else {
            cortex_m::asm::wfe();
            continue;
        };
        if iq.generation != command {
            continue;
        }
        if next.is_some_and(|index| index != iq.index) {
            analyzer.reset();
        }
        next = Some(iq.index + iq.samples.len() as u64);
        if let Some(spectrum) = analyzer.push_block(&iq.samples) {
            SPECTRUM.signal((command, spectrum));
        }
    }
}

/// Capture a finite contiguous HF recording before decoding its metadata.
#[inline(never)]
pub fn scan_metadata(command: u32, current: &AtomicU32, rate: u32) {
    use embassy_time::{Duration, Instant};
    const SNAPSHOT_SECONDS: usize = 4;
    let cap = rate as usize * SNAPSHOT_SECONDS;
    let mut samples = Vec::<(i16, i16)>::new();
    let mut outcome = ScanStage::NoMemory;
    let mut status = Status::default();
    if samples.try_reserve_exact(cap).is_ok() {
        SCAN.signal((command, ScanStage::Capturing, Status::default()));
        let started = Instant::now();
        let mut next = None;
        let mut restarts = 0u32;
        while command == current.load(Ordering::Acquire)
            && started.elapsed() < Duration::from_secs(10)
            && samples.len() < cap
        {
            let Some(iq) = dequeue_iq() else {
                cortex_m::asm::wfe();
                continue;
            };
            if iq.generation != command {
                continue;
            }
            if next.is_some_and(|index| index != iq.index) {
                samples.clear();
                restarts += 1;
            }
            next = Some(iq.index + iq.samples.len() as u64);
            let remaining = cap - samples.len();
            samples.extend_from_slice(&iq.samples[..remaining.min(iq.samples.len())]);
        }
        if command != current.load(Ordering::Acquire) {
            return;
        }
        SCAN_CAPTURED.store(command, Ordering::Release);
        outcome = ScanStage::CaptureInterrupted;
        if samples.len() == cap {
            SCAN.signal((command, ScanStage::Decoding, Status::default()));
            let decoding = Instant::now();
            status = scan_hf_at_rate(&samples, HF_RATE, || command == current.load(Ordering::Acquire));
            outcome = ScanStage::Complete;
            defmt::info!(
                "DRM scan rate={} samples={} capture_us={=u64} decode_us={=u64} restarts={} FAC={} SDC={} services={}",
                rate, cap, (decoding - started).as_micros(), decoding.elapsed().as_micros(),
                restarts, status.digital.fac, status.digital.sdc, status.services.len(),
            );
            for service in &status.services {
                defmt::info!("DRM scan service: {}", defmt::Debug2Format(service));
            }
        } else {
            defmt::warn!("DRM scan incomplete: rate={} collected={} restarts={}", rate, samples.len(), restarts);
        }
    }
    SCAN_CAPTURED.store(command, Ordering::Release);
    drop(samples);
    if command == current.load(Ordering::Acquire) {
        SCAN.signal((command, outcome, status));
    }
    while command == current.load(Ordering::Acquire) {
        cortex_m::asm::wfe();
    }
}

/// Process the VHF scan as I/Q arrives and show the first valid description.
/// A completed scan stays on screen until the next user action.
#[inline(never)]
pub fn scan_mode_e_live(command: u32, current: &AtomicU32) {
    use embassy_time::{Duration, Instant};
    const SNAPSHOT: u64 = 4 * 240_000;

    let started = Instant::now();
    let mut scanner = ModeEInfo::default();
    let mut status = Status::default();
    let mut first_info = None;
    let mut start = None;
    let mut next = None;
    let mut received = 0;
    let mut gaps = 0;
    SCAN.signal((command, ScanStage::Decoding, Status::default()));
    'scan: while received < SNAPSHOT
        && started.elapsed() < Duration::from_secs(10)
        && command == current.load(Ordering::Acquire)
    {
        let Some(iq) = dequeue_iq() else {
            cortex_m::asm::wfe();
            continue;
        };
        if iq.generation != command {
            continue;
        }
        if next.is_some_and(|index| index != iq.index) {
            gaps += 1;
            scanner.restart();
            start = Some(iq.index);
        }
        let start = *start.get_or_insert(iq.index);
        received = iq.index + iq.samples.len() as u64 - start;
        next = Some(start + received);
        for (i, q) in iq.samples {
            if scanner.push(i, q) {
                status = scanner.status();
                if first_info.is_none() && !status.services.is_empty() {
                    first_info = Some(started.elapsed().as_micros());
                    SCAN.signal((command, ScanStage::Complete, status.clone()));
                }
                if scanner.complete(&status) {
                    break 'scan;
                }
            }
        }
    }
    if command != current.load(Ordering::Acquire) {
        return;
    }
    SCAN_CAPTURED.store(command, Ordering::Release);
    let latest = scanner.status();
    if latest.digital.sdc != 0 || status.digital.sdc == 0 {
        status = latest;
    }
    let outcome = if first_info.is_some() || received >= SNAPSHOT {
        ScanStage::Complete
    } else {
        ScanStage::CaptureInterrupted
    };
    defmt::info!(
        "DRM Mode E Info samples={=u64} wall_us={=u64} first_info_us={=u64} gaps={} FAC={} SDC={} services={}",
        received, started.elapsed().as_micros(), first_info.unwrap_or(0), gaps,
        status.digital.fac, status.digital.sdc, status.services.len(),
    );
    for service in &status.services {
        defmt::info!("DRM scan service: {}", defmt::Debug2Format(service));
    }
    SCAN.signal((command, outcome, status));
    while command == current.load(Ordering::Acquire) {
        cortex_m::asm::wfe();
    }
}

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

fn queue_audio(
    command: u32,
    current: &AtomicU32,
    service: u8,
    config: &[u8],
    data: &[u8],
    crc: Option<u8>,
) {
    #[cfg(feature = "drm-hf-audio")]
    if command == current.load(Ordering::Acquire) {
        let mut bytes = Vec::with_capacity(data.len() + usize::from(crc.is_some()));
        bytes.extend(crc);
        bytes.extend_from_slice(data);
        let _ = UNITS.try_send(AccessUnit {
            generation: command,
            epoch: AUDIO_EPOCH.load(Ordering::Acquire),
            service,
            config: config.to_vec(),
            bytes,
        });
    }
    #[cfg(not(feature = "drm-hf-audio"))]
    let _ = (command, current, service, config, data, crc);
}

pub fn receive(command: u32, current: &AtomicU32) {
    use embassy_time::Instant;

    let mut decoder = Decoder::for_firmware_at_rate(HF_RATE);
    let mut input = [0.0f32; 512];
    let mut filled = 0;
    let mut next = None;
    let mut last_report = 0u64;
    let mut previous = Status::default();
    let mut service = u32::MAX;
    let mut gaps = 0u32;
    let mut peak_decode_us = 0u64;
    while command == current.load(Ordering::Acquire) {
        if let Some(iq) = dequeue_iq() {
            if iq.generation != command {
                continue;
            }
            if next.is_some_and(|n| n != iq.index) {
                gaps += 1;
                defmt::info!("DRM HF input gap: expected={=u64} actual={=u64} count={}", next.unwrap(), iq.index, gaps);
                decoder = Decoder::for_firmware_at_rate(HF_RATE);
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
                decoder.services.select(u8::try_from(request).ok());
                AUDIO_GENERATION.store(0, Ordering::Release);
            }
            let page = PAGE.load(Ordering::Relaxed);
            decoder.services.page = page as u16;
            decoder.services.offset = (page >> 16) as u16;
            let stage = decoder.services.stage();
            let started = Instant::now();
            decoder.push(&input, |id, params, data, crc| {
                queue_audio(command, current, id, &params.type9_bytes, data, crc);
            });
            peak_decode_us = peak_decode_us.max(started.elapsed().as_micros());
            if stage != decoder.services.stage()
                || iq.index.saturating_sub(last_report) >= u64::from(HF_RATE.hz())
            {
                last_report = iq.index;
                let status = decoder.status(AUDIO_GENERATION.load(Ordering::Acquire) == command);
                let queued = IQ_WRITE.load(Ordering::Acquire).wrapping_sub(IQ_READ.load(Ordering::Relaxed));
                defmt::info!(
                    "DRM HF rate={} at={=u64} FAC={} SDC={} MSC={} peak_us={=u64} queued={} gaps={}",
                    HF_RATE.hz(), iq.index, status.digital.fac, status.digital.sdc, status.digital.msc,
                    peak_decode_us, queued, gaps,
                );
                peak_decode_us = 0;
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
            .is_some_and(|kind| command & crate::DECODER_MASK == kind as u32);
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

/// Recover DRM+ control and multiplex blocks on core 1.
#[inline(never)]
pub fn receive_mode_e(
    command: u32,
    current: &AtomicU32,
    dropped: &AtomicU32,
    workspace: &mut [MaybeUninit<u64>],
) {
    use astra918_firmware::{
        lionel_drm::{Lock, receiver::Services},
        lionel_drm_mode_e::{FrameDecoder, Frontend, MscMetrics},
    };
    use embassy_time::Instant;

    const SYMBOL_SAMPLES: u64 = 600;
    const REPORT_BLOCKS: usize = 240_000 / 64;
    const METRIC_WORDS: usize = size_of::<MscMetrics>() / size_of::<u64>();
    const _: () = assert!(size_of::<MscMetrics>().is_multiple_of(size_of::<u64>()));
    const _: () = assert!(align_of::<MscMetrics>() <= align_of::<u64>());

    let mut metrics = workspace.get_mut(..METRIC_WORDS).map(|words| {
        words.fill(MaybeUninit::new(0));
        // SAFETY: This exclusive, aligned slice has the size of MscMetrics.
        // The words are initialized to zero, valid for both f32 fields.
        unsafe { &mut *words.as_mut_ptr().cast::<MscMetrics>() }
    });

    let initial_drops = dropped.load(Ordering::Relaxed);
    let mut frontend = Frontend::default();
    let mut decoder = FrameDecoder::default();
    let mut services = Services::for_firmware();
    let mut previous = Status::default();
    let (mut fac, mut sdc, mut msc) = (0u32, 0u32, 0u32);
    let mut last_fac = None;
    let mut next = None;
    let mut report_blocks = 0;
    let mut power_sum = 0u64;
    let mut bucket = 0;
    let mut bucket_us = 0;
    let mut peak_us = 0;
    let mut selected = u32::MAX;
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
            services.reset();
            last_fac = None;
            AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
            AUDIO_GENERATION.store(0, Ordering::Release);
            previous = Status::default();
            REPORT.signal((command, Status::default()));
        }
        next = Some(iq.index + iq.samples.len() as u64);
        let started = Instant::now();
        let (i, q) = iq.samples[0];
        power_sum += u64::from(i32::from(i).unsigned_abs().pow(2))
            + u64::from(i32::from(q).unsigned_abs().pow(2));
        let stage = services.stage();
        for (i, q) in iq.samples {
            if frontend.push(i, q) {
                if let Some(frame) =
                    decoder.push_symbol_with_metrics(frontend.carriers(), metrics.as_deref_mut())
                {
                    fac = fac.saturating_add(1);
                    services.update_mode_e_fac(frame);
                    last_fac = Some(iq.index);
                }
                if let Some(block) = decoder.take_sdc() {
                    sdc = sdc.saturating_add(1);
                    services.update_sdc(&block.data);
                }
                if let Some(block) = decoder.take_msc() {
                    msc = msc.saturating_add(1);
                    let request = SELECT.load(Ordering::Relaxed);
                    if request != selected {
                        selected = request;
                        services.select(u8::try_from(selected).ok());
                        AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
                        AUDIO_GENERATION.store(0, Ordering::Release);
                    }
                    services.push_mode_e(&block, |id, params, data, crc| {
                        queue_audio(command, current, id, &params.type9_bytes, data, crc);
                    });
                }
            }
        }
        let current_bucket = iq.index / SYMBOL_SAMPLES;
        if current_bucket != bucket {
            peak_us = peak_us.max(bucket_us);
            bucket = current_bucket;
            bucket_us = 0;
        }
        bucket_us += started.elapsed().as_micros();
        report_blocks += 1;
        if stage != services.stage() || report_blocks == REPORT_BLOCKS {
            let page = PAGE.load(Ordering::Relaxed);
            services.page = page as u16;
            services.offset = (page >> 16) as u16;
            services.select(u8::try_from(SELECT.load(Ordering::Relaxed)).ok());
            let timing = frontend.timing();
            let lock = if last_fac.is_some_and(|last| iq.index.saturating_sub(last) < 60_000) {
                Lock::Locked
            } else if timing.is_some() {
                Lock::Tracking
            } else {
                Lock::Searching
            };
            let mut status = Status {
                lock,
                mode: 'E',
                bandwidth_hz: 100_000,
                audio: lock == Lock::Locked && AUDIO_GENERATION.load(Ordering::Acquire) == command,
                audio_backend: cfg!(feature = "drm-hf-audio"),
                ..Status::default()
            };
            if lock == Lock::Locked {
                status = services.status(status);
            }
            if status != previous {
                previous = status.clone();
                REPORT.signal((command, status));
            }
        }
        if report_blocks == REPORT_BLOCKS {
            let timing = frontend.timing();
            let drops = dropped.load(Ordering::Relaxed).wrapping_sub(initial_drops);
            let power = (power_sum / REPORT_BLOCKS as u64) as u32;
            let cp = timing.map_or(0, |timing| (timing.confidence * 100.0) as u32);
            defmt::info!(
                "DRM Mode E: fac={} sdc={} msc={} peak_us={} iq_lost={} power={} cp={}",
                fac, sdc, msc, peak_us, drops, power, cp
            );
            report_blocks = 0;
            power_sum = 0;
            peak_us = 0;
        }
    }
}
