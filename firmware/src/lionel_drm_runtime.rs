extern crate alloc;

#[cfg(feature = "drm-hf-audio")]
use alloc::vec::Vec;
use astra918_firmware::lionel_drm::{
    ScanStage, Status,
    receiver::{Decoder, HfSampleRate, ModeEInfo},
};
use core::{
    alloc::{GlobalAlloc, Layout},
    cell::RefCell,
    marker::PhantomData,
    mem::MaybeUninit,
    ops::Range,
    ptr::{NonNull, null_mut},
    sync::atomic::{AtomicU32, AtomicUsize, Ordering},
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
#[cfg(feature = "drm-hf-audio")]
use embassy_sync::channel::Channel;
use linked_list_allocator::Heap;
use decdrm_embedded_core::fec::BitMetric;

struct Storage {
    fast: Heap,
    bulk: Heap,
    bulk_base: usize,
    receive: Heap,
    receive_range: Range<usize>,
}

// Small decoder allocations. DRM soft metrics borrow the same linker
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
    receive: Heap::empty(),
    receive_range: 0..0,
})));

// SAFETY: A cross-core critical section protects all exclusive heap regions.
unsafe impl GlobalAlloc for PsramHeap {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        critical_section::with(|cs| {
            let mut heap = self.0.borrow_ref_mut(cs);
            let mode = crate::drm_capture();
            let has_receive_heap = !heap.receive_range.is_empty()
                && embassy_rp::pac::SIO.cpuid().read() == 1;
            // Mode B has spare decoder workspace. Use it before the
            // shared SRAM heap so AAC state can stay closer to core 0.
            let prefer_receive = has_receive_heap && mode == Some(crate::DecoderKind::DrmHf);
            if prefer_receive && let Ok(ptr) = heap.receive.allocate_first_fit(layout) {
                return ptr.as_ptr();
            }
            // Keep HF acquisition arrays and the Mode E bit order and
            // decoder working buffers in SRAM when space is available.
            let fast_limit = if matches!(
                mode,
                Some(crate::DecoderKind::DrmHf | crate::DecoderKind::DrmInfoB | crate::DecoderKind::DrmVhf)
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
            if has_receive_heap && !prefer_receive
                && let Ok(ptr) = heap.receive.allocate_first_fit(layout)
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
                let address = ptr.as_ptr().addr();
                let owner = if heap.receive_range.contains(&address) {
                    &mut heap.receive
                } else if psram.contains(&address) {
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

/// Loans the unused part of the decoder workspace to core 1's heap for a
/// digital receive session. Its decoder and owned results are dropped first.
struct ReceiveSram<'a> {
    _workspace: PhantomData<&'a mut [MaybeUninit<u64>]>,
}

impl<'a> ReceiveSram<'a> {
    fn borrow(memory: &'a mut [MaybeUninit<u64>]) -> Option<Self> {
        if memory.len() < 4 {
            return None;
        }
        let base = memory.as_mut_ptr().cast::<u8>();
        let bytes = size_of_val(memory);
        critical_section::with(|cs| {
            let mut storage = HEAP.0.borrow_ref_mut(cs);
            assert!(storage.receive_range.is_empty());
            // SAFETY: The decoder owns this aligned SRAM until the lease drops.
            unsafe { storage.receive.init(base, bytes) };
            storage.receive_range = base.addr()..base.addr() + bytes;
        });
        Some(Self { _workspace: PhantomData })
    }
}

impl Drop for ReceiveSram<'_> {
    fn drop(&mut self) {
        critical_section::with(|cs| {
            let mut storage = HEAP.0.borrow_ref_mut(cs);
            assert_eq!(storage.receive.used(), 0);
            storage.receive = Heap::empty();
            storage.receive_range = 0..0;
        });
    }
}

pub fn init(base: usize, bytes: u32) {
    // SAFETY: Startup verified this window. The reserved range is exclusive
    // to the allocator and this method runs once, before starting core 1.
    critical_section::with(|cs| unsafe {
        let fast = (&raw mut FAST_HEAP).cast::<u8>();
        let mut heap = HEAP.0.borrow_ref_mut(cs);
        // All capture profiles use the SRAM ring. DRM decoding can spill
        // into a larger PSRAM ring during a processing burst.
        let heap_base = base + SPILL_BYTES;
        heap.fast.init(fast.add(IQ_BYTES), FAST_HEAP_BYTES - IQ_BYTES);
        heap.bulk_base = heap_base;
        heap.bulk.init(heap_base as *mut u8, bytes as usize - SPILL_BYTES);
        SPILL_BASE.store(base, Ordering::Release);
    });
    defmt::info!("DRM PSRAM heap at {:x}", base);
}

pub const MIN_PSRAM_BYTES: u32 = 8 * 1024 * 1024;
pub const HF_CAPTURE_RATE: u32 = 24_000;
pub const HF_BANDWIDTH: u32 = 10_000;
const HF_DECODE_RATE: HfSampleRate = HfSampleRate::Hz12000;
const IQ_SAMPLES: usize = 64;

#[derive(Clone, Copy)]
#[repr(C)]
pub struct Iq {
    pub generation: u32,
    order: u32,
    pub index: u64,
    pub samples: [(i16, i16); IQ_SAMPLES],
}

// 63-tap Kaiser half-band filter (beta 6.2), from the CMX918's 24 ksps
// stream to 12 ksps. On a centred 10 kHz channel the edge loss is below
// 0.01 dB and the first images at ±7 kHz are rejected by more than 80 dB.
// Only the 16 symmetric Q15 tap pairs and the centre are nonzero.
const HF_HALF_BAND: [i32; 16] = [
    -4, 12, -24, 44, -73, 113, -169, 244, -344, 477, -656, 908, -1287, 1937, -3385,
    10400,
];
const HF_TAPS: usize = 63;

struct HfInput {
    // Mirrored history leaves one contiguous convolution window across wrap.
    history: [(i16, i16); 2 * HF_TAPS],
    head: usize,
}

impl HfInput {
    fn new() -> Self {
        Self { history: [(0, 0); 2 * HF_TAPS], head: 0 }
    }

    fn decimate(&mut self, samples: &[(i16, i16); IQ_SAMPLES], output: &mut [f32]) {
        for (pair, converted) in samples.chunks_exact(2).zip(output.chunks_exact_mut(2)) {
            for &sample in pair {
                self.history[self.head] = sample;
                self.history[self.head + HF_TAPS] = sample;
                self.head += 1;
                if self.head == HF_TAPS {
                    self.head = 0;
                }
            }
            let window = &self.history[self.head..][..HF_TAPS];
            let (i, q) = window[HF_TAPS / 2];
            let mut sum_i = i32::from(i) * 16384;
            let mut sum_q = i32::from(q) * 16384;
            let symmetric = window.iter().step_by(2).zip(window.iter().rev().step_by(2));
            for (&tap, (left, right)) in HF_HALF_BAND.iter().zip(symmetric) {
                sum_i += (i32::from(left.0) + i32::from(right.0)) * tap;
                sum_q += (i32::from(left.1) + i32::from(right.1)) * tap;
            }
            const Q30: f32 = 1.0 / (1 << 30) as f32;
            converted[0] = sum_i as f32 * Q30;
            converted[1] = sum_q as f32 * Q30;
        }
    }
}

const IQ_BLOCKS: usize = 128;
const SPILL_BLOCKS: usize = 2048;
static IQ_ORDER: AtomicU32 = AtomicU32::new(0);
const IQ_BYTES: usize = IQ_BLOCKS * core::mem::size_of::<Iq>();
const SPILL_BYTES: usize = SPILL_BLOCKS * core::mem::size_of::<Iq>();
const _: () = assert!(IQ_BYTES < FAST_HEAP_BYTES);
const _: () = assert!(SPILL_BYTES < MIN_PSRAM_BYTES as usize);
const _: () = assert!(core::mem::align_of::<Iq>() <= core::mem::align_of::<u64>());
static SPILL_BASE: AtomicUsize = AtomicUsize::new(0);
static IQ: IqRing<IQ_BLOCKS> = IqRing::new();
static IQ_SPILL: IqRing<SPILL_BLOCKS> = IqRing::new();
static SCAN_CAPTURED: AtomicU32 = AtomicU32::new(0);
static MODE_E_READY: AtomicU32 = AtomicU32::new(0);
pub fn accepting_iq(generation: u32) -> bool {
    SCAN_CAPTURED.load(Ordering::Acquire) != generation
        && (generation & crate::DECODER_MASK != crate::DecoderKind::DrmVhf as u32
            || MODE_E_READY.load(Ordering::Acquire) == generation)
}

struct IqRing<const N: usize> {
    write: AtomicU32,
    read: AtomicU32,
}

impl<const N: usize> IqRing<N> {
    const fn new() -> Self {
        assert!(N.is_power_of_two());
        Self { write: AtomicU32::new(0), read: AtomicU32::new(0) }
    }

    fn pending(&self) -> u32 {
        let read = self.read.load(Ordering::Acquire);
        self.write.load(Ordering::Acquire).wrapping_sub(read).min(N as u32)
    }

    fn writable(&self, base: *mut Iq) -> Option<(u32, *mut Iq)> {
        let write = self.write.load(Ordering::Relaxed);
        if base.is_null() || write.wrapping_sub(self.read.load(Ordering::Acquire)) == N as u32 {
            return None;
        }
        // SAFETY: Startup reserved this ring. Only the capture task writes
        // and the consumer previously released this slot.
        Some((write, unsafe { base.add(write as usize & (N - 1)) }))
    }

    fn publish(&self, write: u32) {
        self.write.store(write.wrapping_add(1), Ordering::Release);
    }

    fn push(&self, base: *mut Iq, block: &Iq) -> bool {
        let Some((write, slot)) = self.writable(base) else { return false };
        unsafe { slot.write(*block) };
        self.publish(write);
        true
    }

    fn front_order(&self, base: *mut Iq) -> Option<u32> {
        let read = self.read.load(Ordering::Relaxed);
        if read == self.write.load(Ordering::Acquire) {
            return None;
        }
        // Only the consumer releases this slot. The write index publishes
        // the complete record before the consumer can see its order.
        Some(unsafe { (&raw const (*base.add(read as usize & (N - 1))).order).read() })
    }

    fn consume<T>(&self, base: *mut Iq, process: impl FnOnce(&Iq) -> T) -> Option<T> {
        let read = self.read.load(Ordering::Relaxed);
        if read == self.write.load(Ordering::Acquire) {
            return None;
        }
        // SAFETY: Only the decoder core reads. The producer published a
        // complete block and cannot overwrite it until the release below.
        let result = process(unsafe { &*base.add(read as usize & (N - 1)) });
        self.read.store(read.wrapping_add(1), Ordering::Release);
        Some(result)
    }

    fn take(&self, base: *mut Iq) -> Option<Iq> {
        self.consume(base, |block| *block)
    }
}

pub fn enqueue_iq(generation: u32, index: u64, samples: [(i16, i16); IQ_SAMPLES]) -> bool {
    let block = Iq { generation, index, samples, order: IQ_ORDER.load(Ordering::Relaxed) };
    // Prefer the internal buffer as soon as a slot opens, even if
    // some older blocks are still waiting in external memory.
    let accepted = IQ.push((&raw mut FAST_HEAP).cast(), &block) || matches!(
        crate::DecoderKind::from_code(block.generation & crate::DECODER_MASK),
        Some(crate::DecoderKind::DrmHf | crate::DecoderKind::DrmInfoB | crate::DecoderKind::DrmInfoE | crate::DecoderKind::DrmVhf),
    ) && IQ_SPILL.push(SPILL_BASE.load(Ordering::Acquire) as *mut Iq, &block);
    if accepted {
        IQ_ORDER.store(block.order.wrapping_add(1), Ordering::Relaxed);
    }
    accepted
}

/// Decode DMA words straight into an unpublished slot. If both queues are
/// full, still advance the DMA cursor so a single loss does not stall it.
pub fn capture_mode_e(
    capture: &mut crate::capture::Capture,
    generation: u32,
) -> Result<Option<bool>, astra918_firmware::Error> {
    let fast = IQ.writable((&raw mut FAST_HEAP).cast());
    let slot = fast.or_else(|| IQ_SPILL.writable(SPILL_BASE.load(Ordering::Acquire) as *mut Iq));
    let Some((write, block)) = slot else {
        return capture.read_filtered_pairs(IQ_SAMPLES, |_, _| {}).map(|index| index.map(|_| false));
    };
    let index = capture.read_filtered_pairs(IQ_SAMPLES, |offset, sample| {
        // The capture task exclusively owns the unpublished slot. Write raw
        // samples without borrowing the record before it is initialized.
        unsafe { (&raw mut (*block).samples).cast::<(i16, i16)>().add(offset).write(sample) };
    })?;
    let Some(index) = index else { return Ok(None) };
    let order = IQ_ORDER.load(Ordering::Relaxed);
    unsafe {
        (&raw mut (*block).generation).write(generation);
        (&raw mut (*block).index).write(index);
        (&raw mut (*block).order).write(order);
    }
    if fast.is_some() {
        IQ.publish(write);
    } else {
        IQ_SPILL.publish(write);
    }
    IQ_ORDER.store(order.wrapping_add(1), Ordering::Relaxed);
    Ok(Some(true))
}

fn read_iq<T>(process: impl FnOnce(&Iq) -> T) -> Option<T> {
    let fast = (&raw mut FAST_HEAP).cast();
    let spill = SPILL_BASE.load(Ordering::Acquire) as *mut Iq;
    let mut first = IQ.front_order(fast);
    let mut second = IQ_SPILL.front_order(spill);
    // The other queue may have published an earlier block between the
    // two checks. An acquire of the later block makes it visible.
    if first.is_none() && second.is_some() {
        first = IQ.front_order(fast);
    } else if first.is_some() && second.is_none() {
        second = IQ_SPILL.front_order(spill);
    }
    match (first, second) {
        (None, None) => None,
        (None, Some(_)) => IQ_SPILL.take(spill).as_ref().map(process),
        // At most the capacity of the two rings can separate the heads.
        (Some(a), Some(b)) if (a.wrapping_sub(b) as i32) > 0 => {
            // Stage only the 256-byte payload of a spill slot before DSP
            // to avoid holding it or repeatedly fetching it across QSPI.
            IQ_SPILL.take(spill).as_ref().map(process)
        }
        (Some(_), _) => IQ.consume(fast, process),
    }
}

fn dequeue_iq() -> Option<Iq> {
    read_iq(|block| *block)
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

/// Decode HF station information as samples arrive and show it when verified.
#[inline(never)]
pub fn scan_hf_live(command: u32, current: &AtomicU32) {
    use embassy_time::{Duration, Instant};
    const MAX_SAMPLES: u64 = 4 * HF_CAPTURE_RATE as u64;

    let started = Instant::now();
    let mut decoder = Decoder::for_metadata_at_rate(HF_DECODE_RATE);
    let mut frontend = HfInput::new();
    let mut input = [0.0f32; 4 * IQ_SAMPLES];
    let mut filled = 0;
    let mut status = Status::default();
    let mut first_info = None;
    let mut start = None;
    let mut next = None;
    let mut received = 0;
    let mut gaps = 0;
    SCAN.signal((command, ScanStage::Decoding, Status::default()));
    while received < MAX_SAMPLES
        && started.elapsed() < Duration::from_secs(12)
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
            decoder = Decoder::for_metadata_at_rate(HF_DECODE_RATE);
            frontend = HfInput::new();
            filled = 0;
            start = Some(iq.index);
        }
        let first = *start.get_or_insert(iq.index);
        let end = iq.index + iq.samples.len() as u64;
        received = end - first;
        next = Some(end);
        frontend.decimate(&iq.samples, &mut input[filled..filled + IQ_SAMPLES]);
        filled += IQ_SAMPLES;
        if filled != input.len() {
            continue;
        }
        filled = 0;
        let previous = decoder.metadata_progress();
        decoder.push(&input, |_, _, _, _| {});
        let progress = decoder.metadata_progress();
        if progress != previous && progress.1 != 0 {
            status = decoder.status(false);
            if !status.services.is_empty() {
                first_info.get_or_insert_with(|| started.elapsed().as_micros());
                SCAN.signal((command, ScanStage::Decoding, status.clone()));
            }
            if decoder.metadata_complete(&status) {
                break;
            }
        }
    }
    if command != current.load(Ordering::Acquire) {
        return;
    }
    SCAN_CAPTURED.store(command, Ordering::Release);
    if first_info.is_none() {
        status = decoder.status(false);
    }
    let outcome = if decoder.metadata_complete(&status) {
        ScanStage::Complete
    } else if first_info.is_some() {
        ScanStage::Partial
    } else if received >= MAX_SAMPLES {
        ScanStage::Complete
    } else {
        ScanStage::CaptureInterrupted
    };
    drop(decoder);
    defmt::info!(
        "DRM HF Info samples={=u64} wall_us={=u64} first_info_us={=u64} gaps={} FAC={} SDC={} services={} carriers={}",
        received, started.elapsed().as_micros(), first_info.unwrap_or(0), gaps,
        status.digital.fac, status.digital.sdc, status.services.len(), status.carriers.unwrap_or(0),
    );
    for service in &status.services {
        defmt::info!("DRM scan service: {}", defmt::Debug2Format(service));
    }
    SCAN.signal((command, outcome, status));
    while command == current.load(Ordering::Acquire) {
        cortex_m::asm::wfe();
    }
}

/// Process the VHF scan as I/Q arrives and show the first valid description.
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
                    SCAN.signal((command, ScanStage::Decoding, status.clone()));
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
    let outcome = if scanner.complete(&status) {
        ScanStage::Complete
    } else if first_info.is_some() {
        ScanStage::Partial
    } else if received >= SNAPSHOT {
        ScanStage::Complete
    } else {
        ScanStage::CaptureInterrupted
    };
    defmt::info!(
        "DRM Mode E Info samples={=u64} wall_us={=u64} first_info_us={=u64} gaps={} FAC={} SDC={} services={} carriers={}",
        received, started.elapsed().as_micros(), first_info.unwrap_or(0), gaps,
        status.digital.fac, status.digital.sdc, status.services.len(), status.carriers.unwrap_or(0),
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
    config_len: usize,
    payload: Vec<u8>,
}
#[cfg(feature = "drm-hf-audio")]
pub static UNITS: Channel<CriticalSectionRawMutex, AccessUnit, 32> = Channel::new();
#[cfg(feature = "drm-hf-audio")]
static AUDIO_QUEUE_DROPS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "drm-hf-audio")]
pub static LCD_TRANSFER: embassy_sync::mutex::Mutex<CriticalSectionRawMutex, ()> =
    embassy_sync::mutex::Mutex::new(());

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
        let capacity = config.len() + usize::from(crc.is_some()) + data.len();
        let layout = Layout::array::<u8>(capacity).unwrap();
        // Core 0 can still own the unit after the radio decoder releases its
        // SRAM workspace. Allocate only the cross-core payload in permanent PSRAM.
        let allocation = critical_section::with(|cs| {
            HEAP.0.borrow_ref_mut(cs).bulk.allocate_first_fit(layout)
        });
        if let Ok(ptr) = allocation {
            // SAFETY: The global allocator owns this allocation and deallocates
            // PSRAM buffers in the permanent heap. No bytes are initialized yet.
            let mut payload = unsafe { Vec::from_raw_parts(ptr.as_ptr(), 0, capacity) };
            payload.extend_from_slice(config);
            payload.extend(crc);
            payload.extend_from_slice(data);
            let unit = AccessUnit {
                generation: command,
                epoch: AUDIO_EPOCH.load(Ordering::Acquire),
                service,
                config_len: config.len(),
                payload,
            };
            if UNITS.try_send(unit).is_ok() {
                return;
            }
        }
        AUDIO_QUEUE_DROPS.fetch_add(1, Ordering::Relaxed);
    }
    #[cfg(not(feature = "drm-hf-audio"))]
    let _ = (command, current, service, config, data, crc);
}

fn metrics_slice(workspace: &mut [MaybeUninit<u64>], count: usize) -> Option<&mut [BitMetric]> {
    const _: () = assert!(size_of::<BitMetric>() == size_of::<u64>());
    const _: () = assert!(align_of::<BitMetric>() <= align_of::<u64>());
    let words = workspace.get_mut(..count)?;
    words.fill(MaybeUninit::new(0));
    // SAFETY: This exclusive and aligned slice has one initialized word
    // per metric. Zero is valid for both float fields.
    Some(unsafe { core::slice::from_raw_parts_mut(words.as_mut_ptr().cast(), count) })
}

pub fn receive(command: u32, current: &AtomicU32, workspace: &mut [MaybeUninit<u64>]) {
    use embassy_time::Instant;

    // Reserve two metrics per 10 kHz Mode B cell. Larger multiplexes use
    // the decoder's reusable heap buffer, leaving the remaining SRAM shared.
    const HF_METRICS: usize = 2 * 2337;
    let (metric_words, spare) = workspace.split_at_mut(workspace.len().min(HF_METRICS));
    let mut metrics = metrics_slice(metric_words, HF_METRICS);
    let _receive_sram = ReceiveSram::borrow(spare);
    let mut decoder = Decoder::for_firmware_at_rate(HF_DECODE_RATE);
    let mut frontend = HfInput::new();
    let mut input = [0.0f32; 4 * IQ_SAMPLES];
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
                drop(decoder);
                decoder = Decoder::for_firmware_at_rate(HF_DECODE_RATE);
                frontend = HfInput::new();
                filled = 0;
                service = u32::MAX;
                previous = Status::default();
                AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
                AUDIO_GENERATION.store(0, Ordering::Release);
                last_report = iq.index;
                REPORT.signal((command, Status::default()));
            }
            next = Some(iq.index + IQ_SAMPLES as u64);
            frontend.decimate(&iq.samples, &mut input[filled..filled + IQ_SAMPLES]);
            filled += IQ_SAMPLES;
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
            decoder.push_with_metrics(&input, metrics.as_deref_mut(), |id, params, data, crc| {
                queue_audio(command, current, id, &params.type9_bytes, data, crc);
            });
            peak_decode_us = peak_decode_us.max(started.elapsed().as_micros());
            if stage != decoder.services.stage()
                || iq.index.saturating_sub(last_report) >= u64::from(HF_CAPTURE_RATE)
            {
                last_report = iq.index;
                let status = decoder.status(AUDIO_GENERATION.load(Ordering::Acquire) == command);
                let queued = IQ.pending() + IQ_SPILL.pending();
                defmt::info!(
                    "DRM HF capture_rate={} decode_rate={} at={=u64} FAC={} SDC={} MSC={} peak_us={=u64} queued={} gaps={} audio_services={}",
                    HF_CAPTURE_RATE, HF_DECODE_RATE.hz(), iq.index, status.digital.fac, status.digital.sdc, status.digital.msc,
                    peak_decode_us, queued, gaps, status.audio_services().count(),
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
mod playback {
    use super::*;
    use alloc::collections::VecDeque;
    use astra918_firmware::lionel_drm::Channel as AudioChannel;
    use astra918_firmware::lionel_drm_audio::Audio;
    use embassy_sync::blocking_mutex::Mutex;
    use embassy_time::{Duration, Instant, Ticker, Timer};

    // DRM audio arrives in superframe bursts. Reserve room for the next
    // decoded frame as well so the realtime task never waits for a resize.
    const PREBUFFER: usize = 9600;
    const TARGET: usize = 13_200;
    const CAPACITY: usize = 16_384;
    const SAMPLES_PER_MS: usize = 12;

    #[derive(Clone, Copy, PartialEq, Eq)]
    struct Selection {
        generation: u32,
        epoch: u32,
        service: u32,
        channel: AudioChannel,
    }

    fn selection() -> Option<Selection> {
        let generation = crate::DECODER_COMMAND.load(Ordering::Acquire);
        let capture = crate::drm_capture()?;
        if !matches!(capture, crate::DecoderKind::DrmHf | crate::DecoderKind::DrmVhf)
            || generation & crate::DECODER_MASK != capture as u32
        {
            return None;
        }
        Some(Selection {
            generation,
            epoch: AUDIO_EPOCH.load(Ordering::Acquire),
            service: SELECT.load(Ordering::Relaxed),
            channel: match CHANNEL.load(Ordering::Relaxed) {
                1 => AudioChannel::Left,
                2 => AudioChannel::Right,
                _ => AudioChannel::Mix,
            },
        })
    }

    struct Pcm {
        selection: Option<Selection>,
        samples: VecDeque<i16>,
    }

    static PCM: Mutex<CriticalSectionRawMutex, RefCell<Pcm>> = Mutex::new(RefCell::new(Pcm {
        selection: None,
        samples: VecDeque::new(),
    }));
    static PCM_SENT: AtomicU32 = AtomicU32::new(0);
    static PCM_UNDERRUNS: AtomicU32 = AtomicU32::new(0);

    /// Keep speaker delivery on core 0's realtime executor during long
    /// codec calls. USB is disconnected while this path is active.
    #[embassy_executor::task]
    pub async fn pcm_task() {
        let mut primed_for = None;
        loop {
            if selection().is_none() {
                primed_for = None;
                Timer::after_millis(2).await;
                continue;
            }
            let mut ticker = Ticker::every(Duration::from_millis(1));
            while let Some(selected) = selection() {
                let mut samples = [0; SAMPLES_PER_MS];
                let available = PCM.lock(|pcm| {
                    let mut pcm = pcm.borrow_mut();
                    let minimum = if primed_for == Some(selected) {
                        samples.len()
                    } else {
                        PREBUFFER
                    };
                    if pcm.selection != Some(selected) || pcm.samples.len() < minimum {
                        return false;
                    }
                    for sample in &mut samples {
                        *sample = pcm.samples.pop_front().unwrap();
                    }
                    true
                });
                if available {
                    crate::SPEAKER.lock(|q| q.borrow_mut().push(&samples));
                    PCM_SENT.fetch_add(samples.len() as u32, Ordering::Relaxed);
                    AUDIO_GENERATION.store(selected.generation, Ordering::Release);
                    primed_for = Some(selected);
                } else {
                    if primed_for == Some(selected) {
                        PCM_UNDERRUNS.fetch_add(1, Ordering::Relaxed);
                    }
                    AUDIO_GENERATION.store(0, Ordering::Release);
                    primed_for = None;
                }
                ticker.next().await;
            }
        }
    }

    #[embassy_executor::task]
    pub async fn audio_task() {
        let mut codec = None;
        let mut config_key: Option<(u8, Vec<u8>)> = None;
        let mut active = None;
        let mut frame = Vec::new();
        let mut report_at = Instant::now() + Duration::from_secs(1);
        let mut decoded = 0u32;
        let mut errors = 0u32;
        let mut decode_us = 0u64;
        let mut peak_us = 0u64;
        loop {
            let selected = selection();
            if active != selected {
                if active.zip(selected).is_none_or(|(old, new): (Selection, Selection)| {
                    old.generation != new.generation || old.epoch != new.epoch || old.service != new.service
                }) {
                    codec = None;
                    config_key = None;
                }
                let replacement = match (active, selected) {
                    (None, Some(_)) => Some(VecDeque::with_capacity(CAPACITY)),
                    (Some(_), None) => Some(VecDeque::new()),
                    _ => None,
                };
                active = selected;
                let old = PCM.lock(|pcm| {
                    let mut pcm = pcm.borrow_mut();
                    pcm.selection = active;
                    match replacement {
                        Some(samples) => Some(core::mem::replace(&mut pcm.samples, samples)),
                        None => {
                            pcm.samples.clear();
                            None
                        }
                    }
                });
                drop(old);
                if active.is_none() {
                    frame = Vec::new();
                }
                AUDIO_GENERATION.store(0, Ordering::Release);
                if active.is_some() {
                    crate::SPEAKER.lock(|q| q.borrow_mut().clear());
                }
                report_at = Instant::now() + Duration::from_secs(1);
                (decoded, errors, decode_us, peak_us) = (0, 0, 0, 0);
                PCM_SENT.store(0, Ordering::Relaxed);
                PCM_UNDERRUNS.store(0, Ordering::Relaxed);
            }
            let Some(selected) = selected else {
                while UNITS.try_receive().is_ok() {}
                Timer::after_millis(2).await;
                continue;
            };
            let pending = PCM.lock(|pcm| pcm.borrow().samples.len());
            let now = Instant::now();
            if now >= report_at {
                defmt::info!(
                    "DRM audio core={} decoded={} errors={} pcm={} underruns={} pcm_pending={} unit_drops={} decode_us={=u64} peak_us={=u64}",
                    embassy_rp::pac::SIO.cpuid().read(), decoded, errors, PCM_SENT.swap(0, Ordering::Relaxed),
                    PCM_UNDERRUNS.swap(0, Ordering::Relaxed), pending, AUDIO_QUEUE_DROPS.load(Ordering::Relaxed),
                    decode_us, peak_us
                );
                (decoded, errors, decode_us, peak_us) = (0, 0, 0, 0);
                report_at = now + Duration::from_secs(1);
            }
            // The LCD and codec run on the same executor. Finish an active
            // transfer before a synchronous FDK call can delay its commands.
            if pending < TARGET && LCD_TRANSFER.try_lock().is_ok()
                && let Ok(mut unit) = UNITS.try_receive()
            {
                if unit.generation == selected.generation && unit.epoch == selected.epoch
                    && (selected.service == u32::MAX || selected.service == u32::from(unit.service))
                {
                    let (config, bytes) = unit.payload.split_at_mut(unit.config_len);
                    if !config_key.as_ref().is_some_and(|(id, key)| *id == unit.service && key == config) {
                        codec = Audio::new(config);
                        config_key = Some((unit.service, config.to_vec()));
                        defmt::info!("DRM audio service={} codec_ready={}", unit.service, codec.is_some());
                    }
                    if let Some(codec) = codec.as_mut() {
                        frame.clear();
                        let started = Instant::now();
                        let ok = codec.decode(bytes, selected.channel, |pcm| frame.push(pcm));
                        let spent = started.elapsed().as_micros();
                        decode_us += spent;
                        peak_us = peak_us.max(spent);
                        decoded += u32::from(ok);
                        errors += u32::from(!ok);
                        if ok && selection() == Some(selected) {
                            PCM.lock(|pcm| pcm.borrow_mut().samples.extend(frame.iter().copied()));
                        }
                    } else {
                        errors += 1;
                    }
                }
                embassy_futures::yield_now().await;
            } else {
                Timer::after_millis(2).await;
            }
        }
    }
}

#[cfg(feature = "drm-hf-audio")]
pub use playback::{audio_task, pcm_task};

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
        lionel_drm_mode_e::{CARRIER_COUNT, FrameDecoder, Frontend, MscMetrics},
    };
    use embassy_time::Instant;

    const SYMBOL_SAMPLES: u64 = 300;
    const RATE: u32 = astra918_firmware::USB_DECIMATED_RATE;
    const REPORT_BLOCKS: usize = RATE as usize / IQ_SAMPLES;
    const METRIC_COUNT: usize = size_of::<MscMetrics>().div_ceil(size_of::<u64>());
    let (metric_words, spare) = workspace.split_at_mut(workspace.len().min(METRIC_COUNT));
    let mut metrics = (metric_words.len() >= METRIC_COUNT).then(|| {
        // SAFETY: this exclusive aligned workspace is large enough. Zero
        // initializes every f32 member of the equalizer cells and i16 cost.
        unsafe {
            let ptr = metric_words.as_mut_ptr().cast::<MscMetrics>();
            ptr.write_bytes(0, 1);
            &mut *ptr
        }
    });
    let _receive_sram = ReceiveSram::borrow(spare);

    let initial_drops = dropped.load(Ordering::Relaxed);
    let mut frontend = Frontend::default();
    let mut decoder = FrameDecoder::default();
    let mut services = Services::default();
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
    // Do not start feeding the short SRAM queue while this core allocates
    // the demodulator and clears its metrics.
    MODE_E_READY.store(command, Ordering::Release);
    cortex_m::asm::sev();
    while command == current.load(Ordering::Acquire) {
        if read_iq(|iq| {
            if iq.generation != command {
                return;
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
            for &(i, q) in &iq.samples {
                if frontend.push_filtered(i, q) {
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
                let lock = if last_fac.is_some_and(|last| iq.index.saturating_sub(last) < u64::from(RATE / 4)) {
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
                    carriers: (lock == Lock::Locked).then_some(CARRIER_COUNT),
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
                    "DRM Mode E: fac={} sdc={} msc={} aac={} peak_us={} iq_lost={} power={} cp={} queued={}",
                    fac, sdc, msc, services.access_units, peak_us, drops, power, cp, IQ.pending() + IQ_SPILL.pending()
                );
                report_blocks = 0;
                power_sum = 0;
                peak_us = 0;
            }
        }).is_none() {
            cortex_m::asm::wfe();
        }
    }
}
