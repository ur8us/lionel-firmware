extern crate alloc;

use alloc::vec::Vec;
use astra918_firmware::lionel_drm::{
    Status,
    receiver::{Decoder, HfSampleRate, hf_refinement_allowed},
};
use core::{
    alloc::{GlobalAlloc, Layout},
    cell::RefCell,
    marker::PhantomData,
    mem::MaybeUninit,
    ops::Range,
    ptr::{NonNull, null_mut},
    sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, AtomicUsize, Ordering},
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
#[cfg(feature = "drm-hf-audio")]
use alloc::collections::VecDeque;
use linked_list_allocator::Heap;
use decdrm_embedded_core::{Cplx, fec::BitMetric};
use astra918_firmware::lionel_drm_mode_e::{
    CARRIER_COUNT, FFT_BINS, FrameDecoder, ModeEFac, SDC_CELLS, Frontend as ModeEFrontend,
    MAX_INTEGER_OFFSET, Timing as ModeETiming,
    pack_symbol_bin, unpack_symbol_bin,
};

struct Storage {
    fast: Heap,
    sram_end: usize,
    bulk: Heap,
    bulk_base: usize,
    receive: Heap,
    receive_range: Range<usize>,
}

// During DRM the hottest cross-core allocations have access to this SRAM
// budget, including the capture ring and the always-running SD task.
const FAST_HEAP_BYTES: usize = if cfg!(feature = "freedv") { 80 * 1024 } else { 90 * 1024 };

/// Called only after taking the global workspace lease. The upper SRAM heap
/// remains live while any core still owns an allocation, even across a switch.
pub(super) fn workspace_end(kind: Option<crate::DecoderKind>) -> usize {
    let drm = kind.is_some_and(|k| k.uses_drm_iq());
    let ft8 = kind == Some(crate::DecoderKind::Ft8);
    let end = (&raw const crate::__decoder_workspace_end).addr();
    critical_section::with(|cs| {
        let mut storage = HEAP.0.borrow_ref_mut(cs);
        if storage.sram_end == 0 { return end; }
        let extra = if drm && crate::drm_capture() == Some(crate::DecoderKind::DrmVhf) {
            // Divide Mode E SRAM between the codec and the reusable MSC payload.
            22 * 1024
        } else {
            0
        };
        let fast_start = if ft8 {
            let bytes = astra918_firmware::lionel_ft8::Decoder::auxiliary_hot_words() * 8 + 32;
            storage.sram_end - bytes
        } else {
            end - (FAST_HEAP_BYTES - IQ_BYTES + extra)
        };
        // A queued audio unit can outlive a session. Keep its original heap
        // boundaries until the last allocation in that heap has been freed.
        if storage.fast.used() == 0 && (!(drm || ft8) || storage.fast.bottom().addr() != fast_start) {
            storage.fast = Heap::empty();
        }
        if (drm || ft8) && storage.fast.size() == 0 {
            let bytes = storage.sram_end - fast_start;
            // SAFETY: the exclusive workspace ends before this disjoint range.
            unsafe { storage.fast.init(fast_start as *mut u8, bytes); }
        }
        if storage.fast.size() == 0 { storage.sram_end } else { storage.fast.bottom().addr() }
    })
}

/// The workspace guard excludes this region on both cores until the Vec is dropped.
pub fn allocate_ft8_hot(words: usize) -> Option<Vec<MaybeUninit<u64>>> {
    let layout = Layout::array::<u64>(words).ok()?;
    let ptr = critical_section::with(|cs| {
        HEAP.0.borrow_ref_mut(cs).fast.allocate_first_fit(layout).ok()
    })?;
    // The global allocator returns SRAM allocations to this same heap.
    Some(unsafe { Vec::from_raw_parts(ptr.as_ptr().cast(), words, words) })
}

pub fn allocate_timed_workspace(words: usize) -> Option<Vec<MaybeUninit<u64>>> {
    // This is larger than the fast allocator's cutoff. With DRM idle,
    // the request goes to the PSRAM heap and is released when the view exits.
    let mut memory = Vec::new();
    memory.try_reserve_exact(words).ok()?;
    memory.resize_with(words, MaybeUninit::uninit);
    Some(memory)
}

struct PsramHeap(critical_section::Mutex<RefCell<Storage>>);
#[global_allocator]
static HEAP: PsramHeap = PsramHeap(critical_section::Mutex::new(RefCell::new(Storage {
    fast: Heap::empty(),
    sram_end: 0,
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
            // Keep core 1 allocations in its session workspace first, leaving
            // the independently owned fast heap available to the speaker codec.
            // Send large delay lines and frame banks to PSRAM. Leave room
            // in SRAM for the FFT, pilot buffers and the 9 KiB HF interleaver.
            let hf_bulk = has_receive_heap && match mode {
                Some(crate::DecoderKind::DrmA) => layout.size() > 6144,
                Some(crate::DecoderKind::DrmHf) => layout.size() > 10 * 1024,
                // Keep the six delay banks and long fallback histories
                // out of the scratch space for masks and decoded bits.
                Some(crate::DecoderKind::DrmVhf) => {
                    // SDC runs once per superframe. Keep the more frequently
                    // used MSC payload and trellis data in receive SRAM.
                    layout.size() > 20 * 1024
                        || layout.size() == SDC_CELLS * size_of::<decdrm_embedded_core::fec::qam::EqCell>()
                        || layout.size() == SDC_CELLS * 2 * size_of::<BitMetric>()
                }
                _ => false,
            };
            // The 24 ksps pilot search needs a 3072-point transform every
            // 26.7 ms. Prefer the session's receive SRAM for one-transform
            // buffers and the shared twiddle slice (including Rc counters).
            // Leave larger delay lines and the bank of 13 spectra in PSRAM.
            const FFT_BYTES: usize = 3072 * size_of::<(f32, f32)>();
            let search_buffer = mode == Some(crate::DecoderKind::DrmA)
                && (FFT_BYTES..=FFT_BYTES + 2 * size_of::<usize>()).contains(&layout.size());
            if has_receive_heap && (!hf_bulk || search_buffer)
                && let Ok(ptr) = heap.receive.allocate_first_fit(layout)
            {
                return ptr.as_ptr();
            }
            // Keep HF acquisition arrays and the Mode E bit order and
            // decoder working buffers in SRAM when space is available.
            let drm = mode.is_some_and(crate::DecoderKind::uses_drm_iq);
            let fast_limit = if drm {
                3072 * size_of::<(f32, f32)>() + 16
            } else {
                8192
            };
            // The Mode E codec and RF decoder start allocating at different
            // times depending on signal quality. Don't let a large core 1
            // traceback or output buffer evict the codec's working set.
            let codec_reserve = has_receive_heap && mode == Some(crate::DecoderKind::DrmVhf)
                && layout.size() > 4096;
            if drm && !hf_bulk && !codec_reserve
                && heap.fast.size() != 0 && layout.size() <= fast_limit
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
        let mut heap = HEAP.0.borrow_ref_mut(cs);
        heap.sram_end = (&raw const crate::__decoder_workspace_end).addr();
        heap.bulk_base = base;
        heap.bulk.init(base as *mut u8, bytes as usize);
    });
    defmt::info!("DRM PSRAM heap at {:x}", base);
}

pub const MIN_PSRAM_BYTES: u32 = 8 * 1024 * 1024;
pub const HF_CAPTURE_RATE: u32 = 24_000;
pub const HF_BANDWIDTH: u32 = 10_000;
pub const HF_WIDE_CAPTURE_RATE: u32 = 48_000;
pub const HF_WIDE_BANDWIDTH: u32 = 20_000;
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
#[unsafe(link_section = ".data.drm_hf_taps")]
static HF_HALF_BAND: [i16; 16] = [
    -4, 12, -24, 44, -73, 113, -169, 244, -344, 477, -656, 908, -1287, 1937, -3385,
    10400,
];

pub(super) struct HfInput {
    // Every other tap is zero except the centre, 15 pairs behind the input.
    even: [(i16, i16); 16],
    odd: [u32; 32],
    head: usize,
}

impl HfInput {
    pub(super) fn new() -> Self {
        Self { even: [(0, 0); 16], odd: [0; 32], head: 0 }
    }

    fn decimate(&mut self, samples: &[(i16, i16); IQ_SAMPLES], output: &mut [f32]) {
        for (pair, converted) in samples.chunks_exact(2).zip(output.chunks_exact_mut(2)) {
            let (sum_i, sum_q) = self.filter_pair(pair);
            const Q30: f32 = 1.0 / (1 << 30) as f32;
            converted[0] = sum_i as f32 * Q30;
            converted[1] = sum_q as f32 * Q30;
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".data.drm_hf_pair")]
    fn filter_pair(&mut self, pair: &[(i16, i16)]) -> (i32, i32) {
        let head = self.head;
        self.even[head & 15] = pair[0];
        self.odd[head] = u32::from(pair[1].0 as u16) | ((pair[1].1 as u32) << 16);
        self.head = (head + 1) & 31;
        let (i, q) = self.even[self.head & 15];
        let (mut sum_i, mut sum_q) = (i32::from(i) * 16384, i32::from(q) * 16384);
        // Read symmetric complex samples as packed I/Q. Two signed
        // halfword MACs per word avoid overflowing a 16-bit pair sum.
        // SAFETY: index registers wrap within odd[0..32], and each
        // iteration reads one of the 16 taps. Only registers are modified.
        unsafe {
            core::arch::asm!(
                ".cpu cortex-m33",
                "2:",
                "ldrh {tap}, [{coeff}], #2",
                "ldr {a}, [{samples}, {left}, lsl #2]",
                "ldr {b}, [{samples}, {right}, lsl #2]",
                "smlabb {i}, {a}, {tap}, {i}",
                "smlatb {q}, {a}, {tap}, {q}",
                "smlabb {i}, {b}, {tap}, {i}",
                "smlatb {q}, {b}, {tap}, {q}",
                "add {left}, #1",
                "sub {right}, #1",
                "and {left}, #31",
                "and {right}, #31",
                "subs {count}, #1",
                "bne 2b",
                coeff = inout(reg) HF_HALF_BAND.as_ptr() => _,
                samples = in(reg) self.odd.as_ptr(),
                left = inout(reg) self.head => _,
                right = inout(reg) head => _,
                count = inout(reg) HF_HALF_BAND.len() => _,
                i = inout(reg) sum_i,
                q = inout(reg) sum_q,
                tap = out(reg) _, a = out(reg) _, b = out(reg) _,
                options(nostack, readonly),
            );
        }
        (sum_i, sum_q)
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
static CAPTURE_READY: AtomicU32 = AtomicU32::new(0);
static FAST_RING: AtomicPtr<u8> = AtomicPtr::new(null_mut());
static SPILL_BASE: AtomicUsize = AtomicUsize::new(0);
static IQ: CaptureRing<IQ_BLOCKS> = CaptureRing::new();
static IQ_SPILL: CaptureRing<SPILL_BLOCKS> = CaptureRing::new();
static MODE_E_READY: AtomicU32 = AtomicU32::new(0);

#[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
pub(crate) fn allocate_sd_task(layout: Layout) -> Option<NonNull<u8>> {
    // Called once at boot, before core 1 or any workspace borrower starts.
    // The card task includes its DMA buffer and can run in every radio mode.
    critical_section::with(|cs| {
        let mut heap = HEAP.0.borrow_ref_mut(cs);
        let end = (&raw const crate::__decoder_workspace_end).addr();
        if heap.sram_end != end { return None; }
        let addr = end.checked_sub(layout.size())? & !(layout.align().max(8) - 1);
        if addr < end - (FAST_HEAP_BYTES - IQ_BYTES) + 32 { return None; }
        heap.sram_end = addr;
        NonNull::new(addr as *mut u8)
    })
}

#[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
pub(crate) fn psram_buffer(capacity: usize) -> Option<Vec<u8>> {
    psram_vec(capacity)
}

pub(crate) fn psram_vec<T>(capacity: usize) -> Option<Vec<T>> {
    if capacity == 0 {
        return Some(Vec::new());
    }
    let layout = Layout::array::<T>(capacity).ok()?;
    let memory = critical_section::with(|cs| {
        HEAP.0.borrow_ref_mut(cs).bulk.allocate_first_fit(layout).ok()
    })?;
    // SAFETY: Allocation came from the global allocator's persistent PSRAM
    // region with the layout Vec uses. The session SRAM lease can now end
    // independently of the file writer on core 0.
    Some(unsafe { Vec::from_raw_parts(memory.as_ptr().cast(), 0, capacity) })
}

#[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
fn archive_capture_ready() -> bool {
    match crate::drm_capture() {
        Some(kind) if kind.is_drm_hf() => IQ.pending() <= 32 && IQ_SPILL.pending() == 0,
        Some(crate::DecoderKind::DrmVhf) => MODE_E_SYMBOLS.pending() + MODE_E_SPILL.pending() <= 24,
        _ => true,
    }
}

#[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
pub fn archive_io_allowed() -> bool {
    let queues_ready = archive_capture_ready();
    #[cfg(feature = "drm-hf-audio")]
    let queues_ready = queues_ready && background_redraw_ready() && UNITS.lock(|q| q.borrow().len()) <= 8;
    queues_ready
}

#[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
fn log_reception(
    command: u32,
    log: &mut astra918_firmware::lionel_drm_archive::reception::ReceptionLog,
    services: &astra918_firmware::lionel_drm::receiver::Services,
    status: &Status,
) {
    let monitored = crate::lionel_drm_monitor::frequency();
    if monitored == 0 && crate::DRM_SCANNING.load(Ordering::Acquire) { return; }
    if !crate::lionel_sd::ready() {
        *log = Default::default();
        return;
    }
    let frequency = if monitored != 0 { Some(monitored) } else {
        crate::UI_SETTINGS.lock(|settings| settings.borrow().map(|s| s.0.frequency))
    };
    if let Some(frequency) = frequency
        && command == crate::DECODER_COMMAND.load(Ordering::Acquire)
    {
        log.observe(status, services.broadcast_stamp(), embassy_time::Instant::now().as_secs(),
            frequency, crate::lionel_sd::log);
    }
}

/// Both DRM modes share these rings. Core 0 may write only while the
/// generation is published and it holds the capture lease. The last writer
/// finishes before either backing allocation is returned.
#[inline(never)]
pub fn with_capture(
    command: u32,
    memory: &mut [MaybeUninit<u64>],
    run: impl FnOnce(&mut [MaybeUninit<u64>]),
) -> bool {
    // Keep sequential capture rings in PSRAM, leaving the full session
    // workspace for random accesses during demapping and decoding.
    let Some(mut ring) = psram_vec::<u64>(IQ_BYTES.div_ceil(8)) else { return false; };
    let Some(mut spill) = psram_vec::<MaybeUninit<u64>>(SPILL_BYTES.div_ceil(8)) else { return false; };
    #[cfg(feature = "drm-hf-audio")]
    let _audio_queue = {
        // The HF capture queues hold up to 5.8 s of I/Q. Allow the codec
        // to absorb a burst of 40 ms frames as the receiver catches up.
        let Some(backing) = psram_vec::<AccessUnit>(192) else { return false; };
        UNITS.lock(|queue| *queue.borrow_mut() = backing.into());
        AudioQueueLease
    };
    for (write, read) in [(&IQ.write, &IQ.read), (&IQ_SPILL.write, &IQ_SPILL.read),
        (&MODE_E_SYMBOLS.write, &MODE_E_SYMBOLS.read), (&MODE_E_SPILL.write, &MODE_E_SPILL.read)] {
        read.store(write.load(Ordering::Relaxed), Ordering::Relaxed);
    }
    FAST_RING.store(ring.as_mut_ptr().cast(), Ordering::Relaxed);
    SPILL_BASE.store(spill.as_mut_ptr().addr(), Ordering::Relaxed);
    CAPTURE_READY.store(command, Ordering::Release);
    run(memory);
    CAPTURE_READY.store(0, Ordering::Release);
    let _writer = loop {
        if let Some(lease) = ModeELease::try_lock() { break lease; }
        core::hint::spin_loop();
    };
    FAST_RING.store(null_mut(), Ordering::Relaxed);
    SPILL_BASE.store(0, Ordering::Relaxed);
    true
}

pub fn accepting_iq(generation: u32) -> bool {
    if crate::DecoderKind::from_code(generation & crate::DECODER_MASK).is_some_and(|kind| kind.uses_drm_iq())
        && CAPTURE_READY.load(Ordering::Acquire) != generation { return false; }
    let mode_e = MODE_E_READY.load(Ordering::Acquire);
    let requested_mode_e = generation & crate::DECODER_MASK == crate::DecoderKind::DrmVhf as u32;
    mode_e == if requested_mode_e { generation } else { 0 }
}

struct CaptureRing<const N: usize> {
    write: AtomicU32,
    read: AtomicU32,
}

impl<const N: usize> CaptureRing<N> {
    const fn new() -> Self {
        assert!(N.is_power_of_two());
        Self { write: AtomicU32::new(0), read: AtomicU32::new(0) }
    }

    fn pending(&self) -> u32 {
        let read = self.read.load(Ordering::Acquire);
        self.write.load(Ordering::Acquire).wrapping_sub(read).min(N as u32)
    }

    fn writable<T>(&self, base: *mut T) -> Option<(u32, *mut T)> {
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

    fn front_order<T>(&self, base: *mut T, order: impl FnOnce(&T) -> u32) -> Option<u32> {
        let read = self.read.load(Ordering::Relaxed);
        if read == self.write.load(Ordering::Acquire) {
            return None;
        }
        // Only the consumer releases this slot. The write index publishes
        // the complete record before the consumer can see its order.
        Some(order(unsafe { &*base.add(read as usize & (N - 1)) }))
    }

    fn consume<T, R>(&self, base: *mut T, process: impl FnOnce(&T) -> R) -> Option<R> {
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

    fn take<T: Copy>(&self, base: *mut T) -> Option<T> {
        self.consume(base, |block| *block)
    }
}

/// Decode DMA words straight into an unpublished slot. If both queues are
/// full, still advance the DMA cursor so a single loss does not stall it.
pub fn capture_iq<const STRIDE: usize>(
    capture: &mut crate::capture::Capture,
    generation: u32,
    allow_spill: bool,
    wide_frontend: Option<&mut HfInput>,
) -> Result<Option<bool>, astra918_firmware::Error> {
    let Some(_lease) = ModeELease::try_lock() else { return Ok(None); };
    if CAPTURE_READY.load(Ordering::Acquire) != generation { return Ok(None); }
    let fast = IQ.writable(FAST_RING.load(Ordering::Relaxed).cast::<Iq>());
    let slot = fast.or_else(|| {
        if allow_spill {
            IQ_SPILL.writable(SPILL_BASE.load(Ordering::Acquire) as *mut Iq)
        } else {
            None
        }
    });
    let Some((write, block)) = slot else {
        let count = if let Some(frontend) = wide_frontend {
            *frontend = HfInput::new();
            2 * IQ_SAMPLES
        } else { IQ_SAMPLES };
        return capture.read_stride::<STRIDE>(count, |_, _| {}).map(|index| index.map(|_| false));
    };
    let index = if let Some(frontend) = wide_frontend {
        // Core 0 reduces the 48 ksps stream before sharing the I/Q queue.
        // This leaves core 1 more time for wide-channel error correction.
        let mut raw = [(0i16, 0i16); 2 * IQ_SAMPLES];
        let index = capture.read_stride::<STRIDE>(raw.len(), |offset, sample| raw[offset] = sample)?;
        if index.is_some() {
            for (offset, pair) in raw.chunks_exact(2).enumerate() {
                let (i, q) = frontend.filter_pair(pair);
                let convert = |v: i32| (v >> 15).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
                unsafe { (&raw mut (*block).samples).cast::<(i16, i16)>().add(offset).write((convert(i), convert(q))) };
            }
        }
        index
    } else {
        capture.read_stride::<STRIDE>(IQ_SAMPLES, |offset, sample| {
            unsafe { (&raw mut (*block).samples).cast::<(i16, i16)>().add(offset).write(sample) };
        })?
    };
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
    let fast = FAST_RING.load(Ordering::Relaxed).cast::<Iq>();
    let spill = SPILL_BASE.load(Ordering::Acquire) as *mut Iq;
    if capture_in_spill(&IQ, fast, &IQ_SPILL, spill, |block| block.order) {
        // Stage the spilled record in SRAM before processing it.
        IQ_SPILL.take(spill).as_ref().map(process)
    } else {
        IQ.consume(fast, process)
    }
}

fn capture_in_spill<const FAST: usize, const SPILL: usize, T>(
    fast_ring: &CaptureRing<FAST>, fast: *mut T, spill_ring: &CaptureRing<SPILL>, spill: *mut T,
    order: impl Fn(&T) -> u32,
) -> bool {
    let mut first = fast_ring.front_order(fast, &order);
    let mut second = spill_ring.front_order(spill, &order);
    // The other queue may have published an earlier block between the
    // two checks. An acquire of the later block makes it visible.
    if first.is_none() && second.is_some() {
        first = fast_ring.front_order(fast, &order);
    } else if first.is_some() && second.is_none() {
        second = spill_ring.front_order(spill, &order);
    }
    match (first, second) {
        (None, Some(_)) => true,
        // At most the capacity of the two rings can separate the heads.
        (Some(a), Some(b)) => (a.wrapping_sub(b) as i32) > 0,
        _ => false,
    }
}

fn dequeue_iq() -> Option<Iq> {
    read_iq(|block| *block)
}

const MODE_E_FAST_SLOTS: usize = 32;
const MODE_E_SPILL_SLOTS: usize = 512;
const MODE_E_RATE: u32 = astra918_firmware::USB_DECIMATED_RATE;
const MODE_E_EDGE: usize = CARRIER_COUNT as usize / 2 + MAX_INTEGER_OFFSET as usize;

#[derive(Clone, Copy)]
struct ModeESymbolStamp {
    index: u64,
    order: u32,
    epoch: u32,
}

struct ModeESymbol {
    // A complex value fits in one word as two bfloat16 values.
    // Preserve the whole occupied band and every integer CFO search bin.
    carriers: [u32; 2 * MODE_E_EDGE + 1],
    stamp: ModeESymbolStamp,
}

// Copy consecutive symbol bins as bursts. The RP2350 C library's memcpy
// interleaves individual PSRAM loads and SRAM stores, breaking the burst.
#[inline(never)]
#[unsafe(link_section = ".data.drm_e_compact")]
unsafe fn copy_carriers(src: *const u32, dst: *mut u32) {
    const WORDS: usize = 2 * MODE_E_EDGE + 1;
    // SAFETY: The caller owns a full aligned symbol at each pointer. Only
    // the source needs to be initialized. The ranges must be disjoint.
    unsafe {
        let mut blocks = WORDS / 8;
        let mut from = src;
        let mut to = dst;
        core::arch::asm!(
            "2:",
            "ldmia {from}!, {{r2-r5, r8-r10, r12}}",
            "stmia {to}!, {{r2-r5, r8-r10, r12}}",
            "subs {blocks}, #1",
            "bne 2b",
            from = inout(reg) from,
            to = inout(reg) to,
            blocks = inout(reg) blocks => _,
            out("r2") _, out("r3") _, out("r4") _, out("r5") _,
            out("r8") _, out("r9") _, out("r10") _, out("r12") _,
            options(nostack),
        );
        core::ptr::copy_nonoverlapping(from, to, WORDS % 8);
    }
}

fn read_mode_e_symbol(bins: &mut [Cplx; FFT_BINS]) -> Option<ModeESymbolStamp> {
    let fast = FAST_RING.load(Ordering::Relaxed).cast::<ModeESymbol>();
    let spill = SPILL_BASE.load(Ordering::Relaxed) as *mut ModeESymbol;
    let unpack = |symbol: &ModeESymbol| {
        let (positive, negative) = bins.split_at_mut(FFT_BINS - MODE_E_EDGE);
        let mut carriers = [0u32; 2 * MODE_E_EDGE + 1];
        // SAFETY: ring consumer holds this symbol until unpack returns.
        unsafe { copy_carriers(symbol.carriers.as_ptr(), carriers.as_mut_ptr()) };
        for (bin, &packed) in positive[..=MODE_E_EDGE].iter_mut().chain(negative).zip(&carriers) {
            *bin = unpack_symbol_bin(packed);
        }
        symbol.stamp
    };
    if capture_in_spill(&MODE_E_SYMBOLS, fast, &MODE_E_SPILL, spill, |slot| slot.stamp.order) {
        MODE_E_SPILL.consume(spill, unpack)
    } else {
        MODE_E_SYMBOLS.consume(fast, unpack)
    }
}

const _: () = assert!(MODE_E_FAST_SLOTS * size_of::<ModeESymbol>() <= IQ_BYTES);
const _: () = assert!(MODE_E_SPILL_SLOTS * size_of::<ModeESymbol>() <= SPILL_BYTES);
const _: () = assert!(align_of::<ModeESymbol>() <= align_of::<u64>());
static MODE_E_SYMBOLS: CaptureRing<MODE_E_FAST_SLOTS> = CaptureRing::new();
static MODE_E_SPILL: CaptureRing<MODE_E_SPILL_SLOTS> = CaptureRing::new();
static MODE_E_FRONTEND: AtomicPtr<ModeEInput> = AtomicPtr::new(null_mut());
static MODE_E_LEASE: AtomicBool = AtomicBool::new(false);
static MODE_E_SAMPLES: AtomicU32 = AtomicU32::new(0);
// One bit per MSC with widespread errors, most recent in the low bit.
// Only core 1 writes this history. Core 0 samples it during audio startup.
static MODE_E_REPAIRS: AtomicU32 = AtomicU32::new(0);
static MODE_E_CONFIDENCE: AtomicU32 = AtomicU32::new(0);
static MODE_E_TIMING: AtomicU32 = AtomicU32::new(0);
static MODE_E_POWER: AtomicU32 = AtomicU32::new(0);
static MODE_E_PADDED: AtomicU32 = AtomicU32::new(0);
static MODE_E_IQ_LOST: AtomicU32 = AtomicU32::new(0);
static MODE_E_FRONTEND_US: AtomicU32 = AtomicU32::new(0);
static MODE_E_FRONTEND_PEAK: AtomicU32 = AtomicU32::new(0);

struct ModeEInput {
    frontend: ModeEFrontend,
    next: Option<u64>,
    epoch: u32,
    order: u32,
    power: u32,
}

struct ModeELease;

impl ModeELease {
    fn try_lock() -> Option<Self> {
        MODE_E_LEASE.compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok().map(|_| Self)
    }
}

impl Drop for ModeELease {
    fn drop(&mut self) {
        MODE_E_LEASE.store(false, Ordering::Release);
    }
}

struct ModeESession<'a>(PhantomData<&'a mut ModeEInput>);

impl<'a> ModeESession<'a> {
    fn start(memory: &'a mut MaybeUninit<ModeEInput>, command: u32) -> Self {
        // No other DRM reader runs during this session. Core 0 starts
        // publishing to the shared PSRAM ring after MODE_E_READY is set.
        while dequeue_iq().is_some() {}
        let fast_end = MODE_E_SYMBOLS.write.load(Ordering::Relaxed);
        MODE_E_SYMBOLS.read.store(fast_end, Ordering::Relaxed);
        let spill_end = MODE_E_SPILL.write.load(Ordering::Relaxed);
        MODE_E_SPILL.read.store(spill_end, Ordering::Relaxed);
        for stat in [&MODE_E_SAMPLES, &MODE_E_CONFIDENCE, &MODE_E_TIMING, &MODE_E_POWER,
            &MODE_E_PADDED, &MODE_E_IQ_LOST, &MODE_E_FRONTEND_US, &MODE_E_FRONTEND_PEAK]
        {
            stat.store(0, Ordering::Relaxed);
        }
        let input = memory.write(ModeEInput {
            frontend: ModeEFrontend::default(), next: None, epoch: 0, order: 0, power: 0,
        });
        MODE_E_FRONTEND.store(input, Ordering::Release);
        MODE_E_READY.store(command, Ordering::Release);
        cortex_m::asm::sev();
        Self(PhantomData)
    }
}

impl Drop for ModeESession<'_> {
    fn drop(&mut self) {
        // Wait for the current capture block before releasing the workspace
        // or returning the shared PSRAM region to the raw I/Q ring.
        loop {
            if let Some(_lease) = ModeELease::try_lock() {
                MODE_E_FRONTEND.store(null_mut(), Ordering::Relaxed);
                MODE_E_READY.store(0, Ordering::Release);
                break;
            }
            core::hint::spin_loop();
        }
    }
}

#[inline(never)]
#[unsafe(link_section = ".data.drm_e_capture")]
pub fn capture_mode_e(
    capture: &mut crate::capture::Capture,
    generation: u32,
) -> Result<Option<bool>, astra918_firmware::Error> {
    let Some(_lease) = ModeELease::try_lock() else { return Ok(None) };
    if CAPTURE_READY.load(Ordering::Acquire) != generation
        || MODE_E_READY.load(Ordering::Acquire) != generation
        || crate::DECODER_COMMAND.load(Ordering::Acquire) != generation
    {
        return Ok(None);
    }
    let ptr = MODE_E_FRONTEND.load(Ordering::Acquire);
    // SAFETY: The published object remains live until the core 1 session
    // takes this lease, and only this capture task can change its contents.
    let Some(input) = (unsafe { ptr.as_mut() }) else { return Ok(None) };
    let started = embassy_time::Instant::now();
    let mut block = [(0, 0); IQ_SAMPLES];
    let Some(index) = capture.read_stride::<2>(IQ_SAMPLES, |offset, sample| block[offset] = sample)?
    else {
        return Ok(None);
    };
    let mut padding = 0;
    if let Some(expected) = input.next.filter(|&next| next != index) {
        let missing = index.saturating_sub(expected).div_ceil(IQ_SAMPLES as u64).max(1);
        MODE_E_IQ_LOST.fetch_add(missing.min(u64::from(u32::MAX)) as u32, Ordering::Relaxed);
        if input.frontend.timing().is_some()
            && index.checked_sub(expected) == Some(IQ_SAMPLES as u64)
        {
            padding = IQ_SAMPLES;
            MODE_E_PADDED.fetch_add(1, Ordering::Relaxed);
        } else {
            input.frontend.reset();
            input.epoch = input.epoch.wrapping_add(1);
        }
    }
    input.next = Some(index + IQ_SAMPLES as u64);
    let (i, q) = block[0];
    let power = i32::from(i).unsigned_abs().pow(2) + i32::from(q).unsigned_abs().pow(2);
    input.power = input.power - input.power / 256 + power / 256;
    let mut accepted = true;
    for (i, q) in core::iter::repeat_n((0, 0), padding).chain(block) {
        if input.frontend.push_filtered(i, q) {
            let fast = MODE_E_SYMBOLS.writable(FAST_RING.load(Ordering::Relaxed).cast::<ModeESymbol>());
            let slot = fast.or_else(|| {
                MODE_E_SPILL.writable(SPILL_BASE.load(Ordering::Relaxed) as *mut ModeESymbol)
            });
            if let Some((write, slot)) = slot {
                // SAFETY: The producer exclusively owns this unpublished slot.
                let bins = input.frontend.carriers();
                let occupied = bins[..=MODE_E_EDGE].iter().chain(&bins[FFT_BINS - MODE_E_EDGE..]);
                unsafe {
                    let mut carriers = [0u32; 2 * MODE_E_EDGE + 1];
                    for (word, &bin) in carriers.iter_mut().zip(occupied) {
                        *word = pack_symbol_bin(bin);
                    }
                    copy_carriers(carriers.as_ptr(), (&raw mut (*slot).carriers).cast::<u32>());
                    (&raw mut (*slot).stamp).write(ModeESymbolStamp {
                        index, order: input.order, epoch: input.epoch,
                    });
                }
                if fast.is_some() {
                    MODE_E_SYMBOLS.publish(write);
                } else {
                    MODE_E_SPILL.publish(write);
                }
                cortex_m::asm::sev();
            } else {
                accepted = false;
            }
            input.order = input.order.wrapping_add(1);
        }
    }
    let timing = input.frontend.timing();
    let confidence = timing.map_or(0, |timing| timing.confidence.to_bits());
    MODE_E_CONFIDENCE.store(confidence, Ordering::Relaxed);
    let timing_word = timing.map_or(0, |timing| {
        let centihz = (timing.offset_hz * 100.0) as i16;
        (u32::from(centihz as u16) << 16) | timing.phase as u32
    });
    MODE_E_TIMING.store(timing_word, Ordering::Relaxed);
    MODE_E_POWER.store(input.power, Ordering::Relaxed);
    MODE_E_SAMPLES.store(index as u32, Ordering::Relaxed);
    let elapsed = started.elapsed().as_micros() as u32;
    MODE_E_FRONTEND_US.fetch_add(elapsed, Ordering::Relaxed);
    MODE_E_FRONTEND_PEAK.fetch_max(elapsed, Ordering::Relaxed);
    Ok(Some(accepted))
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
    selected_service: u32,
    pub service: u8,
    config_len: usize,
    payload: Vec<u8>,
}
#[cfg(feature = "drm-hf-audio")]
static UNITS: embassy_sync::blocking_mutex::Mutex<CriticalSectionRawMutex, RefCell<VecDeque<AccessUnit>>> =
    embassy_sync::blocking_mutex::Mutex::new(RefCell::new(VecDeque::new()));

#[cfg(feature = "drm-hf-audio")]
struct AudioQueueLease;

#[cfg(feature = "drm-hf-audio")]
impl Drop for AudioQueueLease {
    fn drop(&mut self) {
        let old = UNITS.lock(|queue| core::mem::take(&mut *queue.borrow_mut()));
        drop(old);
    }
}
#[cfg(feature = "drm-hf-audio")]
static AUDIO_QUEUE_DROPS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "drm-hf-audio")]
pub static LCD_TRANSFER: embassy_sync::mutex::Mutex<CriticalSectionRawMutex, ()> =
    embassy_sync::mutex::Mutex::new(());

fn queue_audio(
    command: u32,
    current: &AtomicU32,
    selected_service: u32,
    service: u8,
    config: &[u8],
    data: &[u8],
    crc: Option<u8>,
) {
    #[cfg(feature = "drm-hf-audio")]
    if command == current.load(Ordering::Acquire) && !crate::DRM_SCANNING.load(Ordering::Acquire) {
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
                selected_service,
                service,
                config_len: config.len(),
                payload,
            };
            let mut unsent = Some(unit);
            UNITS.lock(|q| {
                let mut queue = q.borrow_mut();
                if queue.len() < queue.capacity() {
                    queue.push_back(unsent.take().unwrap());
                }
            });
            if unsent.is_none() {
                return;
            }
        }
        AUDIO_QUEUE_DROPS.fetch_add(1, Ordering::Relaxed);
    }
    #[cfg(not(feature = "drm-hf-audio"))]
    let _ = (command, current, selected_service, service, config, data, crc);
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

#[inline(never)]
pub fn receive(command: u32, current: &AtomicU32, workspace: &mut [MaybeUninit<u64>]) {
    use embassy_time::Instant;

    let wide = command & crate::DECODER_MASK == crate::DecoderKind::DrmA as u32;
    let capture_rate = if wide { HF_WIDE_CAPTURE_RATE } else { HF_CAPTURE_RATE };
    let decode_rate = if wide { HfSampleRate::Hz24000 } else { HF_DECODE_RATE };
    // Each wide 16-QAM cell needs two signed 16-bit costs. Reserve
    // space for 6144 cells in the active decoder workspace so scattered
    // bit-interleaver writes stay in SRAM. Mode B uses floating metrics.
    const HF_METRICS: usize = 2 * 2337;
    let metric_count = if wide { 3072 } else { HF_METRICS };
    let (metric_words, spare) = workspace.split_at_mut(workspace.len().min(metric_count));
    let mut metrics = metrics_slice(metric_words, metric_count);
    let _receive_sram = ReceiveSram::borrow(spare);
    let new_decoder = || if wide {
        Decoder::for_wide_hf()
    } else {
        Decoder::for_realtime_hf(decode_rate, |pass, sign_errors| {
            hf_refinement_allowed(IQ.pending() + IQ_SPILL.pending(), pass, sign_errors)
        })
    };
    let mut decoder = new_decoder();
    let mut frontend = HfInput::new();
    let mut input = [0.0f32; 4 * IQ_SAMPLES];
    let mut filled = 0;
    let mut next = None;
    let mut last_report = 0u64;
    let mut previous = Status::default();
    let mut service = u32::MAX;
    let mut gaps = 0u32;
    let mut peak_decode_us = 0u64;
    let mut previous_clock = None;
    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
    let mut reception_log = Default::default();
    while command == current.load(Ordering::Acquire) {
        let block = read_iq(|iq| {
            if iq.generation != command {
                return None;
            }
            let gap = next.filter(|&expected| expected != iq.index);
            if gap.is_some() {
                frontend = HfInput::new();
                filled = 0;
            }
            if wide {
                next = Some(iq.index + 2 * IQ_SAMPLES as u64);
                for (&(i, q), pair) in iq.samples.iter().zip(input[filled..filled + 2 * IQ_SAMPLES].chunks_exact_mut(2)) {
                    pair[0] = f32::from(i) * (1.0 / 32768.0);
                    pair[1] = f32::from(q) * (1.0 / 32768.0);
                }
                filled += 2 * IQ_SAMPLES;
            } else {
                next = Some(iq.index + IQ_SAMPLES as u64);
                frontend.decimate(&iq.samples, &mut input[filled..filled + IQ_SAMPLES]);
                filled += IQ_SAMPLES;
            }
            Some((iq.index, gap))
        });
        let (index, gap) = match block {
            Some(Some(block)) => block,
            Some(None) => continue,
            None => {
                cortex_m::asm::wfe();
                continue;
            }
        };
        if let Some(expected) = gap {
            gaps += 1;
            defmt::info!("DRM HF input gap: expected={=u64} actual={=u64} count={}", expected, index, gaps);
            drop(decoder);
            decoder = new_decoder();
            previous_clock = None;
            service = u32::MAX;
            previous = Status::default();
            AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
            last_report = index;
            #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
            crate::lionel_drm_monitor::report(command, &Status::default());
            REPORT.signal((command, Status::default()));
        }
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
        #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
        decoder.services.archive_ready(crate::lionel_sd::ready(), archive_capture_ready(), psram_buffer);
        // One 400 ms frame of 48 ksps input is 300 blocks. Keep up
        // with capture during sustained fades by skipping optional feedback.
        decoder.allow_msc_refinement(!wide || IQ.pending() + IQ_SPILL.pending() < 600);
        decoder.push_with_metrics(&input, metrics.as_deref_mut(), |id, params, data, crc| {
            queue_audio(command, current, request, id, &params.type9_bytes, data, crc);
        });
        if let Some(clock) = decoder.services.take_clock() {
            crate::offer_drm_clock(command, &mut previous_clock, clock, started.as_micros());
        }
        #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
        crate::lionel_sd::drain(&mut decoder.services, command);
        peak_decode_us = peak_decode_us.max(started.elapsed().as_micros());
        if stage != decoder.services.stage()
            || index.saturating_sub(last_report) >= u64::from(capture_rate)
        {
            last_report = index;
            let status = decoder.status(AUDIO_GENERATION.load(Ordering::Acquire) == command);
            #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
            {
                crate::lionel_drm_monitor::report(command, &status);
                log_reception(command, &mut reception_log, &decoder.services, &status);
            }
            let queued = IQ.pending() + IQ_SPILL.pending();
            defmt::info!(
                "DRM HF capture_rate={} decode_rate={} at={=u64} FAC={} SDC={} MSC={} peak_us={=u64} queued={} gaps={} audio_services={}",
                capture_rate, decode_rate.hz(), index, status.digital.fac, status.digital.sdc, status.digital.msc,
                peak_decode_us, queued, gaps, status.audio_services().count(),
            );
            peak_decode_us = 0;
            if status != previous {
                previous = status.clone();
                REPORT.signal((command, status));
            }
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
    use embassy_time::{Duration, Instant, Timer};

    // DRM audio arrives in superframe bursts. Reserve room for the next
    // decoded frame as well so the realtime task never waits for a resize.
    const PREBUFFER: usize = 14_400;
    const TARGET: usize = 18_000;
    // Allow eight 400 ms HF superframes before starting playback. This
    // covers short fades and the bursty delivery of iterative correction.
    const HF_PREBUFFER: usize = 38_400;
    const HF_TARGET: usize = 43_200;
    // Stereo USAC on Mode E or wide A has variable decode times.
    const USAC_PREBUFFER: usize = 28_800;
    const USAC_TARGET: usize = 36_000;
    // At 12 kHz start with 4.4 s instead of 2.4 s only on a repeatedly
    // damaged DRM+ stream. No silence or synthetic frames are enqueued.
    const WEAK_USAC_PREBUFFER: usize = 52_800;
    const WEAK_USAC_TARGET: usize = 60_000;
    const MAX_MONO_FRAME: usize = 8192;


    #[derive(Clone, Copy, PartialEq, Eq)]
    struct Selection {
        generation: u32,
        service: u32,
        channel: AudioChannel,
    }

    fn selection() -> Option<Selection> {
        if crate::DRM_SCANNING.load(Ordering::Acquire) { return None; }
        let generation = crate::DECODER_COMMAND.load(Ordering::Acquire);
        let capture = crate::drm_capture()?;
        if !capture.uses_drm_iq()
            || generation & crate::DECODER_MASK != capture as u32
        {
            return None;
        }
        Some(Selection {
            generation,
            service: SELECT.load(Ordering::Relaxed),
            channel: match CHANNEL.load(Ordering::Relaxed) {
                1 => AudioChannel::Left,
                2 => AudioChannel::Right,
                _ => AudioChannel::Mix,
            },
        })
    }

    impl Selection {
        fn same_program(self, other: Self) -> bool {
            self.generation == other.generation && self.service == other.service
                && self.channel == other.channel
        }
    }

    pub fn playback_active() -> bool {
        crate::drm_capture().is_some_and(crate::DecoderKind::uses_drm_iq)
    }

    struct Pcm {
        selection: Option<Selection>,
        samples: VecDeque<i16>,
        prebuffer: usize,
        target: usize,
        playing: bool,
    }

    static PCM: Mutex<CriticalSectionRawMutex, RefCell<Pcm>> = Mutex::new(RefCell::new(Pcm {
        selection: None,
        samples: VecDeque::new(),
        prebuffer: PREBUFFER,
        target: TARGET,
        playing: false,
    }));
    static PCM_SENT: AtomicU32 = AtomicU32::new(0);
    static PCM_UNDERRUNS: AtomicU32 = AtomicU32::new(0);

    pub fn background_redraw_ready() -> bool {
        // Keep refilling a low PCM queue whenever there are units ready.
        UNITS.lock(|q| q.borrow().is_empty()) || PCM.lock(|pcm| pcm.borrow().samples.len() >= 4_800)
    }

    pub fn speaker_ready() -> bool {
        PCM.lock(|pcm| {
            let pcm = pcm.borrow();
            pcm.samples.len() >= pcm.prebuffer
                && pcm.selection.zip(selection()).is_some_and(|(old, selected)| old.same_program(selected))
        })
    }

    /// The speaker's DMA bank clock is the only consumer of the PCM FIFO.
    /// A short RF gap can drain it, but the DAC continues clocking silence
    /// until a new prebuffer is ready.
    pub fn fill_speaker(output: &mut [u32]) -> usize {
        let want = selection();
        PCM.lock(|pcm| {
            let mut pcm = pcm.borrow_mut();
            if !pcm.selection.zip(want).is_some_and(|(old, selected)| old.same_program(selected))
                || (!pcm.playing && pcm.samples.len() < pcm.prebuffer)
                || pcm.samples.is_empty()
            {
                if pcm.playing { PCM_UNDERRUNS.fetch_add(1, Ordering::Relaxed); }
                pcm.playing = false;
                AUDIO_GENERATION.store(0, Ordering::Release);
                return 0;
            }
            // Play the tail of a stream even when it ends inside a DMA bank.
            let count = pcm.samples.len().min(output.len());
            for word in &mut output[..count] {
                let sample = u32::from(pcm.samples.pop_front().unwrap() as u16);
                *word = sample | sample << 16;
            }
            output[count..].fill(0);
            pcm.playing = count == output.len();
            if !pcm.playing { PCM_UNDERRUNS.fetch_add(1, Ordering::Relaxed); }
            PCM_SENT.fetch_add(count as u32, Ordering::Relaxed);
            AUDIO_GENERATION.store(want.unwrap().generation, Ordering::Release);
            count
        })
    }

    #[embassy_executor::task]
    pub async fn audio_task() {
        let mut codec = None;
        let mut config_key: Option<(u32, u8, Vec<u8>)> = None;
        let mut active = None;
        let mut report_at = Instant::now() + Duration::from_secs(1);
        let mut decoded = 0u32;
        let mut errors = 0u32;
        let mut decode_us = 0u64;
        let mut peak_us = 0u64;
        loop {
            let selected = selection();
            if active != selected {
                codec = None;
                config_key = None;
                let hf = crate::drm_capture() == Some(crate::DecoderKind::DrmHf);
                let capacity = (if hf { HF_TARGET } else { WEAK_USAC_TARGET }) + MAX_MONO_FRAME;
                let replacement = match (active, selected) {
                    (old, Some(new)) if old.is_none_or(|old: Selection|
                        (old.generation ^ new.generation) & crate::DECODER_MASK != 0
                    ) => Some(VecDeque::with_capacity(capacity)),
                    (Some(_), None) => Some(VecDeque::new()),
                    _ => None,
                };
                active = selected;
                let old = PCM.lock(|pcm| {
                    let mut pcm = pcm.borrow_mut();
                    pcm.selection = active;
                    pcm.prebuffer = if hf { HF_PREBUFFER } else { PREBUFFER };
                    pcm.target = if hf { HF_TARGET } else { TARGET };
                    pcm.playing = false;
                    AUDIO_GENERATION.store(0, Ordering::Release);
                    if let Some(samples) = replacement {
                        Some(core::mem::replace(&mut pcm.samples, samples))
                    } else {
                        pcm.samples.clear();
                        None
                    }
                });
                drop(old);
                report_at = Instant::now() + Duration::from_secs(1);
                (decoded, errors, decode_us, peak_us) = (0, 0, 0, 0);
                PCM_SENT.store(0, Ordering::Relaxed);
                PCM_UNDERRUNS.store(0, Ordering::Relaxed);
            }
            let Some(selected) = selected else {
                while UNITS.lock(|q| q.borrow_mut().pop_front()).is_some() {}
                Timer::after_millis(2).await;
                continue;
            };
            let (pending, target) = PCM.lock(|pcm| {
                let pcm = pcm.borrow();
                (pcm.samples.len(), pcm.target)
            });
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
            if Lookahead::assist() {
                embassy_futures::yield_now().await;
                continue;
            }
            // The LCD and codec run on the same executor. Finish an active
            // transfer before a synchronous FDK call can delay its commands.
            if pending < target && LCD_TRANSFER.try_lock().is_ok()
                && let Some(mut unit) = UNITS.lock(|q| q.borrow_mut().pop_front())
            {
                if unit.generation == selected.generation && unit.selected_service == selected.service
                    && (selected.service == u32::MAX || selected.service == u32::from(unit.service))
                {
                    let (config, bytes) = unit.payload.split_at_mut(unit.config_len);
                    // RF can reacquire while earlier valid audio is still queued.
                    // Reset at the discontinuity in FIFO order.
                    if !config_key.as_ref().is_some_and(|(epoch, id, key)| {
                        *epoch == unit.epoch && *id == unit.service && key == config
                    }) {
                        codec = if matches!(crate::drm_capture(), Some(crate::DecoderKind::DrmVhf | crate::DecoderKind::DrmA)) {
                            let usac = config.first().is_some_and(|byte| byte >> 6 == 3);
                            PCM.lock(|pcm| {
                                let mut pcm = pcm.borrow_mut();
                                pcm.prebuffer = if usac { USAC_PREBUFFER } else { PREBUFFER };
                                pcm.target = if usac { USAC_TARGET } else { TARGET };
                            });
                            Audio::for_mode_e_speaker(config, selected.channel)
                        } else {
                            Audio::for_speaker(config, selected.channel)
                        };
                        config_key = Some((unit.epoch, unit.service, config.to_vec()));
                        defmt::info!("DRM audio service={} codec_ready={}", unit.service, codec.is_some());
                    }
                    if let Some(codec) = codec.as_mut() {
                        let started = Instant::now();
                        let mono = codec.decode_mono(bytes, selected.channel);
                        let spent = started.elapsed().as_micros();
                        decode_us += spent;
                        peak_us = peak_us.max(spent);
                        if let Some(samples) = mono {
                            decoded += 1;
                            if selection().is_some_and(|current| current.same_program(selected)) {
                                PCM.lock(|pcm| {
                                    let mut pcm = pcm.borrow_mut();
                                    if !pcm.playing && pcm.prebuffer == USAC_PREBUFFER
                                        && crate::drm_capture() == Some(crate::DecoderKind::DrmVhf)
                                        && MODE_E_REPAIRS.load(Ordering::Relaxed).count_ones() >= 4
                                    {
                                        pcm.prebuffer = WEAK_USAC_PREBUFFER;
                                        pcm.target = WEAK_USAC_TARGET;
                                    }
                                    pcm.samples.extend(samples.iter().copied());
                                });
                            }
                        } else {
                            errors += 1;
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
pub use playback::{audio_task, background_redraw_ready, fill_speaker, playback_active, speaker_ready};

// Core 1 lends the symbol reader to core 0 only while decoding a detached
// MSC bank. The audio task can then process a symbol between codec calls.
// No per-symbol mailbox or separate copy of the channel history is needed.
struct Lookahead<'a> {
    decoder: &'a mut FrameDecoder,
    bins: &'a mut [Cplx; FFT_BINS],
    order: &'a mut u32,
    epoch: u32,
    held: &'a mut Option<ModeESymbolStamp>,
    index: u32,
    fac: Option<(u32, ModeEFac)>,
}

static LOOKAHEAD: AtomicPtr<()> = AtomicPtr::new(null_mut());

impl Lookahead<'_> {
    fn during(&mut self, decode: impl FnOnce()) {
        // Only the single Mode E receiver publishes a loan. A non-null
        // pointer is the sole token for access, including during teardown.
        struct Join;
        impl Drop for Join {
            fn drop(&mut self) {
                while LOOKAHEAD.swap(null_mut(), Ordering::Acquire).is_null() {
                    core::hint::spin_loop();
                }
            }
        }
        fn require_send<T: Send>(_: &T) {}
        require_send(self);
        LOOKAHEAD.store(core::ptr::from_mut(self).cast(), Ordering::Release);
        let _join = Join;
        decode();
    }

    #[cfg(feature = "drm-hf-audio")]
    fn assist() -> bool {
        if LOOKAHEAD.load(Ordering::Relaxed).is_null() { return false; }
        let ptr = LOOKAHEAD.swap(null_mut(), Ordering::Acquire);
        if ptr.is_null() { return false; }
        // SAFETY: during() keeps the loan and its referents alive and
        // inaccessible to core 1 until Join reclaims this exact token.
        // The helper neither suspends nor retains any references.
        let worked = unsafe { (&mut *ptr.cast::<Lookahead<'_>>()).advance() };
        LOOKAHEAD.store(ptr, Ordering::Release);
        worked
    }

    #[cfg(feature = "drm-hf-audio")]
    fn advance(&mut self) -> bool {
        if self.held.is_some() || !self.decoder.can_prepare() { return false; }
        let Some(symbol) = read_mode_e_symbol(self.bins) else { return false; };
        if symbol.order != *self.order || symbol.epoch != self.epoch {
            // Let the receiver reset services and audio before this symbol.
            *self.held = Some(symbol);
            return false;
        }
        *self.order = self.order.wrapping_add(1);
        self.index = symbol.index as u32;
        if let Some(frame) = self.decoder.prepare_symbol(self.bins) {
            self.fac = Some((self.index, frame));
        }
        true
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
        lionel_drm_mode_e::MscMetrics,
    };
    use embassy_time::{Duration, Instant};

    const METRIC_WORDS: usize = size_of::<MscMetrics>().div_ceil(size_of::<u64>());
    let (metric_words, spare) = workspace.split_at_mut(workspace.len().min(METRIC_WORDS));
    let mut metrics = (metric_words.len() >= METRIC_WORDS).then(|| {
        // SAFETY: This exclusive aligned workspace is large enough. Each
        // member of MscMetrics has a valid all-zero representation.
        unsafe {
            let ptr = metric_words.as_mut_ptr().cast::<MscMetrics>();
            ptr.write_bytes(0, 1);
            &mut *ptr
        }
    });
    // A block spans 40 symbols (100 ms). Charge all symbol processing
    // including any wait for core 0. Carry at most one retry across blocks.
    MODE_E_REPAIRS.store(0, Ordering::Relaxed);
    let mut credit = 0i32;
    let mut block_us = 0u32;
    let _receive_sram = ReceiveSram::borrow(spare);
    let initial_drops = dropped.load(Ordering::Relaxed);
    // The highest 16-QAM rate carries at most 2 * (1/2 + 3/4) bits per cell.
    let mut payload = Vec::with_capacity(decdrm_embedded_core::fec::mlc::MODE_E_MSC_CELLS * 5 / 2);
    let mut held = None;
    let mut decoder = FrameDecoder::default();
    let mut services = Services::for_firmware();
    let mut previous = Status::default();
    let (mut fac, mut sdc, mut msc) = (0u32, 0u32, 0u32);
    let mut last_fac = None;
    let mut last_index = 0u32;
    let mut expected_order = 0;
    let mut epoch = 0;
    let mut report_at = Instant::now() + Duration::from_secs(1);
    let mut status_at = Instant::now();
    let mut decode_us = 0u32;
    let mut peak_us = 0u32;
    let mut selected = u32::MAX;
    let mut capture_resets = 0u32;
    let mut previous_clock = None;
    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
    let mut reception_log = Default::default();
    let mut bins = [Cplx::new(0.0, 0.0); FFT_BINS];
    // The frontend uses the same session stack space as before. Core 0
    // borrows it until the session releases the last outstanding update.
    let mut frontend = MaybeUninit::uninit();
    let _session = ModeESession::start(&mut frontend, command);
    while command == current.load(Ordering::Acquire) {
        let stage = services.stage();
        let started = Instant::now();
        let symbol = held.take().or_else(|| read_mode_e_symbol(&mut bins));
        if let Some(symbol) = symbol {
            if symbol.order != expected_order || symbol.epoch != epoch {
                epoch = symbol.epoch;
                MODE_E_REPAIRS.store(0, Ordering::Relaxed);
                decoder.reset();
                services.reset();
                previous_clock = None;
                last_fac = None;
                AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
                capture_resets = capture_resets.saturating_add(1);
            }
            expected_order = symbol.order.wrapping_add(1);
            last_index = symbol.index as u32;

            let mut accept_control = |services: &mut Services, decoder: &mut FrameDecoder,
                                      update: Option<(u32, ModeEFac)>| {
                if let Some((index, frame)) = update {
                    fac = fac.saturating_add(1);
                    services.update_mode_e_fac(frame);
                    last_fac = Some(index);
                }
                if let Some(block) = decoder.take_sdc() {
                    sdc = sdc.saturating_add(1);
                    services.update_sdc(&block.data);
                    if let Some(clock) = services.take_clock() {
                        crate::offer_drm_clock(command, &mut previous_clock, clock, started.as_micros());
                    }
                }
            };
            let update = decoder.prepare_symbol(&bins).map(|frame| (last_index, frame));
            accept_control(&mut services, &mut decoder, update);
            let mut finished = false;
            if let Some(mut ready) = decoder.take_ready() {
                let recent = MODE_E_REPAIRS.load(Ordering::Relaxed);
                MODE_E_REPAIRS.store(recent << 1, Ordering::Relaxed);
                if let Some(metrics) = metrics.as_deref_mut() {
                    metrics.set_refinement_guard(if credit < 0 {
                        |widespread| {
                            if widespread { MODE_E_REPAIRS.fetch_or(1, Ordering::Relaxed); }
                            false
                        }
                    } else {
                        |widespread| {
                            if widespread { MODE_E_REPAIRS.fetch_or(1, Ordering::Relaxed); }
                            let queued = MODE_E_SYMBOLS.pending() + MODE_E_SPILL.pending();
                            queued < 16
                        }
                    });
                }
                let mut ahead = Lookahead {
                    decoder: &mut decoder,
                    bins: &mut bins,
                    order: &mut expected_order,
                    epoch,
                    held: &mut held,
                    index: last_index,
                    fac: None,
                };
                ahead.during(|| {
                    let block = ready.decode(metrics.as_deref_mut(), &mut payload);
                    msc = msc.saturating_add(1);
                    let request = SELECT.load(Ordering::Relaxed);
                    if request != selected {
                        selected = request;
                        services.select(u8::try_from(selected).ok());
                        AUDIO_EPOCH.fetch_add(1, Ordering::AcqRel);
                        AUDIO_GENERATION.store(0, Ordering::Release);
                    }
                    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
                    services.archive_ready(crate::lionel_sd::ready(), archive_capture_ready(), psram_buffer);
                    services.push_mode_e(&block, |id, params, data, crc| {
                        queue_audio(command, current, request, id, &params.type9_bytes, data, crc);
                    });
                    #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
                    crate::lionel_sd::drain(&mut services, command);
                    payload = block.frame.bits;
                });
                last_index = ahead.index;
                let update = ahead.fac;
                decoder.complete(ready);
                accept_control(&mut services, &mut decoder, update);
                finished = true;
            }
            let elapsed = started.elapsed().as_micros() as u32;
            block_us = block_us.saturating_add(elapsed);
            if finished {
                credit = (credit + 87_000 - block_us.min(200_000) as i32).clamp(-30_000, 30_000);
                block_us = 0;
            }
            decode_us += elapsed;
            peak_us = peak_us.max(elapsed);
        }
        let now = Instant::now();
        if stage != services.stage() || now >= status_at {
            status_at = now + Duration::from_millis(100);
            let page = PAGE.load(Ordering::Relaxed);
            services.page = page as u16;
            services.offset = (page >> 16) as u16;
            services.select(u8::try_from(SELECT.load(Ordering::Relaxed)).ok());
            let confidence = f32::from_bits(MODE_E_CONFIDENCE.load(Ordering::Relaxed));
            let index = if symbol.is_some() {
                last_index
            } else {
                MODE_E_SAMPLES.load(Ordering::Relaxed)
            };
            let lock = if last_fac.is_some_and(|last| index.wrapping_sub(last) < MODE_E_RATE / 4) {
                Lock::Locked
            } else if confidence > 0.0 {
                Lock::Tracking
            } else {
                Lock::Searching
            };
            let mut status = Status {
                lock,
                mode: 'E',
                bandwidth_hz: 100_000,
                carriers: (lock == Lock::Locked).then_some(CARRIER_COUNT),
                offset_hz: (lock == Lock::Locked && confidence > 0.0).then(|| {
                    let centihz = (MODE_E_TIMING.load(Ordering::Relaxed) >> 16) as i16;
                    decoder.frequency_offset_hz(f32::from(centihz) / 100.0)
                }),
                snr_db: (lock == Lock::Locked && confidence > 0.0).then(|| {
                    ModeETiming::snr_for_confidence(confidence)
                }),
                audio: lock == Lock::Locked && AUDIO_GENERATION.load(Ordering::Acquire) == command,
                audio_backend: cfg!(feature = "drm-hf-audio"),
                ..Status::default()
            };
            if lock == Lock::Locked {
                status = services.status(status);
            }
            #[cfg(all(feature = "drm-sd", not(feature = "basic-receiver")))]
            log_reception(command, &mut reception_log, &services, &status);
            if status != previous {
                previous = status.clone();
                REPORT.signal((command, status));
            }
        }
        if now >= report_at {
            report_at = now + Duration::from_secs(1);
            let drops = dropped.load(Ordering::Relaxed).wrapping_sub(initial_drops);
            let power = MODE_E_POWER.load(Ordering::Relaxed);
            let cp = (f32::from_bits(MODE_E_CONFIDENCE.load(Ordering::Relaxed)) * 100.0) as u32;
            defmt::info!(
                "DRM Mode E: fac={} sdc={} msc={} aac={} peak_us={} iq_lost={} power={} cp={} queued={} padded_gaps={} capture_resets={}",
                fac, sdc, msc, services.access_units, peak_us,
                MODE_E_IQ_LOST.load(Ordering::Relaxed), power, cp,
                MODE_E_SYMBOLS.pending() + MODE_E_SPILL.pending(),
                MODE_E_PADDED.load(Ordering::Relaxed), capture_resets
            );
            let timing = MODE_E_TIMING.load(Ordering::Relaxed);
            defmt::info!(
                "DRM Mode E CPU: frontend_us={} frontend_peak={} decode_us={} symbols_lost={} phase={} cfo_centihz={}",
                MODE_E_FRONTEND_US.swap(0, Ordering::Relaxed),
                MODE_E_FRONTEND_PEAK.swap(0, Ordering::Relaxed), decode_us, drops,
                timing as u16, (timing >> 16) as i16
            );
            decode_us = 0;
            peak_us = 0;
        }
        if symbol.is_none() {
            cortex_m::asm::wfe();
        }
    }
}
