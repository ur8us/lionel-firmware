//! Core 1 FreeDV session and allocator hooks for the embedded Codec 2 build.
use crate::lionel_voice_buffer::VoiceBuffer;
use core::{cell::RefCell, fmt::Write, mem::MaybeUninit, ptr::NonNull, sync::atomic::Ordering};
use embassy_time::{Duration, Ticker};
use linked_list_allocator::Heap;

use astra918_firmware::{
    lionel::Mode as RxMode,
    lionel_decoder::{DecoderKind, DecoderResult, StreamTracker},
    lionel_freedv::{BLOCK_RATE, Buffers, Decoder, Mode},
};

static HEAP: critical_section::Mutex<RefCell<Heap>> =
    critical_section::Mutex::new(RefCell::new(Heap::empty()));
const HEADER: usize = 8;

#[unsafe(no_mangle)]
extern "C" fn lionel_codec2_exit(status: i32) -> ! {
    panic!("Codec 2 aborted with status {status}");
}

fn layout(size: usize) -> Option<core::alloc::Layout> {
    core::alloc::Layout::from_size_align(size.max(1).checked_add(HEADER)?, HEADER).ok()
}

#[unsafe(no_mangle)]
extern "C" fn codec2_malloc(size: usize) -> *mut u8 {
    let Some(layout) = layout(size) else {
        return core::ptr::null_mut();
    };
    let block = critical_section::with(|cs| HEAP.borrow_ref_mut(cs).allocate_first_fit(layout));
    let Ok(raw) = block else {
        return core::ptr::null_mut();
    };
    // SAFETY: The allocation includes an aligned header followed by size bytes.
    unsafe {
        raw.as_ptr().cast::<usize>().write(size);
        raw.as_ptr().add(HEADER)
    }
}

#[unsafe(no_mangle)]
extern "C" fn codec2_calloc(count: usize, size: usize) -> *mut u8 {
    let Some(bytes) = count.checked_mul(size) else {
        return core::ptr::null_mut();
    };
    let raw = codec2_malloc(bytes);
    if !raw.is_null() {
        // SAFETY: Codec 2 owns these freshly allocated zeroable bytes.
        unsafe { raw.write_bytes(0, bytes) };
    }
    raw
}

#[unsafe(no_mangle)]
unsafe extern "C" fn codec2_free(raw: *mut u8) {
    if let Some(raw) = NonNull::new(raw) {
        // SAFETY: Codec 2 frees only pointers returned by the two functions above.
        let (base, size) = unsafe {
            let base = raw.sub(HEADER);
            (base, base.cast::<usize>().as_ptr().read())
        };
        if let Some(layout) = layout(size) {
            critical_section::with(|cs| unsafe {
                HEAP.borrow_ref_mut(cs).deallocate(base, layout)
            });
        }
    }
}

struct Arena<'a> {
    _memory: &'a mut [MaybeUninit<u64>],
}

impl<'a> Arena<'a> {
    fn open(memory: &'a mut [MaybeUninit<u64>]) -> Self {
        critical_section::with(|cs| unsafe {
            // SAFETY: Core 1 owns this workspace exclusively for the session.
            HEAP.borrow_ref_mut(cs)
                .init(memory.as_mut_ptr().cast(), core::mem::size_of_val(memory));
        });
        Self { _memory: memory }
    }
}

impl Drop for Arena<'_> {
    fn drop(&mut self) {
        critical_section::with(|cs| *HEAP.borrow_ref_mut(cs) = Heap::empty());
    }
}

struct VoiceQueue {
    generation: u32,
    samples: heapless::Deque<i16, 4096>,
}

static VOICE: VoiceBuffer<VoiceQueue> = VoiceBuffer::new();

fn clear_voice(generation: u32) {
    VOICE.with(|voice| {
        if voice.generation == generation {
            voice.samples.clear();
        }
    });
}

#[embassy_executor::task]
pub async fn audio_task() {
    // Core 0 paces the 12 kHz outputs while core 1 decodes 20–160 ms bursts.
    const SAMPLES: usize = 48;
    const PRIME: usize = 1920;
    let mut ticker = Ticker::every(Duration::from_millis(4));
    let mut generation = 0;
    let mut primed = false;
    loop {
        ticker.next().await;
        let command = crate::DECODER_COMMAND.load(Ordering::Acquire);
        let carrier = DecoderKind::from_code(command & crate::DECODER_MASK)
            .is_some_and(DecoderKind::is_freedv)
            && crate::UI_SETTINGS.lock(|settings| {
                settings
                    .borrow()
                    .is_some_and(|(active, _)| matches!(active.mode, RxMode::Usb | RxMode::Lsb))
            });
        let next = if carrier { command } else { 0 };
        if generation != next {
            generation = next;
            primed = false;
            crate::SPEAKER.lock(|queue| queue.borrow_mut().clear());
            crate::AUDIO.lock(|queue| queue.borrow_mut().clear());
        }
        if !carrier {
            continue;
        }

        let mut pcm = [0; SAMPLES];
        VOICE.with(|voice| {
            if voice.generation != command || voice.samples.len() < SAMPLES {
                primed = false;
                return;
            }
            let queue = &mut voice.samples;
            if queue.len() >= PRIME {
                primed = true;
            }
            if primed {
                for sample in &mut pcm {
                    *sample = queue.pop_front().unwrap();
                }
            }
        });
        crate::SPEAKER.lock(|queue| queue.borrow_mut().push(&pcm));
        if crate::ACTIVE.load(Ordering::Acquire) {
            crate::AUDIO.lock(|queue| queue.borrow_mut().push(&pcm));
            crate::AUDIO_CHANGED.signal(());
        }
    }
}

fn report(command: u32, kind: DecoderKind, text: heapless::String<96>) {
    let _ = crate::DECODER_RESULTS.try_send(DecoderResult {
        generation: command,
        kind,
        page: 0,
        page_count: 1,
        text,
    });
}

#[inline(never)]
pub fn receive(memory: &mut [MaybeUninit<u64>], command: u32, kind: DecoderKind) {
    VOICE.publish(
        memory,
        VoiceQueue {
            generation: command,
            samples: heapless::Deque::new(),
        },
        |arena| receive_voice(arena, command, kind),
    );
}

struct Scratch {
    modem: Buffers,
    pcm: [i16; 3072],
}

#[inline(never)]
fn receive_voice(memory: &mut [MaybeUninit<u64>], command: u32, kind: DecoderKind) {
    let mode = if kind == DecoderKind::FreeDv700d {
        Mode::Dv700d
    } else {
        Mode::Dv1600
    };
    const {
        assert!(align_of::<Scratch>() <= align_of::<u64>());
    }
    let (storage, heap) = memory.split_at_mut(size_of::<Scratch>().div_ceil(size_of::<u64>()));
    // SAFETY: Scratch contains only i16 arrays, so zero initializes every field.
    // The aligned, exclusive session loan outlives both the modem and output.
    let scratch = unsafe {
        let ptr = storage.as_mut_ptr().cast::<Scratch>();
        ptr.write_bytes(0, 1);
        &mut *ptr
    };
    let _arena = Arena::open(heap);
    let mut decoder = None;
    let mut tracker = StreamTracker::default();
    let mut previous = heapless::String::<96>::new();
    let _ = crate::DECODER_RESULTS.try_send(DecoderResult::placeholder(command, kind));
    while command == crate::DECODER_COMMAND.load(Ordering::Acquire) {
        let Ok(block) = crate::DECODER_AUDIO.try_receive() else {
            cortex_m::asm::wfe();
            continue;
        };
        if block.generation != command {
            continue;
        }
        let seamless = tracker.accept(&block);
        let supported =
            block.sample_rate == BLOCK_RATE && matches!(block.mode, RxMode::Usb | RxMode::Lsb);
        if !seamless {
            decoder = None;
            clear_voice(command);
        }
        if !supported {
            let message = "SELECT USB OR LSB FIRST";
            if previous.as_str() != message {
                previous = heapless::String::try_from(message).unwrap();
                report(command, kind, previous.clone());
            }
            continue;
        }
        if decoder.is_none() {
            decoder = Decoder::new(mode);
        }
        let Some(decoder) = decoder.as_mut() else {
            let message = "FREEDV DECODER INIT FAILED";
            if previous.as_str() != message {
                previous = heapless::String::try_from(message).unwrap();
                report(command, kind, previous.clone());
            }
            // Wait for the next receiver generation before attempting allocation again.
            while command == crate::DECODER_COMMAND.load(Ordering::Acquire) {
                while crate::DECODER_AUDIO.try_receive().is_ok() {}
                cortex_m::asm::wfe();
            }
            break;
        };
        let mut updated = false;
        let mut count = 0;
        for &sample in &block.samples[..usize::from(block.len)] {
            updated |= decoder.push(&mut scratch.modem, sample, |voice| {
                if let Some(slot) = scratch.pcm.get_mut(count) {
                    *slot = voice;
                    count += 1;
                }
            });
        }
        if command != crate::DECODER_COMMAND.load(Ordering::Acquire) {
            break;
        }
        let status = decoder.status();
        if !status.locked {
            clear_voice(command);
        } else if count != 0 {
            let pending = &scratch.pcm[..count];
            VOICE.with(|voice| {
                if voice.generation == command {
                    let queue = &mut voice.samples;
                    // When sample-clock correction produces a short burst,
                    // retain the newest speech and bound total latency.
                    let overflow = (queue.len() + pending.len()).saturating_sub(queue.capacity());
                    for _ in 0..overflow {
                        queue.pop_front();
                    }
                    for &sample in pending {
                        let _ = queue.push_back(sample);
                    }
                }
            });
        }
        if updated {
            let mut text = heapless::String::new();
            if status.locked {
                let _ = write!(
                    text,
                    "LOCK  SNR {:.0} DB\nVOICE FRAMES {}",
                    status.snr_db, status.voice_frames
                );
            } else {
                let _ = text.push_str("SEARCHING FREEDV");
            }
            if text != previous {
                previous = text.clone();
                report(command, kind, text);
            }
        }
    }
    drop(decoder);
    clear_voice(command);
}
