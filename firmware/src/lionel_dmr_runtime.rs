//! Exchange discriminator samples, per-slot status, and 12 kHz speech.
use astra918_firmware::{
    lionel_decoder::{DecoderKind, DecoderResult, StreamTracker},
    lionel_dmr::{Activity, Air, Decoder, Link, SAMPLE_RATE},
    lionel_dmr_voice::{FRAME_SAMPLES, Voice},
};
use core::{
    cell::RefCell,
    fmt::Write,
    sync::atomic::{AtomicU32, Ordering},
};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::{Duration, Instant, Ticker};

struct Audio {
    generation: u32,
    slot: u8,
    samples: heapless::Deque<i16, 1440>,
}
static PCM: Mutex<CriticalSectionRawMutex, RefCell<Audio>> = Mutex::new(RefCell::new(Audio {
    generation: 0,
    slot: 0,
    samples: heapless::Deque::new(),
}));
#[unsafe(no_mangle)]
static DMR_BURSTS: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
#[unsafe(no_mangle)]
static DMR_VOICE_FRAMES: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
#[unsafe(no_mangle)]
static DMR_SOURCE: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
#[unsafe(no_mangle)]
static DMR_DESTINATION: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];
#[unsafe(no_mangle)]
static DMR_COLOUR: [AtomicU32; 2] = [const { AtomicU32::new(u32::MAX) }; 2];
#[unsafe(no_mangle)]
static DMR_AUDIO_PEAK: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
static DMR_CODEC_US_MAX: AtomicU32 = AtomicU32::new(0);

fn selected_slot() -> u8 {
    (crate::DECODER_PAGE.load(Ordering::Acquire) & 1) as u8
}

#[embassy_executor::task]
pub async fn audio_task() {
    const CHUNK: usize = 48;
    let mut ticker = Ticker::every(Duration::from_millis(4));
    let mut active = None;
    let mut primed = false;
    loop {
        ticker.next().await;
        let generation = crate::DECODER_COMMAND.load(Ordering::Acquire);
        let slot = selected_slot();
        let requested = (generation & crate::DECODER_MASK == DecoderKind::Dmr as u32)
            .then_some((generation, slot));
        if requested != active {
            active = requested;
            primed = false;
            crate::SPEAKER.lock(|queue| queue.borrow_mut().clear());
            crate::AUDIO.lock(|queue| queue.borrow_mut().clear());
        }
        if active.is_none() {
            continue;
        }
        let mut out = [0_i16; CHUNK];
        PCM.lock(|data| {
            let mut audio = data.borrow_mut();
            if audio.generation != generation || audio.slot != slot || audio.samples.len() < CHUNK {
                primed = false;
                return;
            }
            primed |= audio.samples.len() >= 720;
            if primed {
                for value in &mut out {
                    *value = audio.samples.pop_front().unwrap();
                }
            }
        });
        crate::SPEAKER.lock(|queue| queue.borrow_mut().push(&out));
        if crate::ACTIVE.load(Ordering::Acquire) {
            crate::AUDIO.lock(|queue| queue.borrow_mut().push(&out));
            crate::AUDIO_CHANGED.signal(());
        }
    }
}

pub fn receive(generation: u32) {
    let mut decoder = Decoder::default();
    let mut synthesis = Voice::default();
    let mut stream = StreamTracker::default();
    let mut slot = u8::MAX;
    let mut voice_link: Option<Link> = None;
    let mut last_links = [None; 2];
    let mut publish_at = Instant::now();
    let mut previous_report = None;
    for index in 0..2 {
        DMR_BURSTS[index].store(0, Ordering::Relaxed);
        DMR_VOICE_FRAMES[index].store(0, Ordering::Relaxed);
        DMR_SOURCE[index].store(0, Ordering::Relaxed);
        DMR_DESTINATION[index].store(0, Ordering::Relaxed);
        DMR_COLOUR[index].store(u32::MAX, Ordering::Relaxed);
    }
    DMR_AUDIO_PEAK.store(0, Ordering::Relaxed);
    DMR_CODEC_US_MAX.store(0, Ordering::Relaxed);

    while crate::DECODER_COMMAND.load(Ordering::Acquire) == generation {
        let selection = selected_slot();
        if slot != selection {
            slot = selection;
            synthesis.reset();
            voice_link = None;
            PCM.lock(|data| {
                let mut audio = data.borrow_mut();
                audio.generation = generation;
                audio.slot = slot;
                audio.samples.clear();
            });
            publish_at = Instant::now();
        }
        if let Ok(block) = crate::DECODER_AUDIO.try_receive() {
            if block.generation != generation || block.sample_rate != SAMPLE_RATE {
                continue;
            }
            if !stream.accept(&block) {
                decoder = Decoder::default();
                synthesis.reset();
            }
            for &sample in &block.samples[..usize::from(block.len)] {
                let Some(burst) = decoder.push(sample) else {
                    continue;
                };
                let index = usize::from(burst.slot);
                DMR_BURSTS[index].fetch_add(1, Ordering::Relaxed);
                if let Some(colour) = burst.info.colour {
                    DMR_COLOUR[index].store(u32::from(colour), Ordering::Relaxed);
                }
                if let Some(link) = burst.info.link {
                    last_links[index] = Some(link);
                    let previous = DMR_SOURCE[index].swap(link.source, Ordering::Relaxed);
                    let old_dest = DMR_DESTINATION[index].swap(link.destination, Ordering::Relaxed);
                    if previous != link.source || old_dest != link.destination {
                        defmt::info!(
                            "DMR TS{} CC{} src={} dst={} private={} privacy={}",
                            burst.slot + 1,
                            burst.info.colour.unwrap_or(255),
                            link.source,
                            link.destination,
                            link.private_call,
                            link.privacy
                        );
                        #[cfg(feature = "drm-sd")]
                        {
                            let source = crate::lionel_sd::dmr_lookup(false, link.source);
                            let target = crate::lionel_sd::dmr_lookup(!link.private_call, link.destination);
                            if source.is_some() || target.is_some() {
                                defmt::info!("DMR directory TS{} src={} dst={}", burst.slot + 1,
                                    source.as_deref().unwrap_or(""), target.as_deref().unwrap_or(""));
                            }
                        }
                    }
                }
                if burst.slot != slot || selected_slot() != slot {
                    continue;
                }
                if burst.info.activity != Activity::Voice {
                    if burst.info.activity == Activity::Protected {
                        PCM.lock(|data| data.borrow_mut().samples.clear());
                    }
                    if voice_link.is_some() || burst.info.activity == Activity::End {
                        synthesis.reset();
                        voice_link = None;
                    }
                    continue;
                }
                if voice_link != burst.info.link && burst.info.link.is_some() {
                    synthesis.reset();
                    voice_link = burst.info.link;
                }
                let Some(frames) = burst.voice else { continue };
                for frame in &frames {
                    if selected_slot() != slot
                        || crate::DECODER_COMMAND.load(Ordering::Acquire) != generation
                    {
                        break;
                    }
                    let tick = Instant::now();
                    let mut pcm = [0; FRAME_SAMPLES];
                    let _ = synthesis.decode(frame, &mut pcm);
                    DMR_CODEC_US_MAX
                        .fetch_max(tick.elapsed().as_micros() as u32, Ordering::Relaxed);
                    DMR_VOICE_FRAMES[index].fetch_add(1, Ordering::Relaxed);
                    let peak = pcm
                        .iter()
                        .map(|x| u32::from(x.unsigned_abs()))
                        .max()
                        .unwrap_or(0);
                    DMR_AUDIO_PEAK.fetch_max(peak, Ordering::Relaxed);
                    PCM.lock(|data| {
                        let mut audio = data.borrow_mut();
                        if audio.samples.len() + pcm.len() > audio.samples.capacity() {
                            for _ in 0..pcm.len() {
                                audio.samples.pop_front();
                            }
                        }
                        for sample in pcm {
                            let _ = audio.samples.push_back(sample);
                        }
                    });
                }
            }
        } else {
            cortex_m::asm::wfe();
        }
        if Instant::now() < publish_at {
            continue;
        }
        publish_at = Instant::now() + Duration::from_millis(250);
        let info = decoder.info(slot);
        let mut text = heapless::String::new();
        let status = match info.activity {
            Activity::None => "SEARCHING",
            Activity::Idle => "IDLE",
            Activity::Data => "DATA",
            Activity::Voice => "VOICE",
            Activity::End => "CALL ENDED",
            Activity::Protected => "PROTECTED",
        };
        if let Some(cc) = info.colour {
            let _ = writeln!(text, "{status} CC {cc}");
        } else {
            let _ = writeln!(text, "{status}");
        }
        if let Some((link, last)) = info.displayed_link(last_links[usize::from(slot)]) {
            let source_prefix = if last { "LAST SRC" } else { "SRC" };
            let target_prefix = match (last, link.private_call) {
                (true, true) => "LAST ID",
                (true, false) => "LAST TG",
                (false, true) => "ID",
                (false, false) => "TG",
            };
            #[cfg(feature = "drm-sd")]
            {
                use astra918_firmware::lionel_dmr_directory::write_label;
                let source = crate::lionel_sd::dmr_lookup(false, link.source);
                let target = crate::lionel_sd::dmr_lookup(!link.private_call, link.destination);
                let _ = write_label(&mut text, source_prefix, link.source, source.as_deref());
                let _ = write_label(&mut text, target_prefix, link.destination, target.as_deref());
            }
            #[cfg(not(feature = "drm-sd"))]
            {
                let _ = writeln!(text, "{source_prefix} {}", link.source);
                let _ = writeln!(text, "{target_prefix} {}", link.destination);
            }
        }
        if slot == 1 && info.bursts == 0 && decoder.info(0).air == Some(Air::Mobile) {
            let _ = write!(text, "USE SLOT 1 (MS)");
        } else {
            let label = match info.air {
                Some(Air::Mobile) => "MOBILE",
                Some(Air::Direct) => "DIRECT",
                _ => "BURSTS",
            };
            let _ = write!(text, "{label} {}", info.bursts);
        }
        if previous_report
            .as_ref()
            .is_some_and(|(shown_slot, shown_text)| *shown_slot == slot && shown_text == &text)
        {
            continue;
        }
        if crate::DECODER_RESULTS
            .try_send(DecoderResult {
                generation,
                kind: DecoderKind::Dmr,
                page: slot,
                page_count: 2,
                text: text.clone(),
            })
            .is_ok()
        {
            previous_report = Some((slot, text));
        }
    }
}
