//! The auxiliary FT8 search runs below the core 0 audio, USB and touch interrupts.
//! Every job owns its waveform. A late worker cannot hold up the next UTC slot.
use crate::{DECODER_COMMAND, lionel_drm_runtime::allocate_timed_workspace};
use alloc::vec::Vec;
use astra918_firmware::lionel_ft8::{Decoder, FtMode, Message, VerifiedSignal};
use core::{
    cell::RefCell,
    mem::MaybeUninit,
    sync::atomic::{AtomicU32, Ordering},
};
use embassy_sync::{
    blocking_mutex::{Mutex, raw::CriticalSectionRawMutex},
    channel::Channel,
};
use embassy_time::{Instant, Timer};

struct Job {
    ticket: u32,
    generation: u32,
    slot: u32,
    tuning: u32,
    deadline: u64,
    prefix: u32,
    residual: bool,
    grid: Vec<MaybeUninit<u64>>,
}

static JOB: Channel<CriticalSectionRawMutex, Job, 1> = Channel::new();
static SEEDS: Channel<CriticalSectionRawMutex, (u32, u32, VerifiedSignal), 16> = Channel::new();
static RESULTS: Channel<CriticalSectionRawMutex, (u32, Message), 8> = Channel::new();
static TICKET: AtomicU32 = AtomicU32::new(0);
static HANDOFF: Mutex<CriticalSectionRawMutex, RefCell<Option<Job>>> =
    Mutex::new(RefCell::new(None));
static REQUEST: AtomicU32 = AtomicU32::new(0);
static DONE: AtomicU32 = AtomicU32::new(0);
pub static FT8_EXTRA_STEPS: AtomicU32 = AtomicU32::new(0);
pub static FT8_EXTRA_MAX_STEP_US: AtomicU32 = AtomicU32::new(0);
pub static FT8_EXTRA_SEEDS: AtomicU32 = AtomicU32::new(0);
pub static FT8_EXTRA_RESULTS: AtomicU32 = AtomicU32::new(0);

pub struct Search {
    ticket: u32,
    sent: u32,
    start_by: u64,
    searching: bool,
    handoff: Option<Job>,
    tail: Option<LateTail>,
}

struct LateTail {
    pcm: Vec<MaybeUninit<u64>>,
    samples: usize,
}

impl LateTail {
    fn new(decoder: &Decoder<'_>) -> Option<Self> {
        let mut pcm = allocate_timed_workspace(Decoder::late_tail_words())?;
        let samples = decoder.tail_prefix(&mut pcm);
        (samples != 0).then_some(Self { pcm, samples })
    }

    fn ready(&self) -> bool {
        self.samples == self.pcm.len() * 4
    }

    fn push(&mut self, decoder: &mut Decoder<'_>, sample: i16) {
        if !self.ready() && let Some(value) = decoder.tail_sample(sample) {
            // SAFETY: Each word provides four aligned i16 slots. samples
            // advances exactly once per output and is bounded by ready().
            unsafe { self.pcm.as_mut_ptr().cast::<i16>().add(self.samples).write(value) };
            self.samples += 1;
        }
    }
}

impl Search {
    pub fn start(
        decoder: &Decoder<'_>,
        generation: u32,
        slot: u32,
        tuning: u32,
        deadline: u64,
    ) -> Option<Self> {
        let words = Decoder::grid_words(FtMode::Ft8);
        let extended = LateTail::new(decoder).and_then(|tail| {
            allocate_timed_workspace(Decoder::late_grid_words()).map(|grid| (grid, Some(tail)))
        });
        let (mut grid, tail) = match extended {
            Some(extended) => extended,
            None => (allocate_timed_workspace(words)?, None),
        };
        let half = grid.len() / 2;
        if !decoder.snapshot(&mut grid[half..half + words / 2]) {
            return None;
        }
        while RESULTS.try_receive().is_ok() {}
        while SEEDS.try_receive().is_ok() {}
        let ticket = TICKET.fetch_add(1, Ordering::AcqRel).wrapping_add(1);
        JOB.try_send(Job {
            ticket,
            generation,
            slot,
            tuning,
            deadline,
            prefix: 0,
            residual: false,
            grid,
        })
        .ok()?;
        Some(Self {
            ticket,
            sent: 0,
            start_by: deadline.saturating_sub(6_000_000),
            searching: false,
            handoff: None,
            tail,
        })
    }

    pub fn push_tail(&mut self, decoder: &mut Decoder<'_>, sample: i16) {
        if let Some(tail) = &mut self.tail {
            tail.push(decoder, sample);
        }
    }

    pub fn needs_tail(&self) -> bool {
        self.tail.as_ref().is_some_and(|tail| !tail.ready())
    }

    pub fn seed(&mut self, decoder: &Decoder<'_>) {
        if !self.searching && decoder.residual_pass() == 0
            && let Some(signal) = decoder.last_signal()
        {
            self.sent += 1;
            let _ = SEEDS.try_send((self.ticket, self.sent, signal));
        }
    }

    pub fn service(&mut self, decoder: &mut Decoder<'_>, primary_done: bool) {
        let primary_ready = primary_done || decoder.residual_pass() != 0;
        // A busy primary can spend the whole slot on its first pass. Give the
        // auxiliary search time to use its own partially cleaned waveform.
        let start_due = Instant::now().as_micros() >= self.start_by;
        if self.searching || (!primary_ready && !start_due) || self.needs_tail() {
            return;
        }
        REQUEST.store(self.ticket, Ordering::Release);
        if self.handoff.is_none() {
            self.handoff = HANDOFF.lock(|v| v.borrow_mut().take());
        }
        let Some(job) = &mut self.handoff else { return };
        // One owner at a time; the worker counted only the contiguous prefix.
        // Prefer the full first-pass residual if the primary has it ready.
        let exchanged = primary_ready && unsafe { decoder.exchange_residual(&mut job.grid, job.prefix) };
        if !exchanged {
            if !start_due { return; }
            decoder.snapshot_calls(&mut job.grid);
        }
        let mut job = self.handoff.take().unwrap();
        job.residual = true;
        if let Some(tail) = self.tail.take() {
            // The ready check above verified the complete contiguous tail.
            unsafe { Decoder::install_tail(&mut job.grid, &tail.pcm) };
        }
        if JOB.try_send(job).is_err() {
            DONE.store(self.ticket, Ordering::Release);
        }
        self.searching = true;
    }

    pub fn take(&self) -> Option<Message> {
        while let Ok((ticket, message)) = RESULTS.try_receive() {
            if ticket == self.ticket {
                return Some(message);
            }
        }
        None
    }

    pub fn drain_into<const N: usize>(&self, messages: &mut heapless::Vec<Message, N>) {
        while let Some(message) = self.take() {
            if !messages.iter().any(|m| m.text == message.text) {
                let _ = messages.push(message);
            }
        }
    }

    pub fn done(&self) -> bool {
        DONE.load(Ordering::Acquire) == self.ticket
    }
}

impl Drop for Search {
    fn drop(&mut self) {
        let abandoned = HANDOFF.lock(|v| {
            TICKET.fetch_add(1, Ordering::AcqRel);
            v.borrow_mut().take()
        });
        drop(abandoned);
    }
}

impl Job {
    fn current(&self) -> bool {
        TICKET.load(Ordering::Acquire) == self.ticket
            && DECODER_COMMAND.load(Ordering::Acquire) == self.generation
            && Instant::now().as_micros() < self.deadline
    }
}

async fn prepare(mut job: Job) {
    // Remove strong stations while core 1 is still finding them. Never wait
    // for a missing seed; only a contiguous prefix is safe to hand back.
    while job.current() && REQUEST.load(Ordering::Acquire) != job.ticket {
        if let Ok((ticket, ordinal, seed)) = SEEDS.try_receive() {
            if ticket == job.ticket && ordinal == job.prefix + 1 {
                let half = job.grid.len() / 2;
                // Only the original window has arrived while collecting seeds.
                // The primary copies back this same prefix during exchange.
                let pcm = unsafe {
                    core::slice::from_raw_parts_mut(job.grid[half..].as_mut_ptr().cast(),
                        Decoder::grid_words(FtMode::Ft8) * 2)
                };
                seed.subtract(pcm);
                job.prefix += 1;
                FT8_EXTRA_SEEDS.fetch_add(1, Ordering::Relaxed);
            }
            embassy_futures::yield_now().await;
        } else {
            Timer::after_millis(2).await;
        }
    }
    HANDOFF.lock(|v| {
        if job.current() {
            *v.borrow_mut() = Some(job);
        }
    });
    cortex_m::asm::sev();
}

async fn run(job: &mut Job) {
    let Some(mut hot) = crate::lionel_drm_runtime::allocate_ft8_hot(Decoder::auxiliary_hot_words())
        .or_else(|| allocate_timed_workspace(Decoder::auxiliary_hot_words()))
    else {
        return;
    };
    let ticket = job.ticket;
    let generation = job.generation;
    let deadline = job.deadline;
    let Some(mut decoder) = Decoder::auxiliary(&mut hot, &mut job.grid) else {
        return;
    };
    // The core-1 snapshot initialized all of the private residual before submitting this job.
    unsafe {
        decoder.restore_calls();
    }
    if !unsafe { decoder.search_residual() } {
        return;
    }
    decoder.set_slot_context(job.slot, job.tuning);
    while TICKET.load(Ordering::Acquire) == ticket
        && DECODER_COMMAND.load(Ordering::Acquire) == generation
        && Instant::now().as_micros() < deadline
    {
        let started = Instant::now();
        let result = decoder.poll_message();
        FT8_EXTRA_STEPS.fetch_add(1, Ordering::Relaxed);
        FT8_EXTRA_MAX_STEP_US.fetch_max(started.elapsed().as_micros() as u32, Ordering::Relaxed);
        match result {
            core::task::Poll::Ready(Some(mut message)) => {
                message.start_ms = message.start_ms.map(|ms| ms.saturating_sub(40));
                if RESULTS.try_send((ticket, message)).is_ok() {
                    FT8_EXTRA_RESULTS.fetch_add(1, Ordering::Relaxed);
                }
            }
            core::task::Poll::Ready(None) => break,
            core::task::Poll::Pending => {}
        }
        embassy_futures::yield_now().await;
    }
}

#[embassy_executor::task]
pub async fn worker() {
    loop {
        let mut job = JOB.receive().await;
        if job.current() && !job.residual {
            prepare(job).await;
            continue;
        }
        if job.current() {
            run(&mut job).await;
        }
        DONE.store(job.ticket, Ordering::Release);
        cortex_m::asm::sev();
    }
}
