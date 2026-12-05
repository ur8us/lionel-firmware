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
    searching: bool,
    handoff: Option<Job>,
}

impl Search {
    pub fn start(
        decoder: &Decoder<'_>,
        generation: u32,
        slot: u32,
        tuning: u32,
        deadline: u64,
    ) -> Option<Self> {
        let mut grid = allocate_timed_workspace(Decoder::grid_words(FtMode::Ft8))?;
        let half = grid.len() / 2;
        if !decoder.snapshot(&mut grid[half..]) {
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
            searching: false,
            handoff: None,
        })
    }

    pub fn seed(&mut self, decoder: &Decoder<'_>) {
        if decoder.residual_pass() == 0
            && let Some(signal) = decoder.last_signal()
        {
            self.sent += 1;
            let _ = SEEDS.try_send((self.ticket, self.sent, signal));
        }
    }

    pub fn service(&mut self, decoder: &mut Decoder<'_>, primary_done: bool) {
        if self.searching || (!primary_done && decoder.residual_pass() == 0) {
            return;
        }
        REQUEST.store(self.ticket, Ordering::Release);
        if self.handoff.is_none() {
            self.handoff = HANDOFF.lock(|v| v.borrow_mut().take());
        }
        let Some(job) = &mut self.handoff else { return };
        // One owner at a time; the worker counted only the contiguous prefix.
        if unsafe { decoder.exchange_residual(&mut job.grid, job.prefix) } {
            let mut job = self.handoff.take().unwrap();
            job.residual = true;
            if JOB.try_send(job).is_err() {
                DONE.store(self.ticket, Ordering::Release);
            }
            self.searching = true;
        }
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
                // The initial snapshot filled the complete residual half.
                let pcm = unsafe {
                    core::slice::from_raw_parts_mut(job.grid[half..].as_mut_ptr().cast(), half * 4)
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
