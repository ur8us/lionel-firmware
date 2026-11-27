//! PIO master clock and codec-clocked I²S playback for the Waveshare module.
//! Each 32-bit FIFO word supplies two 16-bit I²S slots, most significant bit first.
use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicU32, Ordering, compiler_fence},
};
use embassy_rp::{
    Peri,
    interrupt::{self, InterruptExt},
    pac,
    peripherals::{DMA_CH2, DMA_CH3, PIN_1, PIN_3, PIN_4, PIN_5, PIO2},
    pio::{self, Direction, FifoJoin, ShiftConfig, ShiftDirection},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use fixed::{FixedU32, types::extra::U8};

const DATA: usize = 2;
const CONTROL: usize = 3;
const CHANNELS: u32 = (1 << DATA) | (1 << CONTROL);
// Two 16 ms banks isolate codec timing from normal task scheduling.
pub const BANK_MS: u32 = 16;
const BANK_WORDS: usize = (48 * BANK_MS) as usize;
#[repr(C)]
struct Bank {
    words: [u32; BANK_WORDS],
    _guard: u32,
}
struct Banks(UnsafeCell<[Bank; 2]>);
// DMA reads the active bank. The single Speaker owner mutates a completed
// bank only after its pointer is invalidated and it is no longer active.
unsafe impl Sync for Banks {}
static BANKS: Banks = Banks(UnsafeCell::new([
    Bank {
        words: [0; BANK_WORDS],
        _guard: 0,
    },
    Bank {
        words: [0; BANK_WORDS],
        _guard: 0,
    },
]));
#[repr(align(8))]
struct Pointers([AtomicU32; 2]);
// The DMA control channel reads these aligned 32-bit entries. The IRQ clears
// the finished bank; the task publishes a refilled address with release order.
static POINTERS: Pointers = Pointers([AtomicU32::new(0), AtomicU32::new(0)]);
static ACTIVE_WORDS: AtomicU32 = AtomicU32::new(0);
static IRQ_NEXT: AtomicU32 = AtomicU32::new(0);
static PENDING: AtomicU32 = AtomicU32::new(0);
static EVENTS: Signal<CriticalSectionRawMutex, ()> = Signal::new();

fn bank_ptr(index: usize) -> *mut u32 {
    // SAFETY: this creates only a raw pointer. Speaker serializes mutable
    // accesses and checks that DMA is not reading this bank before borrowing.
    unsafe { core::ptr::addr_of_mut!((*BANKS.0.get())[index].words).cast::<u32>() }
}

fn dma_reading_bank(index: usize, count: usize) -> bool {
    let dma = pac::DMA.ch(DATA);
    if !dma.ctrl_trig().read().busy() {
        return false;
    }
    let address = dma.read_addr().read() as usize;
    let first = bank_ptr(index) as usize;
    // Include the one-past-end address while the final read may be in flight.
    (first..=first + count * core::mem::size_of::<u32>()).contains(&address)
}

pub struct DmaInterrupt;
impl interrupt::typelevel::Handler<interrupt::typelevel::DMA_IRQ_0> for DmaInterrupt {
    unsafe fn on_interrupt() {
        let completed = pac::DMA.ints(0).read() & CHANNELS;
        if completed == 0 {
            return;
        }
        let mut events = 0;
        if completed & (1 << DATA) != 0 {
            let index = (IRQ_NEXT.fetch_xor(1, Ordering::Relaxed) & 1) as usize;
            // A zero pointer prevents a late control transfer from restarting
            // this bank; writing zero to the DMA trigger is a null trigger.
            POINTERS.0[index].store(0, Ordering::Release);
            cortex_m::asm::dmb();
            events |= 1 << (DATA + index);
            let control = pac::DMA.ch(DATA).ctrl_trig().read();
            let count = ACTIVE_WORDS.load(Ordering::Relaxed) as usize;
            if control.ahb_error() || dma_reading_bank(index, count) {
                events |= 1 << 31;
            }
        }
        if completed & (1 << CONTROL) != 0 {
            events |= 1 << 31;
        }
        pac::DMA.ints(0).write_value(completed);
        PENDING.fetch_or(events, Ordering::Release);
        EVENTS.signal(());
    }
}

pub struct Speaker {
    _common: pio::Common<'static, PIO2>,
    _clock_program: pio::LoadedProgram<'static, PIO2>,
    _data_program: pio::LoadedProgram<'static, PIO2>,
    _pins: [pio::Pin<'static, PIO2>; 4],
    clock: pio::StateMachine<'static, PIO2, 0>,
    data: pio::StateMachine<'static, PIO2, 1>,
    data_config: pio::Config<'static, PIO2>,
    _dma2: Peri<'static, DMA_CH2>,
    _dma3: Peri<'static, DMA_CH3>,
}

impl Speaker {
    pub fn new(
        peripheral: Peri<'static, PIO2>,
        dma2: Peri<'static, DMA_CH2>,
        dma3: Peri<'static, DMA_CH3>,
        data_pin: Peri<'static, PIN_1>,
        clock_pin: Peri<'static, PIN_3>,
        bclk_pin: Peri<'static, PIN_4>,
        lrclk_pin: Peri<'static, PIN_5>,
        irqs: crate::Irqs,
    ) -> Self {
        let pio::Pio {
            mut common,
            mut sm0,
            mut sm1,
            ..
        } = pio::Pio::new(peripheral, irqs);
        let data_pin = common.make_pio_pin(data_pin);
        let clock_pin = common.make_pio_pin(clock_pin);
        let bclk_pin = common.make_pio_pin(bclk_pin);
        let lrclk_pin = common.make_pio_pin(lrclk_pin);
        let clock_assembly =
            ::pio::pio_asm!(".wrap_target", "set pins, 1", "set pins, 0", ".wrap",);
        let clock_program = common.load_program(&clock_assembly.program);
        let mut clock_config = pio::Config::default();
        clock_config.use_program(&clock_program, &[]);
        clock_config.set_set_pins(&[&clock_pin]);
        let system_hz = embassy_rp::clocks::clk_sys_freq();
        clock_config.clock_divider = FixedU32::<U8>::from_bits(
            astra918_firmware::lionel_clock::initial_divider(system_hz),
        );
        sm0.set_config(&clock_config);
        sm0.set_pin_dirs(Direction::Out, &[&clock_pin]);
        sm0.set_enable(true);

        // Philips I²S changes word select one bit before the next MSB.
        // The single bit loop is shared by the left and right channels.
        let data_assembly = ::pio::pio_asm!(
            "wait 1 gpio 5",
            ".wrap_target",
            "pull",
            "set y, 1",
            "wait 0 gpio 5",
            "jmp channel",
            "right:",
            "wait 1 gpio 5",
            "channel:",
            "wait 1 gpio 4",
            "set x, 15",
            "bit:",
            "wait 0 gpio 4",
            "out pins, 1",
            "wait 1 gpio 4",
            "jmp x-- bit",
            "jmp y-- right",
            ".wrap",
        );
        let data_program = common.load_program(&data_assembly.program);
        let mut data_config = pio::Config::default();
        data_config.use_program(&data_program, &[]);
        data_config.set_out_pins(&[&data_pin]);
        data_config.shift_out = ShiftConfig {
            auto_fill: false,
            threshold: 32,
            direction: ShiftDirection::Left,
        };
        data_config.fifo_join = FifoJoin::TxOnly;
        sm1.set_config(&data_config);
        sm1.set_pin_dirs(Direction::Out, &[&data_pin]);
        sm1.set_pin_dirs(Direction::In, &[&bclk_pin, &lrclk_pin]);
        sm1.set_enable(true);
        Self {
            _common: common,
            _clock_program: clock_program,
            _data_program: data_program,
            _pins: [data_pin, clock_pin, bclk_pin, lrclk_pin],
            clock: sm0,
            data: sm1,
            data_config,
            _dma2: dma2,
            _dma3: dma3,
        }
    }

    /// Restore the framing state after a cancelled or stalled DMA transfer.
    pub fn reset_data(&mut self) {
        self.data.set_enable(false);
        self.data.clear_fifos();
        self.data.restart();
        self.data.set_config(&self.data_config);
        self.data.set_enable(true);
    }

    /// Consume the sticky TX-stall flag for the playback state machine.
    pub fn take_tx_stall(&mut self) -> bool {
        let flag = pac::PIO2.fdebug().read().txstall() & (1 << 1) != 0;
        pac::PIO2.fdebug().write(|w| w.set_txstall(1 << 1));
        flag
    }

    pub fn set_clock_divider(&mut self, code: u32) {
        self.clock
            .set_clock_divider(FixedU32::<U8>::from_bits(code));
    }

    /// Stop both channels before exposing their banks to the CPU.
    pub fn stop_dma(&mut self) -> Result<(), ()> {
        pac::DMA.inte(0).modify(|v| *v &= !CHANNELS);
        for channel in [DATA, CONTROL] {
            pac::DMA.ch(channel).ctrl_trig().modify(|w| w.set_en(false));
        }
        pac::DMA
            .chan_abort()
            .write(|w| w.set_chan_abort(CHANNELS as u16));
        for _ in 0..10_000 {
            if pac::DMA.chan_abort().read().chan_abort() & CHANNELS as u16 == 0 {
                for channel in [DATA, CONTROL] {
                    // The DMA bus-error bits are sticky write-one-to-clear.
                    pac::DMA.ch(channel).ctrl_trig().modify(|w| {
                        w.set_en(false);
                        w.set_read_error(true);
                        w.set_write_error(true);
                    });
                }
                pac::DMA.ints(0).write_value(CHANNELS);
                POINTERS.0[0].store(0, Ordering::Release);
                POINTERS.0[1].store(0, Ordering::Release);
                ACTIVE_WORDS.store(0, Ordering::Relaxed);
                PENDING.store(0, Ordering::Release);
                EVENTS.reset();
                return Ok(());
            }
            core::hint::spin_loop();
        }
        Err(())
    }

    /// True only if the control channel cannot be holding a stale pointer
    /// and DMA2 is reading the other bank (or both channels are stopped).
    pub fn bank_ready(&self, index: usize, count: usize) -> bool {
        if index >= 2
            || count == 0
            || count > BANK_WORDS
            || POINTERS.0[index].load(Ordering::Acquire) != 0
        {
            return false;
        }
        let active = ACTIVE_WORDS.load(Ordering::Acquire) as usize;
        if active == 0 {
            return !pac::DMA.ch(DATA).ctrl_trig().read().busy()
                && !pac::DMA.ch(CONTROL).ctrl_trig().read().busy();
        }
        active == count
            && !pac::DMA.ch(CONTROL).ctrl_trig().read().busy()
            && dma_reading_bank(1 - index, count)
            && !dma_reading_bank(index, count)
    }

    /// Borrow only an invalidated bank which is no longer being read by DMA.
    pub fn bank(&mut self, index: usize, count: usize) -> Option<&mut [u32]> {
        if !self.bank_ready(index, count) {
            return None;
        }
        // SAFETY: the pointer is invalidated; DMA2 reads the other bank and
        // DMA3 cannot have a stale pointer in flight. Speaker uniquely owns
        // both channels, and the guard word separates adjacent banks.
        Some(unsafe { core::slice::from_raw_parts_mut(bank_ptr(index), count) })
    }

    /// Start DMA2 on bank 0. On each completion DMA3 advances through an
    /// aligned ring of two addresses and writes the next one to DMA2's
    /// READ_ADDR trigger alias. Only DMA2 is paced by the PIO DREQ.
    pub fn start_dma(&mut self, count: usize) -> Result<(), ()> {
        if count == 0 || count > BANK_WORDS {
            return Err(());
        }
        self.stop_dma()?;
        self.reset_data();
        ACTIVE_WORDS.store(count as u32, Ordering::Relaxed);
        IRQ_NEXT.store(0, Ordering::Relaxed);
        POINTERS.0[0].store(bank_ptr(0) as u32, Ordering::Relaxed);
        POINTERS.0[1].store(bank_ptr(1) as u32, Ordering::Relaxed);
        let data = pac::DMA.ch(DATA);
        data.read_addr().write_value(bank_ptr(0) as u32);
        data.write_addr()
            .write_value(self.data.tx_fifo_ptr() as u32);
        data.trans_count().write(|w| {
            w.set_mode(pac::dma::vals::TransCountMode::NORMAL);
            w.set_count(count as u32);
        });
        data.al1_ctrl()
            .write_value(astra918_firmware::lionel_clock::speaker_dma_control());
        let control = pac::DMA.ch(CONTROL);
        control
            .read_addr()
            .write_value(POINTERS.0[1].as_ptr() as u32);
        control
            .write_addr()
            .write_value(data.al3_read_addr_trig().as_ptr() as u32);
        control.trans_count().write(|w| {
            w.set_mode(pac::dma::vals::TransCountMode::NORMAL);
            w.set_count(1);
        });
        control
            .al1_ctrl()
            .write_value(astra918_firmware::lionel_clock::speaker_control_dma_control());
        compiler_fence(Ordering::SeqCst);
        cortex_m::asm::dmb();
        pac::DMA.ints(0).write_value(CHANNELS);
        pac::DMA.inte(0).modify(|v| *v |= CHANNELS);
        unsafe { interrupt::DMA_IRQ_0.enable() };
        pac::DMA
            .multi_chan_trigger()
            .write(|w| w.set_multi_chan_trigger(1 << DATA));
        Ok(())
    }

    pub async fn completion(&mut self) -> u32 {
        loop {
            let pending = PENDING.swap(0, Ordering::AcqRel);
            if pending != 0 {
                return pending;
            }
            EVENTS.wait().await;
        }
    }

    /// Publish a refilled bank. If the control channel already read a null
    /// pointer, the next completion times out and the task resets the stream.
    pub fn rearm(&mut self, index: usize, count: usize) -> Result<(), ()> {
        if !self.bank_ready(index, count) {
            return Err(());
        }
        compiler_fence(Ordering::SeqCst);
        cortex_m::asm::dmb();
        POINTERS.0[index].store(bank_ptr(index) as u32, Ordering::Release);
        Ok(())
    }
}
