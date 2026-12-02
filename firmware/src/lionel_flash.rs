//! Cooperative flash operations for live reception on RP2350.
//! The board schematic specifies PY25Q128HA. Its 75h/7Ah suspend/resume
//! commands let XIP and interrupts run between 200 us work slices. No
//! instruction or constant accessed during a slice may reside in flash.
use embassy_rp::{pac, rom_data};
use embassy_time::Timer;
use core::sync::atomic::{AtomicU32, Ordering};

pub static SLICE_US_MAX: AtomicU32 = AtomicU32::new(0);
pub static SLICES: AtomicU32 = AtomicU32::new(0);
pub static JEDEC_ID: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy)]
pub struct FlashSupport { supported: bool }
#[derive(Clone, Copy)]
enum Operation<'a> { Identify, Erase(u32), Program(u32, &'a [u8;256]) }
struct Rom {
    connect: unsafe extern "C" fn(),
    exit: unsafe extern "C" fn(),
}
impl Rom {
    fn new() -> Self {
        Self { connect: rom_data::connect_internal_flash::ptr(), exit: rom_data::flash_exit_xip::ptr() }
    }
}
impl FlashSupport {
    pub fn probe() -> Self {
        let id = transaction(Operation::Identify, true);
        JEDEC_ID.store(id, Ordering::Relaxed);
        // Only parts whose suspend timing/status has been checked. An unknown
        // chip keeps the existing stopped-reception save path at power-off.
        Self { supported: matches!(id, 0x852018 | 0xef4018 | 0xef7018) }
    }
    pub fn supported(self) -> bool { self.supported }
    pub async fn erase(self, offset: u32) -> bool {
        if !self.supported || offset % 4096 != 0 || !settings_address(offset, 4096) { return false; }
        self.run(Operation::Erase(offset)).await
    }
    pub async fn program(self, offset: u32, page: &[u8; 256]) -> bool {
        if !self.supported || offset % 256 != 0 || !settings_address(offset, 256) { return false; }
        self.run(Operation::Program(offset, page)).await
    }
    async fn run(self, operation: Operation<'_>) -> bool {
        let mut start = true;
        loop {
            #[cfg(not(feature = "basic-receiver"))]
            if !park_decoder().await {
                // A suspended erase/program must finish before the next journal operation.
                if start { return false; }
                Timer::after_millis(20).await;
                continue;
            }
            let finished = transaction(operation, start) == 0;
            #[cfg(not(feature = "basic-receiver"))]
            {
                PARK.store(IDLE, Ordering::Release);
                cortex_m::asm::sev();
            }
            if finished { return true; }
            start = false;
            // A real timer yield permits the higher-priority DSP, speaker and
            // USB executors to catch up; a ready future would not suffice.
            Timer::after_millis(4).await;
        }
    }
}

// One flash writer on core 0. Bit 0 of the RP2350 doorbell belongs to it.
// The first JEDEC probe runs before core 1 starts. The basic build never starts it.
#[cfg(not(feature = "basic-receiver"))]
use park::{IDLE, PARK, park_decoder};
#[cfg(not(feature = "basic-receiver"))]
pub(crate) mod park {
    use super::*;
    use embassy_rp::interrupt::{self, InterruptExt};

    pub(super) const IDLE: u32 = 0;
    const REQUESTED: u32 = 1;
    const PARKED: u32 = 2;
    pub(super) static PARK: AtomicU32 = AtomicU32::new(IDLE);

    pub fn enable() {
        pac::SIO.doorbell_in_clr().write(|w| w.set_doorbell_in_clr(1));
        unsafe { interrupt::SIO_IRQ_BELL.enable(); }
    }

    pub(super) async fn park_decoder() -> bool {
        PARK.store(REQUESTED, Ordering::Release);
        pac::SIO.doorbell_out_set().write(|w| w.set_doorbell_out_set(1));
        let deadline = embassy_time::Instant::now() + embassy_time::Duration::from_millis(5);
        while PARK.load(Ordering::Acquire) != PARKED {
            if embassy_time::Instant::now() >= deadline {
                // If the IRQ won the race it has already disabled interrupts in SRAM.
                return PARK.compare_exchange(REQUESTED, IDLE, Ordering::AcqRel, Ordering::Acquire)
                    == Err(PARKED);
            }
            Timer::after_micros(20).await;
        }
        true
    }

    pub struct Interrupt;
    impl interrupt::typelevel::Handler<interrupt::typelevel::SIO_IRQ_BELL> for Interrupt {
        unsafe fn on_interrupt() {
            pac::SIO.doorbell_in_clr().write(|w| w.set_doorbell_in_clr(1));
            cortex_m::interrupt::free(|_| wait_in_sram());
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".data.ram_func")]
    fn wait_in_sram() {
        if PARK.compare_exchange(REQUESTED, PARKED, Ordering::AcqRel, Ordering::Acquire).is_ok() {
            while PARK.load(Ordering::Acquire) == PARKED {
                // Inline WFE: calling a flash-resident assembly helper here is unsafe.
                unsafe { core::arch::asm!("wfe", options(nomem, nostack, preserves_flags)); }
            }
        }
    }
}

fn settings_address(offset: u32, bytes: u32) -> bool {
    let base=astra918_firmware::persistence::BASE;
    offset>=base && offset.checked_add(bytes).is_some_and(|end| end<=base+8192)
}

fn transaction(operation: Operation<'_>, start: bool) -> u32 {
    let rom = Rom::new(); // Resolve ROM pointers while XIP remains available.
    critical_section::with(|_| {
        // Like embassy-rp's flash driver, wait for all XIP DMA and stream
        // reads before taking QMI away. Audio/capture/LCD DMA use SRAM.
        for channel in 0..16 {
            let dma = pac::DMA.ch(channel);
            while dma.ctrl_trig().read().busy() && dma.read_addr().read() < 0x2000_0000 {}
        }
        while pac::XIP_CTRL.stream_ctr().read().0 > 0 {}
        let before = pac::TIMER0.timerawl().read();
        // SAFETY: core 1 is parked, IRQs are masked, XIP DMA is drained. The
        // operation's page and Rom table are owned SRAM for the entire call.
        let value = unsafe { slice(operation, start, &rom) };
        let elapsed = pac::TIMER0.timerawl().read().wrapping_sub(before);
        SLICE_US_MAX.fetch_max(elapsed, Ordering::Relaxed);
        SLICES.fetch_add(1, Ordering::Relaxed);
        value
    })
}

// Helpers are forced inline into the SRAM function. No formatting, panic,
// allocation, library timing calls or flash-resident tables are allowed.
#[inline(always)]
fn select(active: bool) {
    pac::QMI.direct_csr().modify(|v| v.set_assert_cs0n(active));
    // Meet both parts' CS-high separation (>=50 ns) at 150 MHz.
    unsafe { core::arch::asm!("nop", "nop", "nop", "nop", "nop", "nop", "nop", "nop", options(nomem, nostack, preserves_flags)); }
}
#[inline(always)]
fn byte(value: u8) -> u8 {
    pac::QMI.direct_tx().write_value(pac::qmi::regs::DirectTx(u32::from(value)));
    while pac::QMI.direct_csr().read().rxempty() {}
    pac::QMI.direct_rx().read().direct_rx() as u8
}
#[inline(always)]
fn command(op: u8) {
    select(true); byte(op); select(false);
}
#[inline(always)]
fn status(op: u8) -> u8 {
    select(true); byte(op); let result = byte(0xff); select(false); result
}

#[inline(never)]
#[unsafe(link_section = ".data.ram_func")]
unsafe fn slice(operation: Operation<'_>, start: bool, rom: &Rom) -> u32 {
    // The boot ROM uses serial-prefixed XIP (no continuous-read latch).
    // Preserve both windows, including a configured optional PSRAM window.
    let mut windows = [0u32; 10];
    let registers = unsafe { pac::QMI.as_ptr().cast::<u32>().add(3) };
    let mut index = 0;
    while index < 10 {
        unsafe { windows.as_mut_ptr().add(index).write(registers.add(index).read_volatile()) };
        index += 1;
    }
    let csr = pac::QMI.direct_csr().read();
    unsafe { (rom.connect)(); (rom.exit)(); }
    let mut direct = pac::qmi::regs::DirectCsr(0);
    direct.set_clkdiv(12); direct.set_en(true);
    pac::QMI.direct_csr().write_value(direct);
    while pac::QMI.direct_csr().read().busy() {}
    let result;
    if matches!(operation, Operation::Identify) {
        select(true); byte(0x9f);
        result = (u32::from(byte(0xff)) << 16) | (u32::from(byte(0xff)) << 8) | u32::from(byte(0xff));
        select(false);
    } else {
        if start {
            command(0x06); // WREN; checked later by full erased/readback verification.
            let (address, opcode) = match operation { Operation::Erase(a) => (a, 0x20), Operation::Program(a, _) => (a, 0x02), _ => (0, 0) };
            select(true); byte(opcode); byte((address >> 16) as u8); byte((address >> 8) as u8); byte(address as u8);
            if let Operation::Program(_, page) = operation {
                let mut index = 0;
                while index < 256 { byte(unsafe { page.as_ptr().add(index).read() }); index += 1; }
            }
            select(false);
        } else { command(0x7a); }
        let since = pac::TIMER0.timerawl().read();
        // Puya requires >=100 us resumed execution for forward progress;
        // Winbond requires >=20 us. 200 us satisfies both, with margin.
        while status(0x05) & 1 != 0 && pac::TIMER0.timerawl().read().wrapping_sub(since) < 200 {}
        if status(0x05) & 1 != 0 { command(0x75); }
        // Do not restore XIP until busy clears. Ordinary suspend latency is
        // <=30 us on Puya / <=20 us on Winbond. If suspend is ever ignored,
        // remain in SRAM until the underlying operation completes safely.
        while status(0x05) & 1 != 0 {}
        let suspended = status(0x35) & 0x80 != 0;
        // Honor full suspend-to-read latency, even if BUSY cleared early.
        let since = pac::TIMER0.timerawl().read();
        while pac::TIMER0.timerawl().read().wrapping_sub(since) < 30 {}
        result = u32::from(suspended);
    }
    pac::QMI.direct_csr().write_value(csr);
    // Only invalidate the settings lines that changed, once the operation is
    // complete. A full ROM cache flush would discard dirty PSRAM lines.
    if result == 0 && let Some((address, bytes)) = match operation {
        Operation::Erase(address) => Some((address, 4096)),
        Operation::Program(address, _) => Some((address, 256)),
        Operation::Identify => None,
    } {
        let mut offset = 0;
        while offset < bytes {
            // XIP cache maintenance, invalidate by virtual address, 8 bytes per line.
            unsafe { ((0x1800_0002 + address + offset) as *mut u8).write_volatile(0) };
            offset += 8;
        }
    }
    index = 0;
    while index < 10 {
        unsafe { registers.add(index).write_volatile(windows.as_ptr().add(index).read()) };
        index += 1;
    }
    unsafe { core::arch::asm!("dsb", "isb", options(nostack, preserves_flags)); }
    result
}
