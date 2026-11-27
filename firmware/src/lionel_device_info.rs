//! Read the external-memory configuration at boot, before core 1 and DMA start.
use embassy_rp::{pac, rom_data};
use core::sync::atomic::{AtomicU32, Ordering};

// QMI window 1 without cache or address translation, also used for the probe.
pub const PSRAM_BASE: usize = 0x1d00_0000;
const PSRAM_CS_PIN: usize = 19;

#[cfg(feature = "drm-hf")]
pub fn psram_mapped_base(bytes: u32, cooperative_flash: bool) -> usize {
    const CACHED_PSRAM: usize = 0x1100_0000;
    // The fallback ROM writer invalidates the whole cache. Use the cached
    // alias only with the cooperative writer and a verified identity mapping.
    if cooperative_flash && pac::XIP_CTRL.ctrl().read().en_secure() {
        const PANE_BYTES: u32 = 4 * 1024 * 1024;
        let identity = (0..bytes.div_ceil(PANE_BYTES)).all(|pane| {
            let mapping = pac::QMI.atrans(4 + pane as usize).read();
            let needed = (bytes - pane * PANE_BYTES).min(PANE_BYTES).div_ceil(4096);
            u32::from(mapping.size()) >= needed && u32::from(mapping.base()) == pane * 1024
        });
        if identity {
            return CACHED_PSRAM;
        }
    }
    PSRAM_BASE
}

#[unsafe(no_mangle)]
static LIONEL_PSRAM_BYTES: AtomicU32 = AtomicU32::new(0);

pub fn memory_sizes() -> (u32, Option<u32>) {
    const ROM_DATA: u32 = 0x40;
    let entry = rom_data::rom_data_lookup(*b"FD", ROM_DATA);
    let devinfo = if entry == 0 {
        0
    } else {
        // SAFETY: FD is a ROM pointer literal to the boot RAM FLASH_DEVINFO word.
        let word = unsafe { (entry as *const *const u16).read() };
        // SAFETY: The ROM provided an aligned boot RAM pointer to that live word.
        unsafe { word.read_volatile() }
    };

    let flash_size_code = (devinfo >> 8) & 0xf;
    let flash = match flash_size_code {
        1..=12 => 4096u32 << flash_size_code,
        _ => astra918_firmware::board::FLASH_BYTES as u32,
    };
    let gpio = pac::IO_BANK0.gpio(PSRAM_CS_PIN).ctrl();
    let pad = pac::PADS_BANK0.gpio(PSRAM_CS_PIN);
    let original_gpio = gpio.read();
    let original_pad = pad.read();
    gpio.modify(|v| v.set_funcsel(pac::io::vals::Gpio19ctrlFuncsel::XIP_SS_N_1 as u8));
    pad.modify(|v| {
        v.set_pde(false);
        v.set_pue(true);
        v.set_od(false);
        v.set_iso(false);
    });
    let id = cortex_m::interrupt::free(|_| read_cs1_id());
    // AP Memory and ISSI devices return a known-good-die byte and a size code.
    let mib = match (id >> 8, (id as u8) >> 5) {
        (0x5d, _) if id as u8 == 0x26 => Some(8),
        (0x5d, 0) => Some(2),
        (0x5d, 1) => Some(4),
        (0x5d, 2 | 3) => Some(8),
        (0x5d, 4) => Some(16),
        _ => None,
    };
    let mut diagnostic = [0u32; 6];
    let psram = mib.map(|size| size * 1024 * 1024).filter(|&bytes| {
        let system_hz = embassy_rp::clocks::clk_sys_freq();
        let rom = FlashSetup {
            connect: rom_data::connect_internal_flash::ptr(),
            exit: rom_data::flash_exit_xip::ptr(),
            flush: rom_data::flash_flush_cache::ptr(),
            set_xip: rom_data::flash_select_xip_read_mode::ptr(),
        };
        cortex_m::interrupt::free(|_| check_psram(bytes, system_hz, &rom, &mut diagnostic))
    });
    if psram.is_none() {
        pad.write_value(original_pad);
        gpio.write_value(original_gpio);
    }
    LIONEL_PSRAM_BYTES.store(psram.unwrap_or(0), Ordering::Release);
    defmt::info!("PSRAM boot probe GP19 id={:04x} bytes={}", id, psram.unwrap_or(0));
    if mib.is_some() {
        defmt::info!("PSRAM shared-bus probe: {:x}", diagnostic);
    }
    (flash, psram)
}

#[inline(always)]
fn configure_psram_window(system_hz: u32) {
    use pac::qmi::vals::{AddrWidth, DataWidth, DummyLen, DummyWidth, Pagebreak, PrefixLen};
    let window = pac::QMI.mem(1);
    let fast_profile = matches!(system_hz, 240_000_000 | 252_000_000 | 288_000_000)
        && pac::QMI.mem(0).rfmt().read().data_width() == DataWidth::Q;
    window.timing().write(|v| {
        // Keep linear-burst PSRAM within its 84 MHz limit at every CPU clock.
        v.set_clkdiv(system_hz.div_ceil(84_000_000).max(3) as u8);
        v.set_rxdelay(3);
        // Keep the longer deselect for dual-I/O flash, whose HOLD/WP
        // lines have to return high after PSRAM uses them as quad I/O.
        v.set_min_deselect(if fast_profile { system_hz.div_ceil(32_000_000) as u8 } else { 31 });
        // Reserve the final few microseconds of the 8 µs tCEM limit
        // for a transaction that has already begun when the timer expires.
        v.set_max_select((system_hz / 200_000 / 64).clamp(1, 63) as u8);
        v.set_pagebreak(Pagebreak::_1024);
    });
    // Quad I/O address and payload, single-bit opcode. The chip remains in
    // SPI mode and survives the ROM's flash XIP-exit sequence without a QPI reset.
    window.rfmt().write(|v| {
        v.set_prefix_len(PrefixLen::_8);
        v.set_addr_width(AddrWidth::Q);
        v.set_dummy_len(DummyLen::_24);
        v.set_dummy_width(DummyWidth::Q);
        v.set_data_width(DataWidth::Q);
    });
    window.rcmd().write(|v| v.set_prefix(0xeb));
    window.wfmt().write(|v| {
        v.set_prefix_len(PrefixLen::_8);
        v.set_addr_width(AddrWidth::Q);
        v.set_data_width(DataWidth::Q);
    });
    window.wcmd().write(|v| v.set_prefix(0x38));
    pac::XIP_CTRL.ctrl().modify(|v| v.set_writable_m1(true));
}

struct FlashSetup {
    connect: unsafe extern "C" fn(),
    exit: unsafe extern "C" fn(),
    flush: unsafe extern "C" fn(),
    set_xip: unsafe extern "C" fn(u8, u8),
}

#[inline(never)]
#[unsafe(link_section = ".data.ram_func")]
fn check_psram(
    bytes: u32,
    system_hz: u32,
    rom: &FlashSetup,
    diagnostic: &mut [u32; 6],
) -> bool {
    const FLASH_UNCACHED: usize = 0x1400_0000;
    const FLASH_WORDS: [usize; 4] = [0, 4, 0x114, 0x118];
    // SAFETY: The addresses select immutable aligned words in code flash.
    let reference = FLASH_WORDS.map(|offset| unsafe {
        ((FLASH_UNCACHED + offset) as *const u32).read_volatile()
    });
    let flash = pac::QMI.mem(0);
    let saved_timing = flash.timing().read();
    let saved_format = flash.rfmt().read();
    let saved_command = flash.rcmd().read();
    // SAFETY: the boot-time caller has excluded all other XIP users.
    unsafe { (rom.connect)(); (rom.exit)(); }
    if enable_flash_quad(diagnostic) {
        // SAFETY: executing from SRAM, with interrupts masked and both
        // devices deselected. The verified volatile QE enables 1-4-4 reads.
        unsafe { (rom.set_xip)(3, saved_timing.clkdiv().max(3)) };
    } else {
        flash.timing().write_value(saved_timing);
        flash.rfmt().write_value(saved_format);
        flash.rcmd().write_value(saved_command);
    }
    diagnostic[2] = flash.rcmd().read().0;
    // Verify the new mode before making an access to the other chip.
    let mut flash_ok = true;
    let mut i = 0;
    while i < FLASH_WORDS.len() {
        flash_ok &= unsafe { ((FLASH_UNCACHED + FLASH_WORDS[i]) as *const u32).read_volatile() } == reference[i];
        i += 1;
    }
    if !flash_ok {
        flash.timing().write_value(saved_timing);
        flash.rfmt().write_value(saved_format);
        flash.rcmd().write_value(saved_command);
        unsafe { (rom.flush)() };
        return false;
    }
    configure_psram_window(system_hz);
    // SAFETY: A valid serial ID was read on CS1 and its window is configured.
    // The boot probe is the sole user of these volatile addresses.
    unsafe {
        let first = PSRAM_BASE as *mut u32;
        let last = (PSRAM_BASE + bytes as usize - 4) as *mut u32;
        let old_first = first.read_volatile();
        let old_last = last.read_volatile();
        first.write_volatile(0xcd34_9278);
        last.write_volatile(0x76ba_0f51);
        diagnostic[3] = first.read_volatile();
        diagnostic[4] = last.read_volatile();
        // Exercise transitions back to the boot ROM's flash settings before
        // executing another instruction from flash or using PSRAM as a heap.
        let mut i = 0;
        while i < 32 {
            let offset = FLASH_WORDS[i & 3];
            first.write_volatile(if i & 1 == 0 { 0 } else { u32::MAX });
            if ((FLASH_UNCACHED + offset) as *const u32).read_volatile() != reference[i & 3] {
                diagnostic[5] += 1;
            }
            i += 1;
        }
        first.write_volatile(old_first);
        last.write_volatile(old_last);
        let ok = diagnostic[3] == 0xcd34_9278 && diagnostic[4] == 0x76ba_0f51 && diagnostic[5] == 0;
        if !ok {
            pac::XIP_CTRL.ctrl().modify(|v| v.set_writable_m1(false));
            flash.timing().write_value(saved_timing);
            flash.rfmt().write_value(saved_format);
            flash.rcmd().write_value(saved_command);
        }
        (rom.flush)();
        ok
    }
}

/// Volatile Quad Enable for the board's Puya flash. In dual mode SD2/SD3
/// mean WP/HOLD, which can disturb a flash read after the PSRAM used them.
#[inline(always)]
fn enable_flash_quad(diagnostic: &mut [u32; 6]) -> bool {
    let qmi = pac::QMI;
    let saved = qmi.direct_csr().read();
    let mut direct = pac::qmi::regs::DirectCsr(0);
    direct.set_clkdiv(12);
    direct.set_en(true);
    qmi.direct_csr().write_value(direct);
    let id = flash_transfer(direct, 0x9f_ffff_ff, 4);
    diagnostic[0] = id.unwrap_or(0);
    let mut enabled = false;
    if id.is_some_and(|word| word & 0xff_ffff == 0x85_2018)
        && let Some(word) = flash_transfer(direct, 0x35ff, 2)
    {
        let status = word as u8;
        diagnostic[1] = u32::from(status) << 8;
        if status & 2 != 0 {
            enabled = true;
        } else if flash_transfer(direct, 0x50, 1).is_some()
            && flash_transfer(direct, 0x3100 | u32::from(status | 2), 2).is_some()
        {
            let now = pac::TIMER0.timerawl().read();
            while pac::TIMER0.timerawl().read().wrapping_sub(now) < 32 {}
            if let Some(word) = flash_transfer(direct, 0x35ff, 2) {
                diagnostic[1] |= word & 255;
                enabled = word & 2 != 0;
            }
        }
    }
    qmi.direct_csr().write_value(saved);
    enabled
}

#[inline(always)]
fn flash_transfer(mut direct: pac::qmi::regs::DirectCsr, command: u32, count: u32) -> Option<u32> {
    let qmi = pac::QMI;
    direct.set_assert_cs0n(true);
    qmi.direct_csr().write_value(direct);
    let mut index = count;
    let mut result = 0;
    while index > 0 {
        index -= 1;
        let byte = (command >> (index * 8)) & 255;
        qmi.direct_tx().write_value(pac::qmi::regs::DirectTx(byte));
        let mut tries = 4096;
        while qmi.direct_csr().read().rxempty() {
            tries -= 1;
            if tries == 0 {
                direct.set_assert_cs0n(false);
                qmi.direct_csr().write_value(direct);
                return None;
            }
        }
        result = (result << 8) | u32::from(qmi.direct_rx().read().direct_rx() as u8);
    }
    direct.set_assert_cs0n(false);
    qmi.direct_csr().write_value(direct);
    // Respect the minimum deselect time between status commands.
    unsafe { core::arch::asm!("nop", "nop", "nop", "nop", "nop", "nop", "nop", "nop",
        options(nomem, nostack, preserves_flags)) };
    Some(result)
}

// Direct QMI mode blocks memory-mapped flash. This entire transaction runs
// from SRAM with interrupts disabled before core 1 or any XIP DMA starts.
#[inline(never)]
#[unsafe(link_section = ".data.ram_func")]
fn read_cs1_id() -> u16 {
    let qmi = pac::QMI;
    let saved = qmi.direct_csr().read();
    if saved.en()
        || saved.assert_cs0n()
        || saved.assert_cs1n()
        || !saved.rxempty()
        || !saved.txempty()
    {
        return 0;
    }
    let mut direct = pac::qmi::regs::DirectCsr(0);
    direct.set_clkdiv(12);
    direct.set_en(true);
    qmi.direct_csr().write_value(direct);

    let mut remaining = 4096;
    while qmi.direct_csr().read().busy() {
        remaining -= 1;
        if remaining == 0 {
            qmi.direct_csr().write_value(saved);
            return 0;
        }
    }

    direct.set_assert_cs1n(true);
    qmi.direct_csr().write_value(direct);
    let mut id = 0u16;
    let mut byte = 0;
    while byte < 8 {
        let tx = if byte == 0 { 0x9f } else { 0xff };
        qmi.direct_tx().write_value(pac::qmi::regs::DirectTx(tx));
        let mut remaining = 4096;
        while qmi.direct_csr().read().rxempty() {
            remaining -= 1;
            if remaining == 0 {
                qmi.direct_csr().write_value(saved);
                return 0;
            }
        }
        let rx = qmi.direct_rx().read().direct_rx();
        if byte == 5 || byte == 6 {
            id = (id << 8) | rx;
        }
        byte += 1;
    }
    let mut remaining = 4096;
    while qmi.direct_csr().read().busy() {
        remaining -= 1;
        if remaining == 0 {
            qmi.direct_csr().write_value(saved);
            return 0;
        }
    }
    direct.set_assert_cs1n(false);
    qmi.direct_csr().write_value(direct);
    qmi.direct_csr().write_value(saved);
    id
}
