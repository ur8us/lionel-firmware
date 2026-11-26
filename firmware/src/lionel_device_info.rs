//! Read the external-memory configuration at boot, before core 1 and DMA start.
use embassy_rp::{pac, rom_data};

// QMI window 1 without cache or address translation, also used for the probe.
pub const PSRAM_BASE: usize = 0x1d00_0000;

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
    if cfg!(feature = "basic-receiver") {
        return (flash, None);
    }

    let gpio = pac::IO_BANK0.gpio(0).ctrl();
    let pad = pac::PADS_BANK0.gpio(0);
    let original_gpio = gpio.read();
    let original_pad = pad.read();
    gpio.modify(|v| v.set_funcsel(pac::io::vals::Gpio0ctrlFuncsel::XIP_SS_N_1 as u8));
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
    let psram = mib.map(|size| size * 1024 * 1024).filter(|&bytes| {
        configure_psram_window();
        check_psram(bytes)
    });
    if psram.is_none() {
        pad.write_value(original_pad);
        gpio.write_value(original_gpio);
    }
    (flash, psram)
}

pub fn configure_psram_window() {
    use pac::qmi::vals::{AddrWidth, DataWidth, DummyLen, DummyWidth, Pagebreak, PrefixLen};
    let window = pac::QMI.mem(1);
    let system_hz = embassy_rp::clocks::clk_sys_freq();
    window.timing().write(|v| {
        v.set_clkdiv(3);
        v.set_rxdelay(3);
        v.set_min_deselect(6);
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

fn check_psram(bytes: u32) -> bool {
    // SAFETY: A valid serial ID was read on CS1 and its window is configured.
    // The boot probe is the sole user of these volatile addresses.
    unsafe {
        let first = PSRAM_BASE as *mut u32;
        let last = (PSRAM_BASE + bytes as usize - 4) as *mut u32;
        let old_first = first.read_volatile();
        let old_last = last.read_volatile();
        first.write_volatile(0xcd34_9278);
        last.write_volatile(0x76ba_0f51);
        let ok = first.read_volatile() == 0xcd34_9278 && last.read_volatile() == 0x76ba_0f51;
        first.write_volatile(old_first);
        last.write_volatile(old_last);
        if !ok {
            pac::XIP_CTRL.ctrl().modify(|v| v.set_writable_m1(false));
        }
        ok
    }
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
