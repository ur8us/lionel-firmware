//! Async SPI1 microSD driver and exclusive USB export.
#[cfg(feature = "drm-sd")]
mod archive;
#[cfg(feature = "drm-sd")]
pub use archive::{asset_saved, dmr_lookup, drain, files_saved, log, ready, request_schedule, SCHEDULE_RESULT};

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_rp::{gpio::Output, peripherals::SPI1, spi::{Async, Spi}};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal};
use embassy_time::{Duration, Instant, Timer};
use hadris_io::{Error, ErrorKind, Result};

const SECTOR_BYTES: usize = 512;

enum SectorRequest {
    Read(u32),
    Write(u32, [u8; SECTOR_BYTES]),
}

static EXPORT_REQUESTED: AtomicBool = AtomicBool::new(false);
static EXPORT_ACTIVE: AtomicBool = AtomicBool::new(false);
static EXPORT_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static EXPORT_SECTORS: AtomicU32 = AtomicU32::new(0);
static EXPORT_NO_CARD: AtomicBool = AtomicBool::new(false);
static SECTOR_REQUEST: Channel<CriticalSectionRawMutex, SectorRequest, 1> = Channel::new();
static SECTOR_REPLY: Signal<CriticalSectionRawMutex, Result<[u8; SECTOR_BYTES]>> = Signal::new();

pub fn begin_export() {
    EXPORT_REQUESTED.store(true, Ordering::Release);
    EXPORT_WAKE.signal(());
}

pub async fn end_export() {
    EXPORT_REQUESTED.store(false, Ordering::Release);
    EXPORT_WAKE.signal(());
    while EXPORT_ACTIVE.load(Ordering::Acquire) {
        Timer::after_millis(5).await;
    }
}

pub fn export_media() -> (u32, bool) {
    (EXPORT_SECTORS.load(Ordering::Acquire), EXPORT_NO_CARD.load(Ordering::Acquire))
}

pub struct ExportDisk(pub u32);

impl crate::lionel_msc::device::AsyncBlockDevice for ExportDisk {
    type Error = Error;

    fn block_size(&self) -> u32 { SECTOR_BYTES as u32 }

    fn block_count(&self) -> u32 { self.0 }

    async fn read_blocks(&mut self, lba: u32, buf: &mut [u8]) -> Result<()> {
        for (index, sector) in buf.chunks_exact_mut(SECTOR_BYTES).enumerate() {
            SECTOR_REQUEST.send(SectorRequest::Read(lba + index as u32)).await;
            sector.copy_from_slice(&SECTOR_REPLY.wait().await?);
        }
        Ok(())
    }

    async fn write_blocks(&mut self, lba: u32, data: &[u8]) -> Result<()> {
        for (index, sector) in data.as_chunks::<SECTOR_BYTES>().0.iter().enumerate() {
            SECTOR_REQUEST.send(SectorRequest::Write(lba + index as u32, *sector)).await;
            SECTOR_REPLY.wait().await?;
        }
        Ok(())
    }

    async fn flush(&mut self) -> Result<()> {
        // Each sector write waits for the card to finish programming it.
        Ok(())
    }
}

async fn allow_io() {
    // Keep CS high and the SPI clock idle while capture or playback is behind.
    #[cfg(feature = "drm-sd")]
    while !EXPORT_REQUESTED.load(Ordering::Acquire) && !crate::lionel_drm_runtime::archive_io_allowed() {
        Timer::after_millis(4).await;
    }
}

struct Card {
    spi: Spi<'static, SPI1, Async>,
    cs: Output<'static>,
    block_addressed: bool,
    sectors: u32,
    dma: [u8; SECTOR_BYTES],
}

fn error(message: &'static str) -> Error {
    Error::new(ErrorKind::Other, message)
}

fn timed_out() -> Error {
    Error::new(ErrorKind::TimedOut, "microSD timeout")
}

fn crc7(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        let mut bits = byte;
        for _ in 0..8 {
            crc <<= 1;
            if (crc ^ bits) & 0x80 != 0 {
                crc ^= 0x09;
            }
            bits <<= 1;
        }
    }
    (crc << 1) | 1
}

fn crc16(bytes: &[u8]) -> [u8; 2] {
    let mut crc = 0u16;
    for &byte in bytes {
        // CRC-CCITT, initial value zero.
        let x = (crc >> 8) as u8 ^ byte;
        let x = u16::from(x ^ x >> 4);
        crc = (crc << 8) ^ (x << 12) ^ (x << 5) ^ x;
    }
    crc.to_be_bytes()
}

impl Card {
    fn new(spi: Spi<'static, SPI1, Async>, cs: Output<'static>) -> Self {
        Self { spi, cs, block_addressed: false, sectors: 0, dma: [0; SECTOR_BYTES] }
    }

    fn byte(&mut self) -> Result<u8> {
        let mut input = [0xff];
        self.spi
            .blocking_transfer_in_place(&mut input)
            .map_err(|_| error("SD SPI"))?;
        Ok(input[0])
    }

    async fn send(&mut self, data: &[u8]) -> Result<()> {
        let buffer = &mut self.dma[..data.len()];
        buffer.copy_from_slice(data);
        self.spi
            .write(buffer)
            .await
            .map_err(|_| error("SD SPI write"))
    }

    async fn read_ff(&mut self, data: &mut [u8]) -> Result<()> {
        let buffer = &mut self.dma[..data.len()];
        buffer.fill(0xff);
        self.spi
            .transfer_in_place(buffer)
            .await
            .map_err(|_| error("SD SPI read"))?;
        data.copy_from_slice(buffer);
        Ok(())
    }

    fn deselect<T>(&mut self, result: Result<T>) -> Result<T> {
        self.cs.set_high();
        // At least eight clocks with CS high before another command.
        let released = self.byte();
        result.and_then(|value| released.map(|_| value))
    }

    async fn wait_idle(&mut self, timeout_ms: u64) -> Result<()> {
        let until = Instant::now() + Duration::from_millis(timeout_ms);
        loop {
            if self.byte()? == 0xff {
                return Ok(());
            }
            if Instant::now() >= until {
                return Err(timed_out());
            }
            Timer::after_micros(200).await;
        }
    }

    async fn command(&mut self, command: u8, argument: u32) -> Result<u8> {
        self.wait_idle(300).await?;
        let mut packet = [0u8; 6];
        packet[0] = 0x40 | command;
        packet[1..5].copy_from_slice(&argument.to_be_bytes());
        packet[5] = crc7(&packet[..5]);
        self.send(&packet).await?;
        for _ in 0..10 {
            let response = self.byte()?;
            if response & 0x80 == 0 {
                return Ok(response);
            }
        }
        Err(timed_out())
    }

    async fn request(&mut self, command: u8, argument: u32, tail: &mut [u8]) -> Result<u8> {
        allow_io().await;
        self.cs.set_low();
        let result = async {
            let response = self.command(command, argument).await?;
            if response <= 1 && !tail.is_empty() {
                self.read_ff(tail).await?;
            }
            Ok(response)
        }
        .await;
        self.deselect(result)
    }

    async fn initialize(&mut self) -> Result<u32> {
        self.cs.set_high();
        self.spi.set_frequency(300_000);
        allow_io().await;
        self.send(&[0xff; 12]).await?;
        if self.request(0, 0, &mut []).await? != 1 {
            return Err(error("SD reset"));
        }
        let mut reply = [0; 4];
        let v2 = match self.request(8, 0x1aa, &mut reply).await? {
            1 if reply[2..] == [1, 0xaa] => true,
            5 => false,
            _ => return Err(error("SD voltage")),
        };
        let until = Instant::now() + Duration::from_secs(1);
        loop {
            if self.request(55, 0, &mut []).await? > 1 {
                return Err(error("SD CMD55"));
            }
            match self
                .request(41, if v2 { 1 << 30 } else { 0 }, &mut [])
                .await?
            {
                0 => break,
                1 if Instant::now() < until => Timer::after_millis(5).await,
                1 => return Err(timed_out()),
                _ => return Err(error("SD ACMD41")),
            }
        }
        if self.request(58, 0, &mut reply).await? != 0 || reply[0] & 0x80 == 0 {
            return Err(error("SD OCR"));
        }
        self.block_addressed = v2 && reply[0] & 0x40 != 0;
        if !self.block_addressed && self.request(16, SECTOR_BYTES as u32, &mut []).await? != 0 {
            return Err(error("SD block length"));
        }
        self.spi.set_frequency(4_000_000);
        let mut csd = [0; 16];
        self.read_register(9, 0, &mut csd).await?;
        self.sectors = match csd[0] >> 6 {
            0 => {
                let units = 1
                    + (u32::from(csd[6] & 3) << 10
                        | u32::from(csd[7]) << 2
                        | u32::from(csd[8] >> 6));
                let bytes = units
                    .checked_shl(
                        u32::from(csd[5] & 15) + u32::from((csd[9] & 3) << 1 | csd[10] >> 7) + 2,
                    )
                    .ok_or_else(|| error("SD capacity"))?;
                bytes / SECTOR_BYTES as u32
            }
            1 => {
                let units = 1
                    + (u32::from(csd[7] & 0x3f) << 16 | u32::from(csd[8]) << 8 | u32::from(csd[9]));
                units.saturating_mul(1024)
            }
            _ => return Err(error("SD CSD version")),
        };
        if self.sectors == 0 {
            return Err(error("SD capacity"));
        }
        Ok(self.sectors)
    }

    async fn read_register(&mut self, cmd: u8, arg: u32, data: &mut [u8]) -> Result<()> {
        allow_io().await;
        self.cs.set_low();
        let result = async {
            if self.command(cmd, arg).await? != 0 {
                return Err(error("SD read command"));
            }
            let until = Instant::now() + Duration::from_millis(150);
            loop {
                match self.byte()? {
                    0xfe => break,
                    0xff if Instant::now() < until => Timer::after_micros(100).await,
                    0xff => return Err(timed_out()),
                    _ => return Err(error("SD data token")),
                }
            }
            self.read_ff(data).await?;
            let expected = [self.byte()?, self.byte()?];
            if crc16(data) != expected {
                return Err(error("SD read CRC"));
            }
            Ok(())
        }
        .await;
        self.deselect(result)
    }

    fn address(&self, sector: u32) -> Result<u32> {
        if sector >= self.sectors {
            return Err(Error::from_kind(ErrorKind::InvalidInput));
        }
        if self.block_addressed {
            Ok(sector)
        } else {
            sector
                .checked_mul(SECTOR_BYTES as u32)
                .ok_or_else(|| error("SD address"))
        }
    }
}

impl Card {
    async fn read(&mut self, sector: u32, data: &mut [u8; SECTOR_BYTES]) -> Result<()> {
        self.read_register(17, self.address(sector)?, data).await
    }

    async fn write(&mut self, sector: u32, data: &[u8; SECTOR_BYTES]) -> Result<()> {
        let address = self.address(sector)?;
        let crc = crc16(data);
        allow_io().await;
        self.cs.set_low();
        let result = async {
            if self.command(24, address).await? != 0 {
                return Err(error("SD write command"));
            }
            self.send(&[0xff, 0xfe]).await?;
            self.send(data).await?;
            self.send(&crc).await?;
            let mut accepted = false;
            for _ in 0..8 {
                let response = self.byte()?;
                if response != 0xff {
                    accepted = response & 31 == 5;
                    break;
                }
            }
            if !accepted {
                return Err(error("SD rejected sector"));
            }
            self.wait_idle(300).await?;
            // A removed card also reads 0xff. Verify the card's status.
            if self.command(13, 0).await? != 0 || self.byte()? != 0 {
                return Err(error("SD write status"));
            }
            Ok(())
        }
        .await;
        self.deselect(result)
    }
}

async fn export(card: &mut Card) {
    EXPORT_ACTIVE.store(true, Ordering::Release);
    match card.initialize().await {
        Ok(sectors) => EXPORT_SECTORS.store(sectors, Ordering::Release),
        Err(error) => {
            defmt::info!("USB drive: card unavailable: {}", defmt::Display2Format(&error));
            EXPORT_NO_CARD.store(true, Ordering::Release);
        }
    }
    while EXPORT_REQUESTED.load(Ordering::Acquire) {
        let Either::First(request) = select(SECTOR_REQUEST.receive(), EXPORT_WAKE.wait()).await else { continue; };
        let mut data = [0; SECTOR_BYTES];
        let result = match request {
            SectorRequest::Read(lba) => card.read(lba, &mut data).await,
            SectorRequest::Write(lba, data) => card.write(lba, &data).await,
        };
        SECTOR_REPLY.signal(result.map(|_| data));
    }
    // A cancelled USB session can leave an unread reply. The current SPI
    // command completed above, before returning the card to the local FAT worker.
    SECTOR_REQUEST.clear();
    SECTOR_REPLY.reset();
    EXPORT_SECTORS.store(0, Ordering::Release);
    EXPORT_NO_CARD.store(false, Ordering::Release);
    EXPORT_ACTIVE.store(false, Ordering::Release);
}

#[embassy_executor::task]
async fn export_only(spi: Spi<'static, SPI1, Async>, cs: Output<'static>) {
    let mut card = Card::new(spi, cs);
    loop {
        if EXPORT_REQUESTED.load(Ordering::Acquire) { export(&mut card).await; }
        EXPORT_WAKE.wait().await;
    }
}

pub fn start(
    spawner: Spawner,
    spi: Spi<'static, SPI1, Async>,
    cs: Output<'static>,
    #[cfg(feature = "drm-sd")] use_archive: bool,
) {
    let (spi, cs) = {
        #[cfg(feature = "drm-sd")]
        {
            let mut peripherals = Some((spi, cs));
            if use_archive && archive::start(spawner, &mut peripherals) {
                return;
            }
            peripherals.unwrap()
        }
        #[cfg(not(feature = "drm-sd"))]
        (spi, cs)
    };
    spawner.spawn(export_only(spi, cs).unwrap());
}
