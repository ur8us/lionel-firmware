//! Local FAT archive and DMR directory worker, with exclusive USB handoff.
use super::{Card, EXPORT_REQUESTED, EXPORT_WAKE, SECTOR_BYTES, export};
use astra918_firmware::{
    lionel_dmr_directory::{Checksum, HEADER_BYTES, Header, Kind, Table},
    lionel_drm_archive::{Asset, reception::Record, sd_fs::{self, Disk, Sectors}},
};
use core::{alloc::Layout, cell::RefCell, future::Future, sync::atomic::{AtomicBool, AtomicU32, Ordering}};
use embassy_executor::{Spawner, raw::TaskStorage};
use embassy_futures::select::{Either, select};
use embassy_rp::{gpio::Output, peripherals::SPI1, spi::{Async, Spi}};
use embassy_sync::{blocking_mutex::{Mutex, raw::CriticalSectionRawMutex}, channel::Channel};
use embassy_time::Timer;
use hadris_fat::r#async::{FatDir, FatVolume};
use hadris_io::{Result, r#async::{Read, Seek}};

enum Job {
    File(Asset),
    Reception(Record),
}

static JOBS: Channel<CriticalSectionRawMutex, Job, 1> = Channel::new();
#[unsafe(no_mangle)]
static DRM_SD_READY: AtomicBool = AtomicBool::new(false);
#[unsafe(no_mangle)]
static DRM_SD_SAVED: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
static DRM_SD_ERRORS: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
static DRM_SD_LOGGED: AtomicU32 = AtomicU32::new(0);

static DMR_DIRECTORY: Mutex<CriticalSectionRawMutex, RefCell<[Option<Table>; 2]>> =
    Mutex::new(RefCell::new([None, None]));
#[unsafe(no_mangle)]
static DMR_DIRECTORY_COUNTS: [AtomicU32; 2] = [const { AtomicU32::new(0) }; 2];

pub fn dmr_lookup(group: bool, id: u32) -> Option<heapless::String<48>> {
    DMR_DIRECTORY.lock(|tables| tables.borrow()[usize::from(group)].as_ref()?.lookup(id))
}

async fn load_table<D: Read + Seek>(root: &FatDir<'_, D>, kind: Kind) -> hadris_fat::Result<Option<Table>> {
    let Some(entry) = root.find(kind.filename()).await? else { return Ok(None); };
    if entry.is_directory() { return Ok(None); }
    let mut file = root.open_file(kind.filename()).await?;
    let mut raw = [0; HEADER_BYTES];
    if file.read(&mut raw).await? != raw.len() { return Ok(None); }
    let Some(header) = Header::parse(kind, raw, file.size()) else { return Ok(None); };
    let Some(mut data) = crate::lionel_drm_runtime::psram_buffer(header.bytes) else { return Ok(None); };
    // Keep the transfer buffer in SRAM. Card DMA and validation yield as
    // the directory is streamed, so startup does not hold the UI or audio.
    let mut staging = [0; 2 * SECTOR_BYTES];
    let mut crc = Checksum::new();
    while data.len() < header.bytes {
        let count = staging.len().min(header.bytes - data.len());
        let block = &mut staging[..count];
        let read = file.read(block).await?;
        if read == 0 { return Ok(None); }
        crc.update(&block[..read]);
        data.extend_from_slice(&block[..read]);
        embassy_futures::yield_now().await;
    }
    let Some(table) = Table::new(kind, raw, data, crc.finish()) else { return Ok(None); };
    for start in (0..table.len()).step_by(512) {
        let end = (start + 512).min(table.len());
        if !(start..end).all(|index| table.valid_key(index)) { return Ok(None); }
        embassy_futures::yield_now().await;
    }
    Ok(Some(table))
}

async fn load_dmr_directory<D: Read + Seek>(fs: &FatVolume<D>) {
    for (index, kind) in [Kind::Callsigns, Kind::Talkgroups].into_iter().enumerate() {
        match load_table(&fs.root_dir(), kind).await {
            Ok(Some(table)) => {
                let count = table.len() as u32;
                DMR_DIRECTORY.lock(|tables| tables.borrow_mut()[index] = Some(table));
                DMR_DIRECTORY_COUNTS[index].store(count, Ordering::Release);
                defmt::info!("DMR microSD {}: {} entries", kind.filename(), count);
            }
            Ok(None) => defmt::info!("DMR microSD {} absent or invalid", kind.filename()),
            Err(error) => defmt::warn!("DMR microSD {}: {}", kind.filename(), defmt::Display2Format(&error)),
        }
    }
}

pub fn ready() -> bool {
    DRM_SD_READY.load(Ordering::Acquire)
}

pub fn drain(services: &mut astra918_firmware::lionel_drm::receiver::Services) {
    // Core 1 never waits for the card. Only its single producer can fill JOBS.
    while !JOBS.is_full() {
        let Some(asset) = services.take_archive() else {
            break;
        };
        let _ = JOBS.try_send(Job::File(asset));
    }
}

pub fn log(record: Record) -> bool {
    ready() && JOBS.try_send(Job::Reception(record)).is_ok()
}

fn active() -> bool {
    matches!(
        crate::drm_capture(),
        Some(crate::DecoderKind::DrmHf | crate::DecoderKind::DrmVhf)
    )
}

impl Sectors for Card {
    async fn read(&mut self, sector: u32, data: &mut [u8; SECTOR_BYTES]) -> Result<()> {
        Card::read(self, sector, data).await
    }

    async fn write(&mut self, sector: u32, data: &[u8; SECTOR_BYTES]) -> Result<()> {
        Card::write(self, sector, data).await
    }
}

pub(super) fn start(
    spawner: Spawner,
    peripherals: &mut Option<(Spi<'static, SPI1, Async>, Output<'static>)>,
) -> bool {
    fn storage<F: Future<Output = ()> + 'static>(_: &impl FnOnce() -> F) -> Option<&'static TaskStorage<F>> {
        let Some(memory) =
            crate::lionel_drm_runtime::allocate_sd_task(Layout::new::<TaskStorage<F>>())
        else {
            return None;
        };
        // SAFETY: This aligned region is reserved permanently for the one
        // SD task. Its allocator region outlives both the task and executor.
        Some(unsafe {
            let ptr = memory.cast::<TaskStorage<F>>().as_ptr();
            ptr.write(TaskStorage::new());
            &*ptr
        })
    }
    let worker = || {
        let (spi, cs) = peripherals.take().unwrap();
        archive_task(spi, cs)
    };
    if let Some(task) = storage(&worker) {
        spawner.spawn(task.spawn(worker).unwrap());
        return true;
    }
    defmt::warn!("DRM microSD worker allocation failed");
    false
}

async fn archive_task(spi: Spi<'static, SPI1, Async>, cs: Output<'static>) {
    let mut card = Card::new(spi, cs);
    // The card and PSRAM are already initialized independently of reception.
    // One best-effort probe also works on units with an empty slot.
    let mut boot_probe = true;
    loop {
        if EXPORT_REQUESTED.load(Ordering::Acquire) {
            export(&mut card).await;
            let previous = DMR_DIRECTORY.lock(|tables| core::mem::replace(&mut *tables.borrow_mut(), [None, None]));
            drop(previous);
            for count in &DMR_DIRECTORY_COUNTS { count.store(0, Ordering::Release); }
            boot_probe = true;
        }
        if !boot_probe && !active() {
            let _ = select(EXPORT_WAKE.wait(), Timer::after_millis(250)).await;
            continue;
        }
        let load_dmr = core::mem::take(&mut boot_probe);
        let result = async {
            let sectors = card.initialize().await?;
            let disk = Disk::open(&mut card, sectors).await?;
            let fs = FatVolume::open(disk).await?;
            if load_dmr {
                load_dmr_directory(&fs).await;
            }
            if !active() { return Ok(()); }
            DRM_SD_READY.store(true, Ordering::Release);
            defmt::info!("DRM microSD mounted");
            loop {
                if !active() {
                    // Tell the producer to stop accepting files before checking
                    // the remaining jobs. Already queued assets can finish.
                    DRM_SD_READY.store(false, Ordering::Release);
                }
                let job = match JOBS.try_receive() {
                    Ok(job) => job,
                    Err(_) if !active() => break,
                    Err(_) => match select(JOBS.receive(), Timer::after_millis(250)).await {
                        Either::First(job) => job,
                        Either::Second(()) => continue,
                    },
                };
                match job {
                    Job::File(asset) => {
                        if sd_fs::save(&fs, &asset).await? {
                            DRM_SD_SAVED.fetch_add(1, Ordering::Relaxed);
                            defmt::info!(
                                "DRM SD saved {}/{}/{} ({} bytes)",
                                &*asset.station,
                                &*asset.date,
                                &*asset.filename,
                                asset.data.len()
                            );
                        }
                    }
                    Job::Reception(record) => {
                        sd_fs::append_reception(&fs, &record).await?;
                        DRM_SD_LOGGED.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
            Ok::<(), hadris_fat::Error>(())
        }
        .await;
        DRM_SD_READY.store(false, Ordering::Release);
        while JOBS.try_receive().is_ok() {}
        if let Err(error) = result {
            if load_dmr && !active() {
                defmt::info!("DMR microSD directory unavailable at startup");
                continue;
            }
            DRM_SD_ERRORS.fetch_add(1, Ordering::Relaxed);
            defmt::warn!("DRM microSD unavailable: {}", defmt::Display2Format(&error));
            let _ = select(EXPORT_WAKE.wait(), Timer::after_secs(12)).await;
        }
    }
}
