//! Single-owner async sector adapter and archive file writer.
use super::Asset;
use super::reception::{CSV_HEADER, Record};
use hadris_fat::r#async::{FatDir, FatVolume, FatVolumeWriteExt};
use hadris_io::{
    Error, ErrorKind, Result, SeekFrom,
    r#async::{Read, Seek, Write},
};

pub const SECTOR_BYTES: usize = 512;

#[allow(async_fn_in_trait)] // The device is exclusively owned by a local task.
pub trait Sectors {
    async fn read(&mut self, sector: u32, data: &mut [u8; SECTOR_BYTES]) -> Result<()>;
    async fn write(&mut self, sector: u32, data: &[u8; SECTOR_BYTES]) -> Result<()>;
}

pub struct Disk<'a, D> {
    device: &'a mut D,
    start: u32,
    size: u64,
    pos: u64,
    block: [u8; SECTOR_BYTES],
    loaded: Option<u32>,
    dirty: bool,
}

impl<'a, D: Sectors> Disk<'a, D> {
    pub async fn open(device: &'a mut D, available: u32) -> Result<Self> {
        let mut first = [0; SECTOR_BYTES];
        device.read(0, &mut first).await?;
        let invalid = || Error::new(ErrorKind::InvalidData, "missing FAT volume");
        let valid = |boot: &[u8; SECTOR_BYTES]| {
            u16::from_le_bytes([boot[11], boot[12]]) == SECTOR_BYTES as u16
                && boot[510..] == [0x55, 0xaa]
                && boot[13].is_power_of_two()
                && matches!(boot[0], 0xeb | 0xe9)
        };
        let (start, partition) = if valid(&first) {
            (0, available)
        } else {
            if first[510..] != [0x55, 0xaa] {
                return Err(invalid());
            }
            let entry = first[446..510]
                .chunks_exact(16)
                .find(|e| matches!(e[4], 0x01 | 0x04 | 0x06 | 0x0b | 0x0c | 0x0e))
                .ok_or_else(invalid)?;
            let start = u32::from_le_bytes(entry[8..12].try_into().unwrap());
            let size = u32::from_le_bytes(entry[12..16].try_into().unwrap());
            if start == 0 || size == 0 || start.checked_add(size).is_none_or(|end| end > available)
            {
                return Err(invalid());
            }
            device.read(start, &mut first).await?;
            if !valid(&first) {
                return Err(invalid());
            }
            (start, size)
        };
        let short = u32::from(u16::from_le_bytes([first[19], first[20]]));
        let sectors = if short != 0 {
            short
        } else {
            u32::from_le_bytes(first[32..36].try_into().unwrap())
        };
        if sectors == 0 || sectors > partition {
            return Err(invalid());
        }
        Ok(Self {
            device,
            start,
            size: u64::from(sectors) * SECTOR_BYTES as u64,
            pos: 0,
            block: first,
            loaded: Some(start),
            dirty: false,
        })
    }

    async fn load(&mut self) -> Result<()> {
        let sector = self.start + (self.pos / SECTOR_BYTES as u64) as u32;
        if self.loaded != Some(sector) {
            self.flush().await?;
            self.loaded = None;
            self.device.read(sector, &mut self.block).await?;
            self.loaded = Some(sector);
        }
        Ok(())
    }

    fn span(&self, requested: usize) -> (usize, usize) {
        let offset = self.pos as usize % SECTOR_BYTES;
        let remaining = self.size.saturating_sub(self.pos).min(SECTOR_BYTES as u64) as usize;
        (offset, requested.min(remaining).min(SECTOR_BYTES - offset))
    }
}

impl<D: Sectors> Read for Disk<'_, D> {
    type Error = ErrorKind;

    async fn read(&mut self, data: &mut [u8]) -> Result<usize> {
        let (offset, count) = self.span(data.len());
        if count == 0 {
            return Ok(0);
        }
        self.load().await?;
        data[..count].copy_from_slice(&self.block[offset..offset + count]);
        self.pos += count as u64;
        Ok(count)
    }
}

impl<D: Sectors> Write for Disk<'_, D> {
    type Error = ErrorKind;

    async fn write(&mut self, data: &[u8]) -> Result<usize> {
        let (offset, count) = self.span(data.len());
        if count == 0 {
            return if data.is_empty() {
                Ok(0)
            } else {
                Err(Error::from_kind(ErrorKind::WriteZero))
            };
        }
        self.load().await?;
        self.block[offset..offset + count].copy_from_slice(&data[..count]);
        self.pos += count as u64;
        self.dirty = true;
        Ok(count)
    }

    async fn flush(&mut self) -> Result<()> {
        if self.dirty {
            self.device.write(self.loaded.unwrap(), &self.block).await?;
            self.dirty = false;
        }
        Ok(())
    }
}

impl<D: Sectors> Seek for Disk<'_, D> {
    type Error = ErrorKind;

    async fn seek(&mut self, position: SeekFrom) -> Result<u64> {
        let pos = match position {
            SeekFrom::Start(pos) => Some(pos),
            SeekFrom::Current(delta) => self.pos.checked_add_signed(delta),
            SeekFrom::End(delta) => self.size.checked_add_signed(delta),
        };
        self.pos = pos
            .filter(|&p| p <= self.size)
            .ok_or_else(|| Error::from_kind(ErrorKind::InvalidInput))?;
        Ok(self.pos)
    }
}

async fn directory<'a, D: Read + Write + Seek>(
    fs: &'a FatVolume<D>,
    parent: &FatDir<'a, D>,
    name: &str,
) -> hadris_fat::Result<FatDir<'a, D>> {
    if parent.find(name).await?.is_some() {
        parent.open_dir(name).await
    } else {
        fs.create_dir(parent, name).await
    }
}

/// Returns false if this exact broadcast file was already archived.
pub async fn save<D: Read + Write + Seek>(
    fs: &FatVolume<D>,
    asset: &Asset,
) -> hadris_fat::Result<bool> {
    let root = fs.root_dir();
    let archive = directory(fs, &root, "DRM").await?;
    let station = directory(fs, &archive, &asset.station).await?;
    let date = directory(fs, &station, &asset.date).await?;
    if date.find(&asset.filename).await?.is_some() {
        return Ok(false);
    }

    // A fixed name is safe because only one card task can write. Flush the
    // entire payload before publishing its final filename.
    const IN_PROGRESS: &str = "_WRITE.TMP";
    if let Some(old) = date.find(IN_PROGRESS).await? {
        if old.is_directory() {
            return Err(hadris_fat::Error::AlreadyExists);
        }
        fs.delete(&old).await?;
    }
    let entry = fs.create_file(&date, IN_PROGRESS).await?;
    let mut writer = fs.write_file(&entry)?;
    for chunk in asset.data.chunks(SECTOR_BYTES) {
        if writer.write(chunk).await? != chunk.len() {
            return Err(Error::<ErrorKind>::from_kind(ErrorKind::WriteZero).into());
        }
    }
    writer.finish().await?;
    let entry = date
        .find(IN_PROGRESS)
        .await?
        .ok_or_else(|| Error::<ErrorKind>::from_kind(ErrorKind::NotFound))?;
    fs.rename(&entry, &date, &asset.filename).await?;
    fs.sync().await?;
    Ok(true)
}

pub async fn append_reception<D: Read + Write + Seek>(
    fs: &FatVolume<D>,
    record: &Record,
) -> hadris_fat::Result<()> {
    let archive = directory(fs, &fs.root_dir(), "DRM").await?;
    let logs = directory(fs, &archive, "Reception").await?;
    let filename = record.filename();
    let entry = match logs.find(&filename).await? {
        Some(entry) => entry,
        None => fs.create_file(&logs, &filename).await?,
    };
    let mut writer = hadris_fat::r#async::write::FileWriter::new_append(fs, &entry).await?;
    if entry.len() == 0 && writer.write(CSV_HEADER.as_bytes()).await? != CSV_HEADER.len() {
        return Err(Error::<ErrorKind>::from_kind(ErrorKind::WriteZero).into());
    }
    let csv = record.csv();
    if writer.write(csv.as_bytes()).await? != csv.len() {
        return Err(Error::<ErrorKind>::from_kind(ErrorKind::WriteZero).into());
    }
    writer.finish().await?;
    fs.sync().await
}
