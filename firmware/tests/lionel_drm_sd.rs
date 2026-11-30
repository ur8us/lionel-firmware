#![cfg(feature = "drm-sd")]

use astra918_firmware::lionel_drm::{Lock, Status};
use astra918_firmware::lionel_drm_archive::{
    Asset,
    reception::{CSV_HEADER, ReceptionLog},
    sd_fs::{Disk, Sectors, append_reception, save},
};
use hadris_fat::r#async::{FatVolume, FatVolumeReadExt};
use hadris_io::{Error, ErrorKind, Result};
use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};

struct DiskImage(File);

impl Sectors for DiskImage {
    async fn read(&mut self, sector: u32, data: &mut [u8; 512]) -> Result<()> {
        self.0
            .seek(SeekFrom::Start(u64::from(sector) * 512))
            .map_err(std_err)?;
        self.0.read_exact(data).map_err(std_err)
    }
    async fn write(&mut self, sector: u32, data: &[u8; 512]) -> Result<()> {
        self.0
            .seek(SeekFrom::Start(u64::from(sector) * 512))
            .map_err(std_err)?;
        self.0.write_all(data).map_err(std_err)
    }
}

fn std_err(_: std::io::Error) -> Error {
    Error::new(ErrorKind::Other, "disk image I/O")
}

#[test]
#[ignore = "set LIONEL_TEST_FAT_IMAGE to an empty disposable FAT16/FAT32 image"]
fn archive_accepts_a_formatted_image_and_keeps_completed_files() {
    let path = std::env::var("LIONEL_TEST_FAT_IMAGE").unwrap();
    // Require a disposable regular file to protect disks from an accidental test run.
    assert!(std::fs::metadata(&path).unwrap().is_file());
    let mut device = DiskImage(
        OpenOptions::new()
            .read(true)
            .write(true)
            .open(path)
            .unwrap(),
    );
    let capacity = (device.0.metadata().unwrap().len() / 512) as u32;
    let asset = Asset {
        station: "Radio-News_012345".try_into().unwrap(),
        date: "2026-11-28".try_into().unwrap(),
        filename: "2000Z_1234abcd_gallery-slide.png".try_into().unwrap(),
        data: (0..42_087).map(|x| (x % 251) as u8).collect(),
    };
    let path = format!("/DRM/{}/{}/{}", asset.station, asset.date, asset.filename);
    futures::executor::block_on(async {
        let disk = Disk::open(&mut device, capacity).await.unwrap();
        let volume = FatVolume::open(disk).await.unwrap();
        assert!(save(&volume, &asset).await.unwrap());
        assert!(!save(&volume, &asset).await.unwrap());
        let mut log = ReceptionLog::default();
        let mut status = Status {
            lock: Lock::Locked,
            mode: 'B',
            ..Status::default()
        };
        status.digital.sdc = 1;
        for seconds in [12, 72] {
            let mut record = None;
            log.observe(&status, None, seconds, 9_570_000, |value| {
                record = Some(value);
                true
            });
            append_reception(&volume, &record.unwrap()).await.unwrap();
        }
        drop(volume);
        let disk = Disk::open(&mut device, capacity).await.unwrap();
        let volume = FatVolume::open(disk).await.unwrap();
        let entry = volume.open_path(&path).await.unwrap();
        assert_eq!(entry.len(), asset.data.len() as u64);
        let mut file = volume.read_file(&entry).unwrap();
        assert_eq!(file.read_to_vec().await.unwrap(), asset.data);
        let entry = volume
            .open_path("/DRM/Reception/undated.csv")
            .await
            .unwrap();
        let csv = volume
            .read_file(&entry)
            .unwrap()
            .read_to_vec()
            .await
            .unwrap();
        let csv = String::from_utf8(csv).unwrap();
        assert!(csv.starts_with(CSV_HEADER));
        assert_eq!(csv.lines().count(), 3);
        assert!(csv.contains(",12,lock,9570000,B"));
        assert!(csv.contains(",72,sample,9570000,B"));
    });
}
