//! Switches USB to an exclusive, writable microSD disk.
use crate::{Irqs, lionel_msc, lionel_sd, lionel_usb_identity};
use astra918_firmware::lionel_ui::UsbDriveStatus;
use core::{future::Future, pin::pin, sync::atomic::{AtomicBool, Ordering}};
use embassy_futures::select::{Either, select};
use embassy_rp::{Peri, peripherals::USB, usb};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};
use embassy_time::Timer;
use embassy_usb::{Builder, Config};

pub static REQUESTED: AtomicBool = AtomicBool::new(false);
pub static USB_MODE: Watch<CriticalSectionRawMutex, bool, 1> = Watch::new_with(false);
static USB_BUSY: AtomicBool = AtomicBool::new(false);
static EJECTED: AtomicBool = AtomicBool::new(false);

pub fn start() {
    EJECTED.store(false, Ordering::Release);
    lionel_sd::begin_export();
    USB_MODE.sender().send(true);
}

pub async fn stop() {
    USB_MODE.sender().send(false);
    while USB_BUSY.load(Ordering::Acquire) {
        Timer::after_millis(5).await;
    }
    lionel_sd::end_export().await;
    EJECTED.store(false, Ordering::Release);
}

pub fn status() -> UsbDriveStatus {
    let (sectors, missing) = lionel_sd::export_media();
    if EJECTED.load(Ordering::Acquire) { UsbDriveStatus::Ejected }
    else if missing { UsbDriveStatus::NoCard }
    else if sectors != 0 { UsbDriveStatus::Shared }
    else { UsbDriveStatus::Preparing }
}

pub async fn serve(peripheral: Peri<'_, USB>, serial: Option<&str>, stop: impl Future<Output = bool>) {
    USB_BUSY.store(true, Ordering::Release);
    let mut stop = pin!(stop);
    let probe = async {
        loop {
            let (sectors, missing) = lionel_sd::export_media();
            if sectors != 0 || missing { return sectors; }
            Timer::after_millis(10).await;
        }
    };
    if let Either::Second(sectors) = select(stop.as_mut(), probe).await {
        if sectors == 0 {
            stop.await;
        } else if serve_disk(peripheral, serial, sectors, stop.as_mut()).await {
            EJECTED.store(true, Ordering::Release);
            stop.await;
        }
    }
    USB_BUSY.store(false, Ordering::Release);
}

// Returns true when the host ejected the medium and the menu still owns it.
async fn serve_disk(peripheral: Peri<'_, USB>, serial: Option<&str>, sectors: u32,
    stop: impl Future<Output = bool>,
) -> bool {
    use lionel_msc::{USB_CLASS_MSC, device::{MscClass, State}};

    let driver = usb::Driver::new(peripheral, Irqs);
    let (vid, pid) = (lionel_usb_identity::VID, lionel_usb_identity::PID);
    let mut config = Config::new(vid, if (vid, pid) == (0xc0de, 0x091a) { 0x091b } else { pid });
    config.device_class = USB_CLASS_MSC;
    config.device_sub_class = 0;
    config.device_protocol = 0;
    config.composite_with_iads = false;
    config.manufacturer = Some("Lionel receiver");
    config.product = Some("Lionel SD Drive");
    let mut disk_serial = heapless::String::<24>::new();
    if let Some(serial) = serial {
        let _ = disk_serial.push_str(serial);
        let _ = disk_serial.push_str("-SD");
        config.serial_number = Some(disk_serial.as_str());
    }
    let (mut config_buf, mut bos, mut control) = ([0; 128], [0; 32], [0; 64]);
    let mut state = State::new();
    let mut builder = Builder::new(driver, config, &mut config_buf, &mut bos, &mut [], &mut control);
    let mut identity = lionel_msc::device::Config::new()
        .vendor_id("Lionel").product_id("microSD Drive").product_revision_level("1.0");
    if let Some(serial) = serial { identity.set_serial_number(serial); }
    let mut class = MscClass::new(&mut builder, &mut state, identity);
    let mut device = builder.build();
    let mut disk = lionel_sd::ExportDisk(sectors);
    let mut buffer = [0; 1024];
    let disk_session = async {
        class.run(&mut disk, &mut buffer).await;
        // Allow the host to read the final status packet before detach.
        Timer::after_millis(30).await;
    };
    let ejected = matches!(select(stop, select(device.run(), disk_session)).await,
        Either::Second(Either::Second(())));
    crate::detach_usb(&mut device).await;
    ejected
}
