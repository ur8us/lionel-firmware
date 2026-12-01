//! Mirror one complete LCD redraw to USB CAT without reserving a framebuffer.
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, with_timeout};

static SEQUENCE: AtomicU32 = AtomicU32::new(0);
static ACTIVE: AtomicU32 = AtomicU32::new(0);
static REQUEST: AtomicU32 = AtomicU32::new(0);
static PACKETS: Channel<CriticalSectionRawMutex, Packet, 1> = Channel::new();

struct Packet {
    bytes: heapless::Vec<u8, 61>,
    last: bool,
}

struct Session;
impl Drop for Session {
    fn drop(&mut self) {
        ACTIVE.store(0, Ordering::Release);
        REQUEST.store(0, Ordering::Release);
        PACKETS.clear();
    }
}

pub fn pending() -> bool {
    REQUEST.load(Ordering::Acquire) != 0
}

pub async fn stream<'d>(cdc: &mut super::CdcAcmClass<'d, super::UsbDriver<'d>>) -> bool {
    let _session = Session;
    // Zero denotes a redraw that does not need mirroring.
    let id = SEQUENCE.fetch_add(1, Ordering::Relaxed) % u32::MAX + 1;
    ACTIVE.store(id, Ordering::Release);
    REQUEST.store(id, Ordering::Release);
    let epoch = super::CAT_EPOCH.load(Ordering::Acquire);
    loop {
        let Ok(packet) = with_timeout(Duration::from_secs(3), PACKETS.receive()).await else {
            return false;
        };
        if epoch != super::CAT_EPOCH.load(Ordering::Acquire)
            || !matches!(
                with_timeout(Duration::from_millis(500), cdc.write_packet(&packet.bytes)).await,
                Ok(Ok(()))
            )
        {
            return false;
        }
        if packet.last {
            return true;
        }
    }
}

async fn send(id: u32, bytes: &[u8], last: bool) -> bool {
    use core::{future::poll_fn, task::Poll};
    // USB can cancel a session while the display task is waiting for space.
    poll_fn(|cx| {
        critical_section::with(|_| {
            if ACTIVE.load(Ordering::Acquire) != id {
                return Poll::Ready(false);
            }
            if PACKETS.poll_ready_to_send(cx).is_pending() {
                return Poll::Pending;
            }
            let packet = Packet {
                bytes: heapless::Vec::from_slice(bytes).unwrap(),
                last,
            };
            Poll::Ready(PACKETS.try_send(packet).is_ok())
        })
    })
    .await
}

pub async fn begin(orientation: u8) -> u32 {
    let id = REQUEST.swap(0, Ordering::AcqRel);
    if id != 0 {
        let mut header = *b"ZZSC10;";
        header[5] += orientation;
        if send(id, &header, false).await {
            return id;
        }
    }
    0
}

pub async fn pixels(id: u32, mut data: &[u8]) {
    if id == 0 {
        return;
    }
    // Packet length followed by (run minus one, RGB565 high, RGB565 low).
    // LCD input is always whole pixels, in native panel row order.
    let mut packet = [0; 61];
    while !data.is_empty() && ACTIVE.load(Ordering::Acquire) == id {
        let mut end = 1;
        while end < packet.len() && !data.is_empty() {
            let (hi, lo) = (data[0], data[1]);
            let mut run = 1usize;
            while run < 256 && 2 * run < data.len() && data[2 * run..2 * run + 2] == [hi, lo] {
                run += 1;
            }
            packet[end..end + 3].copy_from_slice(&[(run - 1) as u8, hi, lo]);
            data = &data[2 * run..];
            end += 3;
        }
        packet[0] = (end - 1) as u8;
        if !send(id, &packet[..end], false).await {
            return;
        }
    }
}

pub async fn finish(id: u32, ok: bool) {
    if id != 0 {
        send(id, if ok { b"\0;" } else { b"\0!" }, true).await;
    }
}
