//! Low-rate DRM reception records, produced independently of file extraction.
use super::Stamp;
use crate::lionel_drm::{Lock, Status};
use core::fmt::Write;
use decdrm_embedded_core::mux::sdc::civil_from_mjd;
use heapless::String;

pub const CSV_HEADER: &str = "broadcast_utc,uptime_s,event,frequency_hz,mode,service_id,service,snr_db,mer_db,fac,sdc,msc,audio_playing\r\n";

#[derive(Clone, Copy, PartialEq, Eq)]
enum Event {
    Lock,
    Sample,
    Lost,
}

#[derive(Clone)]
pub struct Record {
    event: Event,
    stamp: Option<Stamp>,
    seconds: u64,
    frequency: u32,
    mode: char,
    station_id: Option<u32>,
    label: String<24>,
    snr: Option<i16>,
    mer: Option<i16>,
    counts: [u32; 3],
    audio: bool,
}

impl Record {
    pub fn filename(&self) -> String<18> {
        let mut name = String::new();
        if let Some(time) = self.stamp {
            let (year, month, day) = civil_from_mjd(time.mjd);
            let _ = write!(name, "{year:04}-{month:02}-{day:02}.csv");
        } else {
            let _ = name.push_str("undated.csv");
        }
        name
    }

    pub fn csv(&self) -> String<224> {
        let mut row = String::new();
        if let Some(time) = self.stamp {
            let (year, month, day) = civil_from_mjd(time.mjd);
            let _ = write!(
                row,
                "{year:04}-{month:02}-{day:02}T{:02}:{:02}Z",
                time.hour, time.minute
            );
        }
        let event = match self.event {
            Event::Lock => "lock",
            Event::Sample => "sample",
            Event::Lost => "lost",
        };
        let _ = write!(
            row,
            ",{},{event},{},{},",
            self.seconds, self.frequency, self.mode
        );
        if let Some(id) = self.station_id {
            let _ = write!(row, "{id:06X}");
        }
        let _ = row.push_str(",\"");
        // Service labels originate on air. Keep CSV fields literal in spreadsheets.
        if self.label.trim_start().starts_with(['=', '+', '-', '@']) {
            let _ = row.push('\'');
        }
        for ch in self.label.chars() {
            match ch {
                '"' => {
                    let _ = row.push_str("\"\"");
                }
                '\r' | '\n' | '\t' => {
                    let _ = row.push(' ');
                }
                other => {
                    let _ = row.push(other);
                }
            }
        }
        let _ = row.push('"');
        for metric in [self.snr, self.mer] {
            let _ = row.push(',');
            if let Some(db) = metric {
                let _ = write!(row, "{db}");
            }
        }
        let [fac, sdc, msc] = self.counts;
        let _ = write!(row, ",{fac},{sdc},{msc},{}\r\n", u8::from(self.audio));
        row
    }
}

#[derive(Default)]
pub struct ReceptionLog {
    previous: Option<Record>,
    loss_since: Option<u64>,
}

impl ReceptionLog {
    pub fn observe(
        &mut self,
        status: &Status,
        stamp: Option<Stamp>,
        seconds: u64,
        frequency: u32,
        mut submit: impl FnMut(Record) -> bool,
    ) {
        let locked = status.lock == Lock::Locked && status.digital.sdc != 0;
        if locked {
            self.loss_since = None;
        }
        let previous = self.previous.as_ref();
        let service = status
            .services
            .iter()
            .find(|s| Some(s.id) == status.selected)
            .or_else(|| status.services.first());
        let identity = service.and_then(|s| s.service_id);
        let label = service.map(|s| &s.label);
        let event = match (locked, previous) {
            (false, Some(p)) if p.event != Event::Lost => {
                let loss_since = *self.loss_since.get_or_insert(seconds);
                if seconds.saturating_sub(loss_since) < 2 {
                    return;
                }
                Event::Lost
            }
            (false, _) => return,
            (true, Some(p))
                if p.event != Event::Lost
                    && p.station_id == identity
                    && label.map_or("", |s| s.as_str()) == p.label.as_str() =>
            {
                if seconds.saturating_sub(p.seconds) < 60 {
                    return;
                }
                Event::Sample
            }
            (true, _) => Event::Lock,
        };
        let mut record = Record {
            event,
            stamp,
            seconds,
            frequency,
            mode: status.mode,
            station_id: identity,
            label: label.cloned().unwrap_or_default(),
            snr: status.snr_db,
            mer: status.mer_db,
            counts: [status.digital.fac, status.digital.sdc, status.digital.msc],
            audio: status.audio,
        };
        if event == Event::Lost
            && let Some(old) = previous
        {
            record.mode = old.mode;
            record.station_id = old.station_id;
            record.label = old.label.clone();
        }
        if submit(record.clone()) {
            self.previous = Some(record);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lionel_drm::Service;
    use decdrm_embedded_core::mux::sdc::TimeAndDate;

    #[test]
    fn records_lock_periodic_samples_and_single_loss_with_safe_csv() {
        let mut log = ReceptionLog::default();
        let mut status = Status {
            lock: Lock::Locked,
            mode: 'B',
            selected: Some(0),
            ..Status::default()
        };
        status.digital.sdc = 2;
        status.snr_db = Some(18);
        let _ = status.services.push(Service {
            label: "=Radio \"test\"".try_into().unwrap(),
            service_id: Some(0x42),
            ..Service::default()
        });
        let stamp = Stamp::from_sdc(&TimeAndDate::from_utc(2026, 11, 22, 18, 32));
        let mut records = alloc::vec::Vec::new();
        assert!(log.previous.is_none());
        log.observe(&status, stamp, 0, 9_570_000, |_| false);
        for seconds in [1, 25, 61] {
            log.observe(&status, stamp, seconds, 9_570_000, |row| {
                records.push(row);
                true
            });
        }
        status.lock = Lock::Searching;
        for seconds in [65, 68] {
            log.observe(&status, None, seconds, 9_570_000, |row| {
                records.push(row);
                true
            });
        }
        assert_eq!(records.len(), 3);
        assert_eq!(records[0].filename().as_str(), "2026-11-22.csv");
        assert!(
            records[0]
                .csv()
                .contains(",lock,9570000,B,000042,\"'=Radio \"\"test\"\"\",18,")
        );
        assert!(records[1].csv().contains(",sample,"));
        assert_eq!(records[2].filename().as_str(), "undated.csv");
        assert!(records[2].csv().contains(",lost,9570000,B,000042,"));
    }
}
