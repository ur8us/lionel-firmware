//! Automatic DRM detection with a bounded dwell and temporary RF tuning.
use super::{DECODER_COMMAND, PendingUi, UiCompletion, UiRequest, post_ui_request};
use alloc::vec::Vec;
use astra918_firmware::{
    lionel_drm_schedule::{Band, MAX_SD_STATIONS, ROWS, ScanHit, ScanState},
    lionel_ui::Panel,
};
use core::sync::atomic::Ordering;
use embassy_time::{Duration, Instant};

#[derive(Clone, Copy)]
enum Phase {
    Next,
    Tuning,
    Listening { command: u32, deadline: Instant },
    Restore,
    Restoring,
    Complete,
    Failed,
}

pub(super) struct Scan {
    spots: Vec<ScanHit>,
    hits: Vec<ScanHit>,
    index: usize,
    phase: Phase,
    time_valid: bool,
}

impl Scan {
    pub fn start(panel: &Panel) -> Option<Self> {
        let band = panel.drm_scan_band;
        // Schedule rows and favorites share the spot list. A frequency with
        // several scheduled broadcasters needs only one tuner visit.
        let mut spots = super::lionel_drm_runtime::psram_vec(MAX_SD_STATIONS + 8)?;
        for favorite in panel.drm_favorites().filter(|row| !row.vhf && band.includes(row.hz)) {
            if !spots.iter().any(|old: &ScanHit| old.hz == favorite.hz) {
                spots.push(ScanHit::new(favorite.hz, favorite.name()));
            }
        }
        let now = panel.drm_schedule_time();
        if let Some((minute, weekday)) = now {
            for entry in panel.drm_schedule_entries(Band::All)
                .filter(|row| band.includes(row.hz) && row.scheduled_at(minute, weekday))
            {
                if !spots.iter().any(|old| old.hz == entry.hz) {
                    spots.push(ScanHit::new(entry.hz, entry.name));
                }
            }
        }
        let hits = super::lionel_drm_runtime::psram_vec(spots.len())?;
        defmt::info!("DRM {} scan spots={} UTC={}", band.label(), spots.len(), now.is_some());
        let phase = if spots.is_empty() { Phase::Complete } else { Phase::Next };
        Some(Self { spots, hits, index: 0, phase, time_valid: now.is_some() })
    }

    pub fn finished(&self) -> bool {
        matches!(self.phase, Phase::Complete | Phase::Failed)
    }

    pub fn completed(&mut self, accepted: bool) {
        match self.phase {
            Phase::Tuning if accepted => self.phase = Phase::Listening {
                command: DECODER_COMMAND.load(Ordering::Acquire),
                deadline: Instant::now() + Duration::from_secs(5),
            },
            Phase::Tuning => self.advance(),
            Phase::Restoring => self.phase = if accepted { Phase::Complete } else { Phase::Failed },
            _ => {}
        }
    }

    fn advance(&mut self) {
        self.index += 1;
        self.phase = if self.index == self.spots.len() { Phase::Restore } else { Phase::Next };
    }

    pub fn update(&mut self, panel: &mut Panel, pending: &mut PendingUi, allow_tune: bool, visible: bool) -> bool {
        if (!visible || panel.drm_scan_pick_pending())
            && matches!(self.phase, Phase::Next | Phase::Listening { .. })
        {
            self.phase = Phase::Restore;
        }
        match self.phase {
            Phase::Next if allow_tune => {
                let spot = &self.spots[self.index];
                if post_ui_request(pending, UiRequest::DrmScan(Some(spot.hz)), UiCompletion::DrmScan) {
                    self.phase = Phase::Tuning;
                }
            }
            Phase::Listening { command, deadline } => {
                if let Some((generation, status)) = super::lionel_drm_runtime::REPORT.try_take()
                    && generation == command && status.digital.fac != 0 && status.digital.sdc != 0
                {
                    let spot = &self.spots[self.index];
                    let service = status.audio_services().next().or_else(|| status.services.first());
                    let name = service.map(|service| service.label.as_str())
                        .filter(|name| !name.is_empty() && !name.starts_with("Service "))
                        .unwrap_or(&spot.name);
                    defmt::info!("DRM scan found hz={} name={}", spot.hz, name);
                    self.hits.push(ScanHit::new(spot.hz, name));
                    self.advance();
                } else if Instant::now() >= deadline {
                    self.advance();
                }
            }
            Phase::Restore => {
                if post_ui_request(pending, UiRequest::DrmScan(None), UiCompletion::DrmScan) {
                    self.phase = Phase::Restoring;
                }
            }
            _ => {}
        }
        if !visible { return false; }
        let found = self.hits.len() as u16;
        let state = match self.phase {
            Phase::Complete => ScanState::Complete { found, time_valid: self.time_valid },
            Phase::Failed => ScanState::Failed,
            _ => ScanState::Checking {
                hz: self.spots.get(self.index).or_else(|| self.spots.last()).map_or(0, |row| row.hz),
                position: (self.index + 1).min(self.spots.len()) as u16,
                total: self.spots.len() as u16,
            },
        };
        let from = panel.drm_scan_page().0 * ROWS;
        let rows = &self.hits[from.min(self.hits.len())..];
        let rows = &rows[..rows.len().min(ROWS)];
        let changed = panel.drm_scan_state != state || panel.drm_scan_found != found
            || panel.drm_scan_hits.as_slice() != rows;
        if changed {
            panel.drm_scan_state = state;
            panel.drm_scan_found = found;
            panel.drm_scan_hits.clear();
            let _ = panel.drm_scan_hits.extend_from_slice(rows);
        }
        changed
    }
}
