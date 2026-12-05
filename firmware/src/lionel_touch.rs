//! AXS15231B touch protocol used by the Waveshare 3.49-inch module.
use embedded_hal_async::i2c::I2c;
use crate::lionel_ui::Screen;

pub const ADDRESS: u8 = 0x3b;
const MAX_POINTS: usize = 2;
const REPORT_BYTES: usize = 2 + 6 * MAX_POINTS;
// Waveshare requests 14 payload bytes but clocks 32 bytes before STOP.
const TRANSFER_BYTES: usize = 32;
const READ_COMMAND: [u8; 11] = [
    0xb5, 0xab, 0xa5, 0x5a, 0, 0, 0, REPORT_BYTES as u8, 0, 0, 0,
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Point {
    pub x: u16,
    pub y: u16,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Contact {
    Released,
    Lifted(Point),
    Single(Point),
    Multiple,
    Invalid,
    Expired,
    Pressed(Point),
}

impl Contact {
    pub const fn is_release(self) -> bool {
        matches!(self, Self::Released | Self::Lifted(_) | Self::Expired)
    }
}

#[derive(Clone, Copy, Eq, PartialEq)]
enum Event {
    Down,
    Up,
    Move,
}

struct Slot {
    id: u8,
    event: Event,
    point: Option<Point>,
}

fn slots(data: &[u8]) -> Option<heapless::Vec<Slot, MAX_POINTS>> {
    let count = usize::from(*data.get(1)?);
    if data[0] != 0 || count > MAX_POINTS {
        return None;
    }
    let mut slots = heapless::Vec::new();
    for bytes in data.get(2..2 + 6 * count)?.chunks_exact(6) {
        let event = match bytes[0] >> 6 {
            0 => Event::Down,
            1 => Event::Up,
            2 => Event::Move,
            _ => return None,
        };
        let long = (u16::from(bytes[0] & 0x0f) << 8) | u16::from(bytes[1]);
        let short = (u16::from(bytes[2] & 0x0f) << 8) | u16::from(bytes[3]);
        let point = (long <= 640 && short <= 172).then_some(Point {
            // Waveshare portrait uses (short, 640 - long).
            x: long.saturating_sub(1),
            y: short.min(171),
        });
        if point.is_none() && event != Event::Up {
            return None;
        }
        let _ = slots.push(Slot { id: bytes[2] >> 4, event, point });
    }
    Some(slots)
}

/// Decode the active points in a single report, without tracking a gesture.
pub fn decode(data: &[u8]) -> Contact {
    let Some(slots) = slots(data) else { return Contact::Invalid; };
    let mut active = slots.iter().filter(|slot| slot.event != Event::Up);
    match (active.next(), active.next()) {
        (Some(_), Some(_)) => Contact::Multiple,
        (Some(slot), None) if slot.event == Event::Down => Contact::Pressed(slot.point.unwrap()),
        (Some(slot), None) => Contact::Single(slot.point.unwrap()),
        _ => Contact::Released,
    }
}

/// Observed AXS busy and idle replies contain no coordinates or lift event.
pub fn no_new_report(data: &[u8]) -> bool {
    data.get(..REPORT_BYTES).is_some_and(|payload| {
        let status = payload[0];
        matches!(status, 0x16 | 0x36 | 0x76) && payload.iter().all(|&byte| byte == status)
    })
}

const LOST_CONTACT_US: u64 = 350_000;
const MULTITOUCH_REARM_US: u64 = 70_000;

// The board reports about one scan every 17 ms. A brief tap can span
// just DOWN and UP; a hold normally also produces independent MOVE scans.
const MIN_TOUCH_US: u64 = 24_000;
const CONFIRM_WINDOW_US: u64 = 120_000;
const CONTACT_RADIUS: u16 = 14;

struct PendingPress {
    id: u8,
    origin: Point,
    sample: [u8; 6],
    started: u64,
    stamp: u64,
}

/// Track an unambiguous single-finger gesture through lift.
#[derive(Default)]
pub struct SingleTouch {
    pending_press: Option<PendingPress>,
    primary: Option<(u8, Point, u64)>,
    ignored: u16,
    blocked_at: Option<u64>,
    // First hardware slot at touchdown. Confirm its identity and position on
    // an independent report before it can own a two-contact start.
    pending_primary: Option<(u8, Point, u64)>,
    rearm_at: u64,
    release_candidate: bool,
    move_candidate: Option<(u8, Point, u64)>,
    orphan_guard_until: u64,
    last_payload: Option<[u8; REPORT_BYTES]>,
    saw_idle: bool,
}

impl SingleTouch {
    pub fn active(&self) -> bool {
        self.primary.is_some() || self.blocked_at.is_some()
    }

    /// Deliver only qualified gestures to the UI (including sliders and hold
    /// actions). Preserve the original DOWN timestamp across a screen redraw.
    pub fn contacts(&mut self, data: Option<&[u8]>, edge: Option<u64>, now: u64)
        -> heapless::Vec<(u64, Contact), 2>
    {
        let event = match data {
            Some(data) => self.read(data, edge.is_some(), now),
            None => { self.read_failed(); None }
        }.or_else(|| self.expire(now));
        let mut events = heapless::Vec::new();
        let Some(event) = event else { return events; };
        let stamp = edge.unwrap_or(now);
        // Only the captured slot can confirm a new press. Compare its entire
        // sample (including the changing scan metadata), never a second slot
        // or a second IRQ for the same bytes.
        let sample = |id| -> Option<[u8; 6]> {
            let frame = data?;
            frame.get(2..2 + 6 * usize::from(*frame.get(1)?))?.chunks_exact(6)
                .find(|slot| slot[2] >> 4 == id)?.try_into().ok()
        };
        if let Contact::Pressed(origin) = event {
            let id = self.primary.unwrap().0;
            self.pending_press = sample(id).map(|sample| PendingPress {
                id, origin, sample, started: now, stamp,
            });
            return events;
        }
        if let Some(pending) = &mut self.pending_press {
            let age = now.saturating_sub(pending.started);
            let close = |p: Point| pending.origin.x.abs_diff(p.x) <= CONTACT_RADIUS
                && pending.origin.y.abs_diff(p.y) <= CONTACT_RADIUS;
            let evidence = sample(pending.id).is_some_and(|new| {
                let changed = core::mem::replace(&mut pending.sample, new) != new;
                changed && match event {
                    Contact::Single(point) => new[0] >> 6 == 2 && close(point),
                    Contact::Lifted(point) => new[0] >> 6 == 1 && close(point),
                    _ => false,
                }
            });
            if evidence && (MIN_TOUCH_US..=CONFIRM_WINDOW_US).contains(&age) {
                events.push((pending.stamp, Contact::Pressed(pending.origin))).unwrap();
                self.pending_press = None;
            } else {
                if !matches!(event, Contact::Single(_)) { self.pending_press = None; }
                return events;
            }
        }
        events.push((stamp, event)).unwrap();
        events
    }

    pub fn read(&mut self, data: &[u8], irq: bool, now: u64) -> Option<Contact> {
        if no_new_report(data) {
            self.saw_idle = true;
            return None;
        }
        let Some(slots) = slots(data) else { self.move_candidate = None; return None; };
        // The controller can return the same report until a new one is ready.
        // Compare only occupied slots, including their two sample metadata
        // bytes. Stationary fingers can produce new samples at the same XY.
        let used = 2 + 6 * slots.len();
        let mut payload = [0; REPORT_BYTES];
        payload[..used].copy_from_slice(&data[..used]);
        let changed = self.last_payload.replace(payload)
            .map_or(self.saw_idle, |last| last != payload);
        let fresh = irq || changed;
        let active = slots.iter().filter(|slot| slot.event != Event::Up).count();
        let previous_release = core::mem::take(&mut self.release_candidate);
        if active != 1 {
            self.move_candidate = None;
        }
        if self.blocked_at.is_some() {
            // The controller can omit the secondary lift. Fresh DOWN from a
            // different ID, alone for two reports, can then start a new tap.
            // When the secondary is still on the glass the recorded controller
            // traces show repeated false DOWNs from the original ID.
            let had_secondary = self.ignored != 0;
            if had_secondary && active > 1 {
                self.pending_primary = None;
            } else if had_secondary && active == 1 && changed && self.pending_primary.is_none() {
                if let Some(down) = slots.iter().find(|s| s.event == Event::Down
                    && self.ignored & (1 << s.id) == 0
                    && slots.iter().filter(|other| other.id == s.id).count() == 1)
                {
                    self.pending_primary = Some((down.id, down.point.unwrap(), now));
                }
            }
            if let Some((id, origin, started)) = self.pending_primary {
                if active == 0 || now.saturating_sub(started) > 120_000
                    || slots.iter().any(|slot| slot.id == id && slot.event == Event::Up)
                {
                    self.pending_primary = None;
                } else if changed && now.saturating_sub(started) >= 4_000
                    && slots.iter().filter(|slot| slot.id == id).count() == 1
                    && slots.iter().any(|slot| slot.id == id && slot.event == Event::Move
                        && slot.point.is_some_and(|p| origin.x.abs_diff(p.x) <= 12 && origin.y.abs_diff(p.y) <= 12))
                {
                    self.pending_primary = None;
                    self.blocked_at = None;
                    self.ignored = 0;
                    self.primary = Some((id, origin, now));
                    return Some(Contact::Pressed(origin));
                }
            }
            if active == 0 && (irq || !slots.is_empty() || previous_release) {
                self.blocked_at = None;
                self.ignored = 0;
                // Both tracked IDs have lifted. Only an unresolved multi-touch
                // start needs a quiet interval before accepting a new DOWN.
                self.rearm_at = if had_secondary { now } else { now + MULTITOUCH_REARM_US };
                self.orphan_guard_until = now + MULTITOUCH_REARM_US;
            } else if active == 0 {
                self.release_candidate = true;
            } else if fresh {
                self.blocked_at = Some(now);
            }
            return None;
        }
        // A second slot can appear halfway through a real single-finger tap.
        // Keep ownership if exactly one slot still identifies the captured finger.
        if active > 1 && !fresh { return None; }
        if active > 1 && !self.primary.is_some_and(|(id, _, _)| {
            slots.iter().filter(|slot| slot.id == id).count() == 1
        }) {
            self.pending_primary = (self.primary.is_none() && self.ignored == 0 && now >= self.rearm_at
                && slots[0].id != slots[1].id
                && slots[0].event == Event::Down)
                .then(|| (slots[0].id, slots[0].point.unwrap(), now));
            self.primary = None;
            self.blocked_at = Some(now);
            return Some(Contact::Multiple);
        }
        if self.primary.is_none() && now < self.rearm_at {
            // A contact immediately after an ambiguous lift can be the same
            // ghost point being rediscovered. Require its lift as well.
            if fresh && active != 0 {
                self.blocked_at = Some(now);
            }
            return None;
        }
        for slot in slots.iter().filter(|slot| slot.event == Event::Up) {
            self.ignored &= !(1 << slot.id);
        }
        if let Some((id, last_point, _)) = self.primary {
            let matched = slots.iter().filter(|slot| slot.id == id);
            let up = matched.clone().find(|slot| slot.event == Event::Up);
            let contact = matched.into_iter().find(|slot| slot.event != Event::Up);
            if let Some(up) = up {
                self.primary = None;
                self.orphan_guard_until = now + MULTITOUCH_REARM_US;
                for other in slots.iter().filter(|slot| slot.event != Event::Up) {
                    self.ignored |= 1 << other.id;
                }
                // Keep polling a surviving secondary slot until lift or timeout.
                // Otherwise its ID could remain on the ignore list indefinitely.
                if active != 0 { self.blocked_at = Some(now); }
                // The finger ID determines which press ends. Its final position
                // is only needed for sliders and may be absent at the edge.
                return Some(up.point.map_or(Contact::Released, Contact::Lifted));
            }
            if active == 0 {
                // The controller can end a gesture with an empty report or
                // retain only another slot's lift. Require two matching reads
                // when there was no report interrupt to vouch for the change.
                if irq || previous_release {
                    self.primary = None;
                    self.orphan_guard_until = now + MULTITOUCH_REARM_US;
                    self.ignored = 0;
                    return Some(Contact::Released);
                }
                self.release_candidate = true;
                return None;
            }
            if let Some(contact) = contact {
                // Re-reading an old DOWN/MOVE while polling must not renew a hold.
                if !changed { return None; }
                let point = if contact.event == Event::Move {
                    contact.point.unwrap()
                } else {
                    last_point
                };
                self.primary = Some((id, point, now));
                return Some(Contact::Single(point));
            }
            if !irq || slots.iter().any(|slot| slot.event == Event::Move) {
                // A report can briefly move the contact to another ID. Keep
                // the captured button, without using that point for sliders.
                return None;
            }
            // Losing the primary ID, without a lift, cancels its gesture.
            self.primary = None;
            for other in slots.iter().filter(|slot| slot.event != Event::Up) {
                self.ignored |= 1 << other.id;
            }
            self.blocked_at = Some(now);
            return Some(Contact::Invalid);
        }
        if !fresh {
            return None;
        }
        if slots.is_empty() {
            self.ignored = 0;
        }
        let slot = slots.iter().find(|slot| {
            slot.event != Event::Up && self.ignored & (1 << slot.id) == 0
                && !slots.iter().any(|other| other.id == slot.id && other.event == Event::Up)
        })?;
        let point = slot.point.unwrap();
        let recovered = slot.event == Event::Move;
        let origin = if recovered {
            if now < self.orphan_guard_until {
                self.orphan_guard_until = now + MULTITOUCH_REARM_US;
                return None;
            }
            let previous = self.move_candidate.replace((slot.id, point, now));
            let (id, first, at) = previous?;
            if id != slot.id || !(1..=60_000).contains(&now.saturating_sub(at))
                || first.x.abs_diff(point.x) > 12 || first.y.abs_diff(point.y) > 12 {
                return None;
            }
            first
        } else {
            point
        };
        self.move_candidate = None;
        self.primary = Some((slot.id, origin, now));
        Some(Contact::Pressed(origin))
    }

    /// A transport failure supplies neither position nor evidence of release.
    pub fn read_failed(&mut self) {
        self.move_candidate = None;
    }

    /// Clear an abandoned outline even if the controller lost the lift.
    pub fn expire(&mut self, now: u64) -> Option<Contact> {
        if self.blocked_at.is_some_and(|at| now.saturating_sub(at) >= LOST_CONTACT_US) {
            self.blocked_at = None;
            self.pending_primary = None;
            self.ignored = 0;
        }
        let (_, _, last) = self.primary?;
        if now.saturating_sub(last) < LOST_CONTACT_US {
            return None;
        }
        self.primary = None;
        self.orphan_guard_until = now + MULTITOUCH_REARM_US;
        // A valid no-contact poll followed by silence is evidence of a lift.
        // A bus timeout or a busy pattern by itself supplies no such evidence.
        if core::mem::take(&mut self.release_candidate) {
            self.ignored = 0;
            Some(Contact::Released)
        } else {
            Some(Contact::Expired)
        }
    }
}

/// Match the vendor's repeated start and full wire transaction.
pub async fn read_report<I: I2c>(bus: &mut I) -> Result<[u8; TRANSFER_BYTES], I::Error> {
    let mut data = [0; TRANSFER_BYTES];
    bus.write_read(ADDRESS, &READ_COMMAND, &mut data).await?;
    align_report(&mut data);
    Ok(data)
}

// A poll can start clocking idle bytes just before a fresh report arrives.
fn align_report(data: &mut [u8; TRANSFER_BYTES]) {
    let fill = data[0];
    if fill == 0 {
        // A normally aligned report carries the same checksum as a prefixed
        // one. A torn transfer must never manufacture a press or a lift.
        if data[..REPORT_BYTES].iter().copied().fold(0u8, u8::wrapping_add) != data[REPORT_BYTES] {
            data[0] = 0xff;
        }
        return;
    }
    if !matches!(fill, 0x16 | 0x36 | 0x76) { return; }
    let offset = data.iter().take_while(|&&byte| byte == fill).count();
    let Some(frame) = data.get(offset..offset + REPORT_BYTES + 1) else { return; };
    if frame[0] == 0 && frame[1] <= MAX_POINTS as u8
        && frame[..REPORT_BYTES].iter().copied().fold(0u8, u8::wrapping_add) == frame[REPORT_BYTES]
    {
        data.copy_within(offset..offset + REPORT_BYTES + 1, 0);
        data[REPORT_BYTES + 1..].fill(fill);
    }
}

pub async fn read<I: I2c>(bus: &mut I) -> Result<Contact, I::Error> {
    read_report(bus).await.map(|report| decode(&report))
}

/// Screen and rotation most recently transferred to the LCD.
#[derive(Default)]
pub struct PresentedView {
    shown: Option<(Screen, u8, u64)>,
    navigation_lift: Option<(Screen, Point, u64)>,
    home_entry: Option<(u8, u64)>,
    verify_press_at: Option<u64>,
}

impl PresentedView {
    pub fn show(&mut self, screen: Screen, rotation: u8, at: u64) {
        if self.shown.is_none_or(|(shown, view, _)| (shown, view) != (screen, rotation)) {
            let accepts_from = self.home_entry.take()
                .filter(|&(view, _)| screen == Screen::Home && view == rotation
                    && self.shown.is_some_and(|(_, old_view, _)| old_view == rotation))
                .map_or(at, |(_, entered)| entered);
            self.shown = Some((screen, rotation, accepts_from));
        }
    }

    pub fn clear(&mut self) {
        self.shown = None;
        self.navigation_lift = None;
        self.home_entry = None;
        self.verify_press_at = None;
    }

    pub fn is_current(&self, screen: Screen, rotation: u8) -> bool {
        self.shown.is_some_and(|(shown, view, _)| (shown, view) == (screen, rotation))
    }

    pub fn accepts(&self, screen: Screen, rotation: u8, pressed_at: u64) -> bool {
        self.shown.is_some_and(|(shown, view, at)| {
            (shown, view) == (screen, rotation) && pressed_at >= at
        })
    }

    pub fn navigated(&mut self, previous: Screen, next: Screen, rotation: u8, contact: Contact, at: u64) {
        self.home_entry = (next == Screen::Home).then_some((rotation, at + 1));
        self.navigation_lift = match contact {
            Contact::Lifted(point) => Some((previous, point, at)),
            _ => None,
        };
        self.verify_press_at = None;
    }

    // Give a rapid re-tap its outline. Before committing an overlapping
    // navigation key, require time for a distinct controller report. A
    // duplicate edge or a missing lift alone cannot navigate a second time.
    pub fn filter_navigation(&mut self, screen: Screen, contact: Contact, at: u64) -> Option<Contact> {
        if let Contact::Pressed(point) = contact {
            self.verify_press_at = self.is_navigation_rebound(screen, point, at).then_some(at);
        } else if let Some(down) = self.verify_press_at {
            let distinct = at.saturating_sub(down) >= 12_000;
            match contact {
                Contact::Single(_) if !distinct => return None,
                Contact::Single(_) | Contact::Lifted(_) | Contact::Released if distinct => (),
                _ => {
                    self.verify_press_at = None;
                    return Some(Contact::Invalid);
                }
            }
            self.verify_press_at = None;
        }
        Some(contact)
    }

    fn is_navigation_rebound(&self, screen: Screen, point: Point, pressed_at: u64) -> bool {
        self.navigation_lift.is_some_and(|(previous, last, lifted_at)| {
            // Repeated Back taps intentionally use the same coordinates
            // in submenus. Home changes what those coordinates mean.
            (screen == Screen::Home || previous == Screen::Home && screen == Screen::Mode)
                && pressed_at.saturating_sub(lifted_at) < 100_000
                && last.x.abs_diff(point.x) <= 12 && last.y.abs_diff(point.y) <= 12
        })
    }
}

/// Convert contact reports into one activation per complete touch.
#[derive(Default)]
pub struct Tracker {
    last: Option<Point>,
    blocked: bool,
}

impl Tracker {
    pub fn cancel(&mut self, panel: &mut crate::lionel_ui::Panel) {
        panel.cancel();
        self.last = None;
        self.blocked = true;
    }

    pub fn update(
        &mut self,
        panel: &mut crate::lionel_ui::Panel,
        contact: Contact,
        settings: crate::lionel::Settings,
    ) -> Option<crate::lionel::Settings> {
        let contact = if contact == Contact::Expired {
            if panel.recovers_unreported_lift() { Contact::Released } else { Contact::Invalid }
        } else {
            contact
        };
        let fresh = if matches!(contact, Contact::Pressed(_)) {
            // A fresh report replaces any gesture whose lift was missed.
            panel.cancel();
            self.last = None;
            self.blocked = false;
            true
        } else {
            false
        };
        let contact = match contact {
            Contact::Lifted(point) if point.x >= 640 || point.y >= 172 => Contact::Released,
            other => other,
        };
        let lift = matches!(contact, Contact::Lifted(_));
        let contact = match contact {
            Contact::Pressed(point) | Contact::Lifted(point) => Contact::Single(point),
            other => other,
        };
        let orientation = panel.display_orientation();
        let contact = match contact {
            Contact::Single(p) if p.x >= 640 || p.y >= 172 => Contact::Invalid,
            Contact::Single(p) if orientation == 2 => Contact::Single(Point {
                x: 639 - p.x,
                y: 171 - p.y,
            }),
            Contact::Single(p) if orientation == 1 || orientation == 3 => {
                let (x, y) = if orientation == 1 {
                    (p.y, 639 - p.x)
                } else {
                    (171 - p.y, p.x)
                };
                let captured = if matches!(panel.screen, Screen::Audio | Screen::Squelch) {
                    panel.captured_key()
                } else {
                    None
                };
                let logical = captured
                    .and_then(|key| crate::lionel_portrait::audio_gesture(x, y, key))
                    .or_else(|| crate::lionel_portrait::rds_af_point(panel, x, y))
                    .or_else(|| {
                        if panel.is_visual_cw() {
                            crate::lionel_cw_ui::portrait_back_point(x,y)
                        } else if panel.is_dmr_view() && y >= 548 {
                            crate::lionel_portrait::dmr_volume_point(x, y)
                        } else {
                            crate::lionel_portrait::logical_in_mode(panel.screen, x, y, settings.mode)
                        }
                    });
                match logical {
                    Some((x, y)) => Contact::Single(Point { x, y }),
                    None => Contact::Single(Point {
                        x: u16::MAX,
                        y: u16::MAX,
                    }),
                }
            }
            other => other,
        };
        match contact {
            Contact::Released | Contact::Single(_) if lift || contact == Contact::Released => {
                let point = if let Contact::Single(point) = contact { Some(point) } else { self.last };
                let candidate = if !self.blocked {
                    point.and_then(|point| panel.up(point.x, point.y, settings))
                } else {
                    None
                };
                self.last = None;
                self.blocked = false;
                candidate
            }
            Contact::Multiple | Contact::Invalid => {
                self.cancel(panel);
                None
            }
            Contact::Single(point) if !self.blocked && (fresh || self.last.is_some()) => {
                if self.last.is_none() {
                    panel.down_with_settings(point.x, point.y, &settings);
                } else {
                    panel.move_to(point.x, point.y);
                }
                self.last = Some(point);
                if point.x == u16::MAX { None } else { panel.slider_drag(point.x,settings) }
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::i2c::{ErrorKind, ErrorType, Operation};

    #[test]
    fn audio_agc_and_squelch_have_separate_buttons_in_every_orientation() {
        use crate::lionel::{AudioAgc, Mode, Settings};
        use crate::lionel_ui::{Panel, Screen};

        for orientation in 0..4 {
            let physical = |(x, y): (u16, u16)| match orientation {
                0 => Point { x, y },
                1 => Point { x: 639 - y, y: x },
                2 => Point { x: 639 - x, y: 171 - y },
                _ => Point { x: y, y: 171 - x },
            };
            let (agc, squelch) = if orientation % 2 == 0 {
                (physical((178, 120)), physical((250, 120)))
            } else {
                (physical((34, 584)), physical((115, 584)))
            };
            let mut panel = Panel::default();
            panel.orientation = orientation;
            panel.screen = Screen::Audio;
            let mut tracker = Tracker::default();
            let settings = Settings { mode: Mode::Cw, ..Settings::default() };

            let mut drag_and_release = |point, end, settings| {
                tracker.update(&mut panel, Contact::Pressed(point), settings);
                tracker.update(&mut panel, Contact::Single(end), settings);
                tracker.update(&mut panel, Contact::Lifted(end), settings)
            };
            let next = drag_and_release(agc, squelch, settings).unwrap();
            assert_eq!(next.audio_agc_mode(), AudioAgc::Slow);
            assert_eq!(next.audio_agc, [AudioAgc::Slow; 4]);
            assert!(next.squelch_is_enabled());
            let next = drag_and_release(squelch, agc, next).unwrap();
            assert!(!next.squelch_is_enabled());
            assert_eq!(next.audio_agc_mode(), AudioAgc::Slow);
            let next = drag_and_release(agc, squelch, next).unwrap();
            assert_eq!(next.audio_agc_mode(), AudioAgc::Off);
            assert_eq!(
                drag_and_release(agc, squelch, next).unwrap().audio_agc_mode(),
                AudioAgc::Fast
            );

            let fm = Settings::default();
            if orientation % 2 == 0 {
                // The full-width FM squelch button still accepts its left edge.
                assert!(!drag_and_release(agc, physical((90, 90)), fm).unwrap().squelch_is_enabled());
            } else {
                assert!(drag_and_release(agc, squelch, fm).is_none());
                assert!(!drag_and_release(squelch, agc, fm).unwrap().squelch_is_enabled());
            }
        }
    }

    fn report(slots:&[(u8,u8,u16,u16)])->[u8;32] {
        let mut raw=[0;32];raw[1]=slots.len() as u8;
        for (n,&(id,event,x,y)) in slots.iter().enumerate() {
            let offset=2+n*6;
            raw[offset]=(event<<6)|(x>>8) as u8;raw[offset+1]=x as u8;
            raw[offset+2]=(id<<4)|(y>>8) as u8;raw[offset+3]=y as u8;
        }
        raw[REPORT_BYTES] = raw[..REPORT_BYTES].iter().copied().fold(0u8, u8::wrapping_add);
        raw
    }

    #[test]
    fn short_ghost_stale_irq_and_bad_checksum_never_arm_a_control() {
        let p = (0, 0, 451, 140);
        let down = report(&[p]);
        let up = report(&[(0, 1, p.2, p.3)]);
        let mut reader = SingleTouch::default();
        for (t, raw) in [(0, down), (12_000, up), (100_000, down),
            (130_000, down), (170_000, down), (560_000, [0x36; 32])] {
            assert!(reader.contacts(Some(&raw), Some(t), t).is_empty());
        }
        let mut corrupt = down;
        corrupt[5] ^= 16;
        align_report(&mut corrupt);
        assert_eq!(decode(&corrupt), Contact::Invalid);
        assert!(reader.contacts(Some(&corrupt), Some(600_000), 600_000).is_empty());
    }

    #[test]
    fn fast_tap_and_held_slider_each_get_one_confirmed_start_and_release() {
        let mut reader = SingleTouch::default();
        let down = report(&[(0, 0, 451, 140)]);
        let lift = report(&[(0, 1, 451, 140)]);
        let held = report(&[(0, 2, 451, 140)]);
        let start = Point { x: 450, y: 140 };
        assert!(reader.contacts(Some(&down), Some(1_000), 2_000).is_empty());
        assert_eq!(reader.contacts(Some(&lift), Some(40_000), 41_000).as_slice(),
            [(1_000, Contact::Pressed(start)), (40_000, Contact::Lifted(start))]);
        assert!(reader.contacts(Some(&down), Some(100_000), 100_000).is_empty());
        assert!(reader.contacts(Some(&held), Some(108_000), 108_000).is_empty());
        assert!(reader.contacts(Some(&held), Some(130_000), 130_000).is_empty());
        let next = report(&[(0, 2, 453, 139)]);
        assert_eq!(reader.contacts(Some(&next), Some(145_000), 145_000).as_slice(),
            [(100_000, Contact::Pressed(start)), (145_000, Contact::Single(Point { x: 452, y: 139 }))]);
        let moved = report(&[(0, 2, 530, 139)]);
        assert!(matches!(reader.contacts(Some(&moved), Some(170_000), 170_000).as_slice(),
            [(_, Contact::Single(Point { x: 529, .. }))]));
        assert!(matches!(reader.contacts(Some(&lift), Some(250_000), 250_000).as_slice(),
            [(_, Contact::Lifted(_))]));
    }

    #[test]
    fn emulated_i2c_reports_reject_bad_taps_and_select_am_repeatedly() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_ui::Panel;
        use futures::executor::block_on;

        struct Controller(core::array::IntoIter<Result<[u8; 32], ErrorKind>, 9>);
        impl ErrorType for Controller {
            type Error = ErrorKind;
        }
        impl I2c for Controller {
            async fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>])
                -> Result<(), Self::Error>
            {
                assert_eq!(address, 0x3b);
                let [Operation::Write(command), Operation::Read(report)] = ops else {
                    panic!("a report requires one combined I2C transaction");
                };
                assert_eq!(*command, [0xb5, 0xab, 0xa5, 0x5a, 0, 0, 0, 14, 0, 0, 0]);
                assert_eq!(report.len(), 32);
                report.copy_from_slice(&self.0.next().unwrap()?);
                Ok(())
            }
        }

        for _ in 0..20 {
            let mut controller = Controller([
                Ok(report(&[(0, 0, 63, 149)])),
                Ok([0x76; 32]),
                Ok(report(&[(0, 1, 62, 153)])),
                Ok(report(&[(1, 2, 556, 59)])), // orphan contact in CW
                Ok(report(&[(1, 0, 243, 147)])), // fresh down on AM
                Err(ErrorKind::Bus),
                Ok(report(&[(1, 1, 604, 49)])), // lift over CW still selects AM
                Ok(report(&[(0, 2, 242, 147)])), // orphan motion cannot start a tap
                Ok(report(&[(0, 1, 240, 135)])),
            ].into_iter());
            let mut sensor = SingleTouch::default();
            let mut panel = Panel::default();
            let mut tracker = Tracker::default();
            let mut settings = Settings { mode: Mode::Usb, ..Settings::default() };
            let mut applied = 0;
            for n in 0..9 {
                let Ok(packet) = block_on(read_report(&mut controller)) else { continue; };
                if let Some(event) = sensor.read(&packet, true, n * 24_000)
                    && let Some(next) = tracker.update(&mut panel, event, settings)
                {
                    settings = next;
                    applied += 1;
                }
            }
            assert!(controller.0.next().is_none());
            assert_eq!(applied, 1);
            assert_eq!(settings.mode, Mode::Am);
            assert_eq!(panel.screen, Screen::Home);
        }
    }

    #[test]
    fn captured_finger_can_lift_without_a_reported_position() {
        let mut sensor = SingleTouch::default();
        let mut panel = crate::lionel_ui::Panel::default();
        panel.screen = Screen::Mode;
        let mut tracker = Tracker::default();
        let settings = crate::lionel::Settings::default();
        let down = sensor.read(&report(&[(0, 0, 556, 59)]), true, 0).unwrap();
        assert!(tracker.update(&mut panel, down, settings).is_none());
        let up = sensor.read(&report(&[(0, 1, 4095, 4095)]), true, 40_000).unwrap();
        assert_eq!(up, Contact::Released);
        assert_eq!(tracker.update(&mut panel, up, settings).unwrap().mode, crate::lionel::Mode::Cw);
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(panel.screen, Screen::Home);
    }

    #[test]
    fn lift_on_another_id_finishes_the_original_tap_once() {
        use crate::lionel::Settings;
        use crate::lionel_ui::{Panel, Screen};
        let mut sensor = SingleTouch::default();
        let mut panel = Panel::default();
        let mut tracker = Tracker::default();
        let settings = Settings::default();
        let down = report(&[(0, 0, 451, 140)]);
        tracker.update(&mut panel, sensor.read(&down, true, 0).unwrap(), settings);
        let frame = panel.pressed_bounds();
        assert!(frame.is_some());
        // The controller briefly renumbers the point while the same finger
        // moves over another button, then reports that slot as lifted.
        assert_eq!(sensor.read(&report(&[(1, 2, 551, 140)]), true, 24_000), None);
        assert_eq!(panel.pressed_bounds(), frame);
        let lift = report(&[(1, 1, 551, 140)]);
        tracker.update(&mut panel, sensor.read(&lift, true, 48_000).unwrap(), settings);
        assert_eq!(panel.screen, Screen::Audio);
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(sensor.read(&lift, true, 56_000), None);
    }

    #[test]
    fn only_confirmed_idle_polls_can_recover_a_missed_lift_interrupt() {
        let mut sensor = SingleTouch::default();
        let down = report(&[(0, 0, 451, 140)]);
        let move_on_same_finger = report(&[(0, 2, 451, 140)]);
        let idle = report(&[]);
        assert!(matches!(sensor.read(&down, true, 0), Some(Contact::Pressed(_))));
        assert_eq!(sensor.read(&idle, false, 24_000), None);
        assert!(matches!(sensor.read(&move_on_same_finger, true, 40_000), Some(Contact::Single(_))));
        assert_eq!(sensor.read(&idle, false, 64_000), None);
        assert_eq!(sensor.read(&idle, false, 88_000), Some(Contact::Released));
        assert_eq!(sensor.read(&idle, false, 112_000), None);
    }

    #[test]
    fn a_jump_inside_cw_leaves_the_pressed_choice_captured() {
        let mut panel = crate::lionel_ui::Panel::default();
        panel.screen = Screen::Mode;
        let mut tracker = Tracker::default();
        let settings = crate::lionel::Settings::default();
        let origin = Point { x: 555, y: 59 };
        for event in [
            Contact::Pressed(origin),
            Contact::Single(Point { x: 603, y: 49 }),
        ] {
            assert!(tracker.update(&mut panel, event, settings).is_none());
        }
        assert_eq!(
            tracker.update(&mut panel, Contact::Lifted(origin), settings).unwrap().mode,
            crate::lionel::Mode::Cw
        );
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(panel.screen, Screen::Home);
    }

    #[test]
    fn dragging_to_a_different_digit_enters_only_the_pressed_digit() {
        use crate::lionel_ui::{Panel,Screen};
        let settings=crate::lionel::Settings::default();let mut panel=Panel::default();panel.screen=Screen::Frequency;
        let mut tracker=Tracker::default();
        tracker.update(&mut panel,Contact::Pressed(Point{x:160,y:130}),settings);
        let pressed = panel.pressed_bounds().unwrap();
        tracker.update(&mut panel,Contact::Single(Point{x:245,y:130}),settings);
        assert_eq!(panel.pressed_bounds(), Some(pressed));
        tracker.update(&mut panel,Contact::Released,settings);
        assert_eq!(panel.entry(),"2");
        tracker.update(&mut panel,Contact::Pressed(Point{x:245,y:130}),settings);
        tracker.update(&mut panel,Contact::Released,settings);
        assert_eq!(panel.entry(),"24");
    }

    #[test]
    fn primary_lift_preserves_its_coordinates_and_secondary_finger_cannot_take_over() {
        let mut reader = SingleTouch::default();
        let down = report(&[(1, 0, 400, 107)]);
        assert_eq!(reader.read(&down, true, 0), Some(Contact::Pressed(Point { x: 399, y: 107 })));
        let movement = report(&[(1, 2, 401, 108)]);
        assert_eq!(reader.read(&movement, true, 50_000), Some(Contact::Single(Point { x: 400, y: 108 })));
        let lift = report(&[(1, 1, 402, 109), (0, 2, 557, 61)]);
        assert_eq!(reader.read(&lift, true, 80_000), Some(Contact::Lifted(Point { x: 401, y: 109 })));
        assert_eq!(reader.read(&report(&[(0, 0, 557, 61)]), true, 90_000), None);
        assert_eq!(reader.read(&report(&[(0, 1, 557, 61)]), true, 100_000), None);
        assert_eq!(reader.read(&report(&[(0, 0, 557, 61)]), true, 180_000),
            Some(Contact::Pressed(Point { x: 556, y: 61 })));
    }

    #[test]
    fn back_tap_with_a_transient_second_down_is_captured_once() {
        use crate::lionel_ui::{Panel, Screen};
        // Three consecutive physical reports from the missed Back tap on 2 December.
        let both = [0,2,2,0x2d,0,0x3b,0x2e,0x2f,1,0xff,0x10,0x40,0x2f,0x30];
        let first = [0,2,0x82,0x2d,0,0x3b,0x30,0x31,0x41,0xff,0x10,0x40,0x31,0x32];
        let sole = [0,1,0x82,0x2d,0,0x3b,0x32,0x33,0xff,0xff,0xff,0xff,0xff,0xff];
        let mut reader = SingleTouch::default();
        let mut tracker = Tracker::default();
        let mut panel = Panel::default();
        panel.screen = Screen::Mode;
        panel.orientation = 2;
        let settings = crate::lionel::Settings::default();
        for (t, raw, expected) in [(0, both, Some(Contact::Multiple)),
            (17_000, first, Some(Contact::Pressed(Point { x: 556, y: 59 }))),
            (33_000, sole, Some(Contact::Single(Point { x: 556, y: 59 })))] {
            let event = reader.read(&raw, true, t);
            assert_eq!(event, expected);
            if let Some(event) = event { tracker.update(&mut panel, event, settings); }
        }
        assert_eq!(panel.screen, Screen::Mode); // The primary is still held.
        let up = report(&[(0,1,557,59),(1,2,490,63)]);
        tracker.update(&mut panel, reader.read(&up, true, 534_000).unwrap(), settings);
        assert_eq!(panel.screen, Screen::Home);
        assert_eq!(reader.read(&report(&[(1,2,490,63)]), true, 551_000), None);
    }

    #[test]
    fn prefixed_touch_reports_require_the_entire_payload_and_checksum() {
        let payload = [0,1,0x82,0x2d,0,0x3b,0x32,0x33,0xff,0xff,0xff,0xff,0xff,0xff,0x4a];
        for offset in [1, 7, 16, 17] {
            let mut raw = [0x36; 32];
            raw[offset..offset+payload.len()].copy_from_slice(&payload);
            let mut bad = raw;
            bad[offset+14] ^= 1;
            align_report(&mut bad);
            assert_eq!(decode(&bad), Contact::Invalid);
            align_report(&mut raw);
            assert_eq!(&raw[..15], &payload);
        }
    }

    #[test]
    fn physical_two_point_rebound_cannot_open_mode() {
        let mut reader = SingleTouch::default();
        let mode = (0, 0, 557, 57);
        let stray = (1, 2, 502, 65);
        let lift_mode = (0, 1, 557, 57);
        let lift_stray = (1, 1, 502, 65);
        assert_eq!(reader.read(&report(&[mode, stray]), true, 0), Some(Contact::Multiple));
        assert_eq!(reader.read(&report(&[lift_mode, lift_stray]), true, 534_000), None);
        assert_eq!(reader.read(&report(&[mode, (1, 0, 502, 65)]), true, 550_000), Some(Contact::Multiple));
        assert_eq!(reader.read(&report(&[lift_mode, lift_stray]), true, 579_000), None);
        assert_eq!(reader.read(&report(&[mode]), true, 598_000), None);
        assert_eq!(reader.read(&report(&[lift_mode]), true, 718_000), None);
        assert_eq!(reader.read(&report(&[mode]), true, 820_000),
            Some(Contact::Pressed(Point { x: 556, y: 57 })));
    }

    #[test]
    fn a_second_finger_cannot_cancel_or_retarget_a_captured_button() {
        let mut reader = SingleTouch::default();
        let down = report(&[(0, 0, 557, 57)]);
        assert!(matches!(reader.read(&down, true, 0), Some(Contact::Pressed(_))));
        let overlap = report(&[(0, 2, 557, 57), (1, 0, 502, 65)]);
        assert_eq!(reader.read(&overlap, true, 20_000), Some(Contact::Single(Point { x: 556, y: 57 })));
        assert_eq!(reader.read(&report(&[(0, 1, 557, 57), (1, 2, 502, 65)]), true, 81_000),
            Some(Contact::Lifted(Point { x: 556, y: 57 })));
        assert_eq!(reader.read(&report(&[(1, 1, 502, 65)]), true, 98_000), None);
        assert!(matches!(reader.read(&down, true, 200_000), Some(Contact::Pressed(_))));
    }

    #[test]
    fn only_fresh_down_starts_a_gesture_and_duplicate_down_keeps_its_position() {
        let mut reader = SingleTouch::default();
        let down = report(&[(0, 0, 451, 140)]);
        let point = Point { x: 450, y: 140 };
        assert_eq!(reader.read(&down, false, 0), None);
        assert_eq!(reader.read(&report(&[(0, 2, 451, 140)]), true, 10_000), None);
        assert_eq!(reader.read(&down, true, 20_000), Some(Contact::Pressed(point)));
        assert_eq!(reader.read(&report(&[(0, 0, 561, 141)]), true, 35_000),
            Some(Contact::Single(point)));
        assert_eq!(reader.read(&report(&[(0, 1, 451, 140)]), false, 50_000),
            Some(Contact::Lifted(point)));
        assert_eq!(reader.read(&report(&[(0, 2, 451, 140)]), true, 60_000), None);
        assert_eq!(reader.read(&report(&[(0, 1, 451, 140)]), true, 70_000), None);
        assert_eq!(reader.read(&down, true, 80_000), Some(Contact::Pressed(point)));
    }

    #[test]
    fn idle_and_busy_replies_cannot_click_and_lost_contact_recovers() {
        let mut reader = SingleTouch::default();
        let down = report(&[(0, 0, 451, 140)]);
        let point = Point { x: 450, y: 140 };
        assert_eq!(reader.read(&down, true, 0), Some(Contact::Pressed(point)));
        for (now, fill) in [(55_000, 0x76), (125_000, 0x16), (250_000, 0x36)] {
            let reply = [fill; 32];
            assert!(no_new_report(&reply));
            assert_eq!(reader.read(&reply, false, now), None);
            assert_eq!(reader.expire(now), None);
        }
        assert_eq!(reader.expire(350_000), Some(Contact::Expired));
        assert_eq!(reader.read(&down, false, 360_000), None);
        assert_eq!(reader.read(&down, true, 400_000), Some(Contact::Pressed(point)));
        assert_eq!(reader.read(&report(&[]), false, 430_000), None);
        assert_eq!(reader.read(&report(&[]), true, 440_000), Some(Contact::Released));
    }

    #[test]
    fn empty_poll_finishes_audio_tap_after_bus_delay_or_silence() {
        use crate::lionel_ui::Panel;
        for confirm in [false, true] {
            let mut reader = SingleTouch::default();
            let mut tracker = Tracker::default();
            let mut panel = Panel::default();
            let settings = crate::lionel::Settings::default();
            let press = reader.read(&report(&[(0, 0, 451, 140)]), true, 0).unwrap();
            tracker.update(&mut panel, press, settings);
            assert!(panel.pressed_bounds().is_some());
            assert_eq!(reader.read(&report(&[]), false, 24_000), None);
            let lift = if confirm {
                reader.read(&report(&[]), false, 150_000)
            } else {
                reader.expire(350_000)
            };
            assert_eq!(lift, Some(Contact::Released));
            tracker.update(&mut panel, lift.unwrap(), settings);
            assert_eq!(panel.screen, Screen::Audio);
            assert_eq!(reader.read(&report(&[(0, 1, 451, 140)]), true, 400_000), None);
        }
    }

    #[test]
    fn polling_alone_opens_audio_once_even_with_a_stale_down_and_trailing_noise() {
        let mut reader = SingleTouch::default();
        let mut panel = crate::lionel_ui::Panel::default();
        let mut tracker = Tracker::default();
        let settings = crate::lionel::Settings::default();
        let mut down = report(&[(0, 0, 451, 140)]);
        let up = report(&[(0, 1, 451, 140)]);
        let mut events = heapless::Vec::<Contact, 5>::new();
        assert_eq!(reader.read(&[0x36; 32], false, 0), None);
        for (i, packet) in [down, down, {
            down[9] = 87; // unused second slot
            down
        }, up, up].iter().enumerate() {
            if let Some(event) = reader.read(packet, false, (1 + i as u64) * 16_000) {
                tracker.update(&mut panel, event, settings);
                events.push(event).unwrap();
            }
        }
        let point = Point { x: 450, y: 140 };
        assert_eq!(events.as_slice(), [Contact::Pressed(point), Contact::Lifted(point)]);
        assert_eq!(panel.screen, Screen::Audio);
    }

    #[test]
    fn two_polled_empty_reports_clear_a_multitouch_block_before_the_next_tap() {
        let mut reader = SingleTouch::default();
        assert_eq!(reader.read(&report(&[(0, 0, 400, 40), (1, 0, 420, 42)]), true, 0),
            Some(Contact::Multiple));
        assert_eq!(reader.read(&report(&[]), false, 16_000), None);
        assert_eq!(reader.read(&report(&[]), false, 32_000), None);
        assert!(!reader.active());
        assert!(matches!(reader.read(&report(&[(0, 0, 451, 140)]), false, 112_000),
            Some(Contact::Pressed(_))));
    }

    #[test]
    fn lost_down_requires_two_fresh_consistent_moves_and_cannot_reopen_after_lift() {
        let mut reader = SingleTouch::default();
        let movement = report(&[(0, 2, 451, 140)]);
        assert_eq!(reader.read(&movement, true, 0), None);
        assert_eq!(reader.read(&movement, false, 10_000), None);
        let point = Point { x: 450, y: 140 };
        assert_eq!(reader.read(&movement, true, 20_000), Some(Contact::Pressed(point)));
        assert_eq!(reader.read(&report(&[(0, 1, 451, 140)]), true, 40_000), Some(Contact::Lifted(point)));
        for stamp in [50_000, 75_000, 100_000] {
            assert_eq!(reader.read(&movement, true, stamp), None);
        }
    }

    #[test]
    fn stale_polls_cannot_sustain_a_hold_or_turn_busy_replies_into_a_lift() {
        let mut reader = SingleTouch::default();
        let down = report(&[(0, 0, 451, 140)]);
        let movement = report(&[(0, 2, 451, 140)]);
        assert!(matches!(reader.read(&down, true, 0), Some(Contact::Pressed(_))));
        assert!(matches!(reader.read(&movement, true, 20_000), Some(Contact::Single(_))));
        for stamp in [50_000, 150_000, 250_000] {
            assert_eq!(reader.read(&movement, false, stamp), None);
        }
        for stamp in [290_000, 315_000] {
            assert_eq!(reader.read(&[0x36; 32], false, stamp), None);
        }
        assert_eq!(reader.expire(370_000), Some(Contact::Expired));
        assert_eq!(reader.expire(400_000), None);
    }

    #[test]
    fn waveshare_lift_report_decodes_to_its_actual_position() {
        // Captured from the vendor's running 01-LCD demo, including its trailing bytes.
        let up = [
            0x00, 0x01, 0x41, 0xf2, 0x10, 0x46, 0x25, 0x26,
            0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xcf, 0x36,
            0x36, 0x36, 0x36, 0x36, 0x36, 0x36, 0x36, 0x36,
            0x36, 0x36, 0x36, 0x36, 0x36, 0x36, 0x36, 0x36,
        ];
        let mut reader = SingleTouch::default();
        let mut down = up;
        down[2] &= 0x3f;
        assert_eq!(reader.read(&down, true, 0), Some(Contact::Pressed(Point { x: 497, y: 70 })));
        assert_eq!(reader.read(&up, true, 60_000), Some(Contact::Lifted(Point { x: 497, y: 70 })));
    }

    #[test]
    fn hardware_lift_outside_activates_the_original_button() {
        use crate::lionel_ui::{Panel, Screen};

        let settings = crate::lionel::Settings::default();
        let mut panel = Panel::default();
        let mut tracker = Tracker::default();
        let audio = Point { x: 450, y: 140 };
        let outside = Point { x: 550, y: 140 };
        tracker.update(&mut panel, Contact::Pressed(audio), settings);
        tracker.update(&mut panel, Contact::Lifted(outside), settings);
        assert_eq!(panel.screen, Screen::Audio);

        panel.screen = Screen::Home;
        tracker.update(&mut panel, Contact::Pressed(audio), settings);
        tracker.update(&mut panel, Contact::Single(outside), settings);
        tracker.update(&mut panel, Contact::Lifted(audio), settings);
        assert_eq!(panel.screen, Screen::Audio);
    }

    #[test]
    fn portrait_decoder_back_accepts_a_tap_near_the_edge_and_release_drift() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_decoder::DecoderKind;
        use crate::lionel_ui::Panel;

        let settings = Settings { mode: Mode::Usb, ..Settings::default() };
        for orientation in [1, 3] {
            for (kind, parent) in [(DecoderKind::Ft8, Screen::Decoders),
                (DecoderKind::Ft4, Screen::DecodersMore), (DecoderKind::Wspr, Screen::DecodersMore)]
            {
                let physical = |x, y| if orientation == 1 {
                    Point { x: 639 - y, y: x }
                } else {
                    Point { x: y, y: 171 - x }
                };
                let mut panel = Panel::default();
                panel.screen = Screen::DecoderHistory;
                panel.orientation = orientation;
                panel.decoder = Some(kind);
                let mut tracker = Tracker::default();
                // The mode heading is still outside the Back target.
                tracker.update(&mut panel, Contact::Pressed(physical(66, 84)), settings);
                tracker.update(&mut panel, Contact::Released, settings);
                assert_eq!(panel.screen, Screen::DecoderHistory);
                // A point reported just below the previous button is inside
                // the new one, and a lift outside still ends this press.
                tracker.update(&mut panel, Contact::Pressed(physical(66, 58)), settings);
                tracker.update(&mut panel, Contact::Lifted(physical(67, 75)), settings);
                assert_eq!(panel.screen, parent, "{kind:?}, orientation {orientation}");
            }
        }
    }

    #[test]
    fn a_touch_only_starts_on_the_screen_and_rotation_already_visible() {
        let mut shown = PresentedView::default();
        shown.show(Screen::Home, 0, 20);
        assert!(shown.accepts(Screen::Home, 0, 21));
        assert!(!shown.accepts(Screen::Mode, 0, 21));
        shown.show(Screen::Mode, 0, 60);
        assert!(!shown.accepts(Screen::Mode, 0, 59));
        shown.show(Screen::Mode, 0, 80); // repaint the press outline
        assert!(shown.accepts(Screen::Mode, 0, 70));
        shown.show(Screen::Mode, 1, 95);
        assert!(!shown.accepts(Screen::Mode, 1, 94));
        assert!(!shown.accepts(Screen::Mode, 0, 99));
        assert!(shown.accepts(Screen::Mode, 1, 99));
        shown.clear();
        assert!(!shown.accepts(Screen::Mode, 1, 99));
    }

    #[test]
    fn a_navigation_rebound_does_not_block_a_tap_on_another_button() {
        let mut shown = PresentedView::default();
        shown.navigated(Screen::Home, Screen::Mode, 0, Contact::Lifted(Point { x: 555, y: 57 }), 1_000_000);
        assert!(shown.is_navigation_rebound(Screen::Mode, Point { x: 556, y: 59 }, 1_063_000));
        assert!(!shown.is_navigation_rebound(Screen::Mode, Point { x: 502, y: 65 }, 1_063_000));
        assert!(!shown.is_navigation_rebound(Screen::Mode, Point { x: 556, y: 59 }, 1_101_000));
        assert!(!shown.is_navigation_rebound(Screen::More, Point { x: 556, y: 59 }, 1_063_000));
        shown.navigated(Screen::Settings, Screen::More, 0, Contact::Lifted(Point { x: 555, y: 57 }), 1_000_000);
        assert!(!shown.is_navigation_rebound(Screen::More, Point { x: 556, y: 59 }, 1_063_000));
    }

    #[test]
    fn recorded_finger_taps_navigate_once_despite_seconds_of_secondary_reports() {
        use crate::{lionel::Settings, lionel_ui::Panel};
        for (trace, start, target) in [
            (include_str!("../tests/data/axs15231b-back.txt"), Screen::Mode, Screen::Home),
            (include_str!("../tests/data/axs15231b-mode.txt"), Screen::Home, Screen::Mode),
        ] {
            let mut reader = SingleTouch::default();
            let mut tracker = Tracker::default();
            let mut panel = Panel::default();
            panel.orientation = 2;
            panel.screen = start;
            let mut shown = PresentedView::default();
            shown.show(start, 2, 0);
            let mut previous = Contact::Released;
            let mut changes = heapless::Vec::<(u64, Screen), 8>::new();
            for line in trace.lines() {
                // Capture time in us, report IRQ, 32 wire bytes with trailing
                // 0x36 idle bytes elided. Replay the vendor alignment step too.
                let mut fields = line.split_whitespace();
                let t = fields.next().unwrap().parse::<u64>().unwrap();
                let irq = fields.next() == Some("1");
                let hex = fields.next().unwrap();
                let mut raw = [0x36; TRANSFER_BYTES];
                if hex != "-" {
                    for (n, byte) in hex.as_bytes().chunks_exact(2).enumerate() {
                        raw[n] = u8::from_str_radix(core::str::from_utf8(byte).unwrap(), 16).unwrap();
                    }
                }
                align_report(&mut raw);
                for (stamp, event) in reader.contacts(Some(&raw), irq.then_some(t), t) {
                    if event == previous && !matches!(event, Contact::Pressed(_)) { continue; }
                    previous = event;
                    let old = panel.screen;
                    if matches!(event, Contact::Pressed(_)) && !shown.accepts(old, 2, stamp) {
                        tracker.cancel(&mut panel);
                        continue;
                    }
                    let Some(event) = shown.filter_navigation(old, event, stamp) else { continue; };
                    assert!(tracker.update(&mut panel, event, Settings::default()).is_none(),
                        "a single navigation tap made a settings edit at {t} us");
                    if panel.screen != old {
                        assert!(event.is_release(), "navigated while held at {t} us");
                        changes.push((t, panel.screen)).unwrap();
                        shown.navigated(old, panel.screen, 2, event, t);
                        shown.show(panel.screen, 2, t + 35_000);
                    }
                }
            }
            if start == Screen::Home {
                // The Mode recording ends with both fingers still active. The
                // outline should already be visible but navigation awaits lift.
                assert!(changes.is_empty());
                assert!(panel.pressed_bounds().is_some());
                let up = report(&[(0,1,572,47), (1,2,512,62)]);
                let events = reader.contacts(Some(&up), Some(2_520_000), 2_520_000);
                assert_eq!(events.len(), 1);
                tracker.update(&mut panel, events[0].1, Settings::default());
            } else {
                assert_eq!(changes.as_slice(), [(550_313, Screen::Home)]);
            }
            assert_eq!(panel.screen, target);
        }
    }

    #[test]
    fn back_then_mode_at_the_same_spot_during_home_redraw() {
        use crate::{lionel::Settings, lionel_ui::Panel};
        for rotation in 0..4 {
            let native = |portrait_y| match rotation {
                0 => Point { x: 55, y: 137 },
                1 => Point { x: 639 - portrait_y, y: 82 },
                2 => Point { x: 584, y: 34 },
                _ => Point { x: portrait_y, y: 89 },
            };
            let back = native(25);
            let at = native(310);
            for gap in [1, 5_000, 17_000, 35_000, 63_000, 105_000] {
                for up in [Contact::Released, Contact::Lifted(at)] {
                    let mut view = PresentedView::default();
                    let mut panel = Panel::default();
                    panel.screen = Screen::Audio;
                    panel.orientation = rotation;
                    let mut tracker = Tracker::default();
                    let settings = Settings::default();
                    view.show(Screen::Audio, rotation, 1);
                    tracker.update(&mut panel, Contact::Pressed(back), settings);
                    tracker.update(&mut panel, Contact::Lifted(back), settings);
                    assert_eq!(panel.screen, Screen::Home);
                    view.navigated(Screen::Audio, Screen::Home, rotation, Contact::Lifted(back), 50_000);
                    assert!(!view.accepts(Screen::Home, rotation, 50_000 + gap));
                    view.show(Screen::Home, rotation, 85_000);
                    assert!(!view.accepts(Screen::Home, rotation, 50_000));
                    let down_at = 50_000 + gap;
                    assert!(view.accepts(Screen::Home, rotation, down_at));
                    for (dt, contact) in [(0, Contact::Pressed(at)), (25_000, up)] {
                        let event = view.filter_navigation(Screen::Home, contact, down_at + dt).unwrap();
                        tracker.update(&mut panel, event, settings);
                    }
                    assert_eq!(panel.screen, Screen::Mode, "gap={gap} up={up:?}");
                }
            }
        }
        let mut view = PresentedView::default();
        let p = Point { x: 55, y: 137 };
        view.show(Screen::Mode, 0, 1);
        view.navigated(Screen::Mode, Screen::Home, 0, Contact::Lifted(p), 2);
        view.show(Screen::Home, 1, 100);
        assert!(!view.accepts(Screen::Home, 1, 35));
    }

    #[test]
    fn overlapping_navigation_rejects_an_echo_or_expired_press() {
        let p = Point { x: 55, y: 137 };
        for end in [Contact::Lifted(p), Contact::Released, Contact::Expired] {
            let mut view = PresentedView::default();
            view.navigated(Screen::Audio, Screen::Home, 0, Contact::Lifted(p), 100_000);
            assert_eq!(view.filter_navigation(Screen::Home, Contact::Pressed(p), 120_000),
                Some(Contact::Pressed(p)));
            assert_eq!(view.filter_navigation(Screen::Home, Contact::Single(p), 121_000), None);
            let delay = if end == Contact::Expired { 350_000 } else { 2_000 };
            assert_eq!(view.filter_navigation(Screen::Home, end, 120_000 + delay), Some(Contact::Invalid));
        }
    }

    #[test]
    fn new_back_then_mode_contact_works_with_a_persistent_secondary_id() {
        let mut sensor = SingleTouch::default();
        let p = Point { x: 55, y: 137 };
        let down = (0, 0, 56, 137);
        let held = (0, 2, 56, 137);
        let up = (0, 1, 56, 137);
        let other = (1, 2, 430, 50);
        assert_eq!(sensor.read(&report(&[down]), true, 0), Some(Contact::Pressed(p)));
        assert_eq!(sensor.read(&report(&[up, other]), true, 32_000), Some(Contact::Lifted(p)));
        for i in 1..=90 {
            assert_eq!(sensor.read(&report(&[other]), true, 32_000 + 16_000 * i), None);
        }
        assert_eq!(sensor.read(&report(&[other, down]), true, 1_500_000), None);
        assert_eq!(sensor.read(&report(&[other, held]), true, 1_516_000), None);
        // No secondary UP arrives. A genuine fresh DOWN appears on its own.
        assert_eq!(sensor.read(&report(&[down]), true, 1_520_000), None);
        assert_eq!(sensor.read(&report(&[held]), true, 1_536_000), Some(Contact::Pressed(p)));
        assert_eq!(sensor.read(&report(&[up, other]), true, 1_548_000), Some(Contact::Lifted(p)));
        assert_eq!(sensor.read(&report(&[(1, 1, 430, 50)]), true, 1_564_000), None);
        // Immediately tapping again after both identified fingers have lifted.
        assert_eq!(sensor.read(&report(&[down, other]), true, 1_580_000), Some(Contact::Multiple));
        assert_eq!(sensor.read(&report(&[held, other]), true, 1_596_000), Some(Contact::Pressed(p)));
    }

    #[test]
    fn am_at_the_visible_button_center_selects_am_in_each_rotation() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_ui::Panel;
        for (view, x, y) in [(0,213,129), (1,304,85), (2,426,42), (3,335,86)] {
            let mut panel = Panel::default();
            panel.orientation = view;
            panel.screen = Screen::Mode;
            let settings = Settings { rotation: (view + 1) % 4, ..Settings::default() };
            let mut tracker = Tracker::default();
            tracker.update(&mut panel, Contact::Pressed(Point { x, y }), settings);
            let next = tracker.update(&mut panel, Contact::Lifted(Point { x: x + 2, y }), settings);
            assert_eq!(next.unwrap().mode, Mode::Am, "view {view}");
            assert_eq!(panel.screen, Screen::Home);
        }
    }

    #[test]
    fn a_large_jump_at_lift_still_commits_the_pressed_mode() {
        use crate::lionel_ui::Panel;
        let mut panel = Panel::default();
        panel.screen = Screen::Mode;
        let settings = crate::lionel::Settings::default();
        let mut tracker = Tracker::default();
        tracker.update(&mut panel, Contact::Pressed(Point { x: 555, y: 59 }), settings);
        let next = tracker.update(&mut panel, Contact::Lifted(Point { x: 603, y: 49 }), settings);
        assert_eq!(next.unwrap().mode, crate::lionel::Mode::Cw);
        assert_eq!(panel.screen, Screen::Home);
        assert!(panel.pressed_bounds().is_none());
    }

    #[test]
    fn portrait_audio_drags_hold_the_slider_and_back_accepts_small_lift_drift() {
        use crate::lionel::Settings;
        use crate::lionel_ui::{Panel, Screen};
        for rotation in [1, 3] {
            let mut settings = Settings { rotation, ..Settings::default() };
            let mut panel = Panel::default();
            panel.orientation = rotation;
            panel.screen = Screen::Audio;
            let mut tracker = Tracker::default();
            let point = |x, y| if rotation == 1 { Point { x: 639-y, y: x } }
                else { Point { x: y, y: 171-x } };

            tracker.update(&mut panel, Contact::Single(point(90, 21)), settings);
            tracker.update(&mut panel, Contact::Released, settings);
            assert_eq!(panel.screen, Screen::Audio); // queued motion cannot start Back
            for y in [200, 515, 320, 154] {
                let next = tracker.update(&mut panel, Contact::Pressed(point(34, 250)), settings);
                settings = next.unwrap_or(settings);
                let next = tracker.update(&mut panel, Contact::Single(point(66, y)), settings);
                settings = next.unwrap_or(settings);
                tracker.update(&mut panel, Contact::Released, settings);
            }
            assert_eq!(settings.volume, 100);
            tracker.update(&mut panel, Contact::Pressed(point(90, 46)), settings);
            tracker.update(&mut panel, Contact::Single(point(90, 56)), settings);
            tracker.update(&mut panel, Contact::Released, settings);
            assert_eq!(panel.screen, Screen::Home);

            panel.screen = Screen::Audio;
            tracker.update(&mut panel, Contact::Pressed(point(90, 46)), settings);
            tracker.update(&mut panel, Contact::Single(point(90, 95)), settings);
            tracker.update(&mut panel, Contact::Released, settings);
            assert_eq!(panel.screen, Screen::Home);
        }
    }

    #[test]
    fn mode_highlights_only_the_captured_button_and_opens_on_release() {
        use crate::lionel_ui::{Panel, Screen};
        let settings = crate::lionel::Settings::default();
        let mut panel = Panel::default();
        let mut tracker = Tracker::default();
        let mode = Point { x: 60, y: 140 };
        let step = Point { x: 180, y: 140 };

        assert_eq!(tracker.update(&mut panel, Contact::Pressed(mode), settings), None);
        assert_eq!(panel.screen, Screen::Home);
        let outline = panel.pressed_bounds();
        assert!(outline.is_some());
        tracker.update(&mut panel, Contact::Single(step), settings);
        assert_eq!(panel.pressed_bounds(), outline);
        assert_eq!(tracker.update(&mut panel, Contact::Released, settings), None);
        assert_eq!(panel.screen, Screen::Mode);

        panel.screen = Screen::Home;
        tracker.update(&mut panel, Contact::Pressed(mode), settings);
        tracker.update(&mut panel, Contact::Single(step), settings);
        tracker.update(&mut panel, Contact::Single(mode), settings);
        assert_eq!(panel.pressed_bounds(), outline);
        tracker.update(&mut panel, Contact::Released, settings);
        assert_eq!(panel.screen, Screen::Mode);
        assert!(panel.pressed_bounds().is_none());
        tracker.update(&mut panel, Contact::Released, settings);
        assert_eq!(panel.screen, Screen::Mode);
    }

    #[test]
    fn short_audio_press_and_back_activate_on_release() {
        use crate::lionel_ui::{Panel,Screen};
        let settings=crate::lionel::Settings::default(); let mut p=Panel::default(); let mut t=Tracker::default();
        t.update(&mut p,Contact::Pressed(Point{x:450,y:140}),settings);
        assert_eq!(p.screen,Screen::Home);
        assert!(p.audio_held());
        t.update(&mut p,Contact::Released,settings);
        assert_eq!(p.screen,Screen::Audio);
        t.update(&mut p,Contact::Pressed(Point{x:50,y:140}),settings);
        assert_eq!(p.screen,Screen::Audio);
        t.update(&mut p,Contact::Released,settings);
        assert_eq!(p.screen,Screen::Home);
        t.update(&mut p,Contact::Pressed(Point{x:550,y:140}),settings);
        assert_eq!(p.screen,Screen::Home);
        t.update(&mut p,Contact::Released,settings);
        assert_eq!(p.screen,Screen::More);
    }

    #[test]
    fn cancelling_long_audio_hold_does_not_open_the_volume_menu_on_lift() {
        use crate::lionel_ui::{Panel,Screen};
        let settings=crate::lionel::Settings::default();
        let mut panel=Panel::default(); let mut tracker=Tracker::default();
        tracker.update(&mut panel,Contact::Pressed(Point{x:450,y:140}),settings);
        assert!(panel.audio_held()); tracker.cancel(&mut panel);
        tracker.update(&mut panel,Contact::Released,settings);
        assert_eq!(panel.screen,Screen::Home);
        tracker.update(&mut panel,Contact::Pressed(Point{x:550,y:140}),settings);
        tracker.update(&mut panel,Contact::Released,settings);
        assert_eq!(panel.screen,Screen::More);
    }

    #[test]
    fn captured_active_plus_retained_lift_report_remains_a_single_finger() {
        let words = [0x2b820200u32, 0x4a493c00, 0x4010f941, 0x369d4b4a,
            0x36363636, 0x36363636, 0x36363636, 0x36363636];
        let mut raw = [0u8; 32];
        for (out, word) in raw.chunks_exact_mut(4).zip(words) { out.copy_from_slice(&word.to_le_bytes()); }
        assert_eq!(decode(&raw), Contact::Single(Point { x: 554, y: 60 }));
        // The contact can move to the second slot; all slots lifted means up.
        raw[2] = 0x42; raw[8] = 0x81;
        assert_eq!(decode(&raw), Contact::Single(Point { x: 504, y: 64 }));
        raw[8] = 0x41;
        assert_eq!(decode(&raw), Contact::Released);
    }
    #[test]
    fn stale_lift_slots_do_not_cancel_menu_navigation() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_ui::{Panel, Screen};
        let settings = Settings { mode: Mode::Usb, ..Settings::default() };
        let mut panel = Panel::default(); let mut tracker = Tracker::default();
        // More at logical 560,140, plus a lifted second point.
        let mut raw = [0u8; 32]; raw[1] = 2;
        raw[2] = 0x02; raw[3] = 0x31; raw[5] = 140; raw[8] = 0x40;
        tracker.update(&mut panel, decode(&raw), settings);
        raw[2] = 0x42;
        tracker.update(&mut panel, decode(&raw), settings);
        assert_eq!(panel.screen, Screen::More);
        raw[2] = 0x01; raw[3] = 0x5f; raw[5] = 40;
        tracker.update(&mut panel, decode(&raw), settings);
        raw[2] = 0x41;
        tracker.update(&mut panel, decode(&raw), settings);
        assert_eq!(panel.screen, Screen::Decoders);
    }

    #[test]
    fn controller_busy_pattern_is_not_a_touch_or_release() {
        assert_eq!(decode(&[0x16; 32]), Contact::Invalid);
        assert_eq!(decode(&[0xff; 32]), Contact::Invalid);
    }

    #[test]
    fn retained_lift_report_releases_the_captured_key_and_allows_the_next_tap() {
        use crate::lionel::{Mode, Settings};
        use crate::lionel_ui::{Panel, Screen};
        let settings = Settings {
            mode: Mode::Usb,
            ..Settings::default()
        };
        let mut panel = Panel::default();
        let mut tracker = Tracker::default();
        // MORE, raw long axis 551 and short axis 140.
        let mut raw = [0; 32];
        raw[1] = 1;
        raw[2] = 2;
        raw[3] = 39;
        raw[5] = 140;
        tracker.update(&mut panel, decode(&raw), settings);
        assert_eq!(panel.screen, Screen::Home);
        assert!(panel.pressed_bounds().is_some());
        raw[2] |= 0x40; // Point count stays one after lift.
        assert_eq!(decode(&raw), Contact::Released);
        tracker.update(&mut panel, decode(&raw), settings);
        assert_eq!(panel.screen, Screen::More);
        assert!(panel.pressed_bounds().is_none());
        // Decoders key on the More page, with a fresh down event.
        raw[2] = 0x01;
        raw[3] = 95;
        raw[5] = 40;
        tracker.update(&mut panel, decode(&raw), settings);
        raw[2] = 0x41;
        tracker.update(&mut panel, decode(&raw), settings);
        assert_eq!(panel.screen, Screen::Decoders);
    }

    #[test]
    fn coordinates_release_and_multitouch_are_distinct() {
        let mut raw = [0; 32];
        assert_eq!(decode(&raw), Contact::Released);
        raw[1] = 1;
        raw[3] = 1;
        assert_eq!(decode(&raw), Contact::Pressed(Point { x: 0, y: 0 }));
        raw[2] = 0x02;
        raw[3] = 0x80;
        raw[5] = 171;
        assert_eq!(decode(&raw), Contact::Pressed(Point { x: 639, y: 171 }));
        raw[2] = 0x0f;
        raw[3] = 0xff;
        raw[4] = 0x0f;
        raw[5] = 0xff;
        assert_eq!(decode(&raw), Contact::Invalid);
        raw[2] = 0; raw[3] = 1; raw[4] = 0; raw[5] = 0;
        raw[1] = 2;
        assert_eq!(decode(&raw), Contact::Multiple);
    }

    #[test]
    fn rotated_touch_hits_the_same_logical_tuning_button() {
        let settings = crate::lionel::Settings {
            rotation: 2,
            ..Default::default()
        };
        let mut panel = crate::lionel_ui::Panel::default();
        panel.orientation = 2;
        let mut tracker = Tracker::default();
        // Physical (39, 131) maps to logical (600, 40), the tune-up key.
        assert_eq!(
            tracker.update(
                &mut panel,
                Contact::Pressed(Point { x: 39, y: 131 }),
                settings
            ),
            None
        );
        let next = tracker
            .update(&mut panel, Contact::Released, settings)
            .unwrap();
        assert_eq!(next.frequency, settings.frequency + settings.tuning_step());
    }

    #[test]
    fn quarter_turns_map_portrait_buttons_to_tuning_and_menus() {
        for (rotation, physical) in [(1, Point { x: 459, y: 120 }), (3, Point { x: 180, y: 51 })] {
            let s = crate::lionel::Settings {
                rotation,
                ..Default::default()
            };
            let mut panel = crate::lionel_ui::Panel::default();
            panel.orientation = rotation;
            let mut tracker = Tracker::default();
            assert_eq!(
                tracker.update(&mut panel, Contact::Pressed(physical), s),
                None
            );
            let next = tracker.update(&mut panel, Contact::Released, s).unwrap();
            assert_eq!(next.frequency, s.frequency + s.tuning_step());
        }
    }

    #[test]
    fn invalid_coordinates_cancel_the_press_until_release() {
        use crate::lionel::Settings;
        let mut panel = crate::lionel_ui::Panel::default();
        let mut tracker = Tracker::default();
        let settings = Settings::default();
        let tune = Contact::Single(Point { x: 600, y: 40 });
        let press = Contact::Pressed(Point { x: 600, y: 40 });
        assert_eq!(tracker.update(&mut panel, press, settings), None);
        assert_eq!(tracker.update(&mut panel, Contact::Invalid, settings), None);
        assert_eq!(tracker.update(&mut panel, tune, settings), None);
        assert_eq!(
            tracker.update(&mut panel, Contact::Released, settings),
            None
        );
        assert_eq!(tracker.update(&mut panel, press, settings), None);
        assert!(
            tracker
                .update(&mut panel, Contact::Released, settings)
                .is_some()
        );
    }

    #[test]
    fn drag_feedback_tracks_captured_key_and_release_activates_only_that_key() {
        let mut panel = crate::lionel_ui::Panel::default();
        let mut tracker = Tracker::default();
        let settings = crate::lionel::Settings::default();
        let up = Contact::Single(Point { x: 600, y: 40 });
        let down = Contact::Single(Point { x: 470, y: 40 });
        let press = Contact::Pressed(Point { x: 600, y: 40 });
        tracker.update(&mut panel, press, settings);
        let bounds = panel.pressed_bounds().expect("pressed key has feedback");
        tracker.update(&mut panel, down, settings);
        assert_eq!(panel.pressed_bounds(), Some(bounds));
        tracker.update(&mut panel, up, settings);
        assert_eq!(panel.pressed_bounds(), Some(bounds));
        assert_eq!(
            tracker
                .update(&mut panel, Contact::Released, settings)
                .unwrap()
                .frequency,
            settings.frequency + settings.tuning_step()
        );
        assert_eq!(panel.pressed_bounds(), None);

        tracker.update(&mut panel, press, settings);
        tracker.update(&mut panel, down, settings);
        assert_eq!(
            tracker.update(&mut panel, Contact::Released, settings).unwrap().frequency,
            settings.frequency + settings.tuning_step()
        );
        assert_eq!(panel.pressed_bounds(), None);
    }

    #[test]
    fn multitouch_cancels_until_all_fingers_are_released() {
        use crate::lionel::Settings;
        let mut panel = crate::lionel_ui::Panel::default();
        let mut tracker = Tracker::default();
        let settings = Settings::default();
        let point = Contact::Single(Point { x: 600, y: 40 });
        let press = Contact::Pressed(Point { x: 600, y: 40 });
        assert_eq!(tracker.update(&mut panel, press, settings), None);
        assert_eq!(
            tracker.update(&mut panel, Contact::Multiple, settings),
            None
        );
        assert_eq!(tracker.update(&mut panel, point, settings), None);
        assert_eq!(
            tracker.update(&mut panel, Contact::Released, settings),
            None
        );
        assert_eq!(tracker.update(&mut panel, press, settings), None);
        let result = tracker
            .update(&mut panel, Contact::Released, settings)
            .unwrap();
        assert_eq!(
            result.frequency,
            settings.frequency + settings.tuning_step()
        );
    }
}
