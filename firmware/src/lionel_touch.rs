//! AXS15231B touch protocol used by the Waveshare 3.49-inch module.
use embedded_hal_async::i2c::I2c;
use crate::lionel_ui::Screen;

pub const ADDRESS: u8 = 0x3b;
const MAX_POINTS: usize = 2;
const REPORT_BYTES: usize = 2 + 6 * MAX_POINTS;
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
    Pressed(Point),
}

impl Contact {
    pub const fn is_release(self) -> bool {
        matches!(self, Self::Released | Self::Lifted(_))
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

/// The controller reports used by the reset-only diagnostic screen.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct TouchTest {
    pub down: Option<Point>,
    pub up: Option<Point>,
    pub contacts: u8,
    pub down_count: u32,
    pub up_count: u32,
}

impl TouchTest {
    pub fn observe(&mut self, report: &[u8]) {
        let Some(slots) = slots(report) else { return; };
        self.contacts = 0;
        for slot in slots {
            self.contacts += u8::from(slot.event != Event::Up);
            match slot.event {
                Event::Down => {
                    self.down = slot.point;
                    self.down_count = self.down_count.saturating_add(1);
                }
                Event::Up => {
                    self.up = slot.point;
                    self.up_count = self.up_count.saturating_add(1);
                }
                Event::Move => {}
            }
        }
    }
}

/// Convert controller coordinates to the displayed orientation.
pub fn display_point(point: Point, orientation: u8) -> Point {
    match orientation {
        1 => Point { x: point.y, y: 639 - point.x },
        2 => Point { x: 639 - point.x, y: 171 - point.y },
        3 => Point { x: 171 - point.y, y: point.x },
        _ => point,
    }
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
    data.first().is_some_and(|&status| {
        matches!(status, 0x16 | 0x36 | 0x76) && data.iter().all(|&byte| byte == status)
    })
}

const LOST_CONTACT_US: u64 = 350_000;
const MULTITOUCH_REARM_US: u64 = 70_000;

/// Track an unambiguous single-finger gesture through lift.
#[derive(Default)]
pub struct SingleTouch {
    primary: Option<(u8, Point, u64)>,
    ignored: u16,
    blocked_at: Option<u64>,
    rearm_at: u64,
}

impl SingleTouch {
    pub fn active(&self) -> bool {
        self.primary.is_some() || self.blocked_at.is_some()
    }

    pub fn read(&mut self, data: &[u8], irq: bool, now: u64) -> Option<Contact> {
        let Some(slots) = slots(data) else { return None; };
        let active = slots.iter().filter(|slot| slot.event != Event::Up).count();
        if self.blocked_at.is_some() {
            if active == 0 && (irq || !slots.is_empty()) {
                self.blocked_at = None;
                self.ignored = 0;
                self.rearm_at = now + MULTITOUCH_REARM_US;
            } else if active != 0 && irq {
                self.blocked_at = Some(now);
            }
            return None;
        }
        if active > 1 {
            self.primary = None;
            self.blocked_at = Some(now);
            return Some(Contact::Multiple);
        }
        if self.primary.is_none() && now < self.rearm_at {
            // A contact immediately after an ambiguous lift can be the same
            // ghost point being rediscovered. Require its lift as well.
            if irq && active != 0 {
                self.blocked_at = Some(now);
            }
            return None;
        }
        if slots.is_empty() {
            if irq {
                self.ignored = 0;
                return self.primary.take().map(|_| Contact::Released);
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
                for other in slots.iter().filter(|slot| slot.event != Event::Up) {
                    self.ignored |= 1 << other.id;
                }
                // A release belongs to the captured finger. Use its final
                // coordinates, so a missed motion sample cannot select a key.
                return Some(up.point.map_or(Contact::Invalid, Contact::Lifted));
            }
            if let Some(contact) = contact {
                let point = if irq && contact.event == Event::Move {
                    contact.point.unwrap()
                } else {
                    last_point
                };
                self.primary = Some((id, point, now));
                return Some(Contact::Single(point));
            }
            if !irq {
                return None;
            }
            // Losing the primary ID, without a lift, cancels its gesture.
            self.primary = None;
            for other in slots.iter().filter(|slot| slot.event != Event::Up) {
                self.ignored |= 1 << other.id;
            }
            return Some(Contact::Invalid);
        }
        if !irq {
            return None;
        }
        let down = slots.iter().find(|slot| {
            slot.event == Event::Down && self.ignored & (1 << slot.id) == 0
                && !slots.iter().any(|other| other.id == slot.id && other.event == Event::Up)
        })?;
        let point = down.point.unwrap();
        self.primary = Some((down.id, point, now));
        Some(Contact::Pressed(point))
    }

    /// Clear an abandoned outline even if the controller lost the lift.
    pub fn expire(&mut self, now: u64) -> Option<Contact> {
        if self.blocked_at.is_some_and(|at| now.saturating_sub(at) >= LOST_CONTACT_US) {
            self.blocked_at = None;
            self.ignored = 0;
        }
        let (_, _, last) = self.primary?;
        if now.saturating_sub(last) < LOST_CONTACT_US {
            return None;
        }
        self.primary = None;
        Some(Contact::Invalid)
    }
}

/// Use the vendor's repeated start and clock exactly the requested report.
pub async fn read_report<I: I2c>(bus: &mut I) -> Result<[u8; REPORT_BYTES], I::Error> {
    let mut data = [0; REPORT_BYTES];
    bus.write_read(ADDRESS, &READ_COMMAND, &mut data).await?;
    Ok(data)
}

pub async fn read<I: I2c>(bus: &mut I) -> Result<Contact, I::Error> {
    read_report(bus).await.map(|report| decode(&report))
}

/// Screen and rotation most recently transferred to the LCD.
#[derive(Default)]
pub struct PresentedView {
    shown: Option<(Screen, u8, u64)>,
    navigation_lift: Option<(Screen, Point, u64)>,
}

impl PresentedView {
    pub fn show(&mut self, screen: Screen, rotation: u8, at: u64) {
        if self.shown.is_none_or(|(shown, view, _)| (shown, view) != (screen, rotation)) {
            self.shown = Some((screen, rotation, at));
        }
    }

    pub fn clear(&mut self) {
        self.shown = None;
        self.navigation_lift = None;
    }

    pub fn is_current(&self, screen: Screen, rotation: u8) -> bool {
        self.shown.is_some_and(|(shown, view, _)| (shown, view) == (screen, rotation))
    }

    pub fn accepts(&self, screen: Screen, rotation: u8, pressed_at: u64) -> bool {
        self.shown.is_some_and(|(shown, view, at)| {
            (shown, view) == (screen, rotation) && pressed_at >= at
        })
    }

    pub fn left_view_at(&mut self, screen: Screen, point: Point, lifted_at: u64) {
        self.navigation_lift = Some((screen, point, lifted_at));
    }

    pub fn is_navigation_rebound(&self, screen: Screen, point: Point, pressed_at: u64) -> bool {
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
    origin: Option<Point>,
    previous_native: Option<Point>,
    blocked: bool,
}

fn displaced(a: Point, b: Point) -> bool {
    let dx = u32::from(a.x.abs_diff(b.x));
    let dy = u32::from(a.y.abs_diff(b.y));
    dx > 45 || dy > 45 || dx * dx + dy * dy > 45 * 45
}

impl Tracker {
    pub fn cancel(&mut self, panel: &mut crate::lionel_ui::Panel) {
        panel.cancel();
        self.last = None;
        self.origin = None;
        self.previous_native = None;
        self.blocked = true;
    }

    pub fn update(
        &mut self,
        panel: &mut crate::lionel_ui::Panel,
        contact: Contact,
        settings: crate::lionel::Settings,
    ) -> Option<crate::lionel::Settings> {
        let fresh = if let Contact::Pressed(point) = contact {
            // A fresh report replaces any gesture whose lift was missed.
            panel.cancel();
            self.last = None;
            self.origin = Some(point);
            self.previous_native = Some(point);
            self.blocked = false;
            true
        } else {
            false
        };
        let mut jumped = false;
        if let Contact::Single(point) | Contact::Lifted(point) = contact {
            jumped = self.previous_native.is_some_and(|last| displaced(last, point));
            if matches!(contact, Contact::Lifted(_))
                && self.origin.is_some_and(|origin| displaced(origin, point))
                && !panel.slider_captured()
            {
                self.cancel(panel);
                return None;
            }
            if self.previous_native.is_some() {
                self.previous_native = Some(point);
            }
        }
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
                    .or_else(|| crate::lionel_portrait::logical(panel.screen, x, y));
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
                self.origin = None;
                self.previous_native = None;
                self.blocked = false;
                candidate
            }
            Contact::Multiple | Contact::Invalid => {
                self.cancel(panel);
                None
            }
            Contact::Single(point) if !self.blocked && (fresh || self.last.is_some()) => {
                if self.last.is_none() {
                    panel.down(point.x, point.y);
                } else {
                    let inside = panel.pressed_key().is_some();
                    panel.move_to(point.x, point.y);
                    // A corrupted movement within a wide button can be
                    // followed by an apparently valid lift at the origin.
                    if jumped && inside && panel.pressed_key().is_some() && !panel.slider_captured() {
                        self.cancel(panel);
                        return None;
                    }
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

    fn report(slots:&[(u8,u8,u16,u16)])->[u8;32] {
        let mut raw=[0;32];raw[1]=slots.len() as u8;
        for (n,&(id,event,x,y)) in slots.iter().enumerate() {
            let offset=2+n*6;
            raw[offset]=(event<<6)|(x>>8) as u8;raw[offset+1]=x as u8;
            raw[offset+2]=(id<<4)|(y>>8) as u8;raw[offset+3]=y as u8;
        }
        raw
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
                assert_eq!(report.len(), 14);
                report.copy_from_slice(&self.0.next().unwrap()?[..14]);
                Ok(())
            }
        }

        for _ in 0..20 {
            let mut controller = Controller([
                Ok(report(&[(0, 0, 63, 149)])),
                Ok([0x76; 32]),
                Ok(report(&[(0, 1, 62, 153)])),
                Ok(report(&[(1, 2, 556, 59)])), // orphan contact in CW
                Ok(report(&[(1, 0, 556, 59)])),
                Err(ErrorKind::Bus),
                Ok(report(&[(1, 1, 604, 49)])), // recorded jump within CW
                Ok(report(&[(0, 0, 242, 147)])),
                Ok(report(&[(0, 1, 240, 135), (1, 2, 604, 49)])),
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
    fn malformed_release_does_not_click_the_last_position() {
        let mut sensor = SingleTouch::default();
        let mut panel = crate::lionel_ui::Panel::default();
        panel.screen = Screen::Mode;
        let mut tracker = Tracker::default();
        let settings = crate::lionel::Settings::default();
        for (raw, now) in [
            (report(&[(0, 0, 556, 59)]), 0),
            (report(&[(0, 1, 4095, 4095)]), 40_000),
        ] {
            let event = sensor.read(&raw, true, now).unwrap();
            assert!(tracker.update(&mut panel, event, settings).is_none());
        }
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(panel.screen, Screen::Mode);
    }

    #[test]
    fn a_jump_inside_cw_cancels_even_if_the_lift_returns_to_the_origin() {
        let mut panel = crate::lionel_ui::Panel::default();
        panel.screen = Screen::Mode;
        let mut tracker = Tracker::default();
        let settings = crate::lionel::Settings::default();
        let origin = Point { x: 555, y: 59 };
        for event in [
            Contact::Pressed(origin),
            Contact::Single(Point { x: 603, y: 49 }),
            Contact::Lifted(origin),
        ] {
            assert!(tracker.update(&mut panel, event, settings).is_none());
        }
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(panel.screen, Screen::Mode);
    }

    #[test]
    fn dragging_to_a_different_digit_cancels_the_tap() {
        use crate::lionel_ui::{Panel,Screen};
        let settings=crate::lionel::Settings::default();let mut panel=Panel::default();panel.screen=Screen::Frequency;
        let mut tracker=Tracker::default();
        tracker.update(&mut panel,Contact::Pressed(Point{x:160,y:130}),settings);
        tracker.update(&mut panel,Contact::Single(Point{x:245,y:130}),settings);
        assert!(panel.pressed_bounds().is_none());
        tracker.update(&mut panel,Contact::Released,settings);
        assert_eq!(panel.entry(),"");
        tracker.update(&mut panel,Contact::Pressed(Point{x:245,y:130}),settings);
        tracker.update(&mut panel,Contact::Released,settings);
        assert_eq!(panel.entry(),"4");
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
    fn touch_test_keeps_the_actual_down_and_up_coordinates() {
        let mut test = TouchTest::default();
        test.observe(&report(&[(0, 0, 557, 57), (1, 2, 502, 65)]));
        assert_eq!(test.contacts, 2);
        assert_eq!(test.down, Some(Point { x: 556, y: 57 }));
        test.observe(&report(&[(0, 1, 555, 59)]));
        assert_eq!(test.contacts, 0);
        assert_eq!(test.up, Some(Point { x: 554, y: 59 }));
        assert_eq!(test.down, Some(Point { x: 556, y: 57 }));
        assert_eq!(display_point(test.up.unwrap(), 2), Point { x: 85, y: 112 });
    }

    #[test]
    fn touch_test_opens_from_more_and_has_no_touch_exit() {
        use crate::lionel::Settings;
        use crate::lionel_ui::Panel;
        for (view, x, y) in [(0, 550, 130), (1, 142, 80), (2, 89, 41), (3, 497, 91)] {
            let mut panel = Panel::default();
            panel.screen = Screen::More;
            panel.orientation = view;
            let mut tracker = Tracker::default();
            let settings = Settings::default();
            let point = Point { x, y };
            tracker.update(&mut panel, Contact::Pressed(point), settings);
            tracker.update(&mut panel, Contact::Lifted(point), settings);
            assert_eq!(panel.screen, Screen::TouchTest, "view {view}");
            for (x, y) in [(50, 140), (589, 31), (10, 80), (90, 30), (40, 140), (600, 20)] {
                let point = Point { x, y };
                tracker.update(&mut panel, Contact::Pressed(point), settings);
                tracker.update(&mut panel, Contact::Lifted(point), settings);
                assert_eq!(panel.screen, Screen::TouchTest);
            }
        }
    }

    #[test]
    fn a_second_finger_cancels_a_captured_button() {
        let mut reader = SingleTouch::default();
        let down = report(&[(0, 0, 557, 57)]);
        assert!(matches!(reader.read(&down, true, 0), Some(Contact::Pressed(_))));
        let overlap = report(&[(0, 2, 557, 57), (1, 0, 502, 65)]);
        assert_eq!(reader.read(&overlap, true, 20_000), Some(Contact::Multiple));
        assert_eq!(reader.read(&report(&[(0, 1, 557, 57), (1, 2, 502, 65)]), true, 81_000), None);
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
        assert_eq!(reader.expire(350_000), Some(Contact::Invalid));
        assert_eq!(reader.read(&down, false, 360_000), None);
        assert_eq!(reader.read(&down, true, 400_000), Some(Contact::Pressed(point)));
        assert_eq!(reader.read(&report(&[]), false, 430_000), None);
        assert_eq!(reader.read(&report(&[]), true, 440_000), Some(Contact::Released));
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
    fn hardware_lift_location_controls_activation_even_without_final_move() {
        use crate::lionel_ui::{Panel, Screen};

        let settings = crate::lionel::Settings::default();
        let mut panel = Panel::default();
        let mut tracker = Tracker::default();
        let audio = Point { x: 450, y: 140 };
        let outside = Point { x: 550, y: 140 };
        tracker.update(&mut panel, Contact::Pressed(audio), settings);
        tracker.update(&mut panel, Contact::Lifted(outside), settings);
        assert_eq!(panel.screen, Screen::Home);

        tracker.update(&mut panel, Contact::Pressed(audio), settings);
        tracker.update(&mut panel, Contact::Single(outside), settings);
        tracker.update(&mut panel, Contact::Lifted(audio), settings);
        assert_eq!(panel.screen, Screen::Audio);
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
        shown.left_view_at(Screen::Home, Point { x: 555, y: 57 }, 1_000_000);
        assert!(shown.is_navigation_rebound(Screen::Mode, Point { x: 556, y: 59 }, 1_063_000));
        assert!(!shown.is_navigation_rebound(Screen::Mode, Point { x: 502, y: 65 }, 1_063_000));
        assert!(!shown.is_navigation_rebound(Screen::Mode, Point { x: 556, y: 59 }, 1_101_000));
        assert!(!shown.is_navigation_rebound(Screen::More, Point { x: 556, y: 59 }, 1_063_000));
        shown.left_view_at(Screen::Settings, Point { x: 555, y: 57 }, 1_000_000);
        assert!(!shown.is_navigation_rebound(Screen::More, Point { x: 556, y: 59 }, 1_063_000));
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
    fn a_large_jump_at_lift_cancels_even_within_the_same_mode_button() {
        use crate::lionel_ui::Panel;
        let mut panel = Panel::default();
        panel.screen = Screen::Mode;
        let settings = crate::lionel::Settings::default();
        let mut tracker = Tracker::default();
        tracker.update(&mut panel, Contact::Pressed(Point { x: 555, y: 59 }), settings);
        assert!(tracker.update(&mut panel, Contact::Lifted(Point { x: 603, y: 49 }), settings).is_none());
        assert_eq!(panel.screen, Screen::Mode);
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
            assert_eq!(panel.screen, Screen::Audio);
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
        assert!(panel.pressed_bounds().is_none());
        assert_eq!(tracker.update(&mut panel, Contact::Released, settings), None);
        assert_eq!(panel.screen, Screen::Home);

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
        assert_eq!(panel.screen, Screen::Settings);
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
        // Settings key on the More page, with a fresh down event.
        raw[2] = 0x01;
        raw[3] = 95;
        raw[5] = 40;
        tracker.update(&mut panel, decode(&raw), settings);
        raw[2] = 0x41;
        tracker.update(&mut panel, decode(&raw), settings);
        assert_eq!(panel.screen, Screen::Settings);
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
        assert_eq!(panel.pressed_bounds(), None);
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
            tracker.update(&mut panel, Contact::Released, settings),
            None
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
