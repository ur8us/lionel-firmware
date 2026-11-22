//! AXS15231B touch protocol used by the Waveshare 3.49-inch module.
use embedded_hal_async::i2c::I2c;

pub const ADDRESS: u8 = 0x3b;
const READ_COMMAND: [u8; 11] = [0xb5, 0xab, 0xa5, 0x5a, 0, 0, 0, 0x0e, 0, 0, 0];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Point {
    pub x: u16,
    pub y: u16,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Contact {
    Released,
    Single(Point),
    Multiple,
    Invalid,
}

/// Decode the vendor's raw point into 640 × 172 landscape coordinates.
/// The raw long axis is one-based in the vendor's portrait conversion.
pub fn decode(data: &[u8; 32]) -> Contact {
    match data[1] {
        0 => Contact::Released,
        1 => {
            let long_axis = (u16::from(data[2] & 0x0f) << 8) | u16::from(data[3]);
            let short_axis = (u16::from(data[4] & 0x0f) << 8) | u16::from(data[5]);
            if long_axis > 640 || short_axis > 172 {
                Contact::Invalid
            } else {
                Contact::Single(Point {
                    x: long_axis.saturating_sub(1).min(639),
                    y: short_axis.min(171),
                })
            }
        }
        _ => Contact::Multiple,
    }
}

/// Issue the same combined write/read transaction used in the vendor driver.
pub async fn read<I: I2c>(bus: &mut I) -> Result<Contact, I::Error> {
    let mut data = [0; 32];
    bus.write_read(ADDRESS, &READ_COMMAND, &mut data).await?;
    Ok(decode(&data))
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
        let orientation = if settings.rotation == 4 {
            panel.orientation
        } else {
            settings.rotation
        };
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
                match crate::lionel_portrait::logical(panel.screen, x, y) {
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
            Contact::Released => {
                let candidate = if !self.blocked {
                    self.last
                        .and_then(|point| panel.up(point.x, point.y, settings))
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
            Contact::Single(point) if !self.blocked => {
                if self.last.is_none() {
                    panel.down(point.x, point.y);
                } else {
                    panel.move_to(point.x, point.y);
                }
                self.last = Some(point);
                None
            }
            Contact::Single(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coordinates_release_and_multitouch_are_distinct() {
        let mut raw = [0; 32];
        assert_eq!(decode(&raw), Contact::Released);
        raw[1] = 1;
        raw[3] = 1;
        assert_eq!(decode(&raw), Contact::Single(Point { x: 0, y: 0 }));
        raw[2] = 0x02;
        raw[3] = 0x80;
        raw[5] = 171;
        assert_eq!(decode(&raw), Contact::Single(Point { x: 639, y: 171 }));
        raw[2] = 0x0f;
        raw[3] = 0xff;
        raw[4] = 0x0f;
        raw[5] = 0xff;
        assert_eq!(decode(&raw), Contact::Invalid);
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
        let mut tracker = Tracker::default();
        // Physical (39, 131) maps to logical (600, 40), the tune-up key.
        assert_eq!(
            tracker.update(
                &mut panel,
                Contact::Single(Point { x: 39, y: 131 }),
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
        for (rotation, physical) in [(1, Point { x: 429, y: 120 }), (3, Point { x: 210, y: 51 })] {
            let s = crate::lionel::Settings {
                rotation,
                ..Default::default()
            };
            let mut panel = crate::lionel_ui::Panel::default();
            let mut tracker = Tracker::default();
            assert_eq!(
                tracker.update(&mut panel, Contact::Single(physical), s),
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
        assert_eq!(tracker.update(&mut panel, tune, settings), None);
        assert_eq!(tracker.update(&mut panel, Contact::Invalid, settings), None);
        assert_eq!(tracker.update(&mut panel, tune, settings), None);
        assert_eq!(
            tracker.update(&mut panel, Contact::Released, settings),
            None
        );
        assert_eq!(tracker.update(&mut panel, tune, settings), None);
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
        tracker.update(&mut panel, up, settings);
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

        tracker.update(&mut panel, up, settings);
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
        assert_eq!(tracker.update(&mut panel, point, settings), None);
        assert_eq!(
            tracker.update(&mut panel, Contact::Multiple, settings),
            None
        );
        assert_eq!(tracker.update(&mut panel, point, settings), None);
        assert_eq!(
            tracker.update(&mut panel, Contact::Released, settings),
            None
        );
        assert_eq!(tracker.update(&mut panel, point, settings), None);
        let result = tracker
            .update(&mut panel, Contact::Released, settings)
            .unwrap();
        assert_eq!(
            result.frequency,
            settings.frequency + settings.tuning_step()
        );
    }
}
