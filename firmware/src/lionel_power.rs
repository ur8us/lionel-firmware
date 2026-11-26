//! Power-key timing. The board's USB supply bypasses the battery latch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action { Standby, Wake }
#[derive(Default)]
pub struct Button {
    armed: bool,
    since: Option<u64>,
    fired: bool,
}
impl Button {
    pub fn update(&mut self, now_us: u64, down: bool, standby: bool) -> Option<Action> {
        if !down {
            self.armed = true; self.since = None; self.fired = false;
            return None;
        }
        // Ignore the initial held power-on key and emit once per later hold.
        if !self.armed || self.fired { return None; }
        let start = *self.since.get_or_insert(now_us);
        let action = if standby { Some(Action::Wake) }
            else if now_us.saturating_sub(start) >= 1_500_000 { Some(Action::Standby) }
            else { None };
        self.fired = action.is_some(); action
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn boot_hold_is_ignored_then_long_press_sleeps_once_and_new_press_wakes() {
        let mut b = Button::default();
        assert_eq!(b.update(0, true, false), None);
        assert_eq!(b.update(3_000_000, true, false), None);
        b.update(3_100_000, false, false);
        assert_eq!(b.update(4_000_000, true, false), None);
        assert_eq!(b.update(5_499_999, true, false), None);
        assert_eq!(b.update(5_500_000, true, false), Some(Action::Standby));
        assert_eq!(b.update(7_000_000, true, true), None);
        b.update(7_100_000, false, true);
        assert_eq!(b.update(7_200_000, true, true), Some(Action::Wake));
        assert_eq!(b.update(10_000_000, true, false), None);
    }
    #[test]
    fn short_running_press_does_not_sleep() {
        let mut b = Button::default(); b.update(0, false, false);
        b.update(10, true, false); b.update(100_000, false, false);
        assert_eq!(b.update(2_000_000, false, false), None);
    }
}
