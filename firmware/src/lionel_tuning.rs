//! Timed front-panel tuning and bounded broadcast-FM search.
use crate::lionel::Mode;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoldAction { Step(bool), Seek(bool) }
#[derive(Default)]
pub struct Hold {
    direction: Option<bool>,
    deadline: u64,
    seek_started: bool,
}
impl Hold {
    pub fn observe(&mut self, now: u64, direction: Option<bool>) {
        if direction != self.direction {
            *self = Self { direction, deadline: now.saturating_add(1_000_000), ..Self::default() };
        }
    }
    pub fn tick(&mut self, now: u64, mode: Mode) -> Option<HoldAction> {
        let up = self.direction?;
        if now < self.deadline || self.seek_started { return None; }
        self.deadline = now.saturating_add(500_000);
        Some(if mode == Mode::Wfm {
            self.seek_started = true;
            HoldAction::Seek(up)
        } else { HoldAction::Step(up) })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Seek {
    pub up: bool,
    lower: u32,
    upper: u32,
    step: u32,
    remaining: u32,
    good: u8,
}
impl Seek {
    pub fn new(frequency: u32, up: bool, step: u32) -> Self {
        let (lower, upper) = if (65_800_000..=74_000_000).contains(&frequency) {
            (65_800_000, 74_000_000)
        } else { (87_500_000, 108_000_000) };
        let step = if step == 100_000 { 100_000 } else { 50_000 };
        // Allow a first snap to the 50 kHz raster and a final short hop to
        // the band edge even when the requested step is 100 kHz.
        Self { up, lower, upper, step, remaining: (upper - lower) / step + 2, good: 0 }
    }
    pub fn next_frequency(&mut self, frequency: u32) -> Option<u32> {
        if self.remaining == 0 { return None; }
        self.remaining -= 1;
        self.good = 0;
        if frequency < self.lower || frequency > self.upper {
            // A held key may have stepped just beyond the edge before the
            // search starts. Clamp to that edge rather than wrapping bands.
            return Some(frequency.clamp(self.lower, self.upper));
        }
        let remainder = (frequency - self.lower) % 50_000;
        if self.up {
            if frequency >= self.upper { return None; }
            let advance = if remainder == 0 { self.step } else { 50_000 - remainder };
            Some((frequency + advance).min(self.upper))
        } else {
            if frequency <= self.lower { return None; }
            let advance = if remainder == 0 { self.step } else { remainder };
            Some(frequency.saturating_sub(advance).max(self.lower))
        }
    }
    /// More sensitive acquisition: low input levels are allowed, with relaxed
    /// noise/centering limits. Two settled checks still reject brief spikes.
    pub fn observe(&mut self, locked: bool, level: u8, noise_milli: u32, dc_milli: i32) -> bool {
        let good = locked && level >= 2 && noise_milli < 450 && dc_milli.abs() < 750;
        self.good = if good { self.good.saturating_add(1) } else { 0 };
        self.good >= 2
    }
    pub fn confirming(&self) -> bool { self.good > 0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hold_waits_one_second_repeats_half_second_and_cancels() {
        let mut h = Hold::default(); h.observe(100, Some(true));
        assert_eq!(h.tick(1_000_099, Mode::Usb), None);
        assert_eq!(h.tick(1_000_100, Mode::Usb), Some(HoldAction::Step(true)));
        assert_eq!(h.tick(1_500_099, Mode::Lsb), None);
        assert_eq!(h.tick(1_500_100, Mode::Lsb), Some(HoldAction::Step(true)));
        h.observe(1_600_000, None);
        assert_eq!(h.tick(3_000_000, Mode::Cw), None);
        h.observe(4_000_000, Some(false));
        assert_eq!(h.tick(5_000_000, Mode::Wfm), Some(HoldAction::Seek(false)));
        assert_eq!(h.tick(8_000_000, Mode::Wfm), None);
    }
    #[test]
    fn search_reaches_each_edge_without_wrapping_and_keeps_oirt() {
        for (start, up, end, count) in [
            (107_875_000, true, 108_000_000, 3),
            (87_625_000, false, 87_500_000, 3),
            (73_975_000, true, 74_000_000, 1),
            (65_825_000, false, 65_800_000, 1),
        ] {
            let mut s = Seek::new(start, up, 50_000); let mut current = start; let mut steps = 0;
            while let Some(next) = s.next_frequency(current) {
                assert!(if up { next > current } else { next < current });
                current = next; steps += 1;
            }
            assert_eq!((current, steps), (end, count));
            assert_eq!(s.next_frequency(current), None);
        }
        for (start, up, edge) in [(108_050_000, true, 108_000_000), (87_450_000, false, 87_500_000)] {
            let mut s = Seek::new(start, up, 50_000);
            assert_eq!(s.next_frequency(start), Some(edge));
            assert_eq!(s.next_frequency(edge), None);
        }
        let mut s = Seek::new(87_500_000, true, 50_000); let mut f = 87_500_000; let mut count = 0;
        while let Some(next) = s.next_frequency(f) { f = next; count += 1; }
        assert_eq!((f, count), (108_000_000, 410));
    }
    #[test]
    fn hundred_khz_seek_snaps_to_the_fifty_khz_raster_then_steps() {
        for (start, up, aligned, second) in [
            (98_327_000, true, 98_350_000, 98_450_000),
            (98_327_000, false, 98_300_000, 98_200_000),
            (65_827_000, true, 65_850_000, 65_950_000),
        ] {
            let mut seek = Seek::new(start, up, 100_000);
            assert_eq!(seek.next_frequency(start), Some(aligned));
            assert_eq!(seek.next_frequency(aligned), Some(second));
        }
        let mut seek = Seek::new(107_950_000, true, 100_000);
        assert_eq!(seek.next_frequency(107_950_000), Some(108_000_000));
        assert_eq!(seek.next_frequency(108_000_000), None);
        let mut seek = Seek::new(87_550_000, false, 100_000);
        assert_eq!(seek.next_frequency(87_550_000), Some(87_500_000));
        assert_eq!(seek.next_frequency(87_500_000), None);
    }

    #[test]
    fn search_rejects_noise_off_center_unlocked_and_empty_input() {
        let mut s = Seek::new(98_300_000, true, 50_000);
        for args in [(false, 40, 0, 0), (true, 0, 0, 0), (true, 40, 1000, 0), (true, 40, 5, 900)] {
            assert!(!s.observe(args.0, args.1, args.2, args.3));
        }
        assert!(!s.observe(true, 2, 300, 500));
        assert!(s.observe(true, 2, 300, 500));
    }
}

/// Audio is the only menu button with distinct short/long actions.
#[derive(Default)]
pub struct AudioHold {
    since: Option<u64>,
    fired: bool,
}

impl AudioHold {
    pub fn observe(&mut self, now: u64, held: bool) {
        if held {
            self.since.get_or_insert(now);
        } else {
            *self = Self::default();
        }
    }

    pub fn tick(&mut self, now: u64, last_contact: u32) -> bool {
        // Hold actions require fresh contact data. A drained or delayed I2C
        // report may leave an outline up after the finger has already lifted.
        if self.fired || last_contact == 0
            || (now as u32).wrapping_sub(last_contact) >= 120_000
            || self.since.is_none_or(|since| now.saturating_sub(since) < 1_000_000)
        {
            return false;
        }
        self.fired = true;
        true
    }
}

#[cfg(test)]
mod audio_hold_tests {
    #[test]
    fn audio_hold_requires_recent_contact_and_fires_only_once() {
        let mut hold = super::AudioHold::default();
        hold.observe(100, true);
        assert!(!hold.tick(1_000_099, 990_000));
        assert!(!hold.tick(1_000_100, 200_000)); // Lost lift, no current contact.
        assert!(!hold.tick(1_000_100, 0)); // Lift reported before debounce ends.
        assert!(hold.tick(1_000_100, 990_000));
        assert!(!hold.tick(1_100_000, 1_090_000));
        hold.observe(1_110_000, false);
        assert!(!hold.tick(3_000_000, 2_999_000));
        hold.observe(3_000_100, true);
        assert!(hold.tick(4_010_000, 4_000_000));
    }
}
