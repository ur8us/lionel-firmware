//! Stable four-bar voltage estimate, not a calibrated fuel gauge.
//! Preserve a plausible full indication through short charger/load transients.
#[derive(Default)]
pub struct Gauge {
    filtered_q3: Option<i32>,
    bars: u8,
    last_raw: u16,
    was_charging: bool,
    settle_until: u64,
    below_since: Option<u64>,
}

impl Gauge {
    /// Call with averaged ADC readings; invalid samples do not erase history.
    pub fn observe(&mut self, now_ms: u64, mv: u16, charging: bool) -> Option<u8> {
        if !(2500..=4500).contains(&mv) { return None; }
        let target = i32::from(mv) * 8;
        let filtered = if let Some(old) = self.filtered_q3 {
            old + (target - old) / 4
        } else {
            self.bars = crate::lionel::battery_bars(mv);
            target
        };
        self.filtered_q3 = Some(filtered);
        let average = (filtered / 8) as u16;
        if self.bars == 4 && !charging && mv >= 3900
            && (self.was_charging || self.last_raw.saturating_sub(mv) >= 60)
        {
            self.settle_until = now_ms.saturating_add(60_000);
        }
        self.was_charging = charging;
        self.last_raw = mv;
        // A serious drop must never be hidden by filtering or a full latch.
        if mv <= 3300 {
            self.bars = 0;
            self.settle_until = 0;
            self.below_since = None;
            return Some(0);
        }
        let boundaries = [3400_u16, 3700, 3900, 4100];
        if self.bars < 4 && average >= boundaries[self.bars as usize] + 20 {
            self.bars += 1;
            self.below_since = None;
        } else if self.bars > 0 && average < boundaries[self.bars as usize - 1] - 50 {
            if self.bars == 4 && now_ms < self.settle_until && average >= 3900 {
                self.below_since = None;
            } else {
                let since = *self.below_since.get_or_insert(now_ms);
                if now_ms.saturating_sub(since) >= 15_000 {
                    self.bars -= 1;
                    self.below_since = None;
                }
            }
        } else {
            self.below_since = None;
        }
        Some(self.bars)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_unplug_sag_does_not_remove_a_quarter_of_the_icon() {
        let mut gauge = Gauge::default();
        assert_eq!(gauge.observe(0, 4200, true), Some(4));
        for now in (2000..=120_000).step_by(2000) {
            assert_eq!(gauge.observe(now, 4070, false), Some(4));
        }
        assert_eq!(gauge.observe(122_000, 0, false), None);
        assert_eq!(gauge.observe(124_000, 4070, false), Some(4));
    }

    #[test]
    fn sustained_discharge_and_critical_voltage_are_not_hidden() {
        let mut gauge = Gauge::default();
        gauge.observe(0, 4200, true);
        for now in (2000..=50_000).step_by(2000) {
            assert_eq!(gauge.observe(now, 4000, false), Some(4));
        }
        for now in (52_000..=100_000).step_by(2000) { gauge.observe(now, 4000, false); }
        assert_eq!(gauge.observe(102_000, 4000, false), Some(3));
        assert_eq!(gauge.observe(104_000, 3200, false), Some(0));
    }
}
