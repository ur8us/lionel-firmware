//! Relative I/Q level for FM and squelch, and input-referred CMX918 RSSI to S units.

/// IARU scale: S9 = -73 dBm below 30 MHz, -93 dBm above; 6 dB per S point.
/// The CMX918 RSSI already includes its band reference offsets (UM918/2.0 p.78).
/// Board insertion loss still requires a known-level RF calibration.
pub fn s_reading(dbm_q4: i16, frequency: u32) -> (u8, u8) {
    let s9 = if frequency < 30_000_000 { -73*16 } else { -93*16 };
    let delta=i32::from(dbm_q4)-s9;
    if delta>=0 { (9, (delta/16).min(255) as u8) }
    else { ((9+(delta.div_euclid(6*16))).clamp(0,8) as u8,0) }
}


#[derive(Default)]
pub struct SignalMeter {
    sum: u64,
    count: u32,
    level: u8,
}

impl SignalMeter {
    /// Sum of squared signed I/Q values after an eight-bit downshift, and the
    /// number of samples in that sum. Accumulating by block keeps 64-bit work
    /// out of the high-rate per-sample path.
    pub fn add_block(&mut self, power: u32, count: u32) {
        self.sum = self.sum.saturating_add(u64::from(power));
        self.count = self.count.saturating_add(count);
    }

    /// Called at the meter update interval, nominally 100 ms.
    pub fn update(&mut self) -> u8 {
        let target = if self.count == 0 {
            0
        } else {
            let rms = (self.sum / u64::from(self.count)).isqrt();
            (rms * 100 / 128).min(100) as u8
        };
        self.sum = 0;
        self.count = 0;
        if target > self.level {
            self.level += (u16::from(target - self.level) * 3).div_ceil(5) as u8;
        } else {
            self.level -= (self.level - target).div_ceil(8);
        }
        self.level
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

#[cfg(test)]
mod tests {
    use super::SignalMeter;

    #[test]
    fn attack_release_floor_and_reset_are_bounded() {
        let mut meter = SignalMeter::default();
        assert_eq!(meter.update(), 0);
        meter.add_block(128 * 128 * 64, 64);
        assert_eq!(meter.update(), 60);
        meter.add_block(128 * 128 * 64, 64);
        assert_eq!(meter.update(), 84);
        assert_eq!(meter.update(), 73);
        for _ in 0..100 {
            meter.update();
        }
        assert_eq!(meter.update(), 0);
        meter.add_block(2 * 128 * 128 * 64, 64);
        assert_eq!(meter.update(), 60); // I/Q full scale saturates the bar
        meter.reset();
        assert_eq!(meter.update(), 0);
    }
}

#[cfg(test)]
mod s_tests {
    #[test]
    fn standard_hf_vhf_points_and_overrange() {
        for (hz,s9) in [(7_100_000,-73),(50_100_000,-93)] {
            for s in 1..=9 { assert_eq!(super::s_reading((s9-(9-s)*6)*16,hz),(s as u8,0)); }
            assert_eq!(super::s_reading((s9-54)*16,hz),(0,0));
            assert_eq!(super::s_reading((s9+20)*16,hz),(9,20));
        }
    }
}
