//! Gravity-based QMI8658 orientation with a stable-reading delay.
use embedded_hal_async::i2c::I2c;

pub async fn initialize<I: I2c>(bus: &mut I) -> Result<Option<u8>, I::Error> {
    for addr in [0x6a, 0x6b] {
        let mut id = [0];
        if bus.write_read(addr, &[0], &mut id).await.is_ok() && id[0] == 5 {
            // Stop the sensors before changing range/ODR; use 2 g so static
            // gravity is 16384 counts, matching Detector's thresholds.
            bus.write(addr, &[8, 0]).await?;
            bus.write(addr, &[2, 0x60]).await?;
            // Use normal acquisition, as in the Waveshare demo. The
            // low-power ODR was observed returning zero after cold boot.
            bus.write(addr, &[3, 0x06]).await?; // ±2 g, 125 Hz
            bus.write(addr, &[8, 1]).await?;
            return Ok(Some(addr));
        }
    }
    Ok(None)
}
pub async fn sample<I: I2c>(bus: &mut I, address: u8) -> Result<[i16; 3], I::Error> {
    let mut b = [0; 6];
    bus.write_read(address, &[53], &mut b).await?;
    Ok([
        i16::from_le_bytes([b[0], b[1]]),
        i16::from_le_bytes([b[2], b[3]]),
        i16::from_le_bytes([b[4], b[5]]),
    ])
}
#[derive(Default)]
pub struct Detector {
    candidate: Option<u8>,
    count: u8,
    pub orientation: u8,
}
impl Detector {
    pub fn update(&mut self, axes: [i16; 3]) -> u8 {
        let [x, y, z] = axes.map(i32::from);
        let ax = x.abs();
        let ay = y.abs();
        // Ignore flat or strongly ambiguous attitudes; preserve prior view.
        let candidate = if z.abs() > 13_000 || ax.max(ay) < 9_000 || ax.abs_diff(ay) < 4_000 {
            None
        } else if ax > ay {
            // On the Waveshare PCB, X follows the LCD's long axis.
            // Gravity along it requires a portrait layout. The signs include
            // the LCD's 180-degree mounting offset, checked on the real board.
            Some(if x > 0 { 1 } else { 3 })
        } else {
            Some(if y > 0 { 0 } else { 2 })
        };
        if candidate.is_none() {
            self.candidate = None;
            self.count = 0;
            return self.orientation;
        }
        if self.candidate != candidate {
            self.candidate = candidate;
            self.count = 1;
        } else {
            self.count = self.count.saturating_add(1);
        }
        if self.count >= 5 {
            self.orientation = candidate.unwrap();
        }
        self.orientation
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn board_gravity_axes_select_portrait_and_landscape_with_hysteresis() {
        for (axes, expected) in [
            ([-15542, 1041, 6135], 3), // measured while the receiver is vertical
            ([16000, 0, 0], 1),
            ([0, -16000, 0], 2),
            ([0, 16000, 0], 0),
        ] {
            let mut d = Detector::default();
            for _ in 0..5 {
                d.update(axes);
            }
            assert_eq!(d.orientation, expected);
            for _ in 0..10 {
                assert_eq!(d.update([7000, 7000, 0]), expected);
                assert_eq!(d.update([0, 0, 16384]), expected);
            }
        }
    }

    #[test]
    fn stabilizes_and_holds_when_flat() {
        let mut d = Detector::default();
        for _ in 0..4 {
            assert_eq!(d.update([16000, 0, 0]), 0);
        }
        assert_eq!(d.update([16000, 0, 0]), 1);
        for _ in 0..10 {
            assert_eq!(d.update([0, 0, 16000]), 1);
        }
    }
}
