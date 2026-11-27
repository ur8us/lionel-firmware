//! ALS162 pulse recovery from the 12 ksps, DC-coupled FM discriminator.

const BIN_SAMPLES: u8 = 60;
const BINS: usize = 20;
const PULSE_HOLD: u8 = 24;

#[derive(Default)]
pub struct PhasePulse {
    mean: [f32; BINS],
    head: usize,
    sum: i32,
    samples: u8,
    remaining: u8,
}

impl PhasePulse {
    /// Produce an envelope for the shared time-code pulse framer. A single
    /// element produces a 120 ms dip. A second element extends it to 220 ms.
    pub fn envelope(&mut self, discriminator: i16) -> i16 {
        self.sum += i32::from(discriminator);
        self.samples += 1;
        if self.samples == BIN_SAMPLES {
            self.mean[self.head] = self.sum as f32 / f32::from(BIN_SAMPLES);
            self.head = (self.head + 1) % BINS;
            self.sum = 0;
            self.samples = 0;
            self.remaining = self.remaining.saturating_sub(1);
            // The triangular phase modulation has consecutive slopes +, -, +
            // for 25, 50 and 25 ms. The zero-sum template rejects carrier offset.
            if self.remaining <= PULSE_HOLD - 17 && self.matches() {
                self.remaining = PULSE_HOLD;
            }
        }
        if self.remaining == 0 { 4_000 } else { 0 }
    }

    fn matches(&self) -> bool {
        let mut sum = 0.0;
        let mut square = 0.0;
        let mut dot = 0.0;
        for (i, &x) in self.mean[self.head..]
            .iter()
            .chain(&self.mean[..self.head])
            .enumerate()
        {
            sum += x;
            square += x * x;
            dot += if (5..15).contains(&i) { -x } else { x };
        }
        let variance = square - sum * sum / BINS as f32;
        dot.abs() > 26.0 * BINS as f32 && dot * dot > 0.70 * BINS as f32 * variance
    }
}
