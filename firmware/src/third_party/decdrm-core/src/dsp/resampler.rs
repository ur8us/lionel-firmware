//! Streaming cubic interpolation for sample-clock correction at 48 ksps.
//! DRM30 baseband occupies at most 20 kHz, well inside Nyquist.

use crate::{Cplx, Real};
use alloc::{vec, vec::Vec};

#[derive(Debug, Clone)]
pub struct FracResampler {
    buf: Vec<Cplx>,
    t: Real,
}

impl Default for FracResampler {
    fn default() -> Self {
        Self::new()
    }
}

impl FracResampler {
    pub fn new() -> Self {
        Self {
            buf: vec![Cplx::new(0.0, 0.0)],
            t: 1.0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Append samples at output rate / input rate, retaining one previous
    /// sample and two samples of look-ahead for the cubic.
    pub fn process(&mut self, input: &[Cplx], ratio: Real, out: &mut Vec<Cplx>) {
        self.buf.extend_from_slice(input);
        let step = 1.0 / ratio;
        // At integer phase the cubic evaluates exactly to the current sample.
        // Keep the same look-ahead and history for the first clock correction.
        if step == 1.0 && self.t == self.t as usize as Real {
            let first = self.t as usize;
            let end = self.buf.len().saturating_sub(2);
            if let Some(samples) = self.buf.get(first..end) {
                out.extend_from_slice(samples);
                self.t = end as Real;
            }
        }
        loop {
            let index = self.t as usize;
            if index + 2 >= self.buf.len() {
                break;
            }
            let frac = self.t - index as Real;
            let y = &self.buf[index - 1..index + 3];
            let before = y[0];
            let current = y[1];
            let next = y[2];
            let after = y[3];
            let a = (current - next) * 3.0 + after - before;
            let b = (next - current) * 4.0 + before * 2.0 - current - after;
            let c = next - before;
            out.push(current + ((a * frac + b) * frac + c) * (0.5 * frac));
            self.t += step;
        }
        let keep_from = (self.t as usize).saturating_sub(1).min(self.buf.len());
        self.buf.drain(..keep_from);
        self.t -= keep_from as Real;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f32::consts::PI;

    #[test]
    fn unity_ratio_is_a_pure_delay() {
        let x: Vec<Cplx> = (0..2000)
            .map(|n| Cplx::from_polar(1.0, 2.0 * PI * 0.05 * n as f32))
            .collect();
        let mut r = FracResampler::new();
        let mut y = Vec::new();
        for chunk in x.chunks(123) {
            r.process(chunk, 1.0, &mut y);
        }
        // Compare against the input delayed by the filter delay.
        let d = 0usize;
        let mut err = 0.0;
        for n in 100..1500 {
            err += (y[n] - x[n - d]).norm_sqr();
        }
        assert!(err / 1400.0 < 1e-6, "mean squared error {}", err / 1400.0);
    }

    #[test]
    fn ratio_changes_output_count_and_frequency() {
        let ratio = 1.001;
        let f = 0.02;
        let x: Vec<Cplx> = (0..48000)
            .map(|n| Cplx::from_polar(1.0, 2.0 * PI * f * n as f32))
            .collect();
        let mut r = FracResampler::new();
        let mut y = Vec::new();
        r.process(&x, ratio, &mut y);
        let expect = (48000.0 * ratio) as isize;
        assert!(
            (y.len() as isize - expect).abs() < 20,
            "{} vs {}",
            y.len(),
            expect
        );
        // Frequency seen at the output is f / ratio.
        let mut acc = Cplx::new(0.0, 0.0);
        for n in 1000..40000 {
            acc += y[n] * y[n - 1].conj();
        }
        let f_out = acc.arg() / (2.0 * PI);
        assert!((f_out - f / ratio).abs() < 1e-7, "{f_out}");
    }
}
