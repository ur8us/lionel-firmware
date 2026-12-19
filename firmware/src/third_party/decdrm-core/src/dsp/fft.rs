//! Mixed-radix complex FFT with precomputed twiddles.
use crate::Cplx;
use alloc::{rc::Rc, vec, vec::Vec};
use num_traits::Float;

#[derive(Clone, Debug)]
pub struct Fft {
    twiddles: Rc<[Cplx]>,
    output: Vec<Cplx>,
    scratch: Vec<Cplx>,
}
impl Fft {
    pub fn new(len: usize) -> Self {
        // Power-of-two transforms are in place. The radix-2 and radix-3
        // stages also write directly to their output, so only other primes
        // need a second work array.
        let mixed = len != 0 && !len.is_power_of_two();
        let mut remaining = len;
        while remaining != 0 && remaining.is_multiple_of(3) {
            remaining /= 3;
        }
        let scratch = mixed && !remaining.is_power_of_two();
        Self {
            twiddles: (0..len)
                .map(|k| Cplx::from_polar(1.0, -core::f32::consts::TAU * (k as f32 / len as f32)))
                .collect(),
            output: vec![Cplx::new(0.0, 0.0); if mixed { len } else { 0 }],
            scratch: vec![Cplx::new(0.0, 0.0); if scratch { len } else { 0 }],
        }
    }
    pub fn len(&self) -> usize {
        self.twiddles.len()
    }
    pub fn is_empty(&self) -> bool {
        self.twiddles.is_empty()
    }
    pub fn forward(&mut self, data: &mut [Cplx]) {
        if data.is_empty() || data.len().is_power_of_two() {
            power_of_two(data, &self.twiddles);
            return;
        }
        transform(data, &mut self.output, &mut self.scratch, 1, &self.twiddles);
        data.copy_from_slice(&self.output);
    }
    /// Return the FFT in plan storage so OFDM can keep the original timing
    /// window for replay without two extra copies per mixed-radix symbol.
    pub(crate) fn forward_from(&mut self, input: &[Cplx]) -> &[Cplx] {
        assert_eq!(input.len(), self.len());
        if input.len().is_power_of_two() || input.is_empty() {
            self.output.clear();
            self.output.extend_from_slice(input);
            power_of_two(&mut self.output, &self.twiddles);
        } else {
            transform(input, &mut self.output, &mut self.scratch, 1, &self.twiddles);
        }
        &self.output
    }

    pub(crate) fn bins(&self) -> &[Cplx] {
        &self.output
    }

    pub fn inverse(&mut self, data: &mut [Cplx]) {
        for x in data.iter_mut() {
            x.im = -x.im;
        }
        self.forward(data);
        for x in data {
            x.im = -x.im;
        }
    }
}

fn power_of_two(data: &mut [Cplx], twiddles: &[Cplx]) {
    let n = data.len();
    if n <= 1 {
        return;
    }
    let shift = usize::BITS - n.trailing_zeros();
    for index in 1..n {
        let flipped = index.reverse_bits() >> shift;
        if flipped > index {
            data.swap(index, flipped);
        }
    }
    // With binary-reversed input, the middle two radix-four inputs
    // are in the opposite order. A leading radix-two stage handles the
    // odd powers of two, including power-of-two lanes in mixed sizes.
    let mut quarter = 1;
    if n.trailing_zeros() % 2 != 0 {
        for [a, b] in data.as_chunks_mut::<2>().0 {
            (*a, *b) = (*a + *b, *a - *b);
        }
        quarter = 2;
    }
    while quarter < n {
        let width = 4 * quarter;
        let stride = twiddles.len() / width;
        for group in data.chunks_exact_mut(width) {
            let (a, rest) = group.split_at_mut(quarter);
            let (b, rest) = rest.split_at_mut(quarter);
            let (c, d) = rest.split_at_mut(quarter);
            (a[0], b[0], c[0], d[0]) = radix4(a[0], b[0], c[0], d[0]);
            for (k, (((a, b), c), d)) in a.iter_mut().zip(b).zip(c).zip(d).enumerate().skip(1) {
                let phase = k * stride;
                (*a, *b, *c, *d) = radix4(
                    *a, *b * twiddles[2 * phase], *c * twiddles[phase], *d * twiddles[3 * phase],
                );
            }
        }
        quarter = width;
    }
}

#[inline(always)]
fn radix4(a: Cplx, b: Cplx, c: Cplx, d: Cplx) -> (Cplx, Cplx, Cplx, Cplx) {
    let lo = a + b;
    let hi = a - b;
    let sum = c + d;
    let diff = c - d;
    let rotated = Cplx::new(diff.im, -diff.re);
    (lo + sum, hi + rotated, lo - sum, hi - rotated)
}

fn transform(input: &[Cplx], out: &mut [Cplx], scratch: &mut [Cplx], step: usize, tw: &[Cplx]) {
    let n = out.len();
    if n.is_power_of_two() {
        for (sample, &value) in out.iter_mut().zip(input.iter().step_by(step)) {
            *sample = value;
        }
        power_of_two(out, tw);
        return;
    }
    // Put the radix-3 stages first so that an entire power-of-two lane
    // can use the iterative kernel, including in the 6144-point acquisition FFT.
    let radix = if n % 3 == 0 {
        3
    } else if n % 2 == 0 {
        2
    } else if n % 5 == 0 {
        5
    } else {
        n
    };
    let width = n / radix;
    if width == 1 && radix > 3 {
        odd_dft(input, out, scratch, step, tw);
        return;
    }
    for lane in 0..radix {
        let p = lane * width;
        let scratch = if scratch.is_empty() {
            &mut [][..]
        } else {
            &mut scratch[p..p + width]
        };
        transform(
            &input[lane * step..],
            &mut out[p..p + width],
            scratch,
            step * radix,
            tw,
        );
    }
    if radix == 2 {
        for k in 0..width {
            let even = out[k];
            let odd = out[k + width] * tw[k * step];
            out[k] = even + odd;
            out[k + width] = even - odd;
        }
    } else if radix == 3 {
        const ROOT_IM: f32 = 0.866_025_4;
        for k in 0..width {
            let a = out[k];
            let b = out[k + width] * tw[k * step];
            let c = out[k + 2 * width] * tw[2 * k * step];
            let sum = b + c;
            let side = a - sum * 0.5;
            let difference = b - c;
            let turn = Cplx::new(difference.im * ROOT_IM, -difference.re * ROOT_IM);
            out[k] = a + sum;
            out[k + width] = side + turn;
            out[k + 2 * width] = side - turn;
        }
    } else {
        for k in 0..n {
            let mut sum = Cplx::new(0.0, 0.0);
            for lane in 0..radix {
                sum += out[(k % width) + lane * width] * tw[(k * step * lane) % tw.len()];
            }
            scratch[k] = sum;
        }
        out.copy_from_slice(&scratch[..n]);
    }
}

/// Direct odd-length leaf with conjugate twiddle pairs. Computing bins
/// k and N-k together halves the number of dot products, and an index
/// recurrence avoids remainder instructions inside the dot product.
fn odd_dft(input: &[Cplx], output: &mut [Cplx], scratch: &mut [Cplx], step: usize, tw: &[Cplx]) {
    let half = output.len() / 2;
    let (sums, differences) = scratch[..2 * half].split_at_mut(half);
    let mut dc = input[0];
    for (index, (sum, difference)) in sums.iter_mut().zip(differences.iter_mut()).enumerate() {
        let k = index + 1;
        let forward = input[k * step];
        let reverse = input[(output.len() - k) * step];
        *sum = forward + reverse;
        *difference = forward - reverse;
        dc += *sum;
    }
    output[0] = dc;
    for k in 1..=half {
        let stride = k * step;
        let mut phase = stride;
        let mut even = input[0];
        let mut odd = Cplx::default();
        for (&sum, &difference) in sums.iter().zip(differences.iter()) {
            let weight = tw[phase];
            even += sum * weight.re;
            odd += difference * weight.im;
            phase += stride;
            if phase >= tw.len() {
                phase -= tw.len();
            }
        }
        let turn = Cplx::new(-odd.im, odd.re);
        output[k] = even + turn;
        output[output.len() - k] = even - turn;
    }
}
