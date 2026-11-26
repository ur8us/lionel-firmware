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
            radix2(data, &self.twiddles);
            return;
        }
        transform(data, &mut self.output, &mut self.scratch, 1, &self.twiddles);
        data.copy_from_slice(&self.output);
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

fn radix2(data: &mut [Cplx], twiddles: &[Cplx]) {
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
    let mut width = 2;
    while width <= n {
        let half = width / 2;
        let stride = twiddles.len() / width;
        for pair in data.chunks_exact_mut(width) {
            let (even, odd) = pair.split_at_mut(half);
            for ((a, b), &w) in even
                .iter_mut()
                .zip(odd)
                .zip(twiddles.iter().step_by(stride))
            {
                let o = *b * w;
                *b = *a - o;
                *a += o;
            }
        }
        width *= 2;
    }
}

fn transform(input: &[Cplx], out: &mut [Cplx], scratch: &mut [Cplx], step: usize, tw: &[Cplx]) {
    let n = out.len();
    if n.is_power_of_two() {
        for (sample, &value) in out.iter_mut().zip(input.iter().step_by(step)) {
            *sample = value;
        }
        radix2(out, tw);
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
