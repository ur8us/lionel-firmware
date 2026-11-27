use super::{Cplx, GUARD, N, SYMBOL};

/// Fixed-size Mode E transform. Its small twiddle tables live with the
/// front end in SRAM. The stages operate in-place after loading the symbol.
pub(super) struct SymbolFft {
    radix2: [Cplx; 5],
    radix3_first: [[Cplx; 2]; 10],
    radix3_second: [[Cplx; 2]; 30],
    radix3_last: [[Cplx; 2]; 90],
}

impl Default for SymbolFft {
    fn default() -> Self {
        Self {
            radix2: core::array::from_fn(|k| twiddle(k, 10)),
            radix3_first: radix3_twiddles(),
            radix3_second: radix3_twiddles(),
            radix3_last: radix3_twiddles(),
        }
    }
}

fn radix3_twiddles<const WIDTH: usize>() -> [[Cplx; 2]; WIDTH] {
    core::array::from_fn(|k| [twiddle(k, 3 * WIDTH), twiddle(2 * k, 3 * WIDTH)])
}

fn twiddle(k: usize, size: usize) -> Cplx {
    let angle = -core::f32::consts::TAU * (k as f32 / size as f32);
    Cplx::new(libm::cosf(angle), libm::sinf(angle))
}

#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_e_fft_table"))]
static SAMPLE_ORDER: [u16; N] = {
    let mut order = [0; N];
    let mut k = 0;
    while k < N {
        // Reverse the mixed-radix digits for the 5, 2, 3, 3, 3 stages.
        let sample = 54 * (k % 5) + 27 * (k / 5 % 2) + 9 * (k / 10 % 3) + 3 * (k / 30 % 3) + k / 90;
        order[k] = sample as u16;
        k += 1;
    }
    order
};

impl SymbolFft {
    pub(super) fn forward(
        &self,
        ring: &[Cplx; SYMBOL],
        phase: usize,
        correction: &[Cplx; N],
        carriers: &mut [Cplx; N],
    ) {
        let start = (phase + GUARD) % SYMBOL;
        for (carrier, &sample) in carriers.iter_mut().zip(&SAMPLE_ORDER) {
            let sample = usize::from(sample);
            let index = start + sample;
            let index = if index < SYMBOL {
                index
            } else {
                index - SYMBOL
            };
            *carrier = ring[index] * correction[sample];
        }

        for chunk in carriers.chunks_exact_mut(10) {
            let (even, odd) = chunk.split_at_mut(5);
            radix5(even);
            radix5(odd);
            for ((a, b), &w) in even.iter_mut().zip(odd).zip(&self.radix2) {
                let rotated = *b * w;
                *b = *a - rotated;
                *a += rotated;
            }
        }
        radix3(carriers, &self.radix3_first);
        radix3(carriers, &self.radix3_second);
        radix3(carriers, &self.radix3_last);
    }
}

#[inline]
fn radix3<const WIDTH: usize>(samples: &mut [Cplx; N], twiddles: &[[Cplx; 2]; WIDTH]) {
    const ROOT_IM: f32 = 0.866_025_4;
    for chunk in samples.chunks_exact_mut(3 * WIDTH) {
        let (first, rest) = chunk.split_at_mut(WIDTH);
        let (second, third) = rest.split_at_mut(WIDTH);
        for (((a, b), c), &[w1, w2]) in first.iter_mut().zip(second).zip(third).zip(twiddles) {
            let b_rotated = *b * w1;
            let c_rotated = *c * w2;
            let sum = b_rotated + c_rotated;
            let side = *a - sum * 0.5;
            let difference = b_rotated - c_rotated;
            let turn = Cplx::new(difference.im * ROOT_IM, -difference.re * ROOT_IM);
            *a += sum;
            *b = side + turn;
            *c = side - turn;
        }
    }
}

#[inline]
fn radix5(samples: &mut [Cplx]) {
    const COS_72: f32 = 0.309_017;
    const COS_144: f32 = -0.809_017;
    const SIN_72: f32 = 0.951_056_54;
    const SIN_144: f32 = 0.587_785_24;

    let dc = samples[0];
    let outer_sum = samples[1] + samples[4];
    let inner_sum = samples[2] + samples[3];
    let outer_diff = samples[1] - samples[4];
    let inner_diff = samples[2] - samples[3];
    let first = dc + outer_sum * COS_72 + inner_sum * COS_144;
    let second = dc + outer_sum * COS_144 + inner_sum * COS_72;
    let pair_one = outer_diff * SIN_72 + inner_diff * SIN_144;
    let pair_two = outer_diff * SIN_144 - inner_diff * SIN_72;
    let turn_one = Cplx::new(pair_one.im, -pair_one.re);
    let turn_two = Cplx::new(pair_two.im, -pair_two.re);
    samples[0] = dc + outer_sum + inner_sum;
    samples[1] = first + turn_one;
    samples[2] = second + turn_two;
    samples[3] = second - turn_two;
    samples[4] = first - turn_one;
}

#[cfg(test)]
mod tests {
    use super::*;
    use decdrm_embedded_core::dsp::fft::Fft;

    #[test]
    fn symbol_fft_matches_generic_fft_at_ring_wrap() {
        let mut seed = 61u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) as f32 / 65_536.0 - 0.5
        };
        let ring = core::array::from_fn(|_| Cplx::new(noise(), noise()));
        let correction = core::array::from_fn(|k| twiddle(k, 1_173));
        let fft = SymbolFft::default();
        let mut reference = Fft::new(N);
        for phase in [0, GUARD, SYMBOL - GUARD, SYMBOL - 1] {
            let mut carriers = [Cplx::default(); N];
            let mut expected: [Cplx; N] =
                core::array::from_fn(|k| ring[(phase + GUARD + k) % SYMBOL] * correction[k]);
            fft.forward(&ring, phase, &correction, &mut carriers);
            reference.forward(&mut expected);
            for (value, reference) in carriers.iter().zip(expected) {
                assert!((*value - reference).norm_sqr() < 1e-9);
            }
        }
    }
}
