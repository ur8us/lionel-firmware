use super::{Cplx, GUARD, N, SYMBOL};

const LANES: usize = 10;
const ROWS: usize = N / LANES;
type Row = [Cplx; LANES];

/// Prime-factor transform for the coprime axes 5 × 2 × 27. Only the two
/// nontrivial stages within the 27-point axis need cross-term rotations.
pub(super) struct SymbolFft {
    scratch: [Row; ROWS],
    radix9: [[Cplx; 2]; 2],
    radix27: [[Cplx; 2]; 8],
}

impl Default for SymbolFft {
    fn default() -> Self {
        Self {
            scratch: [[Cplx::default(); LANES]; ROWS],
            radix9: radix3_twiddles(),
            radix27: radix3_twiddles(),
        }
    }
}

fn radix3_twiddles<const ROTATIONS: usize>() -> [[Cplx; 2]; ROTATIONS] {
    core::array::from_fn(|k| [twiddle(k + 1, 3 * (ROTATIONS + 1)), twiddle(2 * (k + 1), 3 * (ROTATIONS + 1))])
}

fn twiddle(k: usize, size: usize) -> Cplx {
    let angle = -core::f32::consts::TAU * (k as f32 / size as f32);
    Cplx::new(libm::cosf(angle), libm::sinf(angle))
}

#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_e_fft_table"))]
static SAMPLE_ORDER: [[u16; LANES]; ROWS] = {
    let mut map = [[0; LANES]; ROWS];
    let mut row = 0;
    while row < ROWS {
        // Reverse the base-three digits before the radix-three stages.
        let c = 9 * (row % 3) + 3 * (row / 3 % 3) + row / 9;
        let mut lane = 0;
        while lane < LANES {
            // Good's input map for axes a mod 5, b mod 2, c mod 27.
            map[row][lane] = ((54 * (lane % 5) + 135 * (lane / 5) + 10 * c) % N) as u16;
            lane += 1;
        }
        row += 1;
    }
    map
};

#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_e_fft_table"))]
static BIN_ORDER: [[u16; LANES]; ROWS] = {
    let mut map = [[0; LANES]; ROWS];
    let mut row = 0;
    while row < ROWS {
        let mut lane = 0;
        while lane < LANES {
            // Invert k mod 5, k mod 2 and k mod 27 to find the natural bin.
            map[row][lane] = ((216 * (lane % 5) + 135 * (lane / 5) + 190 * row) % N) as u16;
            lane += 1;
        }
        row += 1;
    }
    map
};

impl SymbolFft {
    pub(super) fn forward(
        &mut self,
        ring: &[Cplx; SYMBOL],
        phase: usize,
        correction: &[Cplx; N],
        carriers: &mut [Cplx; N],
    ) {
        let start = (phase + GUARD) % SYMBOL;
        for (row, order) in self.scratch.iter_mut().zip(&SAMPLE_ORDER) {
            for (value, &sample) in row.iter_mut().zip(order) {
                let sample = usize::from(sample);
                let index = start + sample;
                let index = if index < SYMBOL { index } else { index - SYMBOL };
                *value = ring[index] * correction[sample];
            }
            let (even, odd) = row.split_at_mut(5);
            radix5(even);
            radix5(odd);
            for (a, b) in even.iter_mut().zip(odd) {
                let sum = *a + *b;
                *b = *a - *b;
                *a = sum;
            }
        }

        for rows in self.scratch.as_chunks_mut::<3>().0 {
            let [first, second, third] = rows;
            radix3_row(first, second, third);
        }
        for rows in self.scratch.as_chunks_mut::<9>().0 {
            for k in 1..3 {
                rotate3(rows, 3, k, self.radix9[k - 1]);
            }
            for k in 0..3 {
                let [a, b, c] = rows.get_disjoint_mut([k, k + 3, k + 6]).unwrap();
                radix3_row(a, b, c);
            }
        }
        for k in 1..9 {
            rotate3(&mut self.scratch, 9, k, self.radix27[k - 1]);
        }
        let [first, second, third] = self.scratch.as_chunks::<9>().0 else { unreachable!() };
        for (k, ((a, b), c)) in first.iter().zip(second).zip(third).enumerate() {
            for lane in 0..LANES {
                let (lo, mid, hi) = radix3(a[lane], b[lane], c[lane]);
                carriers[usize::from(BIN_ORDER[k][lane])] = lo;
                carriers[usize::from(BIN_ORDER[k + 9][lane])] = mid;
                carriers[usize::from(BIN_ORDER[k + 18][lane])] = hi;
            }
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_fft"))]
#[cfg_attr(not(target_arch = "arm"), inline)]
fn rotate3(rows: &mut [Row], width: usize, k: usize, [w1, w2]: [Cplx; 2]) {
    let [second, third] = rows.get_disjoint_mut([k + width, k + 2 * width]).unwrap();
    for (b, c) in second.iter_mut().zip(third) {
        *b *= w1;
        *c *= w2;
    }
}

#[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_fft"))]
#[cfg_attr(not(target_arch = "arm"), inline)]
fn radix3_row(first: &mut Row, second: &mut Row, third: &mut Row) {
    for ((a, b), c) in first.iter_mut().zip(second).zip(third) {
        (*a, *b, *c) = radix3(*a, *b, *c);
    }
}

#[inline]
fn radix3(a: Cplx, b: Cplx, c: Cplx) -> (Cplx, Cplx, Cplx) {
    const ROOT_IM: f32 = 0.866_025_4;
    let sum = b + c;
    let side = a - sum * 0.5;
    let difference = b - c;
    let turn = Cplx::new(difference.im * ROOT_IM, -difference.re * ROOT_IM);
    (a + sum, side + turn, side - turn)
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
        let mut fft = SymbolFft::default();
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
