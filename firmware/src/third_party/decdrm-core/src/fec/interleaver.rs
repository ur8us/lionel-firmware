#![allow(unused_imports)]
//! Pseudo-random block interleavers (ES 201 980 §7.3.3 bit-wise interleaving and
//! §7.6 MSC cell interleaving), and the bit interleaver built from them.

use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;
/// Permutation Π of 0..`size` from the DRM interleaver rule:
/// `s = 2^⌈log₂ size⌉`, `q = s/4 − 1`, `Π(0) = 0`,
/// `Π(i) = (t₀·Π(i−1) + q) mod s`, re-applied while `Π(i) ≥ size`.
///
/// Note: Dream computes `s` as the next power of two strictly *greater* than the
/// highest set bit, which differs from the standard only when `size` is itself a
/// power of two; we follow the standard.
pub fn permutation(size: usize, t0: usize) -> Vec<usize> {
    Permutation::new(size, t0).collect()
}

#[derive(Debug, Clone)]
pub(super) struct Permutation {
    size: usize,
    multiplier: usize,
    mask: usize,
    addend: usize,
    remaining: usize,
    next: usize,
}

impl Permutation {
    pub(super) fn new(size: usize, multiplier: usize) -> Self {
        let modulo = size.next_power_of_two();
        Self {
            size,
            multiplier,
            mask: modulo - 1,
            addend: (modulo / 4).saturating_sub(1),
            remaining: size,
            next: 0,
        }
    }
}

impl Iterator for Permutation {
    type Item = usize;

    #[inline]
    fn next(&mut self) -> Option<usize> {
        if self.remaining == 0 {
            return None;
        }
        let current = self.next;
        self.remaining -= 1;
        if self.remaining == 0 {
            return Some(current);
        }
        let mut value = self.multiplier.wrapping_mul(current).wrapping_add(self.addend) & self.mask;
        while value >= self.size {
            value = self.multiplier.wrapping_mul(value).wrapping_add(self.addend) & self.mask;
        }
        self.next = value;
        Some(current)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.remaining, Some(self.remaining))
    }
}

/// Bit interleaver of one MLC level, with two independent permutation blocks.
#[derive(Debug, Clone)]
pub struct BitInterleaver {
    n1: usize,
    n2: usize,
    t0: usize,
}

impl BitInterleaver {
    pub fn new(n1: usize, n2: usize, t0: usize) -> Self {
        Self { n1, n2, t0 }
    }

    pub fn len(&self) -> usize {
        self.n1 + self.n2
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Iterate transmitted positions' indices in the decoder's bit order.
    pub(crate) fn positions(&self) -> impl Iterator<Item = usize> {
        let start = self.n1;
        Permutation::new(start, self.t0)
            .chain(Permutation::new(self.n2, self.t0).map(move |v| start + v))
    }

    /// Transmit direction: `out[i] = in[Π(i)]` within each block.
    pub fn interleave<T: Copy>(&self, data: &mut [T]) {
        let data = &mut data[..self.len()];
        let tmp: Vec<T> = self.positions().map(|i| data[i]).collect();
        data.copy_from_slice(&tmp);
    }

    /// Receive direction: `out[Π(i)] = in[i]` within each block.
    pub fn deinterleave<T: Copy>(&self, data: &mut [T]) {
        let data = &mut data[..self.len()];
        let source = data.to_vec();
        for (i, value) in self.positions().zip(source) {
            data[i] = value;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn permutations_are_bijective() {
        // The rule needs s ≥ 8 (q ≥ 1); real block sizes are in the hundreds or more.
        for size in [64usize, 100, 1024, 1025, 2337, 4000] {
            for t0 in [5, 13, 21] {
                let mut p = permutation(size, t0);
                p.sort_unstable();
                assert!(
                    p.iter().enumerate().all(|(i, &v)| i == v),
                    "size {size} t0 {t0}"
                );
            }
        }
    }

    #[test]
    fn interleave_round_trip() {
        let il = BitInterleaver::new(37, 1000, 21);
        let orig: Vec<u32> = (0..1037).collect();
        let mut d = orig.clone();
        il.interleave(&mut d);
        assert_ne!(d, orig);
        il.deinterleave(&mut d);
        assert_eq!(d, orig);
    }
}
