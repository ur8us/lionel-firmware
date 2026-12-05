#![allow(unused_imports)]
//! Soft-input Viterbi decoder for the punctured DRM convolutional code
//! (maximum-likelihood sequence estimation, as Dream's `CViterbiDecoder`).
//!
//! The encoder starts and ends in the all-zero state (six zero tail bits), so the
//! trellis is initialised in state 0 and traced back from state 0.

use super::BitMetric;
use super::conv::{MOTHER_WORDS, mother_output};
use crate::tables::{CONSTRAINT_LENGTH, GENERATORS, NUM_STATES, PunctureMask};
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;

/// Reusable decoder; keeps its decision memory between calls to avoid reallocating.
#[derive(Debug, Default)]
pub struct ViterbiDecoder {
    /// One bit per state per trellis step: which predecessor won.
    pub(super) decisions: Vec<u64>,
}

/// Mother-code outputs for the lower predecessor with input bit zero.
pub(super) const fn output_table() -> [u8; NUM_STATES / 2] {
    let mut t = [0; NUM_STATES / 2];
    let mut pred = 0;
    while pred < t.len() {
        let reg = (pred << 1) as u8;
        t[pred] = mother_output(reg, 0) | mother_output(reg, 1) << 1
            | mother_output(reg, 2) << 2;
        pred += 1;
    }
    t
}

// Changing either the newest or the oldest bit flips all three outputs.
const _: () = {
    let endpoints = (1 << (CONSTRAINT_LENGTH - 1)) | 1;
    assert!(GENERATORS[0] & endpoints == endpoints);
    assert!(GENERATORS[1] & endpoints == endpoints);
    assert!(GENERATORS[2] & endpoints == endpoints);
};

#[cfg(all(target_arch = "arm", target_abi = "eabihf", target_os = "none"))]
#[inline(always)]
fn survivor_word(
    lower: &[f32; 16],
    upper: &[f32; 16],
    next: &mut [f32; 32],
    words: &[f32; 8],
    labels: &[u8; 16],
) -> u32 {
    let decision: u32;
    // SAFETY: Each iteration reads one predecessor from each input array,
    // uses a three-bit label from output_table(), and writes two successors.
    // The same FP comparison supplies the minimum and the traceback bit.
    unsafe {
        core::arch::asm!(
            ".cpu cortex-m33",
            ".fpu fpv5-sp-d16",
            "movs {decision}, #0",
            "2:",
            "ldrb {branch}, [{labels}], #1",
            "add {address}, {words}, {branch}, lsl #2",
            "vldr s4, [{address}]",
            "eor {branch}, {branch}, #7",
            "add {address}, {words}, {branch}, lsl #2",
            "vldr s5, [{address}]",
            "vldmia {lower}!, {{s0}}",
            "vldmia {upper}!, {{s1}}",
            "vadd.f32 s2, s0, s4",
            "vadd.f32 s3, s1, s5",
            "vadd.f32 s6, s0, s5",
            "vadd.f32 s7, s1, s4",
            "lsrs {decision}, {decision}, #2",
            "vcmp.f32 s2, s3",
            "vmrs APSR_nzcv, FPSCR",
            "vselgt.f32 s2, s3, s2",
            "it gt",
            "orrgt {decision}, {decision}, #0x40000000",
            "vcmp.f32 s6, s7",
            "vmrs APSR_nzcv, FPSCR",
            "vselgt.f32 s3, s7, s6",
            "it gt",
            "orrgt {decision}, {decision}, #0x80000000",
            "vstmia {next}!, {{s2-s3}}",
            "subs {count}, {count}, #1",
            "bne 2b",
            lower = inout(reg) lower.as_ptr() => _,
            upper = inout(reg) upper.as_ptr() => _,
            next = inout(reg) next.as_mut_ptr() => _,
            words = in(reg) words.as_ptr(),
            labels = inout(reg) labels.as_ptr() => _,
            count = inout(reg) 16u32 => _,
            decision = out(reg) decision,
            branch = out(reg) _,
            address = out(reg) _,
            out("s0") _, out("s1") _, out("s2") _, out("s3") _,
            out("s4") _, out("s5") _, out("s6") _, out("s7") _,
            options(nostack),
        );
    }
    decision
}

impl ViterbiDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Accept raw decisions only if they form an exact terminated codeword.
    pub(crate) fn verify_hard(coded: &[u8], masks: &[PunctureMask], out: &mut Vec<u8>) -> bool {
        Self::verify_bits(coded.iter().copied(), masks, out)
    }

    pub(crate) fn verify_bits(
        mut bits: impl Iterator<Item = u8>, masks: &[PunctureMask], out: &mut Vec<u8>,
    ) -> bool {
        let Some(data_bits) = masks.len().checked_sub(CONSTRAINT_LENGTH - 1) else {
            return false;
        };
        let mut register = 0u8;
        out.clear();
        out.reserve(masks.len());
        for (step, &mask) in masks.iter().enumerate() {
            if mask == 0 {
                return false;
            }
            let first = mask.trailing_zeros() as usize;
            register = (register << 1) & 0x7f;
            let Some(first_bit) = bits.next() else {
                return false;
            };
            let input = first_bit ^ ((MOTHER_WORDS[usize::from(register)] >> first) & 1);
            register |= input;
            let word = MOTHER_WORDS[usize::from(register)];
            let mut rest = mask & (mask - 1);
            while rest != 0 {
                let tap = rest.trailing_zeros() as usize;
                if bits.next() != Some((word >> tap) & 1) {
                    return false;
                }
                rest &= rest - 1;
            }
            if step < data_bits {
                out.push(input);
            } else if input != 0 {
                return false;
            }
        }
        bits.next().is_none()
    }

    /// The maximum-likelihood result is trivial when every received hard
    /// decision matches a terminated codeword. An erased output adds the
    /// same cost either way, provided another output determines the step.
    pub fn exact(metrics: &[BitMetric], masks: &[PunctureMask], out: &mut Vec<u8>) -> Option<f32> {
        let data_bits = masks.len().checked_sub(CONSTRAINT_LENGTH - 1)?;
        out.clear();
        let mut costs = metrics.iter();
        let mut reg = 0u8;
        let mut total = 0.0;
        for (step, &mask) in masks.iter().enumerate() {
            if mask == 0 {
                return None;
            }
            reg = (reg << 1) & 0x7f;
            let mut input = None;
            for tap in 0..6 {
                if mask & (1 << tap) == 0 {
                    continue;
                }
                let cost = costs.next()?;
                let hard = if cost.to0 < cost.to1 {
                    total += cost.to0;
                    0
                } else if cost.to1 < cost.to0 {
                    total += cost.to1;
                    1
                } else if cost.to0 == cost.to1 && cost.to0.is_finite() {
                    total += cost.to0;
                    continue;
                } else {
                    return None;
                };
                // Every generator includes the current bit (tap 0).
                let expected = hard ^ mother_output(reg, tap);
                if input.is_some_and(|v| v != expected) {
                    return None;
                }
                input = Some(expected);
            }
            let input = input?;
            reg |= input;
            if step < data_bits {
                out.push(input);
            } else if input != 0 {
                return None;
            }
        }
        costs
            .next()
            .is_none()
            .then_some(total / metrics.len().max(1) as f32)
    }

    /// Decode. `metrics` holds one entry per *transmitted* coded bit, in encoder
    /// output order; `masks` is the puncturing table (one per input bit incl. tail).
    /// Returns the decoded information bits (tail removed) in `out` and the final
    /// path metric normalised by the number of coded bits (a reliability measure —
    /// lower is better).
    // Keep trellis instructions in SRAM while the decoder reads data through XIP.
    #[cfg_attr(
        all(target_arch = "arm", target_os = "none"),
        inline(never),
        unsafe(link_section = ".data.drm_viterbi")
    )]
    pub fn decode(
        &mut self,
        metrics: &[BitMetric],
        masks: &[PunctureMask],
        out: &mut Vec<u8>,
    ) -> f32 {
        let steps = masks.len();
        let num_bits = steps.saturating_sub(CONSTRAINT_LENGTH - 1);
        const OUTPUTS: [u8; NUM_STATES / 2] = output_table();

        self.decisions.clear();
        self.decisions.reserve(steps);

        const INF: f32 = 1e30;
        let mut first = [INF; NUM_STATES];
        let mut second = [0.0; NUM_STATES];
        let (mut old, mut new) = (&mut first, &mut second);
        old[0] = 0.0;
        let mut pos = 0usize;
        // Branch metric of each of the eight possible output words for this step.
        let mut word_metric = [0.0f32; 8];

        for &mask in masks {
            // Gather the soft values of the outputs actually transmitted.
            let mut m = [BitMetric::ERASURE; 3];
            for (j, mj) in m.iter_mut().enumerate() {
                if mask & (1 << j) != 0 {
                    *mj = metrics.get(pos).copied().unwrap_or(BitMetric::ERASURE);
                    pos += 1;
                }
            }
            // The last three generator polynomials repeat the first three.
            for (repeated, mj) in m.iter_mut().enumerate() {
                if mask & (1 << (repeated + 3)) != 0 {
                    let value = metrics.get(pos).copied().unwrap_or(BitMetric::ERASURE);
                    mj.to0 += value.to0;
                    mj.to1 += value.to1;
                    pos += 1;
                }
            }
            for (w, wm) in word_metric.iter_mut().enumerate() {
                let mut acc = 0.0;
                for (j, mj) in m.iter().enumerate() {
                    acc += if (w >> j) & 1 == 0 { mj.to0 } else { mj.to1 };
                }
                *wm = acc;
            }

            #[cfg(all(target_arch = "arm", target_abi = "eabihf", target_os = "none"))]
            let dec = {
                let (first, second) = new.split_at_mut(32);
                let low = survivor_word(
                    old[..16].try_into().unwrap(),
                    old[32..48].try_into().unwrap(),
                    first.try_into().unwrap(),
                    &word_metric,
                    OUTPUTS[..16].try_into().unwrap(),
                );
                let high = survivor_word(
                    old[16..32].try_into().unwrap(),
                    old[48..].try_into().unwrap(),
                    second.try_into().unwrap(),
                    &word_metric,
                    OUTPUTS[16..].try_into().unwrap(),
                );
                u64::from(low) | (u64::from(high) << 32)
            };
            #[cfg(not(all(target_arch = "arm", target_abi = "eabihf", target_os = "none")))]
            let dec = {
                let mut dec = 0u64;
                let (lower, upper) = old.split_at(NUM_STATES / 2);
                for (((pair, &low), &high), output) in
                    new.chunks_exact_mut(2).zip(lower).zip(upper).zip(OUTPUTS)
                {
                    // The two successors share both predecessors and use
                    // complementary output costs in reverse order.
                    let branch = word_metric[usize::from(output)];
                    let complement = word_metric[usize::from(output ^ 7)];
                    let (even0, even1) = (low + branch, high + complement);
                    let (odd0, odd1) = (low + complement, high + branch);
                    let even = even1 < even0;
                    let odd = odd1 < odd0;
                    pair[0] = if even { even1 } else { even0 };
                    pair[1] = if odd { odd1 } else { odd0 };
                    dec = (dec >> 2) | (u64::from(even) << 62) | (u64::from(odd) << 63);
                }
                dec
            };
            self.decisions.push(dec);
            // Swap the references so no path costs are copied between steps.
            core::mem::swap(&mut old, &mut new);
        }

        // Trace back from state 0. The decision at step t is the bit shifted out of
        // the register, i.e. the input bit of step t − 6.
        out.clear();
        out.resize(num_bits, 0);
        let mut state = 0usize;
        for i in 0..num_bits {
            let step = steps - 1 - i;
            let bit = ((self.decisions[step] >> state) & 1) as usize;
            state = (state >> 1) | (bit << 5);
            out[num_bits - 1 - i] = bit as u8;
        }
        old[0] / pos.max(1) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fec::conv::encode;
    use crate::fec::puncture::{PunctureSpec, TailRule, mask_table};

    fn hard_metrics(bits: &[u8]) -> Vec<BitMetric> {
        bits.iter()
            .map(|&b| {
                if b == 0 {
                    BitMetric { to0: 0.0, to1: 1.0 }
                } else {
                    BitMetric { to0: 1.0, to1: 0.0 }
                }
            })
            .collect()
    }

    fn spec(bits_a: usize, bits_b: usize, rate_a: usize, rate_b: usize) -> PunctureSpec {
        PunctureSpec {
            n1: 100,
            n2: 400,
            bits_a,
            bits_b,
            rate_a,
            rate_b,
            level: 0,
            tail_rule: TailRule::Standard,
            is_fac: false,
        }
    }

    #[test]
    fn decodes_every_code_rate_error_free() {
        for rate in 0..13 {
            let s = spec(96, 500, rate, rate);
            let masks = mask_table(&s);
            let bits: Vec<u8> = (0..596u32)
                .map(|i| (i.wrapping_mul(2654435761) >> 7) as u8 & 1)
                .collect();
            let mut coded = Vec::new();
            encode(&bits, &masks, &mut coded);
            let mut dec = ViterbiDecoder::new();
            let mut out = Vec::new();
            dec.decode(&hard_metrics(&coded), &masks, &mut out);
            assert_eq!(out, bits, "rate index {rate}");
        }
    }

    #[test]
    fn exact_decoding_recovers_from_redundant_erased_outputs() {
        let bits = [1, 0, 0, 1, 0, 1, 1, 0];
        let masks = [0b000_111; 14];
        let mut coded = Vec::new();
        encode(&bits, &masks, &mut coded);
        let mut costs = hard_metrics(&coded);
        for group in costs.chunks_exact_mut(3) {
            group[0] = BitMetric { to0: 0.2, to1: 0.2 };
        }
        let mut soft = Vec::new();
        let mut exact = Vec::new();
        let reference = ViterbiDecoder::new().decode(&costs, &masks, &mut soft);
        let direct = ViterbiDecoder::exact(&costs, &masks, &mut exact).unwrap();
        assert_eq!(exact, bits);
        assert_eq!(exact, soft);
        assert!((reference - direct).abs() < 1e-6);
        costs[3..6].fill(BitMetric::ERASURE);
        assert!(ViterbiDecoder::exact(&costs, &masks, &mut exact).is_none());
    }

    #[test]
    fn corrects_scattered_errors_at_rate_half() {
        let s = spec(0, 1000, 4, 4);
        let masks = mask_table(&s);
        let bits: Vec<u8> = (0..1000u32).map(|i| ((i * 40503) >> 3) as u8 & 1).collect();
        let mut coded = Vec::new();
        encode(&bits, &masks, &mut coded);
        for i in (5..coded.len()).step_by(29) {
            coded[i] ^= 1;
        }
        let mut out = Vec::new();
        ViterbiDecoder::new().decode(&hard_metrics(&coded), &masks, &mut out);
        assert_eq!(out, bits);
    }
}
