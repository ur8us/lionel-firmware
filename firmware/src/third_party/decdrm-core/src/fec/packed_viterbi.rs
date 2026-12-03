//! Viterbi search with two successor costs computed in parallel.
//! Periodic normalization keeps all accumulated costs within the 16-bit lanes.
use super::viterbi::{ViterbiDecoder, output_table};
use super::{BitMetric, conv::MOTHER_WORDS};
use crate::tables::{CONSTRAINT_LENGTH, NUM_STATES, PunctureMask};
use alloc::vec::Vec;

const PAIRS: usize = NUM_STATES / 2;
const LABELS: [u8; PAIRS] = output_table();
const COST_START: u16 = 0x4000;
const NORMALIZE_EVERY: usize = 32;
// At most six signed weights of magnitude 255 contribute per step. Any
// state can reach any other in six steps, so the spread after those steps
// is at most 6 * 6 * 255. Even the larger initial spread has 32 steps of
// headroom before the next normalization.
const _: () = {
    assert!((CONSTRAINT_LENGTH - 1) * 6 * 255 < COST_START as usize);
    assert!(COST_START as usize + NORMALIZE_EVERY * 6 * 255 <= u16::MAX as usize);
};

#[cfg(all(target_arch = "arm", target_abi = "eabihf", target_os = "none"))]
#[inline(always)]
fn survivors<const BASE: usize>(
    lower: &[u16; 16],
    upper: &[u16; 16],
    next: &mut [u32; 16],
    words: &[[u32; 2]; 8],
) -> u32 {
    let decisions: u32;
    // SAFETY: The four pointers address fixed-size arrays. The lower
    // and upper slices belong to the aligned States union. Each iteration
    // reads two predecessor pairs and writes the next four 16-bit costs.
    unsafe {
        core::arch::asm!(
            ".cpu cortex-m33",
            "movs {decisions}, #0",
            ".set .Ldrm_shift, 0",
            ".irp label,{l0},{l2},{l4},{l6},{l8},{l10},{l12},{l14}",
            "ldr {lo}, [{lower}], #4",
            "ldr {hi}, [{upper}], #4",
            "ldrd {even}, {odd}, [{words}, #\\label]",
            "uadd16 {low_result}, {lo}, {even}",
            "uadd16 {high_result}, {hi}, {odd}",
            "uadd16 {lo}, {lo}, {odd}",
            "usub16 {odd}, {high_result}, {low_result}",
            "sel {low_result}, {low_result}, {high_result}",
            "sel {odd}, {zero}, {flags}",
            "uadd16 {hi}, {hi}, {even}",
            "usub16 {high_result}, {hi}, {lo}",
            "sel {lo}, {lo}, {hi}",
            "sel {even}, {zero}, {flags}",
            "orr {odd}, {odd}, {even}, lsl #1",
            "usad8 {odd}, {odd}, {zero}",
            "orr {decisions}, {decisions}, {odd}, lsl #.Ldrm_shift",
            ".set .Ldrm_shift, .Ldrm_shift + 4",
            "pkhbt {hi}, {low_result}, {lo}, lsl #16",
            "pkhtb {lo}, {lo}, {low_result}, asr #16",
            "strd {hi}, {lo}, [{next}], #8",
            ".endr",
            lower=inout(reg) lower.as_ptr()=>_,
            upper=inout(reg) upper.as_ptr()=>_,
            next=inout(reg) next.as_mut_ptr()=>_,
            words=in(reg) words.as_ptr(),
            flags=in(reg) 0x0004_0001u32,
            zero=in(reg) 0u32,
            l0=const (LABELS[BASE + 0] as usize * 8),
            l2=const (LABELS[BASE + 2] as usize * 8),
            l4=const (LABELS[BASE + 4] as usize * 8),
            l6=const (LABELS[BASE + 6] as usize * 8),
            l8=const (LABELS[BASE + 8] as usize * 8),
            l10=const (LABELS[BASE + 10] as usize * 8),
            l12=const (LABELS[BASE + 12] as usize * 8),
            l14=const (LABELS[BASE + 14] as usize * 8),
            decisions=out(reg) decisions,
            lo=out(reg) _,
            hi=out(reg) _,
            even=out(reg) _,
            odd=out(reg) _,
            low_result=out(reg) _,
            high_result=out(reg) _,
            options(nostack),
        );
    }
    decisions
}

#[cfg(not(all(target_arch = "arm", target_abi = "eabihf", target_os = "none")))]
fn survivors<const BASE: usize>(
    lower: &[u16; 16],
    upper: &[u16; 16],
    next: &mut [u32; 16],
    words: &[[u32; 2]; 8],
) -> u32 {
    let mut decisions = 0;
    for (((&lo, &hi), target), &label) in lower.iter().zip(upper).zip(next).zip(&LABELS[BASE..BASE + 16]) {
        let [even, odd] = words[usize::from(label)];
        let w0 = even as u16;
        let w1 = odd as u16;
        let lo0 = lo + w0;
        let lo1 = lo + w1;
        let hi0 = hi + w1;
        let hi1 = hi + w0;
        let upper0 = hi0 < lo0;
        let upper1 = hi1 < lo1;
        let a = if upper0 { hi0 } else { lo0 };
        let b = if upper1 { hi1 } else { lo1 };
        *target = if cfg!(target_endian = "little") {
            u32::from(a) | (u32::from(b) << 16)
        } else {
            (u32::from(a) << 16) | u32::from(b)
        };
        decisions = (decisions >> 2) | (u32::from(upper0) << 30) | (u32::from(upper1) << 31);
    }
    decisions
}

#[repr(C)]
union States {
    scalar: [u16; NUM_STATES],
    packed: [u32; PAIRS],
}

const TRACEBACK: usize = 48;
const CHUNK: usize = 64;
const HISTORY: usize = (TRACEBACK + CHUNK).next_power_of_two();

#[inline(always)]
fn compact_pairs(mut bits: u32) -> u32 {
    bits = (bits | bits >> 1) & 0x5555_5555;
    bits = (bits | bits >> 1) & 0x3333_3333;
    bits = (bits | bits >> 2) & 0x0f0f_0f0f;
    bits = (bits | bits >> 4) & 0x00ff_00ff;
    (bits | bits >> 8) & 0x0000_ffff
}

#[inline(always)]
fn parent_set(active: u64, decisions: u64) -> u64 {
    let lower = active & !decisions;
    let upper = active & decisions;
    u64::from(compact_pairs(lower as u32))
        | (u64::from(compact_pairs((lower >> 32) as u32)) << 16)
        | (u64::from(compact_pairs(upper as u32)) << 32)
        | (u64::from(compact_pairs((upper >> 32) as u32)) << 48)
}

#[inline(always)]
fn parent(history: &[u64; HISTORY], step: usize, state: usize) -> usize {
    let origin = ((history[step % HISTORY] >> state) & 1) as usize;
    (state >> 1) | (origin << (CONSTRAINT_LENGTH - 2))
}

#[inline(never)]
fn stable_prefix(
    history: &[u64; HISTORY],
    processed: usize,
    emitted: usize,
    data: &mut [u8],
) -> Option<usize> {
    let end = processed - TRACEBACK;
    let mut active = u64::MAX;
    let mut step = processed;
    while step != end && !active.is_power_of_two() {
        step -= 1;
        active = parent_set(active, history[step % HISTORY]);
    }
    if !active.is_power_of_two() {
        return None;
    }
    let mut state = active.trailing_zeros() as usize;
    for previous in (end..step).rev() {
        state = parent(history, previous, state);
    }
    for previous in (emitted..end).rev() {
        data[previous] = (state & 1) as u8;
        state = parent(history, previous, state);
    }
    Some(end)
}

impl ViterbiDecoder {
    /// Decode bounded signed cost differences. Keep a short history until
    /// surviving paths fail to merge, then retain the undecided suffix.
    pub(crate) fn decode_packed_costs(
        &mut self,
        costs: &[i16],
        masks: &[PunctureMask],
        out: &mut Vec<u8>,
    ) -> Option<()> {
        self.decode_packed_inner::<true>(costs.iter().copied(), masks, out)
    }

    /// Scale each level's finite soft differences to the packed trellis range.
    /// Report the selected codeword's cost in the original metric units.
    pub(crate) fn decode_quantized(
        &mut self,
        metrics: &[BitMetric],
        masks: &[PunctureMask],
        weights: &mut Vec<i16>,
        out: &mut Vec<u8>,
    ) -> Option<f32> {
        let mut peak = 0.0f32;
        for metric in metrics {
            let magnitude = (metric.to1 - metric.to0).abs();
            if !magnitude.is_finite() {
                return None;
            }
            peak = peak.max(magnitude);
        }
        let scale = 255.0 / peak;
        if !scale.is_finite() {
            return None;
        }
        weights.clear();
        weights.extend(metrics.iter().map(|metric| {
            let weight = (metric.to1 - metric.to0) * scale;
            let magnitude = (weight.abs() + 0.5).clamp(1.0, 255.0) as i16;
            if weight > 0.0 { magnitude } else if weight < 0.0 { -magnitude } else { 0 }
        }));
        self.decode_packed_costs(weights, masks, out)?;

        let mut costs = metrics.iter();
        let mut register = 0usize;
        let mut total = 0.0;
        for (step, &mask) in masks.iter().enumerate() {
            let bit = usize::from(out.get(step).copied().unwrap_or(0));
            register = (register << 1 | bit) & 0x7f;
            let expected = MOTHER_WORDS[register];
            let mut remaining = mask;
            while remaining != 0 {
                let tap = remaining & remaining.wrapping_neg();
                let metric = costs.next()?;
                total += if expected & tap == 0 { metric.to0 } else { metric.to1 };
                remaining &= remaining - 1;
            }
        }
        Some(total / metrics.len().max(1) as f32)
    }

    #[cfg_attr(
        target_arch = "arm",
        inline(never),
        unsafe(link_section = ".data.drm_packed_costs")
    )]
    fn decode_packed_inner<const WINDOW: bool>(
        &mut self,
        mut coded: impl Iterator<Item = i16>,
        masks: &[PunctureMask],
        out: &mut Vec<u8>,
    ) -> Option<()> {
        let mut initial = [COST_START; NUM_STATES];
        initial[0] = 0;
        let mut a = States { scalar: initial };
        let mut b = States { packed: [0; PAIRS] };
        let (mut old, mut next) = (&mut a, &mut b);
        let mut history = [0; HISTORY];
        let size = masks.len().checked_sub(CONSTRAINT_LENGTH - 1)?;
        let mut emitted = 0;
        let mut processed = 0;
        let mut next_prefix = TRACEBACK + CHUNK;
        let mut long_history = !WINDOW;
        out.clear();
        out.resize(size, 0);
        self.decisions.clear();
        if long_history {
            self.decisions.reserve(masks.len());
        }

        for &mask in masks {
            // These puncturing patterns dominate Mode E. Read their weights
            // in transmission order without stepping through the mask.
            let mut weight = || coded.next().map(i32::from);
            let biases = match mask {
                1 => [weight()?, 0, 0],
                3 => [weight()?, weight()?, 0],
                5 => [weight()?, 0, weight()?],
                7 => [weight()?, weight()?, weight()?],
                15 => {
                    let (a, b, c) = (weight()?, weight()?, weight()?);
                    [a + weight()?, b, c]
                }
                _ => {
                    let mut sums = [0; 3];
                    let mut remaining = mask;
                    while remaining != 0 {
                        let tap = remaining.trailing_zeros() as usize;
                        sums[tap % 3] += weight()?;
                        remaining &= remaining - 1;
                    }
                    sums
                }
            };
            // Consecutive predecessors differ in register bit 1. Pack
            // their costs into the low and high lanes and calculate both
            // together. The newest bit inverts every encoder output.
            const ADJACENT: usize = ((crate::tables::GENERATORS[0] >> 1) & 1) as usize
                | ((crate::tables::GENERATORS[1] & 2) as usize)
                | ((crate::tables::GENERATORS[2] & 2) as usize) << 1;
            let choices: [[u32; 2]; 3] = core::array::from_fn(|tap| {
                let bias = biases[tap];
                let raw = [(-bias).max(0) as u32, bias.max(0) as u32];
                let high = (ADJACENT >> tap) & 1;
                [raw[0] | raw[high] << 16, raw[1] | raw[high ^ 1] << 16]
            });
            let words: [u32; 8] = core::array::from_fn(|label| {
                choices[0][label & 1] + choices[1][(label >> 1) & 1] + choices[2][label >> 2]
            });
            let paired: [[u32; 2]; 8] = core::array::from_fn(|label| [words[label], words[label ^ 7]]);

            // SAFETY: Both views cover the same initialized memory, and no
            // references to overlapping views coexist. RP2350 is little-endian.
            let previous = unsafe { &old.scalar };
            let target = unsafe { &mut next.packed };
            let (lo, hi) = target.split_at_mut(16);
            let decide_lo = survivors::<0>(
                previous[..16].try_into().unwrap(),
                previous[32..48].try_into().unwrap(),
                lo.try_into().unwrap(),
                &paired,
            );
            let decide_hi = survivors::<16>(
                previous[16..32].try_into().unwrap(),
                previous[48..].try_into().unwrap(),
                hi.try_into().unwrap(),
                &paired,
            );
            let choices = u64::from(decide_lo) | u64::from(decide_hi) << 32;
            if long_history {
                self.decisions.push(choices);
                processed += 1;
            } else {
                history[processed % HISTORY] = choices;
                processed += 1;
                if processed == next_prefix {
                    if let Some(prefix) = stable_prefix(&history, processed, emitted, out) {
                        emitted = prefix;
                        next_prefix += CHUNK;
                    } else {
                        // Every earlier emitted bit belongs to all surviving
                        // paths. Preserve costs and copy only the suffix that
                        // still needs traceback, without restarting search.
                        self.decisions.reserve(masks.len() - emitted);
                        self.decisions.extend((emitted..processed).map(|step| history[step % HISTORY]));
                        long_history = true;
                    }
                }
            }
            if processed % NORMALIZE_EVERY == 0 {
                // SAFETY: The next-state cost array is fully initialized.
                let next_costs = unsafe { &mut next.scalar };
                let minimum = *next_costs.iter().min().unwrap();
                for cost in next_costs {
                    *cost -= minimum;
                }
            }
            core::mem::swap(&mut old, &mut next);
        }
        if coded.next().is_some() {
            return None;
        }

        let mut state = 0usize;
        if long_history {
            for (offset, &decision) in self.decisions.iter().enumerate().rev() {
                let step = emitted + offset;
                if step < size {
                    out[step] = (state & 1) as u8;
                }
                let predecessor = ((decision >> state) & 1) as usize;
                state = (state >> 1) | (predecessor << (CONSTRAINT_LENGTH - 2));
            }
        } else {
            for step in (emitted..processed).rev() {
                if step < size {
                    out[step] = (state & 1) as u8;
                }
                state = parent(&history, step, state);
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fec::{
        conv,
        puncture::{PunctureSpec, TailRule, mask_table},
    };

    #[test]
    fn parent_bitsets_match_individual_traceback() {
        let mut rng = 6723184762114u64;
        for _ in 0..1024 {
            rng = rng
                .rotate_left(29)
                .wrapping_mul(0x2545f4914f6cdd1d)
                .wrapping_add(1);
            let active = rng;
            rng = rng
                .rotate_right(17)
                .wrapping_mul(0x2545f4914f6cdd1d)
                .wrapping_add(1);
            let decision = rng;
            let mut expected = 0u64;
            for state in 0..NUM_STATES {
                if active & (1 << state) != 0 {
                    let prior = (state >> 1) | (((decision >> state) as usize & 1) << 5);
                    expected |= 1 << prior;
                }
            }
            assert_eq!(parent_set(active, decision), expected);
        }
    }

    #[test]
    fn short_history_and_weak_signal_fallback_match_full_traceback() {
        let mut switched_after_prefix = false;
        for rate in 0..13 {
            let source: Vec<_> = (0..735u32)
                .map(|i| (i.wrapping_mul(2654435761) >> 23) as u8 & 1)
                .collect();
            let specification = PunctureSpec {
                n1: 150,
                n2: 1000,
                bits_a: 100,
                bits_b: 635,
                rate_a: rate,
                rate_b: rate,
                level: 0,
                tail_rule: TailRule::Standard,
                is_fac: false,
            };
            let masks = mask_table(&specification);
            let mut coded = Vec::new();
            conv::encode(&source, &masks, &mut coded);
            let clean: Vec<_> = coded.iter().copied()
                .enumerate()
                .map(|(i, bit)| {
                    let weight = if [1, 17, 24, 300, 747].contains(&i) {
                        -4
                    } else {
                        64 + ((i * 379) % 139) as i16
                    };
                    if bit == 0 { weight } else { -weight }
                })
                .collect();
            let mut weak = clean.clone();
            let mut rng = 17u32;
            for weight in &mut weak[clean.len() / 2..] {
                rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
                *weight = (rng >> 24) as i16 - 127;
            }
            for costs in [clean, weak] {
                let mut exact = Vec::new();
                let mut window = Vec::new();
                let mut decoder = ViterbiDecoder::new();
                decoder.decode_packed_inner::<false>(costs.iter().copied(), &masks, &mut exact).unwrap();
                decoder.decode_packed_costs(&costs, &masks, &mut window).unwrap();
                assert_eq!(window, exact, "code rate {rate}");
                switched_after_prefix |= (1..masks.len()).contains(&decoder.decisions.len());
            }
        }
        assert!(switched_after_prefix);
    }
}
