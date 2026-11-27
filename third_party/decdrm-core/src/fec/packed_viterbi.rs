//! Mode E Viterbi search with two successor costs computed in parallel.
//! Periodic normalization keeps all accumulated costs within the 16-bit lanes.
use super::viterbi::{ViterbiDecoder, output_table};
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
    words: &[u32; 8],
) -> u32 {
    let decisions: u32;
    // SAFETY: All pointers address the fixed-size arrays above. Each
    // iteration reads a branch cost at a compile-time label, reads two
    // predecessors, and writes the two next-state costs.
    unsafe {
        core::arch::asm!(
            ".cpu cortex-m33",
            "movs {decisions}, #0",
            ".irp label,{l0},{l1},{l2},{l3},{l4},{l5},{l6},{l7},{l8},{l9},{l10},{l11},{l12},{l13},{l14},{l15}",
            "ldr {word}, [{words}, #\\label]",
            "ldrh {lo}, [{lower}], #2",
            "ldrh {hi}, [{upper}], #2",
            "pkhbt {lo}, {lo}, {lo}, lsl #16",
            "pkhbt {hi}, {hi}, {hi}, lsl #16",
            "uadd16 {lo}, {lo}, {word}",
            "ror {word}, {word}, #16",
            "uadd16 {hi}, {hi}, {word}",
            "usub16 {scratch}, {hi}, {lo}",
            "sel {lo}, {lo}, {hi}",
            "sel {scratch}, {zero}, {flags}",
            "usad8 {scratch}, {scratch}, {zero}",
            "lsrs {decisions}, {decisions}, #2",
            "orr {decisions}, {decisions}, {scratch}, lsl #30",
            "str {lo}, [{next}], #4",
            ".endr",
            lower=inout(reg) lower.as_ptr()=>_,
            upper=inout(reg) upper.as_ptr()=>_,
            next=inout(reg) next.as_mut_ptr()=>_,
            words=in(reg) words.as_ptr(),
            flags=in(reg) 0x0002_0001u32,
            zero=in(reg) 0u32,
            l0=const (LABELS[BASE + 0] as usize * 4),
            l1=const (LABELS[BASE + 1] as usize * 4),
            l2=const (LABELS[BASE + 2] as usize * 4),
            l3=const (LABELS[BASE + 3] as usize * 4),
            l4=const (LABELS[BASE + 4] as usize * 4),
            l5=const (LABELS[BASE + 5] as usize * 4),
            l6=const (LABELS[BASE + 6] as usize * 4),
            l7=const (LABELS[BASE + 7] as usize * 4),
            l8=const (LABELS[BASE + 8] as usize * 4),
            l9=const (LABELS[BASE + 9] as usize * 4),
            l10=const (LABELS[BASE + 10] as usize * 4),
            l11=const (LABELS[BASE + 11] as usize * 4),
            l12=const (LABELS[BASE + 12] as usize * 4),
            l13=const (LABELS[BASE + 13] as usize * 4),
            l14=const (LABELS[BASE + 14] as usize * 4),
            l15=const (LABELS[BASE + 15] as usize * 4),
            decisions=out(reg) decisions,
            lo=out(reg) _,
            hi=out(reg) _,
            scratch=out(reg) _,
            word=out(reg) _,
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
    words: &[u32; 8],
) -> u32 {
    let mut decisions = 0;
    for (((&lo, &hi), target), &label) in lower.iter().zip(upper).zip(next).zip(&LABELS[BASE..BASE + 16]) {
        let word = words[usize::from(label)];
        let w0 = word as u16;
        let w1 = (word >> 16) as u16;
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
const HISTORY: usize = TRACEBACK + CHUNK;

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
        let mut next_prefix = HISTORY;
        let mut long_history = !WINDOW;
        out.clear();
        out.resize(size, 0);
        self.decisions.clear();
        if long_history {
            self.decisions.reserve(masks.len());
        }

        for &mask in masks {
            let mut biases = [0i32; 3];
            let mut remaining = mask;
            while remaining != 0 {
                let tap = remaining.trailing_zeros() as usize;
                biases[tap % 3] += i32::from(coded.next()?);
                remaining &= remaining - 1;
            }
            let choices = biases.map(|bias| {
                let yes = bias.max(0) as u32;
                let no = (-bias).max(0) as u32;
                [no | yes << 16, yes | no << 16]
            });
            let words: [u32; 8] = core::array::from_fn(|label| {
                choices[0][label & 1] + choices[1][(label >> 1) & 1] + choices[2][label >> 2]
            });

            // SAFETY: Both views cover the same initialized memory, and no
            // references to overlapping views coexist. RP2350 is little-endian.
            let previous = unsafe { &old.scalar };
            let target = unsafe { &mut next.packed };
            let (lo, hi) = target.split_at_mut(16);
            let decide_lo = survivors::<0>(
                previous[..16].try_into().unwrap(),
                previous[32..48].try_into().unwrap(),
                lo.try_into().unwrap(),
                &words,
            );
            let decide_hi = survivors::<16>(
                previous[16..32].try_into().unwrap(),
                previous[48..].try_into().unwrap(),
                hi.try_into().unwrap(),
                &words,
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
