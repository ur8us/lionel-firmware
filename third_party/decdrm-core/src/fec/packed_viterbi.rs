//! Mode E Viterbi search with two successor costs computed in parallel.
//! Bounded penalties permit wraparound arithmetic in the 16-bit lanes.
use super::viterbi::{ViterbiDecoder, output_table};
use crate::tables::{CONSTRAINT_LENGTH, NUM_STATES, PunctureMask};
use alloc::vec::Vec;

const PAIRS: usize = NUM_STATES / 2;

#[cfg(all(target_arch = "arm", target_abi = "eabihf", target_os = "none"))]
#[inline(always)]
fn survivors(
    lower: &[u16; 16],
    upper: &[u16; 16],
    next: &mut [u32; 16],
    words: &[u32; 8],
    labels: &[u8; 16],
) -> u32 {
    let decisions: u32;
    // SAFETY: All five pointer arguments address fixed-size arrays. Each
    // iteration consumes one label, two predecessor costs, and one output pair.
    unsafe {
        core::arch::asm!(
            ".cpu cortex-m33",
            "movs {decisions}, #0",
            "2:",
            "ldrb {scratch}, [{labels}], #1",
            "ldr {word}, [{words}, {scratch}, lsl #2]",
            "ldrh {lo}, [{lower}], #2",
            "ldrh {hi}, [{upper}], #2",
            "pkhbt {lo}, {lo}, {lo}, lsl #16",
            "pkhbt {hi}, {hi}, {hi}, lsl #16",
            "uadd16 {lo}, {lo}, {word}",
            "ror {word}, {word}, #16",
            "uadd16 {hi}, {hi}, {word}",
            "movs {word}, #0",
            "usub16 {scratch}, {hi}, {lo}",
            "ssub16 {scratch}, {scratch}, {word}",
            "sel {lo}, {lo}, {hi}",
            "sel {scratch}, {word}, {flags}",
            "usad8 {scratch}, {scratch}, {word}",
            "lsrs {decisions}, {decisions}, #2",
            "orr {decisions}, {decisions}, {scratch}, lsl #30",
            "str {lo}, [{next}], #4",
            "subs {remaining}, {remaining}, #1",
            "bne 2b",
            lower=inout(reg) lower.as_ptr()=>_,
            upper=inout(reg) upper.as_ptr()=>_,
            next=inout(reg) next.as_mut_ptr()=>_,
            words=in(reg) words.as_ptr(),
            labels=inout(reg) labels.as_ptr()=>_,
            flags=in(reg) 0x0002_0001u32,
            remaining=inout(reg) 16u32=>_,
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
fn survivors(
    lower: &[u16; 16],
    upper: &[u16; 16],
    next: &mut [u32; 16],
    words: &[u32; 8],
    labels: &[u8; 16],
) -> u32 {
    let mut decisions = 0;
    for (((&lo, &hi), target), &label) in lower.iter().zip(upper).zip(next).zip(labels) {
        let word = words[usize::from(label)];
        let w0 = word as u16;
        let w1 = (word >> 16) as u16;
        let lo0 = lo.wrapping_add(w0);
        let lo1 = lo.wrapping_add(w1);
        let hi0 = hi.wrapping_add(w1);
        let hi1 = hi.wrapping_add(w0);
        let upper0 = (hi0.wrapping_sub(lo0) as i16) < 0;
        let upper1 = (hi1.wrapping_sub(lo1) as i16) < 0;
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
    /// Decode bounded signed cost differences. Start with a short history
    /// and retry with a full history if the surviving paths fail to merge.
    pub(crate) fn decode_packed_costs(
        &mut self,
        costs: &[i16],
        masks: &[PunctureMask],
        out: &mut Vec<u8>,
    ) -> Option<()> {
        self.decode_packed_inner::<true>(costs.iter().copied(), masks, out)
            .or_else(|| self.decode_packed_inner::<false>(costs.iter().copied(), masks, out))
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
        const LABELS: [u8; PAIRS] = output_table();
        // With 6 taps and weights bounded by 255, competing survivors
        // can merge in 6 inputs before their signed cost difference wraps.
        let mut initial = [0x4000u16; NUM_STATES];
        initial[0] = 0;
        let mut a = States { scalar: initial };
        let mut b = States { packed: [0; PAIRS] };
        let (mut old, mut next) = (&mut a, &mut b);
        let mut history = [0; HISTORY];
        let size = masks.len().checked_sub(CONSTRAINT_LENGTH - 1)?;
        let mut emitted = 0;
        let mut processed = 0;
        let mut next_prefix = HISTORY;
        if WINDOW {
            out.clear();
            out.resize(size, 0);
        } else {
            self.decisions.clear();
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
            let decide_lo = survivors(
                previous[..16].try_into().unwrap(),
                previous[32..48].try_into().unwrap(),
                lo.try_into().unwrap(),
                &words,
                LABELS[..16].try_into().unwrap(),
            );
            let decide_hi = survivors(
                previous[16..32].try_into().unwrap(),
                previous[48..].try_into().unwrap(),
                hi.try_into().unwrap(),
                &words,
                LABELS[16..].try_into().unwrap(),
            );
            let choices = u64::from(decide_lo) | u64::from(decide_hi) << 32;
            if WINDOW {
                history[processed % HISTORY] = choices;
                processed += 1;
                if processed == next_prefix {
                    emitted = stable_prefix(&history, processed, emitted, out)?;
                    next_prefix += CHUNK;
                }
            } else {
                self.decisions.push(choices);
            }
            core::mem::swap(&mut old, &mut next);
        }
        if coded.next().is_some() {
            return None;
        }

        let mut state = 0usize;
        if WINDOW {
            for step in (emitted..processed).rev() {
                if step < size {
                    out[step] = (state & 1) as u8;
                }
                state = parent(&history, step, state);
            }
            return Some(());
        }
        out.clear();
        out.resize(size, 0);
        for (result, &decision) in out.iter_mut().rev().zip(self.decisions.iter().rev()) {
            let predecessor = ((decision >> state) & 1) as usize;
            state = (state >> 1) | (predecessor << (CONSTRAINT_LENGTH - 2));
            *result = predecessor as u8;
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
    fn bounded_history_matches_full_history_for_accepted_paths() {
        let mut completed = 0;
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
            let costs: Vec<_> = coded
                .into_iter()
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
            let mut exact = Vec::new();
            let mut window = Vec::new();
            let mut decoder = ViterbiDecoder::new();
            assert!(
                decoder
                    .decode_packed_inner::<false>(costs.iter().copied(), &masks, &mut exact)
                    .is_some()
            );
            if decoder
                .decode_packed_inner::<true>(costs.iter().copied(), &masks, &mut window)
                .is_some()
            {
                assert_eq!(window, exact, "code rate {rate}");
                completed += 1;
            }
        }
        assert!(
            completed >= 10,
            "window produced {completed} of 13 near-lock paths"
        );
    }
}
