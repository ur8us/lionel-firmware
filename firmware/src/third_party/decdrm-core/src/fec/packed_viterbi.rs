//! Viterbi search with two successor costs computed in parallel.
//! Periodic normalization keeps all accumulated costs within the 16-bit lanes.
use super::viterbi::{ViterbiDecoder, output_table};
use super::{BitMetric, conv::MOTHER_WORDS};
use crate::tables::{CONSTRAINT_LENGTH, NUM_STATES, PunctureMask};
use alloc::vec::Vec;

const PAIRS: usize = NUM_STATES / 2;
const LABELS: [u8; PAIRS] = output_table();
const COST_START: u16 = 0x4000;
const NORMALIZE_EVERY: usize = 16;
// At most six signed weights of magnitude 255 contribute per step. Any
// state can reach any other in six steps, so the spread after those steps
// is at most 6 * 6 * 255. Even the larger initial spread has 16 steps of
// headroom before the next normalization.
const _: () = {
    assert!((CONSTRAINT_LENGTH - 1) * 6 * 255 < COST_START as usize);
    assert!(2 * (CONSTRAINT_LENGTH - 1) * 6 * 255 + NORMALIZE_EVERY * 6 * 255 <= u16::MAX as usize);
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

const HISTORY: usize = 256;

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

#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_packed_costs"))]
#[inline(never)]
fn stable_prefix(
    history: &[u64; HISTORY],
    processed: usize,
    emitted: usize,
    data: &mut [u8],
) -> Option<usize> {
    // All paths through the current states agree before their first
    // common ancestor. Use the entire ring to find it on noisy signals.
    // Fall back to full traceback if too little space would be freed.
    let mut active = u64::MAX;
    let mut step = processed;
    while step > emitted + 16 && !active.is_power_of_two() {
        step -= 1;
        active = parent_set(active, history[step % HISTORY]);
    }
    if !active.is_power_of_two() {
        return None;
    }
    let mut state = active.trailing_zeros() as usize;
    let mut bits = [0u8; HISTORY];
    for previous in (emitted..step).rev() {
        bits[previous - emitted] = (state & 1) as u8;
        state = parent(history, previous, state);
    }
    // A codeword may reside in PSRAM. Write packed words in increasing
    // address order instead of issuing one backwards byte store per bit.
    let end = step.min(data.len());
    data[emitted..end].copy_from_slice(&bits[..end - emitted]);
    Some(end)
}

/// Append a maximal zero-cost stretch. Only this loop needs fast instruction
/// memory; the soft repair and fallback can execute from flash.
#[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_hardscan"))]
fn append_hard_stretch(
    costs: &[i16], masks: &[PunctureMask], state: &mut usize, out: &mut Vec<u8>,
) -> (usize, usize) {
    let mut reg = *state;
    let mut input = 0;
    let mut steps = 0;
    let initial_length = out.len();
    let sign = |value: i16| u8::from(value < 0);
    for (&mask, slot) in masks.iter().zip(out.spare_capacity_mut()) {
        let Some(values) = costs.get(input..) else { break; };
        let predicted = super::conv::MOTHER_WORDS[reg << 1];
        // The normal DRM puncturing patterns have one, two or three outputs.
        // Leave irregular patterns and the last short slice to the same loop.
        let (diff, length, ones) = match (mask, values) {
            (1, [a, ..]) => ((predicted ^ sign(*a)) & 1, 1, 1),
            (3, [a, b, ..]) => ((predicted ^ (sign(*a) | sign(*b) << 1)) & 3, 2, 3),
            (5, [a, b, ..]) => ((predicted ^ (sign(*a) | sign(*b) << 2)) & 5, 2, 5),
            (7, [a, b, c, ..]) => ((predicted ^ (sign(*a) | sign(*b) << 1 | sign(*c) << 2)) & 7, 3, 7),
            (0 | 64..=255, _) => break,
            _ => {
                let parity = super::conv::punctured_parity(reg << 1, mask);
                let length = usize::from(parity >> 8);
                let Some(values) = values.get(..length) else { break; };
                let hard = values.iter().rev().fold(0, |acc, &value| (acc << 1) | sign(value));
                (hard ^ parity as u8, length, (1 << length) - 1)
            }
        };
        if diff != 0 && diff != ones { break; }
        let bit = u8::from(diff != 0);
        slot.write(bit);
        input += length;
        steps += 1;
        reg = ((reg << 1) | usize::from(bit)) & (NUM_STATES - 1);
    }
    // SAFETY: exactly these consecutive spare slots were initialized above.
    unsafe { out.set_len(initial_length + steps); }
    *state = reg;
    (steps, input)
}

impl ViterbiDecoder {
    /// All received signs agree with a single terminated codeword.
    pub(crate) fn verify_packed(costs: &[i16], masks: &[PunctureMask], out: &mut Vec<u8>) -> bool {
        let Some(data_len) = masks.len().checked_sub(CONSTRAINT_LENGTH - 1) else { return false; };
        out.clear();
        out.reserve_exact(masks.len());
        let mut state = 0;
        let (steps, consumed) = append_hard_stretch(costs, masks, &mut state, out);
        if steps != masks.len() || consumed != costs.len() || state != 0 { return false; }
        out.truncate(data_len);
        true
    }

    /// Decode bounded signed cost differences. Keep a short history until
    /// surviving paths fail to merge, then retain the undecided suffix.
    pub(crate) fn decode_packed_costs(
        &mut self,
        costs: &[i16],
        masks: &[PunctureMask],
        out: &mut Vec<u8>,
    ) -> Option<()> {
        if masks.len() >= 512 && self.decode_sparse_errors(costs, masks, out) {
            return Some(());
        }
        self.decode_packed_inner::<true>(costs.iter().copied(), masks, out, None).map(|_| ())
    }

    /// Sliced, consistent stretches cost zero. At an inconsistent bit, find
    /// the minimum soft cost in a local trellis with free boundary states.
    /// Accept only when these independently optimal pieces join into a
    /// terminated codeword. Their summed costs then attain a lower bound on
    /// the full trellis. Otherwise the caller runs the ordinary full search.
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn decode_sparse_errors(&mut self, costs: &[i16], masks: &[PunctureMask], out: &mut Vec<u8>) -> bool {
        const BEFORE: usize = 24;
        const AFTER: usize = 48;
        let mut window = Vec::new();
        let mut state = 0usize;
        let mut pos = 0;
        let mut input = 0;
        let mut last_repair = 0;
        let mut repaired_steps = 0;
        out.clear();
        out.reserve_exact(masks.len());
        while pos < masks.len() {
            let (steps, consumed) = append_hard_stretch(&costs[input..], &masks[pos..], &mut state, out);
            input += consumed;
            pos += steps;
            if pos == masks.len() { break; }
            if masks[pos] == 0 || masks[pos] >= 64 { return false; }
            let start = pos.saturating_sub(BEFORE).max(last_repair);
            let end = (pos + AFTER).min(masks.len());
            repaired_steps += end - start;
            // Dense errors make local searches duplicate the full trellis.
            // If over half the first few hundred steps already need repairs,
            // switch directly to the ordinary full-codeword decoder.
            if repaired_steps > masks.len() / 2
                || (repaired_steps >= 360 && repaired_steps * 2 > end)
            {
                return false;
            }
            let count = |slice: &[PunctureMask]| slice.iter().map(|m| m.count_ones() as usize).sum::<usize>();
            let first = input - count(&masks[start..pos]);
            let next = input + count(&masks[pos..end]);
            let Some(weights) = costs.get(first..next) else { return false; };
            let state_at = |bits: &[u8]| {
                bits[bits.len().saturating_sub(CONSTRAINT_LENGTH - 1)..].iter()
                    .fold(0usize, |s, &bit| (s << 1) | usize::from(bit))
            };
            // Try a smaller, free-boundary trellis around the disagreement.
            // Matching the already verified prefix and a zero-cost suffix
            // proves the candidate also attains the full window's lower bound.
            let left = pos.saturating_sub(10).max(start);
            let right = (pos + 14).min(end);
            let central_first = input - count(&masks[left..pos]);
            let central_end = input + count(&masks[pos..right]);
            if (left, right) != (start, end) {
                let initial = self.decode_packed_inner::<true>(
                    costs[central_first..central_end].iter().copied(), &masks[left..right],
                    &mut window, Some((left == 0, right == masks.len())));
                if initial == Some(state_at(&out[..left])) {
                    let mut tail_state = window.iter().rev().take(CONSTRAINT_LENGTH - 1)
                        .enumerate().fold(0, |s, (i, &b)| s | (usize::from(b) << i));
                    if window.len() < CONSTRAINT_LENGTH - 1 {
                        tail_state |= (initial.unwrap_or(0) << window.len()) & (NUM_STATES - 1);
                    }
                    window.reserve(end - right);
                    let (steps, consumed) = append_hard_stretch(
                        &costs[central_end..next], &masks[right..end], &mut tail_state, &mut window);
                    if steps == end - right && consumed == next - central_end
                        && (end != masks.len() || tail_state == 0)
                    {
                        out.truncate(left);
                        out.extend_from_slice(&window);
                        state = tail_state;
                        input = next;
                        pos = end;
                        last_repair = end;
                        continue;
                    }
                }
            }
            let initial = self.decode_packed_inner::<true>(weights.iter().copied(),
                &masks[start..end], &mut window, Some((start == 0, end == masks.len())));
            if initial != Some(state_at(&out[..start])) { return false; }
            out.truncate(start);
            out.extend_from_slice(&window);
            state = state_at(out);
            input = next;
            pos = end;
            last_repair = end;
        }
        if state != 0 || input != costs.len() { return false; }
        out.truncate(masks.len() - (CONSTRAINT_LENGTH - 1));
        true
    }

    /// Scale each level's finite soft differences to the packed trellis range.
    /// Optionally score the selected codeword in the original metric units.
    pub(crate) fn decode_quantized(
        &mut self,
        metrics: &[BitMetric],
        masks: &[PunctureMask],
        weights: &mut Vec<i16>,
        out: &mut Vec<u8>,
        score: bool,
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
        if !score { return Some(f32::NAN); }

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
        // Local searches can begin and end in any state except at the
        // physical start or end of the transmitted codeword.
        repair: Option<(bool, bool)>,
    ) -> Option<usize> {
        let start_cost = if repair.is_some_and(|(first, _)| !first) { 0 } else { COST_START };
        let mut initial = [start_cost; NUM_STATES];
        initial[0] = 0;
        let mut a = States { scalar: initial };
        let mut b = States { packed: [0; PAIRS] };
        let (mut old, mut next) = (&mut a, &mut b);
        let mut history = [0; HISTORY];
        let size = if repair.is_some() { masks.len() } else { masks.len().checked_sub(CONSTRAINT_LENGTH - 1)? };
        let mut emitted = 0;
        let mut processed = 0;
        // Local repairs fit in the SRAM ring even when an earlier long
        // codeword grew the fallback vector into external memory.
        let local = repair.is_some() && masks.len() <= HISTORY;
        let mut next_prefix = if local { usize::MAX } else { HISTORY };
        let mut long_history = !WINDOW || (repair.is_some() && !local);
        let mut buffered = 0;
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
                // Batch the fallback writes. A word at a time interleaves
                // PSRAM stores with every step of the hot trellis loop.
                history[buffered] = choices;
                buffered += 1;
                if buffered == HISTORY {
                    self.decisions.extend_from_slice(&history);
                    buffered = 0;
                }
                processed += 1;
            } else {
                history[processed % HISTORY] = choices;
                processed += 1;
                if processed == next_prefix {
                    if let Some(prefix) = stable_prefix(&history, processed, emitted, out) {
                        emitted = prefix;
                        next_prefix = emitted + HISTORY;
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
                // After six steps every state is reachable from the
                // cheapest predecessor. State zero therefore exceeds the
                // minimum by at most six worst-case branch costs. Subtract
                // a common lower bound and leave this much headroom.
                let zero = unsafe { next.scalar[0] };
                let minimum = zero.saturating_sub(((CONSTRAINT_LENGTH - 1) * 6 * 255) as u16);
                // Both halves are at least the minimum, so a word subtract
                // cannot borrow between lanes. All u32 bit patterns are valid.
                let pair = u32::from(minimum) * 0x0001_0001;
                for costs in unsafe { &mut next.packed } {
                    *costs -= pair;
                }
            }
            core::mem::swap(&mut old, &mut next);
        }
        if coded.next().is_some() {
            return None;
        }

        let mut state = if repair.is_some_and(|(_, last)| !last) {
            // The final swap makes old the initialized survivor costs.
            unsafe { &old.scalar }.iter().enumerate().min_by_key(|(_, value)| *value)?.0
        } else { 0 };
        if long_history {
            self.decisions.extend_from_slice(&history[..buffered]);
            // Copy in increasing address order for sequential PSRAM reads,
            // then trace backwards in the same local ring.
            for chunk in self.decisions.rchunks(HISTORY) {
                history[..chunk.len()].copy_from_slice(chunk);
                for i in (0..chunk.len()).rev() {
                    processed -= 1;
                    if processed < size {
                        out[processed] = (state & 1) as u8;
                    }
                    state = parent(&history, i, state);
                }
            }
        } else {
            for step in (emitted..processed).rev() {
                if step < size {
                    out[step] = (state & 1) as u8;
                }
                state = parent(&history, step, state);
            }
        }
        Some(state)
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
    fn packed_codeword_check_matches_scalar_for_errors_and_termination() {
        let data: Vec<_> = (0..83u32).map(|i| (i.wrapping_mul(2654435761) >> 31) as u8).collect();
        let masks: Vec<_> = (0..data.len() + CONSTRAINT_LENGTH - 1)
            .map(|i| [1, 3, 5, 7, 15, 23, 63][i % 7]).collect();
        let mut encoded = Vec::new();
        conv::encode(&data, &masks, &mut encoded);
        let mut costs: Vec<_> = encoded.iter().map(|&bit| if bit == 0 { 1 } else { -1 }).collect();
        let mut scalar = Vec::new();
        let mut packed = Vec::new();
        let mut check = |costs: &[i16]| {
            let expected = ViterbiDecoder::verify_bits(
                costs.iter().map(|&v| u8::from(v < 0)), &masks, &mut scalar);
            let accepted = ViterbiDecoder::verify_packed(costs, &masks, &mut packed);
            assert_eq!(accepted, expected);
            if accepted { assert_eq!(packed, scalar); }
            accepted
        };
        assert!(check(&costs));
        for n in 0..costs.len() {
            costs[n] *= -1;
            check(&costs);
            costs[n] *= -1;
        }
        assert!(!check(&costs[1..]));
        costs.push(1);
        assert!(!check(&costs));
    }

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
    fn short_repairs_recover_the_reference_bits_near_changes_and_termination() {
        let data: Vec<_> = (0..640u32).map(|i| (i.wrapping_mul(2654435761) >> 31) as u8).collect();
        let masks: Vec<_> = (0..data.len() + CONSTRAINT_LENGTH - 1).map(|i| {
            if i < 160 { [3, 5][i % 2] } else { [7, 3, 1][i % 3] }
        }).collect();
        let mut encoded = Vec::new();
        conv::encode(&data, &masks, &mut encoded);
        let clean: Vec<i16> = encoded.iter().map(|&bit| if bit == 0 { 125 } else { -125 }).collect();
        for positions in [[0, 2, 4], [150, 159, 161], [265, 300, 305], [627, 638, 644]] {
            let mut weights = clean.clone();
            for step in positions {
                let first = masks[..step].iter().map(|m| m.count_ones() as usize).sum::<usize>();
                weights[first] = -weights[first].signum();
            }
            let mut decoder = ViterbiDecoder::new();
            let mut reference = Vec::new();
            decoder.decode_packed_inner::<false>(weights.iter().copied(), &masks, &mut reference, None).unwrap();
            assert_eq!(reference, data);
            let mut result = Vec::new();
            decoder.decode_packed_costs(&weights, &masks, &mut result).unwrap();
            assert_eq!(result, reference);
        }
    }

    #[test]
    fn sparse_repairs_attain_the_full_trellis_cost_at_block_edges_and_tail() {
        let data: Vec<u8> = (0..1000u32)
            .map(|n| (n.wrapping_mul(2654435761) >> 31) as u8).collect();
        let masks: Vec<_> = (0..data.len() + CONSTRAINT_LENGTH - 1)
            .map(|step| [1, 3, 5, 15][step % 4]).collect();
        let mut encoded = Vec::new();
        conv::encode(&data, &masks, &mut encoded);
        let mut repaired = 0;
        for offset in [0, 1, 23, 24, 47, 48, 101, 380, 999, encoded.len() - 3] {
            for gap in [1, 6, 70] {
                let mut weights: Vec<_> = encoded.iter().enumerate().map(|(i, &bit)| {
                    let cost = 11 + (i % 49) as i16;
                    if bit == 0 { cost } else { -cost }
                }).collect();
                for index in [offset, (offset + gap) % encoded.len()] {
                    weights[index] = -weights[index].signum() * 3;
                }
                let score = |bits: &[u8]| {
                    let mut code = Vec::new();
                    conv::encode(bits, &masks, &mut code);
                    weights.iter().zip(code).filter(|(w,b)| u8::from(**w < 0) != *b)
                        .map(|(w,_)| i32::from(*w).abs()).sum::<i32>()
                };
                let mut decoder = ViterbiDecoder::new();
                let mut reference = Vec::new();
                decoder.decode_packed_inner::<false>(weights.iter().copied(), &masks,
                    &mut reference, None).unwrap();
                let mut result = Vec::new();
                if decoder.decode_sparse_errors(&weights, &masks, &mut result) {
                    repaired += 1;
                    assert_eq!(score(&result), score(&reference));
                }
                decoder.decode_packed_costs(&weights, &masks, &mut result).unwrap();
                assert_eq!(score(&result), score(&reference));
            }
        }
        assert!(repaired > 0);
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
                decoder.decode_packed_inner::<false>(costs.iter().copied(), &masks, &mut exact, None).unwrap();
                decoder.decode_packed_costs(&costs, &masks, &mut window).unwrap();
                assert_eq!(window, exact, "code rate {rate}");
                switched_after_prefix |= (1..masks.len()).contains(&decoder.decisions.len());
            }
        }
        assert!(switched_after_prefix);
    }
}
