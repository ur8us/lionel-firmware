#![allow(unused_imports)]
//! Punctured convolutional encoder (ES 201 980 §7.3.2).

use crate::tables::{CONSTRAINT_LENGTH, GENERATORS, PunctureMask};
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;

/// Parity of the tap-masked 7-bit register for mother-code output `j`.
#[inline]
pub const fn mother_output(reg: u8, j: usize) -> u8 {
    ((reg & GENERATORS[j]).count_ones() & 1) as u8
}

/// Six mother bits for each seven-bit encoder register.
#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_parity"))]
pub(super) static MOTHER_WORDS: [u8; 128] = {
    let mut words = [0; 128];
    let mut register = 0;
    while register < words.len() {
        let mut tap = 0;
        while tap < GENERATORS.len() {
            words[register] |= mother_output(register as u8, tap) << tap;
            tap += 1;
        }
        register += 1;
    }
    words
};

/// Encode `bits` (values 0/1) followed by six zero tail bits, keeping the outputs
/// selected by `masks` (one mask per input bit incl. tail, from
/// [`super::puncture::mask_table`]). Outputs of one input bit are emitted in order
/// b₀ through b₅.
pub fn encode(bits: &[u8], masks: &[PunctureMask], out: &mut Vec<u8>) {
    out.clear();
    encode_bits(bits, masks, |bit| out.push(bit));
}

#[inline(always)]
pub(super) fn encode_bits(bits: &[u8], masks: &[PunctureMask], mut push: impl FnMut(u8)) {
    debug_assert_eq!(masks.len(), bits.len() + CONSTRAINT_LENGTH - 1);
    let mut reg: u8 = 0;
    for (i, &mask) in masks.iter().enumerate() {
        let input = bits.get(i).copied().unwrap_or(0) & 1;
        reg = ((reg << 1) | input) & 0x7F;
        let word = MOTHER_WORDS[usize::from(reg)];
        let mut taps = mask & ((1 << GENERATORS.len()) - 1);
        while taps != 0 {
            push((word >> taps.trailing_zeros()) & 1);
            taps &= taps - 1;
        }
    }
}

// The six generators repeat the first three parity bits. For each mask,
// store the retained bits in the low byte and their count in the high byte.
#[cfg_attr(target_arch = "arm", unsafe(link_section = ".data.drm_parity"))]
static PACKED_PARITY: [[u16; 8]; 64] = {
    let mut table = [[0; 8]; 64];
    let mut mask = 0;
    while mask < table.len() {
        let mut parity = 0;
        while parity < 8 {
            let mut word = 0;
            let mut count = 0;
            let mut tap = 0;
            while tap < GENERATORS.len() {
                if mask & (1 << tap) != 0 {
                    word |= ((parity >> (tap % 3)) & 1) << count;
                    count += 1;
                }
                tap += 1;
            }
            table[mask][parity] = (word | (count << 8)) as u16;
            parity += 1;
        }
        mask += 1;
    }
    table
};

#[inline(always)]
pub(super) fn punctured_parity(register: usize, mask: PunctureMask) -> u16 {
    PACKED_PARITY[usize::from(mask)][usize::from(MOTHER_WORDS[register] & 7)]
}

/// Emit complete bytes in the same order as the individual encoder bits.
/// The caller supplies a codeword whose length is a multiple of eight.
#[inline(always)]
pub(super) fn encode_bytes(bits: &[u8], masks: &[PunctureMask], output: &mut [u8]) {
    debug_assert_eq!(masks.len(), bits.len() + CONSTRAINT_LENGTH - 1);
    let mut reg = 0usize;
    let mut pending = 0u32;
    let mut count = 0;
    let mut output = output.iter_mut();
    let padded = bits.iter().copied().chain(core::iter::repeat(0));
    for (input, &mask) in padded.zip(masks) {
        reg = ((reg << 1) | usize::from(input & 1)) & 0x7F;
        let parity = usize::from(MOTHER_WORDS[reg]) & 7;
        let packed = u32::from(PACKED_PARITY[usize::from(mask & 63)][parity]);
        pending |= (packed & 255) << count;
        count += packed >> 8;
        if count >= 8 {
            *output.next().unwrap() = pending as u8;
            pending >>= 8;
            count -= 8;
        }
    }
    debug_assert_eq!(count, 0);
    debug_assert!(output.next().is_none());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packed_encoder_matches_punctured_bits() {
        let bits: Vec<u8> = (0..58).map(|i| ((i * 83 ^ i * i * 17) >> 2) as u8 & 1).collect();
        for offset in 0..64 {
            let masks: Vec<u8> = (0..64).map(|i| ((i + offset) & 63) as u8).collect();
            let mut expected = Vec::new();
            encode(&bits, &masks, &mut expected);
            let mut packed = vec![0; expected.len() / 8];
            encode_bytes(&bits, &masks, &mut packed);
            for (i, bit) in expected.into_iter().enumerate() {
                assert_eq!((packed[i / 8] >> (i % 8)) & 1, bit);
            }
        }
    }
}
