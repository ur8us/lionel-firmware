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
pub(super) const MOTHER_WORDS: [u8; 128] = {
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
    debug_assert_eq!(masks.len(), bits.len() + CONSTRAINT_LENGTH - 1);
    out.clear();
    let mut reg: u8 = 0;
    for (i, &mask) in masks.iter().enumerate() {
        let input = bits.get(i).copied().unwrap_or(0) & 1;
        reg = ((reg << 1) | input) & 0x7F;
        let word = MOTHER_WORDS[usize::from(reg)];
        let mut taps = mask & ((1 << GENERATORS.len()) - 1);
        while taps != 0 {
            out.push((word >> taps.trailing_zeros()) & 1);
            taps &= taps - 1;
        }
    }
}
