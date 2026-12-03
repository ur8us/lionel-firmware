#![allow(unused_imports)]
#![cfg_attr(not(test), no_std)]
//! DecDRM core: the DRM30 (ETSI ES 201 980) physical layer, channel coding,
//! multiplex handling and the transmitter chain, in pure Rust.
//!
//! All signal processing runs in `f32` ([`Real`]/[`Cplx`]); see `docs/DESIGN.md`.

extern crate alloc;
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;
// Index loops over parallel arrays (carriers, taps, pilots) read like the formulas
// in the specification; iterator chains would obscure them.

pub mod bits;
pub mod cellmap;
pub mod channel;
pub mod dsp;
pub mod fac;
pub mod fec;
pub mod interleave;
pub mod mux;
pub mod params;
pub mod rx;
pub mod tables;
pub mod tx;

/// Real sample type used throughout the DSP chain.
pub type Real = f32;
/// Complex sample type used throughout the DSP chain.
pub type Cplx = num_complex::Complex<f32>;

#[inline]
fn real<T: num_traits::ToPrimitive>(x: T) -> Real {
    x.to_f32().unwrap()
}

pub mod drm_data;
