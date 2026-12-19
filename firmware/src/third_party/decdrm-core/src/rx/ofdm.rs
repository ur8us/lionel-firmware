#![allow(unused_imports)]
//! OFDM demodulation: FFT of the useful part and extraction of carriers
//! Kmin..=Kmax (port of Dream's `COFDMDemodulation`, but in true baseband: carrier
//! k is FFT bin k mod N).

use crate::Cplx;
use crate::cellmap::CellMap;
use crate::dsp::fft::Fft;
use super::SampleRate;
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;

#[derive(Debug)]
pub struct OfdmDemod {
    fft: Fft,
    n: usize,
    kmin: i32,
    num_carriers: usize,
    /// Smoothed power per FFT bin (for the spectrum display), bin order 0..N.
    pub power: Vec<f32>,
    lambda: f32,
}

impl OfdmDemod {
    pub fn new(map: &CellMap) -> Self {
        Self::at_rate(map, SampleRate::default())
    }

    pub fn at_rate(map: &CellMap, rate: SampleRate) -> Self {
        let n = map.mode().fft_size() / rate.divisor();
        let sym_rate = crate::real(crate::params::SAMPLE_RATE) / map.mode().symbol_len() as f32;
        Self {
            fft: Fft::new(n),
            n,
            kmin: map.kmin,
            num_carriers: map.num_carriers,
            power: vec![0.0; n],
            lambda: crate::dsp::iir1_lambda(1.0, sym_rate),
        }
    }

    /// Changing occupancy only changes which bins we read. Keep the FFT
    /// plan and its working memory when the sample rate is unchanged.
    pub(super) fn reconfigure(&mut self, map: &CellMap, rate: SampleRate) {
        if self.n != map.mode().fft_size() / rate.divisor() {
            *self = Self::at_rate(map, rate);
            return;
        }
        self.kmin = map.kmin;
        self.num_carriers = map.num_carriers;
        self.power.fill(0.0);
    }

    /// Demodulate one window of `N` samples into `num_carriers` cells (index c =
    /// k − Kmin), normalised by 1/N.
    pub fn demodulate(&mut self, window: &[Cplx], out: &mut Vec<Cplx>) {
        self.demodulate_cells(window, out);
        let scale = 1.0 / self.n as f32;
        for (p, v) in self.power.iter_mut().zip(self.fft.bins()) {
            let x = v.norm_sqr() * scale * scale;
            *p = self.lambda * (*p - x) + x;
        }
    }

    /// The firmware receiver consumes carriers without a spectrum trace.
    pub(super) fn demodulate_cells(&mut self, window: &[Cplx], out: &mut Vec<Cplx>) {
        let bins = self.fft.forward_from(window);
        let scale = 1.0 / self.n as f32;
        out.clear();
        for c in 0..self.num_carriers {
            let k = self.kmin + c as i32;
            let bin = k.rem_euclid(self.n as i32) as usize;
            out.push(bins[bin] * scale);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::{RobustnessMode, SpectrumOccupancy};

    #[test]
    fn reused_plan_matches_in_place_fft_after_occupancy_changes() {
        for (mode, rate) in [
            (RobustnessMode::A, SampleRate::Hz24000),
            (RobustnessMode::B, SampleRate::Hz12000),
        ] {
            let map = CellMap::new(mode, SpectrumOccupancy::SO_3).unwrap();
            let mut demod = OfdmDemod::at_rate(&map, rate);
            let n = mode.fft_size() / rate.divisor();
            let mut reference = Fft::new(n);
            let mut cells = Vec::new();
            for occupancy in SpectrumOccupancy::ALL {
                let Some(map) = CellMap::new(mode, occupancy) else { continue };
                if map.num_carriers > n { continue; }
                demod.reconfigure(&map, rate);
                let samples: Vec<_> = (0..n)
                    .map(|k| Cplx::new((k % 17) as f32, (k * map.num_carriers % 29) as f32))
                    .collect();
                let mut bins = samples.clone();
                reference.forward(&mut bins);
                demod.demodulate(&samples, &mut cells);
                assert_eq!(cells.len(), map.num_carriers);
                for (i, &cell) in cells.iter().enumerate() {
                    let k = (map.kmin + i as i32).rem_euclid(n as i32) as usize;
                    assert_eq!(cell, bins[k] * (1.0 / n as f32));
                }
                assert_eq!(demod.fft.bins(), &bins[..]);
            }
        }
    }
}
