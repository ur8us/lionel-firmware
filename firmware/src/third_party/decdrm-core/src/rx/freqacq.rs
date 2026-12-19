#![allow(unused_imports)]
//! Coarse frequency acquisition: find the DRM DC carrier in the input spectrum from
//! the three continuous frequency reference pilots, which sit 750, 2250 and 3000 Hz
//! above DC in every robustness mode (port of Dream's `CFreqSyncAcq`).
//!
//! Improvement over Dream: the mirrored pilot pattern is searched as well, so a
//! spectrally inverted signal (e.g. LSB reception) is detected automatically.

use crate::dsp::fft::Fft;
use crate::dsp::hamming;
use crate::params::SAMPLE_RATE;
use super::SampleRate;
use crate::{Cplx, Real};
use alloc::collections::VecDeque;
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;

/// FFT size: 6 × the mode-B FFT → 7.8125 Hz resolution at 48 kHz.
const FFT_LEN: usize = 6 * 1024;
/// Pilot offsets from DC in FFT bins (750, 2250, 3000 Hz).
const PILOT_BINS: [usize; 3] = [96, 288, 384];
/// Number of periodograms averaged (Dream: NUM_FFT_RES_AV_BLOCKS).
const NUM_AVERAGE: usize = 13;
const EARLY_AVERAGE: usize = 4;
const EARLY_MIN_PILOT: Real = 3.0;
const EARLY_PEAK_BOUND: Real = 15.0;
/// Hop between periodograms in samples (one mode-B symbol).
const HOP: usize = 1280;
/// Samples spanned by the averaged periodograms.
pub const ANALYSIS_SPAN: usize = FFT_LEN + (NUM_AVERAGE - 1) * HOP;
/// Noise-floor smoother (IIR over frequency).
const LAMBDA_FLOOR: Real = 0.87;
/// Detection threshold on the sum of the three noise-normalised pilot powers.
const PEAK_BOUND: Real = 9.0;
/// Sinusoid rejection ratios (second-highest/highest, lowest/highest).
const MAX_RATIO_HIGH: Real = 0.99;
const MAX_RATIO_LOW: Real = 0.8;

/// Where to search for the DC carrier.
#[derive(Debug, Clone, Copy)]
pub struct SearchWindow {
    pub min_hz: Real,
    pub max_hz: Real,
}

/// Successful acquisition.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Acquisition {
    /// Frequency of the DRM DC carrier in the (complex) input spectrum, Hz.
    pub dc_hz: Real,
    /// The pilots were found in mirrored order: the spectrum is inverted.
    pub inverted: bool,
    /// Detection metric (sum of normalised pilot powers).
    pub score: Real,
    /// Mean input power over the analysed span (window-weighted), |sample|².
    pub power: Real,
}

#[derive(Debug)]
pub struct FreqAcquisition {
    fft: Fft,
    fft_len: usize,
    hop: usize,
    window: Vec<Real>,
    /// Σ window², for the input power.
    window_energy: Real,
    /// Most recent FFT_LEN samples.
    history: VecDeque<Cplx>,
    since_last: usize,
    psds: VecDeque<Vec<Real>>,
    psd_sum: Vec<Real>,
    search: SearchWindow,
    allow_inverted: bool,
    early_candidate: Option<Acquisition>,
    early_search: bool,
    work: Vec<Cplx>,
    /// Last averaged, noise-normalised spectrum (for diagnostics), centred on 0 Hz.
    pub last_normalised: Vec<Real>,
}

impl FreqAcquisition {
    /// `real_input`: the signal came from a real source, so only positive
    /// frequencies can hold the DRM signal.
    pub fn new(real_input: bool, allow_inverted: bool) -> Self {
        Self::at_rate(real_input, allow_inverted, SampleRate::default())
    }

    pub fn at_rate(real_input: bool, allow_inverted: bool, rate: SampleRate) -> Self {
        let fs = crate::real(rate.hz());
        let fft_len = FFT_LEN / rate.divisor();
        let top = 3000.0 + 100.0;
        let search = if real_input {
            SearchWindow {
                min_hz: 0.0,
                max_hz: fs / 2.0 - top,
            }
        } else {
            SearchWindow {
                min_hz: -fs / 2.0 + top,
                max_hz: fs / 2.0 - top,
            }
        };
        let fft = Fft::new(fft_len);
        let work = vec![Cplx::new(0.0, 0.0); fft_len];
        let window = hamming(fft_len);
        Self {
            fft,
            fft_len,
            hop: HOP / rate.divisor(),
            window_energy: window.iter().map(|w| w * w).sum(),
            window,
            history: VecDeque::with_capacity(fft_len),
            since_last: 0,
            psds: VecDeque::with_capacity(NUM_AVERAGE),
            psd_sum: vec![0.0; fft_len],
            search,
            allow_inverted,
            early_candidate: None,
            early_search: rate == SampleRate::Hz24000,
            work,
            last_normalised: Vec::new(),
        }
    }

    /// Restrict the search (e.g. to a user-given IF ± tolerance).
    pub fn set_search_window(&mut self, w: SearchWindow) {
        self.search = w;
    }

    pub fn reset(&mut self) {
        self.history.clear();
        self.since_last = 0;
        self.psds.clear();
        self.psd_sum.iter_mut().for_each(|v| *v = 0.0);
        self.early_candidate = None;
    }

    /// Feed samples; returns an acquisition as soon as the pilots are found.
    pub fn push(&mut self, samples: &[Cplx]) -> Option<Acquisition> {
        let mut result = None;
        for &s in samples {
            if self.history.len() == self.fft_len {
                self.history.pop_front();
            }
            self.history.push_back(s);
            self.since_last += 1;
            if self.history.len() == self.fft_len && self.since_last >= self.hop {
                self.since_last = 0;
                self.add_periodogram();
                let averages = self.psds.len();
                if averages == NUM_AVERAGE {
                    result = self.detect(false).or(result);
                } else if self.early_search && averages >= EARLY_AVERAGE {
                    let candidate = self.detect(true);
                    // Accept an early lock only when two consecutive spectra
                    // see the same strong three-pilot pattern.
                    if let (Some(previous), Some(current)) = (self.early_candidate, candidate)
                        && previous.inverted == current.inverted
                        && (previous.dc_hz - current.dc_hz).abs() <= crate::real(SAMPLE_RATE) / FFT_LEN as Real
                    {
                        result = candidate;
                    }
                    self.early_candidate = candidate;
                }
            }
        }
        result
    }

    fn add_periodogram(&mut self) {
        for (i, (w, s)) in self.window.iter().zip(&self.history).enumerate() {
            self.work[i] = s * *w;
        }
        let bins = self.fft.forward_from(&self.work);
        // Store centred: index j ↔ frequency (j − N/2)·fs/N. Recycle the
        // oldest spectrum once the rolling average is full.
        let (negative, positive) = bins.split_at(self.fft_len / 2);
        let mut psd = if self.psds.len() == NUM_AVERAGE {
            self.psds.pop_front().unwrap()
        } else {
            vec![0.0; self.fft_len]
        };
        for ((sum, slot), bin) in self.psd_sum.iter_mut().zip(&mut psd).zip(positive.iter().chain(negative)) {
            *sum -= *slot;
            *slot = bin.norm_sqr();
            *sum += *slot;
        }
        self.psds.push_back(psd);
    }

    fn detect(&mut self, early: bool) -> Option<Acquisition> {
        let n = self.fft_len;
        // The windowed FFT input is dead until the next hop. Reuse its
        // two components for mean power and the forward noise-floor pass.
        let count = self.psds.len() as Real;
        let mut lr = self.psd_sum[0] / count;
        let mut total = 0.0;
        for (pair, &sum) in self.work.iter_mut().zip(&self.psd_sum) {
            let power = sum / count;
            total += power;
            lr = (lr - power) * LAMBDA_FLOOR + power;
            *pair = Cplx::new(power, lr);
        }
        self.last_normalised.resize(n, 0.0);
        let norm = &mut self.last_normalised;
        let mut rl = self.work[n - 1].re;
        for (value, pair) in norm.iter_mut().zip(&self.work).rev() {
            rl = (rl - pair.re) * LAMBDA_FLOOR + pair.re;
            let floor = 0.5 * (pair.im + rl);
            *value = if floor > 0.0 { pair.re / floor } else { 0.0 };
        }

        // Both supported rates use the same observation duration and bin spacing.
        let bin_hz = crate::real(SAMPLE_RATE) / FFT_LEN as Real;
        let half = (n / 2) as isize;
        let lo = ((self.search.min_hz / bin_hz).floor() as isize + half).max(0) as usize;
        let hi =
            ((self.search.max_hz / bin_hz).ceil() as isize + half).min(n as isize - 1) as usize;

        let mut best: Option<(usize, bool, Real)> = None;
        let orientations: &[bool] = if self.allow_inverted {
            &[false, true]
        } else {
            &[false]
        };
        for &inv in orientations {
            for d in lo..=hi {
                let idx = |off: usize| -> Option<usize> {
                    if inv {
                        d.checked_sub(off)
                    } else {
                        (d + off < n).then_some(d + off)
                    }
                };
                let (Some(a), Some(b), Some(c)) =
                    (idx(PILOT_BINS[0]), idx(PILOT_BINS[1]), idx(PILOT_BINS[2]))
                else {
                    continue;
                };
                let [a, b, c] = [norm[a], norm[b], norm[c]];
                let score = a + b + c;
                let threshold = if early { EARLY_PEAK_BOUND } else { PEAK_BOUND };
                if score <= threshold || early && a.min(b).min(c) < EARLY_MIN_PILOT {
                    continue;
                }
                // Reject single sinusoids: the three pilots must have similar power.
                let mut v = [a, b, c];
                v.sort_by(|x, y| x.partial_cmp(y).unwrap_or(core::cmp::Ordering::Equal));
                if v[1] / v[2] < MAX_RATIO_HIGH && v[0] / v[2] < MAX_RATIO_LOW {
                    continue;
                }
                if best.is_none_or(|(_, _, s)| score > s) {
                    best = Some((d, inv, score));
                }
            }
        }
        // Parseval: Σ|X|² = N·Σ|x·w|².
        let power = total / (n as Real * self.window_energy);
        best.map(|(d, inv, score)| Acquisition {
            dc_hz: (d as isize - half) as Real * bin_hz,
            inverted: inv,
            score,
            power,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pilot_lock_after_recycling_silent_spectra() {
        for rate in [SampleRate::Hz24000, SampleRate::default()] {
            let mut search = FreqAcquisition::at_rate(false, true, rate);
            let span = ANALYSIS_SPAN / rate.divisor();
            assert!(search.push(&vec![Cplx::default(); 2 * span]).is_none());
            let dc = -5000.0;
            let pilots: Vec<_> = (0..span).map(|i| {
                let t = (core::f64::consts::TAU as Real) * i as Real / rate.hz() as Real;
                [750.0, 2250.0, 3000.0].iter().map(|offset| {
                    let phase = (dc + offset) * t;
                    Cplx::new(phase.cos(), phase.sin())
                }).sum::<Cplx>()
            }).collect();
            let found = search.push(&pilots).expect("pilot triplet");
            assert_eq!(found.dc_hz, dc);
            assert!(!found.inverted);
            assert_eq!(search.psds.len(), NUM_AVERAGE);
            search.reset();
            assert!(search.push(&vec![Cplx::default(); span]).is_none());
        }
    }
}
