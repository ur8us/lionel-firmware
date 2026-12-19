#![allow(unused_imports)]
//! Channel estimation and equalisation (port of Dream's `CChannelEstimation`):
//! Wiener interpolation in time ([`time_wiener`]) at the gain-reference grid, then
//! Wiener interpolation in frequency to every carrier, adapted to the SNR and to the
//! delay spread measured by the impulse-response tracker ([`track`]). Also produces
//! the SNR (from FAC decisions, like Dream), MER/WMER and per-carrier SNR.

use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;
pub mod time_wiener;
pub mod track;

use crate::cellmap::CellMap;
use crate::dsp::{Levinson, iir1, iir1_lambda};
use crate::fec::qam::{EqCell, Mapping};
use crate::params::{RobustnessMode, SAMPLE_RATE};
use crate::tables::{DATA_CELL_POWER, QAM4, QAM16, QAM64_SM};
use crate::{Cplx, Real};
use alloc::collections::VecDeque;
use alloc::rc::Rc;
use core::f32::consts::PI;
use time_wiener::TimeWiener;
pub use track::PdsAxis;
use track::{PdsTracker, TrackOutput};

const INIT_SNR_WIEN_FREQ_DB: Real = 30.0;
const INIT_SNR_ESTIM_DB: Real = 20.0;
const TICONST_SNREST_FAST: Real = 30.0;
const TICONST_SNREST_MSC: Real = 1.0;

fn freq_wiener_len(mode: RobustnessMode) -> usize {
    match mode {
        RobustnessMode::A => 6,
        RobustnessMode::B | RobustnessMode::C => 11,
        RobustnessMode::D => 13,
    }
}

/// One equalised OFDM symbol leaving the channel estimator.
#[derive(Debug, Clone)]
pub struct EqSymbol {
    /// Symbol index within the frame.
    pub symbol: usize,
    /// Equalised cells with channel power as reliability.
    pub cells: Vec<EqCell>,
    /// Channel estimate per carrier.
    pub chan: Vec<Cplx>,
    /// Cumulative timing shift of this symbol's window (samples at 48 kHz), the timing
    /// `chan` refers to.
    pub cum_shift: i64,
}

/// Measurements published by the estimator.
#[derive(Debug, Clone, Copy, Default)]
pub struct ChanStats {
    /// SNR in the nominal bandwidth, dB (None during initialisation).
    pub snr_db: Option<Real>,
    /// MER and weighted MER of the MSC over the last frame, dB.
    pub mer_db: Option<Real>,
    pub wmer_db: Option<Real>,
    /// MER of the FAC cells over the last frame, dB (diagnostic).
    pub fac_mer_db: Option<Real>,
    /// Mean |H|^2 over the FAC cells of the last frame (diagnostic).
    pub fac_chan_pow: Real,
    /// Doppler spread estimate (2σ), Hz.
    pub doppler_hz: Real,
    /// Delay spread estimate, ms: the smallest of the per-symbol estimates (the span
    /// of the impulse response holding its energy above the noise) over the last
    /// second, as Dream displays it — a single estimate is inflated by the noise in the
    /// impulse response. The frequency Wiener filter uses the current estimate.
    pub delay_ms: Real,
}

#[derive(Debug)]
pub struct ChannelEstimator {
    map: Rc<CellMap>,
    n_car: usize,
    x: usize,
    num_pil: usize,
    dc_grid: Option<usize>,
    tw: TimeWiener,
    track: PdsTracker,
    hist: VecDeque<(Vec<Cplx>, usize, i64)>,
    cum_shift: i64,
    init_cnt: usize,
    grid: Vec<Cplx>,
    channel_buffer: Vec<Cplx>,
    cell_buffer: Vec<EqCell>,
    // Frequency Wiener.
    fw_len: usize,
    fw_layout: Vec<(usize, usize)>,
    fw_taps: Vec<Cplx>,
    fw_params: Option<(Real, Real, Real)>,
    // SNR estimation.
    snr_estimate: Real,
    snr_init_cnt: usize,
    snr_init_phase: bool,
    sig_est: Real,
    noise_est: Real,
    init_sig_cnt: usize,
    init_noise_cnt: usize,
    fac_noise_sym: Vec<Real>,
    fac_sig_sym: Vec<Real>,
    fac_noise_sum: Real,
    fac_sig_sum: Real,
    lam_fast: Real,
    lam_msc: Real,
    snr_fac_corr: Real,
    snr_pil_corr: Real,
    sys_to_nom_bw: Real,
    // MSC quality.
    pub msc_mapping: Option<Mapping>,
    noise_msc: Vec<Real>,
    sig_msc: Vec<Real>,
    mer_acc: Real,
    mer_cnt: usize,
    wmm_noise: Real,
    wmm_sig: Real,
    fac_err_acc: Real,
    fac_pow_acc: Real,
    fac_cnt: usize,
    pub stats: ChanStats,
    /// Per-symbol delay spread estimates of the last second, ms (for `stats.delay_ms`).
    delay_hist: VecDeque<Real>,
    /// Latest outputs of the impulse-response tracker.
    pub last_track: TrackOutput,
}

impl ChannelEstimator {
    pub fn new(map: Rc<CellMap>) -> Self {
        let n_car = map.num_carriers;
        let x = map.scattered.freq_int;
        let num_pil = (n_car - 1) / x + 1;
        let dc_grid = if map.mode() == RobustnessMode::D {
            (0..n_car).find(|&c| map.cell(0, c).is_dc())
        } else {
            None
        };
        let tw = TimeWiener::new(&map);
        let delay = tw.delay;
        let track = PdsTracker::new(&map, num_pil, delay + 1);
        let fw_len = freq_wiener_len(map.mode());
        let fw_rows = (fw_len - 1) * x + 1;
        let fw_layout = (0..n_car)
            .map(|carrier| {
                let cur = carrier / x;
                let mut offset = cur.saturating_sub(fw_len / 2).min(num_pil - fw_len);
                // Mode D's empty DC carrier is another spectrum edge.
                if let Some(dc) = dc_grid {
                    if dc > cur && dc - cur < fw_len {
                        offset = dc - fw_len;
                    }
                    if cur > dc && cur - dc < fw_len {
                        offset = dc + 1;
                    }
                }
                let row = (carrier - offset * x).min(fw_rows - 1);
                (offset, row * fw_len)
            })
            .collect();
        let ns = map.symbols_per_frame;
        let sym_rate = crate::real(SAMPLE_RATE) / map.mode().symbol_len() as Real;
        let sys_bw = n_car as Real / map.mode().fft_size() as Real * crate::real(SAMPLE_RATE);
        let nom_bw = map.occupancy().bandwidth_khz() * 1000.0;
        let mut est = Self {
            n_car,
            x,
            num_pil,
            dc_grid,
            tw,
            track,
            hist: VecDeque::with_capacity(delay + 1),
            cum_shift: 0,
            init_cnt: delay,
            grid: vec![Cplx::new(0.0, 0.0); num_pil],
            channel_buffer: Vec::new(),
            cell_buffer: Vec::new(),
            fw_len,
            fw_layout,
            fw_taps: vec![Cplx::new(0.0, 0.0); fw_rows * fw_len],
            fw_params: None,
            snr_estimate: 10f32.powf(INIT_SNR_ESTIM_DB / 10.0),
            snr_init_cnt: 5 * ns,
            snr_init_phase: true,
            sig_est: 0.0,
            noise_est: 0.0,
            init_sig_cnt: 0,
            init_noise_cnt: 0,
            fac_noise_sym: vec![0.0; ns],
            fac_sig_sym: vec![0.0; ns],
            fac_noise_sum: 0.0,
            fac_sig_sum: 0.0,
            lam_fast: iir1_lambda(TICONST_SNREST_FAST, sym_rate),
            lam_msc: iir1_lambda(TICONST_SNREST_MSC, sym_rate),
            snr_fac_corr: map.avg_power_per_symbol / n_car as Real,
            snr_pil_corr: map.avg_scattered_pilot_power * n_car as Real / map.avg_power_per_symbol,
            sys_to_nom_bw: sys_bw / nom_bw,
            msc_mapping: None,
            noise_msc: vec![0.0; n_car],
            sig_msc: vec![0.0; n_car],
            mer_acc: 0.0,
            mer_cnt: 0,
            wmm_noise: 0.0,
            wmm_sig: 0.0,
            fac_err_acc: 0.0,
            fac_pow_acc: 0.0,
            fac_cnt: 0,
            stats: ChanStats::default(),
            delay_hist: VecDeque::new(),
            last_track: TrackOutput::default(),
            map,
        };
        let (gn, gd) = est.map.mode().guard_ratio();
        est.update_freq_wiener(
            10f32.powf(INIT_SNR_WIEN_FREQ_DB / 10.0),
            gn as Real / gd as Real,
            0.0,
        );
        est
    }

    /// Channel-estimation delay in symbols.
    pub fn delay(&self) -> usize {
        self.tw.delay
    }

    /// Enable Wiener-filter adaptation in time (Dream enables it on entering tracking).
    pub fn start_time_wiener_tracking(&mut self) {
        self.tw.tracking = true;
    }

    /// Enable impulse-response based timing tracking.
    pub fn start_timing_tracking(&mut self) {
        self.track.tracking = true;
    }

    pub fn timing_tracking(&self) -> bool {
        self.track.tracking
    }

    /// Restart the impulse-response based SRO measurement.
    pub fn reset_sro_tracking(&mut self) {
        self.track.reset_sro();
    }

    /// Averaged power delay profile ordered by delay, and its delay axis (plotting).
    pub fn power_delay_profile(&self) -> (Vec<Real>, PdsAxis) {
        self.track.pds_view()
    }

    fn update_freq_wiener(&mut self, snr: Real, len_ratio: Real, offs_ratio: Real) {
        // SNR updates at frame cadence. The delay tracker reports integer
        // bins, so adjacent symbols often use identical Wiener taps.
        let snr = snr.max(1.0);
        let params = (snr, len_ratio, offs_ratio);
        if self.fw_params == Some(params) {
            return;
        }
        self.fw_params = Some(params);
        let l = self.fw_len;
        let x = self.x;
        let n_filters = self.fw_taps.len() / l;
        // Both sequences are sampled on the same uniform lag grid. One
        // rotation each generates the whole short table without sin/cos
        // calls per lag when the channel estimate changes.
        let angle = PI * len_ratio;
        let sinc_step = Cplx::from_polar(1.0, angle);
        let phase_step = Cplx::from_polar(1.0, PI * (len_ratio + 2.0 * offs_ratio));
        let (mut sine, mut phase) = (Cplx::new(1.0, 0.0), Cplx::new(1.0, 0.0));
        let mut correlation = Vec::with_capacity(n_filters);
        let mut phasor = Vec::with_capacity(n_filters);
        correlation.push(1.0);
        phasor.push(phase);
        for lag in 1..n_filters {
            sine *= sinc_step;
            phase *= phase_step;
            correlation.push(if angle == 0.0 { 1.0 } else { sine.im / (lag as Real * angle) });
            phasor.push(phase);
        }
        let mut rpp: Vec<Real> = correlation.iter().step_by(x).copied().collect();
        rpp[0] += 1.0 / snr;
        let solver = Levinson::new(&rpp);
        let mut rhp = vec![0.0; l];
        let mut weights = vec![0.0; l];
        for (diff, filter) in self.fw_taps.chunks_exact_mut(l).enumerate() {
            for (i, rhs) in rhp.iter_mut().enumerate() {
                *rhs = correlation[(i * x).abs_diff(diff)];
            }
            solver.solve(&rhp, &mut weights);
            for (i, (tap, &weight)) in filter.iter_mut().zip(&weights).enumerate() {
                let lag = i * x;
                let rot = phasor[lag.abs_diff(diff)];
                *tap = weight * if lag < diff { rot.conj() } else { rot };
            }
        }
    }

    /// Process one demodulated symbol (`s` = frame symbol index, `shift` = timing
    /// shift of this window). Returns the equalised symbol `delay` symbols later.
    pub fn process(&mut self, sym: &[Cplx], s: usize, shift: i64) -> Option<EqSymbol> {
        let map = Rc::clone(&self.map);
        self.cum_shift += shift;
        let mut current = if self.hist.len() > self.tw.delay {
            self.hist.pop_front().unwrap().0
        } else {
            Vec::new()
        };
        current.clear();
        current.extend_from_slice(sym);
        self.hist.push_back((current, s, self.cum_shift));
        let out_cum = self.hist.front().map(|h| h.2).unwrap_or(self.cum_shift);

        let snr_pil = self.snr_estimate * self.snr_pil_corr;
        let mut grid = core::mem::take(&mut self.grid);
        let snr_after_ti =
            self.tw
                .estimate(&map, sym, s, self.cum_shift, out_cum, snr_pil, &mut grid);
        if let Some(dc) = self.dc_grid {
            grid[dc] = Cplx::new(0.0, 0.0);
        }

        if self.init_cnt > 0 {
            self.init_cnt -= 1;
            self.grid = grid;
            return None;
        }

        // Impulse-response tracking and delay spread.
        self.last_track = self.track.process(&grid, shift);
        let t = self.last_track;
        self.update_freq_wiener(
            snr_after_ti,
            t.pds_len / self.n_car as Real,
            t.pds_offset / self.n_car as Real,
        );

        // Frequency interpolation.
        let mut chan = core::mem::take(&mut self.channel_buffer);
        chan.resize(self.n_car, Cplx::new(0.0, 0.0));
        // A fixed trip count lets the M33 compiler unroll Mode A's six
        // complex products without changing their order or precision.
        let interpolate = |length: usize, chan: &mut [Cplx]| {
            for (h, &(offset, row)) in chan.iter_mut().zip(&self.fw_layout) {
                let mut acc = Cplx::new(0.0, 0.0);
                let taps = &self.fw_taps[row..row + length];
                for (&pilot, &tap) in grid[offset..][..length].iter().zip(taps) {
                    acc += pilot * tap;
                }
                *h = acc;
            }
        };
        if self.fw_len == 6 {
            interpolate(6, &mut chan);
        } else {
            interpolate(self.fw_len, &mut chan);
        }
        self.grid = grid;

        // Equalise the delayed symbol.
        let (data, out_s, cum_shift) = self.hist.front().expect("history filled");
        let (out_s, cum_shift) = (*out_s, *cum_shift);
        let mut cells = core::mem::take(&mut self.cell_buffer);
        cells.clear();
        cells.extend(data
            .iter()
            .zip(&chan)
            .map(|(r, h)| {
                let p = h.norm_sqr();
                if p > 0.0 {
                    EqCell {
                        sig: r / h,
                        chan: p,
                    }
                } else {
                    EqCell {
                        sig: Cplx::new(0.0, 0.0),
                        chan: 0.0,
                    }
                }
            }));

        self.update_quality(&map, &cells, out_s);
        Some(EqSymbol {
            symbol: out_s,
            cells,
            chan,
            cum_shift,
        })
    }

    pub(crate) fn recycle(&mut self, symbol: EqSymbol) {
        self.channel_buffer = symbol.chan;
        self.cell_buffer = symbol.cells;
    }

    fn update_quality(&mut self, map: &CellMap, cells: &[EqCell], s: usize) {
        let row = map.symbol_cells(s);
        let min_dist4 = |c: Cplx| -> Real {
            (c.re.abs() - QAM4[0]).powi(2) + (c.im.abs() - QAM4[0]).powi(2)
        };

        // SNR from FAC decisions.
        if self.snr_init_cnt > 0 {
            for (c, ty) in row.iter().enumerate() {
                if ty.is_data() || ty.is_pilot() {
                    self.sig_est += cells[c].chan;
                    self.init_sig_cnt += 1;
                }
                if ty.is_fac() {
                    self.noise_est += cells[c].chan * min_dist4(cells[c].sig);
                    self.init_noise_cnt += 1;
                }
            }
            self.snr_init_cnt -= 1;
        } else {
            if self.snr_init_phase {
                self.sig_est /= self.init_sig_cnt.max(1) as Real;
                self.noise_est /= self.init_noise_cnt.max(1) as Real;
                self.snr_init_phase = false;
            }
            self.fac_noise_sum -= self.fac_noise_sym[s];
            self.fac_sig_sum -= self.fac_sig_sym[s];
            let (mut n, mut g) = (0.0, 0.0);
            for (c, ty) in row.iter().enumerate() {
                if ty.is_fac() {
                    n += min_dist4(cells[c].sig) * cells[c].chan;
                    g += cells[c].chan;
                }
            }
            self.fac_noise_sym[s] = n;
            self.fac_sig_sym[s] = g;
            self.fac_noise_sum += n;
            self.fac_sig_sum += g;
            iir1(&mut self.noise_est, self.fac_noise_sum, self.lam_fast);
            iir1(&mut self.sig_est, self.fac_sig_sum, self.lam_fast);
            self.snr_estimate = bound_snr(self.sig_est, self.noise_est) * self.snr_fac_corr;
            let nom = self.snr_estimate * self.sys_to_nom_bw;
            self.stats.snr_db = Some(if nom > 1.0 { 10.0 * nom.log10() } else { 0.0 });
        }

        for (c, ty) in row.iter().enumerate() {
            if ty.is_fac() {
                self.fac_err_acc += min_dist4(cells[c].sig);
                self.fac_pow_acc += cells[c].chan;
                self.fac_cnt += 1;
            }
        }

        // MSC MER / WMER.
        if let Some(mapping) = self.msc_mapping {
            // The PAM levels are symmetric. Only compare positive magnitudes.
            let error = |v: Real| {
                let a = v.abs();
                if mapping == Mapping::Qam16 {
                    (a - QAM16[0]).abs().min((a - QAM16[2]).abs())
                } else {
                    nearest_err(a, &[QAM64_SM[0], QAM64_SM[2], QAM64_SM[4], QAM64_SM[6]])
                }
            };
            for (c, ty) in row.iter().enumerate() {
                if ty.is_msc() {
                    let e = error(cells[c].sig.re).powi(2)
                        + error(cells[c].sig.im).powi(2);
                    iir1(&mut self.noise_msc[c], e * cells[c].chan, self.lam_msc);
                    iir1(&mut self.sig_msc[c], cells[c].chan, self.lam_msc);
                    self.mer_acc += e;
                    self.mer_cnt += 1;
                    self.wmm_noise += e * cells[c].chan;
                    self.wmm_sig += cells[c].chan;
                }
            }
        }
        if s == map.symbols_per_frame - 1 {
            if self.fac_cnt > 0 {
                let e = self.fac_err_acc / self.fac_cnt as Real;
                self.stats.fac_mer_db = Some(-10.0 * e.max(1e-12).log10());
                self.stats.fac_chan_pow = self.fac_pow_acc / self.fac_cnt as Real;
            }
            self.fac_err_acc = 0.0;
            self.fac_pow_acc = 0.0;
            self.fac_cnt = 0;
            if self.mer_cnt > 0 {
                let mer = bound_snr(DATA_CELL_POWER, self.mer_acc / self.mer_cnt as Real);
                self.stats.mer_db = Some(10.0 * mer.log10());
                let wmer = DATA_CELL_POWER * bound_snr(self.wmm_sig, self.wmm_noise);
                self.stats.wmer_db = Some(10.0 * wmer.log10());
            }
            self.mer_acc = 0.0;
            self.mer_cnt = 0;
            self.wmm_noise = 0.0;
            self.wmm_sig = 0.0;
        }
        self.stats.doppler_hz = 2.0 * self.tw.sigma();
        let ir_sample_ms = map.mode().fft_size() as Real
            / (crate::real(SAMPLE_RATE) * (self.num_pil * self.x) as Real)
            * 1000.0;
        let (gn, gd) = map.mode().guard_ratio();
        let symbol_s = map.mode().fft_size() as Real * (1.0 + gn as Real / gd as Real)
            / crate::real(SAMPLE_RATE);
        let keep = (1.0 / symbol_s).ceil() as usize;
        self.delay_hist
            .push_back((self.last_track.pds_len * ir_sample_ms).max(0.0));
        while self.delay_hist.len() > keep {
            self.delay_hist.pop_front();
        }
        self.stats.delay_ms = self
            .delay_hist
            .iter()
            .copied()
            .fold(Real::INFINITY, Real::min);
    }

    /// Per-carrier SNR (dB) of the MSC cells, for plotting.
    pub fn snr_profile(&self) -> Vec<(i32, Real)> {
        (0..self.n_car)
            .filter(|&c| self.sig_msc[c] != 0.0)
            .map(|c| {
                let v = bound_snr(self.sig_msc[c], self.noise_msc[c])
                    * self.snr_fac_corr
                    * self.sys_to_nom_bw;
                (self.map.carrier_index(c), 10.0 * v.log10())
            })
            .collect()
    }
}

fn nearest_err(v: Real, pam: &[Real]) -> Real {
    pam.iter()
        .map(|p| (v - p).abs())
        .fold(Real::INFINITY, Real::min)
}

fn bound_snr(sig: Real, noise: Real) -> Real {
    let r = if noise.abs() > Real::EPSILON {
        sig / noise
    } else {
        1.0
    };
    r.max(1.0)
}
