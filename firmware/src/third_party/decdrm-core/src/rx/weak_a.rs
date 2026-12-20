//! Weak Mode A service identification at 24 ksps. The normal receiver needs a
//! good FAC within a few frames. On a stationary channel, align successive
//! superframes and combine their repeating control cells before FEC instead.
//! MSC payloads change every frame and must never enter the combiner.
use super::SdcBlock;
use crate::{
    Cplx,
    cellmap::CellMap,
    dsp::fft::Fft,
    fac::Fac,
    fec::{
        mlc::{MlcDecoder, MlcParams},
        qam::EqCell,
    },
    params::{RobustnessMode::A, SpectrumOccupancy},
    tables::{NUM_FAC_CELLS, time_pilots},
};
use alloc::{vec, vec::Vec};
use core::f32::consts::TAU;
use num_traits::Float;

const N: usize = 576;
const GUARD: usize = 64;
const LEN: usize = N + GUARD;
const FRAME: usize = 15;
const SUPER: usize = 3 * FRAME;
const MID: f32 = (GUARD / 2) as f32;
const PREFIX_SYMBOLS: usize = 4 * FRAME;
const SYNC_SYMBOLS: usize = PREFIX_SYMBOLS + SUPER;
// Keep coherence across at most 43.2 seconds without an SDC. This also
// bounds how long a false time-pilot peak can postpone ordinary acquisition.
const MAX_ROUNDS: usize = 36;
const OFFSETS: [i32; 14] = [
    -123, -122, -121, -120, -119, -118, -117, -3, -2, -1, 0, 1, 2, 3,
];
const SO: SpectrumOccupancy = SpectrumOccupancy::SO_4;
const ZERO: Cplx = Cplx::new(0., 0.);

fn osc(turns: f32) -> Cplx {
    Cplx::from_polar(1., TAU * turns)
}
fn bin(k: i32) -> usize {
    k.rem_euclid(N as i32) as usize
}

struct Grid {
    pilots: Vec<Vec<(i32, Cplx)>>,
    control: Vec<Vec<(i32, usize)>>,
    count: usize,
}
impl Grid {
    fn new() -> Self {
        let map = CellMap::new(A, SO).unwrap();
        let mut pilots = vec![Vec::new(); FRAME];
        let mut control = vec![Vec::new(); FRAME];
        let mut count = 0;
        for s in 0..FRAME {
            for c in 0..map.num_carriers {
                let k = map.carrier_index(c);
                if map.cell(s, c).is_pilot() {
                    pilots[s].push((k, map.pilot(s, c).conj()));
                }
            }
            for &c in map.sdc_carriers(s) {
                control[s].push((map.carrier_index(c as usize), count));
                count += 1;
            }
        }
        for (i, &(s, k)) in crate::tables::fac_positions(A).iter().enumerate() {
            control[s as usize].push((k as i32, count + i));
        }
        Self {
            pilots,
            control,
            count,
        }
    }
}

/// One verified set of combined control blocks. No repeated frames are
/// synthesized or counted as extra receptions.
pub struct Report {
    pub fac: [Fac; 3],
    pub new_fac: bool,
    pub sdc: Option<SdcBlock>,
}

pub struct WeakA {
    buf: Vec<Cplx>,
    cp: Vec<Cplx>,
    fft: Fft,
    bins: Vec<Cplx>,
    grid: Grid,
    scores: Vec<f32>,
    symbols: usize,
    skip: usize,
    carrier: i32,
    fractional: f32,
    delay: f32,
    phase: usize,
    cells: Vec<Cplx>,
    low: usize,
    rounds: usize,
    reported: Option<[Fac; 3]>,
    live: Vec<EqCell>,
    direct: bool,
    response: Vec<Cplx>,
    coverage: Vec<f32>,
}
impl WeakA {
    /// Reference carrier relative to the centre of the input I/Q passband.
    pub fn dc_frequency_hz(&self) -> f32 {
        (self.carrier as f32 + self.fractional) * A.carrier_spacing()
    }

    pub fn new() -> Self {
        let grid = Grid::new();
        Self {
            buf: vec![ZERO; LEN],
            cp: vec![ZERO; LEN],
            fft: Fft::new(N),
            bins: vec![ZERO; N],
            cells: vec![ZERO; 3 * (grid.count + NUM_FAC_CELLS)],
            grid,
            scores: vec![0.; FRAME * OFFSETS.len()],
            symbols: 0,
            skip: 0,
            carrier: 0,
            fractional: 0.,
            delay: MID,
            phase: 0,
            low: 0,
            rounds: 0,
            response: vec![ZERO; N],
            coverage: vec![0.; N],
            reported: None,
            live: vec![
                EqCell {
                    sig: ZERO,
                    chan: 1.
                };
                NUM_FAC_CELLS
            ],
            direct: false,
        }
    }

    /// Once the pilots establish frame timing we can watch for a direct
    /// FAC here, without simultaneously running a second OFDM receiver.
    pub fn tracking(&self) -> bool {
        self.symbols >= SYNC_SYMBOLS
    }

    pub fn direct_fac(&self) -> bool {
        self.direct
    }

    pub fn push(&mut self, input: &[f32]) -> Option<Report> {
        let mut result = None;
        for v in input.chunks_exact(2) {
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            let i = self.phase;
            let x = Cplx::new(v[0], v[1]);
            if self.symbols < PREFIX_SYMBOLS && (self.symbols != 0 || i >= N) {
                let j = if i < N { i + GUARD } else { i - N };
                self.cp[j] += x * self.buf[j].conj();
            }
            self.buf[i] = x;
            self.phase += 1;
            if self.phase == LEN {
                self.phase = 0;
                if let Some(report) = self.symbol() {
                    result = Some(report);
                }
            }
        }
        result
    }

    fn reset(&mut self) {
        self.symbols = 0;
        self.delay = MID;
        self.low = 0;
        self.rounds = 0;
        self.reported = None;
        self.cp.fill(ZERO);
        self.scores.fill(0.);
        self.cells.fill(ZERO);
        self.response.fill(ZERO);
        self.coverage.fill(0.);
    }

    fn timing(&mut self) {
        // Remove the contribution of steady carriers to lag-N correlation.
        let mean = self.cp.iter().copied().sum::<Cplx>() / (LEN as f32);
        let mut r = self.cp[..GUARD].iter().copied().sum::<Cplx>() - mean * (GUARD as f32);
        let (mut best, mut pos) = (r, 0);
        for i in 0..LEN - 1 {
            r += self.cp[(i + GUARD) % LEN] - self.cp[i];
            if r.norm_sqr() > best.norm_sqr() {
                best = r;
                pos = i + 1;
            }
        }
        let power = self.buf.iter().map(|x| x.norm_sqr()).sum::<f32>() / (LEN as f32);
        if best.norm_sqr() < (power * PREFIX_SYMBOLS as f32 * GUARD as f32 * 0.06).powi(2)
            || power <= 0.
        {
            self.reset();
            return;
        }
        self.fractional = best.arg() / TAU;
        self.skip = pos;
    }

    fn symbol(&mut self) -> Option<Report> {
        self.symbols += 1;
        if self.symbols <= PREFIX_SYMBOLS {
            if self.symbols == PREFIX_SYMBOLS {
                self.timing();
            }
            return None;
        }
        let step = osc(-self.fractional / N as f32);
        let mut mix = Cplx::new(1., 0.);
        for (v, x) in self.bins.iter_mut().zip(&self.buf[GUARD / 2..]) {
            *v = *x * mix;
            mix *= step;
        }
        self.fft.forward(&mut self.bins);
        let rms = (self.bins.iter().map(|x| x.norm_sqr()).sum::<f32>() / N as f32)
            .sqrt()
            .max(1e-10);
        for v in &mut self.bins {
            *v /= rms;
            if v.norm_sqr() > 9. {
                *v *= 3. / v.norm();
            }
        }
        if self.symbols <= SYNC_SYMBOLS {
            self.find_frame();
            return None;
        }
        let s = (self.symbols - SYNC_SYMBOLS - 1) % SUPER;
        let sym = s % FRAME;
        let frame = s / FRAME;
        // Fit a common complex gain and a linear phase slope to this
        // symbol. Search five half-sample offsets around the tracked delay.
        let mut h = ZERO;
        let mut shift = 0.;
        for trial in -2..=2 {
            let d = self.delay + 0.5 * trial as f32;
            let mut u = ZERO;
            for &(k, p) in &self.grid.pilots[sym] {
                u += self.bins[bin(k + self.carrier)] * p * osc(k as f32 * d / N as f32);
            }
            if u.norm_sqr() > h.norm_sqr() {
                h = u;
                shift = 0.5 * trial as f32;
            }
        }
        if h.norm_sqr() < 4. * self.grid.pilots[sym].len() as f32 {
            self.low += 1;
            if self.low > 30 {
                self.reset();
                return None;
            }
        } else {
            self.low = self.low.saturating_sub(2);
        }
        if sym == 0 {
            self.live.fill(EqCell {
                sig: ZERO,
                chan: 1.,
            });
        }
        if h.norm_sqr() > 0. {
            let gain = self.grid.pilots[sym]
                .iter()
                .map(|(_, p)| p.norm_sqr())
                .sum::<f32>();
            let weight = h.conj() * gain / h.norm_sqr().max((gain * 0.4).powi(2));
            for &(k, p) in &self.grid.pilots[sym] {
                self.response[bin(k)] += self.bins[bin(k + self.carrier)]
                    * p
                    * weight
                    * osc(k as f32 * (self.delay + shift) / N as f32);
                self.coverage[bin(k)] += p.norm_sqr();
            }
            let start = frame * (self.grid.count + NUM_FAC_CELLS);
            for &(k, idx) in &self.grid.control[sym] {
                let v = self.bins[bin(k + self.carrier)]
                    * weight
                    * osc(k as f32 * (self.delay + shift) / N as f32);
                self.cells[start + idx] += v;
                if idx >= self.grid.count {
                    self.live[idx - self.grid.count].sig = v;
                }
            }
        }
        // Carry fractional clock drift across symbols. Slip by one sample
        // at a time, keeping the FFT inside the cyclic prefix.
        self.delay += 0.12 * shift;
        if self.delay < MID - 1. {
            self.buf[0] = self.buf[LEN - 1];
            self.phase = 1;
            self.delay += 1.;
        } else if self.delay > MID + 1. {
            self.skip = 1;
            self.delay -= 1.;
        }
        if sym == FRAME - 1 {
            let mut bits = Vec::new();
            MlcDecoder::new(MlcParams::fac(), 0).decode(&self.live, &mut bits);
            if let Some(f) = Fac::parse(&bits)
                && f.channel.occupancy == SO
            {
                self.direct = true;
                return None;
            }
        }
        if s != SUPER - 1 {
            return None;
        }
        self.rounds += 1;
        if self.rounds >= 4 && self.rounds % 2 == 0 {
            if let Some(report) = self.decode() {
                if report.sdc.is_some() {
                    self.rounds = 0;
                    self.reported = None;
                    self.cells.fill(ZERO);
                    self.response.fill(ZERO);
                    self.coverage.fill(0.);
                    return Some(report);
                }
                if report.new_fac && self.rounds < MAX_ROUNDS {
                    self.reported = Some(report.fac);
                    return Some(report);
                }
            }
        }
        if self.rounds >= MAX_ROUNDS {
            self.reset();
        }
        None
    }

    fn find_frame(&mut self) {
        // Try the wide receiver's -5 kHz reference and centred baseband.
        // The cyclic prefix already resolved the fractional bin offset.
        let phase = (self.symbols - PREFIX_SYMBOLS - 1) % FRAME;
        for (i, &offset) in OFFSETS.iter().enumerate() {
            let mut u = ZERO;
            for &(k, p) in time_pilots(A) {
                u += self.bins[bin(k as i32 + offset)]
                    * osc(k as f32 * MID / N as f32 - p as f32 / 1024.);
            }
            self.scores[i * FRAME + phase] += u.norm_sqr();
        }
        if self.symbols == SYNC_SYMBOLS {
            let (idx, &peak) = self
                .scores
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
                .unwrap();

            if peak < 250. {
                self.reset();
                return;
            }
            self.carrier = OFFSETS[idx / FRAME];
            self.skip = idx % FRAME * LEN;
        }
    }

    fn decode(&self) -> Option<Report> {
        let mut decoder = MlcDecoder::new(MlcParams::fac(), 0);
        let mut bits = Vec::new();
        let mut facs = Vec::with_capacity(3);
        let cells = |x: &[Cplx]| {
            x.iter()
                .map(|v| EqCell {
                    sig: *v / self.rounds as f32,
                    chan: 1.,
                })
                .collect::<Vec<_>>()
        };
        let stride = self.grid.count + NUM_FAC_CELLS;
        for fr in self.cells.chunks_exact(stride) {
            decoder.decode(&cells(&fr[self.grid.count..]), &mut bits);
            let f = Fac::parse(&bits)?;
            if f.channel.occupancy != SO {
                return None;
            }
            facs.push(f);
        }
        let first = facs.iter().position(|f| f.channel.frame_index == 0)?;
        let fac = [facs[first], facs[(first + 1) % 3], facs[(first + 2) % 3]];
        for (i, f) in fac.iter().enumerate() {
            let mut ch = f.channel;
            if ch.frame_index as usize != i {
                return None;
            }
            ch.frame_index = 0;
            ch.afs_valid = fac[0].channel.afs_valid;
            if ch != fac[0].channel {
                return None;
            }
        }
        // The three possible frame phases were accumulated separately.
        // Only the first frame of a verified triplet contains SDC.
        let new_fac = self.reported != Some(fac);
        let mut decoder = MlcDecoder::new(
            MlcParams::sdc(fac[0].channel.sdc_mode.mapping(), self.grid.count),
            2,
        );
        let mut eq = cells(&self.cells[first * stride..first * stride + self.grid.count]);
        decoder.decode(&eq, &mut bits);
        let sdc = SdcBlock::from_bits(&bits);
        if sdc.crc_ok {
            return Some(Report {
                fac,
                new_fac,
                sdc: Some(sdc),
            });
        }
        // A narrow receive filter or selective fade can erase one edge.
        // Estimate the residual response from nearby pilots over the whole
        // integration, downweight fades and retry only if the CRC failed.
        for group in &self.grid.control {
            for &(k, i) in group {
                if i >= eq.len() {
                    continue;
                }
                let mut h = ZERO;
                let mut gain = 0.;
                for j in k - 6..=k + 6 {
                    h += self.response[bin(j)];
                    gain += self.coverage[bin(j)];
                }
                h /= gain.max(1.);
                let a = h.norm_sqr();
                if a < 0.08 {
                    eq[i] = EqCell {
                        sig: ZERO,
                        chan: 0.,
                    }
                } else {
                    eq[i].sig = eq[i].sig * h.conj() / a;
                    eq[i].chan = a;
                }
            }
        }
        decoder.decode(&eq, &mut bits);
        let sdc = SdcBlock::from_bits(&bits);
        Some(Report {
            fac,
            new_fac,
            sdc: sdc.crc_ok.then_some(sdc),
        })
    }
}
