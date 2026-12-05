#![allow(unused_imports)]
//! Multilevel coding (ES 201 980 §7.3): partitioning of the bit stream over the
//! QAM levels, per-level punctured convolutional coding and bit interleaving, and the
//! iterative multistage decoder (port of Dream's `CMLC`, `CMLCEncoder`,
//! `CMLCDecoder`).

use super::BitMetric;
use super::conv;
use super::dispersal;
use super::interleaver::BitInterleaver;
use super::puncture::{PunctureSpec, TailRule, coded_len, mask_table};
use super::qam::{EqCell, Mapping, MetricKind};
use super::viterbi::ViterbiDecoder;
use crate::Cplx;
use crate::tables::{
    BIT_INTERLEAVER_T0, CODE_RATES, FAC_RATE, MSC16_SM, MSC64_HMMIX, MSC64_HMSYM, MSC64_SM,
    NUM_FAC_CELLS, PunctureMask, RATE_1_6, RATE_2_5, SDC4_RATE, SDC16_RATES,
};
use alloc::{format, string::String, vec, vec::Vec};
use num_traits::Float;

/// Number of FAC information bits per frame (incl. CRC) (§7.5.3).
pub const FAC_BITS: usize = 72;

/// Protection levels of the MSC (from the SDC multiplex description, §6.4.3.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MscProtection {
    /// Protection level of part A (higher protected part), 0..=3 (0..=1 for 16-QAM).
    pub part_a: usize,
    /// Protection level of part B (lower protected part).
    pub part_b: usize,
    /// Protection level of the hierarchical (VSPP) part, 0..=3.
    pub hierarchical: usize,
}

/// Coding parameters of one MLC level.
#[derive(Debug, Clone)]
pub struct LevelParams {
    /// Information bits in part A / part B (M_p,1, M_p,2).
    pub bits_a: usize,
    pub bits_b: usize,
    /// Code-rate indices (into `CODE_RATES`) for part A / part B.
    pub rate_a: usize,
    pub rate_b: usize,
    /// Bit interleaver type (index into `BIT_INTERLEAVER_T0`), if any.
    pub interleaver: Option<usize>,
}

/// Full MLC configuration of one logical channel (FAC, SDC or MSC frame).
#[derive(Debug, Clone)]
pub struct MlcParams {
    pub mapping: Mapping,
    /// Cells per coded block (65 for the FAC, N_SDC, N_MUX).
    pub cells: usize,
    /// Cells of part A / part B (N₁, N₂).
    pub n1: usize,
    pub n2: usize,
    pub levels: Vec<LevelParams>,
    /// Bits in the higher protected part (L₁ in the standard; Dream's `iL[0]`).
    pub bits_hpp: usize,
    /// Bits in the lower protected part (L₂; Dream's `iL[1]`).
    pub bits_lpp: usize,
    /// Bits in the very strongly protected (hierarchical) part (L_VSPP; `iL[2]`).
    pub bits_vspp: usize,
    tail_rule: TailRule,
    is_fac: bool,
}

fn rate_of(idx: usize) -> f32 {
    CODE_RATES[idx].rate()
}

fn floor_bits(idx: usize, coded: i64) -> usize {
    let r = &CODE_RATES[idx];
    if coded <= 0 {
        return 0;
    }
    r.rx * (coded as usize / r.ry)
}

impl MlcParams {
    /// FAC: 4-QAM, R = 0.6, 72 bits in 65 cells.
    pub fn fac() -> Self {
        Self {
            mapping: Mapping::Qam4,
            cells: NUM_FAC_CELLS,
            n1: 0,
            n2: NUM_FAC_CELLS,
            levels: vec![LevelParams {
                bits_a: 0,
                bits_b: FAC_BITS,
                rate_a: 0,
                rate_b: FAC_RATE,
                interleaver: Some(1),
            }],
            bits_hpp: 0,
            bits_lpp: FAC_BITS,
            bits_vspp: 0,
            tail_rule: TailRule::Standard,
            is_fac: true,
        }
    }

    /// Mode E FAC uses 244 four-QAM cells and the unpunctured mother code.
    pub fn fac_mode_e() -> Self {
        let mut params = Self::fac();
        params.cells = 244;
        params.n2 = 244;
        params.levels[0].bits_b = 116;
        params.levels[0].rate_b = 0;
        params.bits_lpp = 116;
        params
    }

    /// Mode E uses 936 SDC cells with 4-QAM at rate 1/2 or 1/4.
    pub fn sdc_mode_e(strong: bool) -> Self {
        let mut params = Self::sdc(Mapping::Qam4, 936);
        if strong {
            params.levels[0].rate_b = 0;
            params.levels[0].bits_b = 465;
            params.bits_lpp = 465;
        }
        params
    }

    /// Mode E MSC parameters (ES 201 980 tables 29, 31 and 45).
    pub fn msc_mode_e(mapping: Mapping, prot: MscProtection, part_a_bytes: usize) -> Option<Self> {
        let rates: &[(&[usize], usize)] = match mapping {
            Mapping::Qam4 => &[(&[0], 4), (&[2], 3), (&[RATE_2_5], 5), (&[4], 2)],
            Mapping::Qam16 => &[
                (&[RATE_1_6, 4], 6), (&[0, 5], 28), (&[2, 7], 3), (&[4, 9], 4),
            ],
            _ => return None,
        };
        let &(rates_a, multiple) = rates.get(prot.part_a)?;
        let &(rates_b, _) = rates.get(prot.part_b)?;
        let bits_per_multiple: usize = rates_a.iter().map(|&idx| {
            let r = CODE_RATES[idx];
            2 * r.rx * (multiple / r.ry)
        }).sum();
        let n1 = part_a_bytes.checked_mul(8)?.div_ceil(bits_per_multiple).checked_mul(multiple)?;
        let cells = MODE_E_MSC_CELLS;
        let n2 = cells.checked_sub(n1)?;
        if n2 < 6 { return None; }
        let levels: Vec<_> = rates_a.iter().zip(rates_b).enumerate().map(|(i, (&a, &b))| {
            let r = CODE_RATES[a];
            LevelParams {
                bits_a: 2 * n1 * r.rx / r.ry,
                bits_b: floor_bits(b, 2 * n2 as i64 - 12),
                rate_a: a,
                rate_b: b,
                interleaver: Some(if mapping == Mapping::Qam4 { 1 } else { i }),
            }
        }).collect();
        Some(Self {
            mapping, cells, n1, n2,
            bits_hpp: levels.iter().map(|level| level.bits_a).sum(),
            bits_lpp: levels.iter().map(|level| level.bits_b).sum(),
            bits_vspp: 0,
            levels,
            tail_rule: TailRule::Standard,
            is_fac: false,
        })
    }

    /// SDC with 4-QAM (R = 0.5) or 16-QAM (R = 0.5) over `n_sdc` cells.
    pub fn sdc(mapping: Mapping, n_sdc: usize) -> Self {
        let coded = 2 * n_sdc as i64 - 12;
        let levels = match mapping {
            Mapping::Qam4 => vec![LevelParams {
                bits_a: 0,
                bits_b: floor_bits(SDC4_RATE, coded),
                rate_a: 0,
                rate_b: SDC4_RATE,
                interleaver: Some(1),
            }],
            Mapping::Qam16 => SDC16_RATES
                .iter()
                .enumerate()
                .map(|(i, &r)| LevelParams {
                    bits_a: 0,
                    bits_b: floor_bits(r, coded),
                    rate_a: 0,
                    rate_b: r,
                    interleaver: Some(i),
                })
                .collect(),
            other => panic!("SDC cannot use {other:?}"),
        };
        let bits_lpp = levels.iter().map(|l| l.bits_b).sum();
        Self {
            mapping,
            cells: n_sdc,
            n1: 0,
            n2: n_sdc,
            levels,
            bits_hpp: 0,
            bits_lpp,
            bits_vspp: 0,
            tail_rule: TailRule::Standard,
            is_fac: false,
        }
    }

    /// MSC over `n_mux` cells. `part_a_bytes` is the total length of the higher
    /// protected parts of all streams (bytes per multiplex frame).
    pub fn msc(mapping: Mapping, n_mux: usize, prot: MscProtection, part_a_bytes: usize) -> Self {
        let x = 8.0 * part_a_bytes as f32;
        // N₁ = ⌈8X / (k·RYlcm·ΣR_p)⌉ · RYlcm, with k = 2 (1 for HMmix).
        let n1_for = |rates: &[usize], rylcm: usize, k: f32| -> usize {
            let sum: f32 = rates.iter().map(|&r| rate_of(r)).sum();
            let n1 = (x / (k * rylcm as f32 * sum)).ceil() as usize * rylcm;
            if n1 > n_mux { 0 } else { n1 }
        };
        let il = |j: usize| -> Option<usize> {
            match mapping {
                Mapping::Qam16 => Some(j),
                Mapping::Qam64Sm | Mapping::Qam64HmSym => [None, Some(0), Some(1)][j],
                Mapping::Qam64HmMix => [None, None, Some(0), Some(0), Some(1), Some(1)][j],
                Mapping::Qam4 => Some(1),
            }
        };

        let (n1, levels, tail_rule, vspp) = match mapping {
            Mapping::Qam16 | Mapping::Qam64Sm => {
                let (ra, rb, rylcm): (Vec<usize>, Vec<usize>, usize) = if mapping == Mapping::Qam16
                {
                    let a = MSC16_SM[prot.part_a.min(1)];
                    let b = MSC16_SM[prot.part_b.min(1)];
                    (a.0.to_vec(), b.0.to_vec(), a.1)
                } else {
                    let a = MSC64_SM[prot.part_a.min(3)];
                    let b = MSC64_SM[prot.part_b.min(3)];
                    (a.0.to_vec(), b.0.to_vec(), a.1)
                };
                let n1 = n1_for(&ra, rylcm, 2.0);
                let n2 = n_mux - n1;
                let levels = (0..ra.len())
                    .map(|j| LevelParams {
                        bits_a: (2.0 * n1 as f32 * rate_of(ra[j])) as usize,
                        bits_b: floor_bits(rb[j], 2 * n2 as i64 - 12),
                        rate_a: ra[j],
                        rate_b: rb[j],
                        interleaver: il(j),
                    })
                    .collect();
                (n1, levels, TailRule::Standard, 0)
            }
            Mapping::Qam64HmSym => {
                let a = MSC64_HMSYM[prot.part_a.min(3)];
                let b = MSC64_HMSYM[prot.part_b.min(3)];
                let h = MSC64_HMSYM[prot.hierarchical.min(3)].0[0];
                let n1 = n1_for(&a.0[1..], a.1, 2.0);
                let n2 = n_mux - n1;
                let mut levels = vec![LevelParams {
                    bits_a: 0,
                    bits_b: floor_bits(h, 2 * (n1 + n2) as i64 - 12),
                    rate_a: 0,
                    rate_b: h,
                    interleaver: il(0),
                }];
                for j in 1..3 {
                    levels.push(LevelParams {
                        bits_a: (2.0 * n1 as f32 * rate_of(a.0[j])) as usize,
                        bits_b: floor_bits(b.0[j], 2 * n2 as i64 - 12),
                        rate_a: a.0[j],
                        rate_b: b.0[j],
                        interleaver: il(j),
                    });
                }
                let vspp = levels[0].bits_b;
                (n1, levels, TailRule::HmSym, vspp)
            }
            Mapping::Qam64HmMix => {
                let a = MSC64_HMMIX[prot.part_a.min(3)];
                let b = MSC64_HMMIX[prot.part_b.min(3)];
                let h = MSC64_HMMIX[prot.hierarchical.min(3)].0[0];
                let n1 = n1_for(&a.0[1..], a.1, 1.0);
                let n2 = n_mux - n1;
                let mut levels = vec![LevelParams {
                    bits_a: 0,
                    bits_b: floor_bits(h, (n1 + n2) as i64 - 12),
                    rate_a: 0,
                    rate_b: h,
                    interleaver: il(0),
                }];
                for j in 1..6 {
                    levels.push(LevelParams {
                        bits_a: (n1 as f32 * rate_of(a.0[j])) as usize,
                        bits_b: floor_bits(b.0[j], n2 as i64 - 12),
                        rate_a: a.0[j],
                        rate_b: b.0[j],
                        interleaver: il(j),
                    });
                }
                let vspp = levels[0].bits_b;
                (n1, levels, TailRule::HmMix, vspp)
            }
            Mapping::Qam4 => panic!("DRM30 MSC does not use 4-QAM"),
        };

        let first = if vspp > 0 { 1 } else { 0 };
        let bits_hpp = levels[first..].iter().map(|l| l.bits_a).sum();
        let bits_lpp = levels[first..].iter().map(|l| l.bits_b).sum();
        Self {
            mapping,
            cells: n_mux,
            n1,
            n2: n_mux - n1,
            levels,
            bits_hpp,
            bits_lpp,
            bits_vspp: vspp,
            tail_rule,
            is_fac: false,
        }
    }

    /// Total information bits per block.
    pub fn total_bits(&self) -> usize {
        self.bits_hpp + self.bits_lpp + self.bits_vspp
    }

    fn masks(&self) -> Vec<Vec<PunctureMask>> {
        self.levels
            .iter()
            .enumerate()
            .map(|(j, l)| {
                mask_table(&PunctureSpec {
                    n1: self.n1,
                    n2: self.n2,
                    bits_a: l.bits_a,
                    bits_b: l.bits_b,
                    rate_a: l.rate_a,
                    rate_b: l.rate_b,
                    level: j,
                    tail_rule: self.tail_rule,
                    is_fac: self.is_fac,
                })
            })
            .collect()
    }

    fn interleavers(&self) -> [BitInterleaver; 2] {
        let (a, b) = match self.mapping {
            Mapping::Qam64HmMix => (self.n1, self.n2),
            _ => (2 * self.n1, 2 * self.n2),
        };
        [
            BitInterleaver::new(a, b, BIT_INTERLEAVER_T0[0]),
            BitInterleaver::new(a, b, BIT_INTERLEAVER_T0[1]),
        ]
    }

    /// Split the (descrambled) block bit stream into per-level information bits.
    fn partition(&self, bits: &[u8]) -> Vec<Vec<u8>> {
        let mut out: Vec<Vec<u8>> = self
            .levels
            .iter()
            .map(|l| Vec::with_capacity(l.bits_a + l.bits_b))
            .collect();
        let mut pos = 0;
        let mut take = |n: usize, dst: &mut Vec<u8>| {
            dst.extend_from_slice(&bits[pos..pos + n]);
            pos += n;
        };
        let first = if self.bits_vspp > 0 {
            take(self.levels[0].bits_b, &mut out[0]);
            1
        } else {
            0
        };
        for j in first..self.levels.len() {
            let n = self.levels[j].bits_a;
            take(n, &mut out[j]);
        }
        for j in first..self.levels.len() {
            let n = self.levels[j].bits_b;
            take(n, &mut out[j]);
        }
        out
    }

    /// Inverse of [`Self::partition`].
    fn departition(&self, levels: &[Vec<u8>], out: &mut Vec<u8>) {
        out.clear();
        out.reserve_exact(self.bits_vspp + self.bits_hpp + self.bits_lpp);
        let first = if self.bits_vspp > 0 {
            out.extend_from_slice(&levels[0][..self.levels[0].bits_b]);
            1
        } else {
            0
        };
        for j in first..self.levels.len() {
            out.extend_from_slice(&levels[j][..self.levels[j].bits_a]);
        }
        for j in first..self.levels.len() {
            let a = self.levels[j].bits_a;
            out.extend_from_slice(&levels[j][a..a + self.levels[j].bits_b]);
        }
    }
}

/// Multilevel encoder (transmitter side).
#[derive(Debug, Clone)]
pub struct MlcEncoder {
    params: MlcParams,
    masks: Vec<Vec<PunctureMask>>,
    interleavers: [BitInterleaver; 2],
}

impl MlcEncoder {
    pub fn new(params: MlcParams) -> Self {
        let masks = params.masks();
        let interleavers = params.interleavers();
        Self {
            params,
            masks,
            interleavers,
        }
    }

    pub fn params(&self) -> &MlcParams {
        &self.params
    }

    /// Encode one block of `params.total_bits()` information bits into
    /// `params.cells` QAM cells.
    pub fn encode(&self, bits: &[u8], out: &mut Vec<Cplx>) {
        let p = &self.params;
        assert_eq!(bits.len(), p.total_bits(), "MLC block size mismatch");
        let mut scrambled = bits.to_vec();
        dispersal::apply(&mut scrambled, p.bits_vspp);
        let info = p.partition(&scrambled);
        let per_level = p.mapping.coded_bits_per_level(p.cells);
        let mut coded = Vec::with_capacity(p.levels.len());
        for (j, lvl) in p.levels.iter().enumerate() {
            let mut c = Vec::new();
            conv::encode(&info[j], &self.masks[j], &mut c);
            debug_assert_eq!(c.len(), per_level, "level {j} coded length");
            c.resize(per_level, 0);
            if let Some(t) = lvl.interleaver {
                self.interleavers[t].interleave(&mut c);
            }
            coded.push(c);
        }
        out.clear();
        out.resize(p.cells, Cplx::new(0.0, 0.0));
        p.mapping.map(&coded, out);
    }
}

/// Result details of one MLC decode.
#[derive(Debug, Clone, Default)]
pub struct MlcDecodeInfo {
    /// Normalised final Viterbi path metric of each level (last pass).
    pub path_metrics: Vec<f32>,
}

pub const MODE_E_MSC_CELLS: usize = 7_460;

/// Layout of a completed six-frame Mode E cell bank.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ModeEBankLayout { Logical, ByDelay }

impl ModeEBankLayout {
    pub const DEPTH: usize = 6;

    // Consecutive cells for each interleaver delay occupy one PSRAM burst.
    #[inline(always)]
    pub fn delay_slot(index: usize) -> usize {
        let delay = index % Self::DEPTH;
        delay * (MODE_E_MSC_CELLS / Self::DEPTH)
            + delay.min(MODE_E_MSC_CELLS % Self::DEPTH) + index / Self::DEPTH
    }

    pub fn logical_indices() -> impl Iterator<Item = usize> {
        super::interleaver::Permutation::new(MODE_E_MSC_CELLS, crate::interleave::CELL_INTERLEAVER_T0)
    }
}

/// Mode E bit permutations reserved in the active decoder workspace.
#[repr(C)]
pub struct ModeEOrders {
    key: u32,
    soft_frames: [u8; 2],
    positions: [[u16; 2 * MODE_E_MSC_CELLS]; 2],
    first_level: [u8; (2 * MODE_E_MSC_CELLS).div_ceil(8)],
}

impl ModeEOrders {
    fn prepare(&mut self, key: u32, layouts: &[BitInterleaver; 2], bank: ModeEBankLayout, scratch: &mut [i16]) {
        let key = (key << 1) | u32::from(bank == ModeEBankLayout::ByDelay);
        if self.key == key {
            return;
        }
        if bank == ModeEBankLayout::ByDelay {
            for (arrival, logical) in ModeEBankLayout::logical_indices().enumerate() {
                scratch[logical] = ModeEBankLayout::delay_slot(arrival) as i16;
            }
        }
        for (slots, layout) in self.positions.iter_mut().zip(layouts) {
            for (bit, position) in layout.positions().enumerate() {
                let index = match bank {
                    ModeEBankLayout::Logical => bit,
                    ModeEBankLayout::ByDelay => 2 * scratch[bit / 2] as usize + bit % 2,
                };
                slots[index] = position as u16;
            }
        }
        self.key = key;
    }
}

/// Iterative multistage decoder (receiver side).
#[derive(Debug)]
pub struct MlcDecoder {
    params: MlcParams,
    masks: Vec<Vec<PunctureMask>>,
    interleavers: [BitInterleaver; 2],
    viterbi: ViterbiDecoder,
    /// Number of additional decoding passes (0 = plain multistage decoding).
    pub iterations: usize,
    pub metric: MetricKind,
    decided: Vec<Vec<u8>>,
    metrics: Vec<BitMetric>,
    info: Vec<Vec<u8>>,
    hard_symbols: Vec<u8>,
    hard_bits: Vec<u8>,
    quantized: bool,
    weights: Vec<i16>,
}

impl MlcDecoder {
    pub fn new(params: MlcParams, iterations: usize) -> Self {
        let masks = params.masks();
        let interleavers = params.interleavers();
        let n = params.levels.len();
        let iterations = if params.mapping == Mapping::Qam4 {
            0
        } else {
            iterations
        };
        Self {
            params,
            masks,
            interleavers,
            viterbi: ViterbiDecoder::new(),
            iterations,
            metric: MetricKind::default(),
            decided: vec![Vec::new(); n],
            metrics: Vec::new(),
            info: vec![Vec::new(); n],
            hard_symbols: Vec::new(),
            hard_bits: Vec::new(),
            quantized: false,
            weights: Vec::new(),
        }
    }

    pub fn params(&self) -> &MlcParams {
        &self.params
    }

    pub(crate) fn set_iterations(&mut self, iterations: usize) {
        self.iterations = if self.params.mapping == Mapping::Qam4 { 0 } else { iterations };
    }

    pub(crate) fn with_quantized_trellis(mut self, enabled: bool) -> Self {
        self.quantized = enabled;
        self
    }

    /// Decode `params.cells` equalised cells into `params.total_bits()` bits
    /// (energy dispersal removed).
    pub fn decode(&mut self, cells: &[EqCell], out: &mut Vec<u8>) -> MlcDecodeInfo {
        if let Some(info) = self.try_exact_constellation(cells, out) {
            return info;
        }
        let mut metrics = core::mem::take(&mut self.metrics);
        metrics.resize(self.params.mapping.coded_bits_per_level(cells.len()), BitMetric::ERASURE);
        let info = self.decode_soft(cells, out, &mut metrics);
        self.metrics = metrics;
        info
    }

    /// Decode using an exclusive, reusable soft metric buffer supplied by
    /// the caller. Its length is the mapping's coded bit count per level.
    pub fn decode_with_metrics(
        &mut self,
        cells: &[EqCell],
        out: &mut Vec<u8>,
        metrics: &mut [BitMetric],
    ) -> MlcDecodeInfo {
        self.try_exact_constellation(cells, out)
            .unwrap_or_else(|| self.decode_soft(cells, out, metrics))
    }

    /// Mode E 4/16-QAM, one multilevel pass. Metric differences retain the
    /// per-bit likelihood since the bias is common to every candidate path.
    pub fn decode_mode_e_compact(
        &mut self, cells: &[super::qam::PackedEqCell], out: &mut Vec<u8>, metrics: &mut [i16],
        orders: &mut ModeEOrders,
    ) -> bool {
        let peak = cells.iter().fold(0.0f32, |max, cell| max.max(cell.gain()));
        self.decode_mode_e_compact_with_peak(cells, peak, out, metrics, orders)
    }

    /// Use the peak recorded while filling this bank to skip a pass over it.
    pub fn decode_mode_e_compact_with_peak(
        &mut self, cells: &[super::qam::PackedEqCell], peak: f32, out: &mut Vec<u8>,
        metrics: &mut [i16], orders: &mut ModeEOrders,
    ) -> bool {
        self.decode_mode_e_bank(cells, peak, out, metrics, orders, ModeEBankLayout::Logical)
    }

    pub fn decode_mode_e_bank(
        &mut self, cells: &[super::qam::PackedEqCell], peak: f32, out: &mut Vec<u8>,
        metrics: &mut [i16], orders: &mut ModeEOrders, bank: ModeEBankLayout,
    ) -> bool {
        let p = &self.params;
        if !matches!(p.mapping, Mapping::Qam4 | Mapping::Qam16)
            || self.metric != MetricKind::DreamLinear
            || metrics.len() != orders.positions[0].len()
            || metrics.len() != cells.len() * 2 || cells.len() != p.cells
        {
            return false;
        }
        if !peak.is_finite() || peak <= 0.0 {
            return false;
        }
        let scale = 127.5 / peak;
        if !scale.is_finite() {
            return false;
        }
        // With a fixed Mode E frame length, the part-A length determines
        // both permutations. The addition reserves zero for an empty cache.
        orders.prepare(p.n1 as u32 + 1, &self.interleavers, bank, metrics);
        for (level, params) in p.levels.iter().enumerate() {
            let Some(permutation) = params.interleaver else {
                return false;
            };
            let order = &orders.positions[permutation];
            let signs = (level != 0).then_some((&orders.first_level[..], &orders.positions[0][..]));
            // On a clean signal only the signs of the distances are needed.
            // A failed codeword check always takes the full soft-decision path.
            let try_signs = orders.soft_frames[level] == 0;
            if try_signs {
                compact_mode_e_metrics::<true>(cells, p.mapping, order, signs, scale, metrics);
            }
            let mut exact = try_signs &&
                ViterbiDecoder::verify_packed(metrics, &self.masks[level], &mut self.info[level]);
            if !exact {
                compact_mode_e_metrics::<false>(cells, p.mapping, order, signs, scale, metrics);
                if try_signs {
                    orders.soft_frames[level] = 15;
                } else {
                    orders.soft_frames[level] -= 1;
                    exact = ViterbiDecoder::verify_packed(metrics, &self.masks[level], &mut self.info[level]);
                    if exact { orders.soft_frames[level] = 0; }
                }
            }
            if !exact && self.viterbi.decode_packed_costs(
                metrics, &self.masks[level], &mut self.info[level],
            ).is_none() {
                return false;
            }
            if level + 1 < p.levels.len() {
                store_mode_e_signs(exact, metrics, &self.info[level], &self.masks[level],
                    &mut orders.first_level);
            }
        }
        p.departition(&self.info, out);
        dispersal::apply(out, p.bits_vspp);
        true
    }

    /// If every sliced level forms a codeword, it simultaneously minimises
    /// every per-bit metric. Soft metrics and re-encoding cannot improve it.
    fn try_exact_constellation(&mut self, cells: &[EqCell], out: &mut Vec<u8>) -> Option<MlcDecodeInfo> {
        let p = &self.params;
        let mapping = p.mapping;
        if cells.is_empty() || cells.len() != p.cells
            || !matches!(mapping, Mapping::Qam4 | Mapping::Qam16 | Mapping::Qam64Sm)
            || !matches!(self.metric, MetricKind::DreamLinear | MetricKind::Euclidean)
        {
            return None;
        }
        self.hard_symbols.clear();
        for cell in cells {
            if !(cell.chan.is_finite() && cell.chan > 0.0
                && cell.sig.re.is_finite() && cell.sig.im.is_finite())
            {
                return None;
            }
            self.hard_symbols.push(mapping.standard_hard_index(cell.sig.re) as u8);
            self.hard_symbols.push(mapping.standard_hard_index(cell.sig.im) as u8);
        }
        let count = self.hard_symbols.len();
        self.hard_bits.resize(count, 0);
        for (level, params) in p.levels.iter().enumerate() {
            let shift = p.levels.len() - 1 - level;
            if let Some(order) = params.interleaver.map(|i| &self.interleavers[i]) {
                for (i, &symbol) in order.positions().zip(&self.hard_symbols) {
                    self.hard_bits[i] = (symbol >> shift) & 1;
                }
            } else {
                for (bit, &symbol) in self.hard_bits.iter_mut().zip(&self.hard_symbols) {
                    *bit = (symbol >> shift) & 1;
                }
            }
            if !ViterbiDecoder::verify_hard(&self.hard_bits, &self.masks[level], &mut self.info[level]) {
                return None;
            }
        }

        let error = cells.iter().zip(self.hard_symbols.chunks_exact(2)).map(|(cell, pair)| {
            let i = (cell.sig.re - mapping.standard_pam(usize::from(pair[0]))).abs();
            let q = (cell.sig.im - mapping.standard_pam(usize::from(pair[1]))).abs();
            if self.metric == MetricKind::Euclidean {
                (i * i + q * q) * cell.chan
            } else {
                (i + q) * crate::dsp::sqrt(cell.chan)
            }
        }).sum::<f32>() / count as f32;
        p.departition(&self.info, out);
        dispersal::apply(out, p.bits_vspp);
        Some(MlcDecodeInfo { path_metrics: vec![error; p.levels.len()] })
    }

    fn decode_soft(
        &mut self,
        cells: &[EqCell],
        out: &mut Vec<u8>,
        metrics: &mut [BitMetric],
    ) -> MlcDecodeInfo {
        let p = &self.params;
        assert_eq!(cells.len(), p.cells, "MLC cell count mismatch");
        let nl = p.levels.len();
        let last_branch = if p.mapping == Mapping::Qam64HmMix {
            nl - 2
        } else {
            nl - 1
        };
        let mut info = MlcDecodeInfo {
            path_metrics: vec![0.0; nl],
        };
        for d in &mut self.decided {
            d.clear();
        }

        // The exact-constellation scratch is idle during soft decoding. Borrow its
        // allocation for the final level's feedback instead of growing a frame buffer.
        let reuse_symbols = self.iterations > 0 && self.quantized
            && matches!(p.mapping, Mapping::Qam16 | Mapping::Qam64Sm)
            && self.hard_symbols.capacity() >= metrics.len();
        if reuse_symbols {
            core::mem::swap(&mut self.hard_symbols, &mut self.decided[nl - 1]);
            self.decided[nl - 1].clear();
        }
        for pass in 0..=self.iterations {
            // Even without a hard-slicer allocation the preceding pass
            // populated the final feedback stream in its own vector.
            let mut unchanged = pass > 0 && self.quantized
                && matches!(p.mapping, Mapping::Qam16 | Mapping::Qam64Sm);
            let mut all_exact = pass == 0;
            for j in 0..nl {
                // The last level already saw all earlier decisions on the previous
                // pass. Identical decisions produce identical metrics and output.
                if unchanged {
                    if j == nl - 1 { break; }
                    self.hard_bits.clear();
                    self.hard_bits.extend_from_slice(&self.info[j]);
                }
                let il = p.levels[j].interleaver.map(|i| &self.interleavers[i]);
                p.mapping.write_metrics_into(
                    cells,
                    j,
                    &self.decided,
                    pass > 0,
                    self.metric,
                    il,
                    metrics,
                );
                // A later pass can resolve an ambiguity at this level after
                // the other levels have supplied their re-encoded bits.
                let exact = ViterbiDecoder::exact(metrics, &self.masks[j], &mut self.info[j]);
                all_exact &= exact.is_some();
                let compact = if self.quantized && exact.is_none() {
                    self.viterbi.decode_quantized(metrics, &self.masks[j], &mut self.weights, &mut self.info[j])
                } else {
                    None
                };
                info.path_metrics[j] = exact.or(compact).unwrap_or_else(|| {
                    self.viterbi
                        .decode(metrics, &self.masks[j], &mut self.info[j])
                });

                if unchanged {
                    unchanged = self.hard_bits == self.info[j];
                }
                let extra_pass_needed = pass < self.iterations && !(all_exact && j + 1 == nl);
                if extra_pass_needed || j < last_branch {
                    let mut c = core::mem::take(&mut self.decided[j]);
                    conv::encode(&self.info[j], &self.masks[j], &mut c);
                    if let Some(order) = il {
                        order.interleave(&mut c);
                    }
                    self.decided[j] = c;
                }
            }
            if all_exact || unchanged {
                break;
            }
        }

        if reuse_symbols {
            core::mem::swap(&mut self.hard_symbols, &mut self.decided[nl - 1]);
        }
        p.departition(&self.info, out);
        dispersal::apply(out, p.bits_vspp);
        info
    }
}

// Keep the first level in punctured encoder order. The second-level demapper
// uses the existing permutation to read it without materializing a second copy.
#[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_signs"))]
fn store_mode_e_signs(
    exact: bool, metrics: &[i16], info: &[u8], masks: &[PunctureMask], output: &mut [u8],
) {
    if exact {
        for (target, group) in output.iter_mut().zip(metrics.chunks_exact(8)) {
            *target = group.iter().enumerate().fold(0, |byte, (bit, &weight)| {
                byte | (u8::from(weight < 0) << bit)
            });
        }
    } else {
        conv::encode_bytes(info, masks, output);
    }
}

// Packed I and Q each have 256 possible values. Tabulate the exact
// floating-point distances used by the Dream linear metric for that alphabet.
static MODE_E_DISTANCE: [[f32; 256]; 4] = {
    use crate::tables::{QAM4, QAM16};
    let inner = QAM16[2];
    let mut table = [[0.0; 256]; 4];
    let mut n = 0;
    while n < 256 {
        let v = n as i8 as f32 * (1.0 / 128.0);
        table[0][n] = 2.0 * v.clamp(-QAM4[0], QAM4[0]);
        let cost = 2.0 * ((v.abs().min(QAM16[0]) - inner).abs() - inner);
        table[1][n] = if v < 0.0 { -cost } else { cost };
        table[2][n] = 2.0 * (v - inner).clamp(-2.0 * inner, 2.0 * inner);
        table[3][n] = 2.0 * (v + inner).clamp(-2.0 * inner, 2.0 * inner);
        n += 1;
    }
    table
};

#[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_compact"))]
fn compact_mode_e_metrics<const SIGNS_ONLY: bool>(
    cells: &[super::qam::PackedEqCell], mapping: Mapping, order: &[u16], signs: Option<(&[u8], &[u16])>,
    scale: f32, metrics: &mut [i16],
) {
    let quantize = |weight: f32| {
        if SIGNS_ONLY { return if weight < 0.0 { -1 } else { 1 }; }
        let magnitude = (weight.abs() + 0.5).clamp(1.0, 255.0);
        if weight > 0.0 { magnitude as i16 } else if weight < 0.0 { -(magnitude as i16) } else { 0 }
    };
    let mut write = |cell: &super::qam::PackedEqCell, target: &[u16], i: f32, q: f32| {
        let gain = cell.gain();
        let reliability = if gain.is_finite() && gain > 0.0 { gain * scale } else { 0.0 };
        metrics[usize::from(target[0])] = quantize(reliability * i);
        metrics[usize::from(target[1])] = quantize(reliability * q);
    };
    if let Some((signs, first_order)) = signs {
        let distances = |position: u16| {
            let bit = usize::from(position);
            &MODE_E_DISTANCE[2 + usize::from((signs[bit / 8] >> (bit % 8)) & 1)]
        };
        for ((cell, target), first) in cells.iter().zip(order.chunks_exact(2)).zip(first_order.chunks_exact(2)) {
            let (i, q) = cell.component_codes();
            write(cell, target, distances(first[0])[i], distances(first[1])[q]);
        }
    } else {
        let distances = &MODE_E_DISTANCE[usize::from(mapping != Mapping::Qam4)];
        for (cell, target) in cells.iter().zip(order.chunks_exact(2)) {
            let (i, q) = cell.component_codes();
            write(cell, target, distances[i], distances[q]);
        }
    }
}

/// Sanity helper: the coded length of every level must exactly fill the cells.
pub fn check_params(params: &MlcParams) -> Result<(), String> {
    let want = params.mapping.coded_bits_per_level(params.cells);
    for (j, m) in params.masks().iter().enumerate() {
        let got = coded_len(m);
        if got != want {
            return Err(format!("level {j}: {got} coded bits, expected {want}"));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cellmap::CellMap;
    use crate::params::{RobustnessMode, SpectrumOccupancy};

    fn bits(n: usize, seed: u32) -> Vec<u8> {
        let mut x = seed.wrapping_mul(2654435761).wrapping_add(12345);
        (0..n)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                (x & 1) as u8
            })
            .collect()
    }

    fn roundtrip(params: MlcParams, iterations: usize) {
        check_params(&params).unwrap();
        let data = bits(params.total_bits(), params.cells as u32);
        let enc = MlcEncoder::new(params.clone());
        let mut cells = Vec::new();
        enc.encode(&data, &mut cells);
        let eq: Vec<EqCell> = cells
            .iter()
            .map(|&s| EqCell { sig: s, chan: 1.0 })
            .collect();
        let mut dec = MlcDecoder::new(params, iterations);
        let mut out = Vec::new();
        dec.decode(&eq, &mut out);
        assert_eq!(out, data);
    }

    #[test]
    fn fac_roundtrip() {
        roundtrip(MlcParams::fac(), 0);
    }

    #[test]
    fn sdc_roundtrip_all_layouts() {
        for m in RobustnessMode::ALL {
            for so in SpectrumOccupancy::ALL {
                let Some(map) = CellMap::new(m, so) else {
                    continue;
                };
                for mapping in [Mapping::Qam4, Mapping::Qam16] {
                    roundtrip(MlcParams::sdc(mapping, map.sdc_cells_per_superframe), 1);
                }
            }
        }
    }

    #[test]
    fn reusing_hard_decision_scratch_preserves_refined_bits() {
        let map = CellMap::new(RobustnessMode::B, SpectrumOccupancy::SO_3).unwrap();
        for mapping in [Mapping::Qam16, Mapping::Qam64Sm] {
            let protection = MscProtection { part_a: 0, part_b: 1, hierarchical: 0 };
            let params = MlcParams::msc(mapping, map.msc_cells_per_frame, protection, 60);
            let mut symbols = Vec::new();
            MlcEncoder::new(params.clone()).encode(&bits(params.total_bits(), 7), &mut symbols);
            let cells: Vec<_> = symbols.into_iter().enumerate().map(|(i, mut sig)| {
                if i % 13 == 0 { sig.re += 0.9; }
                EqCell { sig, chan: 1.0 }
            }).collect();
            let count = mapping.coded_bits_per_level(cells.len());
            let mut metrics = vec![BitMetric::ERASURE; count];
            let mut reference = MlcDecoder::new(params.clone(), 0).with_quantized_trellis(true);
            let mut reused = MlcDecoder::new(params, 0).with_quantized_trellis(true);
            reused.hard_symbols.reserve_exact(count);
            for passes in [1, 0, 2, 1] {
                let mut expected = Vec::new();
                let mut actual = Vec::new();
                reference.set_iterations(passes);
                reused.set_iterations(passes);
                reference.decode_soft(&cells, &mut expected, &mut metrics);
                reused.decode_soft(&cells, &mut actual, &mut metrics);
                assert_eq!(actual, expected);
                assert!(reused.hard_symbols.capacity() >= count);
            }
        }
    }

    #[test]
    fn msc_roundtrip_all_mappings_and_protections() {
        let map = CellMap::new(RobustnessMode::B, SpectrumOccupancy::SO_3).unwrap();
        let n = map.msc_cells_per_frame;
        for mapping in [
            Mapping::Qam16,
            Mapping::Qam64Sm,
            Mapping::Qam64HmSym,
            Mapping::Qam64HmMix,
        ] {
            let max_level = if mapping == Mapping::Qam16 { 2 } else { 4 };
            for pa in 0..max_level {
                for pb in 0..max_level {
                    for part_a in [0usize, 60, 200] {
                        let prot = MscProtection {
                            part_a: pa,
                            part_b: pb,
                            hierarchical: (pa + pb) % 4,
                        };
                        roundtrip(MlcParams::msc(mapping, n, prot, part_a), 1);
                    }
                }
            }
        }
    }
}
