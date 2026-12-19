#![allow(unused_imports)]
//! QAM mapping (ES 201 980 §7.4) and the per-level soft metrics used by the
//! multilevel decoder (port of Dream's `CQAMMapping` and `CMLCMetric`).
//!
//! DRM maps the coded bits of each MLC level onto one bit of the per-axis PAM index:
//! for SM/HMsym level 0 is the most significant bit on both axes (two coded bits per
//! cell per level: in-phase then quadrature). HMmix treats the in-phase and
//! quadrature bits as six separate levels (0Re, 0Im, 1Re, 1Im, 2Re, 2Im), one coded
//! bit per cell each.

use super::{BitMetric, interleaver::BitInterleaver};
use crate::Cplx;
use crate::dsp::sqrt;
use crate::tables;
use alloc::{
    borrow::ToOwned,
    boxed::Box,
    format,
    string::{String, ToString},
    vec,
    vec::Vec,
};
use num_traits::Float;

/// Constellation / mapping scheme.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Mapping {
    /// 4-QAM (FAC, SDC).
    Qam4,
    /// 16-QAM standard mapping (SDC, MSC).
    Qam16,
    /// 64-QAM standard mapping.
    Qam64Sm,
    /// 64-QAM symmetrical hierarchical mapping.
    Qam64HmSym,
    /// 64-QAM mixed hierarchical mapping.
    Qam64HmMix,
}

/// An equalised cell with its channel state information (Dream's `CEquSig`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct EqCell {
    /// Received cell divided by the channel estimate.
    pub sig: Cplx,
    /// Channel power |H|² at this cell (the reliability weight).
    pub chan: f32,
}
/// A Mode E cell in the six-frame deinterleaver. Q4/Q16 linear bit costs
/// saturate at the outer constellation point (at most 0.949 per dimension).
/// Store each signed component at 1/128 spacing together with a bfloat16 gain.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Default)]
pub struct PackedEqCell(u32);

impl PackedEqCell {
    #[inline(always)]
    pub fn pack(input: EqCell) -> Self {
        let component = |value: f32| ((value * 128.0).clamp(-128.0, 127.0) as i8) as u8;
        let gain = crate::dsp::sqrt(input.chan).to_bits();
        let rounded = gain.wrapping_add(0x7fff + ((gain >> 16) & 1));
        Self((rounded & 0xffff_0000) | u32::from(component(input.sig.re))
             | (u32::from(component(input.sig.im)) << 8))
    }

    #[inline(always)]
    pub(super) fn component_codes(self) -> (usize, usize) {
        (usize::from(self.0 as u8), usize::from((self.0 >> 8) as u8))
    }

    #[inline(always)]
    pub fn gain(self) -> f32 {
        f32::from_bits(self.0 & 0xffff_0000)
    }

    #[inline(always)]
    pub fn unpack(self) -> EqCell {
        let gain = self.gain();
        EqCell {
            sig: crate::Cplx::new(f32::from(self.0 as i8) * (1.0 / 128.0),
                f32::from((self.0 >> 8) as i8) * (1.0 / 128.0)),
            chan: gain * gain,
        }
    }
}

/// How branch metrics are computed from the distance to a constellation point.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum MetricKind {
    /// Dream's default: |r/h − s| · |h|.
    #[default]
    DreamLinear,
    /// Squared Euclidean distance |r/h − s|² · |h|² (the Gaussian log-likelihood).
    Euclidean,
    /// Huber: the squared Euclidean distance up to a threshold δ, growing linearly
    /// beyond it (with a continuous slope), weighted with |h|²:
    /// `d² · |h|²` for d ≤ δ, `(2δd − δ²) · |h|²` above. δ is the parameter times half
    /// the distance between the points of the level's two subsets (half-spacing of the
    /// PAM axis times 2^bit, where bit is the index bit the level decides), so it clips
    /// only distances that are abnormally large for that level — those a wrong decision
    /// of another level or a bad channel estimate produces. δ → ∞ gives `Euclidean`.
    Huber(f32),
    /// The same Huber shape weighted with the channel amplitude |h| instead of |h|²
    /// (Dream's channel-state weighting): `d² · |h|` up to δ, `(2δd − δ²) · |h|` above.
    HuberAmplitude(f32),
}

/// Half the smallest distance between two points of a PAM axis.
const fn half_spacing(table: &[f32]) -> f32 {
    let mut smallest = f32::INFINITY;
    let mut i = 0;
    while i < table.len() {
        let mut j = 0;
        while j < i {
            let gap = (table[i] - table[j]).abs();
            if gap > 1e-12 && gap < smallest { smallest = gap; }
            j += 1;
        }
        i += 1;
    }
    smallest * 0.5
}

impl Mapping {
    /// Number of MLC levels.
    pub const fn levels(self) -> usize {
        match self {
            Self::Qam4 => 1,
            Self::Qam16 => 2,
            Self::Qam64Sm | Self::Qam64HmSym => 3,
            Self::Qam64HmMix => 6,
        }
    }

    /// Bits of the PAM index per axis.
    pub const fn axis_bits(self) -> usize {
        match self {
            Self::Qam4 => 1,
            Self::Qam16 => 2,
            _ => 3,
        }
    }

    /// Number of coded bits a level carries in `cells` cells.
    pub const fn coded_bits_per_level(self, cells: usize) -> usize {
        match self {
            Self::Qam64HmMix => cells,
            _ => 2 * cells,
        }
    }

    fn pam(self, axis: usize) -> &'static [f32] {
        match self {
            Self::Qam4 => &tables::QAM4,
            Self::Qam16 => &tables::QAM16,
            Self::Qam64Sm => &tables::QAM64_SM,
            Self::Qam64HmSym => &tables::QAM64_HMSYM,
            Self::Qam64HmMix => {
                if axis == 0 {
                    &tables::QAM64_HMMIX_RE
                } else {
                    &tables::QAM64_HMMIX_IM
                }
            }
        }
    }

    fn pam_half_spacing(self, axis: usize) -> f32 {
        match self {
            Self::Qam4 => const { half_spacing(&tables::QAM4) },
            Self::Qam16 => const { half_spacing(&tables::QAM16) },
            Self::Qam64Sm => const { half_spacing(&tables::QAM64_SM) },
            Self::Qam64HmSym => const { half_spacing(&tables::QAM64_HMSYM) },
            Self::Qam64HmMix if axis == 0 => const { half_spacing(&tables::QAM64_HMMIX_RE) },
            Self::Qam64HmMix => const { half_spacing(&tables::QAM64_HMMIX_IM) },
        }
    }

    /// Nearest index for standard constellations, whose two axes share
    /// the same uniformly spaced PAM levels.
    pub(crate) fn standard_hard_index(self, value: f32) -> usize {
        let negative = usize::from(value < 0.0);
        let abs = value.abs();
        match self {
            Self::Qam4 => negative,
            Self::Qam16 => {
                let outer = usize::from(abs >= (tables::QAM16[0] + tables::QAM16[2]) * 0.5);
                [2, 0, 1, 3][negative * 2 + outer]
            }
            Self::Qam64Sm => {
                let step = 2.0 * tables::QAM64_SM[6];
                let region = if abs < 2.0 * step {
                    usize::from(abs >= step)
                } else {
                    2 + usize::from(abs >= 3.0 * step)
                };
                [6, 2, 4, 0][region] ^ (7 * negative)
            }
            _ => unreachable!("hierarchical mapping has no standard slicer"),
        }
    }

    pub(crate) fn standard_pam(self, index: usize) -> f32 {
        self.pam(0)[index]
    }

    /// For a level, which PAM index bit it controls (0 = LSB).
    fn level_bit(self, level: usize) -> usize {
        match self {
            Self::Qam64HmMix => 2 - level / 2,
            _ => self.axis_bits() - 1 - level,
        }
    }

    /// For HMmix, the axis a level lives on; `None` when a level spans both axes.
    fn level_axis(self, level: usize) -> Option<usize> {
        match self {
            Self::Qam64HmMix => Some(level % 2),
            _ => None,
        }
    }

    /// Points of the constellation.
    pub fn points(self) -> usize {
        self.pam(0).len() * self.pam(1).len()
    }

    /// The constellation point nearest to `z` (each axis decided on its own): its index
    /// (in-phase PAM index × points per axis + quadrature PAM index) and its value.
    pub fn nearest(self, z: Cplx) -> (usize, Cplx) {
        let pick = |a: f32, table: &[f32]| {
            let mut best = (0, table[0]);
            for (i, &v) in table.iter().enumerate() {
                if (a - v).abs() < (a - best.1).abs() {
                    best = (i, v);
                }
            }
            best
        };
        let (re, im) = (self.pam(0), self.pam(1));
        let (i, vi) = pick(z.re, re);
        let (q, vq) = pick(z.im, im);
        (i * im.len() + q, Cplx::new(vi, vq))
    }

    /// Map the coded bit streams of all levels onto cells. `levels[j]` must hold
    /// [`Self::coded_bits_per_level`] bits.
    pub fn map(self, levels: &[Vec<u8>], out: &mut [Cplx]) {
        let nl = self.levels();
        for (i, cell) in out.iter_mut().enumerate() {
            let mut idx = [0usize; 2];
            for (j, bits) in levels.iter().enumerate().take(nl) {
                let b = self.level_bit(j);
                match self.level_axis(j) {
                    Some(axis) => idx[axis] |= usize::from(bits[i] & 1) << b,
                    None => {
                        idx[0] |= usize::from(bits[2 * i] & 1) << b;
                        idx[1] |= usize::from(bits[2 * i + 1] & 1) << b;
                    }
                }
            }
            *cell = Cplx::new(self.pam(0)[idx[0]], self.pam(1)[idx[1]]);
        }
    }

    /// Soft metrics for level `level`.
    ///
    /// `decided[j]` holds the re-encoded (and re-interleaved) coded bits of level `j`
    /// from the current pass (for `j < level`) or, when `iteration` is true, from the
    /// previous pass (for `j > level`). Levels above `level` are left free (minimised
    /// over) on the first pass.
    pub fn metrics(
        self,
        cells: &[EqCell],
        level: usize,
        decided: &[Vec<u8>],
        iteration: bool,
        kind: MetricKind,
        out: &mut Vec<BitMetric>,
    ) {
        self.write_metrics(cells, level, decided, iteration, kind, None, out);
    }

    pub(crate) fn write_metrics(
        self,
        cells: &[EqCell],
        level: usize,
        decided: &[Vec<u8>],
        iteration: bool,
        kind: MetricKind,
        order: Option<&BitInterleaver>,
        out: &mut Vec<BitMetric>,
    ) {
        out.resize(self.coded_bits_per_level(cells.len()), BitMetric::ERASURE);
        self.write_metrics_into(cells, level, decided, iteration, kind, order, out);
    }

    #[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_metrics"))]
    pub(crate) fn write_metrics_into(
        self,
        cells: &[EqCell],
        level: usize,
        decided: &[Vec<u8>],
        iteration: bool,
        kind: MetricKind,
        order: Option<&BitInterleaver>,
        out: &mut [BitMetric],
    ) {
        let nl = self.levels();
        let axis = self.level_axis(level);
        let target_bit = self.level_bit(level);
        let count = self.coded_bits_per_level(cells.len());
        assert_eq!(out.len(), count);
        if let Some(order) = order {
            assert_eq!(order.len(), count);
        }

        let mut known_levels = [(0, &[][..]); 6];
        let mut known_count = 0;
        for j in 0..nl {
            if j == level || (j > level && !iteration) {
                continue;
            }
            // HMmix levels on the other axis don't constrain this axis.
            if axis.is_some() && axis != self.level_axis(j) {
                continue;
            }
            if let Some(bits) = decided.get(j).filter(|bits| !bits.is_empty()) {
                known_levels[known_count] = (1 << self.level_bit(j), bits.as_slice());
                known_count += 1;
            }
        }
        if let MetricKind::HuberAmplitude(factor) = kind
            && matches!(self, Self::Qam16 | Self::Qam64Sm)
            && factor > 0.0 && factor.is_finite()
            && known_levels[..known_count].iter().all(|(_, bits)| bits.len() >= count)
        {
            let target = 1 << target_bit;
            let delta = factor * crate::real(target as u32) * self.pam_half_spacing(0);
            write_huber_standard(self.pam(0), target, &known_levels[..known_count], delta, cells, order, out);
            return;
        }
        if self == Self::Qam16 && kind == MetricKind::Euclidean
            && write_euclidean_16(cells, order, out, 1 << target_bit, &known_levels[..known_count])
        {
            return;
        }
        if self == Self::Qam64Sm
            && kind == MetricKind::Euclidean
            && known_levels[..known_count].iter().all(|(_, bits)| bits.len() >= count)
            && cells.iter().all(|cell| cell.chan >= 0.0)
        {
            let target = 1 << target_bit;
            match &known_levels[..known_count] {
                [] => {
                    let points = qam64_subsets::<4>(target, 0, 0);
                    write_axes(cells, order, out, |power| power, |value, weight, _| {
                        euclidean_pair(value, weight, &points)
                    });
                }
                &[(bit, decisions)] => {
                    let points = [qam64_subsets::<2>(target, bit, 0), qam64_subsets::<2>(target, bit, bit)];
                    write_axes(cells, order, out, |power| power, |value, weight, index| {
                        euclidean_pair(value, weight, &points[usize::from(decisions[index] & 1)])
                    });
                }
                &[(one, first), (two, second)] => {
                    let points = [0, one, two, one | two].map(|known| {
                        qam64_subsets::<1>(target, one | two, known)
                    });
                    write_axes(cells, order, out, |power| power, |value, weight, index| {
                        let subset = usize::from(first[index] & 1) | usize::from(second[index] & 1) << 1;
                        euclidean_pair(value, weight, &points[subset])
                    });
                }
                _ => unreachable!("64-QAM may constrain at most two other levels"),
            }
            return;
        }
        if kind == MetricKind::DreamLinear {
            match (self, known_count) {
                (Self::Qam4, 0) => {
                    write_linear_axes(cells, order, out, |value, weight, _| {
                        point_pair(value, weight, tables::QAM4)
                    });
                    return;
                }
                (Self::Qam16, 0) => {
                    let target = 1 << target_bit;
                    let free = target ^ 3;
                    let [p00, p01, p10, p11] = [
                        tables::QAM16[0], tables::QAM16[free],
                        tables::QAM16[target], tables::QAM16[3],
                    ];
                    write_linear_axes(cells, order, out, |value, weight, _| BitMetric {
                        to0: linear_cost((value - p00).abs().min((value - p01).abs()), weight),
                        to1: linear_cost((value - p10).abs().min((value - p11).abs()), weight),
                    });
                    return;
                }
                (Self::Qam16, 1) if known_levels[0].1.len() >= count => {
                    let target = 1 << target_bit;
                    let (place, bits) = known_levels[0];
                    // Each preceding decision leaves exactly one PAM point
                    // for each value of this level's bit.
                    let points = [
                        [tables::QAM16[0], tables::QAM16[target]],
                        [tables::QAM16[place], tables::QAM16[3]],
                    ];
                    write_linear_axes(cells, order, out, |value, weight, index| {
                        point_pair(value, weight, points[usize::from(bits[index] & 1)])
                    });
                    return;
                }
                _ => {}
            }
        }
        // Per coded position, only the values within the selected levels vary.
        let known = |k: usize| -> (usize, usize) {
            let mut mask = 0usize;
            let mut val = 0usize;
            for &(place, bits) in &known_levels[..known_count] {
                if let Some(&bit) = bits.get(k) {
                    mask |= place;
                    val |= usize::from(bit & 1) * place;
                }
            }
            (mask, val)
        };

        // Huber threshold at this level's scale (see `MetricKind::Huber`).
        let huber_scale = crate::real(1u32 << target_bit);
        let threshold = |axis: usize| match kind {
            MetricKind::Huber(c) | MetricKind::HuberAmplitude(c) => {
                c * huber_scale * self.pam_half_spacing(axis)
            }
            _ => 0.0,
        };
        let weight = |power: f32| match kind {
            MetricKind::DreamLinear | MetricKind::HuberAmplitude(_) => sqrt(power),
            _ => power,
        };
        let mut positions = order.map(BitInterleaver::positions);
        let mut push = |a: f32, weight: f32, table: &[f32], delta: f32, k: usize| {
            let (mask, val) = known(k);
            let mut best = [f32::INFINITY; 2];
            for (idx, &s) in table.iter().enumerate() {
                if idx & mask != val {
                    continue;
                }
                let d = (a - s).abs();
                let cost = match kind {
                    MetricKind::DreamLinear => d,
                    MetricKind::Euclidean => d * d,
                    MetricKind::Huber(_) | MetricKind::HuberAmplitude(_) => {
                        if d <= delta { d * d } else { 2.0 * delta * d - delta * delta }
                    }
                };
                let m = cost * weight;
                let bit = (idx >> target_bit) & 1;
                if m < best[bit] {
                    best[bit] = m;
                }
            }
            let metric = BitMetric {
                to0: best[0],
                to1: best[1],
            };
            let position = positions.as_mut().and_then(Iterator::next).unwrap_or(k);
            out[position] = metric;
        };

        match axis {
            Some(axis) => {
                let table = self.pam(axis);
                let delta = threshold(axis);
                for (i, c) in cells.iter().enumerate() {
                    let a = if axis == 0 { c.sig.re } else { c.sig.im };
                    push(a, weight(c.chan), table, delta, i);
                }
            }
            None => {
                let (t_re, t_im) = (self.pam(0), self.pam(1));
                let (delta_re, delta_im) = (threshold(0), threshold(1));
                for (i, c) in cells.iter().enumerate() {
                    let w = weight(c.chan);
                    push(c.sig.re, w, t_re, delta_re, 2 * i);
                    push(c.sig.im, w, t_im, delta_im, 2 * i + 1);
                }
            }
        }
    }
}

#[inline]
fn linear_cost(distance: f32, weight: f32) -> f32 {
    // As in the generic minimum, ignore non-finite products such as 0 × ∞.
    (distance * weight).min(f32::INFINITY)
}

#[inline]
fn point_pair(value: f32, weight: f32, points: [f32; 2]) -> BitMetric {
    BitMetric {
        to0: linear_cost((value - points[0]).abs(), weight),
        to1: linear_cost((value - points[1]).abs(), weight),
    }
}

// Keep the Mode B specialization in flash. The shared Mode E demapper resides in SRAM.
#[inline(never)]
fn write_euclidean_16(
    cells: &[EqCell], order: Option<&BitInterleaver>, out: &mut [BitMetric],
    target: usize, known: &[(usize, &[u8])],
) -> bool {
    if !cells.iter().all(|cell| cell.chan >= 0.0) {
        return false;
    }
    let table = tables::QAM16;
    if let &[(bit, decisions)] = known {
        if decisions.len() < out.len() { return false; }
        let points = [0, bit].map(|i| [[table[i]], [table[i | target]]]);
        write_axes(cells, order, out, |power| power, |value, weight, index| {
            euclidean_pair(value, weight, &points[usize::from(decisions[index] & 1)])
        });
    } else {
        debug_assert!(known.is_empty());
        let points = [[table[0], table[target ^ 3]], [table[target], table[3]]];
        write_axes(cells, order, out, |power| power, |value, weight, _| {
            euclidean_pair(value, weight, &points)
        });
    }
    true
}

// Huber cost increases with distance. Select the nearest admissible point
// for each bit before applying its cost and channel weight.
#[inline(never)]
fn write_huber_standard(
    table: &[f32], target: usize, known: &[(usize, &[u8])], delta: f32,
    cells: &[EqCell], order: Option<&BitInterleaver>, out: &mut [BitMetric],
) {
    let cost = |distance: f32, weight: f32| {
        let loss = if distance <= delta { distance * distance } else { 2.0 * delta * distance - delta * delta };
        (loss * weight).min(f32::INFINITY)
    };
    let pair = |value: f32, weight: f32, points: &[[f32; 4]; 2], n: usize| {
        let one = |points: &[f32; 4]| {
            let mut distance = (value - points[0]).abs();
            if n >= 2 { distance = distance.min((value - points[1]).abs()); }
            if n == 4 { distance = distance.min((value - points[2]).abs()).min((value - points[3]).abs()); }
            cost(distance, weight)
        };
        BitMetric { to0: one(&points[0]), to1: one(&points[1]) }
    };
    let mut subsets = [[[0.0; 4]; 2]; 4];
    let mut counts = [[0; 2]; 4];
    for (label, &point) in table.iter().enumerate() {
        let mut subset = 0;
        for (i, &(place, _)) in known.iter().enumerate() {
            subset |= usize::from(label & place != 0) << i;
        }
        let bit = usize::from(label & target != 0);
        subsets[subset][bit][counts[subset][bit]] = point;
        counts[subset][bit] += 1;
    }
    let n = counts[0][0];
    match known {
        [] => write_axes(cells, order, out, sqrt, |value, weight, _| pair(value, weight, &subsets[0], n)),
        &[(_, bits)] if n == 1 => write_axes(cells, order, out, sqrt, |value, weight, index| {
            pair(value, weight, &subsets[usize::from(bits[index] & 1)], 1)
        }),
        &[(_, bits)] => write_axes(cells, order, out, sqrt, |value, weight, index| {
            pair(value, weight, &subsets[usize::from(bits[index] & 1)], n)
        }),
        &[(_, first), (_, second)] => write_axes(cells, order, out, sqrt, |value, weight, index| {
            let subset = usize::from(first[index] & 1) | usize::from(second[index] & 1) << 1;
            pair(value, weight, &subsets[subset], 1)
        }),
        _ => unreachable!("standard 64-QAM has at most two other levels"),
    }
}

fn qam64_subsets<const N: usize>(target: usize, mask: usize, known: usize) -> [[f32; N]; 2] {
    let mut points = [[0.0; N]; 2];
    let mut index = [0; 2];
    for (label, &point) in tables::QAM64_SM.iter().enumerate() {
        if label & mask == known {
            let bit = usize::from(label & target != 0);
            points[bit][index[bit]] = point;
            index[bit] += 1;
        }
    }
    points
}

#[inline(always)]
fn euclidean_pair<const N: usize>(value: f32, weight: f32, points: &[[f32; N]; 2]) -> BitMetric {
    let cost = |points: &[f32; N]| {
        let distance = points.iter().fold(f32::INFINITY, |best, &point| best.min((value - point).abs()));
        (distance * distance * weight).min(f32::INFINITY)
    };
    BitMetric { to0: cost(&points[0]), to1: cost(&points[1]) }
}

fn write_linear_axes(
    cells: &[EqCell],
    order: Option<&BitInterleaver>,
    out: &mut [BitMetric],
    metric: impl Fn(f32, f32, usize) -> BitMetric,
) {
    write_axes(cells, order, out, sqrt, metric);
}

#[inline]
fn write_axes(
    cells: &[EqCell],
    order: Option<&BitInterleaver>,
    out: &mut [BitMetric],
    weight: impl Fn(f32) -> f32,
    metric: impl Fn(f32, f32, usize) -> BitMetric,
) {
    let metrics = cells.iter().enumerate().flat_map(|(index, cell)| {
        let weight = weight(cell.chan);
        [metric(cell.sig.re, weight, 2 * index), metric(cell.sig.im, weight, 2 * index + 1)]
    });
    if let Some(order) = order {
        for (position, value) in order.positions().zip(metrics) {
            out[position] = value;
        }
    } else {
        for (slot, value) in out.iter_mut().zip(metrics) {
            *slot = value;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_qam_matches_exhaustive_hypotheses() {
        let cells: Vec<_> = (0..32)
            .map(|i| EqCell {
                sig: Cplx::new(i as f32 * 0.097 - 1.3, i as f32 * 0.068 - 1.5),
                chan: [0.0, 0.15, 1.0, 7.0, f32::INFINITY][i % 5],
            })
            .collect();
        let count = 2 * cells.len();
        let decisions: Vec<Vec<u8>> = (0..3)
            .map(|level| (0..count).map(|i| ((i >> level) & 1) as u8).collect())
            .collect();
        let mut output = Vec::new();
        for mapping in [Mapping::Qam16, Mapping::Qam64Sm] {
            for level in 0..mapping.levels() {
                let target = 1 << mapping.level_bit(level);
                for iteration in [false, true] {
                    for kind in [MetricKind::Euclidean, MetricKind::HuberAmplitude(0.25)] {
                        mapping.metrics(&cells, level, &decisions, iteration, kind, &mut output);
                        for (index, metric) in output.iter().enumerate() {
                            let cell = cells[index / 2];
                            let sample = if index % 2 == 0 { cell.sig.re } else { cell.sig.im };
                            let mut expected = [f32::INFINITY; 2];
                            for (label, &point) in mapping.pam(0).iter().enumerate() {
                                if decisions.iter().take(mapping.levels()).enumerate().any(|(j, bits)| {
                                    (j < level || iteration && j != level)
                                        && usize::from(bits[index]) != ((label >> mapping.level_bit(j)) & 1)
                                }) {
                                    continue;
                                }
                                let distance = sample - point;
                                let bit = usize::from(label & target != 0);
                                let cost = if let MetricKind::HuberAmplitude(factor) = kind {
                                    let delta = factor * target as f32 * mapping.pam_half_spacing(0);
                                    let d = distance.abs();
                                    let loss = if d <= delta { d * d } else { 2.0 * delta * d - delta * delta };
                                    loss * sqrt(cell.chan)
                                } else {
                                    distance * distance * cell.chan
                                };
                                expected[bit] = expected[bit].min(cost);
                            }
                            assert_eq!([metric.to0, metric.to1], expected, "level {level}, axis {index}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn direct_metric_order_matches_separate_deinterleaving() {
        let cells: Vec<_> = (0..64)
            .map(|i| EqCell {
                sig: Cplx::new(i as f32 * 0.037 - 1.1, i as f32 * 0.023 - 0.7),
                chan: (i % 7) as f32 * 0.1,
            })
            .collect();
        let mut normal = Vec::new();
        let mut direct = Vec::new();
        for mapping in all() {
            let count = mapping.coded_bits_per_level(cells.len());
            let order = BitInterleaver::new(32, count - 32, 13);
            let decisions: Vec<Vec<u8>> = (0..mapping.levels())
                .map(|level| (0..count - level * 3).map(|i| ((i + level) % 2) as u8).collect())
                .collect();
            for level in 0..mapping.levels() {
                for iteration in [false, true] {
                    let kind = MetricKind::HuberAmplitude(0.25);
                    mapping.metrics(&cells, level, &decisions, iteration, kind, &mut normal);
                    order.deinterleave(&mut normal);
                    mapping.write_metrics(
                        &cells, level, &decisions, iteration, kind, Some(&order), &mut direct,
                    );
                    assert_eq!(direct, normal, "{mapping:?} level {level}");
                }
            }
        }
    }

    fn all() -> [Mapping; 5] {
        [
            Mapping::Qam4,
            Mapping::Qam16,
            Mapping::Qam64Sm,
            Mapping::Qam64HmSym,
            Mapping::Qam64HmMix,
        ]
    }

    #[test]
    fn nearest_point() {
        for m in all() {
            // Every point is its own nearest point, and a small offset keeps it.
            let n = m.points();
            let mut seen = vec![false; n];
            for i in 0..m.pam(0).len() {
                for q in 0..m.pam(1).len() {
                    let p = Cplx::new(m.pam(0)[i], m.pam(1)[q]);
                    let (idx, v) = m.nearest(p + Cplx::new(0.01, -0.01));
                    assert_eq!(v, p, "{m:?}");
                    assert!(!seen[idx], "{m:?}: index {idx} twice");
                    seen[idx] = true;
                }
            }
            assert!(seen.iter().all(|&s| s), "{m:?}: every index used");
        }
        assert_eq!(
            (
                Mapping::Qam4.points(),
                Mapping::Qam16.points(),
                Mapping::Qam64Sm.points()
            ),
            (4, 16, 64)
        );
    }

    /// Huber: identical to the Euclidean metric for small distances (and everywhere
    /// for a huge threshold), linear beyond the threshold, never above the Euclidean.
    #[test]
    fn huber_metric_shape() {
        let m = Mapping::Qam64Sm;
        // Cells spread over and beyond the constellation, with various channel powers.
        let cells: Vec<EqCell> = (0..64)
            .map(|i| {
                let x = -1.6 + 3.2 * crate::real(i) / 63.0;
                EqCell {
                    sig: Cplx::new(x, -0.7 * x),
                    chan: 0.2 + crate::real(i % 5) * 0.3,
                }
            })
            .collect();
        let decided = vec![Vec::new(); 3];
        let run = |kind| {
            let mut out = Vec::new();
            m.metrics(&cells, 2, &decided, false, kind, &mut out);
            out
        };
        let (eu, big, small) = (
            run(MetricKind::Euclidean),
            run(MetricKind::Huber(1e6)),
            run(MetricKind::Huber(0.25)),
        );
        for ((e, b), s) in eu.iter().zip(&big).zip(&small) {
            assert!(
                (e.to0 - b.to0).abs() < 1e-9 && (e.to1 - b.to1).abs() < 1e-9,
                "huge threshold = Euclidean"
            );
            assert!(
                s.to0 <= e.to0 + 1e-12 && s.to1 <= e.to1 + 1e-12,
                "Huber never exceeds the Euclidean"
            );
        }
        assert!(
            small.iter().zip(&eu).any(|(s, e)| s.to1 < e.to1 - 1e-6),
            "the threshold clips far points"
        );
        // On a level, distances below its threshold keep the Euclidean value.
        let near = [EqCell {
            sig: Cplx::new(tables::QAM64_SM[3] + 0.01, tables::QAM64_SM[5]),
            chan: 1.0,
        }];
        let (mut a, mut b) = (Vec::new(), Vec::new());
        m.metrics(&near, 0, &decided, false, MetricKind::Euclidean, &mut a);
        m.metrics(&near, 0, &decided, false, MetricKind::Huber(2.0), &mut b);
        assert!((a[0].to0.min(a[0].to1) - b[0].to0.min(b[0].to1)).abs() < 1e-12);
    }

    #[test]
    fn unit_average_power() {
        for m in all() {
            let n = 1 << m.axis_bits();
            let pr: f32 = m.pam(0).iter().map(|x| x * x).sum::<f32>() / n as f32;
            let pi: f32 = m.pam(1).iter().map(|x| x * x).sum::<f32>() / n as f32;
            assert!((pr + pi - 1.0).abs() <= 2.0 * f32::EPSILON, "{m:?}");
        }
    }

    /// Mapping followed by first-pass metrics on a noiseless signal must favour the
    /// transmitted bit on every level when the lower levels are known.
    #[test]
    fn metrics_recover_mapped_bits() {
        for m in all() {
            let cells = 64;
            let nb = m.coded_bits_per_level(cells);
            let levels: Vec<Vec<u8>> = (0..m.levels())
                .map(|j| (0..nb).map(|k| ((k * 31 + j * 7) % 5 % 2) as u8).collect())
                .collect();
            let mut sym = vec![Cplx::new(0.0, 0.0); cells];
            m.map(&levels, &mut sym);
            let eq: Vec<EqCell> = sym.iter().map(|&s| EqCell { sig: s, chan: 1.0 }).collect();
            for lvl in 0..m.levels() {
                let mut out = Vec::new();
                m.metrics(&eq, lvl, &levels, false, MetricKind::DreamLinear, &mut out);
                assert_eq!(out.len(), nb);
                for (k, bm) in out.iter().enumerate() {
                    let hard = u8::from(bm.to1 < bm.to0);
                    assert_eq!(hard, levels[lvl][k], "{m:?} level {lvl} bit {k}");
                }
            }
        }
    }
}
