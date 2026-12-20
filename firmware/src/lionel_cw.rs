//! Multichannel Morse reception from the pre-filter, 12 ksps complex CW passband.
use crate::lionel_spectrum::FftAnalyzer;
use core::mem::{MaybeUninit, align_of, size_of};
use heapless::String;

const FFT: usize = 512;
const HOP: usize = 80;
const BINS: usize = 139;
pub const LANES: usize = 12;
type Fft = FftAnalyzer<FFT, { FFT / 2 }>;

const ENV_TAPS: usize = 19;
const ENV_WINDOW: usize = 64;
// The four-sample divider and ring index share a wrapping byte.
const _: () = assert!(ENV_WINDOW.is_power_of_two() && 4 * ENV_WINDOW <= 256);
const TIMING_RUNS: usize = 24;
const FAST_COST_PER_RUN: f32 = 0.24;
const BAYES_COST_PER_RUN: f32 = 0.19;
// Envelope samples are 1/300 s apart. A fit without both marks and
// spaces is left to the spectral detector (for example during acquisition).
const MAX_FAST_DOT: f32 = 8.6;
// Accommodate compressed spacing. Inter-letter gaps are normally three
// dits and inter-word gaps seven, with considerable variation by hand.
const WORD_GAP: f32 = 4.5;
const INITIAL_DOT: f32 = 7.0;
const BEAM: usize = 4;
const PENDING: usize = 8;

/// Quadrature detection at the tracked carrier. Short baseband hops preserve
/// keying edges that are smeared in the discovery spectrum.
#[derive(Default)]
struct KeyFilter {
    phase: u32,
    history: [(f32, f32); ENV_TAPS],
}

impl KeyFilter {
    fn push(&mut self, samples: &[(i16, i16)], step: u32) -> (f32, f32) {
        const FIR: [f32; ENV_TAPS / 2 + 1] = [
            -0.0027388, -0.0029162, -0.0020282, 0.004258, 0.0204054, 0.0481337, 0.0843847,
            0.1214156, 0.1492701, 0.1596316,
        ];
        let sine = &crate::dsp_tables::SINE;
        let (mut i, mut q) = (0.0, 0.0);
        for &(x, y) in samples {
            let index = (self.phase >> 22) as usize;
            let sin = f32::from(sine[index]);
            let cos = f32::from(sine[(index + 256) & 1023]);
            i += f32::from(x) * cos + f32::from(y) * sin;
            q += f32::from(y) * cos - f32::from(x) * sin;
            self.phase = self.phase.wrapping_add(step);
        }
        // Match the FFT's amplitude scale for a carrier at the center of a bin.
        const SCALE: f32 = 256.0 / (32768.0 * 32768.0 * (HOP / 2) as f32);
        self.history.copy_within(1.., 0);
        self.history[ENV_TAPS - 1] = (i * SCALE, q * SCALE);
        let middle = FIR.len() - 1;
        let (mut x, mut y) = (
            self.history[middle].0 * FIR[middle],
            self.history[middle].1 * FIR[middle],
        );
        for (k, gain) in FIR[..middle].iter().copied().enumerate() {
            x += gain * (self.history[k].0 + self.history[ENV_TAPS - 1 - k].0);
            y += gain * (self.history[k].1 + self.history[ENV_TAPS - 1 - k].1);
        }
        (x, y)
    }
}

fn magnitude((x, y): (f32, f32)) -> f32 {
    libm::sqrtf(x * x + y * y)
}

fn phase_step(hz: f32, pitch: u16) -> u32 {
    ((hz - f32::from(pitch)) * (4_294_967_296.0 / 12_000.0)) as i32 as u32
}

/// A keyed carrier has conjugate-symmetric sidebands about its own phase.
/// Estimate the interference at the wanted pitch from the opposite side.
#[derive(Default)]
struct Interference {
    bin: usize,
    center: KeyFilter,
    mirror: KeyFilter,
    rotation: Option<(f32, f32)>,
}

impl Interference {
    fn push(
        &mut self,
        samples: &[(i16, i16)],
        wanted: (f32, f32),
        wanted_phase: u32,
        wanted_step: u32,
        center_step: u32,
        peak: f32,
    ) -> f32 {
        self.mirror.phase = self.center.phase.wrapping_mul(2).wrapping_sub(wanted_phase);
        let (x, y) = self.center.push(samples, center_step);
        let mirror_step = center_step.wrapping_mul(2).wrapping_sub(wanted_step);
        let (a, b) = self.mirror.push(samples, mirror_step);
        let power = x * x + y * y;
        if power > peak * 0.045 {
            self.rotation = Some(((x * x - y * y) / power, (2.0 * x * y) / power));
        }
        let Some((cos, sin)) = self.rotation else {
            return magnitude(wanted);
        };
        magnitude((
            wanted.0 - (a * cos + b * sin),
            wanted.1 - (a * sin - b * cos),
        ))
    }
}

#[derive(Clone, Copy, Default)]
struct Run {
    on: bool,
    frames: u8,
}

/// Short coherent windows preserve fast dits. Fit the speed to both marks
/// and spaces, and retain the acquisition runs so they can be decoded too.
struct FastKeyer {
    threshold: f32,
    on: bool,
    age: u16,
    edge: u8,
    runs: heapless::Deque<Run, TIMING_RUNS>,
    dot: f32,
    last_fit: u8,
    code: u16,
    text: String<96>,
}

impl Default for FastKeyer {
    fn default() -> Self {
        Self {
            threshold: f32::INFINITY,
            on: false,
            age: 0,
            edge: 0,
            runs: heapless::Deque::new(),
            dot: 0.0,
            last_fit: 0,
            code: 1,
            text: String::new(),
        }
    }
}

impl FastKeyer {
    fn fit(&self) -> Option<(f32, f32, usize)> {
        let mut winner = (0.0, f32::INFINITY, 0);
        // Every term is non-negative. A partial fit that already costs
        // more than an accepted timing can never improve it.
        let limit = self.runs.len() as f32 * FAST_COST_PER_RUN;
        'candidate: for quarter in 18..=144 {
            let dot = 0.25 * quarter as f32;
            // Acquisition requires a fast winner. Still check slower
            // hypotheses for aliases, but stop when one wins.
            if self.dot == 0.0 && dot > MAX_FAST_DOT && winner.1 >= limit {
                return None;
            }
            let bound = winner.1.min(limit);
            let mut cost = 0.0;
            let mut dit = 0;
            let mut dah = 0;
            let mut short = 0;
            let mut outliers = 0;
            for r in &self.runs {
                let lengths = f32::from(r.frames) / dot;
                let one = (lengths - 1.0).abs();
                let three = (lengths - 3.0).abs() * 0.65;
                if r.on {
                    dit += usize::from(one < three && one < 0.55);
                    dah += usize::from(three <= one && three < 0.55);
                    let error = one.min(three);
                    outliers += usize::from(error > 0.62);
                    cost += error.min(1.0);
                } else {
                    if r.frames > 100 {
                        continue;
                    }
                    short += usize::from(one < 0.60 && one < three);
                    let seven = (lengths - 7.0).abs() * 0.4;
                    let error = one.min(three).min(seven);
                    outliers += usize::from(error > 0.62);
                    cost += 0.75 * error.min(1.0);
                }
                if cost >= bound {
                    continue 'candidate;
                }
            }
            if dit >= 2 && dah >= 2 && short >= 2 && cost < winner.1 {
                if self.dot == 0.0 && dot > MAX_FAST_DOT {
                    return None;
                }
                winner = (dot, cost, outliers);
            }
        }
        winner.1.is_finite().then_some(winner)
    }

    fn emit(&mut self, r: Run) {
        let frames = f32::from(r.frames);
        if r.on {
            if frames >= self.dot * 0.45 {
                self.code = ((self.code << 1) | u16::from(frames > self.dot * 2.0)).min(255);
            }
        } else {
            if frames >= self.dot * 1.92 && self.code > 1 {
                append(&mut self.text, letter(self.code));
                self.code = 1;
            }
            if frames >= self.dot * WORD_GAP && !self.text.is_empty() && !self.text.ends_with(' ') {
                append(&mut self.text, ' ');
            }
        }
    }

    fn record(&mut self, r: Run) {
        if self.runs.is_full() {
            self.runs.pop_front();
        }
        let _ = self.runs.push_back(r);
        if self.dot != 0.0 {
            self.emit(r);
        }
        self.last_fit = self.last_fit.saturating_add(1);
        if self.runs.len() < 20 || self.last_fit < 4 {
            return;
        }
        self.last_fit = 0;
        if let Some((dot, error, outliers)) = self.fit() {
            let reliable = error < self.runs.len() as f32 * FAST_COST_PER_RUN && outliers <= 1;
            if self.dot == 0.0 && dot <= MAX_FAST_DOT && reliable {
                self.dot = dot;
                let runs = self.runs.clone();
                for run in runs {
                    self.emit(run);
                }
            } else if self.dot != 0.0 && reliable {
                self.dot += 0.2 * (dot.clamp(self.dot * 0.8, self.dot * 1.25) - self.dot);
            }
        }
    }

    fn push(&mut self, amplitude: f32, minimum: f32, levels: Option<(f32, f32)>) {
        if let Some((floor, peak)) = levels {
            self.threshold = (0.30 * peak + 0.70 * floor).max(floor * 1.5).max(minimum);
        }
        let on = amplitude > self.threshold;
        self.age = self.age.saturating_add(1);
        self.edge = if on == self.on { 0 } else { self.edge + 1 };
        if self.edge == 3 {
            self.record(Run {
                on: self.on,
                frames: self.age.min(255) as u8,
            });
            self.age = 0;
            self.on = on;
            self.edge = 0;
        }
        if self.dot != 0.0 && !self.on && self.age >= (self.dot * WORD_GAP) as u16 {
            self.emit(Run {
                on: false,
                frames: self.age.min(255) as u8,
            });
        }
    }
}

/// A partial Morse interpretation and its negative log likelihood.
#[derive(Clone, Copy)]
struct MorsePath {
    cost: f32,
    code: u16,
    pending: [u8; PENDING],
    len: usize,
}

impl MorsePath {
    const START: Self = Self {
        cost: 0.0,
        code: 1,
        pending: [0; PENDING],
        len: 0,
    };
    const INVALID: Self = Self {
        cost: f32::INFINITY,
        ..Self::START
    };

    fn finish(mut self) -> Option<Self> {
        if self.code == 1 {
            return Some(self);
        }
        let ch = letter(self.code);
        if (ch == '?' && self.code != 76) || self.len == PENDING {
            return None;
        }
        self.pending[self.len] = ch as u8;
        self.len += 1;
        self.code = 1;
        Some(self)
    }
}

/// Coherent key evidence and a bounded search over Morse marks and spaces.
struct BayesianKeyer {
    low: f32,
    high: f32,
    evidence: f32,
    on: bool,
    age: u16,
    edge: u8,
    runs: heapless::Deque<Run, 40>,
    dot: f32,
    bias: f32,
    last_fit: u8,
    pending_runs: heapless::Deque<Run, 3>,
    paths: [MorsePath; BEAM],
    text: String<96>,
}

impl Default for BayesianKeyer {
    fn default() -> Self {
        Self {
            low: 0.0,
            high: 0.0,
            evidence: 0.0,
            on: false,
            age: 0,
            edge: 0,
            runs: heapless::Deque::new(),
            dot: 0.0,
            bias: 0.0,
            last_fit: 0,
            pending_runs: heapless::Deque::new(),
            paths: [
                MorsePath::START,
                MorsePath::INVALID,
                MorsePath::INVALID,
                MorsePath::INVALID,
            ],
            text: String::new(),
        }
    }
}

impl BayesianKeyer {
    fn fit(&self) -> Option<(f32, f32, f32, usize, usize)> {
        let mut winner = (0.0, 0.0, f32::INFINITY, 0, 0);
        // Fit recent mark+space pairs. Adding their durations cancels both
        // key weighting and the envelope detector's common edge bias.
        let skip = self.runs.len().saturating_sub(TIMING_RUNS);
        let limit = self.runs.len().min(TIMING_RUNS) as f32 * BAYES_COST_PER_RUN;
        'candidate: for half in 10..=72 {
            let bound = winner.2.min(limit);
            let dot = 0.5 * half as f32;
            let reciprocal = dot.recip();
            let mut cost = 0.0;
            let mut dit = 0;
            let mut dah = 0;
            let mut compact = 0;
            let mut normal = 0;
            let mut short = 0;
            let mut bias = 0.0;
            let mut mark = None;
            let mut outliers = 0;
            for r in self.runs.iter().skip(skip) {
                let units = f32::from(r.frames) * reciprocal;
                if r.on {
                    mark = Some(units);
                } else if let Some(mark) = mark.take() {
                    let dash = mark >= 2.0;
                    let nominal = if dash { 3.0 } else { 1.0 };
                    let delta = mark - nominal;
                    let gap = units + delta;
                    let error = delta.abs();
                    cost += error.min(1.5) * 0.5;
                    if error < 0.65 {
                        dit += usize::from(!dash);
                        dah += usize::from(dash);
                        bias += delta;
                    } else {
                        outliers += 1;
                    }
                    if r.frames > 100 || gap > 5.5 {
                        continue;
                    }
                    let one = (gap - 1.0).abs();
                    let two = (gap - 2.0).abs();
                    let letter = (gap - gap.clamp(2.9, 5.0)).abs();
                    short += usize::from(one < 0.55);
                    compact += usize::from(two < 0.29);
                    normal += usize::from((2.65..5.5).contains(&gap));
                    cost += one.min(two + 0.16).min(letter + 0.08);
                    if cost >= bound {
                        continue 'candidate;
                    }
                }
            }
            if dit >= 2 && dah >= 2 && short >= 2 && cost < winner.2 {
                let count = dit + dah;
                winner = (
                    dot,
                    (bias / count as f32).clamp(-0.4, 0.4),
                    cost,
                    outliers,
                    if compact >= 3 && normal == 0 {
                        compact
                    } else {
                        0
                    },
                );
            }
        }
        winner.2.is_finite().then_some(winner)
    }

    fn emit(&mut self, run: Run) {
        let duration =
            f32::from(run.frames) / self.dot + if run.on { -self.bias } else { self.bias };
        if duration < 0.43 {
            return;
        }
        if !run.on && duration >= 5.8 {
            self.finish_word();
            return;
        }
        let mut next = [MorsePath::INVALID; BEAM];
        let keep = |next: &mut [MorsePath; BEAM], path: MorsePath| {
            if let Some(i) = next
                .iter()
                .position(|p| p.code == path.code && p.pending[..p.len] == path.pending[..path.len])
            {
                if next[i].cost <= path.cost {
                    return;
                }
                next[i..].rotate_left(1);
                next[BEAM - 1] = MorsePath::INVALID;
            }
            if let Some(i) = next.iter().position(|p| path.cost < p.cost) {
                next[i..].rotate_right(1);
                next[i] = path;
            }
        };
        for prev in self.paths.into_iter().filter(|p| p.cost.is_finite()) {
            if run.on {
                for (dash, mean, scale) in [(0, 1.0, 0.28), (1, 3.0, 0.55)] {
                    let code = (prev.code << 1) | dash;
                    if morse_prefix(code) {
                        keep(
                            &mut next,
                            MorsePath {
                                cost: prev.cost + (duration - mean).abs() / scale,
                                code,
                                ..prev
                            },
                        );
                    }
                }
            } else {
                // Approximate the spacing distribution with a narrow
                // element mode and a broad letter mode, including 2 dits.
                if duration < 3.0 {
                    keep(
                        &mut next,
                        MorsePath {
                            cost: prev.cost + (duration - 1.0).abs() * 4.0,
                            ..prev
                        },
                    );
                }
                if let Some(mut path) = prev.finish() {
                    let nearest_gap = duration.clamp(2.1, 5.0);
                    path.cost += 0.65 + (duration - nearest_gap).abs() * 4.2;
                    keep(&mut next, path);
                }
            }
        }
        if !next[0].cost.is_finite() {
            self.finish_word();
            return;
        }
        let best_cost = next[0].cost;
        for path in &mut next {
            path.cost -= best_cost;
            if path.cost > 8.0 {
                *path = MorsePath::INVALID;
            }
        }
        self.paths = next;
        // Hold one character for context. Bound the delay when scores tie.
        while self.paths[0].len >= 2 {
            let first = self.paths[0].pending[0];
            if self.paths[0].len < 4
                && self.paths[1..]
                    .iter()
                    .any(|p| p.cost <= 2.0 && (p.len == 0 || p.pending[0] != first))
            {
                break;
            }
            append(&mut self.text, char::from(first));
            for p in &mut self.paths {
                if p.len > 0 && p.pending[0] == first {
                    p.pending.copy_within(1..p.len, 0);
                    p.len -= 1;
                } else {
                    *p = MorsePath::INVALID;
                }
            }
        }
    }

    fn finish_word(&mut self) {
        let winner = self
            .paths
            .iter()
            .copied()
            .find_map(|p| p.cost.is_finite().then(|| p.finish()).flatten());
        if let Some(path) = winner {
            for &ch in &path.pending[..path.len] {
                append(&mut self.text, char::from(ch));
            }
        }
        if !self.text.is_empty() && !self.text.ends_with(' ') {
            append(&mut self.text, ' ');
        }
        self.paths = [
            MorsePath::START,
            MorsePath::INVALID,
            MorsePath::INVALID,
            MorsePath::INVALID,
        ];
    }

    fn emit_with_lookahead(&mut self, run: Run, cancelled: bool) {
        if cancelled {
            // The interference canceller already restores keying edges on
            // close callers. Keep its narrow timing decisions intact.
            while let Some(previous) = self.pending_runs.pop_front() {
                self.emit(previous);
            }
            self.emit(run);
            return;
        }
        let _ = self.pending_runs.push_back(run);
        if self.pending_runs.len() < 3 {
            return;
        }
        let first = self.pending_runs.pop_front().unwrap();
        let middle = *self.pending_runs.front().unwrap();
        let last = *self.pending_runs.back().unwrap();
        let combined = first
            .frames
            .saturating_add(middle.frames)
            .saturating_add(last.frames);
        let duration = f32::from(combined) / self.dot;
        let interruption = f32::from(middle.frames) / self.dot;
        // A brief dropout inside a mark can look like a false extra dit.
        // Join only if the resulting mark has a plausible Morse duration.
        // Likewise, erase a very short noise burst within a valid gap.
        let split_mark = first.on
            && !middle.on
            && interruption <= 0.53
            && ((duration - self.bias - 3.0).abs() <= 0.50
                || (duration - self.bias - 1.0).abs() <= 0.25);
        let noise_burst = !first.on
            && middle.on
            && interruption - self.bias <= 0.40
            && (duration > 2.05 || (duration - 1.0).abs() < 0.30);
        if first.on == last.on && (split_mark || noise_burst) {
            self.pending_runs.clear();
            self.emit(Run {
                on: first.on,
                frames: combined,
            });
        } else {
            self.emit(first);
        }
    }

    fn record(&mut self, r: Run, cancelled: bool, minimum: f32) {
        if self.runs.is_full() {
            self.runs.pop_front();
        }
        let _ = self.runs.push_back(r);
        if self.dot != 0.0 {
            self.emit_with_lookahead(r, cancelled);
        }
        self.last_fit = self.last_fit.saturating_add(1);
        if self.runs.len() < 20 || self.last_fit < 6 {
            return;
        }
        self.last_fit = 0;
        if let Some((dot, bias, error, outliers, compact)) = self.fit() {
            let reliable = error < self.runs.len().min(TIMING_RUNS) as f32 * BAYES_COST_PER_RUN
                && outliers <= 1;
            let evidence = if cancelled {
                reliable
            } else {
                reliable && compact > 0 && dot >= 9.0 && self.high > 12.0 * minimum
            };
            if self.dot == 0.0 && evidence {
                self.dot = dot;
                self.bias = bias;
                let runs = self.runs.clone();
                for run in runs {
                    self.emit_with_lookahead(run, cancelled);
                }
            } else if self.dot != 0.0 && reliable {
                self.dot += 0.2 * (dot.clamp(self.dot * 0.8, self.dot * 1.25) - self.dot);
                self.bias += 0.2 * (bias - self.bias);
            }
        }
    }

    fn push(&mut self, amplitude: f32, minimum: f32, cancelled: bool, levels: Option<(f32, f32)>) {
        if let Some((floor, peak)) = levels {
            self.low = floor.max(minimum * 0.65);
            self.high = peak.max(minimum * 2.0);
        }
        // For equal-scale amplitude models, the sign of the log
        // likelihood ratio is linear in observed amplitude. Limit
        // single-frame evidence so a click cannot force an edge.
        let spread = (self.high - self.low).max(minimum);
        let center = self.low + 0.36 * spread;
        let likelihood = ((amplitude - center) / spread).clamp(-0.5, 0.5);
        self.evidence = 0.40 * self.evidence + 0.60 * likelihood;
        let on = self.evidence > if self.on { -0.035 } else { 0.035 };
        self.age = self.age.saturating_add(1);
        self.edge = if on == self.on { 0 } else { self.edge + 1 };
        if self.edge == 3 {
            self.record(
                Run {
                    on: self.on,
                    frames: self.age.min(255) as u8,
                },
                cancelled,
                minimum,
            );
            self.age = 0;
            self.on = on;
            self.edge = 0;
        }
        if self.dot != 0.0
            && !self.on
            && self.age == libm::ceilf(self.dot * (5.8 - self.bias)) as u16
        {
            while let Some(previous) = self.pending_runs.pop_front() {
                self.emit(previous);
            }
            self.emit(Run {
                on: false,
                frames: self.age.min(255) as u8,
            });
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Station {
    pub hz: u16,
    pub text: String<96>,
}
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct View {
    pub spectrum: [u8; 32],
    pub stations: heapless::Vec<Station, LANES>,
}

// Both timing decoders use the same envelope unless a nearby carrier
// is being cancelled. Only compute a second percentile while the windows
// actually contain different samples.
struct Envelopes {
    raw: [f32; ENV_WINDOW],
    clean: [f32; ENV_WINDOW],
    ticks: u8,
    different: u8,
}

impl Default for Envelopes {
    fn default() -> Self {
        Self {
            raw: [0.0; ENV_WINDOW],
            clean: [0.0; ENV_WINDOW],
            ticks: 0,
            different: 0,
        }
    }
}

impl Envelopes {
    fn levels(mut samples: [f32; ENV_WINDOW]) -> (f32, f32) {
        let peak = samples.iter().copied().fold(0.0, f32::max);
        let (_, floor, _) = samples.select_nth_unstable_by(ENV_WINDOW / 4, f32::total_cmp);
        (*floor, peak)
    }

    fn push(&mut self, raw: f32, clean: f32) -> Option<[(f32, f32); 2]> {
        self.ticks = self.ticks.wrapping_add(1);
        if self.ticks & 3 != 0 {
            return None;
        }
        let i = (self.ticks as usize / 4) % ENV_WINDOW;
        self.raw[i] = raw;
        self.clean[i] = clean;
        self.different = if raw == clean {
            self.different.saturating_sub(1)
        } else {
            ENV_WINDOW as u8
        };
        let raw = Self::levels(self.raw);
        let clean = if self.different == 0 {
            raw
        } else {
            Self::levels(self.clean)
        };
        Some([raw, clean])
    }
}

#[derive(Default)]
struct Track {
    envelopes: Envelopes,
    bin: usize,
    origin: usize,
    drift: u8,
    hz: f32,
    peak: f32,
    carrier_peak: f32,
    on: bool,
    age: u16,
    edge_frames: u8,
    idle_power: f32,
    dot: f32,
    last_mark: u16,
    last_dash: bool,
    code: u16,
    marks_in_letter: [u8; 7],
    letter_len: usize,
    marks: u8,
    has_dash: bool,
    noise: f32,
    above_floor: bool,
    seen_tone: bool,
    recent_marks: u8,
    since_mark: u16,
    confirmed: bool,
    text: String<96>,
    filter: KeyFilter,
    fast: FastKeyer,
    bayes: BayesianKeyer,
    interference: Interference,
}

impl Track {
    // Evaluate complete marks across FFT frames. A single spike or
    // continuous carrier cannot qualify a lane. Keep weak elements during
    // fades once three of the last eight marks support the timing.
    fn finish_mark(&mut self) {
        let duration = self.age as f32 / self.dot;
        let plausible =
            self.above_floor && ((duration - 1.0).abs() < 0.58 || (duration - 3.0).abs() < 1.2);
        if plausible {
            if !self.seen_tone {
                // Acquisition may have followed several weak noise peaks.
                // Discard those before interpreting the first clear mark.
                self.text.clear();
                self.code = 1;
                self.letter_len = 0;
                self.dot = INITIAL_DOT;
                self.marks = 0;
                self.has_dash = false;
            }
            self.since_mark = 0;
        }
        self.seen_tone |= self.above_floor;
        self.above_floor = false;
        self.recent_marks = (self.recent_marks << 1) | u8::from(plausible);
        self.confirmed |= self.recent_marks.count_ones() >= 3;
    }

    fn key(&mut self, on: bool) {
        // Confirm both edges for the same number of hops. A brief fade or
        // noise spike leaves the duration of the current Morse element intact.
        self.edge_frames = if on != self.on {
            self.edge_frames + 1
        } else {
            0
        };
        let on = if self.edge_frames >= 2 { on } else { self.on };
        self.age = self.age.saturating_add(1);
        self.since_mark = self.since_mark.saturating_add(1);
        if self.on && !on {
            self.finish_mark();
        }
        // A timing estimate lets us discard noise bursts well short of a dit.
        let shortest_mark = if self.dot >= 6.0 { 0.62 } else { 0.55 };
        if self.on && !on && self.age >= 3 && self.age as f32 >= self.dot * shortest_mark {
            let duration = self.age as f32;
            let dash = duration > self.dot * 2.0;
            self.code = ((self.code << 1) | u16::from(dash)).min(255);
            if self.letter_len < self.marks_in_letter.len() {
                self.marks_in_letter[self.letter_len] = self.age.min(255) as u8;
            }
            self.letter_len = self.letter_len.saturating_add(1);
            self.marks = self.marks.saturating_add(1);
            self.has_dash |= dash;
            let unit = if dash { duration / 3.0 } else { duration };
            // A new slow caller's first dash can be several times longer
            // than our initial estimate. Accept that speed at acquisition,
            // or when the preceding mark also fits the proposed dot length.
            let previous = f32::from(self.last_mark);
            if dash
                && unit >= self.dot * 1.8
                && unit <= 40.0
                && (self.marks == 1 || (previous - unit).abs() <= unit * 0.3)
            {
                self.dot = unit;
            } else if unit > 0.45 * self.dot && unit < 1.8 * self.dot {
                self.dot += 0.14 * (unit.clamp(3.0, 40.0) - self.dot);
            }
            self.last_mark = self.age;
            self.last_dash = dash;
        }
        if !self.on && on && self.last_mark != 0 {
            let gap = self.age as f32;
            if gap > self.dot * 0.4 && gap < self.dot * 1.85 {
                // A short mark and its following space span two units (a dash
                // and space span four). Their sum cancels envelope edge bias.
                let unit =
                    (f32::from(self.last_mark) + gap) / if self.last_dash { 4.0 } else { 2.0 };
                self.dot += 0.24 * (unit.clamp(3.0, 40.0) - self.dot);
            }
        }
        if self.on != on {
            self.edge_frames = 0;
            self.age = 0;
            self.on = on;
        }
        if !on && self.code > 1 && self.age as f32 >= self.dot * 1.85 {
            let decoded = letter(self.code);
            let decoded = if decoded == '?'
                && self.code != 76
                && self.letter_len <= self.marks_in_letter.len()
            {
                repair_character(&self.marks_in_letter[..self.letter_len], self.dot)
            } else {
                decoded
            };
            append(&mut self.text, decoded);
            self.code = 1;
            self.letter_len = 0;
        }
        if !on
            && self.age as f32 > self.dot * WORD_GAP
            && !self.text.is_empty()
            && !self.text.ends_with(' ')
        {
            append(&mut self.text, ' ');
        }
    }
}

fn append(text: &mut String<96>, ch: char) {
    if text.len() == text.capacity() {
        // ASCII only. Retain the newest history when the screen scrolls.
        text.remove(0);
    }
    let _ = text.push(ch);
}

// A marginal mark can put an otherwise well-timed letter outside the Morse
// alphabet. Compare legal symbols of the same length before emitting '?'.
fn repair_character(marks: &[u8], dot: f32) -> char {
    let n = marks.len();
    let mut best = ('?', f32::INFINITY);
    let mut second = f32::INFINITY;
    if !(3..=6).contains(&n) {
        return '?';
    }
    let base = 1u16 << n;
    for code in base..2 * base {
        let candidate = letter(code);
        if candidate == '?' && code != 76 {
            continue;
        }
        let mut cost = 0.0;
        for (index, frames) in marks.iter().copied().enumerate() {
            let dash = code & (1 << (n - 1 - index)) != 0;
            let unit = if dash { 3.0 } else { 1.0 };
            cost += (f32::from(frames) / dot - unit).abs();
        }
        if cost < best.1 {
            second = best.1;
            best = (candidate, cost);
        } else {
            second = second.min(cost);
        }
    }
    if best.1 <= 0.55 * n as f32 && second - best.1 >= 0.30 {
        best.0
    } else {
        '?'
    }
}

fn morse_prefix(code: u16) -> bool {
    code <= 31 || (code <= 127 && (letter(code) != '?' || matches!(code, 38 | 42 | 48 | 57 | 76)))
}

fn letter(code: u16) -> char {
    const LETTERS: &[u8] = b"  ETIANMSURWDKGOHVF L PJBXCYZQ  ";
    let ch = match code {
        32 => b'5',
        33 => b'4',
        35 => b'3',
        39 => b'2',
        47 => b'1',
        48 => b'6',
        56 => b'7',
        60 => b'8',
        62 => b'9',
        63 => b'0',
        49 => b'=',
        50 => b'/',
        42 => b'+',
        76 => b'?',
        85 => b'.',
        115 => b',',
        97 => b'-',
        k => LETTERS
            .get(k as usize)
            .copied()
            .filter(|c| *c != b' ')
            .unwrap_or(b'?'),
    };
    char::from(ch)
}

/// One spectral frame every 80 samples from the 12 ksps complex stream.
/// Its serial lets the consumer detect and discard discontinuous keying.
#[derive(Clone, Copy)]
pub struct Band {
    pub serial: u32,
    first: i32,
    pitch: u16,
    power: [f32; BINS],
    clean: [f32; BINS],
    coherent: [bool; BINS],
    noise: f32,
    floor: [f32; BINS],
    samples: [(i16, i16); HOP],
}

/// The capture core runs the FFT and coherent narrow-band integration.
/// Allocate the FFT and overlapping samples only for CW Visual.
pub struct FrontEnd {
    fft: Fft,
    ring: [(i16, i16); FFT],
    earlier: [[(f32, f32); BINS]; 2],
    background: [f32; BINS],
    pitch: Option<u16>,
    next: usize,
    hop: usize,
    serial: u32,
}

impl FrontEnd {
    fn initialize(storage: &mut MaybeUninit<Self>) -> &mut Self {
        let p = storage.as_mut_ptr();
        // Initialize the tables and remaining fields in place on either host.
        unsafe {
            Fft::initialize(&mut *(&raw mut (*p).fft).cast::<MaybeUninit<Fft>>());
            (&raw mut (*p).ring).write_bytes(0, 1);
            (&raw mut (*p).earlier).write_bytes(0, 1);
            (&raw mut (*p).background).write_bytes(0, 1);
            (&raw mut (*p).pitch).write(None);
            (&raw mut (*p).next).write(0);
            (&raw mut (*p).hop).write(0);
            (&raw mut (*p).serial).write(0);
            &mut *p
        }
    }

    pub fn in_workspace(words: &mut [MaybeUninit<u64>]) -> Option<&mut Self> {
        if size_of_val(words) < size_of::<Self>() || align_of::<Self>() > align_of::<u64>() {
            return None;
        }
        // The size and alignment checks cover the entire in-place object.
        Some(Self::initialize(unsafe { &mut *words.as_mut_ptr().cast() }))
    }

    pub fn reset(&mut self) {
        self.ring.fill((0, 0));
        self.earlier.fill([(0.0, 0.0); BINS]);
        self.background.fill(0.0);
        self.pitch = None;
        self.next = 0;
        self.hop = 0;
        self.serial = 0;
    }

    fn estimate_noise(&mut self, power: &[f32; BINS]) -> (f32, [f32; BINS]) {
        // Sparse samples estimate the wideband floor despite several keyed
        // carriers. A per-bin estimate also handles coloured receiver noise.
        let mut sparse: [f32; 17] = core::array::from_fn(|i| power[5 + i * 8]);
        let (_, median, _) = sparse.select_nth_unstable_by(8, f32::total_cmp);
        let noise = *median;
        let mut floor = [0.0; BINS];
        for k in 4..BINS - 4 {
            let old = self.background[k];
            let p = power[k];
            let background = if old <= 0.00000001 {
                noise.max(0.00000001)
            } else if p < old {
                old + 0.16 * (p - old)
            } else {
                old + 0.008 * (p.min(old * 5.0) - old)
            };
            self.background[k] = background;
            floor[k] = colored_floor(background, noise);
        }
        (noise, floor)
    }

    /// Pitch translates signed baseband to the same audio scale as the speaker.
    pub fn push(&mut self, i: i16, q: i16, pitch: u16) -> Option<Band> {
        self.ring[self.next] = (i, q);
        self.next = (self.next + 1) & (FFT - 1);
        self.hop += 1;
        if self.hop != HOP {
            return None;
        }
        self.hop = 0;
        for &(i, q) in self.ring[self.next..].iter().chain(&self.ring[..self.next]) {
            self.fft.push(i, q);
        }
        let first = -(i32::from(pitch) * FFT as i32 / 12000) - 5;
        if self.pitch != Some(pitch) {
            // Previous complex frames and noise estimates belong to the
            // old set of frequencies.
            self.earlier.fill([(0.0, 0.0); BINS]);
            self.background.fill(0.0);
            self.pitch = Some(pitch);
        }
        let current = self.fft.complex_bins::<BINS>(first);
        // Phase-align three overlapping spectra for each channel. Coherent
        // 1:2:1 integration suppresses the response about 75 Hz off the
        // center of a bin, where a strong neighboring CW signal can key.
        let power: [f32; BINS] = current.map(|(i, q)| i * i + q * q);
        let mut coherent = [false; BINS];
        let clean = core::array::from_fn(|k| {
            let phase = ((first + k as i32) * HOP as i32) as usize & (FFT - 1);
            let sine = &crate::dsp_tables::SINE;
            let r = f32::from(sine[(phase * 2 + 256) & 1023]) / 32768.0;
            let q = f32::from(sine[phase * 2]) / 32768.0;
            let (a, b) = self.earlier[0][k];
            let (c, d) = self.earlier[1][k];
            let (u, v) = (a * 2.0 + r * c - q * d, b * 2.0 + r * d + q * c);
            let x = (current[k].0 + r * u - q * v) * 0.25;
            let y = (current[k].1 + r * v + q * u) * 0.25;
            let sum = x * x + y * y;
            let energy = (power[k] + 2.0 * (a * a + b * b) + c * c + d * d) * 0.25;
            // Cauchy–Schwarz bounds the sum by the weighted frame energy.
            // A stable tone stays close to the bound after phase alignment.
            coherent[k] = sum >= energy * 0.90;
            sum
        });
        let (noise, floor) = self.estimate_noise(&power);
        self.earlier[1] = self.earlier[0];
        self.earlier[0] = current;
        self.serial = self.serial.wrapping_add(1);
        let samples = core::array::from_fn(|k| self.ring[(self.next + FFT - HOP + k) & (FFT - 1)]);
        Some(Band {
            serial: self.serial,
            first,
            pitch,
            power,
            clean,
            coherent,
            noise,
            floor,
            samples,
        })
    }
}

/// The worker core tracks simultaneous carriers and decodes each key stream.
pub struct Tracker {
    previous: Option<(u32, u16)>,
    frames: u32,
    band_peak: f32,
    tracks: [Track; LANES],
    spectrum: [u8; 32],
    dwell: [u8; BINS],
    carrier_age: [u8; BINS],
}

impl Default for Tracker {
    fn default() -> Self {
        Self {
            previous: None,
            frames: 0,
            band_peak: 0.0,
            tracks: core::array::from_fn(|_| Track::default()),
            spectrum: [0; 32],
            dwell: [0; BINS],
            carrier_age: [0; BINS],
        }
    }
}

impl Tracker {
    /// Initialize one track at a time to keep a second track array off the worker stack.
    #[inline(never)]
    pub fn initialize(storage: &mut MaybeUninit<Self>) -> &mut Self {
        let p = storage.as_mut_ptr();
        // SAFETY: Each field is written before the initialized borrow escapes.
        unsafe {
            let tracks = (&raw mut (*p).tracks).cast::<Track>();
            for index in 0..LANES {
                tracks.add(index).write(Track::default());
            }
            (&raw mut (*p).previous).write(None);
            (&raw mut (*p).frames).write(0);
            (&raw mut (*p).band_peak).write(0.0);
            (&raw mut (*p).spectrum).write([0; 32]);
            (&raw mut (*p).dwell).write([0; BINS]);
            (&raw mut (*p).carrier_age).write([0; BINS]);
            &mut *p
        }
    }

    #[inline(never)]
    fn reset(&mut self) {
        // Reset each lane in place. Constructing a second tracker inside
        // push would put a full copy of the decoder state on core 1's stack.
        self.tracks.fill_with(Track::default);
        self.previous = None;
        self.frames = 0;
        self.band_peak = 0.0;
        self.spectrum.fill(0);
        self.dwell.fill(0);
        self.carrier_age.fill(0);
    }

    pub fn view(&self) -> View {
        let mut v = View {
            spectrum: self.spectrum,
            ..View::default()
        };
        for t in &self.tracks {
            let fast = !t.fast.text.is_empty();
            let bayes = !t.bayes.text.is_empty();
            let text = if bayes {
                &t.bayes.text
            } else if fast {
                &t.fast.text
            } else {
                &t.text
            };
            if t.bin != 0
                && t.confirmed
                && (bayes || fast || (t.marks >= 3 && t.has_dash))
                && !text.is_empty()
            {
                let _ = v.stations.push(Station {
                    hz: libm::roundf(t.hz) as u16,
                    text: text.clone(),
                });
            }
        }
        v.stations.sort_unstable_by_key(|s| s.hz);
        v
    }

    pub fn push(&mut self, band: &Band) -> bool {
        let Band {
            first,
            pitch,
            ref power,
            ref clean,
            ref coherent,
            noise,
            floor: ref noise_floor,
            ref samples,
            serial,
        } = *band;
        if self
            .previous
            .is_some_and(|(previous, p)| previous.wrapping_add(1) != serial || p != pitch)
        {
            self.reset();
        }
        self.previous = Some((serial, pitch));
        // Keying skirts and compression products of a dominant carrier must
        // not become stations during key-up. Retain the reference across gaps.
        self.band_peak =
            (self.band_peak * 0.996).max(power[4..BINS - 4].iter().copied().fold(0.0, f32::max));
        let floor = (self.band_peak * 0.00016).max(noise * 11.0).max(0.000002);
        for k in 4..BINS - 4 {
            let p = power[k];
            let skirt = power[k - 4].min(power[k + 4]);
            let strongest = power[k - 4..=k + 4].iter().copied().fold(0.0, f32::max);
            let acquisition_floor = floor.max(noise_floor[k] * 10.0);
            let acquisition_floor = if coherent[k] {
                acquisition_floor * 0.70
            } else {
                acquisition_floor
            };
            let isolated = p >= power[k - 1]
                && p > power[k + 1]
                && p > acquisition_floor
                && p > 5.0 * skirt
                && p > 0.0015 * strongest;
            self.dwell[k] = if isolated {
                self.dwell[k].saturating_add(1)
            } else {
                0
            };
            self.carrier_age[k] = if isolated {
                self.carrier_age[k].saturating_add(1)
            } else {
                self.carrier_age[k].saturating_sub(12)
            };
        }
        // Reserve established tracks first, including across key-up intervals.
        let mut claimed = [false; BINS];
        let neighbours = self.tracks.each_ref().map(|t| {
            // Require several Morse elements before trusting a lane as a
            // neighbour. A strong station can mask weaker ones well before
            // it has completed several letters.
            let established = t
                .text
                .bytes()
                .rev()
                .take(16)
                .filter(|&b| b.is_ascii_alphanumeric() && !matches!(b, b'E' | b'T' | b'I'))
                .take(3)
                .count()
                >= 3
                || (t.marks >= 3 && t.has_dash);
            (t.bin, t.peak, established, t.hz, t.carrier_peak)
        });
        for t in &mut self.tracks {
            if t.bin == 0 {
                continue;
            }
            let k = t.bin;
            // Keep the longer-lived carrier level for the idle gate. For
            // interference rejection, compare recent keying peaks so an old
            // burst on the weak lane cannot mask a strong neighbour.
            if power[k] >= power[k - 1] && power[k] > power[k + 1] {
                t.carrier_peak = (t.carrier_peak * 0.998).max(power[k]);
            }
            let crowded = neighbours.iter().any(|&(bin, peak, keyed, _, _)| {
                keyed && (2..=6).contains(&bin.abs_diff(k)) && peak > t.peak * 4.0
            });
            let weak = t.peak < noise * 23.0 && self.band_peak < noise * 280.0;
            let power = if crowded || weak { clean } else { power };
            // Acquisition needs an isolated spectral peak. Once a station is
            // tracked, measure its envelope even if a neighbouring caller lifts
            // one skirt or the signal fades below the acquisition threshold.
            let best = (k - 2..=k + 2)
                .filter(|&j| {
                    (4..BINS - 4).contains(&j)
                        && !claimed[j]
                        && j.abs_diff(t.origin) <= 2
                        && (j == k
                            || neighbours.iter().all(|&(other, _, keyed, _, _)| {
                                !keyed || other == k || other.abs_diff(j) >= 2
                            }))
                        && power[j] >= power[j - 1]
                        && power[j] > power[j + 1]
                })
                .max_by(|&a, &b| power[a].total_cmp(&power[b]));
            let established = neighbours
                .iter()
                .any(|&(bin, _, valid, _, _)| bin == k && valid);
            // Once a message is in progress, lock across brief fades instead
            // of allowing a nearby station to pull the carrier onto its pitch.
            let best = best.filter(|&j| {
                !established || (frequency(first, j, pitch, power) - t.hz).abs() <= 19.0
            });
            let j = best.unwrap_or(k);
            let level = if crowded {
                power[k].max(power[j] * 0.73)
            } else {
                power[k]
            };
            let step = phase_step(t.hz, pitch);
            let interfering = neighbours
                .iter()
                .copied()
                .filter(|&(bin, _, valid, hz, peak)| {
                    let separation = (hz - t.hz).abs();
                    valid
                        && bin != k
                        && (52.0..=142.0).contains(&separation)
                        && peak > t.carrier_peak * 12.0
                        && neighbours.iter().all(|&(other, _, keyed, f, _)| {
                            !keyed || other == k || (2.0 * hz - t.hz - f).abs() > 35.0
                        })
                })
                .max_by(|a, b| a.4.total_cmp(&b.4));
            if let Some((bin, ..)) = interfering {
                if t.interference.bin.abs_diff(bin) > 1 {
                    t.interference = Interference {
                        bin,
                        ..Interference::default()
                    };
                }
            } else if t.interference.bin != 0 {
                t.interference = Interference::default();
            }
            let fast_idle =
                t.fast.dot != 0.0 && !t.fast.on && f32::from(t.fast.age) > t.fast.dot * 5.2;
            let mut minimum = (self.band_peak * 0.00005).max(noise * 3.0).max(0.000002);
            if fast_idle {
                minimum = minimum.max(t.carrier_peak * 0.0025);
            }
            let minimum = libm::sqrtf(minimum);
            for chunk in samples.chunks_exact(HOP / 2) {
                let phase = t.filter.phase;
                let wanted = t.filter.push(chunk, step);
                let raw = magnitude(wanted);
                let envelope = if let Some((_, _, _, hz, peak)) = interfering {
                    t.interference
                        .push(chunk, wanted, phase, step, phase_step(hz, pitch), peak)
                } else {
                    raw
                };
                let levels = t.envelopes.push(raw, envelope);
                t.fast.push(raw, minimum, levels.map(|v| v[0]));
                t.bayes.push(
                    envelope,
                    minimum,
                    interfering.is_some(),
                    levels.map(|v| v[1]),
                );
            }
            let close = neighbours
                .iter()
                .any(|&(bin, _, valid, _, _)| valid && (1..=4).contains(&bin.abs_diff(k)));
            if t.fast.dot == 0.0
                && (close
                    || t.text
                        .bytes()
                        .filter(u8::is_ascii_alphanumeric)
                        .take(7)
                        .count()
                        >= 7)
            {
                t.fast.runs.clear();
            }
            // Forget the previous key-down amplitude faster during spaces, so
            // the next dot is audible to the detector even after a deep fade.
            let peak_decay = match (crowded, t.on) {
                (true, true) => 0.965,
                (true, false) => 0.955,
                (false, true) => 0.97,
                (false, false) => 0.94,
            };
            t.peak = (t.peak * peak_decay).max(level);
            let interference = |offset: usize| {
                // A local comparison cell can coincide with another station.
                // In that case sample the valley beside it, not its carrier.
                power[offset].min(power[offset - 1].max(power[offset + 1]))
            };
            let (left, right, cap) = if crowded {
                (interference(k - 3), interference(k + 3), 1.1)
            } else {
                (power[k - 4], power[k + 4], 1.5)
            };
            let quiet = left.min(right).max(noise);
            let local_floor = (0.5 * (left + right)).min(quiet * cap).max(noise);
            // The spectrum median can be very low for band-limited recordings.
            // Estimate the noise between marks at this exact carrier as well.
            // Limit the upward slew so a long dash cannot raise its own gate.
            t.idle_power = if level < t.idle_power {
                t.idle_power + 0.20 * (level - t.idle_power)
            } else {
                (t.idle_power * 1.025 + 0.00000001).min(level)
            };
            let local_floor = local_floor
                .max(t.idle_power * 0.8)
                .max(noise_floor[k] * 2.5);
            let (floor_ratio, peak_ratio) = match (crowded, t.on) {
                (true, true) => (2.45, 0.18),
                (true, false) => (4.65, 0.40),
                (false, true) => (2.8, 0.19),
                (false, false) => (4.5, 0.31),
            };
            // The retained carrier gate rejects brief incursions in the
            // noise. Keep the recent-peak gate gentle enough for a fading dit.
            let noise_gate = local_floor * floor_ratio * if t.on { 1.0 } else { 0.9 };
            let threshold = noise_gate.max(t.peak * peak_ratio * 0.85);
            let dormant = !t.on && t.age as f32 > 5.2 * t.dot;
            // Retain a small fraction of the learned carrier level between
            // transmissions, so the floor does not open on quiet-band noise.
            // Narrowband noise can remain higher than the wideband estimate.
            // Raise the floor for a new word in that noise while leaving
            // closely spaced marks and deep fades free to reacquire.
            let colored_noise = noise_floor[k] >= 4.0 * noise;
            let carrier_fraction = match (close, dormant) {
                (true, true) if colored_noise => 0.045,
                (true, _) => 0.0,
                (false, true) => 0.030,
                (false, false) if colored_noise => 0.027,
                (false, false) => 0.009,
            };
            let carrier_floor = t.carrier_peak * carrier_fraction;
            let threshold = if dormant {
                threshold.max(local_floor * if weak { 5.2 } else { 7.0 })
            } else {
                threshold
            }
            .max(carrier_floor);
            let on = (t.on || best.is_some())
                && level > threshold.max(self.band_peak * 0.00005).max(0.000002);
            if on {
                claimed[j] = true;
                if best.is_some() && (j == k || power[j] > level * 1.45) {
                    t.bin = j;
                    if j.abs_diff(t.origin) > 1 {
                        t.drift = t.drift.saturating_add(1);
                        if t.drift >= 14 {
                            t.origin = j;
                            t.drift = 0;
                        }
                    } else {
                        t.drift = 0;
                    }
                    t.hz += 0.12 * (frequency(first, j, pitch, power) - t.hz);
                }
            }
            // Smooth the band median over about 160 ms. A louder part of
            // the passband raises the evidence threshold locally, but cap
            // that correction so a strong neighbour cannot blind the lane.
            t.noise += 0.04 * (noise - t.noise);
            let base = t.noise.max(1e-8);
            let floor = base.max(0.7 * noise_floor[k].min(4.0 * base));
            t.above_floor |= on && level > 18.0 * floor;
            t.key(on);
            let expired = if t.fast.dot != 0.0 {
                t.fast.age > if t.fast.on { 400 } else { 1800 }
            } else {
                let collecting_fast_marks = t.fast.runs.len() >= 10 && !close;
                (!t.on && t.age > if t.marks < 2 { 75 } else { 900 })
                    || (t.on && t.age > if collecting_fast_marks { 300 } else { 200 })
            };
            // Noise can keep toggling the key after a caller leaves.
            // Allow at least a word space plus a dash for slow stations.
            // A weak caller near a dominant signal gets an extra second
            // to survive masking while the stronger station is keyed.
            let grace = if close && t.carrier_peak * 12.0 < self.band_peak {
                300.0_f32
            } else {
                150.0
            };
            if expired || t.since_mark > grace.max(12.0 * t.dot) as u16 {
                *t = Track::default();
            }
        }
        // A much stronger caller can claim a lane that has stopped receiving.
        // Leave active contacts and short Morse gaps alone.
        loop {
            let empty = self.tracks.iter().position(|t| t.bin == 0);
            let slot = empty.or_else(|| {
                self.tracks
                    .iter()
                    .enumerate()
                    .filter(|(_, t)| !t.on && t.age > 65)
                    .min_by(|(_, a), (_, b)| a.peak.total_cmp(&b.peak))
                    .map(|(i, _)| i)
            });
            let Some(slot) = slot else { break };
            let candidate = (4..BINS - 4)
                .filter(|&k| {
                    self.carrier_age[k] < 120
                        && self.dwell[k] >= if empty.is_some() { 3 } else { 6 }
                        && self.tracks.iter().all(|t| {
                            t.bin == 0
                                || t.bin.abs_diff(k) > 2
                                || (t.bin.abs_diff(k) == 2
                                    && (power[(t.bin + k) / 2] < power[k].min(power[t.bin]) * 0.6
                                        || (!t.on
                                            && t.age > 15
                                            && t.marks >= 3
                                            && (frequency(first, k, pitch, power) - t.hz).abs()
                                                > 33.0)))
                        })
                })
                .filter(|&k| (0.0..=3000.0).contains(&frequency(first, k, pitch, power)))
                .max_by(|&a, &b| power[a].total_cmp(&power[b]));
            let Some(k) = candidate else { break };
            if empty.is_none() && power[k] < 12.0 * self.tracks[slot].peak {
                break;
            }
            self.tracks[slot] = Track {
                bin: k,
                origin: k,
                hz: frequency(first, k, pitch, power),
                peak: power[k],
                carrier_peak: power[k],
                age: 3,
                on: true,
                code: 1,
                dot: INITIAL_DOT, // Initial estimate in 80-sample hops (about 26 WPM).
                idle_power: noise,
                noise,
                ..Track::default()
            };
        }
        self.frames = self.frames.wrapping_add(1);
        if self.frames % 24 != 0 {
            return false;
        }
        let max = power.iter().copied().fold(0.000002, f32::max);
        for (i, column) in self.spectrum.iter_mut().enumerate() {
            let k = 5 + i * 4;
            let peak = power[k..k + 4].iter().copied().fold(0.0, f32::max);
            *column = (12.0 * libm::sqrtf(peak / max)) as u8;
        }
        true
    }
}

/// In-process replay uses the same two stages as the receiver.
pub struct Decoder {
    front_end: FrontEnd,
    tracker: Tracker,
}

impl Decoder {
    pub fn in_workspace(words: &mut [MaybeUninit<u64>]) -> Option<&mut Self> {
        if size_of_val(words) < size_of::<Self>() || align_of::<Self>() > align_of::<u64>() {
            return None;
        }
        let p = words.as_mut_ptr().cast::<Self>();
        // Each stage is initialized before the receiver reference escapes.
        unsafe {
            FrontEnd::initialize(&mut *(&raw mut (*p).front_end).cast());
            Tracker::initialize(&mut *(&raw mut (*p).tracker).cast());
            Some(&mut *p)
        }
    }

    pub fn reset(&mut self) {
        self.front_end.reset();
        self.tracker.reset();
    }

    pub fn view(&self) -> View {
        self.tracker.view()
    }

    pub fn push(&mut self, i: i16, q: i16, pitch: u16) -> bool {
        self.front_end
            .push(i, q, pitch)
            .is_some_and(|band| self.tracker.push(&band))
    }
}

fn colored_floor(local: f32, wideband: f32) -> f32 {
    // White RF noise already has a robust band-wide estimate. Apply the
    // per-bin estimate only in a region appreciably louder than that floor.
    (local - wideband * 3.0).max(0.0)
}

fn frequency(first: i32, k: usize, pitch: u16, power: &[f32; BINS]) -> f32 {
    // Hann three-bin interpolation, using amplitudes (not logarithmic power).
    let a = libm::sqrtf(power[k - 1]);
    let b = libm::sqrtf(power[k]);
    let c = libm::sqrtf(power[k + 1]);
    let delta = 2.0 * (c - a) / (a + 2.0 * b + c).max(f32::MIN_POSITIVE);
    (first as f32 + k as f32 + delta) * (12000.0 / FFT as f32) + f32::from(pitch)
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec;

    #[test]
    fn cancellation_keeps_independent_envelope_statistics_until_it_leaves_the_window() {
        let mut env = Envelopes::default();
        for n in 1..=4 * (ENV_WINDOW + 1) {
            let raw = if n == 4 { 25.0 } else { 1.0 };
            let levels = env.push(raw, 1.0);
            if n % 4 != 0 {
                assert!(levels.is_none());
            } else {
                let [raw, clean] = levels.unwrap();
                assert_eq!(raw.1, if n <= 4 * ENV_WINDOW { 25.0 } else { 1.0 });
                assert_eq!(clean.1, 1.0);
                assert_eq!(raw.0, clean.0);
            }
        }
    }

    #[test]
    fn lane_confirmation_follows_noise_without_filtering_real_repeated_e_and_t() {
        // Peaks can pass spectral acquisition yet be too weak to prove
        // keying. The same absolute peaks on a quieter band should copy.
        let mut tracker = Tracker::default();
        let mut band = Band {
            serial: 0,
            first: -34,
            pitch: 700,
            power: [0.0; BINS],
            clean: [0.0; BINS],
            coherent: [true; BINS],
            noise: 1.0,
            floor: [0.0; BINS],
            samples: [(0, 0); HOP],
        };
        let mut send = |noise: f32, expect_noise: bool| {
            band.noise = noise;
            for dits in [3, 1, 3, 1, 1, 1, 3, 3, 3] {
                for n in 0..(dits + 7) * 7 {
                    band.power[34] = if n < dits * 7 { 14.0 } else { 0.0 };
                    band.clean = band.power;
                    band.serial += 1;
                    if tracker.push(&band) && expect_noise {
                        assert!(tracker.view().stations.is_empty());
                    }
                }
            }
            tracker.view()
        };
        assert!(send(1.0, true).stations.is_empty());
        let view = send(0.1, false);
        assert_eq!(view.stations.len(), 1);
        assert!(view.stations[0].text.contains("E E E T T T"), "{view:?}");
        assert!(send(1.0, false).stations.is_empty());
    }

    #[test]
    fn spectral_keyer_ignores_bursts_shorter_than_a_dit() {
        let mut track = Track {
            dot: 10.0,
            code: 1,
            ..Track::default()
        };
        for duration in [5, 5, 10] {
            for _ in 0..duration {
                track.key(true);
            }
            for _ in 0..30 {
                track.key(false);
            }
        }
        assert_eq!(track.text.as_str(), "E");
    }

    #[test]
    fn bayesian_keyer_separates_two_dit_letter_gaps() {
        let mut keyer = BayesianKeyer::default();
        let mut envelopes = Envelopes::default();
        let message = "Q2GIP 6PW45 5JHJC RNY1S";
        let mut hold = |amplitude, dits| {
            for _ in 0..14 * dits {
                keyer.push(
                    amplitude,
                    0.02,
                    false,
                    envelopes.push(amplitude, amplitude).map(|v| v[1]),
                );
            }
        };
        hold(0.0, 7);
        for word in message.split(' ') {
            for ch in word.chars() {
                let code = (2u16..=63).find(|&code| letter(code) == ch).unwrap();
                for bit in (0..code.ilog2()).rev() {
                    hold(1.0, if code & (1 << bit) == 0 { 1 } else { 3 });
                    hold(0.0, 1);
                }
                hold(0.0, 1);
            }
            hold(0.0, 7);
        }
        assert_eq!(keyer.text.trim(), message);
    }

    #[test]
    fn bayesian_keyer_joins_a_dash_across_a_short_fade() {
        let mut keyer = BayesianKeyer {
            dot: 10.0,
            ..BayesianKeyer::default()
        };
        for (on, frames) in [(true, 13), (false, 4), (true, 13)] {
            keyer.emit_with_lookahead(Run { on, frames }, false);
        }
        keyer.finish_word();
        assert_eq!(keyer.text.trim(), "T");
    }

    #[test]
    fn copies_a_60_wpm_station_without_merging_its_dits() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let decoder = Decoder::in_workspace(&mut words).unwrap();
        let message = "CQ DE W1AW 599 73";
        let mut key = vec![false; 6];
        for (word_index, word) in message.split(' ').enumerate() {
            if word_index != 0 {
                key.extend([false; 7]);
            }
            for (letter_index, ch) in word.chars().enumerate() {
                if letter_index != 0 {
                    key.extend([false; 3]);
                }
                let code = (2u16..=127).find(|&code| letter(code) == ch).unwrap();
                let count = u16::BITS - code.leading_zeros() - 1;
                for bit in (0..count).rev() {
                    if bit != count - 1 {
                        key.push(false);
                    }
                    key.extend(core::iter::repeat_n(
                        true,
                        if code & (1 << bit) != 0 { 3 } else { 1 },
                    ));
                }
            }
        }
        key.extend([false; 24]);
        for n in 0..key.len() * 240 {
            let p = n as f32 * (620.0 / 12_000.0) * core::f32::consts::TAU;
            let sample = if key[n / 240] {
                (12_000.0 * p.sin()) as i16
            } else {
                0
            };
            decoder.push(sample, 0, 0);
        }
        let view = decoder.view();
        assert_eq!(view.stations.len(), 1, "{view:?}");
        assert!(view.stations[0].text.contains("DE W1AW 599 73"), "{view:?}");
    }

    // "SOS" and "K" use different element patterns, speeds and amplitudes.
    // Complex input also exercises both sides of the CW tuning frequency.
    #[test]
    fn resolves_two_independent_keyed_carriers_and_rejects_mirror() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let a = "1010100011101110111000101010000000";
        let b = "1110101110000000";
        for n in 0..44_000 {
            let mut i = 0.0;
            let mut q = 0.0;
            for (pattern, dot, offset, level) in [(a, 720, -290., 7000.), (b, 510, 1110., 1750.)] {
                if pattern.as_bytes()[n / dot % pattern.len()] == b'1' {
                    let phase = offset * n as f32 * core::f32::consts::TAU / 12000.0;
                    i += level * phase.cos();
                    q += level * phase.sin();
                }
            }
            d.push(i as i16, q as i16, 700);
        }
        let v = d.view();
        assert_eq!(v.stations.len(), 2, "{v:?}");
        assert!(
            v.stations[0].hz.abs_diff(410) < 4 && v.stations[0].text.contains("SOS"),
            "{v:?}"
        );
        assert!(
            v.stations[1].hz.abs_diff(1810) < 4 && v.stations[1].text.contains('K'),
            "{v:?}"
        );
        d.reset();
        assert!(d.view().stations.is_empty());
    }
    #[test]
    fn broadband_receiver_noise_does_not_print_messages() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let mut rng = 7_u32;
        let mut noise = || {
            rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
            (rng as i32 >> 21) as i16
        };
        for _ in 0..180000 {
            if d.push(noise(), noise(), 700) {
                assert!(d.view().stations.is_empty());
            }
        }
    }
    #[test]
    fn six_simultaneous_stations_including_passband_edges() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let tones = [55, 410, 920, 1045, 1830, 2950];
        let pattern = b"1110101110000000";
        for n in 0..36000 {
            let (mut i, mut q) = (0.0, 0.0);
            for (j, hz) in tones.iter().enumerate() {
                if pattern[(n / (730 - 18 * j)) % pattern.len()] == b'1' {
                    let phase = (*hz as f32 - 700.) * n as f32 * core::f32::consts::TAU / 12000.;
                    i += 2000. * phase.cos();
                    q += 2000. * phase.sin();
                }
            }
            d.push(i as i16, q as i16, 700);
        }
        let v = d.view();
        assert_eq!(v.stations.len(), tones.len(), "{v:?}");
        for (station, hz) in v.stations.iter().zip(tones) {
            assert!(
                station.hz.abs_diff(hz) < 8 && station.text.contains('K'),
                "{v:?}"
            );
        }
    }
    #[test]
    fn ignores_an_unkeyed_carrier_and_silence() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        for n in 0..60000 {
            let (i, q) = if n < 40000 { (4000, 0) } else { (0, 0) };
            if d.push(i, q, 700) {
                assert!(d.view().stations.is_empty());
            }
        }
        assert!(Decoder::in_workspace(&mut words[..5]).is_none());
    }
    #[test]
    fn acquires_slow_keying_after_starting_with_dots() {
        let mut track = Track {
            dot: 7.0,
            code: 1,
            ..Track::default()
        };
        // At 8 WPM a dot takes about 22 analysis hops, well above the initial
        // dash threshold. The first long mark supplies the missing speed cue.
        for _ in 0..4 {
            for &key in b"1010100011101110111000101010000000" {
                for _ in 0..22 {
                    track.key(key == b'1');
                }
            }
        }
        assert!(track.text.ends_with("SOS SOS "), "{}", track.text);
    }

    #[test]
    fn keeps_message_through_fading_and_a_close_caller() {
        let mut words = vec![MaybeUninit::uninit(); size_of::<Decoder>().div_ceil(8)];
        let d = Decoder::in_workspace(&mut words).unwrap();
        let wanted = b"1010100011101110111000101010000000"; // SOS at 30 WPM
        let caller = b"1110101110000000"; // K at 24 WPM
        let mut seed = 41_u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed as i32 >> 19) as f32
        };
        for n in 0..144000 {
            let time = n as f32 / 12000.0;
            let turn = core::f32::consts::TAU * time;
            let keyed = |pattern: &[u8], dot: usize| pattern[n / dot % pattern.len()] == b'1';
            let fade = 0.1 + 0.9 * (0.5 + 0.5 * (turn * 0.8).cos());
            let weak = if keyed(wanted, 480) {
                6500.0 * fade
            } else {
                0.0
            };
            let strong = if keyed(caller, 600) { 6000.0 } else { 0.0 };
            let i = noise() + weak * (turn * 500.0).cos() + strong * (turn * 585.0).cos();
            let q = noise() + weak * (turn * 500.0).sin() + strong * (turn * 585.0).sin();
            d.push(i as i16, q as i16, 700);
        }
        let view = d.view();
        let wanted = view
            .stations
            .iter()
            .find(|s| s.hz.abs_diff(1200) < 15)
            .unwrap();
        assert!(wanted.text.matches("SOS").count() >= 4, "{view:?}");
        assert!(
            view.stations
                .iter()
                .any(|s| s.hz.abs_diff(1285) < 15 && s.text.contains('K'))
        );
    }
}
