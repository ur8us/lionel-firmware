//! DRM Mode E frame acquisition and fast-access channel (ETSI ES 201 980).
use super::{MAX_INTEGER_OFFSET, N};
use decdrm_embedded_core::{
    Cplx, bits::BitReader, fac::ServiceParams,
    fec::{crc::Crc, mlc::{MlcDecoder, MlcParams}, qam::{EqCell, MetricKind}},
    mux::sdc::{self, EntityBody, MultiplexDescription},
};
use super::msc::{self, ModeEMsc, MscMetrics};

const CELLS: usize = 244;
pub const SDC_CELLS: usize = 936;
const FRAME_SYMBOLS: u8 = 40;
const TIME: [(i32, i32); 21] = [
    (-80, 219), (-79, 475), (-77, 987), (-53, 652), (-52, 652), (-51, 140),
    (-32, 819), (-31, 819), (12, 907), (13, 907), (14, 651), (21, 903),
    (22, 391), (23, 903), (40, 203), (41, 203), (42, 203), (67, 797),
    (68, 29), (79, 508), (80, 508),
];
const TIME_MASK: [bool; 213] = {
    let mut mask = [false; 213];
    let mut i = 0;
    while i < TIME.len() {
        mask[(TIME[i].0 + 106) as usize] = true;
        i += 1;
    }
    mask
};
const R: [[i32; 10]; 4] = [
    [39,118,197,276,354,433,39,118,197,276],
    [37,183,402,37,183,402,37,183,402,37],
    [110,329,475,110,329,475,110,329,475,110],
    [79,158,236,315,394,473,79,158,236,315],
];
const Z: [[i32; 10]; 4] = [
    [473,394,315,236,158,79,0,0,0,0],
    [183,914,402,37,475,841,768,768,987,183],
    [549,622,475,110,37,622,256,768,329,549],
    [79,158,236,315,394,473,158,315,473,630],
];
const Q: [[i32; 10]; 4] = [
    [329,489,894,419,607,519,1020,942,817,939],
    [824,1023,74,319,225,207,348,422,395,92],
    [959,379,7,738,500,920,440,727,263,733],
    [907,946,924,91,189,133,910,804,1022,433],
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModeEFac {
    pub identity: u8,
    pub toggle: bool,
    pub msc_bits_per_cell: u8,
    pub strong_sdc: bool,
    pub service_count_code: u8,
    pub reconfiguration: u8,
    pub services: [ServiceParams; 2],
}

impl ModeEFac {
    fn frame_index(self) -> u8 {
        match self.identity {
            1 => if self.toggle { 1 } else { 2 },
            2 => 3,
            _ => 0,
        }
    }

    fn parse(bits: &[u8]) -> Option<Self> {
        if bits.len() != 116 { return None; }
        let mut crc = Crc::crc8();
        for &bit in &bits[..108] { crc.add_bit(bit != 0); }
        for _ in 0..4 { crc.add_bit(false); }
        if BitReader::from_bits(&bits[108..]).read(8) != crc.value() { return None; }

        let mut r = BitReader::from_bits(bits);
        if r.read(1) != 0 { return None; } // base layer
        let identity = r.read(2) as u8;
        if r.read(1) != 1 || r.read(3) != 0 || r.read(1) != 0 { return None; }
        let msc_bits_per_cell = match r.read(2) { 0 => 4, 3 => 2, _ => return None };
        let strong_sdc = r.read(1) != 0;
        let service_count_code = r.read(4) as u8;
        let reconfiguration = r.read(3) as u8;
        let toggle = r.read(1) != 0;
        r.read(1);
        let services = core::array::from_fn(|_| {
            let service = ServiceParams {
                service_id: r.read(24),
                short_id: r.read(2) as u8,
                audio_ca: r.read(1) != 0,
                language: r.read(4) as u8,
                is_data: r.read(1) != 0,
                descriptor: r.read(5) as u8,
                data_ca: r.read(1) != 0,
            };
            r.read(6);
            service
        });
        Some(Self { identity, toggle, msc_bits_per_cell, strong_sdc, service_count_code, reconfiguration, services })
    }
}

#[derive(Debug, PartialEq, Eq)]
pub struct ModeESdc {
    pub afs_index: u8,
    pub data: heapless::Vec<u8, 113>,
}

impl ModeESdc {
    // Keep the normal soft decision whenever its CRC passes. A selective
    // fade can make equalized cells in a channel null very unreliable.
    // Retry once with squared distance weighted by |h|^3. These cells are
    // discarded at the next frame boundary, so no second buffer is needed.
    #[inline(never)]
    fn decode(decoder: &mut MlcDecoder, cells: &mut [EqCell], bits: &mut alloc::vec::Vec<u8>) -> Option<Self> {
        decoder.decode(cells, bits);
        if let Some(block) = Self::parse(bits) {
            return Some(block);
        }
        for cell in &mut *cells {
            cell.chan *= libm::sqrtf(cell.chan);
        }
        let previous = core::mem::replace(&mut decoder.metric, MetricKind::Euclidean);
        decoder.decode(cells, bits);
        decoder.metric = previous;
        Self::parse(bits)
    }

    fn parse(bits: &[u8]) -> Option<Self> {
        let mut reader = BitReader::from_bits(bits);
        let afs_index = reader.read(4) as u8;
        let mut crc = Crc::crc16();
        crc.add_byte(afs_index);
        let mut data = heapless::Vec::new();
        for _ in 0..(bits.len() - 20) / 8 {
            let byte = reader.read_byte();
            crc.add_byte(byte);
            data.push(byte).ok()?;
        }
        (reader.read(16) == crc.value()).then_some(Self { afs_index, data })
    }
}

pub struct FrameDecoder {
    pilot_rotation: Cplx,
    pilot_history: [[Cplx; 14]; 4],
    time_refs: [Cplx; TIME.len()],
    gain_refs: alloc::vec::Vec<[(Cplx, f32); 14]>,
    cells: [EqCell; CELLS],
    filled: usize,
    symbol: Option<u8>,
    offset: i32,
    decoder: MlcDecoder,
    bits: alloc::vec::Vec<u8>,
    sdc_cells: alloc::vec::Vec<EqCell>,
    sdc_decoder: Option<(bool, MlcDecoder)>,
    sdc: Option<ModeESdc>,
    frame: Option<u8>,
    missed_fac: bool,
    msc_cells: Option<msc::CellBanks>,
    multiplex: Option<msc::Decoder>,
    msc: Option<ModeEMsc>,
    spare: alloc::vec::Vec<decdrm_embedded_core::fec::qam::PackedEqCell>,
    ready: Option<msc::Ready>,
}

impl Default for FrameDecoder {
    fn default() -> Self {
        Self::new(true)
    }
}

impl FrameDecoder {
    fn new(decode_payload: bool) -> Self {
        Self {
            spare: alloc::vec::Vec::new(),
            ready: None,
            pilot_rotation: Cplx::new(0.0, 0.0),
            pilot_history: [[Cplx::new(0.0, 0.0); 14]; 4],
            time_refs: TIME.map(|(_, phase)| phasor(phase)),
            gain_refs: (0..FRAME_SYMBOLS)
                .map(|symbol| {
                    let first = first_gain_carrier(symbol);
                    core::array::from_fn(|index| {
                        let pilot = gain_pilot(symbol, first + (index as i32) * 16);
                        (pilot.conj(), 1.0 / pilot.norm_sqr())
                    })
                })
                .collect(),
            cells: [EqCell::default(); CELLS],
            filled: 0,
            symbol: None,
            offset: 0,
            decoder: MlcDecoder::new(MlcParams::fac_mode_e(), 1),
            bits: alloc::vec::Vec::with_capacity(930),
            sdc_cells: alloc::vec::Vec::with_capacity(SDC_CELLS),
            sdc_decoder: None,
            sdc: None,
            frame: None,
            missed_fac: false,
            msc_cells: decode_payload.then(msc::CellBanks::new),
            multiplex: None,
            msc: None,
        }
    }
}

fn phasor(phase: i32) -> Cplx {
    use crate::dsp_tables::SINE;
    let index = (phase & 1023) as usize;
    Cplx::new(
        f32::from(SINE[(index + 256) & 1023]) * (1.0 / 32768.0),
        f32::from(SINE[index]) * (1.0 / 32768.0),
    )
}

fn bin(bins: &[Cplx; N], index: i32) -> Cplx {
    bins[index.rem_euclid(N as i32) as usize]
}

fn first_gain_carrier(symbol: u8) -> i32 {
    [-94, -106, -102, -98][usize::from(symbol % 4)]
}

fn gain_pilot(symbol: u8, carrier: i32) -> Cplx {
    let n = usize::from(symbol % 4);
    let m = usize::from(symbol / 4);
    let p = (carrier - 2 - 4 * n as i32) / 16;
    let phase = p * p * R[n][m] + p * Z[n][m] + Q[n][m];
    let gain = if carrier.abs() >= 102 { 2.0 } else { core::f32::consts::SQRT_2 };
    phasor(phase) * gain
}

// The same pilot frequencies recur every four symbols (10 ms). Align
// their common phase before averaging. A changed channel or a timing
// jump invalidates the history, as does a large change in pilot power.
#[inline(never)]
fn track_pilots(rotation: &mut Cplx, current: &mut [Cplx], history: &mut [Cplx]) {
    let mut correlation = Cplx::new(0.0, 0.0);
    let mut power = 0.0;
    for (&now, &old) in current.iter().zip(history.iter()) {
        correlation += now * old.conj();
        power += now.norm_sqr() + old.norm_sqr();
    }
    let magnitude = libm::sqrtf(correlation.norm_sqr());
    // Normalized agreement 2|correlation| / power must exceed 0.84.
    if magnitude > 0.4975 * power && magnitude > 1e-12 {
        // Above 99.5% agreement the current pilots are already precise.
        // Track the instantaneous phase instead of smoothing its changes.
        *rotation = correlation * (1.0 / magnitude);
        let rotate = correlation * (0.6 / magnitude);
        for (now, &old) in current.iter_mut().zip(history.iter()) {
            *now = *now * 0.4 + old * rotate;
        }
    } else if magnitude > 0.42 * power && magnitude > 1e-12 {
        // All four interleaved pilot sets observe the same 10 ms phase
        // advance. Average small changes across sets, but immediately
        // reacquire after a large phase jump. Normalize before blending
        // so that phase uncertainty does not attenuate the channel.
        let mut rotate = correlation * (1.0 / magnitude);
        let change = rotate - *rotation;
        if change.norm_sqr() < 0.25 {
            *rotation += change * 0.15;
            rotate = rotate - change * 0.5;
            rotate *= 0.8 / libm::sqrtf(rotate.norm_sqr());
        } else {
            *rotation = rotate;
            rotate *= 0.8;
        }
        for (now, &old) in current.iter_mut().zip(history.iter()) {
            *now = *now * 0.2 + old * rotate;
        }
    } else {
        *rotation = Cplx::new(0.0, 0.0);
    }
    history.copy_from_slice(current);
}

// A displacement of the FFT window within the guard interval rotates the
// channel phase across carriers. Remove the common slope for interpolation,
// including the carriers outside the first and last pilots.
fn pilot_rotations(channel: &[Cplx]) -> [Cplx; 17] {
    let one = Cplx::new(1.0, 0.0);
    let mut turns = [one; 17];
    let correlation = channel.windows(2).fold(Cplx::new(0.0, 0.0), |sum, pair| {
        sum + pair[1] * pair[0].conj()
    });
    let amplitude = libm::sqrtf(correlation.norm_sqr());
    if amplitude <= 1e-12 { return turns; }
    let mut step = correlation * (1.0 / amplitude);
    for _ in 0..4 {
        let c = libm::sqrtf((0.5 + 0.5 * step.re).max(0.0));
        if c < 1e-4 { return turns; }
        step = Cplx::new(c, step.im / (2.0 * c));
    }
    for i in 1..turns.len() { turns[i] = turns[i-1] * step; }
    turns
}

// Rotate adjacent pilots to the same phase before averaging. A deep
// fade or sharp channel edge should not borrow gain from the other side.
// Keep the time history independent of the frequency smoothing.
#[inline(never)]
fn smooth_pilots(channel: &mut [Cplx], turn: Cplx) {
    let mut previous = channel[0];
    for i in 0..channel.len() {
        let center = channel[i];
        let neighbor = |v: Cplx| {
            if (v - center).norm_sqr() <= 0.25 * (center.norm_sqr() + v.norm_sqr()) {
                v
            } else {
                center
            }
        };
        let left = if i == 0 { center } else { neighbor(previous * turn) };
        let right = if i + 1 == channel.len() { center } else { neighbor(channel[i + 1] * turn.conj()) };
        channel[i] = center + (left + right - center * 2.0) * (1.0 / 3.0);
        previous = center;
    }
}

#[inline(always)]
fn equalize_sample(raw: Cplx, carrier: i32, first_gain: i32, channel: &[Cplx], turns: &[Cplx; 17]) -> EqCell {
    let position = carrier - first_gain;
    let last = channel.len() - 1;
    let h = if position < 0 {
        channel[0] * turns[(-position) as usize].conj()
    } else if position as usize >= 16 * last {
        channel[last] * turns[position as usize - 16 * last]
    } else {
        let offset = position as usize % 16;
        let lo = position as usize / 16;
        let fraction = offset as f32 * (1.0 / 16.0);
        channel[lo] * turns[offset] * (1.0 - fraction)
            + channel[lo+1] * turns[16-offset].conj() * fraction
    };
    let power = h.norm_sqr();
    EqCell {
        sig: raw * h.conj() * (1.0 / power.max(1e-12)),
        chan: power,
    }
}

impl FrameDecoder {
    /// The prefix resolves only a fraction of a carrier. The frame pilots
    /// locate the whole-carrier shift in the corrected FFT.
    pub fn frequency_offset_hz(&self, fractional_hz: f32) -> i32 {
        libm::roundf(self.offset as f32 * (super::OUTPUT_RATE / N as f32) + fractional_hz) as i32
    }

    pub fn for_metadata() -> Self {
        Self::new(false)
    }

    pub fn reset(&mut self) {
        self.pilot_rotation = Cplx::new(0.0, 0.0);
        self.pilot_history.fill([Cplx::new(0.0, 0.0); 14]);
        self.symbol = None;
        self.filled = 0;
        self.sdc_cells.clear();
        self.sdc = None;
        self.frame = None;
        self.missed_fac = false;
        self.multiplex = None;
        self.ready = None;
        self.msc = None;
    }

    pub fn take_sdc(&mut self) -> Option<ModeESdc> {
        self.sdc.take()
    }

    pub fn multiplex(&self) -> Option<&MultiplexDescription> {
        self.multiplex.as_ref().map(|msc| &msc.multiplex)
    }

    pub fn take_ready(&mut self) -> Option<msc::Ready> { self.ready.take() }

    pub fn complete(&mut self, ready: msc::Ready) {
        self.spare = ready.cells;
        // A new SDC or sync loss during lookahead supersedes this decoder.
        if let Some(mux) = self.multiplex.as_mut() && mux.decoder.is_none() {
            mux.decoder = Some(ready.decoder);
        }
    }

    pub fn can_prepare(&self) -> bool {
        self.multiplex.as_ref().is_some_and(|mux| mux.decoder.is_none())
            && self.msc_cells.as_ref().is_some_and(msc::CellBanks::can_advance)
            && self.ready.is_none()
    }

    pub fn take_msc(&mut self) -> Option<ModeEMsc> { self.msc.take() }

    #[inline(never)]
    fn sync(&self, bins: &[Cplx; N]) -> Option<i32> {
        // Allow a weaker initial time reference. Once locked, keep the
        // stricter threshold before moving an established symbol boundary.
        let mut best = if self.symbol.is_none() { 0.50 } else { 0.55 };
        let mut offset = None;
        for ofs in -MAX_INTEGER_OFFSET..=MAX_INTEGER_OFFSET {
            // A small FFT-window offset rotates pilots on opposite sides of the
            // band in opposite directions. Correlate within frequency groups
            // before combining their powers to retain the frame signature.
            let mut power = 0.0;
            let mut correlation = 0.0;
            let mut coherent = Cplx::new(0.0, 0.0);
            let mut start = 0;
            for end in [6, 8, 17, TIME.len()] {
                let mut sum = Cplx::new(0.0, 0.0);
                for index in start..end {
                    let rx = bin(bins, TIME[index].0 + ofs);
                    sum += rx * self.time_refs[index].conj();
                    power += rx.norm_sqr();
                }
                coherent += sum;
                correlation += sum.norm_sqr() / (end - start) as f32;
                start = end;
            }
            let score = (coherent.norm_sqr() / TIME.len() as f32)
                .max(correlation * (0.55 / 0.72)) / power.max(1e-12);
            if score > best { best = score; offset = Some(ofs); }
        }
        offset
    }

    pub fn push_symbol(&mut self, bins: &[Cplx; N]) -> Option<ModeEFac> {
        self.push_symbol_with_metrics(bins, None)
    }

    pub fn push_symbol_with_metrics(
        &mut self,
        bins: &[Cplx; N],
        metrics: Option<&mut MscMetrics>,
    ) -> Option<ModeEFac> {
        let fac = self.prepare_symbol(bins);
        if let Some(mut pending) = self.take_ready() {
            self.msc = Some(pending.decode(metrics, &mut alloc::vec::Vec::new()));
            self.complete(pending);
        }
        fac
    }

    #[cfg_attr(target_arch = "arm", inline(never), unsafe(link_section = ".data.drm_e_compact"))]
    pub fn prepare_symbol(&mut self, bins: &[Cplx; N]) -> Option<ModeEFac> {
        let mut symbol = self.symbol.unwrap_or(0);
        if self.symbol.is_none() || symbol <= 1 || symbol == FRAME_SYMBOLS - 1 {
            if let Some(offset) = self.sync(bins) {
                if symbol != 0 { self.reset(); }
                self.offset = offset;
                self.filled = 0;
                symbol = 0;
            } else if self.symbol.is_none() {
                return None;
            }
        }
        self.symbol = Some((symbol + 1) % FRAME_SYMBOLS);
        if symbol == 0 {
            self.sdc_cells.clear();
            self.frame = self.frame.map(|frame| (frame + 1) % 4);
            // The MSC cell layout is independent of the multiplex parameters.
            // Collect the first block in place while FAC and SDC are pending.
            // Symbol 26 validates the configuration before this block fills.
            if self.frame.is_none_or(|f| f == 0) && let Some(cells) = &mut self.msc_cells {
                if self.multiplex.is_none() {
                    cells.clear_peaks();
                }
                cells.start_superframe();
            }
        }
        if symbol > 26 && self.multiplex.is_none() { return None; }

        let first_gain = first_gain_carrier(symbol);
        let mut channel = [Cplx::new(0.0, 0.0); 14];
        let mut pilot_count = 0usize;
        for (carrier, &(pilot, scale)) in (first_gain..=106)
            .step_by(16)
            .zip(&self.gain_refs[usize::from(symbol)])
        {
            channel[pilot_count] = bin(bins, carrier + self.offset) * pilot * scale;
            pilot_count += 1;
        }
        let history = &mut self.pilot_history[usize::from(symbol % 4)];
        track_pilots(&mut self.pilot_rotation, &mut channel[..pilot_count], &mut history[..pilot_count]);
        let channel = &mut channel[..pilot_count];
        let turns = pilot_rotations(channel);
        smooth_pilots(channel, turns[16]);
        let first_fac = [-82, -78, -90, -86][usize::from(symbol % 4)];
        let fac_count = if symbol == 26 { 3 } else { 12 };
        let is_fac = |k| (5..=26).contains(&symbol)
            && k >= first_fac && k <= 90 && (k - first_fac) % 16 == 0
            && (k - first_fac) / 16 < fac_count;
        // Only frame zero carries SDC. During acquisition the frame number
        // is unknown until the FAC arrives later in the same frame.
        let collect_sdc = symbol < 5 && self.frame.is_none_or(|frame| frame == 0);
        let staging = self.multiplex.is_none() && self.msc_cells.is_some()
            && self.frame.is_none_or(|f| f == 0) && (5..=26).contains(&symbol);
        if collect_sdc || staging || self.multiplex.is_some() {
            let first = (N as i32 - 106 + self.offset) as usize;
            let last = usize::from(super::CARRIER_COUNT) - (N - first);
            let samples = bins[first..].iter().chain(&bins[..last]);
            let store_msc = staging || (self.multiplex.is_some()
                && self.frame.is_some_and(|frame| frame != 0 || symbol >= 5));
            let trim_afs = self.frame == Some(3) && symbol == 39;
            for (carrier, &raw) in (-106..=106).zip(samples) {
                if (carrier - first_gain).rem_euclid(16) == 0
                    || (symbol == 0 && TIME_MASK[(carrier + 106) as usize])
                {
                    continue;
                }
                let afs = carrier.rem_euclid(4) == 2;
                let store_sdc = collect_sdc && !(symbol == 4 && afs);
                let store_payload = store_msc && !(trim_afs && afs) && !is_fac(carrier);
                if !store_sdc && !store_payload {
                    continue;
                }
                let cell = equalize_sample(raw, carrier, first_gain, channel, &turns);
                if store_sdc {
                    self.sdc_cells.push(cell);
                }
                if store_payload
                    && let Some(msc_cells) = &mut self.msc_cells
                    && msc_cells.push(cell)
                    && let Some(msc) = &mut self.multiplex
                    && let Some(result) = msc.finish_block(msc_cells, &mut self.spare)
                {
                    self.ready = Some(result);
                }
            }
        }
        if !(5..=26).contains(&symbol) { return None; }
        for carrier in (first_fac..=90).step_by(16).take(fac_count as usize) {
            if self.filled == CELLS { self.reset(); return None; }
            self.cells[self.filled] = equalize_sample(bin(bins, carrier + self.offset), carrier, first_gain, channel, &turns);
            self.filled += 1;
        }

        if symbol != 26 { return None; }
        let fac = if self.filled == CELLS {
            self.decoder.decode(&self.cells, &mut self.bits);
            ModeEFac::parse(&self.bits)
        } else {
            None
        };
        self.filled = 0;
        if let Some(fac) = fac {
            self.missed_fac = false;
            let frame = fac.frame_index();
            if self.frame.is_some_and(|expected| expected != frame) {
                self.multiplex = None;
                self.msc = None;
            }
            self.frame = Some(frame);
            if frame == 0 && self.sdc_cells.len() == SDC_CELLS {
                if self.sdc_decoder.as_ref().is_none_or(|(strong, _)| *strong != fac.strong_sdc) {
                    self.sdc_decoder = Some((fac.strong_sdc, MlcDecoder::new(MlcParams::sdc_mode_e(fac.strong_sdc), 1)));
                }
                let (_, decoder) = self.sdc_decoder.as_mut().unwrap();
                self.sdc = ModeESdc::decode(decoder, &mut self.sdc_cells, &mut self.bits);
                if self.msc_cells.is_some() && let Some(sdc) = &self.sdc {
                    for entity in sdc::parse_sdc(&sdc.data) {
                        if let EntityBody::Multiplex(mux) = entity.body
                            && !entity.version
                            && self.multiplex.as_ref().is_none_or(|old| {
                                old.bits_per_cell != fac.msc_bits_per_cell || old.multiplex != mux
                            })
                        {
                            drop(self.multiplex.take());
                            self.multiplex = msc::Decoder::new(fac.msc_bits_per_cell, mux);
                        }
                    }
                }
            }
        } else if self.frame.is_some() && !self.missed_fac {
            // Keep the validated multiplex and symbol clock through one
            // damaged FAC. A second consecutive miss resumes acquisition.
            self.missed_fac = true;
        } else {
            self.reset();
        }
        fac
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn pilot_history_tracks_phase_but_rejects_an_unrelated_channel() {
        let mut rotation = Cplx::new(0.0, 0.0);
        let mut history = [Cplx::new(1.0, 0.0); 2];
        let mut current = [Cplx::new(0.0, 1.2), Cplx::new(0.0, 0.8)];
        track_pilots(&mut rotation, &mut current, &mut history);
        assert!((current[0].im - 1.04).abs() < 1e-6);
        assert!((current[1].im - 0.96).abs() < 1e-6);
        assert_eq!(current, history);
        let changed = [Cplx::new(-1.0, 0.0), Cplx::new(1.0, 0.0)];
        current = changed;
        track_pilots(&mut rotation, &mut current, &mut history);
        assert_eq!(current, changed);
        assert_eq!(history, changed);
        assert_eq!(rotation, Cplx::new(0.0, 0.0));
        current.fill(Cplx::new(0.0, 0.0));
        track_pilots(&mut rotation, &mut current, &mut history);
        assert_eq!(history, current);
    }

    #[test]
    fn pilot_rotation_damps_jitter_but_relocks_on_a_phase_jump() {
        let one = Cplx::new(1.0, 0.0);
        let mut rotation = one;
        let mut history = [one; 2];
        let mut current = [Cplx::new(0.98, 0.2), Cplx::new(0.98, 0.2) * 1.3];
        track_pilots(&mut rotation, &mut current, &mut history);
        assert!(rotation.im > 0.0 && rotation.im < current[0].im);
        assert!(current[0].im < 0.15 && current[0].norm_sqr() > 0.99);

        let quarter_turn = Cplx::new(0.0, 1.0);
        current = history.map(|v| v * quarter_turn);
        let expected = current;
        track_pilots(&mut rotation, &mut current, &mut history);
        assert!((rotation - quarter_turn).norm_sqr() < 1e-10);
        assert!((current[0] - expected[0]).norm_sqr() < 1e-10);
    }

    #[test]
    fn smoothing_preserves_phase_ramps_and_deep_fades() {
        let step = Cplx::new(0.0, 1.0);
        let one = Cplx::new(1.0, 0.0);
        let mut channel = [one, step * 0.85, -one, Cplx::default(), one];
        smooth_pilots(&mut channel, step);
        assert!((channel[1].im - 0.95).abs() < 1e-6);
        assert_eq!(channel[3], Cplx::default());
        assert_eq!(channel[4], one);
    }

    #[test]
    fn failed_sdc_retry_restores_the_original_metric() {
        let mut decoder = MlcDecoder::new(MlcParams::sdc_mode_e(true), 0);
        let mut cells = alloc::vec![EqCell::default(); SDC_CELLS];
        let mut bits = alloc::vec::Vec::new();
        assert!(ModeESdc::decode(&mut decoder, &mut cells, &mut bits).is_none());
        assert_eq!(decoder.metric, MetricKind::DreamLinear);
    }

    #[test]
    fn equalizer_tracks_a_phase_ramp_between_and_beyond_the_pilots() {
        let expected = Cplx::new(-0.25, 0.75);
        for slope in [-30, -8, 0, 7, 30] {
            let gain = |k| phasor(80 + slope * k) * 0.7;
            let channel: [Cplx; 5] = core::array::from_fn(|i| gain(16 * i as i32));
            let rotations = pilot_rotations(&channel);
            for k in -15..=79 {
                let result = equalize_sample(expected * gain(k), k, 0, &channel, &rotations);
                assert!((result.sig - expected).norm_sqr() < 1e-6, "slope {slope}, carrier {k}");
            }
        }
        let absent = [Cplx::new(0.0, 0.0); 5];
        let cell = equalize_sample(expected, 7, 0, &absent, &pilot_rotations(&absent));
        assert_eq!(cell.chan, 0.0);
        assert_eq!(cell.sig, Cplx::new(0.0, 0.0));
    }

    #[test]
    fn frame_pilots_survive_a_small_timing_error_in_both_directions() {
        let decoder = FrameDecoder::for_metadata();
        for (delay, offset, expected_hz) in [(-2, -3, -1260), (2, 4, 1851), (0, 0, 73)] {
            let mut bins = [Cplx::new(0.0, 0.0); N];
            for &(carrier, phase) in &TIME {
                let rotation = delay * carrier * 1024 / N as i32;
                bins[(carrier + offset).rem_euclid(N as i32) as usize] = phasor(phase + rotation);
            }
            assert_eq!(decoder.sync(&bins), Some(offset));
            let mut receiver = FrameDecoder::for_metadata();
            receiver.prepare_symbol(&bins);
            assert_eq!(receiver.frequency_offset_hz(73.0), expected_hz);
        }
        assert_eq!(decoder.sync(&[Cplx::new(0.0, 0.0); N]), None);
    }

    #[test]
    fn one_bad_fac_keeps_frame_alignment_but_two_restart_acquisition() {
        let mut decoder = FrameDecoder::default();
        decoder.frame = Some(2);
        decoder.symbol = Some(26);

        let empty = [Cplx::new(0.0, 0.0); N];
        assert!(decoder.push_symbol(&empty).is_none());
        assert_eq!(decoder.symbol, Some(27));
        assert_eq!(decoder.frame, Some(2));

        decoder.symbol = Some(26);
        assert!(decoder.push_symbol(&empty).is_none());
        assert!(decoder.symbol.is_none());
        assert!(decoder.frame.is_none());
    }

    #[test]
    #[ignore = "requires the Mode E I/Q recording in LIONEL_MODE_E_PCM"]
    fn replay_loses_one_fac_without_losing_multiplex() {
        use crate::lionel_drm_mode_e::Frontend;
        use alloc::{boxed::Box, vec::Vec};

        fn replay(samples: &[u8], erase_fac: bool, overlap: bool) -> (usize, Vec<Vec<u8>>) {
            let mut frontend = Frontend::default();
            let mut decoder = FrameDecoder::default();
            let mut metrics = Box::<MscMetrics>::new_uninit();
            // Zeroes initialize the metrics and permutation cache with no guard.
            let mut metrics = unsafe {
                metrics.as_mut_ptr().write_bytes(0, 1);
                metrics.assume_init()
            };
            let mut symbols = 0;
            let mut damaged = 0;
            let mut control_frames = 0;
            let mut payload = Vec::new();
            let mut pending: Option<msc::Ready> = None;
            let mut reused = Vec::new();
            let mut prepared = 0;
            let mut finish = |decoder: &mut FrameDecoder, mut bank: msc::Ready| {
                let frame = bank.decode(Some(&mut metrics), &mut reused);
                reused = frame.frame.bits;
                payload.push(reused.clone());
                decoder.complete(bank);
            };

            for sample in samples.chunks_exact(4) {
                let i = i16::from_le_bytes([sample[0], sample[1]]);
                let q = i16::from_le_bytes([sample[2], sample[3]]);
                if !frontend.push(i, q) {
                    continue;
                }
                symbols += 1;
                let bins = frontend.carriers();
                let mut erased;
                let input = if erase_fac
                    && symbols > 850
                    && damaged < 22
                    && let Some(symbol @ 5..=26) = decoder.symbol
                    && (damaged > 0 || symbol == 5)
                {
                    damaged += 1;
                    erased = *bins;
                    let first = [-82, -78, -90, -86][usize::from(symbol % 4)];
                    let count = if symbol == 26 { 3 } else { 12 };
                    for carrier in (first..=90).step_by(16).take(count) {
                        let index = (carrier + decoder.offset).rem_euclid(N as i32) as usize;
                        erased[index] = Cplx::new(0.0, 0.0);
                    }
                    &erased
                } else {
                    bins
                };
                if pending.is_some() && (!overlap || !decoder.can_prepare()) {
                    finish(&mut decoder, pending.take().unwrap());
                }
                if pending.is_some() { prepared += 1; }
                if decoder.prepare_symbol(input).is_some() { control_frames += 1; }
                if let Some(next) = decoder.take_ready() {
                    assert!(pending.replace(next).is_none());
                }
            }
            if let Some(last) = pending { finish(&mut decoder, last); }
            assert_eq!(prepared > 0, overlap);
            if erase_fac {
                assert_eq!(damaged, 22);
            }
            (control_frames, payload)
        }

        let path = std::env::var_os("LIONEL_MODE_E_PCM").unwrap();
        let samples = std::fs::read(path).unwrap();
        let (good_control_frames, good_payload) = replay(&samples, false, false);
        let (damaged_control_frames, damaged_payload) = replay(&samples, true, true);
        assert!(good_payload.len() > 20);
        assert_eq!(damaged_control_frames + 1, good_control_frames);
        assert_eq!(damaged_payload.len(), good_payload.len());
        assert!(damaged_payload == good_payload);
    }

}
