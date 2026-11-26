//! DRM Mode E frame acquisition and fast-access channel (ETSI ES 201 980).
use super::N;
use decdrm_embedded_core::{
    Cplx, bits::BitReader, fac::ServiceParams,
    fec::{crc::Crc, mlc::{MlcDecoder, MlcParams}, qam::EqCell},
};

const CELLS: usize = 244;
const FRAME_SYMBOLS: u8 = 40;
const TIME: [(i32, i32); 21] = [
    (-80, 219), (-79, 475), (-77, 987), (-53, 652), (-52, 652), (-51, 140),
    (-32, 819), (-31, 819), (12, 907), (13, 907), (14, 651), (21, 903),
    (22, 391), (23, 903), (40, 203), (41, 203), (42, 203), (67, 797),
    (68, 29), (79, 508), (80, 508),
];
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

pub struct FacDecoder {
    time_refs: [Cplx; TIME.len()],
    cells: [EqCell; CELLS],
    filled: usize,
    symbol: Option<u8>,
    offset: i32,
    decoder: MlcDecoder,
    bits: alloc::vec::Vec<u8>,
}

impl Default for FacDecoder {
    fn default() -> Self {
        Self {
            time_refs: TIME.map(|(_, phase)| phasor(phase)),
            cells: [EqCell::default(); CELLS],
            filled: 0,
            symbol: None,
            offset: 0,
            decoder: MlcDecoder::new(MlcParams::fac_mode_e(), 1),
            bits: alloc::vec::Vec::with_capacity(116),
        }
    }
}

fn phasor(phase: i32) -> Cplx {
    let angle = (phase & 1023) as f32 * (core::f32::consts::TAU / 1024.0);
    Cplx::new(libm::cosf(angle), libm::sinf(angle))
}

fn bin(bins: &[Cplx; N], index: i32) -> Cplx {
    bins[index.rem_euclid(N as i32) as usize]
}

fn gain_pilot(symbol: u8, carrier: i32) -> Cplx {
    let n = usize::from(symbol % 4);
    let m = usize::from(symbol / 4);
    let p = (carrier - 2 - 4 * n as i32) / 16;
    let phase = p * p * R[n][m] + p * Z[n][m] + Q[n][m];
    let gain = if carrier.abs() >= 102 { 2.0 } else { core::f32::consts::SQRT_2 };
    phasor(phase) * gain
}

impl FacDecoder {
    pub fn reset(&mut self) {
        self.symbol = None;
        self.filled = 0;
    }

    fn sync(&self, bins: &[Cplx; N]) -> Option<i32> {
        let mut best = 0.55;
        let mut offset = None;
        for ofs in -8..=8 {
            let mut sum = Cplx::new(0.0, 0.0);
            let mut power = 0.0;
            for ((k, _), pilot) in TIME.iter().zip(&self.time_refs) {
                let rx = bin(bins, k + ofs);
                sum += rx * pilot.conj();
                power += rx.norm_sqr();
            }
            let score = sum.norm_sqr() / (power * TIME.len() as f32).max(1e-12);
            if score > best { best = score; offset = Some(ofs); }
        }
        offset
    }

    pub fn push_symbol(&mut self, bins: &[Cplx; N]) -> Option<ModeEFac> {
        let mut symbol = self.symbol.unwrap_or(0);
        if self.symbol.is_none() || symbol <= 1 || symbol == FRAME_SYMBOLS - 1 {
            if let Some(offset) = self.sync(bins) {
                self.offset = offset;
                self.filled = 0;
                symbol = 0;
            } else if self.symbol.is_none() {
                return None;
            }
        }
        self.symbol = Some((symbol + 1) % FRAME_SYMBOLS);
        if !(5..=26).contains(&symbol) { return None; }

        let first_gain = [-94, -106, -102, -98][usize::from(symbol % 4)];
        let mut channel = [Cplx::new(0.0, 0.0); 14];
        let mut pilot_count = 0usize;
        for carrier in (first_gain..=106).step_by(16) {
            let p = gain_pilot(symbol, carrier);
            channel[pilot_count] = bin(bins, carrier + self.offset) * p.conj() * (1.0 / p.norm_sqr());
            pilot_count += 1;
        }
        let first_fac = [-82, -78, -90, -86][usize::from(symbol % 4)];
        for carrier in (first_fac..=90).step_by(16).take(if symbol == 26 { 3 } else { 12 }) {
            if self.filled == CELLS { self.reset(); return None; }
            let position = ((carrier - first_gain) as f32 / 16.0).clamp(0.0, (pilot_count - 1) as f32);
            let lo = position as usize;
            let hi = (lo + 1).min(pilot_count - 1);
            let fraction = position - lo as f32;
            let h = channel[lo] * (1.0 - fraction) + channel[hi] * fraction;
            let power = h.norm_sqr();
            self.cells[self.filled] = EqCell {
                sig: bin(bins, carrier + self.offset) * h.conj() * (1.0 / power.max(1e-12)),
                chan: power,
            };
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
        if fac.is_none() { self.reset(); }
        fac
    }
}
