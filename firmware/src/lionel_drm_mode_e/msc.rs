//! Mode E multiplex cell deinterleaving and multilevel decoding.
use alloc::vec::Vec;
use decdrm_embedded_core::{
    fec::{mlc::{MlcDecoder, MlcParams}, qam::{EqCell, Mapping}},
    interleave::CellDeinterleaver,
    mux::sdc::MultiplexDescription,
    rx::MscFrame,
};

const CELLS: usize = 7460;
const DEPTH: usize = 6;

pub struct ModeEMsc {
    pub second_half: bool,
    pub frame: MscFrame,
}

pub(super) struct Decoder {
    pub multiplex: MultiplexDescription,
    pub bits_per_cell: u8,
    pending: Vec<EqCell>,
    position: usize,
    blocks: usize,
    interleaver: CellDeinterleaver,
    decoder: MlcDecoder,
}

impl Decoder {
    pub fn new(bits_per_cell: u8, multiplex: MultiplexDescription) -> Option<Self> {
        let mapping = if bits_per_cell == 4 { Mapping::Qam16 } else { Mapping::Qam4 };
        let params = MlcParams::msc_mode_e(
            mapping, multiplex.protection(false), multiplex.part_a_bytes(false),
        )?;
        Some(Self {
            multiplex, bits_per_cell,
            pending: Vec::with_capacity(CELLS),
            position: 4 * CELLS,
            blocks: 0,
            interleaver: CellDeinterleaver::new(CELLS, DEPTH),
            decoder: MlcDecoder::new(params, 1),
        })
    }

    pub fn start_superframe(&mut self) {
        self.pending.clear();
        self.position = 0;
    }

    pub fn push(&mut self, cell: EqCell) -> Option<ModeEMsc> {
        if self.position >= 4 * CELLS { return None; } // includes two unused tail cells
        self.position += 1;
        self.pending.push(cell);
        if self.pending.len() != CELLS { return None; }
        let cells = self.interleaver.push(&self.pending)?;
        self.pending.clear();
        self.blocks += 1;
        if self.blocks < DEPTH { return None; }
        let mut bits = Vec::new();
        let result = self.decoder.decode(&cells, &mut bits);
        Some(ModeEMsc {
            second_half: (self.blocks - DEPTH) % 2 != 0,
            frame: MscFrame {
                vspp: Vec::new(), bits, hpp_bits: self.decoder.params().bits_hpp,
                path_metric: result.path_metrics.last().copied().unwrap_or_default(),
                complete: true,
            },
        })
    }
}
