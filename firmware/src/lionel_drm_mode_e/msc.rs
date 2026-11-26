//! Mode E multiplex cell deinterleaving and multilevel decoding.
use alloc::vec::Vec;
use decdrm_embedded_core::{
    fec::{BitMetric, mlc::{MlcDecoder, MlcParams}, qam::{EqCell, Mapping}},
    interleave::CellDeinterleaver,
    mux::sdc::MultiplexDescription,
    rx::MscFrame,
};

const CELLS: usize = 7460;
const DEPTH: usize = 6;

/// Both Mode E MSC mappings carry two coded bits per cell at each level.
pub type MscMetrics = [BitMetric; CELLS * 2];

pub(super) fn new_interleaver() -> CellDeinterleaver {
    CellDeinterleaver::new(CELLS, DEPTH)
}

pub struct ModeEMsc {
    pub second_half: bool,
    pub frame: MscFrame,
}

pub(super) struct Decoder {
    pub multiplex: MultiplexDescription,
    pub bits_per_cell: u8,
    position: usize,
    blocks: usize,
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
            position: 4 * CELLS,
            blocks: 0,
            decoder: MlcDecoder::new(params, 1),
        })
    }

    pub fn start_superframe(&mut self) {
        self.position = 0;
    }

    pub fn push(
        &mut self,
        interleaver: &mut CellDeinterleaver,
        cell: EqCell,
        metrics: Option<&mut MscMetrics>,
    ) -> Option<ModeEMsc> {
        if self.position >= 4 * CELLS { return None; } // includes two unused tail cells
        let index = self.position % CELLS;
        self.position += 1;
        interleaver.store_cell(index, cell);
        if index + 1 != CELLS { return None; }
        let cells = interleaver.finish_frame();
        self.blocks += 1;
        // All positions have been overwritten by the time a bank is decoded,
        // including when an old interleaver is reused after a loss of lock.
        if self.blocks < DEPTH { return None; }
        let mut bits = Vec::new();
        let result = if let Some(metrics) = metrics {
            self.decoder.decode_with_metrics(cells, &mut bits, metrics)
        } else {
            self.decoder.decode(cells, &mut bits)
        };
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn restarting_after_a_partial_block_overwrites_the_interleaver() {
        let mut reused = new_interleaver();
        let mut fresh = new_interleaver();
        let stale = EqCell { sig: decdrm_embedded_core::Cplx::new(-1.0, 0.0), chan: 1.0 };
        for _ in 0..DEPTH + 1 {
            for index in 0..CELLS {
                reused.store_cell(index, stale);
            }
            reused.finish_frame();
        }
        for index in 0..CELLS / 3 {
            reused.store_cell(index, stale);
        }

        for frame in 0..DEPTH {
            for index in 0..CELLS {
                let sig = decdrm_embedded_core::Cplx::new(index as f32, frame as f32);
                let cell = EqCell { sig, chan: 1.0 };
                fresh.store_cell(index, cell);
                reused.store_cell(index, cell);
            }
            let expected = fresh.finish_frame();
            let actual = reused.finish_frame();
            if frame + 1 == DEPTH {
                assert!(actual.iter().zip(expected).all(|(a, b)| a.sig == b.sig && a.chan == b.chan));
            }
        }
    }
}
