//! Mode E multiplex cell deinterleaving and multilevel decoding.
use alloc::vec::Vec;
use decdrm_embedded_core::{
    fec::{
        mlc::{MODE_E_MSC_CELLS, MlcDecoder, MlcParams, ModeEBankLayout, ModeEOrders},
        qam::{EqCell, Mapping, PackedEqCell},
    },
    mux::sdc::MultiplexDescription,
    rx::MscFrame,
};

const CELLS: usize = MODE_E_MSC_CELLS;
const DEPTH: usize = ModeEBankLayout::DEPTH;

/// Both Mode E MSC mappings carry two coded bits per cell at each level.
#[repr(C)]
pub struct MscMetrics {
    weights: [i16; CELLS * 2],
    order: ModeEOrders,
}

pub(super) struct CellBanks {
    banks: [Vec<PackedEqCell>; DEPTH],
    peaks: [f32; DEPTH],
    base: usize,
}

impl CellBanks {
    pub(super) fn new() -> Self {
        Self {
            banks: core::array::from_fn(|_| alloc::vec![PackedEqCell::default(); CELLS]),
            peaks: [0.0; DEPTH],
            base: 0,
        }
    }

    #[inline(always)]
    fn store(&mut self, index: usize, cell: EqCell) {
        let bank = self.base + index % DEPTH;
        let bank = if bank >= DEPTH { bank - DEPTH } else { bank };
        let packed = PackedEqCell::pack(cell);
        self.peaks[bank] = self.peaks[bank].max(packed.gain());
        self.banks[bank][ModeEBankLayout::delay_slot(index)] = packed;
    }

    pub(super) fn clear_peaks(&mut self) {
        self.peaks.fill(0.0);
    }

    fn finish(&mut self) -> (&[PackedEqCell], f32) {
        self.base = if self.base == 0 {
            DEPTH - 1
        } else {
            self.base - 1
        };
        (&self.banks[self.base], core::mem::take(&mut self.peaks[self.base]))
    }
}

pub struct ModeEMsc {
    pub second_half: bool,
    pub frame: MscFrame,
}

pub(super) struct Decoder {
    pub multiplex: MultiplexDescription,
    pub bits_per_cell: u8,
    position: usize,
    cell_index: usize,
    blocks: usize,
    decoder: MlcDecoder,
}

impl Decoder {
    pub fn new(bits_per_cell: u8, multiplex: MultiplexDescription) -> Option<Self> {
        let mapping = if bits_per_cell == 4 {
            Mapping::Qam16
        } else {
            Mapping::Qam4
        };
        let params = MlcParams::msc_mode_e(
            mapping,
            multiplex.protection(false),
            multiplex.part_a_bytes(false),
        )?;
        let decoder = MlcDecoder::new(params, 1);
        Some(Self {
            multiplex,
            bits_per_cell,
            position: 4 * CELLS,
            cell_index: 0,
            blocks: 0,
            decoder,
        })
    }

    pub fn start_superframe(&mut self) {
        self.position = 0;
        self.cell_index = 0;
    }

    #[inline(always)]
    pub fn store(&mut self, interleaver: &mut CellBanks, cell: EqCell) -> bool {
        if self.position == 4 * CELLS {
            return false;
        }
        self.position += 1;
        interleaver.store(self.cell_index, cell);
        self.cell_index += 1;
        if self.cell_index == CELLS {
            self.cell_index = 0;
            return true;
        }
        false
    }

    #[inline(never)]
    pub fn decode_frame(
        &mut self,
        interleaver: &mut CellBanks,
        metrics: Option<&mut MscMetrics>,
    ) -> Option<ModeEMsc> {
        let (cells, peak) = interleaver.finish();
        self.blocks += 1;
        // After a reset, wait until every cell in the completed bank has
        // been overwritten before making its data visible to the service.
        if self.blocks < DEPTH {
            return None;
        }
        let mut bits = Vec::new();
        let decoded = metrics.is_some_and(|metrics| {
            self.decoder.decode_mode_e_bank(
                cells,
                peak,
                &mut bits,
                &mut metrics.weights,
                &mut metrics.order,
                ModeEBankLayout::ByDelay,
            )
        });
        let score = if decoded {
            0.0
        } else {
            let mut expanded = alloc::vec![EqCell::default(); CELLS];
            for (arrival, logical) in ModeEBankLayout::logical_indices().enumerate() {
                expanded[logical] = cells[ModeEBankLayout::delay_slot(arrival)].unpack();
            }
            self.decoder
                .decode(&expanded, &mut bits)
                .path_metrics
                .last()
                .copied()
                .unwrap_or_default()
        };
        Some(ModeEMsc {
            second_half: (self.blocks - DEPTH) % 2 != 0,
            frame: MscFrame {
                vspp: Vec::new(),
                bits,
                hpp_bits: self.decoder.params().bits_hpp,
                path_metric: score,
                complete: true,
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use decdrm_embedded_core::{Cplx, interleave::CellDeinterleaver};

    #[test]
    fn packed_banks_match_reference_after_reuse_mid_frame() {
        let mut reused = CellBanks::new();
        let mut reference = CellDeinterleaver::new(CELLS, DEPTH);
        let stale = EqCell {
            sig: Cplx::new(-1.0, 0.0),
            chan: 1.0,
        };
        for _ in 0..DEPTH + 1 {
            for index in 0..CELLS {
                reused.store(index, stale);
            }
            reused.finish();
        }
        for index in 0..CELLS / 3 {
            reused.store(index, stale);
        }
        reused.clear_peaks();

        for frame in 0..2 * DEPTH {
            for index in 0..CELLS {
                let cell = EqCell {
                    sig: Cplx::new(index as f32, frame as f32),
                    chan: (index + 1) as f32,
                };
                reference.store_cell(index, PackedEqCell::pack(cell).unpack());
                reused.store(index, cell);
            }
            let expected = reference.finish_frame();
            let (actual, peak) = reused.finish();
            if frame + 1 >= DEPTH {
                assert_eq!(peak, actual.iter().fold(0.0f32, |max, cell| max.max(cell.gain())));
                for (arrival, logical) in ModeEBankLayout::logical_indices().enumerate() {
                    let a = actual[ModeEBankLayout::delay_slot(arrival)].unpack();
                    let b = expected[logical];
                    assert!(a.sig == b.sig && a.chan == b.chan);
                }
            }
        }
    }
}
